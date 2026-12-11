#!/usr/bin/env python3
"""按 GCC -fcallgraph-info=su 的调用图, 算每个 FreeRTOS 任务的最坏栈深度, 超过分配的栈就失败.

用法: check_stack_usage.py <固件构建目录> <仓库根目录>
构建时 C / C++ 编译选项都要加 -fcallgraph-info=su, 每个编译单元生成一个 .ci 文件.

任务表从 Core/app 下的 `static TaskManager xxx({...})` 解析: name、stack_size、init_func、task_func.

算出的数是下限: 输出里"未计入"的两类调用不在里面, 余量要覆盖它们.
  - 间接调用: 函数指针 (如 DaemonInstance 的离线回调), 调用图不知道目标.
  - 调用图外的函数: newlib / libm / libstdc++ 和汇编, 没有 .ci.
失败条件: 超出分配、出现不在 ALLOWED_CYCLES 里的递归、出现无上界的动态栈.
"""

import pathlib
import re
import shutil
import subprocess
import sys

# TaskManager 把 stack_size * 4 填进 osThreadDef_t.stacksize, 本工程的 cmsis_os.c 把它原样作为
# xTaskCreate 的 usStackDepth (单位 word, StackType_t 为 4 字节), 实际栈字节数 = stack_size * 16.
# 改 TaskManager.hpp 的换算时同步改这里 (脚本会核对那一行).
TASK_MANAGER_STACK_LINE = "thread_def_.stacksize  = config.stack_size * 4;"
BYTES_PER_STACK_SIZE_UNIT = 4 * 4

# 任务栈上除函数帧外的固定开销 (Cortex-M4F, FreeRTOS ARM_CM4F 移植):
#   中断打断任务时硬件在 PSP 上压栈: 8 个通用寄存器 + 18 个 FPU 寄存器 = 104 字节, 另有 4 字节对齐填充;
#   PendSV 切换任务时 port.c 再压 r4-r11、r14 和 s16-s31 = 25 word = 100 字节.
#   中断嵌套走 MSP, 不再占任务栈.
PORT_OVERHEAD_BYTES = 104 + 4 + 100

# 调用图上成环但运行时不会无限递归的函数组. 环上每个函数在一条调用链上最多算两次.
ALLOWED_CYCLES = {
    # UartSend 队列满或 PopSend 参数错时调 LOGWARNING / DEBUG_DEADLOCK -> PrintLog -> 日志串口 UartSend.
    # 日志串口 (log.cc) 是 BLOCK 模式, 第二层 UartSend 只走 HAL_UART_Transmit, 不会再进 PrintLog.
    "UART 日志": {
        "_ZN3sal12UartInstance8UartSendEPhtm",
        "_ZN3sal12UartInstance7PopSendEv",
        "_Z8PrintLogPKcz",
    },
}
MAX_CYCLE_VISITS = 2

NODE_RE = re.compile(r'node: \{ title: "([^"]*)" label: "([^"]*)"')
EDGE_RE = re.compile(r'edge: \{ sourcename: "([^"]*)" targetname: "([^"]*)" label: "([^"]*)"')
STACK_RE = re.compile(r"(\d+) bytes \(([a-z,]+)\)$")
# GCC 把完整构造 / 析构 (C1 / D1) 作为 C2 / D2 的别名, 调用图只有 C2 / D2 节点
CTOR_DTOR_ALIAS_RE = re.compile(r"([CD])1(E)")

TRAMPOLINE = "_ZN11TaskManager14TaskTrampolineEPKv"
STD_FUNCTION_CALL = "_ZNKSt8functionIFvvEEclEv"
STD_FUNCTION_INVOKE_RE = re.compile(r"_ZNSt17_Function_handlerIFvvE.*E9_M_invokeERKSt9_Any_data$")
STD_FUNCTION_FPTR_INVOKE = "_ZNSt17_Function_handlerIFvvEPS0_E9_M_invokeERKSt9_Any_data"


def mangled(title):
    return title.rsplit(":", 1)[-1]


class Func:
    def __init__(self, title, label):
        self.title = title
        lines = label.split("\\n")
        self.name = lines[0]
        self.loc = lines[1] if len(lines) > 1 else ""
        m = STACK_RE.search(lines[-1])
        self.frame = int(m.group(1))
        self.qualifier = m.group(2)
        self.callees = []  # (目标 title, 调用位置)

    def in_file(self, rel_path):
        # 局部和 inline 函数的 title 带编译单元路径, 外部函数看定义位置
        return self.title.split(":")[0].endswith(rel_path) or self.loc.split(":")[0].endswith(rel_path)


def load_graph(build_dir):
    funcs, edges = {}, []
    ci_files = sorted(build_dir.rglob("*.ci"))
    if not ci_files:
        sys.exit(f"{build_dir} 下没有 .ci 文件, 构建时没加 -fcallgraph-info=su")
    for ci in ci_files:
        text = ci.read_text(encoding="utf-8", errors="replace")
        for title, label in NODE_RE.findall(text):
            # 没有栈信息的节点是本编译单元引用、别处定义的函数
            if STACK_RE.search(label.split("\\n")[-1]):
                funcs[title] = Func(title, label)
        edges.extend(EDGE_RE.findall(text))
    for src, dst, site in edges:
        if src in funcs:
            funcs[src].callees.append((dst, site))
    return funcs


def parse_tasks(repo):
    tasks = []
    for path in sorted((repo / "Core" / "app").rglob("*.cpp")):
        text = path.read_text(encoding="utf-8")
        for m in re.finditer(r"static\s+TaskManager\s+\w+\s*\(\s*\{", text):
            line = text.count("\n", 0, m.start()) + 1
            depth, i = 0, m.end() - 1
            while True:
                depth += (text[i] == "{") - (text[i] == "}")
                if depth == 0:
                    break
                i += 1
            body = text[m.end():i]
            name = re.search(r'\.name\s*=\s*"([^"]+)"', body)
            size = re.search(r"\.stack_size\s*=\s*([^,\n]+)", body)
            if not name or not size or not size.group(1).strip().isdigit():
                sys.exit(f"{path}:{line}: 解析不出 .name 或整数字面量 .stack_size")
            entries = []
            for field in ("init_func", "task_func"):
                e = re.search(rf"\.{field}\s*=\s*(\[|\w+)", body)
                if e:
                    entries.append((field, None if e.group(1) == "[" else e.group(1)))
            # 包住这个 TaskManager 的函数, 用来判断本板型有没有编进这个任务
            owner = re.findall(r"^\w[\w:<>\s\*&]*?\b(\w+)\s*\([^;{)]*\)\s*\{", text[:m.start()], re.M)
            if not owner:
                sys.exit(f"{path}:{line}: 找不到包住 TaskManager 的函数")
            tasks.append({
                "file": path.relative_to(repo).as_posix(),
                "name": name.group(1),
                "stack_size": int(size.group(1)),
                "entries": entries,
                "owner": owner[-1],
            })
    if not tasks:
        sys.exit("Core/app 下没解析到任何 TaskManager")
    return tasks


def find_entries(funcs, task, func_name):
    """入口节点.

    lambda: 取 std::function 为 owner()::<lambda()> 生成的 _M_invoke. lambda 本体可能被内联进 _M_invoke,
    调用图里不一定有单独的 lambda 节点, 所以统一从 _M_invoke 算; owner 里所有无参 lambda 一起取最大.
    函数指针: 取该文件里同名函数.
    """
    if func_name is None:
        functor = f"_Functor = {task['owner']}()::<lambda()>;"
        return [f for f in funcs.values()
                if f.in_file(task["file"]) and STD_FUNCTION_INVOKE_RE.search(f.title) and functor in f.name]
    pat = re.compile(rf"\b{re.escape(func_name)}\(")
    return [f for f in funcs.values() if f.in_file(task["file"]) and pat.search(f.name)]


class Walker:
    def __init__(self, funcs):
        self.funcs = funcs
        self.cycle_nodes = {t for t in funcs if any(mangled(t) in g for g in ALLOWED_CYCLES.values())}
        self.memo = {}
        self.path = []
        self.by_mangled = {}
        for t in funcs:
            self.by_mangled.setdefault(mangled(t), []).append(t)
        self.managers = [t for t in funcs if "E10_M_manager" in mangled(t)]

    def resolve(self, dst):
        """直接调用的目标. 外部函数的 title 不带路径; __weak 函数的 title 带路径, 按名字找."""
        prefix, sep, name = dst.rpartition(":")
        alias = prefix + sep + CTOR_DTOR_ALIAS_RE.sub(r"\g<1>2\2", name, count=1)
        for t in (dst, alias):
            if t in self.funcs:
                return [t]
        for n in (mangled(dst), mangled(alias)):
            if n in self.by_mangled:
                return self.by_mangled[n]
        return []

    def resolve_indirect(self, caller):
        """std::function 内部的间接调用按类型找目标: 调用 -> 同签名的全部 _M_invoke; 拷贝 / 析构 -> 全部 _M_manager."""
        name = mangled(caller)
        m = re.match(r"_ZNKSt8functionI(F.+?E)EclE", name)
        if m:
            prefix = "_ZNSt17_Function_handlerI" + m.group(1)
            return [t for t in self.funcs if mangled(t).startswith(prefix) and "E9_M_invoke" in mangled(t)]
        if name.startswith(("_ZNSt14_Function_base", "_ZNSt8functionI")):
            return self.managers
        return []

    def cost(self, title, report):
        if title in self.memo:
            c, sub = self.memo[title]
            for k in report:
                report[k] |= sub[k]
            return c
        visits = self.path.count(title)
        if visits:
            if title not in self.cycle_nodes:
                cycle = self.path[self.path.index(title):] + [title]
                report["recursion"].add(tuple(cycle))
                return 0
            if visits >= MAX_CYCLE_VISITS:
                return 0
        f = self.funcs[title]
        self.path.append(title)
        sub = {k: set() for k in report}
        if f.qualifier == "dynamic":
            sub["dynamic"].add(title)
        worst = 0
        for dst, site in f.callees:
            if dst == "__indirect_call":
                targets = self.resolve_indirect(title)
                if not targets:
                    sub["indirect"].add((title, site))
            else:
                targets = self.resolve(dst)
                if not targets:
                    sub["external"].add(mangled(dst))
            for t in targets:
                worst = max(worst, self.cost(t, sub))
        self.path.pop()
        c = f.frame + worst
        # 允许的环上的函数, 结果取决于调用链上已经走过几次, 不缓存; 报了递归的结果不完整, 也不缓存
        if title not in self.cycle_nodes and not sub["recursion"]:
            self.memo[title] = (c, sub)
        for k in report:
            report[k] |= sub[k]
        return c


def demangler(names):
    tool = shutil.which("arm-none-eabi-c++filt") or shutil.which("c++filt")
    names = sorted(set(names))
    if not tool or not names:
        return lambda n: n
    out = subprocess.run([tool], input="\n".join(names), capture_output=True, text=True, check=True).stdout
    table = dict(zip(names, out.splitlines()))
    return lambda n: table.get(n, n)


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    build_dir, repo = pathlib.Path(sys.argv[1]), pathlib.Path(sys.argv[2])
    if TASK_MANAGER_STACK_LINE not in (repo / "Core/sal/TaskManager.hpp").read_text(encoding="utf-8"):
        sys.exit("TaskManager.hpp 的栈大小换算变了, 同步改本脚本的 BYTES_PER_STACK_SIZE_UNIT")

    funcs = load_graph(build_dir)
    walker = Walker(funcs)
    defined = {mangled(t) for t in funcs}
    for group, names in ALLOWED_CYCLES.items():
        if not names <= defined:
            sys.exit(f"ALLOWED_CYCLES[{group}] 里的函数不在调用图里: {sorted(names - defined)}, 代码改过就同步改脚本")
    by_name = {}
    for f in funcs.values():
        by_name.setdefault(mangled(f.title), []).append(f)
    if TRAMPOLINE not in by_name or STD_FUNCTION_CALL not in by_name:
        sys.exit(f"调用图里找不到 {TRAMPOLINE} 或 {STD_FUNCTION_CALL}")
    tramp = max(by_name[TRAMPOLINE], key=lambda f: f.frame)
    fcall_frame = max(f.frame for f in by_name[STD_FUNCTION_CALL])

    def creates_thread(title):
        """从 title 出发能否走到 osThreadCreate. 别的板型上 XxxTaskStart 是空函数, 走不到."""
        seen, todo = set(), [title]
        while todo:
            t = todo.pop()
            if t in seen:
                continue
            seen.add(t)
            for d, _ in funcs[t].callees:
                if mangled(d) == "osThreadCreate":
                    return True
                todo.extend(walker.resolve(d))
        return False

    rows = []
    for task in parse_tasks(repo):
        owner = re.compile(rf"\b{re.escape(task['owner'])}\(\)")
        owners = [t for t, f in funcs.items() if owner.search(f.name) and f.loc.split(":")[0].endswith(task["file"])]
        if not any(creates_thread(t) for t in owners):
            rows.append((task, None, None))
            continue
        report = {k: set() for k in ("recursion", "dynamic", "indirect", "external")}
        # 跳板自己调的 DWT 计时、vTaskDelayUntil 和 init_func / task_func 不同时在栈上
        worst = tramp.frame + max((walker.cost(t, report) for d, _ in tramp.callees
                                   if mangled(d) != STD_FUNCTION_CALL for t in walker.resolve(d)), default=0)
        for field, func_name in task["entries"]:
            entries = find_entries(funcs, task, func_name)
            if not entries:
                sys.exit(f"{task['file']}: 任务 {task['name']} 的 {field} 在调用图里找不到")
            # 跳板 -> std::function::operator() -> _M_invoke -> 入口; lambda 入口本身就是 _M_invoke
            base = tramp.frame + fcall_frame
            if func_name:
                if STD_FUNCTION_FPTR_INVOKE not in by_name:
                    sys.exit(f"调用图里找不到 {STD_FUNCTION_FPTR_INVOKE}")
                base += max(f.frame for f in by_name[STD_FUNCTION_FPTR_INVOKE])
            for e in entries:
                worst = max(worst, base + walker.cost(e.title, report))
        rows.append((task, worst + PORT_OVERHEAD_BYTES, report))

    names = [n for _, _, r in rows if r for n in r["external"]]
    names += [mangled(t) for _, _, r in rows if r
              for t in [*r["dynamic"], *(c for c, _ in r["indirect"]), *(t for cyc in r["recursion"] for t in cyc)]]
    pretty = demangler(names)

    failed = False
    print(f"栈需求 = 调用图最深路径的帧之和 + 中断/切换开销 {PORT_OVERHEAD_BYTES} 字节; 分配 = stack_size x {BYTES_PER_STACK_SIZE_UNIT} 字节")
    for task, need, report in rows:
        if need is None:
            print(f"- {task['name']} ({task['file']}): 本板型未编入")
            continue
        alloc = task["stack_size"] * BYTES_PER_STACK_SIZE_UNIT
        bad = need > alloc or report["recursion"] or report["dynamic"]
        failed |= bool(bad)
        print(f"- [{'FAIL' if bad else 'ok'}] {task['name']}: 需要至少 {need} 字节 / 分配 {alloc} 字节 "
              f"(stack_size={task['stack_size']}), 余量 {alloc - need} 字节")
        for cyc in sorted(report["recursion"]):
            print(f"    递归: {' -> '.join(pretty(mangled(t)) for t in cyc)}")
        for t in sorted(report["dynamic"]):
            print(f"    无上界的动态栈: {pretty(mangled(t))}")
        for caller, site in sorted(report["indirect"]):
            print(f"    间接调用, 未计入: {pretty(mangled(caller))} @ {site.replace(str(repo.resolve()) + '/', '')}")
        for n in sorted(report["external"]):
            print(f"    调用图外的函数, 未计入: {pretty(n)}")
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
