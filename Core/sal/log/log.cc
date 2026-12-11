#include <cstdarg>
#include <cstdio>
#include <cstdlib>

#include "log.h"
#include "SEGGER_RTT.h"

namespace {
constexpr unsigned RTT_BUFFER_INDEX = 0;
}

void BSPLogInit()
{
    SEGGER_RTT_Init();
}

int PrintLog(const char *fmt, ...)
{
    va_list args;
    va_start(args, fmt);
    int n = SEGGER_RTT_vprintf(RTT_BUFFER_INDEX, fmt, &args);
    va_end(args);
    return n;
}

void Float2Str(char *str, float va)
{
    int flag = va < 0;
    int head = (int)va;
    int point = (int)((va - static_cast<float>(head)) * 1000);
    head = abs(head);
    point = abs(point);
    // 小数部分必须零填充到3位, 否则1.05会被格式化成"1.50"
    if (flag)
        sprintf(str, "-%d.%03d", head, point);
    else
        sprintf(str, "%d.%03d", head, point);
}
