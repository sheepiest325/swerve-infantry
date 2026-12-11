/**
 * @brief FreeRTOS 应用钩子
 *
 * 栈溢出检查由 Inc/FreeRTOSConfig.h USER CODE Defines 段的 configCHECK_FOR_STACK_OVERFLOW 打开,
 * 内核在每次切出任务时检查栈指针和栈底 16 字节填充值, 发现越界调用下面的钩子.
 */
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"

extern "C" void vApplicationStackOverflowHook([[maybe_unused]] TaskHandle_t task,
                                              [[maybe_unused]] char* task_name) {
    // 栈已越界, 相邻内存可能已被改写: 不打日志 (PrintLog 走阻塞串口和共享缓冲), 直接停下或复位.
    // 接着调试器时停在这里, 从 task_name 看是哪个任务; 没接调试器时 BKPT 会进 HardFault, 所以直接复位
    if (CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk)
        __BKPT(0);
    NVIC_SystemReset();
}
