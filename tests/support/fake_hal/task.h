#pragma once
// 假 task.h: 临界区只记嵌套深度 (实现在 fake_hal_can.cc), 测试据此检查写 CAN 邮箱时中断已屏蔽
#include "FreeRTOS.h"

#ifdef __cplusplus
extern "C" {
#endif

UBaseType_t fake_enter_critical_from_isr(void);
void fake_exit_critical_from_isr(UBaseType_t saved);

#ifdef __cplusplus
}
#endif

#define taskENTER_CRITICAL_FROM_ISR()      fake_enter_critical_from_isr()
#define taskEXIT_CRITICAL_FROM_ISR(saved)  fake_exit_critical_from_isr(saved)
