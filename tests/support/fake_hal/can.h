#pragma once
// 假 CubeMX can.h: 仅提供 sal_can.h 与 fake_sal_can.cc 在宿主机编译所需的最小类型
#include <stdint.h>

typedef struct {
    int unused;
} CAN_TypeDef;

typedef struct CAN_HandleTypeDef {
    int id;  // 测试用标识, 断言失败时打印
    CAN_TypeDef* Instance;
} CAN_HandleTypeDef;

#ifdef __cplusplus
extern "C" {
#endif

extern CAN_TypeDef fake_can1_regs;
extern CAN_TypeDef fake_can2_regs;

extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;

#ifdef __cplusplus
}
#endif

// 真 HAL 里 CAN1 / CAN2 是外设基址宏. sal_can.h 与各驱动用 #ifdef CAN2 判断是否有第二路 CAN,
// 宿主机测试模拟双 CAN 的 C 板, 两个都要定义
#define CAN1 (&fake_can1_regs)
#define CAN2 (&fake_can2_regs)
