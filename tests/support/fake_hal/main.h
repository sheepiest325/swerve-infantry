#pragma once
// 假 CubeMX main.h: DWT/CoreDebug 寄存器打桩, 供 sal_dwt 在宿主机编译与测试注入;
// HAL 状态码和 NVIC 优先级查询供 sal_can.cc 编译, 实现在 fake_hal_can.cc
#include <stdint.h>

typedef enum {
    HAL_OK      = 0x00U,
    HAL_ERROR   = 0x01U,
    HAL_BUSY    = 0x02U,
    HAL_TIMEOUT = 0x03U,
} HAL_StatusTypeDef;

// 取值同 stm32f407xx.h
typedef enum {
    CAN1_TX_IRQn  = 19,
    CAN1_RX0_IRQn = 20,
    CAN1_RX1_IRQn = 21,
    CAN2_TX_IRQn  = 63,
    CAN2_RX0_IRQn = 64,
    CAN2_RX1_IRQn = 65,
} IRQn_Type;

typedef struct {
    volatile uint32_t CTRL;
    volatile uint32_t CYCCNT;
} FakeDwtType;

typedef struct {
    volatile uint32_t DEMCR;
} FakeCoreDebugType;

#ifdef __cplusplus
extern "C" {
#endif

extern FakeDwtType       fake_dwt;
extern FakeCoreDebugType fake_core_debug;

uint32_t NVIC_GetPriority(IRQn_Type IRQn);

#ifdef __cplusplus
}
#endif

#define DWT (&fake_dwt)
#define CoreDebug (&fake_core_debug)
#define CoreDebug_DEMCR_TRCENA_Msk (1UL << 24)
#define DWT_CTRL_CYCCNTENA_Msk     (1UL << 0)
