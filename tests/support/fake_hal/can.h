#pragma once
// 假 CubeMX can.h: sal_can.h / sal_can.cc 在宿主机编译所需的类型、常量和 HAL 函数声明.
// HAL 函数的假实现在 fake_hal_can.cc, 只有直接测 sal_can.cc 的用例链接它;
// 其余用例链接 fake_sal_can.cc, 整个替换 CanInstance, 不调用这些函数
#include <stdint.h>

#include "main.h"

typedef struct {
    int unused;
} CAN_TypeDef;

typedef struct CAN_HandleTypeDef {
    int id;  // 测试用标识, 断言失败时打印
    CAN_TypeDef* Instance;
} CAN_HandleTypeDef;

typedef struct {
    uint32_t StdId;
    uint32_t ExtId;
    uint32_t IDE;
    uint32_t RTR;
    uint32_t DLC;
} CAN_TxHeaderTypeDef;

typedef struct {
    uint32_t StdId;
    uint32_t ExtId;
    uint32_t IDE;
    uint32_t RTR;
    uint32_t DLC;
    uint32_t Timestamp;
    uint32_t FilterMatchIndex;
} CAN_RxHeaderTypeDef;

typedef struct {
    uint32_t FilterIdHigh;
    uint32_t FilterIdLow;
    uint32_t FilterMaskIdHigh;
    uint32_t FilterMaskIdLow;
    uint32_t FilterFIFOAssignment;
    uint32_t FilterBank;
    uint32_t FilterMode;
    uint32_t FilterScale;
    uint32_t FilterActivation;
    uint32_t SlaveStartFilterBank;
} CAN_FilterTypeDef;

// 取值同 stm32f4xx_hal_can.h
#define CAN_ID_STD            (0x00000000U)
#define CAN_RTR_DATA          (0x00000000U)
#define CAN_RX_FIFO0          (0x00000000U)
#define CAN_RX_FIFO1          (0x00000001U)
#define CAN_FILTERMODE_IDLIST (0x00000001U)
#define CAN_FILTERSCALE_16BIT (0x00000000U)
#define CAN_FILTER_ENABLE     (0x00000001U)
#define CAN_IT_TX_MAILBOX_EMPTY     (0x00000001U)
#define CAN_IT_RX_FIFO0_MSG_PENDING (0x00000002U)
#define CAN_IT_RX_FIFO1_MSG_PENDING (0x00000010U)

#ifdef __cplusplus
extern "C" {
#endif

extern CAN_TypeDef fake_can1_regs;
extern CAN_TypeDef fake_can2_regs;

extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;

HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef* hcan);
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef* hcan, uint32_t ActiveITs);
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef* hcan, const CAN_FilterTypeDef* sFilterConfig);
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef* hcan, const CAN_TxHeaderTypeDef* pHeader,
                                       const uint8_t aData[], uint32_t* pTxMailbox);
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef* hcan);
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef* hcan, uint32_t RxFifo,
                                       CAN_RxHeaderTypeDef* pHeader, uint8_t aData[]);

#ifdef __cplusplus
}
#endif

// 真 HAL 里 CAN1 / CAN2 是外设基址宏. sal_can.h、各驱动用 #ifdef CAN2 判断芯片有没有第二路 CAN,
// 宿主机测试模拟双 CAN 的 C 板, 两个都要定义
#define CAN1 (&fake_can1_regs)
#define CAN2 (&fake_can2_regs)
