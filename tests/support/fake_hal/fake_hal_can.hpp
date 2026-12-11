#pragma once
// fake_hal_can.cc 的测试控制接口: 直接测 sal_can.cc 时用, 模拟 bxCAN 的 3 个发送邮箱和接收 FIFO
#include "can.h"

#include <cstdint>
#include <vector>

namespace test::hal_can {

// 装进发送邮箱的一帧
struct TxRecord {
    CAN_HandleTypeDef* handle;
    uint32_t std_id;
    uint32_t dlc;
    uint8_t data[8];
    int critical_depth;  // 调用 HAL_CAN_AddTxMessage 时的临界区嵌套深度
};

std::vector<TxRecord>& Sent();

// 本总线空闲邮箱数 (0~3). 设为 0 模拟总线上没有应答、帧一直发不出去
void SetFreeMailboxes(CAN_HandleTypeDef* hcan, int n);

// 下一次 HAL_CAN_AddTxMessage 返回 HAL_ERROR, 不占邮箱
void FailNextAddTx();

// 一个邮箱发完: 空出一个邮箱并调用 HAL 的发送完成回调 (ISR 上下文)
void CompleteOneMailbox(CAN_HandleTypeDef* hcan);

// 接收 FIFO0 收到一帧并进中断
void ReceiveFrame(CAN_HandleTypeDef* hcan, uint32_t std_id, const uint8_t* data, uint32_t dlc);

// 某个中断的 NVIC 优先级 (数值越大越低), 默认同 Src/can.c 的 5
void SetIrqPriority(IRQn_Type irq, uint32_t priority);

}  // namespace test::hal_can
