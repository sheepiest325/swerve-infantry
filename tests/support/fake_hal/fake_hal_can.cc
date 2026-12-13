// 假 HAL CAN: 每路总线 3 个发送邮箱只计空闲数, 装入的帧进记录表; 接收时把一帧放进假 FIFO 再调 HAL 接收回调
#include "fake_hal_can.hpp"

#include "main.h"
#include "task.h"

#include <cstring>

extern "C" {
// sal_can.cc 覆盖的 HAL 回调
void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef* hcan);
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef* hcan);
}

namespace {

constexpr int kMailboxCount = 3;

int free_mailboxes[2] = {kMailboxCount, kMailboxCount};
int critical_depth = 0;
bool fail_next_add = false;
constexpr uint32_t kDefaultIrqPriority = 5;
uint32_t irq_priority[128] = {};  // 0 表示没设置过, 取默认值

CAN_RxHeaderTypeDef rx_header{};
uint8_t rx_data[8] = {};

int Bus(const CAN_HandleTypeDef* hcan) { return hcan->Instance == CAN1 ? 0 : 1; }

}  // namespace

namespace test::hal_can {

std::vector<TxRecord>& Sent() {
    static std::vector<TxRecord> v;
    return v;
}

void SetFreeMailboxes(CAN_HandleTypeDef* hcan, int n) { free_mailboxes[Bus(hcan)] = n; }

void FailNextAddTx() { fail_next_add = true; }

void CompleteOneMailbox(CAN_HandleTypeDef* hcan) {
    ++free_mailboxes[Bus(hcan)];
    HAL_CAN_TxMailbox0CompleteCallback(hcan);
}

void ReceiveFrame(CAN_HandleTypeDef* hcan, uint32_t std_id, const uint8_t* data, uint32_t dlc) {
    rx_header = {};
    rx_header.StdId = std_id;
    rx_header.DLC   = dlc;
    std::memset(rx_data, 0, sizeof(rx_data));
    std::memcpy(rx_data, data, dlc > 8 ? 8 : dlc);
    HAL_CAN_RxFifo0MsgPendingCallback(hcan);
}

void SetIrqPriority(IRQn_Type irq, uint32_t priority) { irq_priority[irq] = priority; }

}  // namespace test::hal_can

extern "C" {

HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef*) { return HAL_OK; }

HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef*, uint32_t) { return HAL_OK; }

HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef*, const CAN_FilterTypeDef*) { return HAL_OK; }

uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef* hcan) {
    return static_cast<uint32_t>(free_mailboxes[Bus(hcan)]);
}

HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef* hcan, const CAN_TxHeaderTypeDef* pHeader,
                                       const uint8_t aData[], uint32_t* pTxMailbox) {
    if (fail_next_add) {
        fail_next_add = false;
        return HAL_ERROR;
    }
    if (free_mailboxes[Bus(hcan)] == 0)
        return HAL_ERROR;  // 同真 HAL: 没有空邮箱时拒绝
    --free_mailboxes[Bus(hcan)];

    test::hal_can::TxRecord r{hcan, pHeader->StdId, pHeader->DLC, {}, critical_depth};
    std::memcpy(r.data, aData, 8);
    test::hal_can::Sent().push_back(r);
    *pTxMailbox = 1;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef*, uint32_t, CAN_RxHeaderTypeDef* pHeader,
                                       uint8_t aData[]) {
    *pHeader = rx_header;
    std::memcpy(aData, rx_data, 8);
    return HAL_OK;
}

uint32_t NVIC_GetPriority(IRQn_Type irq) {
    return irq_priority[irq] != 0 ? irq_priority[irq] : kDefaultIrqPriority;
}

UBaseType_t fake_enter_critical_from_isr(void) {
    ++critical_depth;
    return 0;
}

void fake_exit_critical_from_isr(UBaseType_t) { --critical_depth; }

}  // extern "C"
