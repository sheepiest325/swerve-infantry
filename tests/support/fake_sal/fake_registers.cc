// 假外设句柄/假寄存器的唯一定义 + 跨 fake 模块的公共测试工具
#include "can.h"
#include "main.h"
#include "usart.h"

#include "fake_sal_test_api.hpp"

#include <cstdio>
#include <cstdlib>

extern "C" {
FakeDwtType       fake_dwt{};
FakeCoreDebugType fake_core_debug{};

UART_HandleTypeDef huart1{1};
UART_HandleTypeDef huart3{3};
UART_HandleTypeDef huart6{6};

CAN_TypeDef fake_can1_regs{};
CAN_TypeDef fake_can2_regs{};

CAN_HandleTypeDef hcan1{1, CAN1};
CAN_HandleTypeDef hcan2{2, CAN2};
}

namespace test {

std::vector<UartPacket>& SentUartPackets() {
    static std::vector<UartPacket> v;
    return v;
}

std::vector<CanFrame>& SentCanFrames() {
    static std::vector<CanFrame> v;
    return v;
}

void AdvanceTimeMs(uint32_t ms) { fake_dwt.CYCCNT += ms * 168000u; }

void ResetFakeRecords() {
    SentUartPackets().clear();
    SentCanFrames().clear();
}

void FakeSalConfigError(const char* msg) {
    std::fprintf(stderr, "%s\n", msg);
    std::abort();
}

}  // namespace test
