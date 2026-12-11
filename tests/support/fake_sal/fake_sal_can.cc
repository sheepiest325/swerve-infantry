// 链接期替换 sal_can.cc 的假实现: 发送进记录表, 接收由测试注入
// 成员函数在此定义, 因而拥有私有成员访问权, 借此把注入通道登记到测试注册表
#include "sal_can.h"

#include "fake_sal_test_api.hpp"

#include <cstring>
#include <functional>
#include <vector>

namespace {

struct FakeCanEntry {
    CAN_HandleTypeDef* handle;
    uint32_t rx_id;
    std::function<void(const uint8_t*, uint8_t)> inject;
};

std::vector<FakeCanEntry>& Registry() {
    static std::vector<FakeCanEntry> r;
    return r;
}

}  // namespace

namespace test {

void InjectCanRx(CAN_HandleTypeDef* hcan, uint32_t std_id, const uint8_t (&data)[8]) {
    for (auto& e : Registry())
        if (e.handle == hcan && e.rx_id == std_id) e.inject(data, 8);
}

}  // namespace test

namespace sal {

// 配置检查与 sal_can.cc 保持一致 (改那边时同步改这里), 让数据流测试也能发现
// 板型组装里的 CAN 配置冲突
CanInstance::CanInstance(const CanConfig& config)
    : handle_(config.handle),
      tx_id_(config.tx_id),
      rx_id_(config.rx_id),
      rx_cbk_(config.rx_cbk) {
    if (handle_ == nullptr) test::FakeSalConfigError("[sal::CanInstance] handle is nullptr");
    if (tx_id_ > 0x7FF || rx_id_ > 0x7FF || tx_id_ == rx_id_ || !tx_id_ || !rx_id_)
        test::FakeSalConfigError("[sal::CanInstance] invalid id");

    uint8_t same_bus = 0;
    for (const auto& e : Registry()) {
        if (BusIndex(e.handle) != BusIndex(handle_)) continue;
        if (e.rx_id == rx_id_) test::FakeSalConfigError("[sal::CanInstance] duplicate rx_id on same CAN bus");
        ++same_bus;
    }
    // 真实实现里每个实例占一个过滤器组, 每条总线 14 组
    if (same_bus >= MAX_INSTANCES_PER_BUS)
        test::FakeSalConfigError("[sal::CanInstance] too many instances on one CAN bus");

    Registry().push_back({handle_, rx_id_, [this](const uint8_t* data, uint8_t len) {
        if (rx_cbk_) rx_cbk_(data, len);
    }});
}

bool CanInstance::CanTransmit(const CanMsg& msg) {
    if (msg.len > MX_CAN_MSG_LEN) test::FakeSalConfigError("[sal::CanInstance] tx frame len > 8");
    test::CanFrame f{handle_, msg.std_id ? msg.std_id : tx_id_, {}};
    std::memcpy(f.data, msg.data, 8);
    test::SentCanFrames().push_back(f);
    return true;
}

uint8_t CanInstance::BusIndex(const CAN_HandleTypeDef* handle) {
    return handle->Instance == CAN1 ? 0 : 1;
}

}  // namespace sal
