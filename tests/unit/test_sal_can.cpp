// 直接测 Core/sal/can/sal_can.cc, HAL 由 fake_hal_can.cc 模拟 (3 个发送邮箱 + 接收 FIFO)
#include <gtest/gtest.h>

#include "sal_can.h"
#include "fake_hal_can.hpp"

#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>

// DEBUG_DEADLOCK 在 PrintLog 里循环打 "[E] ..."; 这里遇到 [E] 直接退出进程, 死亡测试据此判断停机
int PrintLog(const char* fmt, ...) {
    if (std::strncmp(fmt, "[E]", 3) != 0)
        return 0;
    va_list args;
    va_start(args, fmt);
    std::vfprintf(stderr, fmt, args);
    va_end(args);
    std::abort();
}

namespace {

namespace hal = test::hal_can;

sal::CanInstance::CanConfig Config(CAN_HandleTypeDef* handle, uint32_t tx_id, uint32_t rx_id) {
    sal::CanInstance::CanConfig cfg{};
    cfg.handle = handle;
    cfg.tx_id  = tx_id;
    cfg.rx_id  = rx_id;
    return cfg;
}

// 实例会登记进 SAL 的静态实例表, 接收中断遍历这张表; 和固件里一样只建不删
sal::CanInstance& Make(const sal::CanInstance::CanConfig& cfg) { return *new sal::CanInstance(cfg); }

sal::CanMsg Msg(uint8_t tag) {
    sal::CanMsg m{};
    m.data[0] = tag;
    return m;
}

TEST(SalCan, FrameQueuedWhileNothingInFlightIsStillSent) {
    // 队首帧没装进邮箱、硬件上也没有在发的帧时, 后面再发送要把队列里的帧补发出去.
    // 这里让 HAL 拒绝一次来造出这个状态; 实车上同样的状态来自发送完成中断插在 "判断队列空" 和 "入队" 之间
    hal::SetFreeMailboxes(&hcan1, 3);
    sal::CanInstance& ins = Make(Config(&hcan1, 0x100, 0x101));
    hal::Sent().clear();

    hal::FailNextAddTx();
    ins.CanTransmit(Msg(1));
    ins.CanTransmit(Msg(2));

    ASSERT_EQ(hal::Sent().size(), 2u);
    EXPECT_EQ(hal::Sent()[0].data[0], 1);
    EXPECT_EQ(hal::Sent()[1].data[0], 2);
}

TEST(SalCan, FillsThreeMailboxesThenRefillsInOrderOnCompletion) {
    hal::SetFreeMailboxes(&hcan1, 3);
    sal::CanInstance& ins = Make(Config(&hcan1, 0x110, 0x111));
    hal::Sent().clear();

    for (uint8_t tag = 1; tag <= 5; ++tag)
        EXPECT_TRUE(ins.CanTransmit(Msg(tag)));
    ASSERT_EQ(hal::Sent().size(), 3u);  // 邮箱满, 后两帧在队列里

    hal::CompleteOneMailbox(&hcan1);
    hal::CompleteOneMailbox(&hcan1);
    ASSERT_EQ(hal::Sent().size(), 5u);
    for (uint8_t i = 0; i < 5; ++i) {
        EXPECT_EQ(hal::Sent()[i].data[0], i + 1) << "frame " << int(i);
        EXPECT_EQ(hal::Sent()[i].std_id, 0x110u);
        EXPECT_GT(hal::Sent()[i].critical_depth, 0) << "邮箱要在屏蔽 CAN 中断时写";
    }
}

TEST(SalCan, FrameStdIdAndLenOverrideInstanceDefaults) {
    hal::SetFreeMailboxes(&hcan2, 3);
    sal::CanInstance& ins = Make(Config(&hcan2, 0x120, 0x121));
    hal::Sent().clear();

    sal::CanMsg m = Msg(7);
    m.std_id = 0x7F0;
    m.len    = 4;
    ins.CanTransmit(m);

    ASSERT_EQ(hal::Sent().size(), 1u);
    EXPECT_EQ(hal::Sent()[0].handle, &hcan2);
    EXPECT_EQ(hal::Sent()[0].std_id, 0x7F0u);
    EXPECT_EQ(hal::Sent()[0].dlc, 4u);
}

TEST(SalCan, FullQueueDropsFrameWithoutWaiting) {
    // 总线没有应答: 3 个邮箱一直占着, 队列满后立即返回 false (旧实现在这里忙等 300 µs)
    hal::SetFreeMailboxes(&hcan1, 0);
    sal::CanInstance& ins = Make(Config(&hcan1, 0x130, 0x131));
    hal::Sent().clear();

    for (int i = 0; i < CAN_TX_FIFO_SIZE; ++i)
        EXPECT_TRUE(ins.CanTransmit(Msg(static_cast<uint8_t>(i))));
    EXPECT_FALSE(ins.CanTransmit(Msg(0xFF)));
    EXPECT_TRUE(hal::Sent().empty());

    // 总线恢复: 排队的帧按顺序发出, 被丢的那帧不在里面
    for (int i = 0; i < CAN_TX_FIFO_SIZE; ++i)
        hal::CompleteOneMailbox(&hcan1);
    ASSERT_EQ(hal::Sent().size(), static_cast<size_t>(CAN_TX_FIFO_SIZE));
    for (int i = 0; i < CAN_TX_FIFO_SIZE; ++i)
        EXPECT_EQ(hal::Sent()[i].data[0], i);
}

TEST(SalCan, FullQueueWithJustFreedMailboxAcceptsFrame) {
    // 邮箱发完时 CAN 中断正被屏蔽 (例如另一个任务在 CanTransmit 的临界区里), 发送完成回调还没跑:
    // 队列是满的, 但已有空邮箱. 这时新帧不能丢, 要先把队首装进邮箱腾出位置
    hal::SetFreeMailboxes(&hcan1, 0);
    sal::CanInstance& ins = Make(Config(&hcan1, 0x190, 0x191));
    hal::Sent().clear();
    for (int i = 0; i < CAN_TX_FIFO_SIZE; ++i)
        ASSERT_TRUE(ins.CanTransmit(Msg(static_cast<uint8_t>(i))));

    hal::SetFreeMailboxes(&hcan1, 1);  // 只空出邮箱, 不调发送完成回调
    EXPECT_TRUE(ins.CanTransmit(Msg(0xAA)));
    ASSERT_EQ(hal::Sent().size(), 1u);
    EXPECT_EQ(hal::Sent()[0].data[0], 0);

    // 新帧排在原有积压帧后面
    for (int i = 0; i < CAN_TX_FIFO_SIZE; ++i)
        hal::CompleteOneMailbox(&hcan1);
    ASSERT_EQ(hal::Sent().size(), static_cast<size_t>(CAN_TX_FIFO_SIZE) + 1);
    for (int i = 0; i < CAN_TX_FIFO_SIZE; ++i)
        EXPECT_EQ(hal::Sent()[i].data[0], i);
    EXPECT_EQ(hal::Sent()[CAN_TX_FIFO_SIZE].data[0], 0xAA);
}

TEST(SalCan, BacklogGoesOutBeforeNewFrameWhenMailboxesFree) {
    // 队列里有积压、邮箱已空 (发送完成回调还没跑) 时再发一帧: 积压帧先装, 新帧不能插到前面
    hal::SetFreeMailboxes(&hcan2, 0);
    sal::CanInstance& ins = Make(Config(&hcan2, 0x1A0, 0x1A1));
    hal::Sent().clear();
    ins.CanTransmit(Msg(1));
    ins.CanTransmit(Msg(2));
    ASSERT_TRUE(hal::Sent().empty());

    hal::SetFreeMailboxes(&hcan2, 3);
    ins.CanTransmit(Msg(3));
    ASSERT_EQ(hal::Sent().size(), 3u);
    EXPECT_EQ(hal::Sent()[0].data[0], 1);
    EXPECT_EQ(hal::Sent()[1].data[0], 2);
    EXPECT_EQ(hal::Sent()[2].data[0], 3);
}

TEST(SalCan, RxCallbackGetsFrameDataOfItsId) {
    uint8_t got[8] = {};
    uint8_t got_len = 0;
    int calls = 0;
    auto cfg = Config(&hcan1, 0x140, 0x141);
    cfg.rx_cbk = [&](const uint8_t* data, uint8_t len) {
        std::memcpy(got, data, 8);
        got_len = len;
        ++calls;
    };
    Make(cfg);

    const uint8_t frame[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    hal::ReceiveFrame(&hcan1, 0x142, frame, 8);  // 别的 ID
    hal::ReceiveFrame(&hcan2, 0x141, frame, 8);  // 别的总线
    EXPECT_EQ(calls, 0);

    hal::ReceiveFrame(&hcan1, 0x141, frame, 8);
    EXPECT_EQ(calls, 1);
    EXPECT_EQ(got_len, 8);
    EXPECT_EQ(std::memcmp(got, frame, 8), 0);

    // 经典 CAN 的 DLC 可以是 9~15, 含义仍是 8 字节
    hal::ReceiveFrame(&hcan1, 0x141, frame, 12);
    EXPECT_EQ(got_len, 8);
}

TEST(SalCanDeath, DuplicateRxIdOnSameBusStops) {
    GTEST_FLAG_SET(death_test_style, "threadsafe");
    EXPECT_DEATH(
        {
            Make(Config(&hcan1, 0x150, 0x151));
            Make(Config(&hcan1, 0x152, 0x151));
        },
        "duplicate rx_id");
}

TEST(SalCan, SameRxIdOnOtherBusIsAllowed) {
    Make(Config(&hcan1, 0x160, 0x161));
    Make(Config(&hcan2, 0x160, 0x161));
    SUCCEED();
}

// 优先级数值小于 configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 的中断屏蔽不住, 发送队列和实例表会被并发改写.
// 第一个实例构造时检查, 每路 CAN 的发送、两个接收中断都查.
// 前提: threadsafe 风格的死亡测试在新进程里只跑这一个用例, SAL 静态实例表为空, Make 的实例就是第一个;
// 换成 fast 风格 (fork 当前进程) 时前面用例建的实例还在, 检查不会再执行
class SalCanIrqPriorityDeath : public testing::TestWithParam<IRQn_Type> {};

TEST_P(SalCanIrqPriorityDeath, StopsWhenAnyCanIrqIsUnmaskable) {
    GTEST_FLAG_SET(death_test_style, "threadsafe");
    EXPECT_DEATH(
        {
            hal::SetIrqPriority(GetParam(), 4);
            Make(Config(&hcan1, 0x170, 0x171));
        },
        "CAN IRQ priority");
}

INSTANTIATE_TEST_SUITE_P(AllCanIrqs, SalCanIrqPriorityDeath,
                         testing::Values(CAN1_TX_IRQn, CAN1_RX0_IRQn, CAN1_RX1_IRQn,
                                         CAN2_TX_IRQn, CAN2_RX0_IRQn, CAN2_RX1_IRQn));

TEST(SalCanDeath, TxFrameLongerThan8Stops) {
    GTEST_FLAG_SET(death_test_style, "threadsafe");
    EXPECT_DEATH(
        {
            sal::CanInstance& ins = Make(Config(&hcan1, 0x180, 0x181));
            sal::CanMsg m = Msg(0);
            m.len = 9;
            ins.CanTransmit(m);
        },
        "len > 8");
}

}  // namespace
