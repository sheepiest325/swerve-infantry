#pragma once
#include "can.h"

#include "xTools.hpp"

#include <cstdint>
#include <functional>

#define MX_CAN_INS_NUM 6   // 单条总线最大负载(由于filter设置,最大为14), 推荐负载率为50%
#define MX_CAN_MSG_LEN 8   // 单帧最大数据长度,单位字节
#define CAN_TX_FIFO_SIZE 8 // 每路总线的发送队列长度,单位帧 (不含已装进 3 个硬件邮箱的帧)

#ifdef CAN2
#define CAN_DEV_NUM 2 // 芯片支持的CAN外设数量(听说有3个CAN的芯片?)
#else
#define CAN_DEV_NUM 1
#endif

namespace sal
{
    // 待发送的一帧
    struct CanMsg
    {
        uint8_t data[8];
        uint8_t len = MX_CAN_MSG_LEN; // 本帧 DLC, 默认 8; 变长帧(如 DM 速度帧 4 字节)按需设置
        uint32_t std_id = 0;          // 本帧发送 StdId; 0 = 用实例默认 tx_id, 非0 = 覆盖(如 DM 使能帧走基础 ID)
    };

    /**
     * @brief 一个 CAN 收发端点: 一个接收 ID + 默认发送 ID
     *
     * 发送: 每路总线一个发送队列, 有空的硬件邮箱就立即装入, 发送完成中断再从队列里补.
     *       硬件按装入顺序发送 (Src/can.c 里 TransmitFifoPriority = ENABLE).
     *       发送队列和实例表只在屏蔽 CAN 中断时读写. 屏蔽用 taskENTER_CRITICAL_FROM_ISR:
     *       任务、中断、调度器启动前都能用, 退出时恢复进入前的屏蔽状态; 所以 CanTransmit 在这几处都能调用.
     * 接收: 接收中断按 StdId 找到实例, 调用它的 rx_cbk.
     * 配置错误 (句柄为空、ID 越界、同一总线接收 ID 重复、过滤器用完) 在构造时停住.
     */
    class CanInstance
    {
    public:
        /// 接收回调, 接收中断里调用. data 指向 8 字节缓冲, 前 len 字节是本帧数据, 回调返回后失效
        using CanRxCallback = std::function<void(const uint8_t *data, uint8_t len)>;

        struct CanConfig
        {
            CAN_HandleTypeDef *handle = nullptr;
            uint32_t tx_id = 0;
            uint32_t rx_id = 0;
            CanRxCallback rx_cbk = nullptr;
        };

        CanInstance(const CanConfig &config);
        ~CanInstance() = default;

        /**
         * @brief 把一帧放进本总线的发送队列, 有空的硬件邮箱时立即装入
         *
         * @return false 队列满, 本帧丢弃并计入 tx_drop_cnt_; 不等待
         *
         * @attention 返回 true 只表示已排队或已装入邮箱, 不代表总线上发送成功
         */
        bool CanTransmit(const CanMsg &msg);

        /// 总线索引: CAN1 为 0, CAN2 为 1
        static uint8_t BusIndex(const CAN_HandleTypeDef *handle);

        // 由 HAL 回调转发, 中断上下文
        static void CanFifoxCallback(CAN_HandleTypeDef *hcan, uint32_t fifo);
        static void CanTxFinishCallback(CAN_HandleTypeDef *hcan);

    private:
        // 启动 CAN 并打开收发中断, 第一个实例注册时调用一次
        static void CanServiceInit();
        // 为本实例的接收 ID 配置过滤器
        void CanAddFilter();
        // 尝试把单帧装入空闲硬件邮箱, 调用方已屏蔽 CAN 中断
        static bool TryLoadMailbox(CAN_HandleTypeDef *hcan, CanMsg &frame);
        // 把队列里的帧依次装进空闲邮箱, 调用方已屏蔽 CAN 中断
        static void FillMailboxes(CAN_HandleTypeDef *hcan);

        // 定长静态发送队列 (零堆分配)
        struct TxQueue
        {
            CanMsg buf[CAN_TX_FIFO_SIZE]{};
            uint8_t head = 0;
            uint8_t tail = 0;
            uint8_t count = 0;

            bool Empty() const { return count == 0; }
            bool Push(const CanMsg &msg)
            {
                if (count >= CAN_TX_FIFO_SIZE)
                    return false;
                buf[tail] = msg;
                tail = static_cast<uint8_t>((tail + 1) % CAN_TX_FIFO_SIZE);
                ++count;
                return true;
            }
            CanMsg &Front() { return buf[head]; }
            void Pop()
            {
                if (count == 0)
                    return;
                head = static_cast<uint8_t>((head + 1) % CAN_TX_FIFO_SIZE);
                --count;
            }
        };

        // 每路总线 14 个过滤器, 一个实例占一个, 所以每路最多 14 个实例
        static constexpr uint8_t MAX_INSTANCES_PER_BUS = 14;
        // 按总线存所有实例, 接收中断遍历它; 只在调度器启动前增加
        static CanInstance *instance_[CAN_DEV_NUM][MAX_INSTANCES_PER_BUS];
        static uint8_t instance_cnt_[CAN_DEV_NUM];
        static TxQueue tx_queue_[CAN_DEV_NUM];
        // 队列满丢弃的帧数, 总线没有应答或负载过高时增长; 没有读取方, 调试时在调试器里看
        static uint32_t tx_drop_cnt_[CAN_DEV_NUM];
        // 下一个可用的过滤器编号: CAN1 用 0~13, CAN2 用 14~27
        static uint8_t can1_filter_idx_, can2_filter_idx_;

        CAN_HandleTypeDef *handle_;
        uint32_t tx_id_;
        uint32_t rx_id_;
        CanRxCallback rx_cbk_;
    };
}
