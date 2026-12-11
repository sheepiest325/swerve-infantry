#include "sal_can.h"
#include "FreeRTOS.h"
#include "task.h"

#include "xTools.hpp"
namespace sal
{
    // 为静态成员变量分配内存
    CanInstance *CanInstance::instance_[CAN_DEV_NUM][MAX_INSTANCES_PER_BUS] = {};
    uint8_t CanInstance::instance_cnt_[CAN_DEV_NUM] = {};
    CanInstance::TxQueue CanInstance::tx_queue_[CAN_DEV_NUM]{};
    uint32_t CanInstance::tx_drop_cnt_[CAN_DEV_NUM] = {};
    uint8_t CanInstance::can1_filter_idx_ = 0;
    uint8_t CanInstance::can2_filter_idx_ = 14;

    CanInstance::CanInstance(const CanConfig &config)
    {
        // sanity check
        if (config.handle == nullptr)
            DEBUG_DEADLOCK("[sal::CanInstance] handle is nullptr");
        if (config.tx_id > 0x7FF || config.rx_id > 0x7FF || config.tx_id == config.rx_id || !config.tx_id || !config.rx_id)
            DEBUG_DEADLOCK("[sal::CanInstance] invalid id");
        if (config.rx_cbk == nullptr)
            LOGINFO("[sal::CanInstance] rx_cbk is nullptr, ru sure bout this?");

        handle_ = config.handle;
        tx_id_ = config.tx_id;
        rx_id_ = config.rx_id;
        rx_cbk_ = config.rx_cbk;

        const uint8_t bus = BusIndex(handle_);
        for (uint8_t i = 0; i < instance_cnt_[bus]; ++i)
        {
            if (instance_[bus][i]->rx_id_ == rx_id_)
                DEBUG_DEADLOCK("[sal::CanInstance] duplicate rx_id on same CAN bus");
        }

        if (can1_filter_idx_ == 0 && can2_filter_idx_ == 14)
            CanServiceInit(); // 注册第一个实例前初始化CAN服务
        CanAddFilter();       // 过滤器用完时在这里停住, 所以下面的实例表不会写越界

        // 接收中断此时可能已打开、正在遍历实例表: 先写表项再加计数
        const UBaseType_t mask = taskENTER_CRITICAL_FROM_ISR();
        instance_[bus][instance_cnt_[bus]] = this;
        ++instance_cnt_[bus];
        taskEXIT_CRITICAL_FROM_ISR(mask);
    }

    bool CanInstance::CanTransmit(const CanMsg &msg)
    {
        // 帧长是调用方代码里的常量, 超过 8 是代码错误
        if (msg.len > MX_CAN_MSG_LEN)
            DEBUG_DEADLOCK("[sal::CanInstance] tx frame len > 8");

        CanMsg frame = msg;
        if (frame.std_id == 0)
            frame.std_id = tx_id_;

        const uint8_t bus = BusIndex(handle_);
        const UBaseType_t mask = taskENTER_CRITICAL_FROM_ISR();
        // 先把积压帧尽量装进空闲邮箱: 保证先来先发, 也能在邮箱刚空出时腾出队列位置避免误丢帧
        FillMailboxes(handle_);
        bool sent_or_queued = false;
        if (tx_queue_[bus].Empty() && TryLoadMailbox(handle_, frame))
        {
            sent_or_queued = true;
        }
        else
        {
            sent_or_queued = tx_queue_[bus].Push(frame);
            if (!sent_or_queued)
                ++tx_drop_cnt_[bus];
        }
        taskEXIT_CRITICAL_FROM_ISR(mask);
        return sent_or_queued;
    }

    uint8_t CanInstance::BusIndex([[maybe_unused]] const CAN_HandleTypeDef *handle)
    {
#ifdef CAN2
        return handle->Instance == CAN1 ? 0 : 1;
#else
        return 0;
#endif
    }

    void CanInstance::CanServiceInit()
    {
        // 发送队列和实例表靠屏蔽到 configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 来和 CAN 中断互斥:
        // 发送完成中断读写发送队列, 接收中断遍历实例表, 接收回调里也可能调用 CanTransmit.
        // 这些中断的优先级数值都不能比它小, 否则屏蔽不住 (Src/can.c 里都是 5)
        constexpr IRQn_Type CAN_IRQS[] = {
            CAN1_TX_IRQn, CAN1_RX0_IRQn, CAN1_RX1_IRQn,
#ifdef CAN2
            CAN2_TX_IRQn, CAN2_RX0_IRQn, CAN2_RX1_IRQn,
#endif
        };
        for (const IRQn_Type irq : CAN_IRQS)
        {
            if (NVIC_GetPriority(irq) < configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY)
                DEBUG_DEADLOCK("[sal::CanInstance] CAN IRQ priority above FreeRTOS max syscall priority");
        }

#ifndef CAN2
        HAL_CAN_Start(&hcan);
        HAL_CAN_ActivateNotification(&hcan, CAN_IT_TX_MAILBOX_EMPTY);
        HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
        HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO1_MSG_PENDING);
#else
        HAL_CAN_Start(&hcan1);
        HAL_CAN_ActivateNotification(&hcan1, CAN_IT_TX_MAILBOX_EMPTY);
        HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
        HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO1_MSG_PENDING);
        HAL_CAN_Start(&hcan2);
        HAL_CAN_ActivateNotification(&hcan2, CAN_IT_TX_MAILBOX_EMPTY);
        HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING);
        HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO1_MSG_PENDING);
#endif // 兼容双CAN MCU
    }

    void CanInstance::CanAddFilter()
    {
        CAN_FilterTypeDef filter_cfg;
        // bank0-13给can1用,14-27给can2用,当只有can1时,SlaveStartFilterBank参数无效,且只有14个过滤器,都归CAN1使用
        // 当前仅加入标准帧的过滤器,且仅使用每个filter的低16位,最多注册28个规则(28个instance)
        // 实际上若使用16位模式,每个filter支持2个规则,最多注册2*28=56个规则,若要增加filter数量,同时可以使用FilterIdHigh和FilterMaskIdHigh/FilterMaskIdLow
        // 具体请查阅对应型号STM32的参考手册
        filter_cfg.FilterMode = CAN_FILTERMODE_IDLIST;                              // 使用id list模式,即只有将rxid添加到过滤器中才会接收到,其他报文会被过滤
        filter_cfg.FilterScale = CAN_FILTERSCALE_16BIT;                             // 使用16位id模式,这里只用到了低16位(FilterIdHigh没有用到)
        filter_cfg.FilterFIFOAssignment = rx_id_ & 1 ? CAN_RX_FIFO0 : CAN_RX_FIFO1; // 奇数id的模块会被分配到FIFO0,偶数id的模块会被分配到FIFO1
        filter_cfg.FilterIdLow = rx_id_ << 5;                                       // 过滤器寄存器的低16位,因为使用STDID,所以只有最低11位有效,高5位要填0
        // 16位IDLIST模式下四个寄存器是4个独立的ID槽位, 未用槽位必须显式填充,
        // 否则栈上垃圾值会额外放行3个随机ID; 统一填充为rx_id (重复匹配无副作用)
        filter_cfg.FilterIdHigh = rx_id_ << 5;
        filter_cfg.FilterMaskIdLow = rx_id_ << 5;
        filter_cfg.FilterMaskIdHigh = rx_id_ << 5;
        filter_cfg.FilterActivation = CAN_FILTER_ENABLE;                            // 启用过滤器
        filter_cfg.SlaveStartFilterBank = 14;                                       // 从第14个过滤器开始配置从机过滤器(在STM32的BxCAN控制器中CAN2是CAN1的从机)

        // 有can2的时候,can1和can2的过滤器分开配置; 单CAN芯片全部bank归CAN1
#ifdef CAN2
        filter_cfg.FilterBank = BusIndex(handle_) == 0 ? (can1_filter_idx_++) : (can2_filter_idx_++);
#else
        filter_cfg.FilterBank = can1_filter_idx_++;
#endif

        // 自增后的idx等于已消耗的bank数: CAN1可用bank 0-13共14个, CAN2可用bank 14-27共14个
        if (can1_filter_idx_ > 14)
            DEBUG_DEADLOCK("[sal::CanInstance] too many instances in CAN1");
        if (can2_filter_idx_ > 28)
            DEBUG_DEADLOCK("[sal::CanInstance] too many instances in CAN2");

        HAL_CAN_ConfigFilter(handle_, &filter_cfg);
    }

    bool CanInstance::TryLoadMailbox(CAN_HandleTypeDef *hcan, CanMsg &frame)
    {
        if (HAL_CAN_GetTxMailboxesFreeLevel(hcan) == 0)
            return false;
        CAN_TxHeaderTypeDef header{};
        header.StdId = frame.std_id;
        header.IDE = CAN_ID_STD;
        header.RTR = CAN_RTR_DATA;
        header.DLC = frame.len;
        uint32_t mailbox = 0;
        return HAL_CAN_AddTxMessage(hcan, &header, frame.data, &mailbox) == HAL_OK;
    }

    void CanInstance::FillMailboxes(CAN_HandleTypeDef *hcan)
    {
        TxQueue &queue = tx_queue_[BusIndex(hcan)];
        while (!queue.Empty())
        {
            // 有空邮箱时 HAL 只在外设没启动时拒绝; 帧留在队首, 下一次发送或发送完成中断时再装
            if (!TryLoadMailbox(hcan, queue.Front()))
                return;
            queue.Pop();
        }
    }

    void CanInstance::CanTxFinishCallback(CAN_HandleTypeDef *hcan)
    {
        const UBaseType_t mask = taskENTER_CRITICAL_FROM_ISR();
        FillMailboxes(hcan);
        taskEXIT_CRITICAL_FROM_ISR(mask);
    }

    /**
     * @brief rxfifo回调函数,用于处理接收到的消息
     *
     * @param hcan 消息来自哪一个can设备
     * @param fifo 消息来自哪一个fifo
     *
     * @todo 考虑替换HAL_CAN_GetRxMessage(),自己实现直接读取寄存器获取接收id,避免二次复制data
     */
    void CanInstance::CanFifoxCallback(CAN_HandleTypeDef *hcan, uint32_t fifo)
    {
        // 临时变量,用于存储接收到的消息
        uint8_t rx_tmp[8] = {0};
        CAN_RxHeaderTypeDef rx_header_tmp;
        HAL_CAN_GetRxMessage(hcan, fifo, &rx_header_tmp, rx_tmp);
        // 经典CAN的DLC字段在总线上可为9~15(语义仍是8字节), HAL原样返回,
        // 不钳制会导致memcpy越界读写
        uint8_t len = rx_header_tmp.DLC > 8 ? 8 : rx_header_tmp.DLC;

        const uint8_t bus = BusIndex(hcan);
        for (uint8_t i = 0; i < instance_cnt_[bus]; ++i)
        {
            const CanInstance *instance = instance_[bus][i];
            if (instance->rx_id_ == rx_header_tmp.StdId)
            {
                if (instance->rx_cbk_)
                    instance->rx_cbk_(rx_tmp, len);
                return;
            }
        }
    }

} // !sal

// extern "C" 转发: 覆盖 HAL __weak 符号, 转发到 namespace sal 内的实现
extern "C" {
void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *hcan) {
    sal::CanInstance::CanTxFinishCallback(hcan);
}
void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *hcan) {
    sal::CanInstance::CanTxFinishCallback(hcan);
}
void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *hcan) {
    sal::CanInstance::CanTxFinishCallback(hcan);
}
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan) {
    sal::CanInstance::CanFifoxCallback(hcan, CAN_RX_FIFO0);
}
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan) {
    sal::CanInstance::CanFifoxCallback(hcan, CAN_RX_FIFO1);
}
}
