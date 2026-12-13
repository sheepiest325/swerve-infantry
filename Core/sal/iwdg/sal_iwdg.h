#pragma once

#include <cstdint>

namespace sal {

/**
 * @brief 独立看门狗 (IWDG). 直接写寄存器, 不依赖 HAL 的 IWDG 模块.
 *
 * IWDG 用 LSI 计数, 一旦启动只能靠复位停下; 超时没喂狗就整片复位.
 * 调试器暂停内核时看门狗随之冻结 (Start 里设置 DBGMCU), 断点调试不会被复位.
 *
 * 用法: Start<最短超时 ms>() 一次, 之后周期调用 Feed().
 */
class Iwdg {
public:
    Iwdg() = delete;

    /// LSI 频率上限 (STM32F405/407 数据手册 DS8626, LSI oscillator characteristics: 17 ~ 47 kHz, 典型 32 kHz).
    /// 按上限算重载值, 任何一片芯片上实际超时都不短于要求值; LSI 在 17 kHz 时实际超时约为要求值的 2.76 倍.
    static constexpr uint32_t LSI_MAX_HZ = 47000;

    struct Setting {
        uint8_t  prescaler_code;  // IWDG_PR: 分频 = 4 << prescaler_code, 取值 0 ~ 6
        uint16_t reload;          // IWDG_RLR: 12 位, 超时 = 分频 × (reload + 1) / f_LSI
    };

    /// 能保证超时不短于 min_timeout_ms 的最小分频及对应重载值. 7 档分频都装不下时返回 prescaler_code = 7.
    static constexpr Setting SettingFor(uint32_t min_timeout_ms) {
        for (uint8_t code = 0; code <= 6; ++code) {
            const uint64_t divider = 4ULL << code;
            const uint64_t ticks = (uint64_t{min_timeout_ms} * LSI_MAX_HZ + 1000 * divider - 1) / (1000 * divider);
            if (ticks >= 1 && ticks <= 4096)
                return {code, static_cast<uint16_t>(ticks - 1)};
        }
        return {7, 0};
    }

    /**
     * @brief 启动看门狗. 只调一次; 等预分频和重载寄存器生效后返回, 并先喂一次.
     *
     * 寄存器 50 ms 内没生效 (LSI 没起振) 时 DEBUG_DEADLOCK.
     */
    template <uint32_t MIN_TIMEOUT_MS>
    static void Start() {
        static_assert(MIN_TIMEOUT_MS > 0, "看门狗超时必须大于 0");
        constexpr Setting setting = SettingFor(MIN_TIMEOUT_MS);
        static_assert(setting.prescaler_code <= 6, "超时超出 IWDG 范围 (最大分频 256、重载 4096 计数)");
        StartWith(setting);
    }

    /// 喂狗: 计数器重装为 reload.
    static void Feed();

private:
    static void StartWith(Setting setting);
};

}  // namespace sal
