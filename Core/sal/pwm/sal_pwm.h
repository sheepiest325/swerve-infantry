#pragma once
#include "tim.h"
#include "xTools.hpp"
#include <vector>

namespace sal {

    class PwmInstance {
    public:
        using PwmPtr = PwmInstance*;

        struct PwmConfig {
            TIM_HandleTypeDef *handle  = nullptr;
            uint32_t           channel = 0;
        };

    private:
        static std::vector<PwmPtr> instance_list_;

        TIM_HandleTypeDef *handle_;
        uint32_t           channel_;

    public:
        PwmInstance(const PwmConfig &config);
        ~PwmInstance() = default;

        void Start();
        void Stop();
        void SetCompare(uint32_t compare);
        void SetDutyCycle(float duty);
        /// 设置自动重装值 ARR (计数周期 = period + 1 个定时器 tick), 用于改 PWM 频率
        void SetPeriod(uint32_t period);
    };

} // namespace sal
