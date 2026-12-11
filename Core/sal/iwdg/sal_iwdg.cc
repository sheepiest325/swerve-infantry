#include "sal_iwdg.h"
#include "main.h"
#include "sal_dwt.h"
#include "xTools.hpp"

namespace sal {

namespace {
// IWDG_KR 键值 (RM0090, IWDG_KR 寄存器说明)
constexpr uint32_t KEY_RELOAD       = 0xAAAA;
constexpr uint32_t KEY_WRITE_ACCESS = 0x5555;
constexpr uint32_t KEY_START        = 0xCCCC;
// PR / RLR 写入后要同步到 LSI 时钟域才生效, 期间 SR 的 PVU / RVU 置位; 50 ms 内没清零按 LSI 没起振处理
constexpr float REGISTER_UPDATE_TIMEOUT_MS = 50.0f;
}  // namespace

// IWDG、DBGMCU 是 CMSIS 把外设寄存器地址转成指针的宏, 整数转指针是访问寄存器的唯一方式
// NOLINTBEGIN(performance-no-int-to-ptr)
void Iwdg::StartWith(Setting setting) {
    DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP;

    // 顺序同 HAL_IWDG_Init: 先启动 (硬件随之打开 LSI), 再解锁写 PR / RLR
    IWDG->KR  = KEY_START;
    IWDG->KR  = KEY_WRITE_ACCESS;
    IWDG->PR  = setting.prescaler_code;
    IWDG->RLR = setting.reload;

    const float start_ms = DwtInstance::DwtGetTimeline_ms();
    while (IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) {
        if (DwtInstance::DwtGetTimeline_ms() - start_ms > REGISTER_UPDATE_TIMEOUT_MS)
            DEBUG_DEADLOCK("[sal::Iwdg] PR/RLR not updated, LSI not running?");
    }
    IWDG->KR = KEY_RELOAD;
}

void Iwdg::Feed() {
    IWDG->KR = KEY_RELOAD;
}
// NOLINTEND(performance-no-int-to-ptr)

}  // namespace sal
