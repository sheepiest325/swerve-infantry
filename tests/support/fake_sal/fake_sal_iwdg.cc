// 宿主机上没有看门狗: daemon_task 启动和喂狗都不做事. 看门狗行为只能上板验证
#include "sal_iwdg.h"

namespace sal {

void Iwdg::StartWith(Setting) {}
void Iwdg::Feed() {}

}  // namespace sal
