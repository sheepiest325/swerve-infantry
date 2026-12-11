#pragma once

#ifdef __cplusplus
extern "C" {
#endif

void RefereeInit();
void VideoLinkInit();

#ifdef __cplusplus
}
#endif

/// 本板裁判系统常规链路在线. 云台板没有常规链路, 恒为 false
bool RefereeIsOnline();
