#pragma once

void CommTaskStart();

/// 双板通信在线 (CanComm 的 Daemon 状态). 单板上恒为 false
bool CommIsOnline();
