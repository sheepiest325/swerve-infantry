#pragma once
// 假 SEGGER_RTT.h: 供宿主机单测编译 Core/sal/log/log.cc (测 Float2Str / 满足 DEBUG_DEADLOCK 符号)
#include <stdarg.h>

inline void SEGGER_RTT_Init(void) {}
inline int SEGGER_RTT_vprintf(unsigned, const char*, va_list*) { return 0; }
