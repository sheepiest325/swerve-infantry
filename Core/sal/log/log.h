#ifndef _BSP_LOG_H
#define _BSP_LOG_H

// SEGGER RTT 日志后端 (实现见 log.cc; 不支持 %f, 浮点数先用 Float2Str 转换)

void BSPLogInit();
int PrintLog(const char *fmt, ...);
void Float2Str(char *str, float va);

#define LOG_CLEAR()

#if DISABLE_LOG_SYSTEM
#define LOG(format, ...)
#define LOGINFO(format, ...)
#define LOGWARNING(format, ...)
#define LOGERROR(format, ...)
#else
#define LOG(format, ...)        PrintLog(format "\r\n", ##__VA_ARGS__)
#define LOGINFO(format, ...)    PrintLog("[I] " format "\r\n", ##__VA_ARGS__)
#define LOGWARNING(format, ...) PrintLog("[W] " format "\r\n", ##__VA_ARGS__)
#define LOGERROR(format, ...)   PrintLog("[E] " format "\r\n", ##__VA_ARGS__)
#endif

#endif
