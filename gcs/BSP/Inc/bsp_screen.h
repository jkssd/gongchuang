#ifndef __BSP_SCREEN_H
#define __BSP_SCREEN_H

#include <stdint.h>

/* 淘晶驰串口屏：ASCII 指令 + 原始 FF FF FF 结束符。
   1 = 发送成功，0 = 失败。 */
uint8_t BSP_SCREEN_SendCmd(const char *cmd);

/* Pump one command. code is NULL until the 12 digits are locked. */
int BSP_SCREEN_ShowTask(const uint8_t *code,unsigned gets,unsigned puts);

#endif /* __BSP_SCREEN_H */
