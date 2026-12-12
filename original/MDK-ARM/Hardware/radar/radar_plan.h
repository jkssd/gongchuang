#ifndef __RADAR_PLAN_H
#define __RADAR_PLAN_H

#include "radar_client.h"
#include <stdint.h>

/* 注册回调表（HELLO/state/persisted/grid/path/error），main.c 在 RadarClient_Init 前调一次 */
void Radar_Plan_InitCallbacks(radar_client_callbacks_t *callbacks);

/* 阻塞扫全图+规划+填路径：调一次等返回
   start/goal: 雷达方格编号 0~24（启停区2=4, 原料区=22, 暂存区=10）
   返回: 路径长度>0=成功 0=失败
   完成后路径已填进 update_navigation_path()，主循环调 tick_navigation_control() 即可走 */
int  Radar_Startup_Plan(uint8_t start, uint8_t goal);

#endif
