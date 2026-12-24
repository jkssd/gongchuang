#ifndef GLOBAL_VAR_H
#define GLOBAL_VAR_H

#include <stdint.h>

/* 爪子开合状态值（tower_task.c claw_set 等在用） */
#define open   1
#define close  0

/* 任务码（visual.c 里定义，见 visual.h 的协议说明）
   batch1_color: 第一批颜色顺序(1红2黄3蓝4绿5黑6浅蓝)
   batch1_ring:  第一批放置圆环号(1/2/3)
   batch2_color: 第二批颜色顺序
   batch2_ring:  第二批放置圆环号 */
extern uint8_t batch1_color[3];
extern uint8_t batch1_ring[3];
extern uint8_t batch2_color[3];
extern uint8_t batch2_ring[3];

/* 抓/放流程成功次数(visual.c定义，屏幕page0.t0.txt合并显示) */
extern uint8_t catch_ok_count;
extern uint8_t place_ok_count;

#endif
