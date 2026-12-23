#ifndef __MAP_CONTOL_H
#define __MAP_CONTOL_H

#include <math.h>
#include "Base_motor.h"
#include "bsp_imu.h"

extern float car_x;
extern float car_y;
extern float car_rad;

/* 陀螺仪航向更新 */
void upd_pos_yaw(void);

/* A* 网格路径导航接口（备选） */
uint8_t is_arrived_at_current_block(void);
void    tick_navigation_control(void);
void    update_navigation_path(int new_path[][2], int new_len);

#endif
