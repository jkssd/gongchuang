#ifndef __APP_CHASSIS_TASK_H
#define __APP_CHASSIS_TASK_H

/* 定位任务：5ms 周期调用 base_pose_poll()，维护 IMU 航向和 OPS 坐标。
   原工程在 main() 主循环里做同样的事（base_pose_poll + HAL_Delay(1)）。 */
void APP_PoseTask(void *argument);

/* 显示任务：串口屏 t0/t1 刷新，独立任务，跑图阻塞时屏幕不卡。 */
void APP_NavTask(void *argument);

/* 跑图任务：按原工程 chusai_run() 的 9 个工作阶段移动，
   阶段内连续走点，只在有效工作位停 10 秒。 */
void APP_MapTask(void *argument);

/* 塔吊任务：上电回零+调转，之后待命 */
void APP_TowerTask(void *argument);

#endif /* __APP_CHASSIS_TASK_H */
