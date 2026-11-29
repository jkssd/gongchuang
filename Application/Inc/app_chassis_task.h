#ifndef __APP_CHASSIS_TASK_H
#define __APP_CHASSIS_TASK_H

/* 定位任务：5ms 周期调用 base_pose_poll()，维护 IMU 航向和 OPS 坐标。
   原工程在 main() 主循环里做同样的事（base_pose_poll + HAL_Delay(1)）。 */
void APP_PoseTask(void *argument);

/* 导航任务：跑图流程（标定、goto_xy、turn_to_head 等）。
   原工程直接在 main() 里顺序调用，这里放到独立任务避免阻塞定位。 */
void APP_NavTask(void *argument);

#endif /* __APP_CHASSIS_TASK_H */
