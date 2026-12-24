#ifndef __PID_H
#define __PID_H

/* ============================================================
   通用PID控制器（位置式）

   用法：
     PID p;
     pid_init(&p, 1.8f, 0.0f, 0.0f, 100, 80);   // Kp Ki Kd 积分限幅 输出限幅
     out = pid_calc(&p, 误差);                  // 每个控制周期算一次
     pid_reset(&p);                              // 重新开始时清积分

   调参建议：
     先纯P（Ki=Kd=0）调到基本能收敛；
     静差大再加一点Ki；抖了再减Kp或加一点Kd。
============================================================ */

typedef struct {
    float kp, ki, kd;       /* 三个增益 */
    float err_last;         /* 上次误差（算D用） */
    float integral;         /* 误差积分累加 */
    float int_max;          /* 积分限幅（防饱和） */
    float out_max;          /* 输出限幅 */
} PID;

void  pid_init(PID *p, float kp, float ki, float kd, float int_max, float out_max);
void  pid_reset(PID *p);
float pid_calc(PID *p, float err);    /* 传入误差，返回控制量(已限幅) */

#endif
