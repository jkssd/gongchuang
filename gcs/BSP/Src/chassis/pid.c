#include "pid.h"

//-------------------------------------------------------------------------------------------------------------------
//  @brief              设置 PID 增益和限幅并初始化状态
//  @return            /
//  @param             p 待初始化的 PID 实例
//  @param             kp 比例增益
//  @param             ki 积分增益
//  @param             kd 微分增益
//  @param             int_max 积分限幅
//  @param             out_max 输出限幅
//  @Sample usage:     pid_init(p, kp, ki, kd, int_max, out_max);
//------------------------------------------------------------------------------------------------------------------
void pid_init(PID *p, float kp, float ki, float kd, float int_max, float out_max)
{
    p->kp      = kp;
    p->ki      = ki;
    p->kd      = kd;
    p->int_max = int_max;
    p->out_max = out_max;
    pid_reset(p);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              清除 PID 积分和上次误差
//  @return            /
//  @param             p 待清零的 PID 实例
//  @Sample usage:     pid_reset(p);
//------------------------------------------------------------------------------------------------------------------
void pid_reset(PID *p)
{
    p->err_last = 0.0f;
    p->integral = 0.0f;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              计算一拍 PID 输出
//  @return            限幅后的输出值
//  @param             p 保存计算状态的 PID 实例
//  @param             err 当前误差
//  @Sample usage:     pid_calc(p, err);
//------------------------------------------------------------------------------------------------------------------
float pid_calc(PID *p, float err)
{
    /* 积分累加 + 限幅（防积分饱和） */
    p->integral += err;
    if (p->integral >  p->int_max)
    {
        p->integral =  p->int_max;
    }
    if (p->integral < -p->int_max)
    {
        p->integral = -p->int_max;
    }

    /* 位置式PID输出 */
    float out = p->kp * err                          /* P：当前误差 */
              + p->ki * p->integral                  /* I：历史累积 */
              + p->kd * (err - p->err_last);         /* D：误差变化率 */
    p->err_last = err;

    /* 输出限幅 */
    if (out >  p->out_max)
    {
        out =  p->out_max;
    }
    if (out < -p->out_max)
    {
        out = -p->out_max;
    }
    return out;
}
