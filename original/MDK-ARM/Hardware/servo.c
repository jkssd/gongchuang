#include "servo.h"


//-------------------------------------------------------------------------------------------------------------------
//  @brief              设置车盘舵机目标角度
//  @return            /
//  @param             angle 目标角度（°）
//  @Sample usage:     servo_zhuan_pan(angle);
//------------------------------------------------------------------------------------------------------------------
void servo_zhuan_pan(int32_t angle)
{
    if (angle < 0)
    {
        angle = 0;
    }
    if (angle > 270)
    {
        angle = 270;
    }

    uint16_t pulse_us = 500 + (uint16_t)(angle * 2000 / 270);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pulse_us);
}
//-------------------------------------------------------------------------------------------------------------------
//  @brief              设置爪子 PWM 舵机目标角度
//  @return            /
//  @param             angle 目标角度（°）
//  @Sample usage:     servo_zhua_zi(angle);
//------------------------------------------------------------------------------------------------------------------
void servo_zhua_zi(int32_t angle)
{
    if (angle < -90)
    {
        angle = -90;
    }
    if (angle > 90)
    {
        angle = 90;
    }

    uint16_t pulse_us = 500 + (uint16_t)((angle + 90) * 2000 / 180);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pulse_us);
}
