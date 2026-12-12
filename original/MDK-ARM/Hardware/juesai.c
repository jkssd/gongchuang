#include "juesai.h"
#include "start_area.h"
#include "Base_motor.h"
#include "screen.h"

//-------------------------------------------------------------------------------------------------------------------
//  @brief              执行初赛任务路线
//  @return            /
//  @param             /
//  @Sample usage:     chusai_run();
//------------------------------------------------------------------------------------------------------------------
void chusai_run(void)
{
    qi_dian(1035, 1042.5, 90);

    goto_QR();
    goto_raw();
    goto_cujiagong();
    goto_zancun();

    goto_raw_two();
    goto_cujiagong_two();
    goto_zancun_two();
    // 两批任务完成后，按这条路线返回启停区。
    goto_xy_ops(-830, 925, 0, 400, 1, 0);
    goto_xy_ops(1100, 900,0, 0, 0, 0);
    goto_xy_ops(1100, 970,0, 0, 0, 0);

    Motor_Stop();
    screen_show_result();
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              执行决赛 A 路线
//  @return            /
//  @param             /
//  @Sample usage:     juesai_run_A();
//------------------------------------------------------------------------------------------------------------------
void juesai_run_A(void)
{
    qi_dian(1035, -1042.5, 90);

    goto_QR_juesai_A();

    goto_raw_juesai_A();
    HAL_Delay(500);
    goto_cujiagong_A();
    goto_zancun_A();

    goto_raw_juesai_two_A();
    HAL_Delay(500);
    goto_cujiagong_two_A();
    goto_zancun_two_A();
    // 两批任务完成后，按这条路线返回启停区。
    goto_xy_ops(-900, -900, 0, 400, 1, 0);
    goto_xy_ops(1000, -900,0, 0, 0, 0);
    goto_xy_ops(1000, -1100,0, 0, 0, 0);

    Motor_Stop();
    screen_show_result();
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              执行决赛 B 路线
//  @return            /
//  @param             /
//  @Sample usage:     juesai_run_B();
//------------------------------------------------------------------------------------------------------------------
void juesai_run_B(void)
{
    qi_dian(1035, -1042.5, 90);

    goto_QR_juesai_B();
    goto_raw_juesai_B();
    HAL_Delay(300);
    goto_cujiagong_B();
    goto_zancun_B();

    goto_raw_juesai_two_B();
    goto_cujiagong_two_B();
    goto_zancun_two_B();
    // 两批任务完成后，按这条路线返回启停区。
    goto_xy_ops(-900, -840, 0, 400, 1, 0);
    goto_xy_ops(800, -925,0, 0, 0, 0);
    goto_xy_ops(1000, -1100,0, 0, 0, 0);

    Motor_Stop();
    screen_show_result();
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              执行决赛 AB 路线
//  @return            /
//  @param             /
//  @Sample usage:     juesai_run_AB();
//------------------------------------------------------------------------------------------------------------------
void juesai_run_AB(void)
{
    qi_dian(1035, -1042.5, 90);

    goto_QR_juesai();
    goto_raw_juesai();
    goto_cujiagong();
    goto_zancun();

    goto_raw_juesai_two();
    goto_cujiagong_two();
    goto_zancun_two();
    // 两批任务完成后，按这条路线返回启停区。
    goto_xy_ops(-900, -800, 0, 400, 1, 0);
    goto_xy_ops(1000, -925,0, 0, 0, 0);
    goto_xy_ops(1000, -1100,0, 0, 0, 0);

    Motor_Stop();
    screen_show_result();
}