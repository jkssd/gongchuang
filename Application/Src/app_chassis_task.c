/* APP 层：底盘定位与导航任务
   对应原工程 main() 里的作用：
     while (1) { base_pose_poll(); HAL_Delay(1); }
   这里拆成两个任务：
     PoseTask —— 5ms 固定周期，只做定位（IMU 航向 + 测量轮 SE(2) 解算）
     NavTask  —— 屏幕显示 + 后续跑图，允许阻塞，不会拖慢定位
   两者通过 ops_x / ops_y 共享状态，PoseTask 独占 I2C 读取。 */
#include "app_chassis_task.h"
#include "Base_motor.h"
#include "ops.h"
#include "bsp_imu.h"
#include "bsp_screen.h"
#include "cmsis_os.h"
#include <stdio.h>

/* 标定/跑图起始锚点：按实际摆放填写 */
#define START_X_MM      0.0f
#define START_Y_MM      0.0f
#define START_HEAD_DEG  90.0f    /* 车头朝上 = 90 度 */

/* 上电是否使能 X42S 电机。
   0 = 不使能，只跑 OPS 定位（推车标定，避免轮子主动转或抱死打滑）
   1 = 使能四轮，可做闭环跑图 */
#define ENABLE_MOTOR_ON_BOOT   0

/* 失能指令重发：驱动器 24V 上电比 MCU 慢时，第一帧会被直接丢掉。
   之前只发一次，结果上电后电机仍是锁定状态，推车时测量轮被打滑。
   如果 MCU 先启动、驱动器后上电（比如只用 ST-Link 供电调试时），
   这 8 轮 = 2.4 秒也覆盖不到，必须带电复位一次再让它重新发。 */
#define RELEASE_ROUNDS   8U
#define RELEASE_GAP_MS   300U

/* 调试观察量：故意不加 static，方便用 ST-LINK 直接按地址读，
   确认 4 个环节分别走到哪一步。 */
volatile uint32_t app_dbg_pose_stage = 0;   /* 1=开始 2=失能完成 3=IMU初始化完成 4=航向基准完成 5=OPS锚定完成 */
volatile uint8_t  app_dbg_release_ok = 0;   /* 1=至少一轮失能帧发送成功 */
volatile uint8_t  app_dbg_imu_ok     = 0;   /* BSP_IMU_Init 返回值（200Hz 配置确认） */
volatile uint32_t app_dbg_tx_cnt     = 0;   /* 屏幕指令发送成功次数 */
volatile uint32_t app_dbg_tx_fail    = 0;   /* 屏幕指令发送失败次数 */
volatile uint32_t app_dbg_yaw_try    = 0;   /* yaw_init 实际尝试次数 */

void APP_PoseTask(void *argument)
{
    (void)argument;
    app_dbg_pose_stage = 1;

#if ENABLE_MOTOR_ON_BOOT
    /* 使能四个底盘电机（先清旧命令）。失败则停车并原地等待。 */
    while (Motor_Enable() == 0)
    {
        Motor_Stop();
        osDelay(500);
    }
#else
    /* 标定 OPS 阶段：先清掉驱动器里残留的运动命令，再逐台失能，
       让电机轴自由转动。多发几轮，避免驱动器上电慢漏收。 */
    Motor_Stop();
    for (uint8_t i = 0; i < RELEASE_ROUNDS; i++)
    {
        if (Motor_Release())
        {
            app_dbg_release_ok = 1;
        }
        osDelay(RELEASE_GAP_MS);
    }
#endif
    app_dbg_pose_stage = 2;

    /* 配置 IMU 200Hz 并采航向基准（对应原工程 HWT101_Init + yaw_init）。
       静置采样期间车必须不动，否则基准会带偏差。

       上电瞬间 IMU 可能还没启动完，I2C 也可能还卡在上一轮的总线上，
       所以这两步都要重试：基准没建起来的话导航整个是废的，
       不能只试一次就把 yaw_ready 留在 0。 */
    for (uint8_t attempt = 0; attempt < 10U; attempt++)
    {
        app_dbg_imu_ok = BSP_IMU_Init();
        if (app_dbg_imu_ok)
        {
            break;
        }
        osDelay(200);
    }
    app_dbg_pose_stage = 3;

    for (uint8_t attempt = 0; attempt < 5U && !is_yaw_ready(); attempt++)
    {
        yaw_init();
        app_dbg_yaw_try = (uint32_t)(attempt + 1U);
        if (!is_yaw_ready())
        {
            osDelay(200);
        }
    }
    app_dbg_pose_stage = 4;

    /* 启动测量轮编码器与 TIM7 1ms 采样，锚定起始坐标 */
    qi_dian(START_X_MM, START_Y_MM, START_HEAD_DEG);
    app_dbg_pose_stage = 5;

    /* 5ms 固定周期维护定位。
       原工程是 1ms 轮询；这里 5ms 与 yaw_rel() 内部限频一致，
       同时保证中点角积分的间隔尽量稳定。 */
    for (;;)
    {
        base_pose_poll();
        osDelay(5);
    }
}

void APP_NavTask(void *argument)
{
    char buf0[48];   /* t0：位置  X / Y / H */
    char buf1[48];   /* t1：标定  n1 / n2 */
    int32_t cq, cc;
    (void)argument;

    /* 淘晶驰屏上电初始化比 MCU 慢，太早发的指令会被直接丢掉。 */
    osDelay(300);

    /* 屏幕工程里 t0/t1 的「文本最大长度」(txt_maxl) 被设成了很小的值，
       字符串会被截断（n1 显示出来、n2 被吃掉，还剩个空白）。
       TJC 支持直接写控件属性，这里开机把两个控件的上限放到 40 字符，
       不依赖屏幕工程那边改。 */
    (void)BSP_SCREEN_SendCmd("page0.t0.txt_maxl=40");
    (void)BSP_SCREEN_SendCmd("page0.t1.txt_maxl=40");

    for (;;)
    {
        /* 注意：就绪判断必须查 is_yaw_ready()（Base_motor 的基准），
           不能查 BSP_IMU_YawReady()——那是 bsp_imu 自己的基准，
           yaw_init() 走的是 Base_motor 内部实现，不会去建 bsp_imu 的基准。

           未就绪时也照样往屏幕写（自检信息），否则屏上停在 newtxt，
           分不清是屏没通还是定位没起来：
             R=失能成功  I=IMU初始化  Y=航向基准  O=OPS就绪  T=累计发送次数 */
        if (!is_yaw_ready() || !ops_is_ready())
        {
            snprintf(buf0, sizeof(buf0),
                     "page0.t0.txt=\"R%d I%d Y%d O%d T%lu\"",
                     (int)app_dbg_release_ok, (int)app_dbg_imu_ok,
                     (int)is_yaw_ready(), (int)ops_is_ready(),
                     (unsigned long)app_dbg_tx_cnt);
            snprintf(buf1, sizeof(buf1), "page0.t1.txt=\"wait\"");
        }
        else
        {
            /* t0：实测位置。推车标定时核对实际移动距离和航向 */
            snprintf(buf0, sizeof(buf0),
                     "page0.t0.txt=\"X%d Y%d H%d\"",
                     (int)get_x(), (int)get_y(), (int)get_head());

            /* t1：标定原始计数。推车 1000mm 后记录，用 n/1000 得到计数比 */
            ops_get_cal_counts(&cq, &cc);
            snprintf(buf1, sizeof(buf1),
                     "page0.t1.txt=\"n1=%ld n2=%ld\"", (long)cq, (long)cc);
        }

        /* prj1.HMI 里 t0/t1 都在 page0 上，页面名与波特率(9600)都已从工程文件确认，
           沿用原工程写法 page0.xxx，和验证过的旧代码保持一致。 */
        if (BSP_SCREEN_SendCmd(buf0))
        {
            app_dbg_tx_cnt++;
        }
        else
        {
            app_dbg_tx_fail++;
        }

        if (BSP_SCREEN_SendCmd(buf1))
        {
            app_dbg_tx_cnt++;
        }
        else
        {
            app_dbg_tx_fail++;
        }

        osDelay(200);
    }
}
