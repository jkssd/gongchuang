#include "tower_arm.h"
#include "servo.h"
#include "tower_lite.h"     /* tower_qianhou_move（前后轴单轴运动） */
#include "tower_axis.h"     /* 三轴完整动作 + 丝滑等待 + 参数组 */
#include "bsp_claw.h"       /* 夹爪三态 + 车盘选槽（薄封装，底层见 bus_servo.c / servo.c） */
#include <math.h>

/* ============================================================
   塔吊任务动作 —— 移植自原工程 MDK-ARM/Hardware/tower_task.c
   ------------------------------------------------------------
   改动说明（相对原工程）：
     1) 原 tower_arm_claw_set(state) 用 global_var.h 的 open/close 宏，
        这里改用 tower_arm.h 的 TOWER_CLAW_OPEN / TOWER_CLAW_CLOSE，
        避免 open/close 这类通用名污染全局。
     2) 原 screen_record_catch() / screen_record_place() 会刷新串口屏。
        gcs 的串口屏由 NavTask 独占（app_chassis_task.c），这里改成
        只累加计数，屏幕显示仍由 NavTask 负责，避免两个任务同时写 USART2。
     3) 原 zhui_*（动态追踪/颜色跟随）整个不移植：
        需求明确"不要实现夹取（颜色跟随）流程"。
        原文件里 zhui_* 依赖 vision.c 的 vision_parse()、
        base_task.c、ops.c，gcs 工程尚无这套视觉协议。
     4) 原文件第一行 ZHUI_MOTION_GATE_ENABLED 开关随之删除。
     5) 原 ta_qianhou_move()（前后轴绝对移动）改用 gcs 已有的
        tower_qianhou_move()，不重复实现。
   ============================================================ */

/* 动态合爪舵机指令的运动时间（ms） */
#define DYNAMIC_CLAW_CLOSE_MS 0U

/* 计数（NavTask 不读这两个量，这里只做统计，ST-LINK 可按符号观察） */
volatile uint32_t tower_arm_catch_ok = 0;
volatile uint32_t tower_arm_place_ok = 0;

/* 速度/参数组快照 */
typedef struct
{
    uint16_t speed;
    uint8_t  profile;
} ta_sudu_t;

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              记录一次成功抓取
//  @return            /
//  @Sample usage:     tower_arm_record_catch();
//------------------------------------------------------------------------------------------------------------------*/
static void tower_arm_record_catch(void)
{
    tower_arm_catch_ok++;
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              记录一次成功放置
//  @return            /
//  @Sample usage:     tower_arm_record_place();
//------------------------------------------------------------------------------------------------------------------*/
static void tower_arm_record_place(void)
{
    tower_arm_place_ok++;
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              切换塔吊速度与动作参数组
//  @return            切换前的快照
//  @param             fangliao 1=放料组，0=抓料组
//  @Sample usage:     ta_sudu_t old = ta_sudu(1);
//------------------------------------------------------------------------------------------------------------------*/
static ta_sudu_t ta_sudu(uint8_t fangliao)
{
    ta_sudu_t old;
    old.speed = tower_speed_set(100);
    if (fangliao == 1)
    {
        old.profile = tower_motion_profile_set(TA_MOTION_PUT);
    }
    else
    {
        old.profile = tower_motion_profile_set(TA_MOTION_CATCH);
    }
    return old;
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              上电初始化塔吊相关外设
//  @return            /
//  @Sample usage:     tower_arm_init();
//------------------------------------------------------------------------------------------------------------------*/
void tower_arm_init(void)
{
    servo_init();      /* 转盘舵机 PWM（TIM1_CH1 / PA8） */
    claw_bus_init();   /* 爪子总线舵机上力矩，锁在物理原位 */
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              控制爪子张开或闭合
//  @return            /
//  @param             state TOWER_CLAW_OPEN=张开，TOWER_CLAW_CLOSE=合爪
//  @Sample usage:     tower_arm_claw_set(TOWER_CLAW_CLOSE);
//------------------------------------------------------------------------------------------------------------------*/
void tower_arm_claw_set(uint8_t state)
{
    if (state == TOWER_CLAW_OPEN)
    {
        claw_set_open();
    }
    else if (state == TOWER_CLAW_CLOSE)
    {
        claw_set_close();
    }
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              将爪子转到动态抓取的预备角度
//  @return            /
//  @Sample usage:     tower_arm_claw_jiao();
//------------------------------------------------------------------------------------------------------------------*/
void tower_arm_claw_jiao(void)
{
    claw_set_jiao();
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              以常规速度闭合动态抓取爪
//  @return            /
//  @Sample usage:     tower_arm_claw_jiao_close();
//------------------------------------------------------------------------------------------------------------------*/
void tower_arm_claw_jiao_close(void)
{
    bus_servo_move(CLAW_BUS_ID, CLAW_CLOSE_POS, 50U);
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              发送动态追踪使用的快速闭爪指令
//  @return            /
//  @Sample usage:     tower_arm_claw_dynamic_close();
//------------------------------------------------------------------------------------------------------------------*/
void tower_arm_claw_dynamic_close(void)
{
    bus_servo_move(CLAW_BUS_ID, CLAW_CLOSE_POS, DYNAMIC_CLAW_CLOSE_MS);
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              将爪子转到摄像头识别姿态（让摄像头看远点）
//  @return            /
//  @Sample usage:     tower_arm_claw_identify();
//------------------------------------------------------------------------------------------------------------------*/
void tower_arm_claw_identify(void)
{
    claw_set_identify();
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              前后伸缩轴收回（缩到最里面），非阻塞
//  @return            /
//  @Sample usage:     tower_arm_claw_retract();
//------------------------------------------------------------------------------------------------------------------*/
void tower_arm_claw_retract(void)
{
    tower_qianhou_move(CLAW_QIANHOU_STOW_DEG);   /* 320=收缩到底 */
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              前后伸缩轴伸出（识别/抓取位），非阻塞
//  @return            /
//  @Sample usage:     tower_arm_claw_extend();
//------------------------------------------------------------------------------------------------------------------*/
void tower_arm_claw_extend(void)
{
    tower_qianhou_move(CLAW_QIANHOU_READY_DEG);  /* 280=伸出识别/抓取位 */
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              只发送机械臂识别姿态指令，供行驶中预展开
//  @return            /
//  @Sample usage:     tower_arm_identify_pos_start();
//------------------------------------------------------------------------------------------------------------------*/
void tower_arm_identify_pos_start(void)
{
    tower_axis_dizuo_hou(-138.5f, 0.0f, 280.0f, 0, 0);
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              开启机械臂识别姿态或收回机械臂
//  @return            /
//  @param             state TOWER_CLAW_OPEN=识别姿态，TOWER_CLAW_CLOSE=收回
//  @Sample usage:     tower_arm_identify_pos(TOWER_CLAW_OPEN);
//------------------------------------------------------------------------------------------------------------------*/
void tower_arm_identify_pos(uint8_t state)
{
    if (state == TOWER_CLAW_OPEN)
    {
        tower_axis_dizuo_hou(-138.5f, 0.0f, 280.0f, 1000, 0);
        /* 底座指令最后发出，再严格等待三轴到位；保留 2 秒超时保护 */
        tower_axis_wait_all(2000, 0);
    }
    else if (state == TOWER_CLAW_CLOSE)
    {
        /* 收回位：前后轴 320=缩到最里面。silk=0 严格等到位 */
        tower_axis_dizuo_sheng(-5.0f, 0.0f, CLAW_QIANHOU_STOW_DEG, 5000, 0);
    }
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              将指定车盘槽转到抓放位置
//  @return            /
//  @param             count 目标车盘槽号（1~3），0=不转
//  @Sample usage:     tower_arm_zhuan_pan(2);
//------------------------------------------------------------------------------------------------------------------*/
void tower_arm_zhuan_pan(uint16_t count)
{
    car_zhuan_pan((int32_t)count);
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              从原料区抓料放到车盘，再回识别姿态
//  @return            /
//  @Sample usage:     tower_arm_put_zhuan_pan();
//------------------------------------------------------------------------------------------------------------------*/
void tower_arm_put_zhuan_pan(void)
{
    tower_axis_tongshi(-140.0f, 760.0f, 220.0f);   /* 下降到能抓物料的位置 */
    tower_axis_wait_all(2500, 0);   /* 抓料前严格等到位（闭爪前必须 silk=0） */

    tower_arm_claw_set(TOWER_CLAW_CLOSE);
    HAL_Delay(400);

    tower_axis_tongshi(20.0f, 220.0f, 345.0f);
    tower_axis_wait_all(1500, 0);   /* 真正到位再张爪（必须 silk=0） */
    tower_arm_claw_set(TOWER_CLAW_OPEN);
    HAL_Delay(200);

    tower_axis_dizuo_sheng(-146.0f, 0.0f, 220.0f, 1500, 1);   /* 回识别姿态 */
    tower_axis_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 1500, 1);
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              从原料区抓料放到车盘，再收回机械臂
//  @return            /
//  @Sample usage:     tower_arm_put_zhuan_pan_close();
//------------------------------------------------------------------------------------------------------------------*/
void tower_arm_put_zhuan_pan_close(void)
{
    tower_axis_tongshi(-140.0f, 760.0f, 220.0f);
    tower_axis_wait_all(2500, 0);

    tower_arm_claw_set(TOWER_CLAW_CLOSE);
    HAL_Delay(400);

    tower_axis_tongshi(20.0f, 220.0f, 345.0f);
    tower_axis_wait_all(1500, 0);
    tower_arm_claw_set(TOWER_CLAW_OPEN);
    HAL_Delay(200);

    tower_axis_dizuo_sheng(-1.0f, 0.0f, 150.0f, 5000, 1);   /* 到零点 */
    tower_axis_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 1500, 1);
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              取某个圆环的抓放姿态参数
//  @return            1=参数有效
//  @param             count 圆环号 1~3
//  @param             area  0=粗加工区，1=暂存区
//  @param             base  输出底座目标角（°）
//  @param             reach 输出前后伸缩目标角（°）
//  @param             down  输出下探时的升降目标角（°）
//  @Sample usage:     tower_arm_ring_pose(count, area, &base, &reach, &down);
//------------------------------------------------------------------------------------------------------------------*/
static uint8_t tower_arm_ring_pose(uint8_t count, uint8_t area,
                                   float *base, float *reach, float *down)
{
    if (count == 1)
    {
        if (area == 1) { *base = -94.85f;  *reach = 101.8f; *down = 1505.0f; }
        else           { *base = -94.80f;  *reach = 100.0f; *down = 1500.0f; }
    }
    else if (count == 2)
    {
        if (area == 1) { *base = -132.65f; *reach = 289.6f; *down = 1510.0f; }
        else           { *base = -132.70f; *reach = 289.6f; *down = 1510.0f; }
    }
    else if (count == 3)
    {
        if (area == 1) { *base = -180.05f; *reach = 234.3f; *down = 1510.0f; }
        else           { *base = -180.30f; *reach = 232.9f; *down = 1510.0f; }
    }
    else
    {
        return 0;
    }
    return 1;
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              抓料：伸出 → 下降 → 合爪 → 抬升收臂转底座
//  @return            /
//  @param             count 圆环号 1~3
//  @param             slot  回收到的车盘槽号 1~3
//  @Sample usage:     tower_arm_catch_from_ring(count, slot);
//------------------------------------------------------------------------------------------------------------------*/
static void tower_arm_catch_from_ring(uint8_t count, uint8_t slot, uint8_t area)
{
    float base, reach, down;

    if (!tower_arm_ring_pose(count, area, &base, &reach, &down))
    {
        return;
    }

    tower_arm_zhuan_pan(slot);
    tower_axis_sheng(down, 2000, 1);
    tower_arm_claw_set(TOWER_CLAW_CLOSE);
    HAL_Delay(200);
    tower_axis_sheng_shou_zhuan(18.0f, 350.0f, 304.0f, 2000, 1);
    tower_axis_wait_all(2000, 1);
    HAL_Delay(150);
    tower_arm_claw_set(TOWER_CLAW_OPEN);
    HAL_Delay(50);
    tower_arm_record_catch();
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              放料：抬升转向 → 下探 → 张爪 → 抬升收臂转底座
//  @return            /
//  @param             count 圆环号 1~3
//  @param             next  下一车盘槽号（0=不转盘）
//  @param             area  0=粗加工区，1=暂存区
//  @Sample usage:     tower_arm_put_to_ring(count, next, area);
//------------------------------------------------------------------------------------------------------------------*/
static void tower_arm_put_to_ring(uint8_t count, uint8_t next, uint8_t area)
{
    float base, reach, down;

    if (!tower_arm_ring_pose(count, area, &base, &reach, &down))
    {
        return;
    }

    /* 从当前车盘槽取料 */
    tower_arm_claw_set(TOWER_CLAW_OPEN);
    tower_axis_sheng_hou(18.0f, 440.0f, 304.0f, 2000, 1);
    tower_axis_wait_all(2000, 1);
    tower_axis_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
    tower_arm_claw_set(TOWER_CLAW_CLOSE);
    HAL_Delay(200);

    /* 抬升转向目标环，再下探到放料位置 */
    tower_axis_dizuo_sheng(base, 100.0f, 280.0f, 2000, 1);
    tower_axis_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
    tower_axis_dizuo_xian(base, down, reach, 2000, 1);

    /* 接近放料位后再等 150ms 才张爪 */
    tower_axis_wait_all(2000, 1);
    HAL_Delay(150);
    tower_arm_claw_set(TOWER_CLAW_OPEN);
    HAL_Delay(100);
    tower_arm_record_place();

    /* 放完先同步抬升和收臂，再转底座回车盘 */
    tower_axis_sheng_shou_zhuan(18.0f, 100.0f, 304.0f, 2000, 1);
    tower_arm_zhuan_pan(next);
    tower_axis_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              放料后预摆到下一抓取环位
//  @return            /
//  @param             count 当前环号 1~3
//  @param             w    下一预摆环号，0=不预摆
//  @param             area 0=粗加工区，1=暂存区
//  @Sample usage:     tower_arm_put_yuan_huan_open(count, w, area);
//------------------------------------------------------------------------------------------------------------------*/
void tower_arm_put_yuan_huan_open(uint8_t count, uint16_t w, uint8_t area)
{
    float base, reach, down;
    float next_base, next_reach;

    if (count < TOWER_RING_MIN || count > TOWER_RING_MAX || w > TOWER_RING_MAX)
    {
        return;
    }

    ta_sudu_t old = ta_sudu(1);

    if (!tower_arm_ring_pose(count, area, &base, &reach, &down))
    {
        tower_motion_profile_set(old.profile);
        tower_speed_set(old.speed);
        return;
    }

    /* 先完成本次放料 */
    tower_arm_put_to_ring(count, 0, area);

    /* 有下一个环位，且与当前环不同，才提前移过去 */
    if (w > 0 && w != count)
    {
        if (!tower_arm_ring_pose((uint8_t)w, area, &next_base, &next_reach, &down))
        {
            next_base = base;
            next_reach = reach;
        }

        if (w == 1)
        {
            /* 1 号环先抬升，再转底座，最后升降和伸缩同步 */
            tower_axis_sheng(800.0f, 2000, 1);
            tower_axis_dizuo_xian(next_base, 800.0f, next_reach, 2000, 1);
            tower_axis_wait_mask(TA_WAIT_SHENG | TA_WAIT_QIANHOU, 2000, 1);
        }
        else
        {
            /* 前后轴需要收回时，先抬爪离开刚放下的物料 */
            if (next_reach < reach)
            {
                tower_axis_sheng(800.0f, 2000, 1);
            }
            /* 先升到预摆高度，然后同步转底座和伸缩 */
            tower_axis_dizuo_sheng(next_base, 800.0f, next_reach, 2000, 1);
            tower_axis_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
        }
    }

    tower_motion_profile_set(old.profile);
    tower_speed_set(old.speed);
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              从车盘放料到地面圆环并转回下一车盘槽
//  @return            /
//  @param             count 目标圆环编号 1~3
//  @param             next  下一车盘槽号，0=不转盘
//  @param             area  0=粗加工区，1=暂存区
//  @Sample usage:     tower_arm_put_yuan_huan(count, next, area);
//------------------------------------------------------------------------------------------------------------------*/
void tower_arm_put_yuan_huan(uint8_t count, uint8_t next, uint8_t area)
{
    if (count < TOWER_RING_MIN || count > TOWER_RING_MAX || next > TOWER_RING_MAX)
    {
        return;
    }

    ta_sudu_t old = ta_sudu(1);
    tower_arm_put_to_ring(count, next, area);

    tower_motion_profile_set(old.profile);
    tower_speed_set(old.speed);
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              从圆环抓回指定车盘槽并预摆下一环
//  @return            /
//  @param             count 抓取圆环编号 1~3
//  @param             slot  车盘槽号 1~3
//  @param             w     下一抓环号，0=不预摆
//  @param             area  0=粗加工区，1=暂存区
//  @Sample usage:     tower_arm_catch_yuan_huan(count, slot, w, area);
//------------------------------------------------------------------------------------------------------------------*/
void tower_arm_catch_yuan_huan(uint8_t count, uint8_t slot, uint8_t w, uint8_t area)
{
    float base, reach, down;
    float next_base, next_reach;

    if (count < TOWER_RING_MIN || count > TOWER_RING_MAX ||
        slot < TOWER_RING_MIN || slot > TOWER_RING_MAX || w > TOWER_RING_MAX)
    {
        return;
    }

    ta_sudu_t old = ta_sudu(0);

    if (!tower_arm_ring_pose(count, area, &base, &reach, &down))
    {
        tower_motion_profile_set(old.profile);
        tower_speed_set(old.speed);
        return;
    }

    /* 选好回收槽，从已经预摆好的环位下探抓料 */
    tower_arm_catch_from_ring(count, slot, area);

    /* 有下一个环位，且与当前环不同，才提前移过去 */
    if (w > 0 && w != count)
    {
        if (!tower_arm_ring_pose((uint8_t)w, area, &next_base, &next_reach, &down))
        {
            next_base = base;
            next_reach = reach;
        }

        if (w == 1)
        {
            /* 1 号环先抬升，再转底座，最后升降和伸缩同步 */
            tower_axis_sheng(0.0f, 2000, 1);
            tower_axis_dizuo_xian(next_base, 0.0f, next_reach, 2000, 1);
            tower_axis_wait_mask(TA_WAIT_SHENG | TA_WAIT_QIANHOU, 2000, 1);
        }
        else
        {
            tower_axis_dizuo_sheng(next_base, 0.0f, next_reach, 2000, 1);
            tower_axis_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
        }
    }

    tower_motion_profile_set(old.profile);
    tower_speed_set(old.speed);
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              从圆环抓回车盘并将机械臂收纳
//  @return            /
//  @param             count 抓取圆环编号 1~3
//  @param             slot  车盘槽号 1~3
//  @param             area  0=粗加工区，1=暂存区
//  @Sample usage:     tower_arm_catch_yuan_huan_close(count, slot, area);
//------------------------------------------------------------------------------------------------------------------*/
void tower_arm_catch_yuan_huan_close(uint8_t count, uint8_t slot, uint8_t area)
{
    if (count < TOWER_RING_MIN || count > TOWER_RING_MAX ||
        slot < TOWER_RING_MIN || slot > TOWER_RING_MAX)
    {
        return;
    }

    ta_sudu_t old = ta_sudu(0);

    tower_arm_catch_from_ring(count, slot, area);

    /* 最后一抓放回车盘后，收回机械臂 */
    tower_axis_dizuo_sheng(-1.0f, 0.0f, 200.0f, 2000, 1);

    tower_motion_profile_set(old.profile);
    tower_speed_set(old.speed);
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              将当前车盘物料码垛到指定环位
//  @return            /
//  @param             count 码垛圆环编号 1~3
//  @param             next  下一车盘槽号，0=不转盘
//  @Sample usage:     tower_arm_stack_yuan_huan(count, next);
//------------------------------------------------------------------------------------------------------------------*/
void tower_arm_stack_yuan_huan(uint8_t count, uint8_t next)
{
    float base, reach, down;

    if (count < TOWER_RING_MIN || count > TOWER_RING_MAX || next > TOWER_RING_MAX)
    {
        return;
    }

    ta_sudu_t old = ta_sudu(1);

    /* 码垛的目标角度（第二层）与首层不同，这里单独给表 */
    if (count == 1)      { base = -91.8f;  reach =  81.8f; }
    else if (count == 2) { base = -128.2f; reach = 286.8f; }
    else if (count == 3) { base = -176.4f; reach = 254.4f; }
    else
    {
        tower_motion_profile_set(old.profile);
        tower_speed_set(old.speed);
        return;
    }
    (void)down;

    /* 码垛①：从当前车盘槽抓料 */
    tower_arm_claw_set(TOWER_CLAW_OPEN);
    tower_axis_sheng_hou(18.0f, 440.0f, 304.0f, 2000, 1);
    tower_axis_wait_all(2000, 1);
    tower_axis_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
    tower_arm_claw_set(TOWER_CLAW_CLOSE);
    HAL_Delay(200);

    /* 码垛②：先抬升，再转底座和收臂 */
    tower_axis_dizuo_sheng(base, 100.0f, 280.0f, 2000, 1);
    tower_axis_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);
    /* 底座先确认环位，再同步下降和伸缩到第二层 */
    tower_axis_dizuo_xian(base, 950.0f, reach, 2000, 1);
    /* 接近放料位后再等 150ms 才张爪 */
    tower_axis_wait_all(2000, 1);
    HAL_Delay(150);
    tower_arm_claw_set(TOWER_CLAW_OPEN);
    HAL_Delay(100);
    tower_arm_record_place();

    /* 码垛③：抬升收回后转向车盘，准备下一槽 */
    tower_axis_sheng_shou_zhuan(18.0f, 100.0f, 304.0f, 2000, 1);
    tower_arm_zhuan_pan(next);
    tower_axis_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, 2000, 1);

    tower_motion_profile_set(old.profile);
    tower_speed_set(old.speed);
}

/* ============================================================
   【未移植的原工程能力及原因】
   1) zhui_zong_init / zhui_zong_run_lian / zhuazhua /
      zhui_motion_gate_enabled / zhui_zong_wait_motion
      —— 动态视觉追踪（颜色跟随抓取）。需求明确要求不实现夹取流程；
         且依赖原工程 vision.c 的颜色跟随协议，gcs 目前只有扫码视觉。
   2) 原 tower_task.c 里的 screen_record_catch / screen_record_place
      —— 改成只累加计数，屏幕刷新由 gcs 的 NavTask 独占。
   3) 原 ta_diao_home_restore / tower_cal_save_current / tower_cal_erase
      —— 依赖 flash_params.c。gcs 已有等效的 tower_cal.c（Flash Sector7），
         不重复实现；需要时直接调 tower_cal.h 里的接口。
   ============================================================ */
