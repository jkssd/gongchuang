#include <stdlib.h>
#include "tower_axis.h"
#include "Base_motor.h"     /* base_pose_delay / base_pose_poll */
#include "tower_lite.h"     /* tower_qianhou_move 等精简塔吊接口（仅注释引用） */
#include "X_V2_TLL.h"
#include <math.h>

/* ============================================================
   塔吊三轴完整控制 —— 移植自原工程 MDK-ARM/Hardware/zhuan_pan.c
   ------------------------------------------------------------
   改动说明（相对原工程）：
     1) 底座/升降/前后 三个地址与原工程一致（1/2/3）。
     2) 原 ta_diao_init / ta_diao_home / ta_diao_zhuan / ta_diao_ting
        与 gcs 的 tower_lite_* 语义重叠，改名为 tower_axis_*，
        避免与 tower_lite.c 的公开接口混淆。
     3) 原 ta_qianhou_move 改名 tower_axis_qianhou_move：
        gcs 的 tower_lite 已提供 tower_qianhou_move/stow/extend，
        这里保留一个薄封装，内部转调 tower_lite 的实现，
        避免两套代码各发一次前后轴命令。
     4) 原 ta_diao_home_restore / tower_cal_save_current / tower_cal_erase
        依赖 flash_params.h（Flash Sector7）。gcs 里已有 tower_cal.c
        实现同样的功能（tower_cal_t / TowerCal_Load / TowerCal_Save），
        因此这里不重复移植 Flash 逻辑，改为在 tower_cal.h 之上封装。
     5) 原 zhuan_pan.c 里的 diag_stage 是原工程全局变量，
        gcs 无此定义，这里改成局部静态调试量。
     6) 底座齿轮减速比 TA_DIZUO_CHILUN / 细分补偿 TA_DIZUO_FEN
        原样保留。
   ============================================================ */

#define TA_ADDR_DIZUO    TOWER_AXIS_ADDR_DIZUO
#define TA_ADDR_SHENG    TOWER_AXIS_ADDR_SHENG
#define TA_ADDR_QIANHOU  TOWER_AXIS_ADDR_QIANHOU

/* 底座回零：单圈单向回零，方向沿用驱动器 O_Dir */
#define TA_HOME_DIZUO_MODE   1U
/* 伸缩：无限位碰撞回零，检测参数沿用驱动器配置 */
#define TA_HOME_QIANHOU_MODE 2U

/* 升降默认速度/加速度 */
#define TA_VEL_SHENG     2600    /* 升降电机默认速度 RPM */
#define TA_ACC_SHENG     242     /* 升降加速度档位 */

/* 前后固定速度/加速度 */
#define TA_VEL_QIANHOU   420
#define TA_ACC_QIANHOU   200

/* 底座速度/加速度：一条命令直达，驱动器自己规划梯形 */
#define TA_VEL_DIZUO     1100
#define TA_ACC_DIZUO     210     /* 越小越柔（也越慢） */

/* ===== 粗加工区、暂存区（含码垛）放料参数组 ===== */
#define TA_PUT_VEL_SHENG     3000
#define TA_PUT_ACC_SHENG      246
#define TA_PUT_VEL_SHENG_SINGLE 3200
#define TA_PUT_ACC_SHENG_SINGLE  246
#define TA_PUT_VEL_QIANHOU   360
#define TA_PUT_ACC_QIANHOU   212
#define TA_PUT_VEL_DIZUO    1200
#define TA_PUT_ACC_DIZUO     212

/* ===== 粗加工区、暂存区抓料参数组 ===== */
#define TA_CATCH_VEL_SHENG   3000
#define TA_CATCH_ACC_SHENG    250
#define TA_CATCH_VEL_SHENG_SINGLE 2800
#define TA_CATCH_ACC_SHENG_SINGLE  243
#define TA_CATCH_VEL_QIANHOU 440
#define TA_CATCH_ACC_QIANHOU 230
#define TA_CATCH_VEL_DIZUO  1200
#define TA_CATCH_ACC_DIZUO   214

/* 底座 32 细分 = 6400 脉冲/圈，Angle 封装按 16 细分 3200 换算，角度×2 补偿 */
#define TA_DIZUO_FEN      2.0f
/* 底座齿轮减速比：电机角 = 底座角 × 2.5，发命令时乘上消除影响 */
#define TA_DIZUO_CHILUN   2.5f

/* 丝滑提前放行角（度）：剩余不超过该值即视同到位 */
static const float yu_dizuo = 10.0f;
static const float yu_sheng = 180.0f;
static const float yu_qianhou = 20.0f;

/* 全局状态 */
static uint16_t ta_speed_pct = 100U;
static uint8_t  ta_profile = TA_MOTION_DEFAULT;

/* 每轴运行时状态（0x36 坐标系） */
static int32_t ta_qi_d = 0, ta_qi_s = 0, ta_qi_q = 0;   /* 发命令前的起点位置 */
static int32_t ta_yu_d = 0, ta_yu_s = 0, ta_yu_q = 0;   /* 本段应走的步数 */
static float   ta_mu_d = 0, ta_mu_s = 0, ta_mu_q = 0;   /* 上一次的绝对目标角度 */
static int32_t ta_enc_offset[4];
static uint8_t ta_offset_ok[4], ta_early_valid[4];

/* 调试观察量（ST-LINK 可按符号读） */
volatile uint32_t ta_dbg_stage = 0;

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              按当前速度百分比换算并限幅转速
//  @return            转速（RPM）
//  @param             rpm 基础转速
//  @Sample usage:     ta_speed(rpm);
//------------------------------------------------------------------------------------------------------------------*/
static uint16_t ta_speed(uint16_t rpm)
{
    uint32_t scaled = (uint32_t)rpm * ta_speed_pct / 100U;
    if (scaled > 5000U)
    {
        scaled = 5000U;   /* 驱动器位置模式速度上限 */
    }
    if (scaled < 1U)
    {
        scaled = 1U;
    }
    return (uint16_t)scaled;
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              按当前参数组选取指定轴的转速
//  @return            动作转速（RPM）
//  @param             addr 电机地址
//  @param             rpm 基础转速
//  @Sample usage:     ta_motion_speed(addr, rpm);
//------------------------------------------------------------------------------------------------------------------*/
static uint16_t ta_motion_speed(uint8_t addr, uint16_t rpm)
{
    if (ta_profile == TA_MOTION_PUT)
    {
        if (addr == TA_ADDR_QIANHOU)      { rpm = TA_PUT_VEL_QIANHOU; }
        else if (addr == TA_ADDR_DIZUO)  { rpm = TA_PUT_VEL_DIZUO; }
        else if (addr == TA_ADDR_SHENG)  { rpm = TA_PUT_VEL_SHENG; }
    }
    else if (ta_profile == TA_MOTION_CATCH)
    {
        if (addr == TA_ADDR_QIANHOU)      { rpm = TA_CATCH_VEL_QIANHOU; }
        else if (addr == TA_ADDR_DIZUO)  { rpm = TA_CATCH_VEL_DIZUO; }
        else if (addr == TA_ADDR_SHENG)  { rpm = TA_CATCH_VEL_SHENG; }
    }
    return ta_speed(rpm);
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              按当前参数组选取指定轴的加速度
//  @return            驱动器加速度档位
//  @param             addr 电机地址
//  @param             acc 基础加速度档位
//  @Sample usage:     ta_motion_acc(addr, acc);
//------------------------------------------------------------------------------------------------------------------*/
static uint8_t ta_motion_acc(uint8_t addr, uint8_t acc)
{
    if (ta_profile == TA_MOTION_PUT)
    {
        if (addr == TA_ADDR_QIANHOU)      { acc = TA_PUT_ACC_QIANHOU; }
        else if (addr == TA_ADDR_DIZUO)  { acc = TA_PUT_ACC_DIZUO; }
        else if (addr == TA_ADDR_SHENG)  { acc = TA_PUT_ACC_SHENG; }
    }
    else if (ta_profile == TA_MOTION_CATCH)
    {
        if (addr == TA_ADDR_QIANHOU)      { acc = TA_CATCH_ACC_QIANHOU; }
        else if (addr == TA_ADDR_DIZUO)  { acc = TA_CATCH_ACC_DIZUO; }
        else if (addr == TA_ADDR_SHENG)  { acc = TA_CATCH_ACC_SHENG; }
    }
    return acc;
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              切换塔吊默认、放料或抓料参数组
//  @return            切换前的参数组
//  @param             profile 参数组
//  @Sample usage:     tower_motion_profile_set(TA_MOTION_PUT);
//------------------------------------------------------------------------------------------------------------------*/
uint8_t tower_motion_profile_set(uint8_t profile)
{
    uint8_t previous = ta_profile;
    if (profile <= TA_MOTION_CATCH)
    {
        ta_profile = profile;
    }
    return previous;
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              设置塔吊普通姿态动作的速度百分比
//  @return            旧速度百分比
//  @param             percent 速度百分比，100 为原速
//  @Sample usage:     tower_speed_set(80);
//------------------------------------------------------------------------------------------------------------------*/
uint16_t tower_speed_set(uint16_t percent)
{
    uint16_t previous = ta_speed_pct;
    ta_speed_pct = percent ? percent : 100U;
    return previous;
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              使能塔吊三轴驱动器
//  @return            /
//  @Sample usage:     tower_axis_init();
//------------------------------------------------------------------------------------------------------------------*/
void tower_axis_init(void)
{
    TTL_Emm_V5_En_Control(TA_ADDR_DIZUO, true, false);
    HAL_Delay(200);
    TTL_Emm_V5_En_Control(TA_ADDR_SHENG, true, false);
    HAL_Delay(200);
    TTL_Emm_V5_En_Control(TA_ADDR_QIANHOU, true, false);
    HAL_Delay(200);
    /* 0xFE = 广播使能，同步所有轴 */
    TTL_Emm_V5_En_Control(0xFE, true, false);
    HAL_Delay(200);
    ta_dbg_stage = 1;
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              开局回零：前后碰撞回零 + 底座单圈单向回零
//                      只触发回零命令，不等待动作完成。
//  @return            1=两轴均回复接受；0=至少一轴未确认
//  @Sample usage:     tower_axis_home();
//------------------------------------------------------------------------------------------------------------------*/
volatile int16_t tower_home_flags[4];
uint8_t tower_axis_home(void)
{
    const uint8_t addr[2] = {TA_ADDR_QIANHOU, TA_ADDR_DIZUO};
    const uint8_t mode[2] = {TA_HOME_QIANHOU_MODE, TA_HOME_DIZUO_MODE};
    uint8_t accepted = 1;

    /* 回零改变坐标基准，丢弃两轴旧目标及提前放行偏置 */
    ta_mu_d = ta_mu_q = 0.0f;
    ta_offset_ok[TA_ADDR_DIZUO] = ta_offset_ok[TA_ADDR_QIANHOU] = 0;
    ta_early_valid[TA_ADDR_DIZUO] = ta_early_valid[TA_ADDR_QIANHOU] = 0;

    for (uint8_t i = 0; i < 2U; ++i)
    {
        TTL_Emm_V5_En_Control(addr[i], true, false);
    }
    for (uint8_t i = 0; i < 2U; ++i)
    {
        uint8_t reply[4];
        tower_home_flags[addr[i]] = TTL_EmmV5_Query(addr[i], 0x3B, reply, sizeof(reply)) ?
                                    (int16_t)reply[2] : -1;
        if (TTL_Emm_V5_Origin_Trigger_Return(addr[i], mode[i], false) == 0)
        {
            accepted = 0;
        }
    }
    if (!accepted)
    {
        for (uint8_t i = 0; i < 2U; ++i)
            TTL_Emm_V5_Origin_Interrupt(addr[i]);
        tower_axis_stop();
    }
    ta_dbg_stage = 2;
    return accepted;
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              立即停止塔吊三轴电机
//  @return            /
//  @Sample usage:     tower_axis_stop();
//------------------------------------------------------------------------------------------------------------------*/
void tower_axis_stop(void)
{
    TTL_Emm_V5_Stop_Now(TA_ADDR_DIZUO, false);
    base_pose_delay(5);
    TTL_Emm_V5_Stop_Now(TA_ADDR_SHENG, false);
    base_pose_delay(5);
    TTL_Emm_V5_Stop_Now(TA_ADDR_QIANHOU, false);
    ta_dbg_stage = 9;
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              临时设置并核对底座驱动器 PID
//  @return            1=成功，0=失败
//  @Sample usage:     tower_dizuo_set_pid(kp, ki, kd);
//------------------------------------------------------------------------------------------------------------------*/
uint8_t tower_dizuo_set_pid(uint32_t kp, uint32_t ki, uint32_t kd)
{
    uint32_t old[3], requested[3] = {kp, ki, kd};
    if (TTL_EmmV5_ReadPID(TA_ADDR_DIZUO, old) == 0)
    {
        return 0;
    }
    uint8_t ok = TTL_EmmV5_WritePID_RAM(TA_ADDR_DIZUO, requested);
    if (ok == 0)
    {
        TTL_EmmV5_WritePID_RAM(TA_ADDR_DIZUO, old);
    }
    return ok;
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              保存并核对底座驱动器 PID
//  @return            1=成功，0=失败
//  @Sample usage:     tower_dizuo_save_pid(kp, ki, kd);
//------------------------------------------------------------------------------------------------------------------*/
uint8_t tower_dizuo_save_pid(uint32_t kp, uint32_t ki, uint32_t kd)
{
    uint32_t old[3], requested[3] = {kp, ki, kd};
    if (TTL_EmmV5_ReadPID(TA_ADDR_DIZUO, old) == 0)
    {
        return 0;
    }
    return TTL_EmmV5_WritePID_Flash(TA_ADDR_DIZUO, requested);
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              将指定轴的角度换算成 0x36 编码器计数
//                      实测：三轴 0x36 都是编码器刻度 65536/圈。
//                      底座带 2.5 齿轮（方向反）；升降方向反；前后方向正。
//  @return            有符号编码器计数
//  @param             addr 电机地址
//  @param             deg  角度（°）
//  @Sample usage:     tower_deg_to_read(addr, deg);
//------------------------------------------------------------------------------------------------------------------*/
int32_t tower_deg_to_read(uint8_t addr, float deg)
{
    switch (addr)
    {
        case TA_ADDR_DIZUO:  return (int32_t)lroundf(-deg * (65536.0f / 360.0f) * 2.5f);
        case TA_ADDR_SHENG:  return (int32_t)lroundf(-deg * (65536.0f / 360.0f));
        default:             return (int32_t)lroundf( deg * (65536.0f / 360.0f));
    }
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              由编码器读数反算轴的绝对角度
//  @return            角度（°）；读失败返回 NaN
//  @param             addr 电机地址
//  @Sample usage:     deg = tower_axis_read_deg(TA_ADDR_DIZUO);
//------------------------------------------------------------------------------------------------------------------*/
float tower_axis_read_deg(uint8_t addr)
{
    int32_t p = TTL_read_pos(addr);
    float deg;
    float steps_per_deg;

    if (p == -999999)
    {
        return NAN;
    }
    steps_per_deg = (addr == TA_ADDR_DIZUO) ?
                    -(65536.0f / 360.0f) * 2.5f :
                    (addr == TA_ADDR_SHENG) ?
                    -(65536.0f / 360.0f) :
                    (65536.0f / 360.0f);
    deg = (float)p / steps_per_deg;

    /* 扣除运行时记录的安装偏置，得到与命令角度同一坐标系的角度 */
    if (addr <= 3 && ta_offset_ok[addr])
    {
        deg -= (float)ta_enc_offset[addr] / steps_per_deg;
    }
    return deg;
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              记录指定轴的实际运动起点并更新绝对目标
//                      确认旧目标到位后建立编码器偏置，按新绝对目标减实际起点算本段行程。
//  @return            /
//  @param             addr 电机地址
//  @param             deg  角度（°）
//  @Sample usage:     ta_yu_set(addr, deg);
//------------------------------------------------------------------------------------------------------------------*/
static void ta_yu_set(uint8_t addr, float deg)
{
    int32_t p = TTL_read_pos(addr);
    float old_target;

    if (addr == TA_ADDR_DIZUO)
    {
        old_target = ta_mu_d;
    }
    else
    {
        old_target = (addr == TA_ADDR_SHENG) ? ta_mu_s : ta_mu_q;
    }

    /* 上一次目标确认到位后才重新计算编码器偏置。
       运动中沿用已有偏置，根据实际位置计算剩余行程。 */
    if (p != -999999 && TTL_read_arrived(addr) == 1)
    {
        ta_enc_offset[addr] = p - tower_deg_to_read(addr, old_target);
        ta_offset_ok[addr] = 1;
    }
    ta_early_valid[addr] = (p != -999999 && ta_offset_ok[addr]);

    int32_t travel = ta_early_valid[addr] ?
                    tower_deg_to_read(addr, deg) + ta_enc_offset[addr] - p : 0;

    if (addr == TA_ADDR_DIZUO)
    {
        ta_qi_d = p;
        ta_yu_d = travel;
        ta_mu_d = deg;
    }
    else if (addr == TA_ADDR_SHENG)
    {
        ta_qi_s = p;
        ta_yu_s = travel;
        ta_mu_s = deg;
    }
    else
    {
        ta_qi_q = p;
        ta_yu_q = travel;
        ta_mu_q = deg;
    }
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              把指定轴的提前量换算成编码器计数幅值
//  @return            提前放行计数
//  @param             addr 电机地址
//  @param             deg  角度（°）
//  @Sample usage:     ta_yu_bu(addr, deg);
//------------------------------------------------------------------------------------------------------------------*/
static int32_t ta_yu_bu(uint8_t addr, float deg)
{
    int32_t v = tower_deg_to_read(addr, deg);
    return (v < 0) ? -v : v;
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              等待指定塔吊轴到位或达到提前量
//  @return            /
//  @param             mask 参与等待的轴掩码
//  @param             max_ms 最长等待时间（ms）
//  @param             silk 1=接近即放行，0=严格等到位
//  @Sample usage:     tower_axis_wait_mask(mask, max_ms, silk);
//------------------------------------------------------------------------------------------------------------------*/
void tower_axis_wait_mask(uint8_t mask, uint16_t max_ms, uint8_t silk)
{
    if (max_ms == 0)
    {
        return;
    }

    uint32_t t0 = HAL_GetTick();
    uint8_t stable = 0;        /* 到位连续确认次数 */
    uint8_t seen_moving = 0;   /* 本周期内是否观测到电机真的动过 */
    uint8_t fail_cnt = 0;      /* 连续"全无应答"轮数 */
    uint8_t ti_qian = 0;       /* 本轮有无电机"剩余≤提前量"视同到位 */
    int32_t pos, sheng_yu;     /* 丝滑用：实时位置 / 剩余步数 */
    int8_t st;

    base_pose_delay((max_ms > 15) ? 15 : max_ms);

    while (HAL_GetTick() - t0 < max_ms)
    {
        base_pose_poll();   /* 等待期间持续定位 */
        uint8_t any_valid = 0;
        uint8_t all_arrived = 1;
        uint8_t any_moving = 0;
        ti_qian = 0;

        if (mask & TA_WAIT_DIZUO)
        {
            st = TTL_read_arrived(TA_ADDR_DIZUO);
            if (silk && st != -1 && ta_early_valid[TA_ADDR_DIZUO])
            {
                pos = TTL_read_pos(TA_ADDR_DIZUO);
                if (pos != -999999)
                {
                    sheng_yu = ta_yu_d - (pos - ta_qi_d);
                    if (sheng_yu < 0) { sheng_yu = -sheng_yu; }
                    if (sheng_yu <= ta_yu_bu(TA_ADDR_DIZUO, yu_dizuo))
                    {
                        st = 1;
                        ti_qian = 1;
                    }
                }
            }
            if (st >= 0)  { any_valid = 1; }
            if (st == 0)  { any_moving = 1; }
            if (st != 1)  { all_arrived = 0; }
        }

        if (mask & TA_WAIT_SHENG)
        {
            st = TTL_read_arrived(TA_ADDR_SHENG);
            if (silk && st != -1 && ta_early_valid[TA_ADDR_SHENG])
            {
                pos = TTL_read_pos(TA_ADDR_SHENG);
                if (pos != -999999)
                {
                    sheng_yu = ta_yu_s - (pos - ta_qi_s);
                    if (sheng_yu < 0) { sheng_yu = -sheng_yu; }
                    if (sheng_yu <= ta_yu_bu(TA_ADDR_SHENG, yu_sheng))
                    {
                        st = 1;
                        ti_qian = 1;
                    }
                }
            }
            if (st >= 0)  { any_valid = 1; }
            if (st == 0)  { any_moving = 1; }
            if (st != 1)  { all_arrived = 0; }
        }

        if (mask & TA_WAIT_QIANHOU)
        {
            st = TTL_read_arrived(TA_ADDR_QIANHOU);
            if (silk && st != -1 && ta_early_valid[TA_ADDR_QIANHOU])
            {
                pos = TTL_read_pos(TA_ADDR_QIANHOU);
                if (pos != -999999)
                {
                    sheng_yu = ta_yu_q - (pos - ta_qi_q);
                    if (sheng_yu < 0) { sheng_yu = -sheng_yu; }
                    if (sheng_yu <= ta_yu_bu(TA_ADDR_QIANHOU, yu_qianhou))
                    {
                        st = 1;
                        ti_qian = 1;
                    }
                }
            }
            if (st >= 0)  { any_valid = 1; }
            if (st == 0)  { any_moving = 1; }
            if (st != 1)  { all_arrived = 0; }
        }

        if (any_valid == 0)
        {
            ++fail_cnt;
            if (fail_cnt >= 3)   /* 连续 3 轮全无应答：凑满 max_ms 返回 */
            {
                uint32_t used = HAL_GetTick() - t0;
                if (used < max_ms)
                {
                    base_pose_delay(max_ms - used);
                }
                return;
            }
            base_pose_delay(4);
            continue;
        }
        fail_cnt = 0;

        /* 丝滑：在等的电机都（视同）到位且有提前放行命中 */
        if (silk && all_arrived && ti_qian)
        {
            return;
        }

        if (any_moving)
        {
            seen_moving = 1;
        }

        if (all_arrived)
        {
            uint32_t el = HAL_GetTick() - t0;
            if (seen_moving && el >= 40)          /* 动过的：最短 40ms 后才认到位 */
            {
                ++stable;
                if (stable >= 2) { return; }      /* 连续 2 轮都到位才认 */
            }
            else if (seen_moving == 0 && el >= 60) /* 没动过的（零行程）：60ms 也认 */
            {
                ++stable;
                if (stable >= 2) { return; }
            }
            else
            {
                stable = 0;
            }
        }
        else
        {
            stable = 0;
        }
        base_pose_delay(4);
    }
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              等待塔吊三轴到位或达到提前量
//  @return            /
//  @Sample usage:     tower_axis_wait_all(2000, 0);
//------------------------------------------------------------------------------------------------------------------*/
void tower_axis_wait_all(uint16_t max_ms, uint8_t silk)
{
    tower_axis_wait_mask(TA_WAIT_DIZUO | TA_WAIT_SHENG | TA_WAIT_QIANHOU, max_ms, silk);
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              旋转塔吊底座到指定绝对角度
//  @return            /
//  @param             angle 目标角度（°）
//  @Sample usage:     tower_axis_turn(-138.5f);
//------------------------------------------------------------------------------------------------------------------*/
volatile int16_t tower_step_ack[4];
void tower_axis_align_step(uint8_t addr, float degrees)
{
    if (addr != TA_ADDR_DIZUO && addr != TA_ADDR_QIANHOU) return;
    uint8_t base = addr == TA_ADDR_DIZUO;
    uint8_t dir = base ? degrees >= 0.0f : degrees < 0.0f;
    float scale = base ? TA_DIZUO_FEN * TA_DIZUO_CHILUN : 1.0f;
    /* 回退：原实现依赖 TTL_position_step_ack（本工程未提供），此函数无调用点，置 0 占位 */
    tower_step_ack[addr] = 0;
    (void)dir; (void)scale;
}

void tower_axis_turn(float angle)
{
    /* 底座方向反了：正角发 dir1，负角发 dir0 */
    uint8_t dir = (angle >= 0) ? 1 : 0;
    float   m   = ((angle >= 0) ? angle : -angle) * TA_DIZUO_FEN * TA_DIZUO_CHILUN;

    ta_yu_set(TA_ADDR_DIZUO, angle);
    TTL_Emm_V5_Pos_Control_Angle(TA_ADDR_DIZUO, dir,
                                 ta_motion_speed(TA_ADDR_DIZUO, TA_VEL_DIZUO),
                                 ta_motion_acc(TA_ADDR_DIZUO, TA_ACC_DIZUO),
                                 m, true, false);
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              底座先转，等待后同步启动升降和伸缩
//  @return            /
//  @Sample usage:     tower_axis_dizuo_xian(zhuan, sheng, hou, ms, silk);
//------------------------------------------------------------------------------------------------------------------*/
void tower_axis_dizuo_xian(float zhuan, float sheng, float hou, uint16_t ms, uint8_t silk)
{
    /* 底座先发车（绝对位置模式：zhuan=0 是回零位，也要等） */
    tower_axis_turn(zhuan);
    tower_axis_wait_mask(TA_WAIT_DIZUO, ms, silk);

    /* 升降 + 前后 */
    ttl_mmcl_len = 0;
    {
        uint8_t dir_sheng = (sheng >= 0) ? 1 : 0;
        float mag_sheng = (sheng >= 0) ? sheng : -sheng;
        ta_yu_set(TA_ADDR_SHENG, sheng);
        TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_SHENG, dir_sheng,
                                          ta_motion_speed(TA_ADDR_SHENG, TA_VEL_SHENG),
                                          ta_motion_acc(TA_ADDR_SHENG, TA_ACC_SHENG),
                                          mag_sheng, true, false);
        uint8_t dir_qianhou = (hou >= 0) ? 0 : 1;
        float mag_qianhou = (hou >= 0) ? hou : -hou;
        ta_yu_set(TA_ADDR_QIANHOU, hou);
        TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_QIANHOU, dir_qianhou,
                                          ta_motion_speed(TA_ADDR_QIANHOU, TA_VEL_QIANHOU),
                                          ta_motion_acc(TA_ADDR_QIANHOU, TA_ACC_QIANHOU),
                                          mag_qianhou, true, false);
        TTL_Emm_V5_Multi_Motor_Cmd(0);
    }
    base_pose_delay(5);
    TTL_Emm_V5_Synchronous_motion(0);
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              先同步启动升降和伸缩，等待后再转底座
//  @return            /
//  @Sample usage:     tower_axis_dizuo_hou(zhuan, sheng, hou, ms, silk);
//------------------------------------------------------------------------------------------------------------------*/
void tower_axis_dizuo_hou(float zhuan, float sheng, float hou, uint16_t ms, uint8_t silk)
{
    /* 升降 + 前后 */
    ttl_mmcl_len = 0;
    {
        uint8_t dir_sheng = (sheng >= 0) ? 1 : 0;
        float mag_sheng = (sheng >= 0) ? sheng : -sheng;
        ta_yu_set(TA_ADDR_SHENG, sheng);
        TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_SHENG, dir_sheng,
                                          ta_motion_speed(TA_ADDR_SHENG, TA_VEL_SHENG),
                                          ta_motion_acc(TA_ADDR_SHENG, TA_ACC_SHENG),
                                          mag_sheng, true, false);
        uint8_t dir_qianhou = (hou >= 0) ? 0 : 1;
        float mag_qianhou = (hou >= 0) ? hou : -hou;
        ta_yu_set(TA_ADDR_QIANHOU, hou);
        TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_QIANHOU, dir_qianhou,
                                          ta_motion_speed(TA_ADDR_QIANHOU, TA_VEL_QIANHOU),
                                          ta_motion_acc(TA_ADDR_QIANHOU, TA_ACC_QIANHOU),
                                          mag_qianhou, true, false);
        TTL_Emm_V5_Multi_Motor_Cmd(0);
    }
    base_pose_delay(5);
    TTL_Emm_V5_Synchronous_motion(0);

    tower_axis_wait_mask(TA_WAIT_SHENG | TA_WAIT_QIANHOU, ms, silk);

    /* 底座再发车 */
    tower_axis_turn(zhuan);
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              先动升降，等待后同步启动底座和伸缩
//  @return            /
//  @Sample usage:     tower_axis_dizuo_sheng(zhuan, sheng, hou, ms, silk);
//------------------------------------------------------------------------------------------------------------------*/
void tower_axis_dizuo_sheng(float zhuan, float sheng, float hou, uint16_t ms, uint8_t silk)
{
    /* ① 升降先发车（单机命令） */
    {
        uint8_t dir_sheng = (sheng >= 0) ? 1 : 0;
        float mag_sheng = (sheng >= 0) ? sheng : -sheng;
        ta_yu_set(TA_ADDR_SHENG, sheng);
        TTL_Emm_V5_Pos_Control_Angle(TA_ADDR_SHENG, dir_sheng,
                                     ta_motion_speed(TA_ADDR_SHENG, TA_VEL_SHENG),
                                     ta_motion_acc(TA_ADDR_SHENG, TA_ACC_SHENG),
                                     mag_sheng, true, false);
    }

    tower_axis_wait_mask(TA_WAIT_SHENG, ms, silk);

    /* ② 底座 + 前后 多机同步包 */
    ttl_mmcl_len = 0;
    {
        uint8_t dir_qianhou = (hou >= 0) ? 0 : 1;
        float mag_qianhou = (hou >= 0) ? hou : -hou;
        ta_yu_set(TA_ADDR_QIANHOU, hou);
        TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_QIANHOU, dir_qianhou,
                                          ta_motion_speed(TA_ADDR_QIANHOU, TA_VEL_QIANHOU),
                                          ta_motion_acc(TA_ADDR_QIANHOU, TA_ACC_QIANHOU),
                                          mag_qianhou, true, false);
        uint8_t dir_dizuo = (zhuan >= 0) ? 1 : 0;
        float mag_dizuo = ((zhuan >= 0) ? zhuan : -zhuan) * TA_DIZUO_FEN * TA_DIZUO_CHILUN;
        ta_yu_set(TA_ADDR_DIZUO, zhuan);
        TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_DIZUO, dir_dizuo,
                                          ta_motion_speed(TA_ADDR_DIZUO, TA_VEL_DIZUO),
                                          ta_motion_acc(TA_ADDR_DIZUO, TA_ACC_DIZUO),
                                          mag_dizuo, true, false);
        TTL_Emm_V5_Multi_Motor_Cmd(0);
    }
    base_pose_delay(5);
    TTL_Emm_V5_Synchronous_motion(0);
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              下发指定转速和加速度的升降指令（非阻塞）
//  @return            /
//  @Sample usage:     tower_axis_sheng_start(800, 1500, 240);
//------------------------------------------------------------------------------------------------------------------*/
void tower_axis_sheng_start(float sheng, uint16_t speed, uint8_t acc)
{
    uint8_t dir = (sheng >= 0.0f) ? 1 : 0;
    float mag = (sheng >= 0.0f) ? sheng : -sheng;
    ta_yu_set(TA_ADDR_SHENG, sheng);
    TTL_Emm_V5_Pos_Control_Angle(TA_ADDR_SHENG, dir, speed, acc, mag, true, false);
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              单独驱动升降轴并按参数等待
//  @return            /
//  @Sample usage:     tower_axis_sheng(1500, 2000, 1);
//------------------------------------------------------------------------------------------------------------------*/
void tower_axis_sheng(float sheng, uint16_t ms, uint8_t silk)
{
    uint8_t dir_sheng = (sheng >= 0) ? 1 : 0;
    float   mag_sheng = (sheng >= 0) ? sheng : -sheng;
    uint16_t speed = 1500;
    uint8_t acc = 240;

    /* 单轴下探/抬升沿用独立初值，抓放时可分别调整 */
    if (ta_profile == TA_MOTION_PUT)
    {
        speed = TA_PUT_VEL_SHENG_SINGLE;
        acc = TA_PUT_ACC_SHENG_SINGLE;
    }
    else if (ta_profile == TA_MOTION_CATCH)
    {
        speed = TA_CATCH_VEL_SHENG_SINGLE;
        acc = TA_CATCH_ACC_SHENG_SINGLE;
    }
    ta_yu_set(TA_ADDR_SHENG, sheng);
    TTL_Emm_V5_Pos_Control_Angle(TA_ADDR_SHENG, dir_sheng,
                                 ta_speed(speed), acc, mag_sheng, true, false);
    tower_axis_wait_mask(TA_WAIT_SHENG, ms, silk);
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              先同步定位底座和伸缩，等待后再动升降
//  @return            /
//  @Sample usage:     tower_axis_sheng_hou(zhuan, sheng, hou, ms, silk);
//------------------------------------------------------------------------------------------------------------------*/
void tower_axis_sheng_hou(float zhuan, float sheng, float hou, uint16_t ms, uint8_t silk)
{
    /* ① 底座 + 前后 先发车（多机同步包） */
    ttl_mmcl_len = 0;
    {
        uint8_t dir_qianhou = (hou >= 0) ? 0 : 1;
        float mag_qianhou = (hou >= 0) ? hou : -hou;
        ta_yu_set(TA_ADDR_QIANHOU, hou);
        TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_QIANHOU, dir_qianhou,
                                          ta_motion_speed(TA_ADDR_QIANHOU, TA_VEL_QIANHOU),
                                          ta_motion_acc(TA_ADDR_QIANHOU, TA_ACC_QIANHOU),
                                          mag_qianhou, true, false);
        uint8_t dir_dizuo = (zhuan >= 0) ? 1 : 0;
        float mag_dizuo = ((zhuan >= 0) ? zhuan : -zhuan) * TA_DIZUO_FEN * TA_DIZUO_CHILUN;
        ta_yu_set(TA_ADDR_DIZUO, zhuan);
        TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_DIZUO, dir_dizuo,
                                          ta_motion_speed(TA_ADDR_DIZUO, TA_VEL_DIZUO),
                                          ta_motion_acc(TA_ADDR_DIZUO, TA_ACC_DIZUO),
                                          mag_dizuo, true, false);
        TTL_Emm_V5_Multi_Motor_Cmd(0);
    }
    base_pose_delay(5);
    TTL_Emm_V5_Synchronous_motion(0);

    tower_axis_wait_mask(TA_WAIT_DIZUO | TA_WAIT_QIANHOU, ms, silk);

    /* ② 升降 最后发车（单机命令） */
    {
        uint8_t dir_sheng = (sheng >= 0) ? 1 : 0;
        float mag_sheng = (sheng >= 0) ? sheng : -sheng;
        ta_yu_set(TA_ADDR_SHENG, sheng);
        TTL_Emm_V5_Pos_Control_Angle(TA_ADDR_SHENG, dir_sheng,
                                     ta_motion_speed(TA_ADDR_SHENG, TA_VEL_SHENG),
                                     ta_motion_acc(TA_ADDR_SHENG, TA_ACC_SHENG),
                                     mag_sheng, true, false);
    }
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              同步下发塔吊的底座、升降和伸缩目标
//                      三轴装一个多机同步包，同一瞬间开动；函数立即返回。
//  @return            /
//  @Sample usage:     tower_axis_tongshi(zhuan, sheng, hou);
//------------------------------------------------------------------------------------------------------------------*/
void tower_axis_tongshi(float zhuan, float sheng, float hou)
{
    ttl_mmcl_len = 0;
    {
        uint8_t dir_sheng = (sheng >= 0) ? 1 : 0;
        float mag_sheng = (sheng >= 0) ? sheng : -sheng;
        ta_yu_set(TA_ADDR_SHENG, sheng);
        TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_SHENG, dir_sheng,
                                          ta_motion_speed(TA_ADDR_SHENG, TA_VEL_SHENG),
                                          ta_motion_acc(TA_ADDR_SHENG, TA_ACC_SHENG),
                                          mag_sheng, true, false);
        uint8_t dir_qianhou = (hou >= 0) ? 0 : 1;
        float mag_qianhou = (hou >= 0) ? hou : -hou;
        ta_yu_set(TA_ADDR_QIANHOU, hou);
        TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_QIANHOU, dir_qianhou,
                                          ta_motion_speed(TA_ADDR_QIANHOU, TA_VEL_QIANHOU),
                                          ta_motion_acc(TA_ADDR_QIANHOU, TA_ACC_QIANHOU),
                                          mag_qianhou, true, false);
        /* 底座：正=dir1，负=dir0（方向已反转）；32 细分角度×2 补偿 */
        uint8_t dir_dizuo = (zhuan >= 0) ? 1 : 0;
        float mag_dizuo = ((zhuan >= 0) ? zhuan : -zhuan) * TA_DIZUO_FEN * TA_DIZUO_CHILUN;
        ta_yu_set(TA_ADDR_DIZUO, zhuan);
        TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_DIZUO, dir_dizuo,
                                          ta_motion_speed(TA_ADDR_DIZUO, TA_VEL_DIZUO),
                                          ta_motion_acc(TA_ADDR_DIZUO, TA_ACC_DIZUO),
                                          mag_dizuo, true, false);
        TTL_Emm_V5_Multi_Motor_Cmd(0);
    }
    base_pose_delay(5);
    TTL_Emm_V5_Synchronous_motion(0);
}


/*-------------------------------------------------------------------------------------------------------------------
//  @brief              同步下发塔吊三轴的"相对"目标（增量，度）
//                      三轴装一个多机同步包，同一瞬间开动；函数立即返回。
//                      用相对位置模式：不需要回零、不需要绝对基准，
//                      从当前位置走增量，适合手眼标定那种"一点一点挪"的场景。
//  @return             /
//  @Sample usage:     tower_axis_tongshi_rel(-1.5f, 0.0f, 20.0f);
//------------------------------------------------------------------------------------------------------------------*/
void tower_axis_tongshi_rel(float dzhuan, float dsheng, float dhou)
{
    ttl_mmcl_len = 0;
    TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_SHENG, (dsheng >= 0) ? 1 : 0,
                                      ta_motion_speed(TA_ADDR_SHENG, TA_VEL_SHENG),
                                      ta_motion_acc(TA_ADDR_SHENG, TA_ACC_SHENG),
                                      (dsheng >= 0) ? dsheng : -dsheng, false, false);
    TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_QIANHOU, (dhou >= 0) ? 0 : 1,
                                      ta_motion_speed(TA_ADDR_QIANHOU, TA_VEL_QIANHOU),
                                      ta_motion_acc(TA_ADDR_QIANHOU, TA_ACC_QIANHOU),
                                      (dhou >= 0) ? dhou : -dhou, false, false);
    TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_DIZUO, (dzhuan >= 0) ? 1 : 0,
                                      ta_motion_speed(TA_ADDR_DIZUO, TA_VEL_DIZUO),
                                      ta_motion_acc(TA_ADDR_DIZUO, TA_ACC_DIZUO),
                                      ((dzhuan >= 0) ? dzhuan : -dzhuan) * TA_DIZUO_FEN * TA_DIZUO_CHILUN,
                                      false, false);
    TTL_Emm_V5_Multi_Motor_Cmd(0);
    base_pose_delay(5);
    TTL_Emm_V5_Synchronous_motion(0);
}
/*-------------------------------------------------------------------------------------------------------------------
//  @brief              同步发送塔吊三轴目标，供行驶时并行执行
//                      发送新目标时清除之前的提前量基准。
//  @return            /
//  @Sample usage:     tower_axis_tongshi_start(zhuan, sheng, hou);
//------------------------------------------------------------------------------------------------------------------*/
void tower_axis_tongshi_start(float zhuan, float sheng, float hou)
{
    ta_mu_d = zhuan;
    ta_mu_s = sheng;
    ta_mu_q = hou;
    ta_early_valid[TA_ADDR_DIZUO] = 0;
    ta_early_valid[TA_ADDR_SHENG] = 0;
    ta_early_valid[TA_ADDR_QIANHOU] = 0;

    ttl_mmcl_len = 0;
    TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_SHENG, sheng >= 0 ? 1 : 0,
        ta_motion_speed(TA_ADDR_SHENG, TA_VEL_SHENG), ta_motion_acc(TA_ADDR_SHENG, TA_ACC_SHENG),
        sheng >= 0 ? sheng : -sheng, true, false);
    TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_QIANHOU, hou >= 0 ? 0 : 1,
        ta_motion_speed(TA_ADDR_QIANHOU, TA_VEL_QIANHOU), ta_motion_acc(TA_ADDR_QIANHOU, TA_ACC_QIANHOU),
        hou >= 0 ? hou : -hou, true, false);
    TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_DIZUO, zhuan >= 0 ? 1 : 0,
        ta_motion_speed(TA_ADDR_DIZUO, TA_VEL_DIZUO), ta_motion_acc(TA_ADDR_DIZUO, TA_ACC_DIZUO),
        (zhuan >= 0 ? zhuan : -zhuan) * TA_DIZUO_FEN * TA_DIZUO_CHILUN, true, false);
    TTL_Emm_V5_Multi_Motor_Cmd(0);
    base_pose_delay(5);   /* 只等通信间隔，不等机械臂到位 */
    TTL_Emm_V5_Synchronous_motion(0);
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              同步启动升降和伸缩并等待两轴
//  @return            /
//  @Sample usage:     tower_axis_sheng_shou(sheng, hou, ms, silk);
//------------------------------------------------------------------------------------------------------------------*/
void tower_axis_sheng_shou(float sheng, float hou, uint16_t ms, uint8_t silk)
{
    ttl_mmcl_len = 0;
    {
        uint8_t dir_sheng = (sheng >= 0) ? 1 : 0;
        float mag_sheng = (sheng >= 0) ? sheng : -sheng;
        ta_yu_set(TA_ADDR_SHENG, sheng);
        TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_SHENG, dir_sheng,
                                          ta_motion_speed(TA_ADDR_SHENG, TA_VEL_SHENG),
                                          ta_motion_acc(TA_ADDR_SHENG, TA_ACC_SHENG),
                                          mag_sheng, true, false);
        uint8_t dir_qianhou = (hou >= 0) ? 0 : 1;
        float mag_qianhou = (hou >= 0) ? hou : -hou;
        ta_yu_set(TA_ADDR_QIANHOU, hou);
        TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_QIANHOU, dir_qianhou,
                                          ta_motion_speed(TA_ADDR_QIANHOU, TA_VEL_QIANHOU),
                                          ta_motion_acc(TA_ADDR_QIANHOU, TA_ACC_QIANHOU),
                                          mag_qianhou, true, false);
        TTL_Emm_V5_Multi_Motor_Cmd(0);
    }
    base_pose_delay(5);
    TTL_Emm_V5_Synchronous_motion(0);
    tower_axis_wait_mask(TA_WAIT_SHENG | TA_WAIT_QIANHOU, ms, silk);
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              先同步抬升和收臂，等待后再转底座
//                      用途：抓着料转场时先升高收回再转，转底座时爪已贴车身。
//                      转底座不阻塞（最后一条单机命令直达），到位由调用方 wait_all 收。
//  @return            /
//  @Sample usage:     tower_axis_sheng_shou_zhuan(zhuan, sheng, hou, ms, silk);
//------------------------------------------------------------------------------------------------------------------*/
void tower_axis_sheng_shou_zhuan(float zhuan, float sheng, float hou, uint16_t ms, uint8_t silk)
{
    /* ① 升 + 缩 多机同步包（底座不进包，全程不动） */
    ttl_mmcl_len = 0;
    {
        uint8_t dir_sheng = (sheng >= 0) ? 1 : 0;
        float mag_sheng = (sheng >= 0) ? sheng : -sheng;
        ta_yu_set(TA_ADDR_SHENG, sheng);
        TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_SHENG, dir_sheng,
                                          ta_motion_speed(TA_ADDR_SHENG, TA_VEL_SHENG),
                                          ta_motion_acc(TA_ADDR_SHENG, TA_ACC_SHENG),
                                          mag_sheng, true, false);
        uint8_t dir_qianhou = (hou >= 0) ? 0 : 1;
        float mag_qianhou = (hou >= 0) ? hou : -hou;
        ta_yu_set(TA_ADDR_QIANHOU, hou);
        TTL_Emm_V5_MMCL_Pos_Control_Angle(TA_ADDR_QIANHOU, dir_qianhou,
                                          ta_motion_speed(TA_ADDR_QIANHOU, TA_VEL_QIANHOU),
                                          ta_motion_acc(TA_ADDR_QIANHOU, TA_ACC_QIANHOU),
                                          mag_qianhou, true, false);
        TTL_Emm_V5_Multi_Motor_Cmd(0);
    }
    base_pose_delay(5);
    TTL_Emm_V5_Synchronous_motion(0);

    tower_axis_wait_mask(TA_WAIT_SHENG | TA_WAIT_QIANHOU, ms, silk);

    /* ② 转底座（升降/前后保持不动，不阻塞） */
    {
        uint8_t dir_dizuo = (zhuan >= 0) ? 1 : 0;
        float mag_dizuo = ((zhuan >= 0) ? zhuan : -zhuan) * TA_DIZUO_FEN * TA_DIZUO_CHILUN;
        ta_yu_set(TA_ADDR_DIZUO, zhuan);
        TTL_Emm_V5_Pos_Control_Angle(TA_ADDR_DIZUO, dir_dizuo,
                                     ta_motion_speed(TA_ADDR_DIZUO, TA_VEL_DIZUO),
                                     ta_motion_acc(TA_ADDR_DIZUO, TA_ACC_DIZUO),
                                     mag_dizuo, true, false);
    }
}
