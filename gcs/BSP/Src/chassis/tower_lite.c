#include "tower_lite.h"
#include "v7_config.h"
#include "Base_motor.h"
#include "servo.h"
#include "X_V2_TLL.h"
#include "cmsis_os2.h"

/* ★ 仿真模式：车不上电时，塔吊电机不响应，等到位会一直超时。
   置 1 后所有轴动作不发 UART、所有等待立即返回成功，
   让上层流程逻辑能完整跑完（用于台架联调）。正式跑车前必须置 0。 */
volatile uint8_t tower_sim_mode = 0;
#include "usart.h"
#include "main.h"
#include <math.h>
#include <stdlib.h>

/* 精简版塔吊：只做回零 + 底座调转。
   底层用 X_V2_TLL.c 的 Emm V5 驱动（USART3, 921600）。
   地址：1=底座旋转, 2=升降, 3=前后 */

#define TL_ADDR_DIZUO    1
#define TL_ADDR_SHENG    2
#define TL_ADDR_QIANHOU  3

/* 回零模式：0=单圈就近 1=单圈单向 2=碰撞回零 3=限位回零 */
#define TL_HOME_DIZUO_MODE   1   /* 底座：单圈单向回零（照原工程 TA_HOME_DIZUO_MODE=1） */
#define TL_HOME_QIANHOU_MODE 2   /* 前后：碰撞回零（照原工程，会一直伸到最长处撞停） */
#define TL_HOME_ZERO_COUNTS    2185  /* 约 12 度 */

static const v7_tower_profile_t transfer_profile = V7_TRANSFER_TOWER;
static const v7_tower_profile_t pickup_profile = V7_PICK_TOWER;

/* 独立单轴接口和转场姿态保留原参数。 */
#define TL_ACC_DIZUO   200
#define TL_ACC_SHENG   242
/* 底座带 2.5 齿轮，命令角度要乘补偿；且方向与底座反 */
#define TL_ACC_QIANHOU 200    /* 前后伸缩轴加速度档位 */

void tower_lift_set_enabled(uint8_t enabled)
{
    TTL_Emm_V5_En_Control(TL_ADDR_SHENG, enabled != 0U, false);
}

void tower_lite_init(void)
{
    /* 使能三轴 */
    TTL_Emm_V5_En_Control(TL_ADDR_DIZUO, true, false);
    osDelay(25U);
    tower_lift_set_enabled(1U);
    osDelay(25U);
    TTL_Emm_V5_En_Control(TL_ADDR_QIANHOU, true, false);
}

volatile int16_t tower_lite_home_ack[2];
static int32_t tower_lite_home_start[2];
volatile int16_t tower_lite_home_status[2];
volatile int32_t tower_lite_home_position[2];
volatile uint8_t tower_lite_home_fault;

uint8_t tower_lite_home(void)
{
    const uint8_t addr[2] = {TL_ADDR_QIANHOU, TL_ADDR_DIZUO};
    const uint8_t mode[2] = {TL_HOME_QIANHOU_MODE, TL_HOME_DIZUO_MODE};
    for (uint8_t i = 0U; i < 2U; ++i)
        tower_lite_home_start[i] = TTL_read_pos(addr[i]);
    for (uint8_t i = 0U; i < 2U; ++i)
    {
        /* Near the calibrated base zero, use single-turn nearest homing.
           Directional homing can otherwise request almost a full turn. */
        uint8_t home_mode = mode[i];
        if (addr[i] == TL_ADDR_DIZUO &&
            tower_lite_home_start[i] >= -1820 && tower_lite_home_start[i] <= 1820)
            home_mode = 0U;
        int16_t ack = TTL_Emm_V5_Origin_Trigger_Status(addr[i], home_mode, false);
        if (ack == 0xE2)
        {
            (void)TTL_Emm_V5_En_Control(addr[i], true, false);
            osDelay(60U);
            ack = TTL_Emm_V5_Origin_Trigger_Status(addr[i], home_mode, false);
        }
        tower_lite_home_ack[i] = ack;
        osDelay(25U);
    }
    return TTL_Emm_V5_Origin_Acknowledged(tower_lite_home_ack[0]) &&
           TTL_Emm_V5_Origin_Acknowledged(tower_lite_home_ack[1]);
}

/* Per axis: raw 0x3B reply (-1 if absent), encoder counts and 0x3A arrival. */
volatile int8_t tower_lite_home_arrived[2];

/* ACK loss only: no further motion commands. Require healthy drives,
   homing complete, arrival and four agreeing encoder samples on both axes. */
uint8_t tower_home_feedback_ok(void)
{
    const uint8_t axes[]={TL_ADDR_QIANHOU,TL_ADDR_DIZUO};
    uint32_t start=HAL_GetTick();
    uint8_t stable=0;
    int32_t last[2]={-999999,-999999};
    while (HAL_GetTick()-start<3500U) {
        uint8_t both=1;
        for (int i=0;i<2;i++) {
            uint8_t r[4],a=axes[i];
            if (!TTL_EmmV5_Query(a,0x3B,r,4)) {both=0;continue;}
            if (r[2]&8U) return 0;
            if ((r[2]&15U)!=3U || TTL_read_arrived(a)!=1 || !TTL_EmmV5_DriveHealthy(a)) {
                both=0;continue;
            }
            int32_t p=TTL_read_pos(a);
            if (p < -TL_HOME_ZERO_COUNTS || p > TL_HOME_ZERO_COUNTS) {both=0;continue;}
            if (p<last[i]-64 || p>last[i]+64) both=0;
            last[i]=p;
        }
        stable=both?stable+1:0;
        if (stable>=4 && HAL_GetTick()-start>=250U) return 1;
        base_pose_delay(50U);
    }
    return 0;
}

uint8_t tower_lite_wait_home(uint32_t timeout_ms)
{
    const uint8_t addr[2] = {TL_ADDR_QIANHOU, TL_ADDR_DIZUO};
    uint8_t stable[2] = {0U, 0U};
    uint8_t started[2] = {TTL_Emm_V5_Origin_Acknowledged(tower_lite_home_ack[0]),
                          TTL_Emm_V5_Origin_Acknowledged(tower_lite_home_ack[1])};
    int32_t previous[2] = {-999999, -999999};
    int32_t initial[2] = {tower_lite_home_start[0], tower_lite_home_start[1]};
    uint32_t start = HAL_GetTick(), last_push_progress = start;
    int32_t last_push = -999999;
    tower_lite_home_fault = 0U;
    while (HAL_GetTick() - start < timeout_ms)
    {
        for (uint8_t i = 0U; i < 2U; ++i)
        {
            uint8_t reply[4];
            uint8_t received = TTL_EmmV5_Query(addr[i], 0x3BU, reply, sizeof(reply));
            tower_lite_home_status[i] = received ? reply[2] : -1;
            if (received && (reply[2] & 0x08U))
            {
                tower_lite_home_fault = i + 1U;
                goto failed;
            }
            int32_t position = TTL_read_pos(addr[i]);
            tower_lite_home_position[i] = position;
            if (position != -999999 && initial[i] == -999999) initial[i] = position;
            if ((received && (reply[2] & 0x04U)) ||
                (position != -999999 &&
                 (position - initial[i] > 1820 || initial[i] - position > 1820)))
                started[i] = 1U;
            int8_t arrived = TTL_read_arrived(addr[i]);
            /* A base already at its single-turn zero may finish before the
               first poll. Require the drive status, arrival and encoder to agree. */
            if (addr[i] == TL_ADDR_DIZUO && received && (reply[2] & 0x0FU) == 0x03U &&
                arrived == 1 && initial[i] >= -364 && initial[i] <= 364 &&
                position >= -364 && position <= 364)
                started[i] = 1U;
            if (!started[i] && tower_lite_home_ack[i] >= 0)
            {
                tower_lite_home_fault = 5U + i;
                goto failed;
            }
            tower_lite_home_arrived[i] = arrived;
            if (i == 0U && position != -999999 &&
                (last_push == -999999 || position - last_push > 64 || last_push - position > 64))
            {
                last_push = position;
                last_push_progress = HAL_GetTick();
            }
            /* 0x3B describes homing; 0x3A is an alternative when that
               reply is unavailable. Both require stationary encoder feedback. */
            uint8_t idle = received ? (reply[2] & 0x04U) == 0U : arrived == 1;
            if (HAL_GetTick() - start >= 250U && started[i] && idle &&
                position >= -TL_HOME_ZERO_COUNTS && position <= TL_HOME_ZERO_COUNTS &&
                position - previous[i] >= -64 && position - previous[i] <= 64)
                stable[i] = stable[i] < 4U ? stable[i] + 1U : 4U;
            else
                stable[i] = 0U;
            previous[i] = position;
        }
        if (stable[0] >= 4U && stable[1] >= 4U) return 1U;
        if (HAL_GetTick() - start >= 1800U && (!started[0] || !started[1]))
        {
            tower_lite_home_fault = !started[0] ? 7U : 8U;
            goto failed;
        }
        /* During collision homing the drive can hold near zero while its
           own stall timer finishes. Continue polling without retriggering. */
        /* A missed status frame must not shorten the settling window. */
        uint32_t push_wait = last_push >= -TL_HOME_ZERO_COUNTS &&
                             last_push <= TL_HOME_ZERO_COUNTS ? 2500U : 1800U;
        if (stable[0] == 0U && HAL_GetTick() - last_push_progress >= push_wait)
        {
            tower_lite_home_fault = 3U;
            goto failed;
        }
        osDelay(50U);
    }
    tower_lite_home_fault = 4U;
failed:
    TTL_Emm_V5_Origin_Interrupt(TL_ADDR_QIANHOU);
    TTL_Emm_V5_Origin_Interrupt(TL_ADDR_DIZUO);
    TTL_Emm_V5_Stop_Now(TL_ADDR_QIANHOU, false);
    TTL_Emm_V5_Stop_Now(TL_ADDR_DIZUO, false);
    return 0U;
}

void tower_lite_turn(float angle_deg)
{
    /* 底座转到指定角度（电机轴角度，带符号），非阻塞。
       内部 TTL_Emm_V5_Pos_Control_Angle 会把角度换成脉冲。 */
    uint8_t dir = angle_deg >= 0.0f ? 1 : 0;
    float mag = fabsf(angle_deg);
    TTL_Emm_V5_Pos_Control_Angle(TL_ADDR_DIZUO, dir,
                                 TL_VEL_DIZUO, TL_ACC_DIZUO,
                                 mag, true, false);
}

void tower_lite_stop(void)
{
    TTL_Emm_V5_Stop_Now(TL_ADDR_DIZUO, false);
    TTL_Emm_V5_Stop_Now(TL_ADDR_SHENG, false);
    TTL_Emm_V5_Stop_Now(TL_ADDR_QIANHOU, false);
}

void tower_planar_wait_delay(uint32_t sent_at)
{
    const uint32_t elapsed = HAL_GetTick() - sent_at;
    if (elapsed < TL_PLANAR_DELAY_MS)
        base_pose_delay(TL_PLANAR_DELAY_MS - elapsed);
}

/* ===== 前后伸缩轴（爪子伸出/收回）=====
   角度约定：0=前伸到头，数增大=收缩；方向沿用 tower_* 的 dir 规则
   （hou>=0 时 dir=0）。非阻塞，只发一条位置命令。 */
static uint8_t tower_send_push(float angle_deg, v7_axis_profile_t motion)
{
    /* 省赛方案 ta_qianhou_move：3 号平推驱动使用 MMCL 广播包。 */
    if (angle_deg < TL_QIANHOU_HOME_DEG) angle_deg = TL_QIANHOU_HOME_DEG;
    if (angle_deg > TL_QIANHOU_STOW_DEG) angle_deg = TL_QIANHOU_STOW_DEG;
    const ttl_position_command_t command = {
        TL_ADDR_QIANHOU, 0U, motion.rpm, motion.acceleration, angle_deg, true
    };
    return TTL_EmmV5_SendPositionBatch(&command, 1U);
}

void tower_qianhou_move_profile(float angle_deg, uint16_t rpm)
{
    const v7_axis_profile_t motion = {TL_LIMIT_RPM(rpm, TL_VEL_QIANHOU), TL_ACC_QIANHOU};
    (void)tower_send_push(angle_deg, motion);
}

/* Keep the manual calibration path and physical homing origin separate. */
static float work_push_target(float angle_deg)
{
    if (angle_deg < V7_PUSH_WORK_MIN_DEG) return V7_PUSH_WORK_MIN_DEG;
    if (angle_deg > TL_QIANHOU_STOW_DEG) return TL_QIANHOU_STOW_DEG;
    return angle_deg;
}

uint8_t tower_track_push_position(float angle_deg)
{
    return tower_send_push(work_push_target(angle_deg), pickup_profile.push);
}

uint8_t tower_transfer_push_position(float angle_deg)
{
    return tower_send_push(work_push_target(angle_deg), transfer_profile.push);
}

uint8_t tower_qianhou_move_timed(float angle_deg)
{
    angle_deg = work_push_target(angle_deg);
    if (tower_transfer_push_position(angle_deg) &&
        tower_qianhou_wait_position(angle_deg, 3500U)) return 1U;
    tower_qianhou_stop();
    return 0U;
}

void tower_qianhou_move(float angle_deg)
{
    tower_qianhou_move_profile(angle_deg, TL_VEL_QIANHOU);
}

void tower_qianhou_stop(void)
{
    TTL_Emm_V5_Stop_Now(TL_ADDR_QIANHOU, false);
}

void tower_qianhou_stow(void)
{
    tower_qianhou_move(TL_QIANHOU_STOW_DEG);   /* 收缩工作位 */
}

void tower_qianhou_extend(void)
{
    tower_qianhou_move(TL_QIANHOU_WORK_DEG);   /* 220=伸出工作位 */
}


/* ===== 升降轴 ===== */

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              升降轴转到指定角度（0=零位，760=抓料高度），非阻塞
//  @param             sheng_deg 目标角度（°）
//  @Sample usage:     tower_sheng_move(760.0f);
//------------------------------------------------------------------------------------------------------------------*/
extern volatile uint8_t ttl_pos_tx_status;
volatile uint8_t tower_lift_tx_status;
/* 1: transmit, 2: missing encoder, 3: wrong direction/overrun,
   4: timeout, 5: no progress. */
volatile uint8_t tower_lift_fault;
volatile uint8_t tower_grasp_read_fault;
volatile int32_t tower_drop_dbg_start;
volatile int32_t tower_drop_dbg_position;

/* Match the reference project's single-axis tower_sheng command. */
static void tower_lift_send(int32_t target, v7_axis_profile_t motion, uint8_t absolute)
{
    float angle = fabsf(target * (360.0f / 65536.0f));
    TTL_Emm_V5_Pos_Control_Angle(TL_ADDR_SHENG, target < 0 ? 1U : 0U,
                                 motion.rpm, motion.acceleration,
                                 angle, absolute != 0U, false);
    tower_lift_tx_status = ttl_pos_tx_status;
}

/* Ten motor degrees, rounded to the nearest encoder count. */
#define TL_AXIS_TARGET_TOLERANCE_COUNTS 1820
#define TL_LIFT_TRIM_LIMIT_COUNTS 2731
#define TL_GRASP_IMMEDIATE_ARRIVAL_COUNTS 364 /* 2 degrees at the final grasp target. */

static struct
{
    int32_t start, target, sign, previous;
    uint32_t began, last_feedback, last_poll, last_progress;
    v7_axis_profile_t motion;
    uint8_t in_window, steady_reads, trimmed, active, resent, relative, tracking;
} lift_move;

void tower_grasp_lift_stop(void)
{
    TTL_Emm_V5_Stop_Now(TL_ADDR_SHENG, false);
    lift_move.active = 0U;
}

static void tower_lift_begin_mode(int32_t start, int32_t target, v7_axis_profile_t motion, uint8_t relative)
{
    lift_move.start = lift_move.previous = start;
    tower_drop_dbg_position = start;
    lift_move.target = target;
    lift_move.sign = target < start ? -1 : 1;
    lift_move.began = lift_move.last_feedback = lift_move.last_poll = HAL_GetTick();
    lift_move.last_progress = lift_move.began;
    lift_move.in_window = lift_move.steady_reads = lift_move.trimmed = lift_move.resent = 0U;
    lift_move.active = 1U;
    lift_move.motion = motion;
    lift_move.relative = relative;
    lift_move.tracking = 0U;
    tower_lift_fault = 0U;
    tower_lift_send(relative ? target - start : target, motion, !relative);
}

static void tower_lift_begin(int32_t start, int32_t target, v7_axis_profile_t motion)
{
    tower_lift_begin_mode(start, target, motion, 0U);
}

static int8_t tower_lift_poll(uint8_t final_grasp, uint8_t held_ascent)
{
    int32_t position, remaining, delta;
    uint32_t now = HAL_GetTick();
    if (!lift_move.active) return -1;
    if (tower_lift_tx_status != HAL_OK)
    {
        tower_lift_fault = 1U;
        goto failed;
    }
    /* Raw tracking owns the preview deadline. The regular final drop and
       recovery moves retain the fixed motor timeout. */
    if (!lift_move.tracking && now - lift_move.began >= 5000U)
    {
        tower_lift_fault = 4U;
        goto failed;
    }
    const uint8_t near_top = held_ascent &&
        tower_drop_dbg_position >= lift_move.target - 2 * TL_HELD_TURN_COUNTS &&
        tower_drop_dbg_position < lift_move.target - TL_HELD_TURN_COUNTS;
    if (now - lift_move.last_poll < (near_top ? 10U : final_grasp ? 20U : 30U)) return 0;
    lift_move.last_poll = now;

    position = TTL_read_pos(TL_ADDR_SHENG);
    if (position == -999999)
    {
        if (!final_grasp || now - lift_move.last_feedback >= 120U)
            lift_move.in_window = 0U;
        lift_move.steady_reads = 0U;
        if (now - lift_move.last_feedback >= 850U)
        {
            tower_lift_fault = 2U;
            goto failed;
        }
        return 0;
    }
    lift_move.last_feedback = now;
    tower_drop_dbg_position = position;
    if (lift_move.tracking)
    {
        const int32_t deepest = (int32_t)lroundf(TL_MOVING_GRASP_LIMIT_DEG * (65536.0f / 360.0f));
        if (position < deepest - TL_LIFT_TRIM_LIMIT_COUNTS ||
            position > tower_drop_dbg_start + TL_AXIS_TARGET_TOLERANCE_COUNTS)
        {
            tower_lift_fault = 3U;
            goto failed;
        }
        remaining = lift_move.target - position;
        delta = position - lift_move.previous;
        if (delta < -64 || delta > 64 ||
            (remaining >= -TL_AXIS_TARGET_TOLERANCE_COUNTS &&
             remaining <= TL_AXIS_TARGET_TOLERANCE_COUNTS))
        {
            lift_move.previous = position;
            lift_move.last_progress = now;
        }
        else if (now - lift_move.last_progress >= 1500U)
        {
            tower_lift_fault = 5U;
            goto failed;
        }
        else if (!lift_move.resent && now - lift_move.last_progress >= 650U)
        {
            lift_move.resent = 1U;
            tower_lift_send(lift_move.target, lift_move.motion, 1U);
        }
        /* A moving preview setpoint can reverse as the relative error changes. */
        return 0;
    }
    remaining = (lift_move.target - position) * lift_move.sign;
    if ((position - lift_move.start) * lift_move.sign < -900 ||
        remaining < -TL_LIFT_TRIM_LIMIT_COUNTS)
    {
        tower_lift_fault = 3U;
        goto failed;
    }

    /* Retry against the same encoder target, using the latest position. */
    if (remaining > TL_AXIS_TARGET_TOLERANCE_COUNTS &&
        position >= lift_move.start - 64 && position <= lift_move.start + 64)
    {
        if (now - lift_move.began >= 1500U)
        {
            tower_lift_fault = 5U;
            goto failed;
        }
        if (!lift_move.resent && now - lift_move.began >= 600U)
        {
            lift_move.resent = 1U;
            tower_lift_send(lift_move.relative ? lift_move.target - position : lift_move.target,
                            lift_move.motion, !lift_move.relative);
        }
    }

    if (remaining >= -TL_AXIS_TARGET_TOLERANCE_COUNTS &&
        remaining <= TL_AXIS_TARGET_TOLERANCE_COUNTS)
    {
        if ((final_grasp && remaining >= -TL_GRASP_IMMEDIATE_ARRIVAL_COUNTS &&
             remaining <= TL_GRASP_IMMEDIATE_ARRIVAL_COUNTS) ||
            ++lift_move.in_window >= 3U)
        {
            lift_move.active = 0U;
            return 1;
        }
    }
    else
        lift_move.in_window = 0U;

    delta = position - lift_move.previous;
    lift_move.previous = position;
    if (delta < -32 || delta > 32)
        lift_move.steady_reads = 0U;
    else if (lift_move.steady_reads < 5U)
        lift_move.steady_reads++;

    if (!lift_move.trimmed && lift_move.steady_reads >= 5U &&
        (remaining < -TL_AXIS_TARGET_TOLERANCE_COUNTS ||
         remaining > TL_AXIS_TARGET_TOLERANCE_COUNTS) &&
        remaining >= -TL_LIFT_TRIM_LIMIT_COUNTS && remaining <= TL_LIFT_TRIM_LIMIT_COUNTS)
    {
        lift_move.trimmed = 1U;
        tower_lift_send(lift_move.relative ? lift_move.target - position : lift_move.target,
                        lift_move.motion, !lift_move.relative);
    }
    return 0;

failed:
    tower_grasp_lift_stop();
    return -1;
}

int8_t tower_grasp_lift_poll(void)
{
    return tower_lift_poll(0U, 0U);
}

int8_t tower_grasp_final_lift_poll(void)
{
    return tower_lift_poll(1U, 0U);
}

static uint8_t tower_lift_wait(void)
{
    int8_t result;
    while ((result = tower_grasp_lift_poll()) == 0) HAL_Delay(5U);
    return result > 0;
}

static uint8_t tower_lift_move_to_count(int32_t start, int32_t target)
{
    tower_lift_begin(start, target, transfer_profile.lift);
    return tower_lift_wait();
}

static int32_t tower_read_position_retry(uint8_t address);

static void lift_wait_with_poll(uint32_t ms, int32_t position,
                                void (*poll)(int32_t position, void *context), void *context)
{
    if (!poll)
    {
        osDelay(ms);
        return;
    }
    for (uint32_t waited = 0U; waited < ms; waited += 10U)
    {
        poll(position, context);
        osDelay(10U);
    }
}

uint8_t tower_lift_move_calibrated_with_poll(float degrees, uint16_t rpm,
                                            void (*poll)(int32_t position, void *context),
                                            void *context)
{
    return tower_lift_move_monitored(degrees, rpm, poll, context, NULL);
}

uint8_t tower_lift_move_monitored(float degrees, uint16_t rpm,
                                  void (*poll)(int32_t, void *), void *context,
                                  tower_position_reader_t read_position)
{
    const v7_axis_profile_t motion = {rpm, transfer_profile.lift.acceleration};
    const int32_t target = (int32_t)lroundf(-degrees * (65536.0f / 360.0f));
    const int32_t tolerance = 2185; /* 12 encoder degrees */
    uint8_t stable = 0U;
    uint8_t read_ok = 0U;
    uint8_t retried = 0U;
    int32_t previous = -999999;
    tower_lift_fault = 0U;
    int32_t initial;
    int32_t last_position = -999999;
    const uint32_t feedback_start = HAL_GetTick();
    do
    {
        initial = read_position ? read_position(TL_ADDR_SHENG, feedback_start) :
                                  TTL_read_pos(TL_ADDR_SHENG);
        if (initial != -999999) break;
        lift_wait_with_poll(20U, last_position, poll, context);
    } while (HAL_GetTick() - feedback_start < 1100U);
    if (initial == -999999)
    {
        tower_lift_fault = 2U;
        return 0U;
    }
    last_position = initial;
    if (initial < target - tolerance || initial > target + tolerance)
    {
        tower_lift_send(target, motion, 1U);
        if (tower_lift_tx_status != HAL_OK)
        {
            tower_lift_fault = 1U;
            return 0U;
        }
        if (read_position) last_position = -999999;
        lift_wait_with_poll(70U, last_position, poll, context);
    }
    const uint32_t start = HAL_GetTick();
    uint32_t last_feedback = start;
    while (HAL_GetTick() - start < 5000U)
    {
        const int32_t position = read_position ? read_position(TL_ADDR_SHENG, last_feedback) :
                                                TTL_EmmV5_QueryPosition(TL_ADDR_SHENG);
        if (position != -999999)
        {
            last_position = position;
            last_feedback = HAL_GetTick();
            read_ok = 1U;
            tower_drop_dbg_position = position;
            if (position >= target - tolerance && position <= target + tolerance)
            {
                /* Original drive arrival flag, with settled encoder feedback
                   as a fallback for missing or stale 0x3A replies. */
                if (TTL_read_arrived(TL_ADDR_SHENG) == 1) return 1U;
                if (position - previous >= -64 && position - previous <= 64)
                {
                    if (++stable >= 3U) return 1U;
                }
                else stable = 0U;
            }
            else
            {
                stable = 0U;
                /* Retry the identical absolute target only when valid encoder
                   feedback shows the first command never moved the axis. */
                if (!retried && HAL_GetTick() - start >= 650U &&
                    position >= initial - 256 && position <= initial + 256)
                {
                    retried = 1U;
                    tower_lift_send(target, motion, 1U);
                    if (tower_lift_tx_status != HAL_OK)
                    {
                        tower_lift_fault = 1U;
                        tower_grasp_lift_stop();
                        return 0U;
                    }
                    if (read_position) last_position = -999999;
                    lift_wait_with_poll(70U, last_position, poll, context);
                }
            }
        }
        else
        {
            stable = 0U;
            /* Do not trigger tray indexing from an old clearance sample. */
            if (read_position) last_position = -999999;
            if (HAL_GetTick() - last_feedback >= 1100U)
            {
                tower_lift_fault = 2U;
                tower_grasp_lift_stop();
                return 0U;
            }
        }
        previous = position;
        /* Poll more often just before clearance, without shortening the
           settled-position confirmation or reusing missing feedback. */
        const uint8_t near_top = poll && read_position && target == 0 &&
            last_position >= -2 * TL_HELD_TURN_COUNTS && last_position < -TL_HELD_TURN_COUNTS;
        lift_wait_with_poll(near_top ? 10U : 30U, last_position, poll, context);
    }
    const int32_t last_valid = tower_drop_dbg_position;
    tower_lift_fault = !read_ok ? 2U :
        (last_valid >= initial - 256 && last_valid <= initial + 256) ? 5U : 4U;
    tower_grasp_lift_stop();
    return 0U;
}

uint8_t tower_lift_move_calibrated(float degrees)
{
    return tower_lift_move_calibrated_with_poll(degrees, transfer_profile.lift.rpm, NULL, NULL);
}

int32_t tower_qianhou_read_position(void)
{
    return TTL_read_pos(TL_ADDR_QIANHOU);
}

volatile int32_t tower_dbg_qianhou_position = -999999;

uint8_t tower_qianhou_wait_position(float angle_deg, uint32_t timeout_ms)
{
    const int32_t target = (int32_t)lroundf(angle_deg * (65536.0f / 360.0f));
    uint32_t start = HAL_GetTick();
    uint8_t stable = 0U;
    while (HAL_GetTick() - start < timeout_ms)
    {
        int32_t position = tower_qianhou_read_position();
        tower_dbg_qianhou_position = position;
        if (angle_deg == V7_PUSH_WORK_MIN_DEG ?
            fabsf(position * (360.0f / 65536.0f) - angle_deg) <= V7_PUSH_FRONT_WINDOW_DEG :
            (position >= target - TL_AXIS_TARGET_TOLERANCE_COUNTS &&
             position <= target + TL_AXIS_TARGET_TOLERANCE_COUNTS))
        {
            if (++stable >= 3U) return 1U;
        }
        else stable = 0U;
        osDelay(35U);
    }
    return 0U;
}

static int32_t tower_read_position_retry(uint8_t address)
{
    int32_t position = -999999;
    for (uint8_t attempt = 0U; attempt < 5U && position == -999999; ++attempt)
    {
        if (attempt != 0U) HAL_Delay(15U);
        position = TTL_read_pos(address);
    }
    return position;
}

static uint8_t tower_grasp_begin_from_top(float angle_deg)
{
    const int32_t target = (int32_t)lroundf(angle_deg * (65536.0f / 360.0f));
    int32_t start = tower_read_position_retry(TL_ADDR_SHENG);
    tower_drop_dbg_start = tower_drop_dbg_position = start;
    if (start < -TL_AXIS_TARGET_TOLERANCE_COUNTS || start > TL_AXIS_TARGET_TOLERANCE_COUNTS)
    {
        tower_grasp_read_fault = start == -999999 ? 2U : 6U;
        return 0U;
    }
    tower_lift_set_enabled(1U);
    HAL_Delay(20U);
    tower_lift_begin(start, target, pickup_profile.lift);
    return 1U;
}

uint8_t tower_grasp_drop_begin(void)
{
    return tower_grasp_begin_from_top(TL_FIXED_GRASP_TARGET_DEG);
}

uint8_t tower_grasp_pre_lower_begin(float angle_deg)
{
    if (!tower_grasp_begin_from_top(fmaxf(TL_MOVING_GRASP_LIMIT_DEG, fminf(0.0f, angle_deg))))
        return 0U;
    lift_move.tracking = 1U;
    return 1U;
}

uint8_t tower_grasp_pre_lower_update(float angle_deg)
{
    if (!lift_move.active || !lift_move.tracking) return 0U;
    const float bounded = fmaxf(TL_MOVING_GRASP_LIMIT_DEG, fminf(0.0f, angle_deg));
    const int32_t target = (int32_t)lroundf(bounded * (65536.0f / 360.0f));
    if (target == lift_move.target) return 1U;
    lift_move.target = target;
    tower_lift_send(target, lift_move.motion, 1U);
    if (tower_lift_tx_status != HAL_OK) tower_lift_fault = 1U;
    return tower_lift_tx_status == HAL_OK;
}

uint8_t tower_grasp_update_lower(float angle_deg)
{
    const float counts_per_degree = 65536.0f / 360.0f;
    int32_t start = tower_read_position_retry(TL_ADDR_SHENG);
    int32_t deepest = (int32_t)lroundf(TL_FIXED_GRASP_TARGET_DEG * counts_per_degree);
    if (start < deepest - TL_AXIS_TARGET_TOLERANCE_COUNTS ||
        start > tower_drop_dbg_start + TL_AXIS_TARGET_TOLERANCE_COUNTS)
    {
        tower_grasp_read_fault = start == -999999 ? 2U : 6U;
        return 0U;
    }
    if (!isfinite(angle_deg) || angle_deg<TL_FIXED_GRASP_TARGET_DEG || angle_deg>0.f) return 0U;
    tower_lift_begin(start, (int32_t)lroundf(angle_deg * counts_per_degree),
                     pickup_profile.lift);
    return 1U;
}

uint8_t tower_test_fixed_grasp_drop(void)
{
    return tower_grasp_drop_begin() && tower_lift_wait();
}

static uint8_t tower_planar_start(float base_deg, float push_deg);

static uint8_t tower_grasp_raise(uint8_t held)
{
    if (held) tower_place_turn_state = 0U;
    int32_t start = tower_read_position_retry(TL_ADDR_SHENG);
    const int32_t grasp = (int32_t)lroundf(TL_FIXED_GRASP_TARGET_DEG * (65536.0f / 360.0f));
    if (start < grasp - TL_LIFT_TRIM_LIMIT_COUNTS ||
        start > tower_drop_dbg_start + TL_AXIS_TARGET_TOLERANCE_COUNTS)
    {
        tower_grasp_read_fault = start == -999999 ? 2U : 6U;
        return 0U;
    }
    if (start >= tower_drop_dbg_start - TL_AXIS_TARGET_TOLERANCE_COUNTS)
        return 1U;
    if (!held) return tower_lift_move_to_count(start, tower_drop_dbg_start);

    tower_lift_begin(start, tower_drop_dbg_start, transfer_profile.lift);
    for (;;)
    {
        const uint32_t previous = lift_move.last_feedback;
        const int8_t result = tower_lift_poll(0U, 1U);
        if (result < 0) break;
        if (!tower_place_turn_state && lift_move.last_feedback != previous &&
            tower_drop_dbg_position >= lift_move.target - TL_HELD_TURN_COUNTS &&
            tower_drop_dbg_position <= lift_move.target + TL_AXIS_TARGET_TOLERANCE_COUNTS)
        {
            if (!tower_planar_start(-TL_TRAY_BASE_MOTOR_DEG, TL_TRAY_PUSH_DEG))
            {
                tower_grasp_lift_stop();
                break;
            }
        }
        if (result > 0) return 1U;
        HAL_Delay(5U);
    }
    tower_lite_stop();
    tower_place_turn_state = 6U;
    return 0U;
}

uint8_t tower_grasp_recover_to_top(void)
{
    return tower_grasp_raise(0U);
}

uint8_t tower_grasp_raise_held(void)
{
    return tower_grasp_raise(1U);
}

static uint8_t tower_raise_from(float angle_deg)
{
    int32_t start = tower_read_position_retry(TL_ADDR_SHENG);
    const int32_t grasp = (int32_t)lroundf(angle_deg * (65536.0f / 360.0f));
    if (start < grasp - TL_AXIS_TARGET_TOLERANCE_COUNTS ||
        start > grasp + TL_AXIS_TARGET_TOLERANCE_COUNTS)
        return 0U;
    return tower_lift_move_to_count(start, tower_drop_dbg_start);
}

uint8_t tower_test_return_to_top(void)
{
    return tower_raise_from(TL_FIXED_GRASP_TARGET_DEG);
}

/* 2: invalid target, 3: sent, 4: planar complete, 6: motion failed. */
volatile uint8_t tower_place_turn_state;

static uint8_t tower_planar_start(float base_deg, float push_deg)
{
    tower_place_turn_state = 2U;
    if (base_deg < -TL_TRAY_BASE_MOTOR_DEG || base_deg > TL_BASE_HOME_DEG ||
        push_deg < V7_PUSH_WORK_MIN_DEG || push_deg > TL_TRAY_PUSH_DEG)
        return 0U;

    /* Absolute targets use the established home coordinate. Keep the
       original base direction and two-times drive-angle conversion. */
    const ttl_position_command_t commands[2] = {
        {TL_ADDR_DIZUO, base_deg < 0.0f ? 1U : 0U,
         transfer_profile.rotate.rpm, transfer_profile.rotate.acceleration, fabsf(base_deg) * TL_DIZUO_FEN, true},
        {TL_ADDR_QIANHOU, 0U, transfer_profile.push.rpm,
         transfer_profile.push.acceleration, push_deg, true}
    };
    if (!TTL_EmmV5_SendPositionBatch(commands, 2U))
    {
        tower_place_turn_state = 6U;
        return 0U;
    }
    tower_place_turn_state = 3U;
    return 1U;
}

/* Both encoders are in motor degrees here. Only accept a fresh pair,
   with rotation sampled last, while servicing the chassis return. */
static uint8_t tower_planar_window(float base_deg, float push_deg, uint8_t to_tray)
{
    uint8_t stable = 0U;
    const uint32_t start = HAL_GetTick();
    uint32_t last_q = start, last_d = start;
    const float push_tol = !to_tray && push_deg == V7_PUSH_WORK_MIN_DEG ?
                           V7_PUSH_FRONT_WINDOW_DEG : TL_DROP_PUSH_TOL_DEG;
    while (HAL_GetTick() - start < 5000U)
    {
        uint8_t from_status;
        base_pose_poll();
        if (to_tray && goto_xy_back_failed()) return 0U;
        const int32_t q = TTL_read_transfer_pos(TL_ADDR_QIANHOU, &from_status);
        const uint32_t q_time = HAL_GetTick();
        if (q != -999999) last_q = q_time;
        base_pose_poll();
        const int32_t d = TTL_read_transfer_pos(TL_ADDR_DIZUO, &from_status);
        const uint32_t now = HAL_GetTick();
        if (d != -999999) last_d = now;
        if (now - last_q >= 1100U || now - last_d >= 1100U ||
            now - start >= 5000U || (to_tray && goto_xy_back_failed())) return 0U;
        if (q != -999999 && d != -999999 && now - q_time <= 150U &&
            fabsf(q * (360.0f / 65536.0f) - push_deg) <= push_tol &&
            fabsf(d * (360.0f / 65536.0f) - base_deg) <= TL_S4_DROP_MOTOR_TOL_DEG)
        {
            /* Lower at the first valid tray pair. At camera home require
               three consecutive pairs before taking the next reference. */
            if (to_tray || ++stable >= 3U) return 1U;
        }
        else stable = 0U;
        base_pose_delay(5U);
    }
    return 0U;
}

static uint8_t tower_move_planar(float base_deg, float push_deg, uint8_t during_return)
{
    if (during_return && goto_xy_back_failed()) goto stop;
    if ((!during_return || tower_place_turn_state != 3U) &&
        !tower_planar_start(base_deg, push_deg)) goto stop;
    if (!tower_planar_window(base_deg, push_deg, during_return)) goto stop;
    tower_place_turn_state = 4U;
    return 1U;

stop:
    tower_place_turn_state = 6U;
    tower_lite_stop();
    return 0U;
}

/* Travel balance only. Keep the lift at its verified upper position.
   No grip, tray indexing, lift or pickup sequence is issued here. */
static uint8_t tower_set_travel_pose(uint8_t tray, uint8_t hold)
{
    const float d=tray?-TL_TRAY_BASE_MOTOR_DEG:TL_BASE_HOME_DEG;
    const float q=tray?TL_TRAY_PUSH_DEG:TL_QIANHOU_STOW_DEG;
    const int32_t target=(int32_t)lroundf(d*(65536.f/360.f));
    const int32_t limit=TL_AXIS_TARGET_TOLERANCE_COUNTS;
    int32_t lift=tower_read_position_retry(TL_ADDR_SHENG);
    if (lift < -limit || lift > limit) return 0;
    const ttl_position_command_t commands[2]={
        {TL_ADDR_DIZUO, d<0.f, TL_EMPTY_BASE_RPM,
         TL_PLANAR_ACCEL,fabsf(d)*TL_DIZUO_FEN,true},
        {TL_ADDR_QIANHOU,0,TL_VEL_QIANHOU,TL_PLANAR_ACCEL,q,true}
    };
    const int32_t push=(int32_t)lroundf(q*(65536.f/360.f));
    if (!hold && !TTL_EmmV5_SendPositionBatch(commands,2U)) goto failed;
    uint32_t start=HAL_GetTick();
    uint8_t stable=0;
    while (HAL_GetTick()-start<2500U) {
        base_pose_poll();
        int32_t pos=TTL_read_pos(TL_ADDR_DIZUO);
        base_pose_poll();
        int32_t slide=tower_qianhou_read_position();
        if (pos>=target-limit && pos<=target+limit && slide>=push-limit && slide<=push+limit) {
            if (++stable>=3) {
                base_pose_delay(50U);
                return 1U;
            }
        } else stable=0;
        base_pose_delay(25U);
    }
failed:
    TTL_Emm_V5_Stop_Now(TL_ADDR_DIZUO,false);
    TTL_Emm_V5_Stop_Now(TL_ADDR_QIANHOU,false);
    return 0;
}

uint8_t tower_travel_pose(uint8_t tray)
{
    return tower_set_travel_pose(tray, 0U);
}

uint8_t tower_confirm_tray_pose(void)
{
    /* 离站时只沿用原有升降、旋转和平推的到位确认。 */
    return tower_set_travel_pose(1U, 1U);
}

uint8_t tower_place_turn_and_retract(void)
{
    return tower_move_planar(-TL_TRAY_BASE_MOTOR_DEG, TL_TRAY_PUSH_DEG, 1U);
}

uint8_t tower_place_return_to_zero(uint8_t next_ring)
{
    if (!tower_grasp_recover_to_top()) return 0U;
    /* 爪已离盘。PWM 转位和原来的回旋、平推回位并行，不占用电机串口。 */
    if (next_ring && !servo_tray_index(next_ring - 1U) &&
        !servo_tray_index(next_ring - 1U)) return 0U;
    /* Only the turntable returns to zero. The slide stays clear of its end stop. */
    return tower_move_planar(TL_BASE_HOME_DEG, V7_PUSH_WORK_MIN_DEG, 0U);
}

uint8_t tower_place_lower(void)
{
    int32_t start = tower_read_position_retry(TL_ADDR_SHENG);
    if (start < tower_drop_dbg_start - TL_AXIS_TARGET_TOLERANCE_COUNTS ||
        start > tower_drop_dbg_start + TL_AXIS_TARGET_TOLERANCE_COUNTS)
        return 0U;
    int32_t target = tower_drop_dbg_start +
        (int32_t)lroundf(-TL_TRAY_LIFT_DEG * (65536.0f / 360.0f));
    if (goto_xy_back_failed()) return 0U;
    tower_lift_begin(start, target, transfer_profile.lift);
    for (;;)
    {
        base_pose_poll();
        if (goto_xy_back_failed())
        {
            tower_grasp_lift_stop();
            return 0U;
        }
        const int8_t result = tower_grasp_lift_poll();
        if (result != 0) return result > 0;
        base_pose_delay(5U);
    }
}

void tower_sheng_move(float sheng_deg)
{
    float mag = fabsf(sheng_deg);
    uint8_t dir = (sheng_deg >= 0.0f) ? 1U : 0U;
    TTL_Emm_V5_Pos_Control_Angle(TL_ADDR_SHENG, dir,
                                 TL_VEL_SHENG, TL_ACC_SHENG,
                                 mag, true, false);
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              三轴同时动作（底座/升降/前后），非阻塞
//                      协议与角度换算照搬原工程 tower_dizuo_tongshi：
//                      三轴装一个 MMCL 多机包同一瞬间发车，再发同步运动帧。
//  @param             zhuan 底座角度（°，带2.0*2.5齿轮补偿，方向与底座反）
//                      sheng 升降角度（°）  hou 前后角度（°，数增大=收缩）
//  @Sample usage:     tower_dizuo_tongshi(-140.0f, 760.0f, 220.0f);
//------------------------------------------------------------------------------------------------------------------*/
void tower_dizuo_tongshi(float zhuan, float sheng, float hou)
{
    uint8_t dir_dizuo = (zhuan >= 0.0f) ? 1U : 0U;   /* 底座方向反 */
    float mag_dizuo = fabsf(zhuan) * TL_DIZUO_FEN * TL_DIZUO_CHILUN;
    uint8_t dir_sheng = (sheng >= 0.0f) ? 1U : 0U;
    float mag_sheng = fabsf(sheng);
    uint8_t dir_qianhou = (hou >= 0.0f) ? 0U : 1U;
    float mag_qianhou = fabsf(hou);

    const ttl_position_command_t commands[3] = {
        {TL_ADDR_DIZUO, dir_dizuo, TL_VEL_DIZUO, TL_ACC_DIZUO, mag_dizuo, true},
        {TL_ADDR_SHENG, dir_sheng, TL_VEL_SHENG, TL_ACC_SHENG, mag_sheng, true},
        {TL_ADDR_QIANHOU, dir_qianhou, TL_VEL_QIANHOU, TL_ACC_QIANHOU, mag_qianhou, true}
    };
    (void)TTL_EmmV5_SendPositionBatch(commands, 3U);
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              等升降轴到位
//  @return            1=到位，0=超时
//  @param             timeout_ms 超时（ms）
//  @Sample usage:     tower_wait_sheng(3000);
//------------------------------------------------------------------------------------------------------------------*/
uint8_t tower_wait_sheng(uint32_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    if (tower_sim_mode) { (void)timeout_ms; return 1U; }
    while (HAL_GetTick() - t0 < timeout_ms)
    {
        if (TTL_read_arrived(TL_ADDR_SHENG) == 1)
        {
            return 1U;
        }
        HAL_Delay(20);
    }
    return 0U;
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              等三轴到位
//  @return            1=三轴都到位，0=超时
//  @param             timeout_ms 超时（ms）
//  @Sample usage:     tower_wait_all(2500);
//------------------------------------------------------------------------------------------------------------------*/
uint8_t tower_wait_all(uint32_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    if (tower_sim_mode) { (void)timeout_ms; return 1U; }
    while (HAL_GetTick() - t0 < timeout_ms)
    {
        if (TTL_read_arrived(TL_ADDR_DIZUO) == 1 &&
            TTL_read_arrived(TL_ADDR_SHENG) == 1 &&
            TTL_read_arrived(TL_ADDR_QIANHOU) == 1)
        {
            return 1U;
        }
        HAL_Delay(20);
    }
    return 0U;
}
float tower_lite_read_angle(void)
{
    int32_t pulses = TTL_read_pos(TL_ADDR_DIZUO);
    if (pulses == -999999)
        return NAN;
    /* 3200 脉冲/圈 */
    return (float)pulses * 360.0f / 3200.0f;
}
