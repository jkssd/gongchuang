#include "Base_motor.h"   /* base_control / Motor_* 原型 */
#include "bsp_hecal.h"
#include "bsp_vision.h"
#include "bsp_raw_track.h"
extern volatile int16_t vision_raw_dx;
extern volatile int16_t vision_raw_dy;
#include "tower_axis.h"
#include "tower_lite.h"
#include "bsp_claw.h"
#include "usart.h"
#include <math.h>
#include <string.h>

/* 手眼标定服务：UART4 指令 -> 三轴绝对定位 -> REPORT 回传
   协议与设计说明见 bsp_hecal.h */

#define HEC_ADDR_DIZUO    TOWER_AXIS_ADDR_DIZUO     /* 1 */
#define HEC_ADDR_SHENG    TOWER_AXIS_ADDR_SHENG     /* 2 */
#define HEC_ADDR_QIANHOU  TOWER_AXIS_ADDR_QIANHOU   /* 3 */

#define HEC_POS_BAD       0x7FFFFFFF
#define HEC_MOVE_TIMEOUT  4000U     /* 一次定位最长等多久（ms） */
#define HEC_POLL_MS       50U       /* 到位轮询周期（ms） */
#define HEC_SETTLE_CNT    2U
/* 相对点动的累计软限位（°）：没回零时唯一的防护 */
#define HEC_JOG_DZ_LIMIT  180.0f
#define HEC_JOG_SH_LIMIT  800.0f
#define HEC_JOG_QH_LIMIT  400.0f        /* 连续几次"到位"才回报，相当于再稳 100ms */

/* ===== 对外观察量（ST-LINK 可按符号直读） ===== */
volatile uint8_t  hecal_mode = 0;
volatile uint8_t  hecal_ready = 0;
volatile uint8_t  hecal_home_req = 0;
volatile float    hecal_cmd_dz = 0.0f;
volatile float    hecal_cmd_sh = 0.0f;
volatile float    hecal_cmd_qh = 0.0f;
volatile uint32_t hecal_dbg_moves = 0;
volatile uint32_t hecal_dbg_reports = 0;
volatile uint32_t hecal_dbg_dropped = 0;
volatile uint32_t hecal_dbg_timeout = 0;
volatile uint32_t hecal_dbg_tick = 0;      /* 心跳：NavTask 每拍 +1，用来判断片子还活着 */

/* ===== 内部状态 ===== */
static uint8_t  wait_busy = 0;          /* 1=有定位指令在等到位 */
static uint32_t wait_t0 = 0;
static uint32_t last_poll = 0;
static uint8_t  arr_cnt = 0;            /* 连续到位次数 */
static uint8_t  rep_flags = 0;          /* 最近一帧 REPORT 的 flags */
static uint8_t  dropped_latch = 0;
/* 速度模式（连续跟随）状态：上位机每 ~220ms 发一次速度，超时没更新就停车 */
static uint8_t  vjog_active = 0;
static uint8_t  car_active = 0;
static uint8_t  track_active = 0;   /* 视觉偏差是否新鲜 */
static uint32_t track_t = 0;
static uint32_t car_t = 0;
static uint32_t vjog_t = 0;      /* 有指令被丢弃（直到 CLEAR） */

static float hec_clamp(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static int16_t hec_get_i16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0]) | ((uint16_t)p[1] << 8));
}

static void hec_put_i16(uint8_t *p, int16_t v)
{
    p[0] = (uint8_t)((uint16_t)v & 0xFFU);
    p[1] = (uint8_t)(((uint16_t)v >> 8) & 0xFFU);
}

static void hec_put_i32(uint8_t *p, int32_t v)
{
    uint32_t u = (uint32_t)v;
    p[0] = (uint8_t)(u & 0xFFU);
    p[1] = (uint8_t)((u >> 8) & 0xFFU);
    p[2] = (uint8_t)((u >> 16) & 0xFFU);
    p[3] = (uint8_t)((u >> 24) & 0xFFU);
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              发一帧 HEC_REPORT
//  @return             /
//  @Sample usage:      hec_send_report();
//------------------------------------------------------------------------------------------------------------------*/
static void hec_send_report(void)
{
    uint8_t f[HEC_LEN_REPORT];
    int32_t p1 = TTL_read_pos(HEC_ADDR_DIZUO);
    int32_t p2 = TTL_read_pos(HEC_ADDR_SHENG);
    int32_t p3 = TTL_read_pos(HEC_ADDR_QIANHOU);
    uint8_t pos_ok = 1U;
    uint8_t flags = rep_flags;
    uint8_t sum = 0;
    uint8_t i;

    if (p1 == -999999) { p1 = HEC_POS_BAD; pos_ok = 0U; }
    if (p2 == -999999) { p2 = HEC_POS_BAD; pos_ok = 0U; }
    if (p3 == -999999) { p3 = HEC_POS_BAD; pos_ok = 0U; }
    if (pos_ok) flags |= HEC_RP_POS_VALID;

    if (hecal_mode)  flags |= HEC_RP_MODE_ON;
    if (hecal_ready) flags |= HEC_RP_READY;
    if (dropped_latch) flags |= HEC_RP_DROPPED;

    f[0] = 0x66;
    f[1] = HEC_REPORT;
    hec_put_i16(&f[2],  (int16_t)lroundf(hecal_cmd_dz * 10.0f));
    hec_put_i16(&f[4],  (int16_t)lroundf(hecal_cmd_sh * 10.0f));
    hec_put_i16(&f[6],  (int16_t)lroundf(hecal_cmd_qh * 10.0f));
    hec_put_i32(&f[8],  p1);
    hec_put_i32(&f[12], p2);
    hec_put_i32(&f[16], p3);
    f[20] = flags;
    for (i = 1; i <= 20U; i++) sum = (uint8_t)(sum + f[i]);
    f[21] = sum;
    f[22] = 0x77;

    (void)BSP_VISION_Transmit(f, HEC_LEN_REPORT, 50);
    hecal_dbg_reports++;
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              轮询三轴到位标志，刷新 rep_flags
//  @return             1=三轴都到位，0=还有轴在动/无应答
//  @Sample usage:      hec_poll_arrived();
//------------------------------------------------------------------------------------------------------------------*/
static uint8_t hec_poll_arrived(void)
{
    int8_t a1 = TTL_read_arrived(HEC_ADDR_DIZUO);
    int8_t a2 = TTL_read_arrived(HEC_ADDR_SHENG);
    int8_t a3 = TTL_read_arrived(HEC_ADDR_QIANHOU);
    uint8_t flags = 0U;

    if (a1 == 1) flags |= HEC_RP_ARR_DIZUO;
    if (a2 == 1) flags |= HEC_RP_ARR_SHENG;
    if (a3 == 1) flags |= HEC_RP_ARR_QIANHOU;
    rep_flags = (uint8_t)((rep_flags & (uint8_t)~0x07U) | flags);

    return (uint8_t)(flags == 0x07U);
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              执行一次三轴绝对定位（非阻塞发车）
//  @return             /
//  @param              dz 底座角度（°）  sh 升降角度（°）  qh 前后角度（°）
//  @Sample usage:      hec_do_move(-140.0f, 0.0f, 280.0f);
//------------------------------------------------------------------------------------------------------------------*/
static void hec_do_move(float dz, float sh, float qh)
{
    dz = hec_clamp(dz, -360.0f, 360.0f);
    sh = hec_clamp(sh, -20.0f, 800.0f);
    qh = hec_clamp(qh, 0.0f, 350.0f);

    hecal_cmd_dz = dz;
    hecal_cmd_sh = sh;
    hecal_cmd_qh = qh;

    /* 非阻塞：三轴装一个多机同步包同时发车，不等待 */
    tower_axis_tongshi(dz, sh, qh);

    wait_busy = 1U;
    wait_t0 = HAL_GetTick();
    last_poll = 0U;
    arr_cnt = 0U;
    rep_flags = HEC_RP_MOVING;
    hecal_dbg_moves++;
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              执行一次三轴【相对】点动（非阻塞发车）
//                      不需要回零/绝对基准：从当前位置走增量。
//  @param              ddz/dsh/dqh 增量角度（°）
//  @Sample usage:      hec_do_jog(-1.5f, 0.0f, 20.0f);
//------------------------------------------------------------------------------------------------------------------*/
static void hec_do_jog(float ddz, float dsh, float dqh, uint8_t want_report)
{
    /* 单次点动限幅：防止上位机给错值时一秒钟把机构甩出去 */
    ddz = hec_clamp(ddz, -30.0f, 30.0f);
    dsh = hec_clamp(dsh, -200.0f, 200.0f);
    dqh = hec_clamp(dqh, -120.0f, 120.0f);

    /* 没有回零就没有绝对基准，只能盯住"上电以来累计转了多少"。
       超过软限位就拒绝，避免上位机算错方向时把机构一路顶到死点。 */
    if (fabsf(hecal_cmd_dz + ddz) > HEC_JOG_DZ_LIMIT ||
        fabsf(hecal_cmd_sh + dsh) > HEC_JOG_SH_LIMIT ||
        fabsf(hecal_cmd_qh + dqh) > HEC_JOG_QH_LIMIT)
    {
        dropped_latch = 1U;
        hecal_dbg_dropped++;
        return;
    }

    hecal_cmd_dz += ddz;      /* 累计"相对角度"，报告里回给上位机 */
    hecal_cmd_sh += dsh;
    hecal_cmd_qh += dqh;

    tower_axis_tongshi_rel(ddz, dsh, dqh);

    /* want_report=0 时不等到位、不回报：上位机按 10Hz 连发做"连续跟随"，
       每拍只发目标增量，机械臂平滑地追，不会被"发一条等一条"拖慢。 */
    wait_busy = want_report ? 1U : 0U;
    if (want_report)
    {
        wait_t0 = HAL_GetTick();
        last_poll = 0U;
        arr_cnt = 0U;
        rep_flags = HEC_RP_MOVING;
    }
    hecal_dbg_moves++;
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              梯形曲线运动发生器（固件侧，100Hz 微步）
//
//  为什么要有它：位置模式下一次给驱动器一个大目标，驱动器自己会做梯形加减速；
//  但跟随循环每次只给 0.2~3°，驱动器刚加速就减速，看起来"一格一格地卡"。
//  这里把"一整段位移"接进固件，按梯形速度曲线拆成 100Hz 的小步连续发，
//  驱动器始终处在加速/匀速段 —— 既丝滑，又不会丢步。
//------------------------------------------------------------------------------------------------------------------*/
#define GEN_TICK_MS   40U
#define GEN_AMAX      2000.0f      /* °/s^2（业务角度） */
#define GEN_VMAX      250.0f       /* °/s */

typedef struct { uint8_t busy; float d, pos, v, vpk, vmax, amax, dir; } gen_t;
extern __IO uint16_t ttl_mmcl_len;   /* tower_axis.c 里的多机命令队列长度 */
static gen_t gen_d, gen_q;

static void gen_axis_begin(uint8_t addr, float dist, float vmax, float amax)
{
    gen_t *g = (addr == HEC_ADDR_DIZUO) ? &gen_d : &gen_q;
    float d = fabsf(dist);
    if (d < 0.01f) { g->busy = 0U; return; }
    g->busy = 1U;
    g->d = d;
    g->pos = 0.0f;
    g->v = 0.0f;
    g->vmax = (vmax > 0.5f) ? vmax : 20.0f;
    g->amax = (amax > 5.0f) ? amax : GEN_AMAX;
    g->dir = (dist >= 0.0f) ? 1.0f : -1.0f;
    /* 三角形/梯形判定：加速段长度 */
    if (d * g->amax < g->vmax * g->vmax) {
        g->vpk = sqrtf(d * g->amax);      /* 走不到最高速：三角形 */
    } else {
        g->vpk = g->vmax;
    }
}

/* 推进一步，返回 1=还在走 */
static uint8_t gen_axis_tick(uint8_t addr, float dt)
{
    gen_t *g = (addr == HEC_ADDR_DIZUO) ? &gen_d : &gen_q;
    float acc_d, step;
    if (!g->busy) return 0U;
    acc_d = g->vpk * g->vpk / (2.0f * g->amax);
    if (g->pos < acc_d) {
        g->v += g->amax * dt;
        if (g->v > g->vpk) g->v = g->vpk;
    } else if (g->pos > g->d - acc_d) {
        g->v -= g->amax * dt;
        if (g->v < 0.5f) g->v = 0.5f;
    } else {
        g->v = g->vpk;
    }
    step = g->v * dt * g->dir;
    if (g->pos + fabsf(step) >= g->d) {
        step = (g->d - g->pos) * g->dir;
        g->busy = 0U;
    }
    g->pos += fabsf(step);
    if (fabsf(step) >= 0.0008f) {
        /* 用和位置点动完全相同的多机包接口（已验证过的方向/分度约定），
           只是把它拆成 10ms 一小步发出去。 */
        float mag = fabsf(step);
        if (addr == HEC_ADDR_DIZUO) {
            mag *= 5.0f;   /* 底座 2.0×2.5 齿轮补偿 */
            TTL_Emm_V5_MMCL_Pos_Control_Angle(addr, (step >= 0.0f) ? 1U : 0U,
                                              1100, 210, mag, false, false);
        } else {
            TTL_Emm_V5_MMCL_Pos_Control_Angle(addr, (step >= 0.0f) ? 0U : 1U,
                                              420, 200, mag, false, false);
        }
    }
    return g->busy;
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              三轴【速度】点动（0xF6 速度模式）
//                      为什么用它：位置模式每 200ms 换一次目标，驱动器只能
//                      "起步-刹车-再起步"，表现就是一个脉冲一个脉冲地转；
//                      速度模式让驱动器按自己的加速度曲线连续转，只有速度在变，
//                      机械才丝滑。
//  @param              vdz/vdsh/vdqh 业务角速度（°/s）
//  @Sample usage:      hec_do_vjog(5.0f, 0.0f, 40.0f);
//------------------------------------------------------------------------------------------------------------------*/
static void hec_do_vjog(float vdz, float vdsh, float vdqh)
{
    uint16_t rpm;
    uint8_t  moved = 0U;

    vdz  = hec_clamp(vdz,  -60.0f,  60.0f);
    vdsh = hec_clamp(vdsh, -300.0f, 300.0f);
    vdqh = hec_clamp(vdqh, -300.0f, 300.0f);

    /* 软限位：速度模式必须和位置点动一样有累计限制，否则一路推到底都不知道。
       先按"这一拍会让累计走多远"预估，超了就整条指令丢弃并停车。 */
    {
        float ndz = hecal_cmd_dz + vdz  * 0.22f;
        float nsh = hecal_cmd_sh + vdsh * 0.22f;
        float nqh = hecal_cmd_qh + vdqh * 0.22f;
        if (fabsf(ndz) > HEC_JOG_DZ_LIMIT ||
            fabsf(nsh) > HEC_JOG_SH_LIMIT ||
            fabsf(nqh) > HEC_JOG_QH_LIMIT)
        {
            tower_axis_stop();
            vjog_active = 0U;
            dropped_latch = 1U;
            hecal_dbg_dropped++;
            return;
        }
        hecal_cmd_dz = ndz;
        hecal_cmd_sh = nsh;
        hecal_cmd_qh = nqh;
    }

    /* 底座：业务角速度 ×5 齿轮 = 电机角速度，1 RPM = 6 °/s */
    rpm = (uint16_t)lroundf(fabsf(vdz) * 10.0f * 5.0f / 6.0f);  /* ×10: 驱动器速度值缩小10倍 */
    if (rpm > 0U) { TTL_Emm_V5_Vel_Control(HEC_ADDR_DIZUO, (vdz >= 0) ? 1 : 0, rpm, 0, false); moved = 1U; }
    else          { TTL_Emm_V5_Stop_Now(HEC_ADDR_DIZUO, false); }

    rpm = (uint16_t)lroundf(fabsf(vdsh) * 10.0f / 6.0f);
    if (rpm > 0U) { TTL_Emm_V5_Vel_Control(HEC_ADDR_SHENG, (vdsh >= 0) ? 1 : 0, rpm, 0, false); moved = 1U; }
    else          { TTL_Emm_V5_Stop_Now(HEC_ADDR_SHENG, false); }

    rpm = (uint16_t)lroundf(fabsf(vdqh) * 10.0f / 6.0f);
    if (rpm > 0U) { TTL_Emm_V5_Vel_Control(HEC_ADDR_QIANHOU, (vdqh >= 0) ? 0 : 1, rpm, 0, false); moved = 1U; }
    else          { TTL_Emm_V5_Stop_Now(HEC_ADDR_QIANHOU, false); }

    vjog_active = 1U;
    vjog_t = HAL_GetTick();
    hecal_dbg_moves++;
    (void)moved;
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              夹爪动作
//  @Sample usage:      hec_do_claw(HEC_CLAW_OPEN);
//------------------------------------------------------------------------------------------------------------------*/
static void hec_do_claw(uint8_t state)
{
    switch (state)
    {
        case HEC_CLAW_OPEN:     claw_set_open();     break;
        case HEC_CLAW_CLOSE:    claw_set_close();    break;
        case HEC_CLAW_JIAO:     claw_set_jiao();     break;
        case HEC_CLAW_IDENTIFY: claw_set_identify(); break;
        default: break;
    }
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              释放三轴电机（失能），机械臂变松，可手工摆姿态
//  @return             /
//  @Sample usage:      BSP_HECAL_ReleaseAxes();
//------------------------------------------------------------------------------------------------------------------*/
void BSP_HECAL_ReleaseAxes(void)
{
    tower_axis_stop();
    (void)TTL_Emm_V5_En_Control(HEC_ADDR_DIZUO, false, false);
    (void)TTL_Emm_V5_En_Control(HEC_ADDR_SHENG, false, false);
    (void)TTL_Emm_V5_En_Control(HEC_ADDR_QIANHOU, false, false);
    hecal_ready = 0U;          /* 松手摆过以后绝对角度不作数了，必须重新回零 */
    wait_busy = 0U;
    rep_flags = 0U;
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              处理控制指令
//  @Sample usage:      hec_do_ctrl(HEC_OP_MODE_ON, 50);
//------------------------------------------------------------------------------------------------------------------*/
static void hec_do_ctrl(uint8_t op, uint8_t arg)
{
    switch (op)
    {
        case HEC_OP_MODE_ON:
            hecal_mode = 1U;
            tower_speed_set((arg >= 5U && arg <= 100U) ? arg : 50U);
            break;
        case HEC_OP_MODE_OFF:
            hecal_mode = 0U;
            wait_busy = 0U;
            break;
        case HEC_OP_STOP:
            tower_axis_stop();
            wait_busy = 0U;
            rep_flags = 0U;
            break;
        case HEC_OP_SPEED:
            if (arg >= 5U && arg <= 100U)
            {
                tower_speed_set(arg);
            }
            break;
        case HEC_OP_CLEAR:
            dropped_latch = 0U;
            hecal_dbg_dropped = 0U;
            hecal_dbg_timeout = 0U;
            break;
        case HEC_OP_HOME:
            /* 交给 TowerTask 去做：使能 + 碰撞回零 + 走校准角度 */
            hecal_home_req = 1U;
            break;
        case HEC_OP_RELEASE:
            BSP_HECAL_ReleaseAxes();
            break;
        default:
            break;
    }
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              解析一条 HECAL 指令
//  @param              frame 完整帧（含 0x66 / 0x77）
//                      len   帧长
//  @Sample usage:      BSP_HECAL_OnFrame(frame, 11);
//------------------------------------------------------------------------------------------------------------------*/
void BSP_HECAL_OnFrame(const uint8_t *frame, uint8_t len)
{
    uint8_t type;

    if (frame == NULL || len < HEC_LEN_QUERY) return;
    type = frame[1];

    /* 未打开标定模式：只放行"打开标定模式"这一条，其余全部丢弃并置位，
       保证正常跑图时不可能被外部指令推动机械臂。 */
    if (!hecal_mode)
    {
        if (type == HEC_CTRL && len == HEC_LEN_CTRL && frame[2] == HEC_OP_MODE_ON)
        {
            hec_do_ctrl(frame[2], frame[3]);
            return;
        }
        dropped_latch = 1U;
        hecal_dbg_dropped++;
        return;
    }

    switch (type)
    {
        case HEC_MOVE:
            if (len != HEC_LEN_MOVE) return;
            /* 回零没完成时绝对角度没有意义，直接拒绝，避免乱转 */
            if (!hecal_ready)
            {
                dropped_latch = 1U;
                hecal_dbg_dropped++;
                return;
            }
            hec_do_move((float)hec_get_i16(&frame[2]) / 10.0f,
                        (float)hec_get_i16(&frame[4]) / 10.0f,
                        (float)hec_get_i16(&frame[6]) / 10.0f);
            break;

        case HEC_QUERY:
            if (len != HEC_LEN_QUERY) return;
            (void)hec_poll_arrived();
            hec_send_report();
            break;

        case HEC_JOG:
            if (len != HEC_LEN_JOG) return;
            /* 相对点动不需要回零：标定时爪子已经在位，只做小幅增量 */
            hec_do_jog((float)hec_get_i16(&frame[2]) / 10.0f,
                       (float)hec_get_i16(&frame[4]) / 10.0f,
                       (float)hec_get_i16(&frame[6]) / 10.0f,
                       (uint8_t)(frame[8] & 0x01U));
            break;

        case HEC_VJOG:
            if (len != HEC_LEN_VJOG) return;
            hec_do_vjog((float)hec_get_i16(&frame[2]) / 10.0f,
                        (float)hec_get_i16(&frame[4]) / 10.0f,
                        (float)hec_get_i16(&frame[6]) / 10.0f);
            break;

        case HEC_PMOVE:
            if (len != HEC_LEN_PMOVE) return;
            {
                float ddz = (float)hec_get_i16(&frame[2]) / 10.0f;
                float dqh = (float)hec_get_i16(&frame[4]) / 10.0f;
                if (fabsf(hecal_cmd_dz + ddz) > HEC_JOG_DZ_LIMIT ||
                    fabsf(hecal_cmd_qh + dqh) > HEC_JOG_QH_LIMIT)
                {
                    dropped_latch = 1U;
                    hecal_dbg_dropped++;
                    return;
                }
                hecal_cmd_dz += ddz;
                hecal_cmd_qh += dqh;
                /* 照搬原工程 tower_sheng/qianhou 的做法：
                   一次发整段，speed=1500 RPM、acc=240，梯形曲线由驱动器原生生成；
                   两轴逐帧启动，隔离 UART 回包。不再拆微步（微步会让驱动器每步起步刹车）。 */
                ttl_mmcl_len = 0;
                if (fabsf(ddz) > 0.01f)
                    TTL_Emm_V5_MMCL_Pos_Control_Angle(HEC_ADDR_DIZUO,
                        (ddz >= 0.0f) ? 1U : 0U, 1500, 240,
                        fabsf(ddz) * 5.0f, false, false);
                if (fabsf(dqh) > 0.01f)
                    TTL_Emm_V5_MMCL_Pos_Control_Angle(HEC_ADDR_QIANHOU,
                        (dqh >= 0.0f) ? 0U : 1U, 1500, 240,
                        fabsf(dqh), false, false);
                if (ttl_mmcl_len > 0U)
                {
                    TTL_Emm_V5_Multi_Motor_Cmd(0);
                }
                wait_busy = 1U;      /* 等到位后回报（silk 提前释放由代理侧节拍控制） */
                wait_t0 = HAL_GetTick();
                last_poll = 0U;
                arr_cnt = 0U;
                rep_flags = HEC_RP_MOVING;
                hecal_dbg_moves++;
            }
            break;

        case HEC_CHASSIS:
            if (len != HEC_LEN_CHASSIS) return;
            {
                float vx = (float)hec_get_i16(&frame[2]) / 10.0f;   /* mm/s */
                float vy = (float)hec_get_i16(&frame[4]) / 10.0f;
                float w  = (float)hec_get_i16(&frame[6]) / 100.0f;  /* rad/s */
                base_control(vx, vy, w);
                car_active = 1U;
                car_t = HAL_GetTick();
            }
            break;

        case HEC_TRACK:
            if (len != HEC_LEN_TRACK) return;
            /* 视觉偏差原样喂给原工程的动态跟踪器（zhui_servo_tick 那套），
               底盘前后/左右/自转 + 伸缩积分 + 锁头 + 丢料保护全部由它完成。 */
            vision_raw_dx = (int16_t)hec_get_i16(&frame[2]);
            vision_raw_dy = (int16_t)hec_get_i16(&frame[4]);
            track_active = 1U;
            track_t = HAL_GetTick();
            break;

        case HEC_CLAW:
            if (len != HEC_LEN_CLAW) return;
            hec_do_claw(frame[2]);
            break;

        case HEC_CTRL:
            if (len != HEC_LEN_CTRL) return;
            hec_do_ctrl(frame[2], frame[3]);
            break;

        default:
            break;
    }
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              周期任务：等三轴到位后回一帧 REPORT
//  @Sample usage:      BSP_HECAL_Tick();   // NavTask 里 20ms 一次
//------------------------------------------------------------------------------------------------------------------*/
void BSP_HECAL_Tick(void)
{
    uint32_t now;

    hecal_dbg_tick++;          /* 心跳：不管有没有指令都加，用来判断系统是否还在跑 */

    /* 梯形运动发生器：10ms 推进一次 */
    {
        static uint32_t gen_t = 0;
        uint32_t now_g = HAL_GetTick();
        if (gen_t == 0U) gen_t = now_g;
        static uint8_t was_busy = 0;
        if ((now_g - gen_t) >= GEN_TICK_MS)
        {
            uint8_t b1, b2, busy;
            gen_t = now_g;
            ttl_mmcl_len = 0;          /* 清空多机命令队列 */
            b1 = gen_axis_tick(HEC_ADDR_DIZUO, (float)GEN_TICK_MS / 1000.0f);
            b2 = gen_axis_tick(HEC_ADDR_QIANHOU, (float)GEN_TICK_MS / 1000.0f);
            if (ttl_mmcl_len > 0U)
            {
                /* 逐轴发送 MMCL 帧，每条指令收到即执行。 */
                TTL_Emm_V5_Multi_Motor_Cmd(0);
            }
            busy = (uint8_t)(b1 | b2);
            /* 曲线走完的瞬间回一帧 [66][38][38][77]，上位机收到再发下一段，
               这样每一段梯形都能完整走完，段与段之间无缝衔接 = 连续平滑运动 */
            if (was_busy && !busy)
            {
                uint8_t f[4] = {0x66, 0x38, 0x38, 0x77};
                (void)BSP_VISION_Transmit(f, 4, 10);
            }
            was_busy = busy;
        }
    }

    /* ===== 原工程动态跟踪伺服：固定 20ms 节拍 =====
       RawTrack_ServoTick() 内部就是底盘前后/左右/自转 + 伸缩积分 + 锁头 + 丢料保护，
       节拍必须和原工程一致（20ms），否则输出被稀释。 */
    if (track_active)
    {
        if ((HAL_GetTick() - track_t) <= 300U)
        {
            RawTrack_ServoTick();
        }
        else
        {
            RawTrack_Stop();          /* 视觉端 300ms 没更新 → 停车 */
            track_active = 0U;
        }
    }

    /* 底盘看门狗：300ms 没收到新速度就停（防止视觉端掉线车还在跑） */
    if (car_active && (HAL_GetTick() - car_t) > 300U)
    {
        base_control(0.0f, 0.0f, 0.0f);
        car_active = 0U;
    }

    /* 速度模式看门狗：超过 400ms 没收到新速度就停车（否则会一直转下去） */
    if (vjog_active && (HAL_GetTick() - vjog_t) > 400U)
    {
        tower_axis_stop();
        vjog_active = 0U;
    }

    if (!wait_busy) return;

    now = HAL_GetTick();
    if (last_poll != 0U && (now - last_poll) < HEC_POLL_MS) return;
    last_poll = now;

    if (hec_poll_arrived())
    {
        arr_cnt++;
        if (arr_cnt >= HEC_SETTLE_CNT)
        {
            /* 到位并稳定：回报（不带 MOVING）。
               rep_flags 里的三轴到位位刚由 hec_poll_arrived 刷过，直接用。 */
            wait_busy = 0U;
            arr_cnt = 0U;
            rep_flags = (uint8_t)(rep_flags & (uint8_t)~HEC_RP_MOVING);
            hec_send_report();
        }
    }
    else
    {
        arr_cnt = 0U;
        rep_flags |= HEC_RP_MOVING;

        if ((now - wait_t0) >= HEC_MOVE_TIMEOUT)
        {
            /* 超时（驱动器无应答 / 被挡住）：照样回报，让上位机自己判断 */
            hecal_dbg_timeout++;
            wait_busy = 0U;
            rep_flags = (uint8_t)(rep_flags & (uint8_t)~HEC_RP_MOVING);
            hec_send_report();
        }
    }
}

void BSP_HECAL_SetReady(uint8_t ready)
{
    hecal_ready = ready ? 1U : 0U;
}

uint8_t BSP_HECAL_IsActive(void)
{
    return hecal_mode;
}
