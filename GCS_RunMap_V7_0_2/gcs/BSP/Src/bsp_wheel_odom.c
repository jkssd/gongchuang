/* ===== 四轮编码器里程（麦轮逆解，只读） =====
   X42S 驱动器失能后仍然跟踪编码器，所以电机不使能、不锁位时，
   四个轮子就是四个"自由滚动 + 自带编码器"的里程轮：承重大、轮面是橡胶、
   不像被动测量轮那样容易被坑洼顶起打滑。

   协议（Emm_V5，实测确认）：
     请求：{ addr, 0x29, 0x6B }                     共 3 字节
     回帧：{ addr, 0x29, 低字节, 高字节, 0x6B }      共 5 字节
   0x29 = 读取编码器原始值，16 位小端。

   ===== 可靠性设计（关键） =====
   四台驱动器共用一个 UART5 的 RX 线，实测约 1% 的帧会错位；
   而 16 位计数的一个错位就可能是几千计数（几十 mm），
   单帧无法分辨"坏帧"和"真实大位移"。所以：
     1) 每次采样连读两帧，两帧差值必须在"两次读之间物理上可能转过的量"以内；
     2) 不满足就重试，最多 3 组；
     3) 坏帧不更新参考点 wheel_last，避免把偏移永久带进后续帧；
     4) 累计前再做一次单拍上限检查（兜底）。
   尺度（本车实测）：51200 计数/轮一圈，251 计数/mm，轮径约 65mm。 */
#include "bsp_wheel_odom.h"
#include "Base_motor.h"
#include "main.h"
#include "cmsis_os.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "task.h"

extern UART_HandleTypeDef huart5;

#define ODOM_END         0x6BU
#define ODOM_RX_TIMEOUT  8U
#define ODOM_TX_TIMEOUT  5U
#define FN_ENCO          0x29U

/* 轮询掩码：诊断用。0x0F=四轮全轮询；0x01=只读左前轮。
   若只读一个轮子时该轮累计值能和实际推车距离对上，
   说明问题出在"四机共 RX 线的串扰"，而不是算法或尺度。 */
#define ODO_POLL_MASK   0x0F

/* 三帧离散度上限：三帧背靠背读，总间隔约 4ms，
   真实运动最多 ~4mm ≈ 1000 计数；取 1200 留余量，错帧的偏离通常远大于此。 */
#define ODO_TRIPLE_SPREAD   1200

/* 增量判据用的物理上限：本车最大车速估计 mm/s */
#define ODO_MAX_SPEED_MM_S   1200.0f
/* 采样间隔上限：超过这么久就无法分辨 16 位回绕方向（半圈约 130mm），
   只能重同步。按 251 计数/mm、半圈 32768 计数算，1200mm/s 下约 108ms。 */
#define ODO_MAX_GAP_MS       100U

/* ===== 麦轮逆解参数 ===== */
#define WHEEL_CNT_PER_MM   251.0f     /* 51200 / 204mm */
#define WHEEL_BASE_MM      176.7f     /* 与 Base_motor.c 的 wheel_base 一致 */

volatile int32_t  bsp_wheel_count[4];
volatile uint16_t bsp_wheel_raw[4];
volatile uint8_t  bsp_wheel_ok[4];
volatile uint32_t bsp_wheel_ok_cnt;
volatile uint32_t bsp_wheel_fail_cnt;
volatile uint32_t bsp_wheel_bad[4];
volatile uint32_t bsp_poll_round;

volatile float bsp_odom_vx;
volatile float bsp_odom_vy;
volatile float bsp_odom_wr;
volatile float bsp_odom_mm_q;
volatile float bsp_odom_mm_c;
volatile float bsp_wheel_mm_total[4];

static uint16_t wheel_last[4];
static uint8_t  wheel_have[4];
static uint8_t  wheel_bad_run[4];
static uint32_t wheel_ok_ms[4];     /* 上次成功采纳的时刻，用于动态增量上限 */

/* 方向符号：左右轮镜像安装，编码器极性不同。
   直推一段后看 bsp_wheel_mm_total[4]：谁为负就把对应项取反。 */
static float wheel_sign[4] = { +1.0f, -1.0f, +1.0f, -1.0f };

static int32_t  wheel_count_prev[4];
static uint32_t kin_last_ms;

/* 16 位计数器差分：两次采样间变化必须小于 32768，否则按回绕处理 */
static int32_t cha16(uint16_t now, uint16_t last)
{
    int32_t d = (int32_t)now - (int32_t)last;
    if (d > 32767)
    {
        d -= 65536;
    }
    if (d < -32768)
    {
        d += 65536;
    }
    return d;
}

/* 读一帧编码器原始值。
   收帧方式照原工程 ring_pos_read_arrived()（base_task.c）：
     1) 给 1ms 窗口清掉接收残留；
     2) 发 3 字节请求 {addr, 0x29, 0x6B}；
     3) 逐字节收，最多 8ms，按帧尾对齐扫描 {addr, 0x29, lo, hi, 0x6B}。
   扫描而不是定长收：前面万一有残留字节，扫描能自动对齐，定长收会整帧错位。 */
static uint8_t enco_read_locked(uint8_t addr, uint16_t *raw)
{
    static uint8_t q[3];
    static uint8_t rx[12];
    uint8_t len = 0;
    uint8_t b;
    uint32_t t0;

    if (huart5.gState != HAL_UART_STATE_READY)
    {
        return 0;
    }

    /* 1) 清接收残留（给 1ms 窗口，和原工程一致） */
    t0 = HAL_GetTick();
    while (HAL_GetTick() - t0 < 1U && HAL_UART_Receive(&huart5, &b, 1, 0) == HAL_OK) { }
    __HAL_UART_CLEAR_OREFLAG(&huart5);

    /* 2) 发请求 */
    q[0] = addr;
    q[1] = FN_ENCO;
    q[2] = ODOM_END;
    if (HAL_UART_Transmit(&huart5, q, 3, ODOM_TX_TIMEOUT) != HAL_OK)
    {
        return 0;
    }

    /* 3) 逐字节收，按帧尾对齐扫描 */
    t0 = HAL_GetTick();
    while (HAL_GetTick() - t0 < ODOM_RX_TIMEOUT && len < sizeof(rx))
    {
        if (HAL_UART_Receive(&huart5, &b, 1, 1) != HAL_OK)
        {
            continue;
        }
        rx[len++] = b;
        if (b == ODOM_END && len >= 5U &&
            rx[len - 5U] == addr && rx[len - 4U] == FN_ENCO)
        {
            *raw = (uint16_t)((uint16_t)rx[len - 3U] | ((uint16_t)rx[len - 2U] << 8));
            return 1;
        }
    }
    return 0;
}

static uint8_t enco_read_once(uint8_t addr, uint16_t *raw)
{
    if (!MotorUart_Lock(&huart5)) return 0U;
    /* At 921600 baud, a task switch can lose several bytes of one reply. */
    vTaskSuspendAll();
    const uint8_t ok = enco_read_locked(addr, raw);
    (void)xTaskResumeAll();
    osDelay(1U);
    MotorUart_Unlock(&huart5);
    return ok;
}

/* 连读三帧并检查离散度，失败重试。1=拿到可信值。
   为什么要三帧：四台驱动器共用一个 RX 线，运动时实测错帧率能到 10%+，
   而 16 位计数错一次就是几百上千计数。两帧差值判据太松（错 1500 计数照样通过），
   三帧的离散度判据能把"只有一帧错"的情况可靠地筛出来：
   真实运动在 4ms 内最多 ~4mm（约 1000 计数），错帧的偏离远大于此。 */
static uint8_t enco_read_stable(uint8_t addr, uint16_t *raw, uint8_t *bad)
{
    uint16_t v[3];

    for (uint8_t grp = 0; grp < 3U; grp++)
    {
        uint8_t ok = 1U;
        for (uint8_t k = 0; k < 3U; k++)
        {
            if (!enco_read_once(addr, &v[k]))
            {
                ok = 0U;
                break;
            }
        }
        if (!ok)
        {
            osDelay(1);
            continue;
        }

        /* 以第一帧为基准做回绕差分，求三帧的离散度 */
        int32_t d1 = cha16(v[1], v[0]);
        int32_t d2 = cha16(v[2], v[0]);
        int32_t hi = 0;
        int32_t lo = 0;
        if (d1 > hi) hi = d1;
        if (d2 > hi) hi = d2;
        if (d1 < lo) lo = d1;
        if (d2 < lo) lo = d2;

        if ((hi - lo) <= ODO_TRIPLE_SPREAD)
        {
            *raw = v[1];               /* 三帧都在容差内，取中间那帧 */
            return 1;
        }
        (*bad)++;                      /* 离散度超限：有坏帧，换一组重读 */
    }
    return 0;
}

void BSP_WHEEL_ODOM_Poll(void)
{
    uint16_t raw;
    uint8_t  bad;

    for (uint8_t i = 0; i < 4U; i++)
    {
        if ((ODO_POLL_MASK & (1U << i)) == 0U)
        {
            continue;
        }
        bad = 0U;
        if (enco_read_stable(motor_addr[i], &raw, &bad))
        {
            bsp_wheel_raw[i] = raw;
            bsp_wheel_ok[i]  = 1U;
            bsp_wheel_ok_cnt++;
            bsp_wheel_bad[i] += bad;

            if (wheel_have[i])
            {
                int32_t d = cha16(raw, wheel_last[i]);

                /* 动态上限：按"距上次成功采样过了多久"估算物理上可能转过的计数。
                   丢拍时采样间隔会拉长，固定上限会误判；而间隔太长（超过半圈）
                   本来也分不清回绕方向，只能重同步。 */
                uint32_t gap_ms = HAL_GetTick() - wheel_ok_ms[i];
                int32_t  cap;
                if (gap_ms > ODO_MAX_GAP_MS)
                {
                    /* 间隔太久，方向不可分辨：只重同步，不累加 */
                    wheel_last[i] = raw;
                    wheel_ok_ms[i] = HAL_GetTick();
                    bsp_wheel_bad[i]++;
                    osDelay(2);
                    continue;
                }
                cap = (int32_t)(ODO_MAX_SPEED_MM_S * (float)gap_ms * 0.001f * WHEEL_CNT_PER_MM);
                if (cap < 2000)
                {
                    cap = 2000;               /* 至少给 2mm 的余量 */
                }
                if (d > cap || d < -cap)
                {
                    /* 超出物理可能：判为坏帧，不累加、不更新参考点 */
                    if (++wheel_bad_run[i] > 5U)
                    {
                        wheel_last[i] = raw;
                        wheel_bad_run[i] = 0U;
                    }
                    bsp_wheel_bad[i]++;
                    osDelay(2);
                    continue;
                }
                bsp_wheel_count[i] += d;
                wheel_bad_run[i] = 0U;
            }
            else
            {
                wheel_have[i] = 1U;      /* 第一拍只建立基准，不累加 */
            }
            wheel_last[i] = raw;
            wheel_ok_ms[i] = HAL_GetTick();
        }
        else
        {
            bsp_wheel_ok[i] = 0U;
            bsp_wheel_fail_cnt++;
        }

        /* 多机共总线：回帧之间留一点空隙 */
        osDelay(2);
    }
    bsp_poll_round++;

    /* ===== 麦轮逆解：四轮计数 → 车体位移 =====
       正解（Base_motor.c 的 car_vel_out）：
         s0 = vx - vy - r   s1 = vx + vy + r   s2 = vx + vy - r   s3 = vx - vy + r
       反解（自转项 r 在 vx/vy 里自动抵消）：
         vx = ( s0 + s1 + s2 + s3) / 4
         vy = (-s0 + s1 + s2 - s3) / 4
         wr = (-s0 + s1 - s2 + s3) / (4*wheel_base)     ← 可与陀螺对比做打滑判据 */
    {
        uint32_t now = HAL_GetTick();
        float dt = (float)(now - kin_last_ms) * 0.001f;
        float s[4];
        uint8_t i;

        if (dt <= 0.0f || dt > 0.5f)
        {
            kin_last_ms = now;
            for (i = 0; i < 4U; i++)
            {
                wheel_count_prev[i] = bsp_wheel_count[i];
            }
        }
        else
        {
            kin_last_ms = now;
            for (i = 0; i < 4U; i++)
            {
                float dmm = (float)(bsp_wheel_count[i] - wheel_count_prev[i]) / WHEEL_CNT_PER_MM;
                wheel_count_prev[i] = bsp_wheel_count[i];
                dmm *= wheel_sign[i];
                bsp_wheel_mm_total[i] += dmm;
                s[i] = dmm / dt;              /* 该轮线速度 mm/s */
            }
            float vx = ( s[0] + s[1] + s[2] + s[3]) * 0.25f;
            float vy = (-s[0] + s[1] + s[2] - s[3]) * 0.25f;
            float wr = (-s[0] + s[1] - s[2] + s[3]) / (4.0f * WHEEL_BASE_MM);

            bsp_odom_vx = vx;
            bsp_odom_vy = vy;
            bsp_odom_wr = wr;
            bsp_odom_mm_q += vx * dt;
            bsp_odom_mm_c += vy * dt;
        }
    }
}
