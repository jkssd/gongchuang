#include "base_task.h"
#include "usart.h"
#include "zhuan_pan.h"

/* ===== 扫码走镜搜索参数（扫不到码就缓慢横移，边移动边扫） =====
   二维码在场地里的横向位置随机，板载摄像头视野有限；原地干等经常超时。
   这里改成"先原地扫一下，扫不到就低速左右横移扫掠"，全程保持视觉模式1，
   vision_parse 在移动期间照常解析，所以是真正的边移动边扫码。 */
#define QR_SEARCH_ENABLE      1
#define QR_SCAN_TIMEOUT_MS    30000U  /* 整个扫码流程上限 */
#define QR_SCAN_STILL_MS      1500U   /* 先原地扫这么久，扫到就不动 */
#define QR_SCAN_LEG_MS        1400U   /* 每个方向匀速扫掠时长；到点换向 */
#define QR_SCAN_VY            18.0f   /* 横移速度 mm/s：慢速走镜，太快会糊像漏扫 */
#define QR_SCAN_LIMIT_MM      160.0f  /* 相对起点左右各最多走这么远，防走丢 */
#define QR_SCAN_REPEAT_MS     1000U   /* 每秒重发一次扫码命令，防视觉端掉出扫码模式 */

/* 任务码四个数组都合法才算读到；任一颜色不在1~6或环号不在1~3都继续扫。 */
static uint8_t qr_task_valid(void)
{
    for (uint8_t i = 0; i < 3; i++)
    {
        if (batch1_color[i] < 1 || batch1_color[i] > 6)
        {
            return 0;
        }
        if (batch2_color[i] < 1 || batch2_color[i] > 6)
        {
            return 0;
        }
        if (batch1_ring[i] < 1 || batch1_ring[i] > 3)
        {
            return 0;
        }
        if (batch2_ring[i] < 1 || batch2_ring[i] > 3)
        {
            return 0;
        }
    }
    return 1;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              读二维码：原地扫不到就走镜横移，边移动边扫
//  @return            1=读取成功（4组任务码已填好），0=超时
//  @param             /
//  @Sample usage:     qr_read_task();
//------------------------------------------------------------------------------------------------------------------
uint8_t qr_read_task(void)
{
    for (uint8_t i = 0; i < 3; i++)
    {
        batch1_color[i] = batch2_color[i] = 0;
        batch1_ring[i] = batch2_ring[i] = 0;
    }

    identify_QR_code();
    uint32_t start = HAL_GetTick();
    uint32_t last_cmd = start;
    uint32_t last_reverse = start;
    /* base_control 的 vy>0 是车左移；先向车右扫(场地X增大)，即 vy<0。 */
    int8_t dir = -1;
    float x0 = get_x();
    uint8_t moving = 0;
    uint8_t ok = 0;

    while (HAL_GetTick() - start < QR_SCAN_TIMEOUT_MS)
    {
        /* 移动期间持续解算定位与姿态，视觉帧由中断接收，这里只管解析。 */
        base_pose_poll();
        if (vision_rx_flag)
        {
            vision_parse();
        }

        if (qr_task_valid())
        {
            ok = 1;
            break;
        }

        /* 每秒重发扫码命令：视觉端只在模式1回传二维码帧，
           重发可避免长时间移动后视觉端被别的命令切走。 */
        if (HAL_GetTick() - last_cmd >= QR_SCAN_REPEAT_MS)
        {
            identify_QR_code();
            last_cmd = HAL_GetTick();
            base_pose_delay(10);
            if (vision_rx_flag)
            {
                vision_parse();
            }
            if (qr_task_valid())
            {
                ok = 1;
                break;
            }
        }

#if QR_SEARCH_ENABLE
        /* 先原地扫一小会儿：很多情况下码本来就在视野里，不必动。 */
        if (HAL_GetTick() - start < QR_SCAN_STILL_MS)
        {
            base_pose_delay(10);
            continue;
        }

        moving = 1;
        {
            uint32_t now = HAL_GetTick();
            float dx = get_x() - x0;
            /* 定时换向为主；位置边界保护为辅，防止定位漂移时越走越远。 */
            if ((now - last_reverse >= QR_SCAN_LEG_MS) ||
                (dir < 0 && dx >= QR_SCAN_LIMIT_MM) ||
                (dir > 0 && dx <= -QR_SCAN_LIMIT_MM))
            {
                dir = (int8_t)(-dir);
                last_reverse = now;
            }
            /* vx=0 前后不动，vy 横移，w=0 不转向 —— 走镜扫描。 */
            base_control(0.0f, (float)dir * QR_SCAN_VY, 0.0f);
        }
        base_pose_delay(15);
#else
        base_pose_delay(10);
#endif
    }

    /* 只要动过就必须停车，否则扫码退出后车还在慢慢横移。 */
    if (moving)
    {
        Motor_Stop();
    }
    visual_idle();
    return ok;
}

/* 圆环与码垛校准参数 */
#define RING_FWD_DIR    (-1.0f)  // 前后轴：err=dx，dx>0(偏车尾)→后退 */
#define RING_STRAFE_DIR (-1.0f)  // 横移轴：err=dy。dy>0=环偏车左→该左移(strafe负mm)

/* 圆环精调位移增益（mm/px）。 */
#define RING_FWD_KP    0.7f
#define RING_STRAFE_KP 0.7f

/* 圆环粗调和码垛共用XY速度参数。 */
#define RING_VF_KP     2.0f    // 粗校前后速度增益，单位mm/s/px；减小反向追赶幅度
#define RING_VS_KP     2.0f    // 粗校横移速度增益，单位mm/s/px
#define RING_V_MAX      80.0f   // 粗调车速上限，mm/s
#define RING_V_NEAR_MAX 12.0f   // 两轴偏差都不超过8px时限速12mm/s，降低近目标过冲
#define RING_V_MIN     4.0f    // 粗校非零速度下限mm/s，减小小误差时的来回摆动
#define RING_VA_KP      0.05f   // 角度增益，rad/s/度
#define RING_W_MAX      0.6f   // 转速上限，rad/s
#define RING_V_STABLE   5       // 进3px粗窗连数帧(≈0.5s)稳住,才滑停交精修

#define STACK_OK_PX     1       // 码垛对中容差：传输的dx、dy绝对值均不超过1
#define STACK_ANGLE_OK_DEG 0.1f // 三物块连线与画面水平线偏差不超过0.1度
#define STACK_VA_KP      0.05f  // 码垛角度P增益，rad/s每度
#define STACK_YAW_DIR    (-1.0f) // 转向符号沿用圆环视觉回正；右端低为正角度
#define STACK_W_MAX      0.3f   // 码垛自转速度上限rad/s
#define STACK_GYRO_KP    0.05f  // 视觉角度无效时，陀螺仪锁头P增益rad/s每度
#define STACK_GYRO_OK_DEG 0.1f  // 陀螺仪回退模式的航向误差容差

//粗修自转修正参数 陀螺仪
#define RING_POS_YAW_MM    2.22f   /* 歪1°单侧轮差弧长mm=wheel_base127.34×π/180 */
#define RING_YAW_OK_DEG    1.0f    // 回正死区：歪头≤1°不修
#define RING_YAW_CMAX      12.0f   // 单次回正弧长上限mm 约5度

//粗修自转修正参数 连线 失败回归陀螺仪
#define RING_VIS_YAW_OK_DEG  0.0f  //死区
#define RING_VIS_YAW_K       (-1.0f) //转向符号
#define RING_VIS_YAW_HANDOFF_DEG 0.5f /* 独立回正交接阈值；最终仍按0.0度验收 */
#define RING_VIS_YAW_ROUNDS  5     // 视觉回正最多补转几拍（死区0°收敛慢，3拍不够用）

#define RING_FWD_MAX    10.0f   // 前后精调步长上限，mm
#define RING_STRAFE_MAX 10.0f    // 横移每拍最多10mm（防大步晃车） */
#define RING_FWD_MIN    1.0f   // 非零精调最小步长，mm

//色环校准对中判定
#define RING_OK_PX      0

#define RING_VERIFY_MS  200U     // 圆环精校停车后，新帧持续合格满0.2秒才通过
#define RING_AXIS_TIMEOUT 20000  // 单轴超时 ms

/* 圆环精修优先按新帧数刷新。 */
#define RING_FLUSH_MS   350      /* 未确认到位时的最短刷新时间 */
#define RING_FLUSH_COARSE_MS 150 /* 粗修：只冲掉运动期间的旧帧 */
#define RING_COARSE_PX  3        //粗修 精修分界
#define RING_FINE_NEW_FRAMES 4U  /* 3帧滤波窗口+1帧可能在运动结束时仍在推理 */
#define RING_FINE_MIN_MS     80U
#define RING_FINE_MAX_MS   1000U /* 低帧率/断流时有界等待，外层仍检查视觉丢失 */
#define RING_IDENTIFY_WAIT_MS 2000U /* 单测和主流程共用识别姿态等待，保留silk=1。 */
#define RING_IDENTIFY_SETTLE_MS 200U

//-------------------------------------------------------------------------------------------------------------------
//  @brief              将角度归一化到 -180° 至 180°
//  @return            归一化后的角度（°）
//  @param             a 输入角度（°）
//  @Sample usage:     norm180(190.0f);
//------------------------------------------------------------------------------------------------------------------
static float norm180(float a)
{
    while (a >  180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              限制非零指令的幅值，保留原方向
//  @return            限幅后的指令值
//  @param             value 输入指令
//  @param             min 非零指令最小幅值
//  @param             max 指令最大幅值
//  @Sample usage:     calibration_limit(vx, RING_V_MIN, vmax);
//------------------------------------------------------------------------------------------------------------------
static float calibration_limit(float value, float min, float max)
{
    if (value > max)
    {
        value = max;
    }
    if (value < -max)
    {
        value = -max;
    }
    if (value > 0.0f && value < min)
    {
        return min;
    }
    if (value < 0.0f && value > -min)
    {
        return -min;
    }
    return value;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              等待并消费一帧新的校准数据
//  @return            1=收到新帧，0=超时
//  @param             ready 对应视觉模式的新帧标志
//  @param             wait_ms 最长等待时间（ms）
//  @Sample usage:     wait_calibration_frame(&ring_new, 800);
//------------------------------------------------------------------------------------------------------------------
static uint8_t wait_calibration_frame(volatile uint8_t *ready, uint32_t wait_ms)
{
    uint32_t start = HAL_GetTick();
    while (HAL_GetTick() - start < wait_ms)
    {
        base_pose_poll();
        if (vision_rx_flag)
        {
            vision_parse();
        }
        if (*ready)
        {
            *ready = 0;
            return 1;
        }
        base_pose_delay(10);
    }
    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              丢弃等待期间收到的校准帧
//  @return            /
//  @param             ready 对应视觉模式的新帧标志
//  @param             wait_ms 丢帧持续时间（ms）
//  @Sample usage:     flush_calibration_frames(&ring_new, RING_FLUSH_COARSE_MS);
//------------------------------------------------------------------------------------------------------------------
static void flush_calibration_frames(volatile uint8_t *ready, uint32_t wait_ms)
{
    uint32_t start = HAL_GetTick();
    while (HAL_GetTick() - start < wait_ms)
    {
        base_pose_poll();
        if (vision_rx_flag)
        {
            vision_parse();
        }
        *ready = 0;
        base_pose_delay(10);
    }
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              对准暂存区中间物料，修正底盘位置和朝向
//  @return            1=对准成功，0=校准失败
//  @param             mid_color 中间物料颜色编号
//  @Sample usage:     stack_calibrate(COL_RED);
//------------------------------------------------------------------------------------------------------------------
uint8_t stack_calibrate(uint8_t mid_color)
{
    tower_wait_all(RING_IDENTIFY_WAIT_MS, 1);
    base_pose_delay(100);               /* 姿态等待返回后，再等100ms才发模式4。 */
    raw_new = 0;
    stack_ang_ok = 0;
    stack_ang = 0.0f;
    vision_rx_flag = 0;                 /* 清掉缓冲里躺着的旧帧 */

    float gyro_target = get_yaw_rel();
    float gyro_rate;
    uint8_t gyro_target_ok = get_yaw_rate(&gyro_rate);
    uint8_t angle_source = 2;           /* 0=陀螺仪，1=视觉，2=尚未选定；切换后重新确认稳帧。 */

    zancun(mid_color);                  /* 模式4：11字节，指定颜色XY+三物块连线角度。 */
    wait_calibration_frame(&raw_new, 2000);               /* 等首帧新数据当就绪信号（等不到也继续，后续重试兜底） */
    raw_new = 0;

    uint32_t t0 = HAL_GetTick();
    uint32_t last_valid = t0;
    uint8_t stable = 0;
    uint8_t moving = 0;
    uint8_t ok = 0;

    while (HAL_GetTick() - t0 < 30000)  /* 30秒总超时 */
    {
        base_pose_poll();
        uint8_t fresh = wait_calibration_frame(&raw_new, 200);
        uint8_t gyro_ok = get_yaw_rate(&gyro_rate);
        float yaw = get_yaw_rel();
        uint8_t use_visual = stack_ang_ok;
        if (fresh == 0 || raw_found == 0 || raw_motion == 0 || (use_visual == 0 && gyro_ok == 0))
        {
            stable = 0;                /* XY不可用或两个角度源均不可用，才停车等待。 */
            if (moving)
            {
                Motor_Stop();
                moving = 0;
            }
            if (HAL_GetTick() - last_valid > 3000)
            {
                break;
            }
            continue;
        }
        last_valid = HAL_GetTick();

        if (gyro_ok && (use_visual || gyro_target_ok == 0))
        {
            // 视觉角度有效时记住修正后的航向，后续丢角度也能按陀螺仪继续校正。
            gyro_target = use_visual ? norm180(yaw + STACK_YAW_DIR * stack_ang) : yaw;
            gyro_target_ok = 1;
        }
        if (angle_source != use_visual)
        {
            angle_source = use_visual;
            stable = 0;               /* 不拼接不同角度环的稳定帧。 */
        }

        float ex = (float)raw_dx;
        float ey = (float)raw_dy;
        float aex = fabsf(ex);
        float aey = fabsf(ey);
        // 视觉角度可用就直接校正；否则用之前保存的陀螺仪目标航向。
        float ea = use_visual ? stack_ang : norm180(gyro_target - yaw);
        float aea = fabsf(ea);
        float angle_tol = use_visual ? STACK_ANGLE_OK_DEG : STACK_GYRO_OK_DEG;

        if (aex <= STACK_OK_PX && aey <= STACK_OK_PX && aea <= angle_tol)
        {
            if (moving)
            {
                Motor_SoftStop();
                moving = 0;
                stable = 0;
                flush_calibration_frames(&raw_new, RING_FLUSH_COARSE_MS);
            }
            else
            {
                // 只统计停车后仍在误差范围内的新帧。
                ++stable;
                if (stable >= RING_V_STABLE)
                {
                    ok = 1;
                    break;
                }
            }
            continue;
        }
        stable = 0;                    /* 停车后出窗则重新进入速度对中 */

        float vx = (aex > STACK_OK_PX) ? RING_FWD_DIR * RING_VF_KP * ex : 0.0f;
        /* base_control的vy正=车左移，与位置模式strafe正方向相反 */
        float vy = (aey > STACK_OK_PX) ? -RING_STRAFE_DIR * RING_VS_KP * ey : 0.0f;
        float vmax = (aex <= 8.0f && aey <= 8.0f) ? RING_V_NEAR_MAX : RING_V_MAX;
        vx = calibration_limit(vx, RING_V_MIN, vmax);
        vy = calibration_limit(vy, RING_V_MIN, vmax);
        float yaw_kp = use_visual ? STACK_YAW_DIR * STACK_VA_KP : STACK_GYRO_KP;
        float w = (aea > angle_tol) ? yaw_kp * ea : 0.0f;
        base_control(vx, vy, calibration_limit(w, 0.0f, STACK_W_MAX));       /* XY视觉对中+当前可用的视觉/陀螺仪角度环。 */
        moving = 1;
    }

    Motor_Stop();
    visual_idle();
    return ok;
}

/* 圆环位置精调。 */
#define RING_POS_PPM       12.73f  // 位置模式每mm指令脉冲数 16细分3200/圈÷轮周251.33

#define RING_POS_STRAFE_K  0.89f   // 麦轮横移效率
#define RING_POS_VEL       40      // 位置模式速度RPM
#define RING_POS_ACC       40      // 加速度1-255
#define RING_POS_WAIT_PAD  250     // 等待加减速固定余量ms
#define RING_POS_MIN_WAIT   60U   /* 给新指令清除上一条到位标志的时间 */
static uint8_t ring_arrived;
static const uint8_t ring_addr[4] = {2, 1, 3, 4}; // FL、FR、RL、RR

//-------------------------------------------------------------------------------------------------------------------
//  @brief              丢弃缓冲旧帧，等待精调所需的新帧和停稳时间
//  @return            /
//  @param             /
//  @Sample usage:     ring_flush_fine();
//------------------------------------------------------------------------------------------------------------------
static void ring_flush_fine(void)
{
    uint32_t t0 = HAL_GetTick();
    uint32_t min_ms = ring_arrived ? RING_FINE_MIN_MS : RING_FLUSH_MS;
    uint8_t frames = 0;
    if (vision_rx_flag)
    {
        vision_parse();
    }
    ring_new = 0;                 /* 入口缓冲中的帧不算运动后的新帧 */
    while (HAL_GetTick() - t0 < RING_FINE_MAX_MS)
    {
        base_pose_poll();
        if (vision_rx_flag)
        {
            vision_parse();
        }
        if (ring_new)
        {
            ring_new = 0;
            if (frames < RING_FINE_NEW_FRAMES)
            {
                ++frames;
            }
        }
        if (frames >= RING_FINE_NEW_FRAMES && HAL_GetTick() - t0 >= min_ms)
        {
            return;
        }
        base_pose_delay(10);
    }
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              通过 UART5 查询单个底盘电机的到位状态
//  @return            1=使能且到位，0=未到位或异常，-1=无有效回复
//  @param             addr 电机地址
//  @Sample usage:     ring_pos_read_arrived(2);
//------------------------------------------------------------------------------------------------------------------
static int8_t ring_pos_read_arrived(uint8_t addr)
{
    uint8_t q[3] = {addr, 0x3A, 0x6B};
    uint8_t rx[16], b;
    uint8_t len = 0;
    uint32_t t0;
    if (huart5.gState != HAL_UART_STATE_READY || huart5.RxState != HAL_UART_STATE_READY)
    {
        return -1;
    }

    t0 = HAL_GetTick();
    while (HAL_GetTick() - t0 < 1U && HAL_UART_Receive(&huart5, &b, 1, 0) == HAL_OK) {}
    __HAL_UART_CLEAR_OREFLAG(&huart5);
    if (HAL_UART_Transmit(&huart5, q, sizeof(q), 3) != HAL_OK)
    {
        return -1;
    }

    t0 = HAL_GetTick();
    while (HAL_GetTick() - t0 < 8U && len < sizeof(rx))
    {
        if (HAL_UART_Receive(&huart5, &b, 1, 1) != HAL_OK)
        {
            continue;
        }
        rx[len++] = b;
        if (len >= 4U && rx[len - 4U] == addr && rx[len - 3U] == 0x3A && rx[len - 1U] == 0x6B)
        {
            return ((rx[len - 2U] & 0x8F) == 0x03) ? 1 : 0;
        }
    }
    return -1;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              等待电机运动，同时更新底盘定位
//  @return            /
//  @param             wait_ms 等待时间（ms）
//  @Sample usage:     cal_pose_wait(60);
//------------------------------------------------------------------------------------------------------------------
static void cal_pose_wait(uint32_t wait_ms)
{
    uint32_t t0 = HAL_GetTick();
    while (HAL_GetTick() - t0 < wait_ms)
    {
        uint32_t elapsed, left;
        base_pose_poll();
        elapsed = HAL_GetTick() - t0;
        if (elapsed >= wait_ms)
        {
            break;
        }
        left = wait_ms - elapsed;
        base_pose_delay(left > 5U ? 5U : left);
    }
    base_pose_poll();
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              等待四轮连续两次到位，无有效回复时按估算时间等待
//  @return            /
//  @param             wheel_mm 四轮中的最长轮程（mm）
//  @Sample usage:     ring_pos_wait(longest);
//------------------------------------------------------------------------------------------------------------------
static void ring_pos_wait(float wheel_mm)
{
    uint32_t t0 = HAL_GetTick();
    uint32_t motion_ms = (uint32_t)((wheel_mm / 251.327408f) * (60.0f / RING_POS_VEL) * 1200.0f);
    uint32_t wait_ms = motion_ms + RING_POS_WAIT_PAD;
    uint32_t min_ms = motion_ms > RING_POS_MIN_WAIT ? motion_ms : RING_POS_MIN_WAIT;
    uint8_t stable = 0;
    ring_arrived = 0;      /* 未确认到位时，视觉刷新仍至少等原来的350ms。 */
    cal_pose_wait(min_ms);

    while (HAL_GetTick() - t0 < wait_ms)
    {
        uint8_t all_arrived = 1;
        for (uint8_t i = 0; i < 4; ++i)
        {
            base_pose_poll();
            if (HAL_GetTick() - t0 >= wait_ms)
            {
                all_arrived = 0;
                break;
            }
            int8_t state = ring_pos_read_arrived(ring_addr[i]);
            if (state < 0)
            {
                uint32_t used = HAL_GetTick() - t0;
                if (used < wait_ms)
                {
                    cal_pose_wait(wait_ms - used);
                }
                else
                {
                    base_pose_poll();
                }
                return;
            }
            if (state != 1)
            {
                all_arrived = 0;
            }
        }
        stable = all_arrived ? stable + 1U : 0;
        if (stable >= 2U)
        {
            base_pose_poll();
            ring_arrived = 1;
            return;
        }

        uint32_t used = HAL_GetTick() - t0;
        if (used >= wait_ms)
        {
            break;
        }
        cal_pose_wait(wait_ms - used > 10U ? 10U : wait_ms - used);
    }
    base_pose_poll();
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              同步发送四轮位置指令，并等待电机运动
//  @return            /
//  @param             wheel 左前、右前、左后、右后的有符号轮程（mm）
//  @Sample usage:     ring_pos_move_wheels(wheel);
//------------------------------------------------------------------------------------------------------------------
static void ring_pos_move_wheels(const float *wheel)
{
    float longest = 0.0f;
    mmcl_len = 0;
    for (uint8_t i = 0; i < 4; i++)
    {
        float distance = fabsf(wheel[i]);
        if (distance > longest)
        {
            longest = distance;
        }
        uint32_t pulses = (uint32_t)(distance * RING_POS_PPM + 0.5f);
        if (pulses == 0)
        {
            pulses = 1;
        }
        uint8_t forward = (i == 1 || i == 3) ? 1 : 0;
        uint8_t direction = (wheel[i] >= 0.0f) ? forward : (forward ^ 1);
        Emm_V5_MMCL_Pos_Control(ring_addr[i], direction, RING_POS_VEL, RING_POS_ACC, pulses, 0, 0);
    }
    Emm_V5_Multi_Motor_Cmd(0);
    ring_pos_wait(longest);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              将前后、横移和转角合成一次四轮位置动作
//  @return            /
//  @param             fwd 前后位移（mm）
//  @param             strafe 横移位移（mm）
//  @param             rot 转角对应的单侧轮差弧长（mm）
//  @Sample usage:     ring_pos_move_xy(outx, outy, rot);
//------------------------------------------------------------------------------------------------------------------
static void ring_pos_move_xy(float fwd, float strafe, float rot)
{
    if (fabsf(fwd) < 0.01f && fabsf(strafe) < 0.01f && fabsf(rot) < 0.01f)
    {
        return;
    }
    base_pose_poll();

    float side = strafe * STRAFE_DIR_K / RING_POS_STRAFE_K;
    float wheel[4] = { fwd + side - rot, fwd - side + rot, fwd - side - rot, fwd + side + rot };
    ring_pos_move_wheels(wheel);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              无视觉角度时，用陀螺仪回到本次校准的参考朝向
//  @return            /
//  @param             rel0 参考相对航向（°）
//  @Sample usage:     ring_yaw_fix(rel0);
//------------------------------------------------------------------------------------------------------------------
static void ring_yaw_fix(float rel0)
{
    for (uint8_t i = 0; i < 2; i++)
    {
        base_pose_poll();
        float error = norm180(rel0 - get_yaw_rel());
        if (error > -RING_YAW_OK_DEG && error < RING_YAW_OK_DEG)
        {
            return;
        }

        float arc = calibration_limit(error * RING_POS_YAW_MM, 0.0f, RING_YAW_CMAX);
        float wheel[4] = {-arc, arc, -arc, arc};
        ring_pos_move_wheels(wheel);
    }
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              按圆环连线修正朝向，并用陀螺仪记录实际转角
//  @return            下一次修正使用的参考相对航向（°）
//  @param             rel0 视觉角度缺失时使用的参考航向（°）
//  @Sample usage:     rel0 = ring_yaw_fix_vision(rel0);
//------------------------------------------------------------------------------------------------------------------
static float ring_yaw_fix_vision(float rel0)
{
    /* 等一帧带角度的新数据（调用前已冲过旧帧）；没帧/没角度→陀螺仪版兜底 */
    if (wait_calibration_frame(&ring_new, 800) == 0 || (ring_found & 2) == 0)
    {
        ring_yaw_fix(rel0);
        ring_flush_fine();        /* 陀螺仪兜底也在这里刷新，调用方无需再刷新一遍。 */
        return rel0;
    }

    for (uint8_t i = 0; i < RING_VIS_YAW_ROUNDS; i++)
    {
        base_pose_poll();
        float a = ring_ang;
        if (fabsf(a) <= RING_VIS_YAW_HANDOFF_DEG)
        {
            return get_yaw_rel();
        }

        float max_turn = RING_YAW_CMAX / RING_POS_YAW_MM;
        float arc = calibration_limit(RING_VIS_YAW_K * a, 0.0f, max_turn) * RING_POS_YAW_MM;
        float wheel[4] = {-arc, arc, -arc, arc};
        float y0 = get_yaw_rel();
        float h0 = get_head();
        ring_pos_move_wheels(wheel);

        /* 车头真转了：记账head跟上陀螺仪实测转角 */
        float h = h0 + norm180(get_yaw_rel() - y0);
        base_pose_poll();
        while (h >= 360.0f) h -= 360.0f;
        while (h <    0.0f) h += 360.0f;
        base_record_head(h); /* 仅更新记账角；自估XY不是已知锚点，不能清OPS故障 */

        /* 冲掉自转期间旧帧，等新角度复测 */
        ring_flush_fine();
        if (wait_calibration_frame(&ring_new, 800) == 0 || (ring_found & 2) == 0)
        {
            return get_yaw_rel();                  /* 复测没角度：转多少算多少 */
        }
    }
    return get_yaw_rel();
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              执行圆环速度粗调、朝向修正和位置精调
//  @return            1=对准成功，0=校准失败
//  @param             /
//  @Sample usage:     ring_pid_xy();
//------------------------------------------------------------------------------------------------------------------
static uint8_t ring_pid_xy(void)
{
    uint8_t  parked = 0;                       /* 已停车，后续新帧才能确认稳定。 */
    uint32_t verify_t0 = 0;
    uint32_t t0 = HAL_GetTick();
    uint32_t last_rx = HAL_GetTick();      /* 任何有效帧都刷新：5秒没帧=链路死 */
    uint32_t last_found = HAL_GetTick();   /* found!=0才刷新：8秒没找到=车停太偏 */
    uint8_t  head_tried = 0;                    // 精修前角度回正只试一次（没角度帧不卡流程）
    uint8_t  vphase = 0, vstable = 0;           // 粗校速度段:进行中标志/进粗窗稳帧计数
    float rel0 = get_yaw_rel();                 // 视觉回正的陀螺基准(回正后更新);全程不用陀螺锁头——角度只认视觉传的ring_ang

    while (HAL_GetTick() - t0 < RING_AXIS_TIMEOUT)
    {
        base_pose_poll();
        uint8_t fresh = wait_calibration_frame(&ring_new, 800);
        if (fresh != 0)
        {
            last_rx = HAL_GetTick();
        }
        if (fresh == 0 || (ring_found & 0x01) == 0)
        {
            parked = 0;
            vstable = 0;
            Motor_Stop();
            if (fresh == 0)
            {
                if (HAL_GetTick() - last_rx >= 3000)
                {
                    rough_ring_watch();
                }
                if (HAL_GetTick() - last_rx > 5000)
                {
                    return 0;
                }
            }
            else if (HAL_GetTick() - last_found > 8000)
            {
                return 0;
            }
            continue;
        }
        last_found = HAL_GetTick();

        float ex = (float)ring_dx;               // 前移轴误差
        float ey = (float)ring_dy;               // 横移轴误差
        float aex = (ex < 0) ? -ex : ex;
        float aey = (ey < 0) ? -ey : ey;

        // 精调停车后，位置和角度必须逐帧通过，持续 200 ms 才算对准。
        if (vphase == 0 && (ring_found & 0x03) == 0x03 &&
            fabsf((float)ring_dx) <= RING_OK_PX &&
            fabsf((float)ring_dy) <= RING_OK_PX &&
            fabsf(ring_ang) <= RING_VIS_YAW_OK_DEG)
        {
            if (parked == 0)
            {
                Motor_Stop();
                if (vision_rx_flag)
                {
                    vision_parse();
                }
                ring_new = 0;                       /* 触发停车和停车期间缓冲的帧不计数。 */
                parked = 1;
                verify_t0 = HAL_GetTick();
                continue;
            }
            if (HAL_GetTick() - verify_t0 >= RING_VERIFY_MS)
            {
                return 1;
            }
            continue;
        }
        parked = 0;                                 /* 出窗则重新修正，再停车重新累计。 */

        // 超出粗窗时使用连续速度校准。
        if (aex > RING_COARSE_PX || aey > RING_COARSE_PX)
        {
            ring_arrived = 0;
            vphase = 1;
            vstable = 0;
            get_yaw_rel();                              // 顺带喂OPS:速度段车连续动,测量轮计数要实时解算
            float vx = RING_FWD_DIR     * RING_VF_KP * (float)ring_dx;
            float vy = -RING_STRAFE_DIR * RING_VS_KP * (float)ring_dy;  // 取负:位置模式strafe正=车右移,base_control的vy正=车左移,两套正方向相反;前后轴两边都是正=前进,不用翻
            float vmax = (aex <= 8.0f && aey <= 8.0f) ? RING_V_NEAR_MAX : RING_V_MAX;   // 近窗降速:冲3px分界线不带大速度,防交接回弹
            vx = calibration_limit(vx, RING_V_MIN, vmax);
            vy = calibration_limit(vy, RING_V_MIN, vmax);
            float w = (ring_found & 0x02) ? RING_VIS_YAW_K * RING_VA_KP * ring_ang : 0.0f;
            base_control(vx, vy, calibration_limit(w, 0.0f, RING_W_MAX));

            continue;                                   // 速度段只发车,不走位置步进
        }

        if (vphase)
        {
            base_control(0, 0, 0);
            ++vstable;
            if (vstable < RING_V_STABLE)
            {
                continue;
            }
            Motor_SoftStop();
            vphase = vstable = 0;
            flush_calibration_frames(&ring_new, RING_FLUSH_COARSE_MS);
            rel0 = ring_yaw_fix_vision(rel0);
            head_tried = 1;
            continue;
        }

        /* 当前新帧已在0.5度交接窗内时直接联合精修；大角度先独立回正。
           独立回正函数内部完成运动后的帧刷新，下一轮重读XY再移动。 */
        if (head_tried == 0)
        {
            head_tried = 1;
            if ((ring_found & 0x02) && fabsf(ring_ang) <= RING_VIS_YAW_HANDOFF_DEG)
            {
                rel0 = get_yaw_rel();
            }
            else
            {
                ring_flush_fine();
                rel0 = ring_yaw_fix_vision(rel0);
                continue;                          /* 车头转过后，重读XY误差再精修。 */
            }
        }

        // 精调将XY小步和转角合为一次位置指令。
        float outx = (aex > RING_OK_PX) ? RING_FWD_DIR * RING_FWD_KP * ex : 0.0f;
        float outy = (aey > RING_OK_PX) ? RING_STRAFE_DIR * RING_STRAFE_KP * ey : 0.0f;
        float rot = (ring_found & 0x02) ? RING_VIS_YAW_K * ring_ang * RING_POS_YAW_MM : 0.0f;
        ring_pos_move_xy(calibration_limit(outx, RING_FWD_MIN, RING_FWD_MAX),
                         calibration_limit(outy, RING_FWD_MIN, RING_STRAFE_MAX),
                         calibration_limit(rot, 0.0f, RING_YAW_CMAX));

        /* 收到足够新帧后继续精修，避免每个小步都固定停350ms。 */
        ring_flush_fine();
    }

    Motor_Stop();
    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              等待识别姿态，启动视觉并对准 2 号环
//  @return            1=校准成功，0=校准失败
//  @param             /
//  @Sample usage:     ring_calibrate();
//------------------------------------------------------------------------------------------------------------------
uint8_t ring_calibrate(void)
{
    tower_wait_all(RING_IDENTIFY_WAIT_MS, 1);
    base_pose_delay(100);                       // 姿态等待返回后，再等100ms才发对应校准模式。
    ring_arrived = 0;
    ring_new = 0;
    vision_rx_flag = 0;                        // 清掉缓冲里可能躺着的旧帧

    rough_ring_watch();
    /* 姿态等待已在发模式前完成；随后丢弃旧帧，进入校准。 */
    flush_calibration_frames(&ring_new, RING_IDENTIFY_SETTLE_MS);
    wait_calibration_frame(&ring_new, 2000); // 等首帧新数据

    ring_new = 0;

    /* 精校已停车并连续确认新帧；出口不再另刷一轮、重复复核。 */
    uint8_t ok = ring_pid_xy();
    visual_idle();

    return ok;
}
