#include "bsp_vision.h"
#include "bsp_conf.h"
#include "bsp_hecal.h"
#include "usart.h"
#include <string.h>

/* Frame: [0x66][type][data...][CHK][0x77] */
#define VIS_HEAD   0x66
#define VIS_TAIL   0x77
#define VIS_QR     0x09
#define VIS_RING   0x03
#define VIS_RING_NEAREST 0x04  /* 放料对中：最靠近标定中心的圆环，不限编号 */
#define VIS_RING_LEN 12
/* [66][02][FLAGS][dXH][dXL][dYH][dYL][CHK][77] 共9字节。
   FLAGS bit0=找到目标，bit1=静止，bit2=已对准，bit5~7=当前识别颜色。
   dX/dY 是相对爪心的有符号像素偏差，高字节在前。 */
#define VIS_RAW     0x02
#define VIS_RAW_LEN 9      /* 原工程 9 字节帧 */
    /* 原工程 visual.c: [66 02 FLAGS XH XL YH YL CHK 77] 共9字节 */
#define VIS_RAWV        0x0C   /* 带帧间运动量的物料帧 */
#define VIS_RAWV_LEN    13     /* [66][0C][FLAGS][dxH][dxL][dyH][dyL][duH][duL][dvH][dvL][CHK][77] */
#define VIS_QR_ALT 0x01
#define VIS_SCAN   0x0B
#define VIS_RESET  0x0D
#define VIS_CAMERA_GYRO 0x0E
#define VIS_CAMERA_GYRO_LEN 7
#define VIS_STAGE3 0x0F
#define VIS_STAGE3_LEN 11
#define VIS_STAGE3_OBJECTS 0x11U
#define VIS_STAGE3_OBJECTS_LEN 28U
#define VIS_CAMERA_READY 0x10U
#define VIS_CAMERA_READY_LEN 7U
#define VIS_READY_MAGIC 0xA5U
#define VIS_READY_VERSION 1U
#define VIS_READY_TIMEOUT_MS 750U
#define VIS_QR_LEN   16
#define VIS_SCAN_LEN 7
#define VIS_HB_LEN   6
#define VIS_BUF_SIZE 32
#define VIS_TABLE 0x13U  /* stationary 300 mm platter, never a ring */
#define VIS_PNP 0x12U
#define VIS_PNP_LEN 20U
#define VIS_EMPTY 0x1AU
#define VIS_LOADED 0x1BU
/* Maix 1.0.38+ 可在同一帧尾部附加 8 字节侧环偏移。固定落点只读公共部分。 */
#define VIS_PNP_EXT 0x18U
#define VIS_PNP_EXT_LEN 28U
static vision_pnp_t pnp_frame;
static uint8_t pnp_token, pnp_have_seq, pnp_new;
static uint32_t pnp_request_ms;

volatile uint8_t vision_qr[12] = {0};
uint8_t vision_ring_new, vision_ring_found;
uint8_t vision_ring_id;
uint8_t vision_ring_yaw_valid;
uint8_t vision_ring_all_visible;
uint8_t vision_ring_search_flags;
int16_t vision_ring_yaw_tenths;
static uint8_t requested_ring = 2U;
static uint8_t requested_ring_mode = VIS_RING;
int16_t vision_ring_dx, vision_ring_dy;
uint32_t vision_ring_rx_ms;
uint8_t vision_camera_gyro_valid;
uint16_t vision_camera_gyro_cdeg_s;
uint32_t vision_camera_gyro_rx_ms;
uint8_t vision_stage3_new, vision_stage3_found, vision_stage3_gyro_valid;
int16_t vision_stage3_dx, vision_stage3_dy;
uint16_t vision_stage3_gyro_cdeg_s;
uint32_t vision_stage3_rx_ms;
uint32_t vision_stage3_capture_ms;
uint8_t vision_stage3_count;
vision_stage3_object_t vision_stage3_objects[VISION_STAGE3_OBJECTS];
/* 任务码四组（拆分顺序见 bsp_vision.h 注释） */
volatile uint8_t batch1_color[3] = {0};
volatile uint8_t batch1_ring[3] = {0};
volatile uint8_t batch2_color[3] = {0};
volatile uint8_t batch2_ring[3] = {0};
volatile uint8_t vision_task_valid = 0;
/* 原料区物料识别结果（模式2） */
volatile uint8_t vision_raw_new = 0;
volatile uint8_t vision_raw_found = 0;
volatile uint8_t vision_raw_motion = 0;
volatile uint8_t vision_raw_aligned = 0;
volatile int16_t vision_raw_dx = 0;
volatile int16_t vision_raw_dy = 0;
volatile int16_t vision_raw_du = 0;   /* 帧间位移 U（px/帧，右正） */
volatile int16_t vision_raw_dv = 0;   /* 帧间位移 V（px/帧，下正） */
volatile uint8_t vision_raw_has_uv = 0;
volatile uint8_t vis_dbg_raw_requested_color = 0U;
volatile uint8_t vis_dbg_raw_reply_color = 0U;
volatile uint32_t vis_dbg_raw_color_rejects = 0U;
static uint8_t raw_expected_color = 0U;
static uint32_t stage3_tx_at, stage3_byte_at;
static uint8_t stage3_tx_valid;
volatile uint32_t vis_stage3_partial, vis_stage3_bad, vis_stage3_wrong;
volatile uint8_t vis_stage3_mode;
volatile uint8_t vision_raw_aux_prediction = 0;
volatile uint8_t vision_qr_new = 0;
volatile uint8_t vision_scan_new = 0;
volatile int8_t  vision_scan_vx = 0, vision_scan_vy = 0;
volatile uint16_t vision_scan_ms = 0;
volatile uint8_t vision_reset_new = 0;
volatile int8_t  vision_reset_dx = 0, vision_reset_dy = 0;

/* ===== 硬件在环验证用观察量：不加 static，ST-LINK 可按地址直读 =====
   vis_dbg_tx_qr     : BSP_VISION_RequestQR 实际发出的次数（应等于原工程每秒重发）
   vis_dbg_tx_idle   : BSP_VISION_Idle 发出的次数（扫完必须发一次）
   vis_dbg_rx_frame  : 收到并通过长度/头尾/校验的完整帧数
   vis_dbg_rx_bad    : 收到完整帧但校验不通过的次数
   vis_dbg_qr_ok     : 通过"颜色1~6、圆环1~3"验收的任务码帧数
   vis_dbg_last[16]  : 最近一次通过校验的原始帧字节
   vis_dbg_last_len  : 该帧长度
   vis_dbg_last_type : 该帧类型字节（0x09/0x01/0x0B/0x0D/0x00） */
volatile uint32_t vis_dbg_tx_qr    = 0;
volatile uint32_t vis_dbg_tx_idle  = 0;
volatile uint32_t vis_dbg_rx_frame = 0;
volatile uint32_t vis_dbg_rx_bad   = 0;
volatile uint32_t vis_dbg_qr_ok    = 0;
volatile uint8_t  vis_dbg_last[16] = {0};
volatile uint8_t  vis_dbg_last_len = 0;
volatile uint8_t  vis_dbg_last_type = 0xFF;


static uint8_t  rx_byte;
static uint8_t  rx_tmp[VIS_BUF_SIZE];
static uint8_t  completed_frame[VIS_BUF_SIZE];
static volatile uint8_t rx_len = 0;
static volatile uint8_t rx_need = 0;
static volatile uint8_t rx_ready = 0;
volatile uint32_t vision_raw_rx_ms;
static uint32_t completed_ms;
static uint8_t  frame_len_done = 0;

/* UART0 is also the camera's boot console. Accept only an explicit ready
   heartbeat from the running application, and expire it if the camera stops. */
volatile uint8_t vis_dbg_camera_ready;
volatile uint32_t vis_dbg_ready_count, vis_dbg_ready_ms, vis_dbg_tx_blocked;
static volatile uint8_t vision_tx_busy, vision_command_valid, vision_command_pending;
static volatile uint8_t vision_command_mode, vision_command_target;

static uint8_t vision_ready_at(uint32_t now)
{
    return vis_dbg_camera_ready && now - vis_dbg_ready_ms < VIS_READY_TIMEOUT_MS;
}

static void vision_camera_heartbeat(const uint8_t *frame)
{
    if (frame[2] != VIS_READY_MAGIC || frame[3] != VIS_READY_VERSION || frame[4] > 1U ||
        frame[5] != (uint8_t)(frame[1] + frame[2] + frame[3] + frame[4])) return;
    const uint32_t now = HAL_GetTick();
    if (frame[4])
    {
        /* Resend the latest requested mode after the camera reconnects. */
        if (!vision_ready_at(now) && vision_command_valid) vision_command_pending = 1U;
        vis_dbg_ready_ms = now;
        vis_dbg_camera_ready = 1U;
        ++vis_dbg_ready_count;
    }
    else vis_dbg_camera_ready = 0U;
}

static void vision_flush_command(void);

static uint8_t type_to_len(uint8_t t)
{
    if (t == VIS_PNP_EXT) return VIS_PNP_EXT_LEN;
    if (t == VIS_PNP || t == VIS_TABLE || t == VIS_EMPTY || t == VIS_LOADED) return VIS_PNP_LEN;
    if (t == VIS_RING || t == VIS_RING_NEAREST) return VIS_RING_LEN;
    if (t == VIS_QR || t == VIS_QR_ALT) return VIS_QR_LEN;
    if (t == VIS_SCAN || t == VIS_RESET) return VIS_SCAN_LEN;
    if (t == VIS_RAW)  return VIS_RAW_LEN;
    if (t == VIS_RAWV) return VIS_RAWV_LEN;
    if (t == VIS_CAMERA_GYRO) return VIS_CAMERA_GYRO_LEN;
    if (t == VIS_STAGE3) return VIS_STAGE3_LEN;
    if (t == VIS_STAGE3_OBJECTS) return VIS_STAGE3_OBJECTS_LEN;
    if (t == VIS_CAMERA_READY) return VIS_CAMERA_READY_LEN;
    if (t == 0x00) return VIS_HB_LEN;
    /* 手眼标定指令（见 bsp_hecal.h）*/
    if (t == HEC_MOVE)  return HEC_LEN_MOVE;
    if (t == HEC_QUERY) return HEC_LEN_QUERY;
    if (t == HEC_CLAW)  return HEC_LEN_CLAW;
    if (t == HEC_CTRL)  return HEC_LEN_CTRL;
    if (t == HEC_JOG)   return HEC_LEN_JOG;
    if (t == HEC_VJOG)  return HEC_LEN_VJOG;
    if (t == HEC_PMOVE) return HEC_LEN_PMOVE;
    if (t == HEC_CHASSIS) return HEC_LEN_CHASSIS;
    if (t == HEC_TRACK) return HEC_LEN_TRACK;
    return 0;
}

/*-------------------------------------------------------------------------------------------------------------------
//  @brief              UART4 接收中断的自愈
//
//  必须做这件事的原因（实测踩过）：
//    1) UART4 的 NVIC 优先级原来是 5，正好等于 FreeRTOS 的
//       configMAX_SYSCALL_INTERRUPT_PRIORITY(=5)，
//       于是任何 taskENTER_CRITICAL() 的临界区都会把 UART4 中断一起屏蔽。
//       一帧 11 字节只占 ~1ms，临界区稍长就溢出（ORE）。
//    2) HAL 收到 ORE 会直接"结束接收"并把 RXNEIE 清 0，
//       之后串口一个字节都收不到，而且不会有任何报错 —— 表现为"上电后
//       视觉链路突然全哑"，极难查。
//  这里做两件事：
//    · 把 NVIC 优先级提到 4（不在 FreeRTOS 临界区屏蔽范围内；回调里不调用
//      任何 FreeRTOS API，所以安全）；
//    · 再加一道保险：轮询发现接收没在跑就清错误标志重新武装。
//  优先级也放在这里设置，CubeMX 重新生成 usart.c 把手写改动覆盖掉也不影响。
//------------------------------------------------------------------------------------------------------------------*/
static void vision_rx_rearm(void)
{
    /* 直接看 RXNEIE 这一位：它才是"能不能收"的唯一真相。
       只看 RxState 不够 —— 实测出现过 RxState 还停在 BUSY_RX、但 RXNEIE
       已经被关掉的情况，那种状态下串口永远收不到东西。 */
    if (__HAL_UART_GET_IT_SOURCE(&huart4, UART_IT_RXNE) == RESET)
    {
        __HAL_UART_CLEAR_OREFLAG(&huart4);
        __HAL_UART_CLEAR_FEFLAG(&huart4);
        __HAL_UART_CLEAR_NEFLAG(&huart4);
        __HAL_UART_CLEAR_PEFLAG(&huart4);
        /* RxState 若是残留的 BUSY_RX，HAL 会拒绝重新武装，这里强制拉回 READY */
        if (huart4.RxState != HAL_UART_STATE_READY)
        {
            huart4.RxState = HAL_UART_STATE_READY;
        }
        rx_len = 0;
        (void)HAL_UART_Receive_IT(&huart4, &rx_byte, 1);
    }
}

/* HAL 的串口错误回调（弱定义）：出错导致接收被 HAL 关掉时立刻重新武装 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart != NULL && huart->Instance == UART4)
    {
        vision_rx_rearm();
    }
}

void BSP_VISION_Init(void)
{
    rx_len = 0;
    rx_ready = 0;
    vis_dbg_camera_ready = 0U;
    vision_command_valid = vision_command_pending = vision_tx_busy = 0U;
    /* 提到 FreeRTOS 临界区屏蔽线以上（5 -> 4），避免 ORE 把接收打断 */
    HAL_NVIC_SetPriority(UART4_IRQn, 4, 0);
    HAL_UART_Receive_IT(&huart4, &rx_byte, 1);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    uint8_t b;

    if (huart->Instance != UART4) return;

    b = rx_byte;
    if (vision_command_mode == VIS_STAGE3_OBJECTS || vision_command_mode == VIS_STAGE3)
    {
        /* At 115200 the complete 28-byte reply takes 2.43 ms. A truncated
           packet must not swallow the next frame header after a long gap. */
        const uint32_t stamp = HAL_GetTick();
        if (rx_len && stamp - stage3_byte_at >= 5U)
        {
            rx_len = 0U;
            ++vis_stage3_partial;
        }
        stage3_byte_at = stamp;
    }

    if (rx_len == 0)
    {
        if (b == VIS_HEAD) { rx_tmp[0] = b; rx_len = 1; }
    }
    else if (rx_len == 1)
    {
        uint8_t n = type_to_len(b);
        if (n == 0) rx_len = (b == VIS_HEAD) ? 1 : 0;
        else { rx_tmp[1] = b; rx_need = n; rx_len = 2; }
    }
    else
    {
        if (rx_len < VIS_BUF_SIZE) { rx_tmp[rx_len] = b; rx_len++; }
        if (rx_len >= rx_need)
        {
            if (b == VIS_TAIL)
            {
                if (rx_tmp[1] == VIS_CAMERA_READY)
                {
                    /* A heartbeat must never overwrite an unread vision frame. */
                    vision_camera_heartbeat(rx_tmp);
                }
                else
                {
                    memcpy(completed_frame, rx_tmp, rx_need);
                    completed_ms = HAL_GetTick();
                    frame_len_done = rx_need;
                    rx_ready = 1;
                }
            }
            rx_len = 0;
        }
    }

    HAL_UART_Receive_IT(&huart4, &rx_byte, 1);
}

static uint8_t vision_set_task_code(const uint8_t digits[12])
{
    for (uint8_t group = 0U; group < 4U; ++group)
    {
        uint8_t seen = 0U;
        const uint8_t max = group % 2U ? 3U : 6U;
        for (uint8_t i = 0U; i < 3U; ++i)
        {
            const uint8_t digit = digits[3U * group + i];
            if (digit < 1U || digit > max || (seen & (1U << digit))) return 0U;
            seen |= 1U << digit;
        }
    }
    for (uint8_t i = 0U; i < 12U; ++i) vision_qr[i] = digits[i];
    for (uint8_t i = 0U; i < 3U; ++i)
    {
        batch1_color[i] = digits[i];
        batch1_ring[i] = digits[3U + i];
        batch2_color[i] = digits[6U + i];
        batch2_ring[i] = digits[9U + i];
    }
    vision_task_valid = 1U;
    return 1U;
}

uint8_t BSP_VISION_ParseTaskCode(const char *code)
{
    uint8_t digits[12];
    if (code == NULL || strlen(code) != 15U) return 0U;
    for (uint8_t group = 0U; group < 4U; ++group)
    {
        if (group != 0U && code[4U * group - 1U] != '+') return 0U;
        for (uint8_t i = 0U; i < 3U; ++i)
        {
            char ch = code[4U * group + i];
            if (ch < '0' || ch > '9') return 0U;
            digits[3U * group + i] = (uint8_t)(ch - '0');
        }
    }
    return vision_set_task_code(digits);
}

void BSP_VISION_LoadDefaultTask(void)
{
    (void)BSP_VISION_ParseTaskCode(BSP_VISION_DEFAULT_TASK_CODE);
}

uint8_t BSP_VISION_GetTaskBatch(uint8_t batch, uint8_t colors[3], uint8_t rings[3])
{
    if (!vision_task_valid || batch > 1U) return 0U;
    for (uint8_t i = 0U; i < 3U; ++i)
    {
        colors[i] = batch ? batch2_color[i] : batch1_color[i];
        rings[i] = batch ? batch2_ring[i] : batch1_ring[i];
    }
    return 1U;
}

void BSP_VISION_Poll(void)
{
    uint32_t rx_ms;
    uint8_t frame[VIS_BUF_SIZE];
    uint8_t n, sum, i;

    /* 保险：万一 ORE 之类把 HAL 的接收关掉了，这里重新武装（见 vision_rx_rearm） */
    vision_rx_rearm();
    vision_flush_command();

    {
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        if (!rx_ready)
        {
            __set_PRIMASK(primask);
            return;
        }
        rx_ms = completed_ms;
        n = frame_len_done;
        if (n <= VIS_BUF_SIZE) memcpy(frame, completed_frame, n);
        rx_ready = 0;
        __set_PRIMASK(primask);
    }

    if (n < 5 || frame[0] != VIS_HEAD || frame[n - 1] != VIS_TAIL) return;

    sum = 0;
    for (i = 1; i < n - 2; i++) sum += frame[i];
    if (sum != frame[n - 2])
    {
        if (frame[1] == VIS_STAGE3 || frame[1] == VIS_STAGE3_OBJECTS) ++vis_stage3_bad;
        ++vis_dbg_rx_bad;
        return;
    }

    /* 记录最近一帧原始内容，供 ST-LINK 对照 MaixCAM 实发内容 */
    vis_dbg_rx_frame++;
    vis_dbg_last_len  = n;
    vis_dbg_last_type = frame[1];
    for (i = 0; i < 16U && i < n; i++) vis_dbg_last[i] = frame[i];

    /* ===== 手眼标定指令：交给 bsp_hecal 处理（三轴定位 / 查位 / 夹爪） =====
       只有它自己判断"标定模式是否打开"，没打开时一律丢弃，不会误动机构。 */
    if (frame[1] == HEC_MOVE || frame[1] == HEC_QUERY || frame[1] == HEC_JOG ||
        frame[1] == HEC_CLAW || frame[1] == HEC_CTRL ||
        frame[1] == HEC_VJOG || frame[1] == HEC_PMOVE ||
        frame[1] == HEC_CHASSIS || frame[1] == HEC_TRACK)
    {
        BSP_HECAL_OnFrame(frame, n);
        return;
    }

    /* A queued command/image cannot outlive the camera heartbeat. */
    if ((frame[1] == VIS_QR || frame[1] == VIS_QR_ALT || frame[1] == VIS_SCAN ||
         frame[1] == VIS_RESET || frame[1] == VIS_STAGE3 || frame[1] == VIS_STAGE3_OBJECTS) &&
        (!vision_ready_at(HAL_GetTick()) || HAL_GetTick()-rx_ms > 250U)) return;

    if (frame[1] == VIS_QR || frame[1] == VIS_QR_ALT)
    {
        /* 只锁存当前扫码窗口的首个有效码。之后的重发不覆盖下一段任务。 */
        if (n == VIS_QR_LEN && vision_command_mode == 0x01U && !vision_task_valid)
        {
            if (vision_set_task_code(&frame[2]))
            {
                vision_qr_new = 1;
                vis_dbg_qr_ok++;
            }
        }
    }
    else if (((frame[1] == VIS_PNP || frame[1] == VIS_TABLE ||
               frame[1] == VIS_EMPTY || frame[1] == VIS_LOADED) && n == VIS_PNP_LEN) ||
             (frame[1] == VIS_PNP_EXT && n == VIS_PNP_EXT_LEN))
    {
        const uint8_t delta = (uint8_t)(frame[3] - pnp_frame.sequence);
        if (requested_ring_mode != (frame[1]==VIS_PNP_EXT?VIS_PNP:frame[1]) || frame[2] != pnp_token ||
            frame[4] > 7U || frame[5] >= 230U ||
            (pnp_have_seq && (!delta || delta >= 128U))) return;
        uint8_t action = VIS_WAIT, boxes = 0U;
        if (frame[1] == VIS_EMPTY || frame[1] == VIS_LOADED) {
            action = frame[14];
            boxes = frame[15];
            /* A suggestion cannot also be a measured point. A centre-only
               recheck is admissible only after a triple in this job. */
            if (action > VIS_CENTER || boxes > 3U || frame[16] || frame[17] ||
                (frame[4] && (frame[4] != 2U || action != VIS_CENTER || !boxes)) ||
                (action == VIS_BACK && boxes != 2U) ||
                ((action == VIS_RIGHT || action == VIS_LEFT) && (boxes < 1U || boxes > 2U)) ||
                (boxes == 3U && action != VIS_CENTER)) return;
        }
        pnp_frame.action = action;
        pnp_frame.boxes = boxes;
        pnp_frame.rx_ms = rx_ms;
        pnp_frame.sequence = frame[3];
        pnp_frame.mask = frame[4];
        /* 115200 8N1，扩展帧按 3 ms 计，比常规帧多 1 ms。 */
        pnp_frame.age_ms = frame[5] + (n == VIS_PNP_EXT_LEN ? 1U : 0U);
        for (i = 0U; i < 3U; ++i)
        {
            const uint8_t *p = frame + 6U + i * 4U;
            pnp_frame.u10[i] = (int16_t)(((uint16_t)p[0] << 8) | p[1]);
            pnp_frame.v10[i] = (int16_t)(((uint16_t)p[2] << 8) | p[3]);
        }
        if (frame[1]==VIS_EMPTY || frame[1]==VIS_LOADED)
            pnp_frame.u10[2] = pnp_frame.v10[2] = 0;
        pnp_frame.line_count = 0U;
        pnp_frame.line_tenths = 0;
        if (!(pnp_frame.mask & 1U) &&
            pnp_frame.v10[0] >= 2 && pnp_frame.v10[0] <= 3 &&
            pnp_frame.u10[0] >= -400 && pnp_frame.u10[0] <= 400)
        {
            pnp_frame.line_count = (uint8_t)pnp_frame.v10[0];
            pnp_frame.line_tenths = pnp_frame.u10[0];
            pnp_frame.u10[0] = pnp_frame.v10[0] = 0;
        }
        pnp_new = pnp_have_seq = 1U;
    }
    else if (frame[1] == VIS_CAMERA_GYRO && n == VIS_CAMERA_GYRO_LEN)
    {
        vision_camera_gyro_rx_ms = rx_ms;
        vision_camera_gyro_valid = frame[2] == 1U;
        vision_camera_gyro_cdeg_s = (uint16_t)(((uint16_t)frame[3] << 8) | frame[4]);
    }
    else if ((frame[1] == VIS_RING || frame[1] == VIS_RING_NEAREST) && n == VIS_RING_LEN)
    {
        if (frame[1] != requested_ring_mode) return;
        vision_ring_rx_ms = rx_ms;
        vision_ring_id = frame[3];
        vision_ring_found = (frame[2] & 0x01U) &&
                            ((frame[1] == VIS_RING_NEAREST)
                                 ? (vision_ring_id >= 1U && vision_ring_id <= 3U)
                                 : (vision_ring_id == requested_ring));
        vision_ring_yaw_valid = vision_ring_found && (frame[2] & 0x02U);
        vision_ring_all_visible = vision_ring_found && (frame[2] & 0x04U);
        vision_ring_search_flags = frame[2] & 0x18U; /* 边缘 / 有圆框 */
        vision_ring_yaw_tenths = (int16_t)(((uint16_t)frame[8] << 8) | frame[9]);
        vision_ring_dx = (int16_t)(((uint16_t)frame[4] << 8) | frame[5]);
        vision_ring_dy = (int16_t)(((uint16_t)frame[6] << 8) | frame[7]);
        vision_ring_new = 1U;
    }
    else if (frame[1] == VIS_STAGE3 && n == VIS_STAGE3_LEN)
    {
        const uint8_t color = frame[2] >> 5;
        if (raw_expected_color != color) { ++vis_stage3_wrong; return; }
        vision_stage3_count = 0U;
        vision_stage3_rx_ms = rx_ms;
        vision_stage3_capture_ms = rx_ms;
        vision_stage3_found = (frame[2] & 1U) != 0U;
        vision_stage3_gyro_valid = (frame[2] & 2U) != 0U;
        vision_stage3_dx = (int16_t)(((uint16_t)frame[3] << 8) | frame[4]);
        vision_stage3_dy = (int16_t)(((uint16_t)frame[5] << 8) | frame[6]);
        vision_stage3_gyro_cdeg_s = (uint16_t)(((uint16_t)frame[7] << 8) | frame[8]);
        vision_stage3_new = 1U;
    }
    else if (frame[1] == VIS_STAGE3_OBJECTS && n == VIS_STAGE3_OBJECTS_LEN)
    {
        const uint8_t color = frame[2] >> 5;
        const uint8_t count = frame[7];
        if (raw_expected_color != color) { ++vis_stage3_wrong; return; }
        if (count > VISION_STAGE3_OBJECTS) return;
        const uint8_t found = frame[2] & 1U;
        if (found && (!count || frame[8] != color)) return;
        for (i = 0U; i < count; ++i)
        {
            const uint8_t *p = &frame[8U + 6U * i];
            if (p[0] < 1U || p[0] > 6U) return;
            vision_stage3_objects[i] = (vision_stage3_object_t){
                (int16_t)(((uint16_t)p[1] << 8) | p[2]),
                (int16_t)(((uint16_t)p[3] << 8) | p[4]), p[0], p[5]};
        }
        vision_stage3_count = count;
        vision_stage3_rx_ms = rx_ms;
        const uint16_t age_ms = (uint16_t)(((uint16_t)frame[5] << 8) | frame[6]);
        vision_stage3_capture_ms = rx_ms - age_ms - 3U; /* 28 bytes at 115200 baud */
        vision_stage3_found = found;
        vision_stage3_gyro_valid = (frame[2] & 2U) != 0U;
        vision_stage3_gyro_cdeg_s = (uint16_t)(((uint16_t)frame[3] << 8) | frame[4]);
        vision_stage3_dx = found ? vision_stage3_objects[0].dx : 0;
        vision_stage3_dy = found ? vision_stage3_objects[0].dy : 0;
        vision_stage3_new = 1U;
    }
    else if (frame[1] == VIS_RAW || frame[1] == VIS_RAWV)
    {
        uint8_t has_uv = frame[1] == VIS_RAWV;
        if (n != (has_uv ? VIS_RAWV_LEN : VIS_RAW_LEN)) return;
        uint8_t color = frame[2] >> 5;
        vis_dbg_raw_reply_color = color;
        if (raw_expected_color != 0U && color != raw_expected_color)
        {
            vis_dbg_raw_color_rejects++;
            return;
        }

        vision_raw_rx_ms = rx_ms;
        vision_raw_found = (frame[2] & 0x01U) != 0U;
        vision_raw_motion = (frame[2] & 0x02U) != 0U;
        vision_raw_aligned = (frame[2] & 0x04U) != 0U;
        vision_raw_dx = (int16_t)(((uint16_t)frame[3] << 8) | frame[4]);
        vision_raw_dy = (int16_t)(((uint16_t)frame[5] << 8) | frame[6]);
        vision_raw_du = 0;
        vision_raw_dv = 0;
        vision_raw_aux_prediction = 0U;
        vision_raw_has_uv = has_uv;
        if (has_uv)
        {
            vision_raw_du = (int16_t)(((uint16_t)frame[7] << 8) | frame[8]);
            vision_raw_dv = (int16_t)(((uint16_t)frame[9] << 8) | frame[10]);
            if (!vision_raw_found)
            {
                if (frame[2] & 0x08U) vision_raw_aux_prediction = 2U;
                else if (frame[2] & 0x10U) vision_raw_aux_prediction = 1U;
            }
        }
        vision_raw_new = 1U;
    }
    else if (frame[1] == VIS_SCAN)
    {
        if (n == VIS_SCAN_LEN && vision_command_mode == 0x01U)
        {
            vision_scan_vx = (int8_t)frame[2];
            vision_scan_vy = (int8_t)frame[3];
            vision_scan_ms = (uint16_t)frame[4] * 100U;   /* 0.1s单位 -> ms */
            vision_scan_new = 1;
        }
    }
    else if (frame[1] == VIS_RESET)
    {
        if (n == VIS_SCAN_LEN && vision_command_mode == 0x01U)
        {
            vision_reset_dx = (int8_t)frame[2];
            vision_reset_dy = (int8_t)frame[3];
            vision_reset_new = 1;
        }
    }
}

/* 发送 5 字节模式命令 [66][mode][target][CHK][77]，与原工程 vision_cmd() 一致。
   返回 1=HAL 发送成功，0=失败；同时统计成功/失败次数供 ST-LINK 诊断，
   避免"计数在涨但字节没发出去"的误判。 */
volatile uint32_t vis_dbg_tx_ok  = 0;
volatile uint32_t vis_dbg_tx_err = 0;

/* Serialize all camera TX users. PA0 stays high-impedance between packets
   to avoid feeding an unpowered camera through its UART0_RX pin. */
static uint8_t vision_tx_claim(void)
{
    if (!vision_ready_at(HAL_GetTick()) || vision_tx_busy) return 0U;
    vision_tx_busy = 1U;
    return 1U;
}

static uint8_t vision_tx_packet(uint8_t *data, uint16_t size, uint32_t timeout_ms)
{
    if (!vision_ready_at(HAL_GetTick()))
    {
        vision_tx_busy = 0U;
        ++vis_dbg_tx_blocked;
        return 0U;
    }
    GPIO_InitTypeDef pin = {0};
    pin.Pin = GPIO_PIN_0;
    pin.Mode = GPIO_MODE_AF_PP;
    pin.Pull = GPIO_NOPULL;
    pin.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    pin.Alternate = GPIO_AF8_UART4;
    HAL_GPIO_Init(GPIOA, &pin);
    HAL_StatusTypeDef st = HAL_UART_Transmit(&huart4, data, size, timeout_ms);
    pin.Mode = GPIO_MODE_INPUT;
    HAL_GPIO_Init(GPIOA, &pin);
    vision_tx_busy = 0U;
    if (st == HAL_OK)
    {
        vis_dbg_tx_ok++;
        return 1U;
    }
    vis_dbg_tx_err++;
    return 0U;
}

uint8_t BSP_VISION_Transmit(uint8_t *data, uint16_t size, uint32_t timeout_ms)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const uint8_t claimed = vision_tx_claim();
    __set_PRIMASK(primask);
    if (!claimed) { ++vis_dbg_tx_blocked; return 0U; }
    return vision_tx_packet(data, size, timeout_ms);
}

static void vision_flush_command(void)
{
    uint8_t mode, target;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (!vision_ready_at(HAL_GetTick())) vis_dbg_camera_ready = 0U;
    if (!vision_command_pending || !vision_tx_claim())
    {
        __set_PRIMASK(primask);
        return;
    }
    mode = vision_command_mode;
    target = vision_command_target;
    vision_command_pending = 0U;
    __set_PRIMASK(primask);

    uint8_t frame[5] = {VIS_HEAD, mode, target, (uint8_t)(VIS_HEAD + mode + target), VIS_TAIL};
    if (!vision_tx_packet(frame, sizeof(frame), 100U)) vision_command_pending = 1U;
    else if (mode == VIS_STAGE3_OBJECTS || mode == VIS_STAGE3)
    {
        stage3_tx_at = HAL_GetTick();
        stage3_tx_valid = 1U;
    }
    else stage3_tx_valid = 0U;
}

static void vision_send_cmd(uint8_t mode, uint8_t target)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    vision_command_mode = mode;
    vision_command_target = target;
    vision_command_valid = vision_command_pending = 1U;
    if (!vision_ready_at(HAL_GetTick())) ++vis_dbg_tx_blocked;
    __set_PRIMASK(primask);
    vision_flush_command();
}

void BSP_VISION_RequestQR(void)
{
    /* 模式 1 = 二维码（板载相机），对应原工程 identify_QR_code() */
    if (vision_command_mode != 0x01U) vision_task_valid = 0U;
    vision_send_cmd(0x01, 0x00);
    vis_dbg_tx_qr++;
}

void BSP_VISION_RequestRing2(void)
{
    BSP_VISION_RequestRing(2U);
}

static void pnp_begin(uint8_t mode)
{
    if (++pnp_token == 0U) ++pnp_token;
    requested_ring_mode = mode;
    pnp_new = pnp_have_seq = 0U;
    pnp_request_ms = HAL_GetTick();
    vision_send_cmd(mode, pnp_token);
}

static uint8_t pnp_read(vision_pnp_t *out,uint8_t mode)
{
    if (requested_ring_mode != mode || out == NULL) return 0U;
    if (HAL_GetTick() - pnp_request_ms >= 400U)
    {
        pnp_request_ms = HAL_GetTick();
        vision_send_cmd(mode, pnp_token);
    }
    BSP_VISION_Poll();
    if (!pnp_new) return 0U;
    pnp_new = 0U;
    if (!vision_ready_at(HAL_GetTick()) ||
        HAL_GetTick() - pnp_frame.rx_ms > 250U - pnp_frame.age_ms) return 0U;
    *out = pnp_frame;
    return 1U;
}

void BSP_VISION_PnPBegin(uint8_t profile)
{
    pnp_begin(profile==PNP_EMPTY ? VIS_EMPTY : profile==PNP_LOADED ? VIS_LOADED : VIS_PNP);
}
void BSP_VISION_TableBegin(void) { pnp_begin(VIS_TABLE); }
uint8_t BSP_VISION_PnPRead(vision_pnp_t *out)
{
    uint8_t mode=requested_ring_mode;
    return (mode==VIS_EMPTY || mode==VIS_LOADED || mode==VIS_PNP) && pnp_read(out,mode);
}
uint8_t BSP_VISION_TableRead(vision_pnp_t *out) { return pnp_read(out,VIS_TABLE); }

void BSP_VISION_RequestCameraGyro(void)
{
    (void)vision_send_cmd(VIS_CAMERA_GYRO, 0U);
}

void BSP_VISION_RequestRing(uint8_t ring)
{
    if (ring < 1U || ring > 3U) return;
    requested_ring = ring;
    requested_ring_mode = VIS_RING;
    (void)vision_send_cmd(VIS_RING, ring);
}

void BSP_VISION_RequestRingNearest(void)
{
    /* 放料对中：圆环编号不再参与选择，视觉取最靠近爪心标定点的圆心。 */
    requested_ring_mode = VIS_RING_NEAREST;
    (void)vision_send_cmd(VIS_RING_NEAREST, 0x00U);
}

/* 请求 MaixCAM 识别原料区指定颜色物料：[66][02][color][CHK][77]
   原工程 raw_zone_watch(c) 的等价实现：mode=2, target=颜色编号 */
void BSP_VISION_ExpectRawColor(uint8_t color)
{
    raw_expected_color = color <= BSP_VISION_RAW_NEAREST ? color : 0U;
    vision_raw_new = 0U;
    vision_raw_found = 0U;
    vision_raw_aux_prediction = 0U;
    vision_raw_has_uv = 0U;
}

void BSP_VISION_RawWatch(uint8_t color)
{
    vis_dbg_raw_requested_color = color;
    vision_send_cmd(VIS_RAW, color);
}

/* 请求追踪指定颜色，并要求 MaixCAM 回传帧间运动量（13 字节帧） */
void BSP_VISION_RawWatchV(uint8_t color)
{
    vis_dbg_raw_requested_color = color;
    vision_send_cmd(VIS_RAWV, color);
}

static void request_pickup(uint8_t color, uint8_t mode)
{
    if (color < 1U || color > 6U) return;
    if (raw_expected_color != color)
    {
        vision_stage3_new = 0U;
        vis_stage3_partial = vis_stage3_bad = vis_stage3_wrong = 0U;
        stage3_tx_valid = 0U;
    }
    /* The first READY after reconnection already flushes the queued
       command. Do not immediately send a second command in the same tick. */
    if (stage3_tx_valid && HAL_GetTick() - stage3_tx_at < 120U) return;
    raw_expected_color = color;
    vis_stage3_mode = mode;
    vision_send_cmd(mode, color);
}

void BSP_VISION_RequestStage3(uint8_t color)
{
    request_pickup(color, VIS_STAGE3_OBJECTS);
}

void BSP_VISION_RequestStage3Single(uint8_t color)
{
    request_pickup(color, VIS_STAGE3);
}

/* 最近一帧是否带帧间运动量 */
uint8_t BSP_VISION_HasUV(void)
{
    return vision_raw_has_uv;
}

void BSP_VISION_Idle(void)
{
    pnp_new = pnp_have_seq = 0U;
    requested_ring_mode = 0U;
    /* 模式 0 = 空闲，对应原工程 visual_idle()；扫完必须发，否则 MaixCAM 一直扫 */
    vision_send_cmd(0x00, 0x00);
    vis_stage3_mode = 0U;
    BSP_VISION_ExpectRawColor(0U);
    vis_dbg_raw_requested_color = 0U;
    vis_dbg_tx_idle++;
}
