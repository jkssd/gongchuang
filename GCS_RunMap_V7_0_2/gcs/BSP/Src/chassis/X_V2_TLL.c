#include "X_V2_TLL.h"
#include "cmsis_os2.h"
#include <string.h>

/**********************************************************
***	TTL_X_V2 步进闭环驱动库（塔吊电机版，串口三）
***	照 X_V2.c 修改：所有命令发 huart3
**********************************************************/

__IO uint16_t ttl_mmcl_len = 0, ttl_mmcl_buf[TTL_MMCL_LEN] = {0};
volatile uint32_t ttl_rx_diag[8];
volatile uint32_t ttl_confirmed_baud, ttl_query_retries, ttl_query_timeouts;
volatile uint32_t ttl_transfer_retries[4], ttl_transfer_status_ok[4], ttl_transfer_misses[4];
volatile uint32_t ttl_transfer_last_ok_ms[4];
volatile uint16_t ttl_encoder_rx_bytes[4];
volatile uint8_t ttl_encoder_rx_result[4], ttl_encoder_rx_preview[4][8];
volatile uint32_t ttl_dma_success, ttl_dma_restarts;
static uint8_t ttl_status_first[4], ttl_status_reads[4];
static uint32_t ttl_next_tx_ms;
static uint8_t ttl_rx_restart_requested;

#define TTL_RX_DMA_SIZE        4096U
#define TTL_MAX_REPLY          64U
#define TTL_QUERY_GAP_MS       5U
#define TTL_MOTION_GAP_MS     10U
#define TTL_TIMEOUT_GAP_MS    12U
#define TTL_RX_QUIET_MS        2U
#define TTL_RX_QUIET_LIMIT_MS 12U
#define TTL_POSITION_TIMEOUT_MS 20U
#define TTL_STATUS_PROBE_READS 16U
/* At 921600 8N1 it takes over 44 ms to fill this ring. A transaction
   older than 40 ms cannot be trusted after an extended task preemption. */
#define TTL_RX_MAX_AGE_MS     40U
static volatile uint8_t ttl_rx_dma[TTL_RX_DMA_SIZE];

static void ttl_delay(uint32_t ms)
{
    if (osKernelGetState() == osKernelRunning) osDelay(ms);
    else HAL_Delay(ms);
}

/* The USART3 mutex covers the complete exchange and the idle intervals. */
static void ttl_wait_bus(void)
{
    while ((int32_t)(HAL_GetTick() - ttl_next_tx_ms) < 0)
        ttl_delay(1U);
}

static bool ttl_rx_active(void)
{
    return huart3.hdmarx != NULL &&
           huart3.RxState == HAL_UART_STATE_BUSY_RX &&
           (huart3.Instance->CR3 & USART_CR3_DMAR) &&
           (huart3.hdmarx->Instance->CR & DMA_SxCR_EN) &&
           huart3.ErrorCode == HAL_UART_ERROR_NONE;
}

/* Normal replies leave circular DMA running. Only restart on a transport
   failure or explicit recovery request. HAL UART may have asynchronously
   aborted DMA after a framing/overrun error; wait for that abort first. */
static bool ttl_rx_prepare_locked(void)
{
    if (!ttl_rx_restart_requested && ttl_rx_active()) return true;
    DMA_HandleTypeDef *dma = huart3.hdmarx;
    if (dma == NULL) return false;
    ttl_rx_diag[5] |= huart3.ErrorCode;
    if (HAL_UART_AbortReceive(&huart3) != HAL_OK) return false;
    const uint32_t start = HAL_GetTick();
    while (HAL_DMA_GetState(dma) == HAL_DMA_STATE_ABORT && HAL_GetTick() - start < 4U)
        ttl_delay(1U);
    if (HAL_DMA_GetState(dma) == HAL_DMA_STATE_BUSY)
        (void)HAL_DMA_Abort(dma);
    if (HAL_DMA_GetState(dma) != HAL_DMA_STATE_READY)
    {
        if (HAL_DMA_DeInit(dma) != HAL_OK || HAL_DMA_Init(dma) != HAL_OK)
            return false;
    }
    __HAL_UART_CLEAR_OREFLAG(&huart3);
    huart3.ErrorCode = HAL_UART_ERROR_NONE;
    if (HAL_UART_Receive_DMA(&huart3, (uint8_t *)ttl_rx_dma, TTL_RX_DMA_SIZE) != HAL_OK)
        return false;
    __HAL_DMA_DISABLE_IT(dma, DMA_IT_HT);
    ttl_rx_restart_requested = 0U;
    ++ttl_dma_restarts;
    return ttl_rx_active();
}

static uint16_t ttl_rx_head(void)
{
    const uint32_t left = __HAL_DMA_GET_COUNTER(huart3.hdmarx);
    __DMB();
    return (uint16_t)((TTL_RX_DMA_SIZE - left) & (TTL_RX_DMA_SIZE - 1U));
}

/* Drain by advancing the software cursor, never by reading USART_DR while
   DMA owns it. Capture acknowledgements through the idle period and start
   the next addressed query only when the line has been quiet. */
static bool ttl_wait_rx_idle_locked(uint16_t *cursor, uint32_t *marked_at)
{
    if (!ttl_rx_prepare_locked()) return false;
    const uint32_t start = HAL_GetTick();
    uint32_t quiet_since = start;
    uint16_t head = ttl_rx_head();
    while (HAL_GetTick() - start < TTL_RX_QUIET_LIMIT_MS)
    {
        if (!ttl_rx_active())
        {
            if (!ttl_rx_prepare_locked()) return false;
            head = ttl_rx_head();
            quiet_since = HAL_GetTick();
        }
        else
        {
            const uint16_t next = ttl_rx_head();
            const uint32_t now = HAL_GetTick();
            if (next != head)
            {
                head = next;
                quiet_since = now;
            }
            else if (now - quiet_since >= TTL_RX_QUIET_MS)
            {
                *cursor = head;
                *marked_at = now;
                return true;
            }
        }
        ttl_delay(1U);
    }
    return false;
}

static HAL_StatusTypeDef ttl_send_locked(uint8_t *data, uint16_t size, uint32_t timeout)
{
    ttl_wait_bus();
    uint16_t ignored;
    uint32_t ignored_time;
    /* Even if RX is damaged, a stop/disable command must still be sent. */
    (void)ttl_wait_rx_idle_locked(&ignored, &ignored_time);
    const HAL_StatusTypeDef status = HAL_UART_Transmit(&huart3, data, size, timeout);
    ttl_next_tx_ms = HAL_GetTick() + (status == HAL_OK ? TTL_MOTION_GAP_MS : TTL_TIMEOUT_GAP_MS);
    return status;
}

static HAL_StatusTypeDef ttl_send(uint8_t *data, uint16_t size, uint32_t timeout)
{
    if (!MotorUart_Lock(&huart3)) return HAL_BUSY;
    const HAL_StatusTypeDef status = ttl_send_locked(data, size, timeout);
    MotorUart_Unlock(&huart3);
    return status;
}

/* The original project locates the addressed 0x36 reply in a byte stream.
   Match the complete frame, including the checksum byte and signed count. */
static int ttl_reply_offset(const uint8_t *rx, uint8_t n, uint8_t addr,
                            uint8_t fn, uint8_t length)
{
    for (int j = 0; j + length <= n; ++j)
    {
        if (rx[j] == addr && rx[j + 1] == fn && rx[j + length - 1] == 0x6BU &&
            (fn != 0x36U || (length == 8U && rx[j + 2] <= 1U && rx[j + 3] <= 0x7FU)) &&
            (fn != 0x43U || (length == 31U && rx[j + 2] == 31U && rx[j + 3] == 9U)) &&
            (fn != 0x21U || n - j == length))
            return j;
    }
    return -1;
}

static void ttl_record_rx(uint8_t addr, uint8_t fn, ttl_rx_result_t result,
                          uint16_t received, const uint8_t preview[8])
{
    ttl_rx_diag[4] = received;
    ttl_rx_diag[5] |= huart3.ErrorCode;
    ttl_rx_diag[6] += received;
    ttl_rx_diag[7] = ((uint32_t)addr << 8) | fn;
    if (result == TTL_RX_OK)
    {
        ++ttl_rx_diag[3];
        ++ttl_dma_success;
    }
    if (fn == 0x36U && addr >= 1U && addr <= 3U)
    {
        ttl_encoder_rx_bytes[addr] = received;
        for (uint8_t i = 0U; i < 8U; ++i) ttl_encoder_rx_preview[addr][i] = preview[i];
        ttl_encoder_rx_result[addr] = (uint8_t)result;
    }
}

/* One command and its addressed reply. The receive ring stays armed before,
   during and after TX, including when a higher-priority task preempts us. */
static ttl_rx_result_t ttl_exchange_locked(uint8_t addr, uint8_t fn, const uint8_t *cmd,
                                          uint8_t cmd_length, uint8_t *frame, uint8_t length)
{
    if (addr == 0U || !cmd || !cmd_length || !frame || length < 4U || length > TTL_MAX_REPLY)
        return TTL_RX_NONE;

    uint16_t cursor = 0U, received = 0U;
    uint32_t marked_at = 0U;
    uint8_t rx[TTL_MAX_REPLY], preview[8] = {0}, count = 0U;
    ttl_rx_result_t result = TTL_RX_NOT_QUIET;
    int reply = -1;
    ttl_wait_bus();
    if (!ttl_wait_rx_idle_locked(&cursor, &marked_at))
    {
        ++ttl_rx_diag[1];
        if (!ttl_rx_active())
        {
            result = TTL_RX_UART_ERROR;
            goto finished;
        }
        /* The original position/status queries can also run when unrelated
           bytes are arriving. Begin at the latest cursor and match only
           the requested address/function. Action replies still require idle. */
        if (cmd_length != 3U && fn != 0x43U) goto finished;
        marked_at = HAL_GetTick();
        cursor = ttl_rx_head();
    }

    if (HAL_GetTick() - marked_at >= TTL_RX_MAX_AGE_MS)
    {
        result = TTL_RX_OVERRUN;
        goto finished;
    }
    if (HAL_UART_Transmit(&huart3, (uint8_t *)cmd, cmd_length, 10U) != HAL_OK)
    {
        ++ttl_rx_diag[2];
        result = TTL_RX_TX_ERROR;
        goto finished;
    }
    const uint32_t began = HAL_GetTick();
    uint32_t last_byte_at = began;
    const uint32_t timeout = fn == 0x43U ? 28U : TTL_POSITION_TIMEOUT_MS;
    for (;;)
    {
        const uint32_t now = HAL_GetTick();
        if (now - marked_at >= TTL_RX_MAX_AGE_MS)
        {
            result = TTL_RX_OVERRUN;
            break;
        }
        if (!ttl_rx_active())
        {
            result = TTL_RX_UART_ERROR;
            break;
        }
        const uint16_t head = ttl_rx_head();
        if (head != cursor) last_byte_at = now;
        while (cursor != head)
        {
            const uint8_t byte = ttl_rx_dma[cursor];
            cursor = (cursor + 1U) & (TTL_RX_DMA_SIZE - 1U);
            if (received < sizeof(preview)) preview[received] = byte;
            ++received;
            if (count == sizeof(rx))
            {
                memmove(rx, rx + count - length + 1U, length - 1U);
                count = length - 1U;
            }
            rx[count++] = byte;
            if (fn != 0x21U && (reply = ttl_reply_offset(rx, count, addr, fn, length)) >= 0)
                break;
        }
        if (fn == 0x21U && now - last_byte_at >= 1U)
            reply = ttl_reply_offset(rx, count, addr, fn, length);
        if (HAL_GetTick() - marked_at >= TTL_RX_MAX_AGE_MS)
        {
            result = TTL_RX_OVERRUN;
            break;
        }
        if (reply >= 0 && ttl_rx_active())
        {
            memcpy(frame, rx + reply, length);
            result = TTL_RX_OK;
            break;
        }
        if (now - began >= timeout)
        {
            result = received ? TTL_RX_BAD_FRAME : TTL_RX_NO_REPLY;
            break;
        }
        ttl_delay(1U);
    }

finished:
    ttl_record_rx(addr, fn, result, received, preview);
    if (result != TTL_RX_OK) ttl_rx_restart_requested = 1U;
    ttl_next_tx_ms = HAL_GetTick() + (result == TTL_RX_OK ?
        (cmd_length > 3U && fn != 0x43U ? TTL_MOTION_GAP_MS : TTL_QUERY_GAP_MS) : TTL_TIMEOUT_GAP_MS);
    return result;
}

static ttl_rx_result_t ttl_exchange(uint8_t addr, uint8_t fn, const uint8_t *cmd,
                                   uint8_t cmd_length, uint8_t *frame, uint8_t length)
{
    if (!MotorUart_Lock(&huart3))
    {
        ++ttl_rx_diag[0];
        return TTL_RX_NONE;
    }
    /* Action commands must not be repeated on a lost acknowledgement. */
    const ttl_rx_result_t received = ttl_exchange_locked(addr, fn, cmd, cmd_length, frame, length);
    MotorUart_Unlock(&huart3);
    return received;
}

bool TTL_EmmV5_CheckLink(uint8_t first, uint8_t second)
{
    uint8_t frame[4];
    ttl_confirmed_baud = 0U;
    if (huart3.Init.BaudRate != 921600U ||
        !TTL_EmmV5_Query(first, 0x3BU, frame, sizeof(frame)) ||
        !TTL_EmmV5_Query(second, 0x3BU, frame, sizeof(frame)))
        return false;
    ttl_confirmed_baud = 921600U;
    return true;
}

bool TTL_EmmV5_Query(uint8_t addr, uint8_t fn, uint8_t *frame, uint8_t length)
{
    if (addr == 0U || !frame || length < 4U || length > TTL_MAX_REPLY) return false;
    uint8_t query[3] = {addr, fn, 0x6BU};
    if (!MotorUart_Lock(&huart3))
    {
        ++ttl_rx_diag[0];
        return false;
    }
    bool ok = ttl_exchange_locked(addr, fn, query, sizeof(query), frame, length) == TTL_RX_OK;
    if (!ok)
    {
        ++ttl_query_retries;
        ok = ttl_exchange_locked(addr, fn, query, sizeof(query), frame, length) == TTL_RX_OK;
    }
    if (!ok) ++ttl_query_timeouts;
    MotorUart_Unlock(&huart3);
    return ok;
}

static int32_t ttl_signed_position(const uint8_t *field)
{
    const uint32_t magnitude = ((uint32_t)field[1] << 24) | ((uint32_t)field[2] << 16) |
                               ((uint32_t)field[3] << 8) | field[4];
    if (field[0] > 1U || magnitude > INT32_MAX) return -999999;
    return field[0] ? -(int32_t)magnitude : (int32_t)magnitude;
}

int32_t TTL_EmmV5_QueryPosition(uint8_t addr)
{
    if (addr >= 1U && addr <= 3U)
    {
        uint8_t from_status;
        return TTL_read_transfer_pos(addr, &from_status);
    }
    uint8_t frame[8];
    return TTL_EmmV5_Query(addr, 0x36U, frame, sizeof(frame)) ?
           ttl_signed_position(frame + 2U) : -999999;
}

/* Emm V5 Rev 1.3, 31 bytes / 9 fields only. Bytes 10..14 are the
   setpoint, not the encoder. Reject other layouts, faults and homing.
   The arrival bit may be clear while a healthy drive is moving. */
static int32_t ttl_status_position(uint8_t addr, const uint8_t *frame)
{
    if (frame[0] != addr || frame[1] != 0x43U || frame[2] != 31U ||
        frame[3] != 9U || frame[30] != 0x6BU || frame[10] > 1U ||
        frame[15] > 1U || frame[23] > 1U || (frame[28] & 0x0DU) != 0x01U ||
        (frame[29] & 0x0DU) != 0x01U) return -999999;
    return ttl_signed_position(frame + 18U);
}

static int32_t ttl_read_direct_position(uint8_t addr, uint8_t attempts)
{
    uint8_t frame[8];
    const uint8_t query[] = {addr, 0x36U, 0x6BU};
    for (uint8_t attempt = 0U; attempt < attempts; ++attempt)
    {
        if (attempt)
        {
            ++ttl_transfer_retries[addr];
            ++ttl_query_retries;
        }
        if (ttl_exchange_locked(addr, 0x36U, query, sizeof(query), frame, sizeof(frame)) == TTL_RX_OK)
        {
            const int32_t pos = ttl_signed_position(frame + 2U);
            if (pos != -999999) return pos;
        }
    }
    return -999999;
}

static int32_t ttl_read_status_position(uint8_t addr)
{
    uint8_t frame[31];
    const uint8_t query[] = {addr, 0x43U, 0x7AU, 0x6BU};
    if (ttl_exchange_locked(addr, 0x43U, query, sizeof(query), frame, sizeof(frame)) != TTL_RX_OK)
        return -999999;
    return ttl_status_position(addr, frame);
}

/* Every caller receives a new, addressed measurement. A drive that answers
   through 0x43 must not pay for two failed 0x36 requests on every sample.
   Periodically probe 0x36 again so the normal command can recover. */
int32_t TTL_read_transfer_pos(uint8_t addr, uint8_t *from_status)
{
    if (!from_status) return -999999;
    *from_status = 0U;
    if (addr < 1U || addr > 3U) return -999999;
    if (!MotorUart_Lock(&huart3))
    {
        ++ttl_rx_diag[0];
        ++ttl_transfer_misses[addr];
        return -999999;
    }

    const bool status_first = ttl_status_first[addr] &&
                              ttl_status_reads[addr] < TTL_STATUS_PROBE_READS;
    const bool probing_direct = ttl_status_first[addr] && !status_first;
    int32_t pos = -999999;
    if (status_first)
    {
        pos = ttl_read_status_position(addr);
        if (pos != -999999) *from_status = 1U;
    }
    if (pos == -999999)
    {
        ttl_status_reads[addr] = 0U;
        /* A periodic probe is limited to one attempt so it cannot disrupt
           otherwise continuous encoder feedback from the working command. */
        pos = ttl_read_direct_position(addr, probing_direct ? 1U : 2U);
        if (pos == -999999 && !status_first)
        {
            pos = ttl_read_status_position(addr);
            if (pos != -999999) *from_status = 1U;
            else if (probing_direct) pos = ttl_read_direct_position(addr, 1U);
        }
    }
    if (pos == -999999)
    {
        ++ttl_query_timeouts;
        ++ttl_transfer_misses[addr];
    }
    else
    {
        ttl_status_first[addr] = *from_status;
        if (*from_status)
        {
            ++ttl_status_reads[addr];
            ++ttl_transfer_status_ok[addr];
        }
        ttl_transfer_last_ok_ms[addr] = HAL_GetTick();
    }
    MotorUart_Unlock(&huart3);
    return pos;
}

bool TTL_EmmV5_DriveHealthy(uint8_t addr)
{
    uint8_t frame[4];
    if (TTL_EmmV5_Query(addr, 0x3AU, frame, sizeof(frame)))
        return (frame[2] & 0x0DU) == 0x01U;

    /* A missing short status reply can have the same cause as missing
       0x36 feedback. Require a new, healthy system-status frame for recovery. */
    if (addr < 1U || addr > 3U || !MotorUart_Lock(&huart3)) return false;
    const bool healthy = ttl_read_status_position(addr) != -999999;
    MotorUart_Unlock(&huart3);
    return healthy;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              读取塔吊电机的三组 PID 参数
//  @return            true=读取成功，false=读取失败
//  @param             addr 电机地址
//  @param             pid 按 kp、ki、kd 顺序存放的输出数组
//  @Sample usage:     TTL_EmmV5_ReadPID(addr, pid);
//------------------------------------------------------------------------------------------------------------------
bool TTL_EmmV5_ReadPID(uint8_t addr, uint32_t pid[3])
{
    uint8_t frame[15];
    if (pid == NULL || TTL_EmmV5_Query(addr, 0x21, frame, sizeof(frame)) == 0)
    {
      return false;
    }
    // 从第 2 个下标开始，每个 PID 参数占四字节，高字节在前。
    for (int i = 0; i < 3; ++i)
    {
        const uint8_t *value = &frame[2 + 4 * i];
        pid[i] = ((uint32_t)value[0] << 24) | ((uint32_t)value[1] << 16) |
                 ((uint32_t)value[2] << 8) | value[3];
    }
    return true;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              向塔吊电机写入 PID 并读回核对
//  @return            true=核对成功，false=写入或核对失败
//  @param             addr 电机地址
//  @param             pid 按 kp、ki、kd 顺序输入的 PID 数组
//  @param             save 是否写入 Flash
//  @Sample usage:     ttl_write_pid(addr, pid, save);
//------------------------------------------------------------------------------------------------------------------
static bool ttl_write_pid(uint8_t addr, const uint32_t pid[3], bool save)
{
    uint8_t cmd[17] = {addr, 0x4A, 0xC3, save ? 1U : 0U};
    /* RX remains busy with circular DMA even when the bus is idle. The
       transmit transaction below acquires the mutex before accessing UART. */
    if (addr == 0 || pid == NULL)
    {
      return false;
    }
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 4; ++j)
            cmd[4 + 4 * i + j] = (uint8_t)(pid[i] >> (24 - 8 * j));
    cmd[16] = 0x6B;
    if (ttl_send(cmd, sizeof(cmd), 20) != HAL_OK)
    {
      return false;
    }
    HAL_Delay(save ? 100U : 20U);
    uint32_t actual[3];
    if (TTL_EmmV5_ReadPID(addr, actual) == 0)
    {
      return false;
    }
    return actual[0] == pid[0] && actual[1] == pid[1] && actual[2] == pid[2];
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              临时写入塔吊电机的 PID 并核对
//  @return            true=核对成功，false=失败
//  @param             addr 电机地址
//  @param             pid 按 kp、ki、kd 顺序输入的 PID 数组
//  @Sample usage:     TTL_EmmV5_WritePID_RAM(addr, pid);
//------------------------------------------------------------------------------------------------------------------
bool TTL_EmmV5_WritePID_RAM(uint8_t addr, const uint32_t pid[3])
{
    return ttl_write_pid(addr, pid, false);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              保存塔吊电机的 PID 到 Flash 并核对
//  @return            true=核对成功，false=失败
//  @param             addr 电机地址
//  @param             pid 按 kp、ki、kd 顺序输入的 PID 数组
//  @Sample usage:     TTL_EmmV5_WritePID_Flash(addr, pid);
//------------------------------------------------------------------------------------------------------------------
bool TTL_EmmV5_WritePID_Flash(uint8_t addr, const uint32_t pid[3])
{
    return ttl_write_pid(addr, pid, true);
}


//-------------------------------------------------------------------------------------------------------------------
//  @brief              查询塔吊电机反馈的编码器当前位置
//  @return            带符号的编码器位置，无有效回复返回 -999999
//  @param             addr 电机地址
//  @Sample usage:     TTL_read_pos(addr);
//------------------------------------------------------------------------------------------------------------------
int32_t TTL_read_pos(uint8_t addr)
{
  return TTL_EmmV5_QueryPosition(addr);
}

//-------------------------------------------------------------------------------------------------------------------
//  读塔吊电机到位标志(0x3A)：1=到位，0=运动中，-1=无有效回复。

//-------------------------------------------------------------------------------------------------------------------
//  @brief              查询塔吊电机到位标志
//  @return            1=到位，0=未到位，-1=无有效回复
//  @param             addr 电机地址
//  @Sample usage:     TTL_read_arrived(addr);
//------------------------------------------------------------------------------------------------------------------
int8_t TTL_read_arrived(uint8_t addr)
{
  uint8_t frame[4];
  if (!TTL_EmmV5_Query(addr, 0x3AU, frame, sizeof(frame))) return -1;
  return (frame[2] & 0x02U) != 0U;
}


/**********************************************************
*** 基础控制命令
**********************************************************/
/**
  * @brief    设置单圈角度为零位置
  * @param    addr  电机地址
  * @param    save_cfg   是否存储标志（false为不存储，true为存储）
  * @retval   地址 + 命令 + 运行状态 + 校验字节
  */
void TTL_Emm_V5_Origin_Set_O(uint8_t addr, bool save_cfg)
{
  uint8_t cmd[16] = {0};

  // 装载命令
  cmd[0] =  addr;                       // 地址
  cmd[1] =  0x93;                       // 命令
  cmd[2] =  0x88;                       // 控制
  cmd[3] =  save_cfg;                        // 是否存储标志（false为不存储，true为存储）
  cmd[4] =  0x6B;                       // 校验字节

  // 发送命令
  ttl_send((uint8_t *)cmd, 5, 10);
}

/**
  * @brief    位置模式
  * @param    addr 电机地址
  * @param    dir  方向         （0为CW，其他值为CCW
  * @param    vel  速度(RPM)    （范围0 - 5000RPM
  * @param    acc  加速度       （范围0 - 255，注意：0为直接启动
  * @param    clk  脉冲数       （范围0- (2^32 - 1)个
  * @param    abs_pos  绝对/相对标志（false为相对运动，true为绝对运动）※注意：与官方协议一致，0=相对 1=绝对
 * @param    sync  多机同步标志 （false为不启用，true为启用
 * @retval   地址 + 命令 + 运行状态 + 校验字节
  */
volatile uint8_t ttl_pos_tx_status = 0xFFU;

static void ttl_position_frame(uint8_t cmd[13], uint8_t addr, uint8_t dir,
                               uint16_t vel, uint8_t acc, uint32_t clk,
                               bool abs_pos, bool sync)
{
    cmd[0] = addr;
    cmd[1] = 0xFDU;
    cmd[2] = dir;
    cmd[3] = (uint8_t)(vel >> 8);
    cmd[4] = (uint8_t)vel;
    cmd[5] = acc;
    cmd[6] = (uint8_t)(clk >> 24);
    cmd[7] = (uint8_t)(clk >> 16);
    cmd[8] = (uint8_t)(clk >> 8);
    cmd[9] = (uint8_t)clk;
    cmd[10] = abs_pos;
    cmd[11] = sync;
    cmd[12] = 0x6BU;
}

void TTL_Emm_V5_Pos_Control(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, uint32_t clk, bool abs_pos, bool sync)
{
    uint8_t cmd[13];
    ttl_position_frame(cmd, addr, dir, vel, acc, clk, abs_pos, sync);
    ttl_pos_tx_status = (uint8_t)ttl_send(cmd, sizeof(cmd), 20U);
}

bool TTL_Emm_V5_Stage_Absolute(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, uint32_t clk)
{
    uint8_t cmd[13] = {
        addr, 0xFD, dir, (uint8_t)(vel >> 8), (uint8_t)vel, acc,
        (uint8_t)(clk >> 24), (uint8_t)(clk >> 16), (uint8_t)(clk >> 8), (uint8_t)clk,
        1U, 1U, 0x6B
    };
    uint8_t reply[4];
    return ttl_exchange(addr, 0xFDU, cmd, sizeof(cmd), reply, sizeof(reply)) == TTL_RX_OK &&
           reply[2] == 0x02U;
}

/**
  * @brief    位置模式 - 追加到多机缓存区（配合广播命令一起发）
  * @param    addr 电机地址
  * @param    dir  方向         （0为CW，其他值为CCW
  * @param    vel  速度(RPM)    （范围0 - 5000RPM
  * @param    acc  加速度       （范围0 - 255，注意：0为直接启动
  * @param    clk  脉冲数       （范围0- (2^32 - 1)个
  * @param    abs_pos  绝对/相对标志（false为相对运动，true为绝对运动）
 * @param    sync  多机同步标志 （false为不启用，true为启用
  */
void TTL_Emm_V5_MMCL_Pos_Control(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, uint32_t clk, bool abs_pos, bool sync)
{
    if (ttl_mmcl_len > TTL_MMCL_LEN - 13U)
    {
        ttl_mmcl_len = TTL_MMCL_LEN + 1U;
        return;
    }
    uint8_t cmd[13];
    ttl_position_frame(cmd, addr, dir, vel, acc, clk, abs_pos, sync);
    for (uint8_t i = 0U; i < sizeof(cmd); ++i) ttl_mmcl_buf[ttl_mmcl_len++] = cmd[i];
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              只发送塔吊电机回零指令
//  @return            true=发送成功，false=未发送成功
//  @param             addr 电机地址
//  @param             o_mode 回零模式
//  @param             sync 是否等待多机同步触发
//  @Sample usage:     TTL_Emm_V5_Origin_Trigger(addr, o_mode, sync);
//------------------------------------------------------------------------------------------------------------------
bool TTL_Emm_V5_Origin_Trigger(uint8_t addr, uint8_t o_mode, bool sync)
{
  uint8_t cmd[5] = {addr, 0x9A, o_mode, sync ? 1U : 0U, 0x6B};
  if (o_mode > 3U)
  {
    return false;
  }
  return ttl_send(cmd, sizeof(cmd), 20) == HAL_OK;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              触发塔吊电机回零并检查驱动器的接受回复
//  @return            true=驱动器回复接受，false=未确认接受
//  @param             addr 电机地址
//  @param             o_mode 回零模式
//  @param             sync 是否等待多机同步触发
//  @Sample usage:     TTL_Emm_V5_Origin_Trigger_Return(addr, o_mode, sync);
//------------------------------------------------------------------------------------------------------------------
bool TTL_Emm_V5_Origin_Trigger_Return(uint8_t addr, uint8_t o_mode, bool sync)
{
  return TTL_Emm_V5_Origin_Acknowledged(TTL_Emm_V5_Origin_Trigger_Status(addr, o_mode, sync));
}

int16_t TTL_Emm_V5_Origin_Trigger_Status(uint8_t addr, uint8_t o_mode, bool sync)
{
  uint8_t cmd[5] = {addr, 0x9A, o_mode, sync ? 1U : 0U, 0x6B};
  uint8_t reply[4];
  if (o_mode > 3U)
  {
    return TTL_HOME_BAD_MODE;
  }
  const ttl_rx_result_t result = ttl_exchange(addr, 0x9A, cmd, sizeof(cmd), reply, sizeof(reply));
  if (result == TTL_RX_OK) return reply[2];
  return result == TTL_RX_NO_REPLY ? TTL_HOME_NO_REPLY : TTL_HOME_IO_ERROR;
}

/**
  * @brief    强制中断并退出触发运行
  * @param    addr  电机地址
  * @retval   地址 + 命令 + 运行状态 + 校验字节
  */
void TTL_Emm_V5_Origin_Interrupt(uint8_t addr)
{
  uint8_t cmd[16] = {0};

  // 装载命令
  cmd[0] =  addr;                       // 地址
  cmd[1] =  0x9C;                       // 命令
  cmd[2] =  0x48;                       // 控制
  cmd[3] =  0x6B;                       // 校验字节

  // 发送命令
  ttl_send((uint8_t *)cmd, 4, 10);
}


/**
  * @brief    速度模式
  * @param    addr 电机地址
  * @param    dir  方向         （0为CW，其他值为CCW
  * @param    vel  速度         （范围0 - 5000RPM
  * @param    acc  加速度       （范围0 - 255，注意：0为直接启动
  * @param    sync  多机同步标志 （false为不启用，true为启用
  * @retval   地址 + 命令 + 运行状态 + 校验字节
  */
int16_t TTL_Emm_V5_Velocity_Status(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc)
{
    uint8_t cmd[8] = {addr, 0xF6, dir, (uint8_t)(vel >> 8), (uint8_t)vel, acc, 0, 0x6B};
    uint8_t reply[4];
    return ttl_exchange(addr, 0xF6U, cmd, sizeof(cmd), reply, sizeof(reply)) == TTL_RX_OK ? reply[2] : -1;
}

uint8_t TTL_Emm_V5_Vel_Control(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, bool sync)
{
  uint8_t cmd[16] = {0};

  // 装载命令
  cmd[0] =  addr;                       // 地址
  cmd[1] =  0xF6;                       // 命令
  cmd[2] =  dir;                        // 方向
  cmd[3] =  (uint8_t)(vel >> 8);        // 速度(RPM)高8位字节
  cmd[4] =  (uint8_t)(vel >> 0);        // 速度(RPM)低8位字节
  cmd[5] =  acc;                        // 加速度，注意：0为直接启动
  cmd[6] =  sync;                        // 多机同步运动标志
  cmd[7] =  0x6B;                       // 校验字节

  // 发送命令(塔吊电机在串口三)
    return (uint8_t)ttl_send((uint8_t *)cmd, 8, 15);
}


/**
  * @brief    立即停止
  * @param    addr  电机地址
  * @param    sync   多机同步标志（false为不启用，true为启用
  * @retval   地址 + 命令 + 运行状态 + 校验字节
  */
void TTL_Emm_V5_Stop_Now(uint8_t addr, bool sync)
{
  uint8_t cmd[16] = {0};

  // 装载命令
  cmd[0] =  addr;                       // 地址
  cmd[1] =  0xFE;                       // 命令
  cmd[2] =  0x98;                       // 控制
  cmd[3] =  sync;                        // 多机同步运动标志
  cmd[4] =  0x6B;                       // 校验字节

  // 发送命令
  ttl_send((uint8_t *)cmd, 5, 10);
}

/**
  * @brief    使能控制
  * @param    addr  电机地址
  * @param    state 使能状态     （true为使能电机，false为关闭电机
  * @param    sync   多机同步标志 （false为不启用，true为启用
  * @retval   地址 + 命令 + 运行状态 + 校验字节
  */
void TTL_Emm_V5_En_Control(uint8_t addr, bool state, bool sync)
{
  uint8_t cmd[16] = {0};

  // 装载命令
  cmd[0] =  addr;                       // 地址
  cmd[1] =  0xF3;                       // 命令
  cmd[2] =  0xAB;                       // 控制
  cmd[3] =  (uint8_t)state;             // 使能状态
  cmd[4] =  sync;                        // 多机同步运动标志
  cmd[5] =  0x6B;                       // 校验字节

  // 发送命令
  ttl_send((uint8_t *)cmd, 6, 10);
}

/**
  * @brief    多机同步运动
  * @param    addr  电机地址（填0为广播全部电机
  * @retval   地址 + 命令 + 运行状态 + 校验字节
  */
uint8_t TTL_Emm_V5_Synchronous_motion(uint8_t addr)
{
  uint8_t cmd[16] = {0};

  // 装载命令
  cmd[0] =  addr;                       // 地址
  cmd[1] =  0xFF;                       // 命令
  cmd[2] =  0x66;                       // 控制
  cmd[3] =  0x6B;                       // 校验字节

  // 发送命令
  return (uint8_t)ttl_send((uint8_t *)cmd, 4, 10);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              下发以角度为目标的位置指令
//  @return            /
//  @param             addr 电机地址
//  @param             dir 方向位
//  @param             vel 驱动器速度（RPM）
//  @param             acc 驱动器加速度档位
//  @param             angle_deg 目标角度（°）
//  @param             abs_pos 位置模式，0为相对位置，1为绝对位置
//  @param             sync 是否等待多机同步触发
//  @Sample usage:     TTL_Emm_V5_Pos_Control_Angle(addr, dir, vel, acc, angle_deg, abs_pos, sync);
//------------------------------------------------------------------------------------------------------------------
void TTL_Emm_V5_Pos_Control_Angle(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc,
                                  float angle_deg, bool abs_pos, bool sync)
{
  // 16细分一圈3200脉冲，角度换算成脉冲数
  uint32_t pulses = (uint32_t)(angle_deg * (3200.0f / 360.0f) + 0.5f);
  TTL_Emm_V5_Pos_Control(addr, dir, vel, acc, pulses, abs_pos, sync);
}

/**********************************************************
*** 多机命令（0xAA 封装，按地址逐帧发送）
**********************************************************/

/**
  * @brief    逐轴发送 0xAA 多机包，保持省赛工程对3号轴的兼容性
  * @param    addr  广播地址(0=所有电机)
  */
volatile uint8_t ttl_mmcl_tx_status = 0xFFU;
volatile uint8_t ttl_mmcl_failed_axis;

static uint8_t ttl_mmcl_child_length(const uint8_t *child, uint16_t remaining)
{
    if (remaining < 2U || child[0] == 0U) return 0U;
    const uint8_t length = child[1] == 0xFDU ? 13U : child[1] == 0xF3U ? 6U : 0U;
    if (!length || remaining < length || child[length - 1U] != 0x6BU) return 0U;
    return length;
}

static HAL_StatusTypeDef ttl_send_mmcl_batch(uint8_t addr, const uint8_t *batch, uint16_t length)
{
    /* The provincial implementation specifically records that a naked 0xFD
       does not move axis 3. Preserve its broadcast 0xAA envelope, with only
       one addressed child per envelope to avoid simultaneous replies. */
    ttl_mmcl_failed_axis = 0U;
    if (!length) return HAL_ERROR;
    for (uint16_t offset = 0U; offset < length; )
    {
        const uint8_t child = ttl_mmcl_child_length(batch + offset, length - offset);
        if (!child) return HAL_ERROR;
        offset += child;
    }
    if (!MotorUart_Lock(&huart3)) return HAL_BUSY;
    HAL_StatusTypeDef status = HAL_OK;
    for (uint16_t offset = 0U; offset < length; )
    {
        const uint8_t child = ttl_mmcl_child_length(batch + offset, length - offset);
        uint8_t packet[18] = {addr, 0xAAU, 0U, (uint8_t)(child + 5U)};
        memcpy(packet + 4U, batch + offset, child);
        packet[child + 4U] = 0x6BU;
        status = ttl_send_locked(packet, child + 5U, 20U);
        if (status != HAL_OK)
        {
            ttl_mmcl_failed_axis = batch[offset];
            break;
        }
        offset += child;
    }
    MotorUart_Unlock(&huart3);
    return status;
}

void TTL_Emm_V5_Multi_Motor_Cmd(uint8_t addr)
{
    uint8_t batch[TTL_MMCL_LEN];
    const uint16_t length = ttl_mmcl_len;
    if (!length || length > sizeof(batch))
    {
        ttl_mmcl_len = 0U;
        ttl_mmcl_tx_status = HAL_ERROR;
        return;
    }
    for (uint16_t i = 0U; i < length; ++i) batch[i] = (uint8_t)ttl_mmcl_buf[i];
    ttl_mmcl_len = 0U;
    ttl_mmcl_tx_status = (uint8_t)ttl_send_mmcl_batch(addr, batch, length);
}

bool TTL_EmmV5_SendPositionBatch(const ttl_position_command_t *commands, uint8_t count)
{
    uint8_t batch[3U * 13U];
    ttl_mmcl_tx_status = HAL_ERROR;
    if (!commands || !count || count > 3U) return false;
    for (uint8_t i = 0U; i < count; ++i)
    {
        const ttl_position_command_t *cmd = &commands[i];
        const float pulses = cmd->angle_deg * (3200.0f / 360.0f) + 0.5f;
        if (!(cmd->angle_deg >= 0.0f && pulses < 4294967296.0f)) return false;
        ttl_position_frame(batch + 13U * i, cmd->addr, cmd->dir, cmd->rpm,
                           cmd->acceleration, (uint32_t)pulses, cmd->absolute, false);
    }
    const HAL_StatusTypeDef status = ttl_send_mmcl_batch(0U, batch, 13U * count);
    ttl_mmcl_tx_status = (uint8_t)status;
    return status == HAL_OK;
}

/**
  * @brief    使能控制 - 追加到多机缓存
  */
void TTL_Emm_V5_MMCL_En_Control(uint8_t addr, bool state, bool sync)
{
    if (ttl_mmcl_len > TTL_MMCL_LEN - 6U)
    {
        ttl_mmcl_len = TTL_MMCL_LEN + 1U;
        return;
    }
    uint8_t cmd[6] = {0};
    cmd[0] = addr;
    cmd[1] = 0xF3;
    cmd[2] = 0xAB;
    cmd[3] = (uint8_t)state;
    cmd[4] = sync;
    cmd[5] = 0x6B;
    for (uint8_t i = 0; i < 6; i++) { ttl_mmcl_buf[ttl_mmcl_len] = cmd[i]; ++ttl_mmcl_len; }
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              缓存以角度为目标的位置指令
//  @return            /
//  @param             addr 电机地址
//  @param             dir 方向位
//  @param             vel 驱动器速度（RPM）
//  @param             acc 驱动器加速度档位
//  @param             angle_deg 目标角度（°）
//  @param             abs_pos 位置模式，0为相对位置，1为绝对位置
//  @param             sync 是否等待多机同步触发
//  @Sample usage:     TTL_Emm_V5_MMCL_Pos_Control_Angle(addr, dir, vel, acc, angle_deg, abs_pos, sync);
//------------------------------------------------------------------------------------------------------------------
void TTL_Emm_V5_MMCL_Pos_Control_Angle(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc,
                                        float angle_deg, bool abs_pos, bool sync)
{
    uint32_t pulses = (uint32_t)(angle_deg * (3200.0f / 360.0f) + 0.5f);
    TTL_Emm_V5_MMCL_Pos_Control(addr, dir, vel, acc, pulses, abs_pos, sync);
}
