#include "X_V2_TLL.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

/**********************************************************
***	TTL_X_V2 步进闭环驱动库（塔吊电机版，串口三）
***	照 X_V2.c 修改：所有命令发 huart3
**********************************************************/

__IO uint16_t ttl_mmcl_len = 0, ttl_mmcl_buf[TTL_MMCL_LEN] = {0};
volatile uint32_t ttl_rx_diag[8];
static uint8_t ttl_rx_dma[64];
volatile uint32_t ttl_confirmed_baud;
volatile uint32_t ttl_query_retries, ttl_query_timeouts;
volatile uint32_t ttl_poll_success, ttl_poll_frame_errors, ttl_dma_success;
static uint32_t ttl_next_tx_ms;
#define TTL_QUERY_GAP_MS  5U
#define TTL_MOTION_GAP_MS  6U

/* Hold the bus mutex across the quiet interval as well as the transaction. */
static void ttl_wait_bus(void)
{
    while ((int32_t)(HAL_GetTick() - ttl_next_tx_ms) < 0)
    {
        if (osKernelGetState() == osKernelRunning) osDelay(1U);
        else HAL_Delay(1U);
    }
}

static void ttl_drain_rx(void)
{
    if (huart3.RxState != HAL_UART_STATE_READY)
        (void)HAL_UART_AbortReceive(&huart3);
    __HAL_UART_DISABLE_IT(&huart3, UART_IT_RXNE);
    __HAL_UART_DISABLE_IT(&huart3, UART_IT_PE);
    __HAL_UART_DISABLE_IT(&huart3, UART_IT_ERR);
    __HAL_UART_CLEAR_OREFLAG(&huart3);
    /* Drain residual acknowledgement bytes before arming a new query. */
    for (uint8_t i = 0U; i < 64U && __HAL_UART_GET_FLAG(&huart3, UART_FLAG_RXNE); ++i)
        (void)huart3.Instance->DR;
}

static HAL_StatusTypeDef ttl_send(uint8_t *data, uint16_t size, uint32_t timeout)
{
    if (!MotorUart_Lock(&huart3)) return HAL_BUSY;
    ttl_wait_bus();
    ttl_drain_rx();
    HAL_StatusTypeDef status = HAL_UART_Transmit(&huart3, data, size, timeout);
    /* Multi-address motion can return several acknowledgements. */
    ttl_next_tx_ms = HAL_GetTick() + TTL_MOTION_GAP_MS;
    MotorUart_Unlock(&huart3);
    return status;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              在接收数据中定位与地址、功能码和帧长匹配的回复
//  @return            帧起始偏移，未匹配返回 -1
//  @param             rx 接收到的驱动器字节
//  @param             n 数据字节数
//  @param             addr 电机地址
//  @param             fn 驱动器功能码
//  @param             length 数据长度（字节）
//  @Sample usage:     ttl_reply_offset(rx, n, addr, fn, length);
//------------------------------------------------------------------------------------------------------------------
static int ttl_reply_offset(const uint8_t *rx, uint8_t n, uint8_t addr,
                            uint8_t fn, uint8_t length)
{
    for (int j = 0; j + length <= n; ++j)
        if (rx[j] == addr && rx[j + 1] == fn && rx[j + length - 1] == 0x6B &&
            (fn != 0x36U || rx[j + 2] <= 1U) &&
            (fn != 0x21 || n - j == length))
        {
          return j;
        }
    return -1;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              在塔吊串口完成一次带回复的命令交换
//  @return            true=收到匹配回复，false=交换失败
//  @param             addr 电机地址
//  @param             fn 驱动器功能码
//  @param             cmd 要发送的命令
//  @param             cmd_length 命令长度（字节）
//  @param             frame 输出回复帧的缓冲区
//  @param             length 数据长度（字节）
//  @Sample usage:     ttl_exchange(addr, fn, cmd, cmd_length, frame, length);
//------------------------------------------------------------------------------------------------------------------
static bool ttl_exchange_locked(uint8_t addr, uint8_t fn, const uint8_t *cmd,
                         uint8_t cmd_length, uint8_t *frame, uint8_t length)
{
    uint8_t *rx = ttl_rx_dma;
    const uint8_t capacity = sizeof(ttl_rx_dma);
    if (addr == 0 || cmd == NULL || cmd_length == 0 || frame == NULL || length < 4 || length > capacity ||
        huart3.gState != HAL_UART_STATE_READY || huart3.hdmarx == NULL)
    {
      return false;
    }
    ttl_wait_bus();
    ttl_drain_rx();
    /* Arm RX before transmitting. DMA captures the complete reply even if
       a higher-priority FreeRTOS task preempts the caller at 921600 baud. */
    if (HAL_UART_Receive_DMA(&huart3, rx, capacity) != HAL_OK)
    {
        ++ttl_rx_diag[1];
        return false;
    }
    if (HAL_UART_Transmit(&huart3, (uint8_t *)cmd, cmd_length, 10) != HAL_OK)
    {
        ++ttl_rx_diag[2];
        (void)HAL_UART_AbortReceive(&huart3);
        ttl_next_tx_ms = HAL_GetTick() + TTL_MOTION_GAP_MS;
        return false;
    }
    uint32_t start = HAL_GetTick();
    int reply = -1;
    uint8_t previous_size = 0U;
    const uint32_t timeout = (fn == 0x36U || fn == 0x3AU || fn == 0x3BU) ? 20U : 28U;
    while (HAL_GetTick() - start < timeout)
    {
        uint8_t n = (uint8_t)(capacity - __HAL_DMA_GET_COUNTER(huart3.hdmarx));
        if (fn != 0x21U || n == previous_size)
            reply = ttl_reply_offset(rx, n, addr, fn, length);
        if (reply >= 0 || n == capacity ||
            (huart3.ErrorCode != HAL_UART_ERROR_NONE && huart3.RxState != HAL_UART_STATE_BUSY_RX))
            break;
        previous_size = n;
        if (osKernelGetState() == osKernelRunning) osDelay(1U);
        else HAL_Delay(1U);
    }
    ttl_rx_diag[4] = capacity - __HAL_DMA_GET_COUNTER(huart3.hdmarx);
    ttl_rx_diag[5] |= huart3.ErrorCode;
    ttl_rx_diag[6] += ttl_rx_diag[4];
    ttl_rx_diag[7] = (addr << 8) | fn;
    (void)HAL_UART_AbortReceive(&huart3);
    ttl_next_tx_ms = HAL_GetTick() + TTL_QUERY_GAP_MS;
    if (reply >= 0)
    {
        memcpy(frame, rx + reply, length);
        ++ttl_rx_diag[3];
        ++ttl_dma_success;
        return true;
    }
    return false;
}

/* The provincial project reads each addressed reply directly. Keep only
   this short exchange in one task, with hardware interrupts still active.
   Unlike HAL DMA reception, a framing error on one byte does not terminate
   the whole receive window. */
static bool ttl_poll_exchange_locked(uint8_t addr, uint8_t fn, const uint8_t *cmd,
                                  uint8_t cmd_length, uint8_t *frame, uint8_t length)
{
    if (addr == 0U || !cmd || !frame || cmd_length == 0U ||
        length < 4U || length > 32U || huart3.gState != HAL_UART_STATE_READY)
        return false;
    ttl_wait_bus();
    ttl_drain_rx();
    uint8_t rx[32], count = 0U;
    uint32_t errors = 0U, received_bytes = 0U;
    int reply = -1;
    const uint8_t running = osKernelGetState() == osKernelRunning;
    if (running) vTaskSuspendAll();
    if (HAL_UART_Transmit(&huart3, (uint8_t *)cmd, cmd_length, 10U) == HAL_OK)
    {
        const uint32_t start = HAL_GetTick();
        const uint32_t timeout = cmd_length == 3U ? 10U : 20U;
        while (HAL_GetTick() - start < timeout)
        {
            const uint32_t sr = huart3.Instance->SR;
            const uint32_t bad = sr & (USART_SR_FE | USART_SR_NE | USART_SR_ORE | USART_SR_PE);
            if (!bad && !(sr & USART_SR_RXNE)) continue;
            const uint8_t byte = (uint8_t)huart3.Instance->DR;
            if (bad)
            {
                ++ttl_poll_frame_errors;
                if (bad & USART_SR_FE) errors |= HAL_UART_ERROR_FE;
                if (bad & USART_SR_NE) errors |= HAL_UART_ERROR_NE;
                if (bad & USART_SR_ORE) errors |= HAL_UART_ERROR_ORE;
                if (bad & USART_SR_PE) errors |= HAL_UART_ERROR_PE;
                count = 0U;
                continue;
            }
            ++received_bytes;
            if (count == sizeof(rx))
            {
                memmove(rx, rx + count - length + 1U, length - 1U);
                count = length - 1U;
            }
            rx[count++] = byte;
            reply = ttl_reply_offset(rx, count, addr, fn, length);
            if (reply >= 0) break;
        }
    }
    else ++ttl_rx_diag[2];
    ttl_next_tx_ms = HAL_GetTick() + TTL_QUERY_GAP_MS;
    if (running) (void)xTaskResumeAll();
    ttl_rx_diag[4] = received_bytes;
    ttl_rx_diag[5] |= errors;
    ttl_rx_diag[6] += received_bytes;
    ttl_rx_diag[7] = (addr << 8) | fn;
    if (reply < 0) return false;
    memcpy(frame, rx + reply, length);
    ++ttl_rx_diag[3];
    ++ttl_poll_success;
    return true;
}

static bool ttl_exchange(uint8_t addr, uint8_t fn, const uint8_t *cmd,
                         uint8_t cmd_length, uint8_t *frame, uint8_t length)
{
    if (!MotorUart_Lock(&huart3))
    {
        ++ttl_rx_diag[0];
        return false;
    }
    /* Never resend an action just to recover a missing acknowledgement. */
    const bool received = length <= 8U ?
        ttl_poll_exchange_locked(addr, fn, cmd, cmd_length, frame, length) :
        ttl_exchange_locked(addr, fn, cmd, cmd_length, frame, length);
    if (cmd_length > 3U) ttl_next_tx_ms = HAL_GetTick() + TTL_MOTION_GAP_MS;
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

//-------------------------------------------------------------------------------------------------------------------
//  @brief              向塔吊电机发送参数查询并读取回复
//  @return            true=收到匹配回复，false=查询失败
//  @param             addr 电机地址
//  @param             fn 驱动器功能码
//  @param             frame 输出回复帧的缓冲区
//  @param             length 数据长度（字节）
//  @Sample usage:     TTL_EmmV5_Query(addr, fn, frame, length);
//------------------------------------------------------------------------------------------------------------------
bool TTL_EmmV5_Query(uint8_t addr, uint8_t fn, uint8_t *frame, uint8_t length)
{
    /* Broadcast is used for motion packets only. Queries expect one reply. */
    if (addr == 0U || frame == NULL || length < 4U || length > sizeof(ttl_rx_dma))
        return false;
    uint8_t query[3] = {addr, fn, 0x6B};
    if (!MotorUart_Lock(&huart3))
    {
        ++ttl_rx_diag[0];
        return false;
    }
    const uint8_t short_query = fn == 0x36U || fn == 0x3AU || fn == 0x3BU;
    bool ok = short_query ?
        ttl_poll_exchange_locked(addr, fn, query, sizeof(query), frame, length) :
        ttl_exchange_locked(addr, fn, query, sizeof(query), frame, length);
    if (!ok && short_query)
    {
        ++ttl_query_retries;
        ttl_next_tx_ms = HAL_GetTick() + TTL_MOTION_GAP_MS;
        ok = ttl_exchange_locked(addr, fn, query, sizeof(query), frame, length);
    }
    if (!ok) ++ttl_query_timeouts;
    MotorUart_Unlock(&huart3);
    return ok;
}

int32_t TTL_EmmV5_QueryPosition(uint8_t addr)
{
    uint8_t frame[8];
    if (!TTL_EmmV5_Query(addr, 0x36U, frame, sizeof(frame)) || frame[2] > 1U)
        return -999999;
    uint32_t magnitude = ((uint32_t)frame[3] << 24) | ((uint32_t)frame[4] << 16) |
                         ((uint32_t)frame[5] << 8) | frame[6];
    if (magnitude > INT32_MAX) return -999999;
    return frame[2] ? -(int32_t)magnitude : (int32_t)magnitude;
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
    if (addr == 0 || pid == NULL || huart3.gState != HAL_UART_STATE_READY ||
        huart3.RxState != HAL_UART_STATE_READY)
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
  __IO static uint8_t cmd[16] = {0};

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

void TTL_Emm_V5_Pos_Control(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, uint32_t clk, bool abs_pos, bool sync)
{
  __IO static uint8_t cmd[16] = {0};

  // 装载命令
  cmd[0]  =  addr;                      // 地址
  cmd[1]  =  0xFD;                      // 命令
  cmd[2]  =  dir;                       // 方向
  cmd[3]  =  (uint8_t)(vel >> 8);       // 速度(RPM)高8位字节
  cmd[4]  =  (uint8_t)(vel >> 0);       // 速度(RPM)低8位字节
  cmd[5]  =  acc;                       // 加速度，注意：0为直接启动
  cmd[6]  =  (uint8_t)(clk >> 24);      // 脉冲数(bit24 - bit31)
  cmd[7]  =  (uint8_t)(clk >> 16);      // 脉冲数(bit16 - bit23)
  cmd[8]  =  (uint8_t)(clk >> 8);       // 脉冲数(bit8  - bit15)
  cmd[9]  =  (uint8_t)(clk >> 0);       // 脉冲数(bit0  - bit7 )
  cmd[10] =  abs_pos;                       // 绝对/相对标志（false为绝对运动，true为相对运动）
  cmd[11] =  sync;                       // 多机同步运动标志（false为不启用，true为启用）
  cmd[12] =  0x6B;                      // 校验字节

  // 发送命令
  ttl_pos_tx_status = (uint8_t)ttl_send((uint8_t *)cmd, 13, 20);
}

bool TTL_Emm_V5_Stage_Absolute(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, uint32_t clk)
{
    uint8_t cmd[13] = {
        addr, 0xFD, dir, (uint8_t)(vel >> 8), (uint8_t)vel, acc,
        (uint8_t)(clk >> 24), (uint8_t)(clk >> 16), (uint8_t)(clk >> 8), (uint8_t)clk,
        1U, 1U, 0x6B
    };
    uint8_t reply[4];
    return ttl_exchange(addr, 0xFDU, cmd, sizeof(cmd), reply, sizeof(reply)) &&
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
  uint8_t j = 0, cmd[16] = {0};

  // 装载命令
  cmd[0]  =  addr;                      // 地址
  cmd[1]  =  0xFD;                      // 命令
  cmd[2]  =  dir;                       // 方向
  cmd[3]  =  (uint8_t)(vel >> 8);       // 速度(RPM)高8位字节
  cmd[4]  =  (uint8_t)(vel >> 0);       // 速度(RPM)低8位字节
  cmd[5]  =  acc;                       // 加速度，注意：0为直接启动
  cmd[6]  =  (uint8_t)(clk >> 24);      // 脉冲数(bit24 - bit31)
  cmd[7]  =  (uint8_t)(clk >> 16);      // 脉冲数(bit16 - bit23)
  cmd[8]  =  (uint8_t)(clk >> 8);       // 脉冲数(bit8  - bit15)
  cmd[9]  =  (uint8_t)(clk >> 0);       // 脉冲数(bit0  - bit7 )
  cmd[10] =  abs_pos;                       // 绝对/相对标志（false为绝对运动，true为相对运动）
  cmd[11] =  sync;                       // 多机同步运动标志（false为不启用，true为启用）
  cmd[12] =  0x6B;                      // 校验字节

  // 追加到当前缓存的命令内
  for(j=0; j < 13; j++) { ttl_mmcl_buf[ttl_mmcl_len] = cmd[j]; ++ttl_mmcl_len; }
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
  return TTL_Emm_V5_Origin_Trigger_Status(addr, o_mode, sync) == 0x02;
}

int16_t TTL_Emm_V5_Origin_Trigger_Status(uint8_t addr, uint8_t o_mode, bool sync)
{
  uint8_t cmd[5] = {addr, 0x9A, o_mode, sync ? 1U : 0U, 0x6B};
  uint8_t reply[4];
  if (o_mode > 3U)
  {
    return -2;
  }
  uint8_t received = ttl_exchange(addr, 0x9A, cmd, sizeof(cmd), reply, sizeof(reply));
  return received ? (int16_t)reply[2] : -1;
}

/**
  * @brief    强制中断并退出触发运行
  * @param    addr  电机地址
  * @retval   地址 + 命令 + 运行状态 + 校验字节
  */
void TTL_Emm_V5_Origin_Interrupt(uint8_t addr)
{
  __IO static uint8_t cmd[16] = {0};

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
    return ttl_exchange(addr, 0xF6U, cmd, sizeof(cmd), reply, sizeof(reply)) ? reply[2] : -1;
}

uint8_t TTL_Emm_V5_Vel_Control(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, bool sync)
{
  __IO static uint8_t cmd[16] = {0};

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
  __IO static uint8_t cmd[16] = {0};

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
  __IO static uint8_t cmd[16] = {0};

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
  __IO static uint8_t cmd[16] = {0};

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
*** 多机命令（0xAA多电机包，一次发多台电机命令）
**********************************************************/

/**
  * @brief    发送多机命令包（把缓存里的所有子命令打包成0xAA帧发出）
  * @param    addr  广播地址(0=所有电机)
  */
volatile uint8_t ttl_mmcl_tx_status = 0xFFU;

void TTL_Emm_V5_Multi_Motor_Cmd(uint8_t addr)
{
    uint16_t i = 0, j = 0, len = 0;
    __IO static uint8_t cmd[TTL_MMCL_LEN + 10] = {0};

    if (ttl_mmcl_len > 0)
    {
        len = ttl_mmcl_len + 5;
        cmd[0] = addr;
        cmd[1] = 0xAA;
        cmd[2] = (uint8_t)(len >> 8);
        cmd[3] = (uint8_t)(len);
        for (i = 0, j = 4; i < ttl_mmcl_len; i++, j++) cmd[j] = (uint8_t)ttl_mmcl_buf[i];
        cmd[j] = 0x6B; j++;
        ttl_mmcl_tx_status = (uint8_t)ttl_send((uint8_t *)cmd, j, 20);
        ttl_mmcl_len = 0;
    }
}

/**
  * @brief    使能控制 - 追加到多机缓存
  */
void TTL_Emm_V5_MMCL_En_Control(uint8_t addr, bool state, bool sync)
{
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
    uint8_t cmd[13] = {0};
    cmd[0]  = addr;
    cmd[1]  = 0xFD;
    cmd[2]  = dir;
    cmd[3]  = (uint8_t)(vel >> 8);
    cmd[4]  = (uint8_t)(vel >> 0);
    cmd[5]  = acc;
    cmd[6]  = (uint8_t)(pulses >> 24);
    cmd[7]  = (uint8_t)(pulses >> 16);
    cmd[8]  = (uint8_t)(pulses >> 8);
    cmd[9]  = (uint8_t)(pulses >> 0);
    cmd[10] = abs_pos;
    cmd[11] = sync;
    cmd[12] = 0x6B;
    for (uint8_t i = 0; i < 13; i++) { ttl_mmcl_buf[ttl_mmcl_len] = cmd[i]; ++ttl_mmcl_len; }
}
