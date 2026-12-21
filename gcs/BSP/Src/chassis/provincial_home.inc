/* Private copy from 工训赛省赛方案.zip, MDK-ARM/Hardware.
   Keep the polling exchange independent of the running DMA driver. */
#include "usart.h"
#include "cmsis_os2.h"
#include <string.h>

static int ttl_reply_offset(const uint8_t *rx, uint8_t n, uint8_t addr,
                            uint8_t fn, uint8_t length)
{
    for (int j = 0; j + length <= n; ++j)
        if (rx[j] == addr && rx[j + 1] == fn && rx[j + length - 1] == 0x6B &&
            (fn != 0x21 || n - j == length))
        {
          return j;
        }
    return -1;
}

static bool ttl_exchange(uint8_t addr, uint8_t fn, const uint8_t *cmd,
                         uint8_t cmd_length, uint8_t *frame, uint8_t length)
{
    uint8_t rx[32], b, n = 0;
    if (addr == 0 || cmd == NULL || cmd_length == 0 || frame == NULL || length < 4 || length > sizeof(rx) ||
        huart3.gState != HAL_UART_STATE_READY ||
        huart3.RxState != HAL_UART_STATE_READY)
    {
      return false;
    }
    uint32_t start = HAL_GetTick();
    while (HAL_GetTick() - start < 3U && HAL_UART_Receive(&huart3, &b, 1, 0) == HAL_OK) {}
    __HAL_UART_CLEAR_OREFLAG(&huart3);
    if (HAL_UART_Transmit(&huart3, (uint8_t *)cmd, cmd_length, 10) != HAL_OK)
    {
        return false;
    }
    start = HAL_GetTick();
    while (HAL_GetTick() - start < 20U && n < sizeof(rx))
    {
        if (HAL_UART_Receive(&huart3, &b, 1, 2) == HAL_OK)
        {
          rx[n++] = b;
        }
        /* 不能收到上一条运动命令的4字节回复就提前结束本次查询。
           只在收到本次功能码的完整回复后结束；错误/残帧等待到20ms上限。 */
        else if (ttl_reply_offset(rx, n, addr, fn, length) >= 0)
        {
          break;
        }
    }
    int reply = ttl_reply_offset(rx, n, addr, fn, length);
    if (reply >= 0)
    {
        memcpy(frame, rx + reply, length);
        return true;
    }
    return false;
}

/* Observe the return frame only. No retries or additional wire traffic. */
static bool home_trace(uint8_t addr, uint8_t fn, const uint8_t *cmd,
                       uint8_t size, uint8_t *reply, uint8_t length)
{
    const bool ready = huart3.gState == HAL_UART_STATE_READY &&
                       huart3.RxState == HAL_UART_STATE_READY;
    const bool got = ttl_exchange(addr, fn, cmd, size, reply, length);
    tower_lite_home_ack[addr == TA_ADDR_QIANHOU ? 0 : 1] =
        got ? (int16_t)reply[2] : (!ready || huart3.ErrorCode ? TTL_HOME_IO_ERROR : TTL_HOME_NO_REPLY);
    return got;
}

#define TTL_Emm_V5_En_Control home_enable
#define TTL_Emm_V5_Origin_Trigger_Return home_trigger
#define ttl_exchange home_trace
static void TTL_Emm_V5_En_Control(uint8_t addr, bool state, bool sync)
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
  HAL_UART_Transmit(&huart3, (uint8_t *)cmd, 6, 10);
}

static bool TTL_Emm_V5_Origin_Trigger_Return(uint8_t addr, uint8_t o_mode, bool sync)
{
  uint8_t cmd[5] = {addr, 0x9A, o_mode, sync ? 1U : 0U, 0x6B};
  uint8_t reply[4];
  if (o_mode > 3U)
  {
    return false;
  }
  uint8_t received = ttl_exchange(addr, 0x9A, cmd, sizeof(cmd), reply, sizeof(reply));
  return received && reply[2] == 0x02;
}

#undef ttl_exchange
#undef TTL_Emm_V5_Origin_Trigger_Return
#undef TTL_Emm_V5_En_Control

/* Dedicated startup task, with the USART3 mutex held throughout.
   Keep V6's inter-command settling interval, including after the last
   trigger before either the diagnostic poll or normal lift enable. */
#define HOME_BUS_GAP_MS 25U
static void home_enable_spaced(uint8_t addr, bool state, bool sync)
{
    home_enable(addr, state, sync);
    osDelay(HOME_BUS_GAP_MS);
}

static bool home_trigger_spaced(uint8_t addr, uint8_t mode, bool sync)
{
    const bool accepted = home_trigger(addr, mode, sync);
    osDelay(HOME_BUS_GAP_MS);
    return accepted;
}

#define TTL_Emm_V5_En_Control home_enable_spaced
#define TTL_Emm_V5_Origin_Trigger_Return home_trigger_spaced
static uint8_t ta_diao_home(void)
{
    const uint8_t addr[2] = {TA_ADDR_QIANHOU, TA_ADDR_DIZUO};
    const uint8_t mode[2] = {TA_HOME_QIANHOU_MODE, TA_HOME_DIZUO_MODE};
    uint8_t accepted = 1;


    /* 回零改变坐标基准，丢弃两轴旧目标及提前放行偏置。 */
    ta_mu_d = ta_mu_q = 0.0f;
    ta_offset_ok[TA_ADDR_DIZUO] = ta_offset_ok[TA_ADDR_QIANHOU] = 0;
    ta_early_valid[TA_ADDR_DIZUO] = ta_early_valid[TA_ADDR_QIANHOU] = 0;

    for (uint8_t i = 0; i < 2U; ++i)
        TTL_Emm_V5_En_Control(addr[i], true, false);
    for (uint8_t i = 0; i < 2U; ++i)
        if (TTL_Emm_V5_Origin_Trigger_Return(addr[i], mode[i], false) == 0)
        {
            accepted = 0;
        }
    return accepted;
}

#undef TTL_Emm_V5_Origin_Trigger_Return
#undef TTL_Emm_V5_En_Control

/* Failure evidence only. A status response never releases the gate. */
volatile int16_t tower_home_diag[2] = {TTL_HOME_NO_REPLY, TTL_HOME_NO_REPLY};
static void home_failure_probe(void)
{
    const uint8_t axes[] = {TA_ADDR_QIANHOU, TA_ADDR_DIZUO};
    for (unsigned i = 0; i < 2U; ++i) {
        const uint8_t query[] = {axes[i], 0x3BU, 0x6BU};
        uint8_t reply[4];
        if (ttl_exchange(axes[i], 0x3BU, query, sizeof(query), reply, sizeof(reply)))
            tower_home_diag[i] = reply[2];
        if (!i) osDelay(HOME_BUS_GAP_MS);
    }
}
