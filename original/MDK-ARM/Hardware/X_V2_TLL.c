#include "X_V2_TLL.h"
#include <string.h>

/**********************************************************
***	TTL_X_V2 步进闭环驱动库（塔吊电机版，串口三）
***	照 X_V2.c 修改：所有命令发 huart3
**********************************************************/

__IO uint16_t ttl_mmcl_len = 0, ttl_mmcl_buf[TTL_MMCL_LEN] = {0};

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
    uint8_t query[3] = {addr, fn, 0x6B};
    return ttl_exchange(addr, fn, query, sizeof(query), frame, length);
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
    if (HAL_UART_Transmit(&huart3, cmd, sizeof(cmd), 20) != HAL_OK)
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
  extern UART_HandleTypeDef huart3;
  uint8_t q[3] = { addr, 0x36, 0x6B };
  uint8_t rx[16], b;
  int len;

  uint32_t tw = HAL_GetTick();
  while (huart3.gState != HAL_UART_STATE_READY && HAL_GetTick() - tw < 10) {}   // 等TX发完(限10ms)
  while (HAL_UART_Receive(&huart3, &b, 1, 0) == HAL_OK) {}                      // 清RX残留
  __HAL_UART_CLEAR_OREFLAG(&huart3);

  HAL_UART_Transmit(&huart3, q, 3, 10);

  len = 0;
  uint32_t t0 = HAL_GetTick();
  while (HAL_GetTick() - t0 < 10 && len < 16)
  {
    if (HAL_UART_Receive(&huart3, &b, 1, 2) != HAL_OK)
    {
      break;   // 2ms无新字节=帧结束
    }
    rx[len++] = b;
  }

  // 帧: [addr][0x36][符号01=负][4字节大端][0x6B]
  for (int j = 0; j < len - 7; j++)
  {
    if (rx[j] == addr && rx[j+1] == 0x36)
    {
      uint32_t m = ((uint32_t)rx[j+3] << 24) | ((uint32_t)rx[j+4] << 16) |
                   ((uint32_t)rx[j+5] << 8)  | rx[j+6];
      return (rx[j+2] == 0x01) ? -(int32_t)m : (int32_t)m;
    }
  }
  return -999999;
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
  extern UART_HandleTypeDef huart3;
  uint8_t q[3] = { addr, 0x3A, 0x6B };
  uint8_t rx[8], b;
  int len = 0;

  uint32_t tw = HAL_GetTick();
  while (huart3.gState != HAL_UART_STATE_READY && HAL_GetTick() - tw < 10) {}		//等空闲
  while (HAL_UART_Receive(&huart3, &b, 1, 0) == HAL_OK) {}											//清空接收缓存
  __HAL_UART_CLEAR_OREFLAG(&huart3);

  if (HAL_UART_Transmit(&huart3, q, 3, 10) != HAL_OK)
  {
    return -1;
  }

  uint32_t t0 = HAL_GetTick();
  while (HAL_GetTick() - t0 < 10 && len < (int)sizeof(rx))
  {
    if (HAL_UART_Receive(&huart3, &b, 1, 1) != HAL_OK)
    {
      break;   // 115200下回帧4字节连发仅0.35ms，1ms判帧尾足够(原2ms)
    }
    rx[len++] = b;
  }

  for (int j = 0; j <= len - 4; j++)
  {
    if (rx[j] == addr && rx[j + 1] == 0x3A && rx[j + 3] == 0x6B)
    {
      return (rx[j + 2] & 0x02) ? 1 : 0;   // bit1=Prf_TF位置到达标志
    }
  }
  return -1;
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
  HAL_UART_Transmit(&huart3, (uint8_t *)cmd, 5, 10);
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
  HAL_UART_Transmit(&huart3, (uint8_t *)cmd, 13, 20);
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
  return HAL_UART_Transmit(&huart3, cmd, sizeof(cmd), 20) == HAL_OK;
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
  uint8_t cmd[5] = {addr, 0x9A, o_mode, sync ? 1U : 0U, 0x6B};
  uint8_t reply[4];
  if (o_mode > 3U)
  {
    return false;
  }
  uint8_t received = ttl_exchange(addr, 0x9A, cmd, sizeof(cmd), reply, sizeof(reply));
  return received && reply[2] == 0x02;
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
  HAL_UART_Transmit(&huart3, (uint8_t *)cmd, 4, 10);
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
void TTL_Emm_V5_Vel_Control(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, bool sync)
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
    HAL_UART_Transmit(&huart3, (uint8_t *)cmd, 8, 15);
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
  HAL_UART_Transmit(&huart3, (uint8_t *)cmd, 5, 10);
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
  HAL_UART_Transmit(&huart3, (uint8_t *)cmd, 6, 10);
}

/**
  * @brief    多机同步运动
  * @param    addr  电机地址（填0为广播全部电机
  * @retval   地址 + 命令 + 运行状态 + 校验字节
  */
void TTL_Emm_V5_Synchronous_motion(uint8_t addr)
{
  __IO static uint8_t cmd[16] = {0};

  // 装载命令
  cmd[0] =  addr;                       // 地址
  cmd[1] =  0xFF;                       // 命令
  cmd[2] =  0x66;                       // 控制
  cmd[3] =  0x6B;                       // 校验字节

  // 发送命令
  HAL_UART_Transmit(&huart3, (uint8_t *)cmd, 4, 10);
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
        HAL_UART_Transmit(&huart3, (uint8_t *)cmd, j, 20);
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
