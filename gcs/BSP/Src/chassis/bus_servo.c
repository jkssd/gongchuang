#include "bus_servo.h"
#include "usart.h"
#include "stm32f4xx_hal.h"
#include "cmsis_os2.h"

/* 幻尔串行总线舵机指令号 */
#define BUS_CMD_MOVE_TIME_WRITE    1    /* 立即在指定时间内转到目标位置 */
#define BUS_CMD_POS_READ           28   /* 读当前位置 */
#define BUS_CMD_LOAD_OR_UNLOAD     31   /* 上/卸力矩 */

#define BUS_POS_INVALID   (-9999)      /* 读取失败返回值（正常位置0~1000不会到这） */

volatile uint32_t claw_bus_dbg_tx_ok, claw_bus_dbg_tx_fail, claw_bus_dbg_close_tx;
volatile uint32_t claw_bus_dbg_dma_timeouts;
volatile uint8_t claw_bus_dbg_last_status, claw_bus_dbg_last_command;
volatile uint16_t claw_bus_dbg_last_position;
static volatile uint8_t claw_tx_active;
static uint32_t claw_next_tx_ms;
#define CLAW_BUS_GAP_MS 10U

uint16_t claw_bus_last_target(void)
{
    return claw_bus_dbg_last_position;
}

static void bus_servo_delay(uint32_t ms)
{
    if (osKernelGetState() == osKernelRunning) osDelay(ms);
    else HAL_Delay(ms);
}

/* One owner for the entire query, including the reply. Yield during
   the inter-packet gap and leave the other RTOS tasks runnable. */
static uint8_t bus_servo_begin(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (claw_tx_active)
    {
        __set_PRIMASK(primask);
        return 0U;
    }
    claw_tx_active = 1U;
    __set_PRIMASK(primask);

    while ((int32_t)(HAL_GetTick() - claw_next_tx_ms) < 0)
        bus_servo_delay(1U);

    return 1U;
}

static void bus_servo_end(void)
{
    claw_next_tx_ms = HAL_GetTick() + CLAW_BUS_GAP_MS;
    claw_tx_active = 0U;
}

static HAL_StatusTypeDef bus_servo_dma_packet(uint8_t *frame, uint16_t size)
{
    if (!bus_servo_begin()) return HAL_BUSY;
    HAL_StatusTypeDef status = HAL_UART_Transmit_DMA(&huart6, frame, size);
    if (status == HAL_OK)
    {
        const uint32_t started = HAL_GetTick();
        while (huart6.gState != HAL_UART_STATE_READY && HAL_GetTick() - started < 20U)
            bus_servo_delay(1U);
        if (huart6.gState != HAL_UART_STATE_READY)
        {
            (void)HAL_UART_AbortTransmit(&huart6);
            ++claw_bus_dbg_dma_timeouts;
            status = HAL_TIMEOUT;
        }
        else if (huart6.ErrorCode != HAL_UART_ERROR_NONE)
            status = HAL_ERROR;
    }
    bus_servo_end();
    return status;
}

static uint8_t bus_servo_transmit(uint8_t *frame, uint16_t size)
{
    for (uint8_t attempt = 0U; attempt < 3U; ++attempt)
    {
        HAL_StatusTypeDef status = bus_servo_dma_packet(frame, size);
        claw_bus_dbg_last_status = (uint8_t)status;
        claw_bus_dbg_last_command = frame[4];
        if (status == HAL_OK)
        {
            ++claw_bus_dbg_tx_ok;
            if (frame[2] == CLAW_BUS_ID && frame[4] == BUS_CMD_MOVE_TIME_WRITE)
            {
                claw_bus_dbg_last_position = (uint16_t)(frame[5] | ((uint16_t)frame[6] << 8));
                if (claw_bus_dbg_last_position == CLAW_CLOSE_POS) ++claw_bus_dbg_close_tx;
            }
            return 1U;
        }
        ++claw_bus_dbg_tx_fail;
        if (attempt < 2U) bus_servo_delay(5U);
    }
    return 0U;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              计算总线舵机数据校验字节
//  @return            校验字节
//  @param             p 舵机帧数据
//  @param             n 数据字节数
//  @Sample usage:     bus_checksum(p, n);
//------------------------------------------------------------------------------------------------------------------
static uint8_t bus_checksum(const uint8_t *p, uint8_t n)
{
    uint16_t sum = 0;
    while (n--) sum += *p++;
    return (uint8_t)(~sum);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              按舵机位置值和运动时长控制舵机
//  @return            /
//  @param             id 设备地址
//  @param             pos 舵机位置值
//  @param             ms 舵机运动时长（ms）
//  @Sample usage:     bus_servo_move(id, pos, ms);
//------------------------------------------------------------------------------------------------------------------
uint8_t bus_servo_move(uint8_t id, uint16_t pos, uint16_t ms)
{
    uint8_t buf[10];

    if (pos > 1000)
    {
        pos = 1000;
    }

    buf[0] = 0x55;                          /* 帧头 */
    buf[1] = 0x55;
    buf[2] = id;
    buf[3] = 7;                             /* 长度：长度字节+指令+4参数+校验=7 */
    buf[4] = BUS_CMD_MOVE_TIME_WRITE;
    buf[5] = (uint8_t)(pos & 0xFF);         /* 位置低字节在前 */
    buf[6] = (uint8_t)(pos >> 8);
    buf[7] = (uint8_t)(ms & 0xFF);          /* 时间低字节在前 */
    buf[8] = (uint8_t)(ms >> 8);
    buf[9] = bus_checksum(&buf[2], 7);

    return bus_servo_transmit(buf, sizeof(buf));
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              将舵机角度换算为位置值并发送
//  @return            /
//  @param             id 设备地址
//  @param             angle 目标角度（°）
//  @param             ms 舵机运动时长（ms）
//  @Sample usage:     bus_servo_move_angle(id, angle, ms);
//------------------------------------------------------------------------------------------------------------------
uint8_t bus_servo_move_angle(uint8_t id, float angle, uint16_t ms)
{
    if (angle < 0.0f)
    {
        angle = 0.0f;
    }
    if (angle > 240.0f)
    {
        angle = 240.0f;
    }

    uint16_t pos = (uint16_t)(angle * 1000.0f / 240.0f + 0.5f);   /* 角度→pos，四舍五入 */
    return bus_servo_move(id, pos, ms);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              设置指定总线舵机的力矩状态
//  @return            /
//  @param             id 设备地址
//  @param             on 0为卸力，非0为加载力矩
//  @Sample usage:     bus_servo_load(id, on);
//------------------------------------------------------------------------------------------------------------------
uint8_t bus_servo_load(uint8_t id, uint8_t on)
{
    uint8_t buf[7];

    buf[0] = 0x55;
    buf[1] = 0x55;
    buf[2] = id;
    buf[3] = 4;                             /* 长度：长度+指令+1参数+校验=4 */
    buf[4] = BUS_CMD_LOAD_OR_UNLOAD;
    buf[5] = on ? 1 : 0;
    buf[6] = bus_checksum(&buf[2], 4);

    return bus_servo_transmit(buf, sizeof(buf));
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              读取总线舵机当前位置
//  @return            位置值，读取失败返回 BUS_POS_INVALID
//  @param             id 设备地址
//  @Sample usage:     bus_servo_read_pos(id);
//------------------------------------------------------------------------------------------------------------------
#if !CLAW_USART6_TX_ONLY
volatile uint32_t claw_bus_dbg_rx_ok, claw_bus_dbg_rx_miss;

/* USART6 position reply: 55 55 ID 05 1C lo hi checksum.
   05 counts length, command, two data bytes and checksum. Ignore TX echo. */
static int16_t claw_decode_pos(const uint8_t *rx, unsigned n, uint8_t id)
{
    for (unsigned j=0; j+8U<=n; ++j) {
        const uint8_t *p=rx+j;
        if (p[0]!=0x55 || p[1]!=0x55 || p[2]!=id || p[3]!=5U ||
            p[4]!=BUS_CMD_POS_READ || p[7]!=bus_checksum(p+2,5)) continue;
        unsigned value=p[5] | ((unsigned)p[6]<<8);
        if (value<=1000U) return (int16_t)value;
    }
    return BUS_POS_INVALID;
}

int16_t bus_servo_read_pos(uint8_t id)
{
    uint8_t tx[6]={0x55,0x55,id,3U,BUS_CMD_POS_READ,0U};
    static uint8_t rx[32];
    int16_t position=BUS_POS_INVALID;
    if (!bus_servo_begin()) return BUS_POS_INVALID;
    tx[5]=bus_checksum(tx+2,3);
    /* Arm PC7 before sending. DMA2 stream 1 can capture even the first
       reply byte while the pose task preempts us. No scheduler suspension. */
    (void)HAL_UART_AbortReceive(&huart6);
    __HAL_UART_CLEAR_OREFLAG(&huart6);
    if (HAL_UART_Receive_DMA(&huart6,rx,sizeof rx)==HAL_OK) {
        if (HAL_UART_Transmit(&huart6,tx,sizeof tx,5U)==HAL_OK) {
            uint32_t start=HAL_GetTick();
            do {
                unsigned n=sizeof rx-__HAL_DMA_GET_COUNTER(huart6.hdmarx);
                __DMB();
                if (huart6.ErrorCode!=HAL_UART_ERROR_NONE || n>sizeof rx) break;
                position=claw_decode_pos(rx,n,id);
                if (position!=BUS_POS_INVALID || n==sizeof rx) break;
                bus_servo_delay(1U);
            } while (HAL_GetTick()-start < 20U);
        }
        (void)HAL_UART_AbortReceive(&huart6);
    }
    if (position==BUS_POS_INVALID) ++claw_bus_dbg_rx_miss;
    else ++claw_bus_dbg_rx_ok;
    bus_servo_end();
    return position;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              读取总线舵机当前角度
//  @return            角度（°），读取失败返回 999.0
//  @param             id 设备地址
//  @Sample usage:     bus_servo_read_angle(id);
//------------------------------------------------------------------------------------------------------------------
float bus_servo_read_angle(uint8_t id)
{
    int16_t p = bus_servo_read_pos(id);
    if (p == BUS_POS_INVALID)
    {
        return 999.0f;
    }
    return p * 0.24f;
}
#endif

//-------------------------------------------------------------------------------------------------------------------
//  @brief              初始化爪子总线舵机并使能力矩
//  @return            /
//  @param             /
//  @Sample usage:     claw_bus_init();
//------------------------------------------------------------------------------------------------------------------
void claw_bus_init(void)
{
    static uint8_t inited = 0;
    if (inited)
    {
        return;
    }
    inited = bus_servo_load(CLAW_BUS_ID, 1); /* 上电上力矩：发送失败时仍允许重新初始化 */
}
