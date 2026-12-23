#include "bus_servo.h"
#include "usart.h"
#include "stm32f4xx_hal.h"
#include "cmsis_os2.h"
#if !CLAW_TX_ONLY
#include "FreeRTOS.h"
#include "task.h"
#endif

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

/* A complete DMA packet is clocked out by USART6 even when FreeRTOS switches
   tasks. Wait only for local DMA+UART TX completion, never for servo RX. */
static HAL_StatusTypeDef bus_servo_dma_packet(uint8_t *frame, uint16_t size)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (claw_tx_active)
    {
        __set_PRIMASK(primask);
        return HAL_BUSY;
    }
    claw_tx_active = 1U;
    __set_PRIMASK(primask);

    while ((int32_t)(HAL_GetTick() - claw_next_tx_ms) < 0)
        bus_servo_delay(1U);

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
    claw_next_tx_ms = HAL_GetTick() + CLAW_BUS_GAP_MS;
    claw_tx_active = 0U;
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
static uint8_t bus_checksum(uint8_t *p, uint8_t n)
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
int16_t bus_servo_read_pos(uint8_t id)
{
#if CLAW_TX_ONLY
    (void)id;
    return BUS_POS_INVALID;
#else
    uint8_t tx[6];
    uint8_t rx[8];

    /* 发：55 55 ID 03 1C 校验 */
    tx[0] = 0x55;
    tx[1] = 0x55;
    tx[2] = id;
    tx[3] = 3;                             /* 长度：长度+指令+校验=3，无参数 */
    tx[4] = BUS_CMD_POS_READ;
    tx[5] = bus_checksum(&tx[2], 3);

    const uint8_t scheduler_running = osKernelGetState() == osKernelRunning;
    if (scheduler_running) vTaskSuspendAll();
    HAL_UART_AbortReceive(&huart6);
    __HAL_UART_CLEAR_OREFLAG(&huart6);

    /* An adapter can echo the request before the servo's reply. Find
       the complete reply. Keep this short UART transaction in one task
       so a pose task preemption cannot overrun the receive register. */
    uint32_t started = HAL_GetTick();
    uint8_t count = 0U;
    int16_t position = BUS_POS_INVALID;
    const HAL_StatusTypeDef sent = HAL_UART_Transmit(&huart6, tx, sizeof(tx), 3U);
    while (sent == HAL_OK && HAL_GetTick() - started < 12U)
    {
        const uint32_t status = huart6.Instance->SR;
        if ((status & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE)) == 0U)
            continue;
        const uint8_t byte = (uint8_t)huart6.Instance->DR;
        if (status & (USART_SR_ORE | USART_SR_FE | USART_SR_NE))
        {
            count = 0U;
            continue;
        }
        if (count == sizeof(rx))
        {
            for (uint8_t i = 1U; i < sizeof(rx); ++i) rx[i - 1U] = rx[i];
            --count;
        }
        rx[count++] = byte;
        if (count == sizeof(rx) && rx[0] == 0x55 && rx[1] == 0x55 &&
            rx[2] == id && rx[3] == 5U && rx[4] == BUS_CMD_POS_READ &&
            rx[7] == bus_checksum(&rx[2], 5))
        {
            const uint16_t value = rx[5] | ((uint16_t)rx[6] << 8);
            if (value <= 1000U) position = (int16_t)value;
            break;
        }
    }
    if (scheduler_running) (void)xTaskResumeAll();
    return position;
#endif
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
