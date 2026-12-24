#ifndef __TTL_X_V2_TLL_H
#define __TTL_X_V2_TLL_H

#include "usart.h"
#include <stdbool.h>

/**********************************************************
***	TTL_X_V2 步进闭环驱动库（塔吊电机版，串口三）
**********************************************************/


typedef enum {
	TLL_S_VBUS  = 5,	// 读取总线电压
	TLL_S_CBUS  = 6,	// 读取总线电流
	TLL_TLLS_CPHA  = 7,	// 读取相电流
	TLL_S_ENCO  = 8,	// 读取编码器原始值
	TLL_S_CLKC  = 9,	//读取实时时钟
	TLL_S_ENCL  = 10,	// 读取编码器自校准后的标定值
	TLL_S_CLKI  = 11,	// 读取时钟反相位
	TLL_S_TPOS  = 12,	// 读取电机目标位置
	TLL_S_SPOS  = 13,	// 读取电机实时设定的目标位置
	TLL_S_VEL   = 14,	// 读取电机实时转速
	TLL_S_CPOS  = 15,	// 读取电机实时位置
	TLL_S_PERR  = 16,	// 读取电机位置误差
	TLL_S_VBAT  = 17,	// 读取开关电源/锂电池电压（Y42）
	TLL_S_TEMP  = 18,	// 读取电机实时温度（TTL_X42S/Y42）
	TLL_S_FLAG  = 19,	// 读取电机状态标志位
	TLL_S_OFLAG = 20, // 读取回零状态标志位（0x3B）
	TLL_S_OAF   = 21,	// 读取电机状态标志位 + 到位状态标志位（TTL_X42S/Y42）
	TLL_S_PIN   = 22,	// 读取输入端口状态（TTL_X42S/Y42）
	TLL_S_SYS   = 23,	// 读取系统状态信息
}TLL_SysParams_t;

#define		TTL_MMCL_LEN		512
extern __IO uint16_t ttl_mmcl_len, ttl_mmcl_buf[TTL_MMCL_LEN];

void TTL_Emm_V5_Origin_Set_O(uint8_t addr, bool save_cfg);

void TTL_Emm_V5_Pos_Control(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, uint32_t clk, bool abs_pos, bool sync);
bool TTL_Emm_V5_Stage_Absolute(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, uint32_t clk);

void TTL_Emm_V5_MMCL_Pos_Control(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, uint32_t clk, bool abs_pos, bool sync);

// 0=单圈就近，1=单圈单向，2=碰撞回零，3=限位回零。
// 只发回零命令，返回串口是否发送成功；不读取接受回复、不等待机构动作完成。
bool TTL_Emm_V5_Origin_Trigger(uint8_t addr, uint8_t o_mode, bool sync);
// 确认回复版：返回是否收到驱动器接受回复；不等待回零完成。
bool TTL_Emm_V5_Origin_Trigger_Return(uint8_t addr, uint8_t o_mode, bool sync);
/* 0x9A: 指令接受、已在零点/限位、回零完成。负值为本机诊断，不是驱动器回复。 */
static inline bool TTL_Emm_V5_Origin_Acknowledged(int16_t ack)
{
    return ack == 0x02 || ack == 0x12 || ack == 0x9F;
}
#define TTL_HOME_NO_REPLY     (-1)  /* 发送完成，但接收窗口内无字节 */
#define TTL_HOME_BAD_MODE     (-2)
#define TTL_HOME_IO_ERROR     (-3)  /* 未发出、串口错误或无有效帧 */
int16_t TTL_Emm_V5_Origin_Trigger_Status(uint8_t addr, uint8_t o_mode, bool sync);

void TTL_Emm_V5_Stop_Now(uint8_t addr, bool sync);

void TTL_Emm_V5_Origin_Interrupt(uint8_t addr);

uint8_t TTL_Emm_V5_Vel_Control(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, bool sync);
int16_t TTL_Emm_V5_Velocity_Status(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc);

void TTL_Emm_V5_En_Control(uint8_t addr, bool state, bool sync);          // 使能控制
uint8_t TTL_Emm_V5_Synchronous_motion(uint8_t addr);                     // 多机同步运动
void TTL_Emm_V5_Pos_Control_Angle(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, float angle_deg, bool abs_pos, bool sync); // 位置模式(按角度)

void TTL_Emm_V5_Multi_Motor_Cmd(uint8_t addr);                                    // 发送多机命令包(0xAA)
void TTL_Emm_V5_MMCL_En_Control(uint8_t addr, bool state, bool sync);               // 使能-追加到多机缓存
void TTL_Emm_V5_MMCL_Pos_Control_Angle(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, float angle_deg, bool abs_pos, bool sync); // 位置(按角度)-追加到多机缓存

typedef struct {
    uint8_t addr, dir;
    uint16_t rpm;
    uint8_t acceleration;
    float angle_deg;
    bool absolute;
} ttl_position_command_t;
/* Each immediate command gets its own 0xAA envelope. All TX frames are
   serialized in one USART3 transaction without using the global queue. */
bool TTL_EmmV5_SendPositionBatch(const ttl_position_command_t *commands, uint8_t count);


int32_t TTL_read_pos(uint8_t addr);   // 读电机实时编码器位置：65536计数/圈，读失败返回-999999
int8_t  TTL_read_arrived(uint8_t addr); // 读到位标志(0x3A状态字节bit1=0x02 Prf_TF)：1到位 0运动中 -1读失败（0x3B是零/回零状态勿用）

/* Emm V5 参数读取，USART3 事务由电机总线互斥锁保护。 */
bool TTL_EmmV5_Query(uint8_t addr, uint8_t fn, uint8_t *frame, uint8_t length);
bool TTL_EmmV5_CheckLink(uint8_t first, uint8_t second);
bool TTL_EmmV5_DriveHealthy(uint8_t addr);
/* USART3 encoder-query diagnostics. Index 1/2/3 identifies the drive. */
typedef enum {
    TTL_RX_NONE, TTL_RX_OK, TTL_RX_NO_REPLY, TTL_RX_BAD_FRAME,
    TTL_RX_UART_ERROR, TTL_RX_NOT_QUIET, TTL_RX_TX_ERROR, TTL_RX_OVERRUN
} ttl_rx_result_t;
extern volatile uint16_t ttl_encoder_rx_bytes[4];
extern volatile uint8_t ttl_encoder_rx_result[4], ttl_encoder_rx_preview[4][8];
int32_t TTL_EmmV5_QueryPosition(uint8_t addr);
/* Return fresh 0x36 encoder counts or the equivalent real position from
   a validated Emm V5 0x43 status packet; from_status indicates the latter. */
int32_t TTL_read_transfer_pos(uint8_t addr, uint8_t *from_status);
bool TTL_EmmV5_ReadPID(uint8_t addr, uint32_t pid[3]);
bool TTL_EmmV5_WritePID_RAM(uint8_t addr, const uint32_t pid[3]);
bool TTL_EmmV5_WritePID_Flash(uint8_t addr, const uint32_t pid[3]);

#endif
