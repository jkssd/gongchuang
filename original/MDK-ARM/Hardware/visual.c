#include "visual.h"
#include "usart.h"
#include <string.h>
#include "stm32f4xx_hal.h"
#include "radar_client.h"
#include "Base_motor.h"
/* ===== 解析结果 ===== */
/* 二维码（模式1）：12个数字 → 4组任务码 */
volatile uint8_t qr_new = 0;

// 颜色查询
volatile uint8_t color_code = 0;              // 1红2黄3蓝4绿5黑6浅蓝，0=没识别
volatile uint8_t color_motion = 0;             // 1=转盘静止 0=在动
volatile uint8_t color_new = 0;                // 收到新颜色帧=1，读完清零

//任务码 
uint8_t batch1_color[3];       // 第一批颜色顺序(1红2黄3蓝4绿5黑6浅蓝) 
uint8_t batch1_ring[3];       // 第一批放置圆环号(1/2/3)
uint8_t batch2_color[3];       // 第二批颜色顺
uint8_t batch2_ring[3];       // 第二批放置圆环号

// 抓/放流程成功次数(屏幕page0.t0.txt合并显示)
uint8_t catch_ok_count  = 0;
uint8_t place_ok_count  = 0;

/* 旧版5字节模式命令；视觉按当前模式连续回传，无逐帧请求或回合确认。 */
static uint8_t vis_mode = VIS_MODE_IDLE;     // 当前视觉模式
static uint8_t vis_target;                   // 当前识别目标
static uint8_t frame_mode;                  // 收到完整帧时的模式
static uint8_t frame_target;                // 收到完整帧时的目标
static uint8_t rx_tmp[VISION_BUF_SIZE];      // 正在拼接的帧
static uint8_t rx_need;                      // 这一帧应收的字节数

/* 发送识别模式与目标 */

//-------------------------------------------------------------------------------------------------------------------
//  @brief              向视觉模块发送模式和识别目标
//  @return            /
//  @param             mode 模式编号
//  @param             target 命令目标
//  @Sample usage:     vision_cmd(mode, target);
//------------------------------------------------------------------------------------------------------------------
static void vision_cmd(uint8_t mode, uint8_t target)
{
    uint8_t d[5];
    if (mode != vis_mode || target != vis_target)
    {
        raw_new = ring_new = color_new = qr_new = 0;
        raw_flags = raw_found = raw_motion = raw_aligned = 0;
        raw_dx = raw_dy = 0;
        stack_ang_ok = 0;
        stack_ang = 0.0f;
        ring_found = 0;
    }
    vis_mode = mode;
    vis_target = target;
    d[0] = 0x66;
    d[1] = mode;
    d[2] = target;
    d[3] = (uint8_t)(0x66 + mode + target);
    d[4] = 0x77;
    HAL_UART_Transmit(&huart4, d, sizeof(d), 100);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              将视觉模块切回空闲模式
//  @return            /
//  @param             /
//  @Sample usage:     visual_idle();
//------------------------------------------------------------------------------------------------------------------
void visual_idle(void)          
{ 
	vision_cmd(VIS_MODE_IDLE, 0); 
}
//-------------------------------------------------------------------------------------------------------------------
//  @brief              切换到二维码识别模式
//  @return            /
//  @param             /
//  @Sample usage:     identify_QR_code();
//------------------------------------------------------------------------------------------------------------------
void identify_QR_code(void)     
{ 
		vision_cmd(VIS_MODE_QR, 0); 
}
//-------------------------------------------------------------------------------------------------------------------
//  @brief              跟踪原料区指定颜色物料
//  @return            /
//  @param             c 识别目标的颜色编号
//  @Sample usage:     raw_zone_watch(c);
//------------------------------------------------------------------------------------------------------------------
void raw_zone_watch(uint8_t c)  
{ 
		vision_cmd(VIS_MODE_RAW, c);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              启动码垛时的中间物料识别
//  @return            /
//  @param             c 识别目标的颜色编号
//  @Sample usage:     zancun(c);
//------------------------------------------------------------------------------------------------------------------
void zancun(uint8_t c)  
{ 
		vision_cmd(VIS_MODE_STACK, c);
}
//-------------------------------------------------------------------------------------------------------------------
//  @brief              启动粗加工区和暂存区共用的圆环识别
//  @return            /
//  @param             /
//  @Sample usage:     rough_ring_watch();
//------------------------------------------------------------------------------------------------------------------
void rough_ring_watch(void)     
{ 
		vision_cmd(VIS_MODE_ROUGH, 0); 
}
//-------------------------------------------------------------------------------------------------------------------
//  @brief              发起一次备用物料颜色查询
//  @return            /
//  @param             /
//  @Sample usage:     raw_color_query();
//------------------------------------------------------------------------------------------------------------------
void raw_color_query(void)      
{ 
		vision_cmd(5, 0); 
}   /* 模式5：颜色查询(问答式) */

/* 启动串口接收、中断拼帧 */

//-------------------------------------------------------------------------------------------------------------------
//  @brief              启动视觉 UART4 单字节中断接收
//  @return            /
//  @param             /
//  @Sample usage:     visual_rx_start();
//------------------------------------------------------------------------------------------------------------------
void visual_rx_start(void)
{
    vision_rx_len = 0;
    vision_rx_flag = 0;
    HAL_UART_Receive_IT(&huart4, &vision_rx_byte, 1);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              根据视觉类型查询固定帧长
//  @return            帧长，未知类型返回 0
//  @param             t 视觉帧类型
//  @Sample usage:     vision_type_to_len(t);
//------------------------------------------------------------------------------------------------------------------
static uint8_t vision_type_to_len(uint8_t t)
{
    switch (t) 
		{
        case 0x00:  return 6;     // 心跳 [66 00 00 00 CHK 77]
        case 0x01:               // 二维码(main.py实际发TYPE=1)
        case 0x09:  return 16;    // 二维码(协议文档TYPE=0x09)，两种都兼容
        case VIS_MODE_RAW:   return 9;  // 原料区 [66 02 FLAGS XH XL YH YL CHK 77]
        case VIS_MODE_STACK: return 11; // 码垛 [66 04 FLAGS XH XL YH YL AH AL CHK 77]
        case VIS_MODE_ROUGH: return 12;  // 圆环 [66 03 标志 环号 dXH dXL dYH dYL AH AL CHK 77]
        case 0x05:  return 6;     // 颜色查询 [66 05 颜色 动静 CHK 77]
        default:    return 0;
    }
}

//串口四中断回调
uint8_t vision_rx_byte;                          // 中断单字节接收
uint8_t vision_rx_buf[VISION_BUF_SIZE];          // 帧缓冲
volatile uint8_t vision_rx_len = 0;                       // 当前帧已收字节数
uint8_t vis_frame_len = 0;                    // 完整帧长度
volatile uint8_t vision_rx_flag = 0;             // 收到完整帧

//-------------------------------------------------------------------------------------------------------------------
//  @brief              接收视觉串口字节并组装、校验完整帧
//  @return            /
//  @param             huart UART 句柄
//  @Sample usage:     由 HAL 调用
//------------------------------------------------------------------------------------------------------------------
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != UART4)
    {
        return;
    }
    uint8_t b = vision_rx_byte;
    if (vision_rx_len == 0)
    {
        if (b == 0x66)
        {
            rx_tmp[0] = b;
            vision_rx_len = 1;
        }
    }
    else if (vision_rx_len == 1)
    {
        uint8_t n = vision_type_to_len(b);
        if (n == 0)
        {
            vision_rx_len = b == 0x66 ? 1 : 0;
        }
        else
        {
            rx_tmp[1] = b;
            rx_need = n;
            vision_rx_len = 2;
        }
    }
    else
    {
        if (vision_rx_len < VISION_BUF_SIZE)
        {
            uint8_t index = vision_rx_len;
            vision_rx_len = index + 1U;
            rx_tmp[index] = b;
        }
        if (vision_rx_len >= rx_need)
        {
            uint8_t n = rx_need;
            uint8_t sum = 0;
            for (uint8_t i = 1; i < n - 2; ++i) sum += rx_tmp[i];
            if (b == 0x77 && sum == rx_tmp[n - 2] && vision_rx_flag == 0)
            {
                /* 完整帧与接收工作缓冲分开，连续回传也不覆盖待解析帧。 */
                memcpy(vision_rx_buf, rx_tmp, n);
                vis_frame_len = n;
                frame_mode = vis_mode;
                frame_target = vis_target;
                vision_rx_flag = 1;
            }
            vision_rx_len = 0;
        }
    }
    HAL_UART_Receive_IT(&huart4, &vision_rx_byte, 1);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              恢复视觉串口接收或将错误交给雷达客户端
//  @return            /
//  @param             huart UART 句柄
//  @Sample usage:     由 HAL 调用
//------------------------------------------------------------------------------------------------------------------
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == UART4)
    {
        HAL_UART_Receive_IT(&huart4, &vision_rx_byte, 1);
        vision_rx_len = 0;
    }
    else if (huart->Instance == USART2)
    {
        RadarClient_OnUartErrorInterrupt(huart->ErrorCode);
    }
}

volatile uint8_t raw_flags = 0;              // 原始FLAGS字节
volatile uint8_t raw_found  = 0;             // bit0：看到目标色物块
volatile uint8_t raw_motion = 0;             // bit1：1 转盘停了
volatile uint8_t raw_aligned = 0;            // bit2：已对准可下爪
volatile int16_t raw_dx = 0, raw_dy = 0;     // 物块相对画面中心偏差(像素)：dx右正 dy下正 未识别=0
volatile uint8_t raw_new = 0;
volatile uint8_t stack_ang_ok = 0;
volatile float stack_ang = 0.0f;

// 圆环（模式3）：环心偏差 + 双环角度 + 环号
volatile uint8_t ring_found = 0;              // 1=找到环 3=有角度
volatile uint8_t ring_no = 0;                 // 视觉对准的环号 1/2/3，0=认不出(视觉多数表决结果)
volatile int16_t ring_dx = 0, ring_dy = 0;    // 环心相对图像中心偏差(像素)
volatile float   ring_ang = 0.0f;             // 双环连线角度(度)
volatile uint8_t ring_new = 0;

/* 主程序读取并解析完整帧 */

//-------------------------------------------------------------------------------------------------------------------
//  @brief              校验缓冲帧并更新对应模式的视觉数据
//  @return            /
//  @param             /
//  @Sample usage:     vision_parse();
//------------------------------------------------------------------------------------------------------------------
void vision_parse(void)
{
    if (vision_rx_flag == 0)
    {
        return;
    }

    // 关中断期间取走完整帧和对应的识别任务，随后用本地副本解析。
    uint8_t frame[VISION_BUF_SIZE];
    uint16_t n;
    uint32_t primask = __get_PRIMASK();
    uint8_t mode, target;
    __disable_irq();
    vision_rx_flag = 0;
    n = vis_frame_len;
    mode = frame_mode;
    target = frame_target;
    if (n <= VISION_BUF_SIZE)
    {
        memcpy(frame, vision_rx_buf, n);
    }
    __set_PRIMASK(primask);

    // 模式或目标已切换时，丢掉缓冲区里还没解析的旧帧。
    if (mode != vis_mode || target != vis_target)
    {
        return;
    }
    if (frame[1] != mode && frame[1] != 0 &&
        (mode != VIS_MODE_QR || frame[1] != 0x09))
    {
        return;
    }
    if (n < 6 || n > VISION_BUF_SIZE)
    {
        return;    // 长度不对
    }
    if (frame[0] != 0x66 || frame[n-1] != 0x77)
    {
        return;   // 头尾不对
    }

    // 和校验：buf[1] 到 buf[n-3] 累加 == buf[n-2]
    uint8_t sum = 0;
    for (uint16_t i = 1; i < n - 2; i++) 
		sum += frame[i];

    if (sum != frame[n-2])
    {
        return;
    }

    switch (frame[1])
    {
			case 0x01:             // 二维码
			case 0x09:
					if (n == 16)
					{
							for (int i = 0; i < 3; i++)
							{
									batch1_color[i] = frame[2 + i];    // 第一批颜色
									batch1_ring[i]  = frame[5 + i];     // 第一批圆环号
									batch2_color[i] = frame[8 + i];    // 第二批颜色
									batch2_ring[i]  = frame[11 + i];    // 第二批圆环号
							}
							qr_new = 1;
					}
					break;

			case VIS_MODE_RAW:     // 原料区
			case VIS_MODE_STACK:   // 码垛：XY仍指指定颜色，另带三物块连线角度
			{
				// 码垛帧比普通原料帧多两个角度字节。
				uint16_t expected = 9;
				if (frame[1] == VIS_MODE_STACK)
				{
					expected = 11;
				}
				if (n == expected)
				{
						raw_flags   = frame[2];                     // 原始FLAGS
						raw_found   = raw_flags & 0x01;                     // bit0=识别到
						raw_motion  = (raw_flags >> 1) & 0x01;              // bit1=转盘静止
						raw_aligned = (raw_flags >> 2) & 0x01;              // bit2=已对准可抓
						raw_dx = (int16_t)((frame[3] << 8) | frame[4]);  // 有符号偏差，int16直接解补码
						raw_dy = (int16_t)((frame[5] << 8) | frame[6]);
						stack_ang_ok = frame[1] == VIS_MODE_STACK && (raw_flags & 0x08) != 0;
						if (stack_ang_ok)
						{
							// 码垛帧里的角度以 0.1 度为单位；普通原料帧没有这两个字节。
							stack_ang = (int16_t)((frame[7] << 8) | frame[8]) * 0.1f;
						}
						else
						{
							stack_ang = 0.0f;
						}
						raw_new = 1;
				}
				break;
			}

			case VIS_MODE_ROUGH:   // 粗加工区圆环

					if (n == 12)
					{	
							ring_found = frame[2];                          //0=有环 1=有角度 2=已锁目标环
							ring_no = frame[3];                             // 当前锁定环号1/2/3，0=认不出

							ring_dx = (int16_t)((frame[4] << 8) | frame[5]);
							ring_dy = (int16_t)((frame[6] << 8) | frame[7]);
							ring_ang = (int16_t)((frame[8] << 8) | frame[9]) * 0.1f;  /* ×10→度 */
							ring_new = 1;
					}
					break;

			case 0x05:             // 颜色查询回传：6字节 [66][05][颜色][动静][CHK][77]
					if (n == 6)
					{
							color_code = frame[2];                          // 1~6，0=没识别到
							color_motion = frame[3];                        // 1=转盘静止
							color_new = 1;
					}
					break;

			default:               //心跳
					break;
			}
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              消费串口收到的完整视觉帧
//  @return            /
//  @param             /
//  @Sample usage:     vision_service();
//------------------------------------------------------------------------------------------------------------------
void vision_service(void)
{
    if (vision_rx_flag)
    {
        vision_parse();
    }
}
