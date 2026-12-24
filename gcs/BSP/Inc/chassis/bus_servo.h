#ifndef __BUS_SERVO_H
#define __BUS_SERVO_H

#include <stdint.h>

/* ========================================================
   幻尔 SP-20S 串行总线舵机驱动（UART6：PC6-TX，115200 8N1）
   协议帧：55 55 ID 长度 指令 参数... 校验和
           位置 0~1000 对应 0~240°，动作时间 0~30000ms
   说明：和串口三的塔吊步进各走各的总线，ID都为1也不冲突
======================================================== */

#define CLAW_BUS_ID     1       /* 爪子舵机ID（出厂默认1） */
#define CLAW_TX_ONLY    1U      /* USART6 仅发送动作，夹爪按时序继续。 */

/* 夹爪原始位置 0~1000。复位、预张、放料和各阶段合爪共用。 */
#define CLAW_OPEN_POS   450U
#define CLAW_CLOSE_POS  570U
#define CLAW_RELEASE_MS     160U  /* 100 ms 张爪命令，另留 60 ms 机械余量 */
#define CLAW_S4_R2_POS      80U  /* 四、五阶段姿态和二号位联合校准，原始位置 0~1000 */
#define CLAW_S4_R2_MOVE_MS  100U  /* 沿用正常张爪的动作时长 */
#define CLAW_MOVE_MS    500     /* 开合动作时间ms：太小撞、太慢拖沓 */

/* 上电调一次：给爪子舵机上力矩，在物理原位锁住（内部只执行一次，不发动作不跳位） */
void claw_bus_init(void);

/* 上电张爪成功后可用，返回上一次成功发出的夹爪位置指令，不查询舵机。 */
uint16_t claw_bus_last_target(void);

/* ms内匀速转到pos（0~1000）；只发不等 */
uint8_t bus_servo_move(uint8_t id, uint16_t pos, uint16_t ms);

/* 直接给角度版：ms内匀速转到angle（0~240°，内部自动换算pos） */
uint8_t bus_servo_move_angle(uint8_t id, float angle, uint16_t ms);

/* 力矩开关：1=上力矩保持  0=卸力放松 */
uint8_t bus_servo_load(uint8_t id, uint8_t on);

/* 读当前位置 0~1000；读取失败或 TX-only 模式返回 -9999。 */
int16_t bus_servo_read_pos(uint8_t id);

/* 读当前角度 0~240°；失败返回 999 */
float bus_servo_read_angle(uint8_t id);

#endif
