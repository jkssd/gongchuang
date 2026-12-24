#ifndef __TOWER_ARM_H
#define __TOWER_ARM_H

#include <stdint.h>
#include "tower_axis.h"

/* ============================================================
   塔吊任务动作（抓料 → 送到指定圆环）
   ------------------------------------------------------------
   移植自原工程 工训赛省赛方案/MDK-ARM/Hardware/tower_task.c。

   【移植范围】
   已移植（塔吊/机械臂相关）：
       · 爪子开合、识别姿态、动态合爪
       · 识别姿态的展开 / 收回
       · 原料区抓料放车盘（put_zhuan_pan / put_zhuan_pan_close）
       · 车盘 → 圆环 放料（put_yuan_huan / put_yuan_huan_open）
       · 圆环 → 车盘 抓回（catch_yuan_huan / catch_yuan_huan_close）
       · 车盘 → 圆环 码垛（stack_yuan_huan）
   未移植（原因见 tower_arm.c 末尾注释）：
       · zhui_* 动态追踪（颜色跟随）—— 需求明确要求不实现

   【与 tower_lite.c / tower_axis.c / bsp_claw.c 的关系】
       · tower_lite.c  低层：回零、底座调转、前后轴伸缩（非阻塞）
       · tower_axis.c  中层：三轴完整动作、丝滑等待、速度参数组
       · bsp_claw.c    低层：夹爪总线舵机三态、车盘选槽
       · tower_arm.c   高层：在这三者之上的"业务动作"（抓/放/预摆）

   【命名协调规则】
   本层是高层业务动作，全部用 tower_arm_ 前缀，避免与下面这些
   已有接口重名（app_chassis_task.c / bsp_raw_track.c 正在调用）：
       claw_set / claw_set_jiao / claw_set_identify / car_zhuan_pan
       tower_sheng_move / tower_dizuo_tongshi / tower_wait_all
   对应关系：
       原 tower_task.c 的 claw_set()          -> tower_arm_claw_set()
       原 tower_task.c 的 claw_set_jiao()     -> tower_arm_claw_jiao()
       原 tower_task.c 的 claw_set_jiao_close()-> tower_arm_claw_jiao_close()
       原 tower_task.c 的 claw_set_dynamic_close() -> tower_arm_claw_dynamic_close()
       原 tower_task.c 的 claw_set_identify() -> tower_arm_claw_identify()
       原 tower_task.c 的 claw_retract()      -> tower_arm_claw_retract()
       原 tower_task.c 的 claw_extend()       -> tower_arm_claw_extend()
       原 tower_task.c 的 car_zhuan_pan()     -> tower_arm_zhuan_pan()
       原 tower_task.c 的 identify_pos_start()-> tower_arm_identify_pos_start()
       原 tower_task.c 的 identify_pos()      -> tower_arm_identify_pos()
       原 tower_task.c 的 put_zhuan_pan()     -> tower_arm_put_zhuan_pan()
       原 tower_task.c 的 put_zhuan_pan_close() -> tower_arm_put_zhuan_pan_close()
       原 tower_task.c 的 put_yuan_huan()     -> tower_arm_put_yuan_huan()
       原 tower_task.c 的 put_yuan_huan_open()-> tower_arm_put_yuan_huan_open()
       原 tower_task.c 的 catch_yuan_huan()   -> tower_arm_catch_yuan_huan()
       原 tower_task.c 的 catch_yuan_huan_close() -> tower_arm_catch_yuan_huan_close()
       原 tower_task.c 的 stack_yuan_huan()   -> tower_arm_stack_yuan_huan()

   【角度约定（与原工程一致）】
       底座 zhuan：电机轴角度，带符号。正=正向 负=反向。
       升降 sheng：电机轴角度，越大爪子越低。
       前后 hou  ：0=前伸到头（极限），数增大=收缩。
   ============================================================ */

/* 爪子开合状态（不用 open/close 这类通用名，避免与系统符号冲突） */
#define TOWER_CLAW_OPEN   1U
#define TOWER_CLAW_CLOSE  0U

/* 前后伸缩轴：收缩到底 / 识别抓取伸出位 */
#define CLAW_QIANHOU_STOW_DEG   300.0f   /* 收缩工作上限 */
#define CLAW_QIANHOU_READY_DEG  280.0f   /* 识别/抓取伸出位 */

/* 圆环/车盘 槽号有效范围 */
#define TOWER_RING_MIN   1U
#define TOWER_RING_MAX   3U

/* 粗加工区 / 暂存区（含码垛） */
#define TOWER_AREA_ROUGH   0U
#define TOWER_AREA_STORE   1U

/* 上电初始化：转盘舵机 PWM + 爪子总线舵机上力矩 */
void tower_arm_init(void);

/* 爪子开合（TOWER_CLAW_OPEN / TOWER_CLAW_CLOSE），只发命令不等 */
void tower_arm_claw_set(uint8_t state);

/* 爪子转到动态抓取的预备角度 */
void tower_arm_claw_jiao(void);

/* 以常规速度闭合动态抓取爪 */
void tower_arm_claw_jiao_close(void);

/* 动态抓取快速闭爪（独立合爪时间，见 tower_arm.c 的 DYNAMIC_CLAW_CLOSE_MS） */
void tower_arm_claw_dynamic_close(void);

/* 爪子转到摄像头识别姿态（让摄像头看远点） */
void tower_arm_claw_identify(void);

/* 前后伸缩轴收回（缩到最里面），非阻塞 */
void tower_arm_claw_retract(void);

/* 前后伸缩轴伸出（识别/抓取位），非阻塞 */
void tower_arm_claw_extend(void);

/* 只发送机械臂识别姿态指令，供行驶途中预展开，不等待到位 */
void tower_arm_identify_pos_start(void);

/* 机械臂识别姿态展开 / 收回
   state = TOWER_CLAW_OPEN → 展开识别姿态；TOWER_CLAW_CLOSE → 收回 */
void tower_arm_identify_pos(uint8_t state);

/* 车上转盘转到指定槽位（1~3），0 = 不转 */
void tower_arm_zhuan_pan(uint16_t slot);

/* 从原料区抓料放到车上转盘，再回识别姿态 */
void tower_arm_put_zhuan_pan(void);

/* 从原料区抓料放到车上转盘，再收回机械臂 */
void tower_arm_put_zhuan_pan_close(void);

/* 把当前车盘槽的物料放到 count 号圆环，并转回下一车盘槽。
   next = 下一车盘槽号（0 = 不转盘）；area = 0 粗加工区 / 1 暂存区 */
void tower_arm_put_yuan_huan(uint8_t count, uint8_t next, uint8_t area);

/* 最后一放后预摆到 w 号圆环（w=0 不预摆） */
void tower_arm_put_yuan_huan_open(uint8_t count, uint16_t w, uint8_t area);

/* 从 count 号圆环抓物料放回车上 slot 号槽位。
   机械臂须已预摆到 count 环上空；w = 下一抓环号（0 = 不预摆） */
void tower_arm_catch_yuan_huan(uint8_t count, uint8_t slot, uint8_t w, uint8_t area);

/* 最后一抓：抓回 slot 槽后收纳机械臂 */
void tower_arm_catch_yuan_huan_close(uint8_t count, uint8_t slot, uint8_t area);

/* 把当前车盘物料码垛到 count 号圆环，并转回下一车盘槽 */
void tower_arm_stack_yuan_huan(uint8_t count, uint8_t next);

/* 抓/放成功计数（ST-LINK 可按符号读；gcs 的串口屏由 NavTask 独占，不在这里刷新） */
extern volatile uint32_t tower_arm_catch_ok;
extern volatile uint32_t tower_arm_place_ok;

#endif /* __TOWER_ARM_H */
