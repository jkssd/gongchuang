#ifndef __BSP_VISION_H
#define __BSP_VISION_H

#include <stdint.h>

/* ============================================================
   bsp_vision —— 对接 MaixCAM2 视觉模块（UART4, 115200 8N1）

   MaixCAM -> STM32:
     二维码帧   [0x66][0x09][d1..d12][CHK][0x77]      16字节
     低速移动   [0x66][0x0B][vx][vy][t][CHK][0x77]     7字节
       vx,vy=int8 车体系速度(mm/s)，t=uint8 时长(0.1s单位)
       vx=vy=0,t=0 表示立即停车
     复位位置   [0x66][0x0D][dx][dy][0][CHK][0x77]     7字节
       dx,dy=int8 相对当前位置的位移(mm)，回到扫描起点

   解析结果：
      vision_qr_new / vision_qr[12]          二维码
      vision_scan_new / vx / vy / ms         低速移动
      vision_reset_new / rdx / rdy           复位位移
   ============================================================ */

/* 任务码四组（与原工程 global_var.h 同名同义，方便直接移植夹取逻辑）
   拆分顺序严格照抄原工程 visual.c 第334-340行：
     d1..d3   -> batch1_color[0..2]  第一批夹取的3个物料颜色
     d4..d6   -> batch1_ring [0..2]  第一批这3个物料分别放到第几号圆环
     d7..d9   -> batch2_color[0..2]  第二批夹取的3个物料颜色
     d10..d12 -> batch2_ring [0..2]  第二批这3个物料分别放到第几号圆环
   颜色编号：1红 2黄 3深蓝 4绿 5黑 6浅蓝；圆环编号：1/2/3
   例："156+123+516+231" => 第一批红黑浅蓝放1/2/3环；第二批黑红浅蓝放2/3/1环 */
#define BSP_VISION_DEFAULT_TASK_CODE "156+123+516+231"
void BSP_VISION_LoadDefaultTask(void);
uint8_t BSP_VISION_GetTaskBatch(uint8_t batch, uint8_t colors[3], uint8_t rings[3]);
/* Parse four three-digit groups separated by '+', using the QR field order. */
uint8_t BSP_VISION_ParseTaskCode(const char *code);
extern volatile uint8_t batch1_color[3];
extern volatile uint8_t batch1_ring[3];
extern volatile uint8_t batch2_color[3];
extern volatile uint8_t batch2_ring[3];
/* 任务码是否已收到并通过合法性校验（颜色1~6、圆环1~3） */
extern volatile uint8_t vision_task_valid;
extern volatile uint8_t vision_qr[12];
extern volatile uint8_t vision_qr_new;
extern volatile uint8_t vision_scan_new;
extern volatile int8_t  vision_scan_vx, vision_scan_vy;
extern volatile uint16_t vision_scan_ms;
extern volatile uint8_t vision_reset_new;
extern volatile int8_t  vision_reset_dx, vision_reset_dy;

void BSP_VISION_Init(void);
void BSP_VISION_Poll(void);
/* Camera UART0 TX is permitted only while the application heartbeat is fresh.
   Ready frame from camera: [66][10][A5][01][state][sum][77]. */
uint8_t BSP_VISION_Transmit(uint8_t *data, uint16_t size, uint32_t timeout_ms);
/* 请求 MaixCAM 开始扫码：[66][01][00][CHK][77]（MODE_QR=1，原工程 identify_QR_code） */
void BSP_VISION_RequestQR(void);
void BSP_VISION_RequestRing2(void);
/* 0x12: one image, bits 0..2 = measured slots. Signed 0.1 mm, right/down.
   For R2-only packets, the unused R1 pair may carry the line angle in
   0.1 degrees (right end lower is positive) and the measured center count.
   0x18 appends 8 side-ring bytes. 0x1A/1B reserve bytes 14..17 of the
   20-byte packet for the station action, current box count and two zeros. */
enum { VIS_WAIT=0, VIS_RIGHT=1, VIS_LEFT=2, VIS_BACK=3, VIS_CENTER=4 };
enum { PNP_LEGACY=0, PNP_EMPTY=1, PNP_LOADED=2 };
typedef struct {
    uint32_t rx_ms;
    int16_t u10[3], v10[3];
    int16_t line_tenths;
    uint8_t mask, sequence, age_ms, line_count;
    uint8_t action, boxes;
} vision_pnp_t;
void BSP_VISION_TableBegin(void);
uint8_t BSP_VISION_TableRead(vision_pnp_t *out);
void BSP_VISION_PnPBegin(uint8_t profile);
uint8_t BSP_VISION_PnPRead(vision_pnp_t *out);
void BSP_VISION_RequestRing(uint8_t ring);
/* 放料对中：请求 MaixCAM 选最靠近手眼标定中心的圆环（不区分 circle1/2/3） */
void BSP_VISION_RequestRingNearest(void);
#define BSP_VISION_RAW_NEAREST 7U
extern uint8_t vision_ring_new, vision_ring_found;
extern uint8_t vision_ring_id;
extern uint8_t vision_ring_yaw_valid;
extern uint8_t vision_ring_all_visible;
extern uint8_t vision_ring_search_flags;
extern int16_t vision_ring_yaw_tenths;
extern uint8_t vision_camera_gyro_valid;
extern uint16_t vision_camera_gyro_cdeg_s;
extern uint32_t vision_camera_gyro_rx_ms;
void BSP_VISION_RequestCameraGyro(void);
extern int16_t vision_ring_dx, vision_ring_dy;
extern uint32_t vision_ring_rx_ms;
/* 让 MaixCAM 回到空闲：[66][00][00][CHK][77]（原工程 visual_idle） */
/* 原料区物料识别结果（模式2，与原工程 raw_zone_watch + visual.c VIS_MODE_RAW 一致） */
extern volatile uint32_t vision_raw_rx_ms;
extern volatile uint8_t vision_raw_new;
extern volatile uint8_t vision_raw_found;    /* FLAGS bit0：看到目标色物料 */
extern volatile uint8_t vision_raw_motion;   /* FLAGS bit1：转盘已静止 */
extern volatile uint8_t vision_raw_aligned;  /* FLAGS bit2：已在容差内 */
extern volatile int16_t vision_raw_dx;       /* 目标相对画面中心的像素偏差（高字节在前补码） */
extern volatile int16_t vision_raw_dy;
extern volatile int16_t vision_raw_du;       /* 帧间位移 U（像素/帧，右正）：模式13字节帧才有 */
extern volatile int16_t vision_raw_dv;       /* 帧间位移 V（像素/帧，下正） */
extern volatile uint8_t vision_raw_aux_prediction;
extern volatile uint8_t vision_raw_has_uv;   /* 最近一帧是否带帧间运动量 */

/* 请求 MaixCAM 识别原料区指定颜色物料：[66][02][color][CHK][77]
   color=1红 2黄 3深蓝 4绿 5黑 6浅蓝；原工程 raw_zone_watch(c) 的等价实现 */
void BSP_VISION_RawWatch(uint8_t color);
/* 颜色 1~6 时只接受带对应颜色标记的回复。0 恢复旧协议兼容。 */
void BSP_VISION_ExpectRawColor(uint8_t color);
extern volatile uint8_t vis_dbg_raw_requested_color, vis_dbg_raw_reply_color;
extern volatile uint32_t vis_dbg_raw_color_rejects;
/* 请求追踪指定颜色，并要求回传帧间运动量（13 字节帧：dx,dy,du,dv） */
void BSP_VISION_RawWatchV(uint8_t color);
void BSP_VISION_RequestStage3(uint8_t color);
/* 原有 0x0F 单目标协议，仅在追料断流时使用，保留目标偏差和陀螺仪。 */
void BSP_VISION_RequestStage3Single(uint8_t color);
extern volatile uint32_t vis_stage3_partial, vis_stage3_bad, vis_stage3_wrong;
extern volatile uint8_t vis_stage3_mode, vis_dbg_camera_ready;
extern uint8_t vision_stage3_new, vision_stage3_found, vision_stage3_gyro_valid;
extern int16_t vision_stage3_dx, vision_stage3_dy;
extern uint16_t vision_stage3_gyro_cdeg_s;
extern uint32_t vision_stage3_rx_ms;

/* Stage-three observations at capture time, with the requested target first
   when found. Up to three current detections share the same capture pose. */
#define VISION_STAGE3_OBJECTS 3U
typedef struct {
    int16_t dx, dy;
    uint8_t color, size_px;
} vision_stage3_object_t;
extern vision_stage3_object_t vision_stage3_objects[VISION_STAGE3_OBJECTS];
extern uint8_t vision_stage3_count;
extern uint32_t vision_stage3_capture_ms;
/* 帧间运动量是否可用（最近一帧是否为带运动量的 13 字节帧） */
uint8_t BSP_VISION_HasUV(void);
void BSP_VISION_Idle(void);

#endif /* __BSP_VISION_H */
