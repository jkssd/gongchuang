#ifndef V7_LIDAR_H
#define V7_LIDAR_H
#include "v7_config.h"
#include "v7_nav.h"
#include "link_protocol.h"

#define V7_LIVE_RADAR (!V7_MANUAL_OBSTACLES && !V7_OPS_CALIBRATION && !V7_USB_RADAR_BENCH && !V7_RADAR_BENCH)
#if V7_LIVE_RADAR
/* Each module has already projected the rays using its saved heading.
   Both car references are at +90 degrees, in different starting bays. */
#define V7_FRONT_NODE 2U
#define V7_REAR_NODE  1U
#define V7_FRONT_ZONE 1U
#define V7_REAR_ZONE  2U
#define V7_REAR_REF_X 1035.f
#define V7_REAR_REF_Y (-1042.5f)
typedef struct {
    uint32_t scans[2], dropped[2], cloud[2], confirmed, published, alerts, speed_samples;
    float speed_delta;
    uint32_t fixes, yaw_fixes, fix_stamp, fix_zones;
    float dx_mm,dy_mm,dyaw_rad;
} V7LidarStats;
/* Latest measured positions by CH344 port and serpentine zone. xy uses
   OPS map mm. Body offsets are forward/left from the OPS reference. */
typedef struct {
    Point xy;
    uint32_t stamp;
    uint16_t points;
    uint8_t quality, span_mm;
    float forward_mm,left_mm;
} V7LidarCandidate;
extern volatile V7LidarCandidate v7_candidates[2][25];
extern volatile uint32_t v7_latest_zones[2];
extern volatile V7LidarStats v7_lidar_stats;
extern volatile uint8_t v7_lidar_enabled;
void v7_lidar_reset_link(unsigned port);
void v7_lidar_preview(void);
void v7_lidar_drop(unsigned port);
extern volatile uint32_t v7_result_pairs[2],v7_result_rejects[2],v7_result_used[2];
void v7_lidar_frame(unsigned port,const link_message_t *m,uint32_t now);
void v7_lidar_mount(unsigned port,int u,int v);
void v7_lidar_step(uint32_t now,float x,float y,float yaw);
int v7_lidar_plan_ready(uint32_t now);
int v7_lidar_corner_clear(float radius,int turn,uint32_t now);
int v7_lidar_sync(void); /* Newly published zones at a route handoff. */
void v7_lidar_front(float ux,float uy,float remaining,uint32_t now);
typedef struct {float x,y,yaw;} V7PoseDelta;
int v7_lidar_fix(uint32_t now,uint32_t leg_start,V7PoseDelta *delta);
float v7_lidar_speed(float ux,float uy,uint32_t now);
#else
static inline int v7_lidar_sync(void) { return 0; }
static inline int v7_lidar_corner_clear(float radius,int turn,uint32_t now)
{
    (void)turn;(void)now;
    return V7_MANUAL_OBSTACLES && radius!=0.f && !v7_changed() &&
           !(v7_bend_zones&v7_blocked);
}
#define v7_lidar_front(ux,uy,rem,now) ((void)0)
#define v7_lidar_speed(ux,uy,now) (0.f)
#endif
#endif
