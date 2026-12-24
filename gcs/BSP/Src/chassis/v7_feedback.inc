#include "v7_lidar.h"
/* X42D / Emm_V5, UART5, 921600. One addressed position query in a
   velocity command's existing 5 ms service interval. Never wait for RX.
   The older 0x29 X42S bench reader uses another scale and is not called. */
typedef struct {
    int32_t raw[4];
    uint32_t tick[4],first,valid_at;
    float wheel[4],x,y,yaw;
    unsigned seeded,mask,good;
} WheelWindow;
static WheelWindow od;
static uint8_t wheel_rx[32],wheel_tx[]={0,0x36,0x6b};
static unsigned slot;
volatile uint32_t v7_motor_frames,v7_motor_rejects,v7_motor_groups;
volatile float v7_motor_x,v7_motor_y,v7_motor_vx,v7_motor_vy;
volatile float v7_ops_speed,v7_speed_trim;
volatile unsigned v7_wheel_fused;

static void reset_wheels(void)
{
    memset(&od,0,sizeof od);
    v7_motor_x=ops_x;v7_motor_y=ops_y;
    slot=0;v7_wheel_fused=0;
}

static void wheel_reject(void)
{
    ++v7_motor_rejects;
    od.mask=od.good=0;v7_wheel_fused=0;
}

/* Signed multi-turn magnitude, big endian. Only use complete consecutive
   groups. Compare velocities over the same interval, not cumulative totals. */
void v7_wheel_sample(unsigned i,int32_t count,uint32_t now)
{
    if (i>3) return;
    ++v7_motor_frames;
    uint32_t elapsed=now-od.tick[i];
    int64_t ticks=(int64_t)count-od.raw[i];
    od.tick[i]=now;od.raw[i]=count;
    unsigned bit=1U<<i;
    if (!(od.seeded&bit)) {
        od.seeded|=bit;
        if (i==3) {od.x=ops_x;od.y=ops_y;od.yaw=ops_jiao;od.first=now;}
        return;
    }
    float mm=(float)ticks*(wheel_perim/65536.f)*(i&1?-1.f:1.f);
    if (elapsed<12U || elapsed>55U || fabsf(mm)>1.45f*elapsed+1.5f ||
        od.mask!=bit-1U) {wheel_reject();return;}
    od.wheel[i]=mm*1000.f/elapsed;
    od.mask|=bit;
    if (i!=3) return;
    od.mask=0;
    uint32_t span=now-od.first;
    float old_x=od.x,old_y=od.y,old_yaw=od.yaw;
    od.x=ops_x;od.y=ops_y;od.yaw=ops_jiao;od.first=now;
    if (span<12U || span>55U || !ops_pose_fresh() || !isfinite(ops_jiao)) {
        wheel_reject();v7_motor_x=ops_x;v7_motor_y=ops_y;return;
    }
    float dt=.001f*span;
    float a=od.wheel[0],b=od.wheel[1],c=od.wheel[2],d=od.wheel[3];
    float f=.25f*(a+b+c+d),l=.25f*(-a+b+c-d);
    float w=.25f*(-a+b-c+d)/wheel_base;
    float angle=remainderf(ops_jiao-old_yaw,2.f*pi);
    float mid=old_yaw+.5f*angle;
    float vx=f*cosf(mid)-l*sinf(mid),vy=f*sinf(mid)+l*cosf(mid);
    float dx=vx*dt-(ops_x-old_x),dy=vy*dt-(ops_y-old_y);
    /* Do not manufacture motion with spinning wheels on a stalled base.
       Out-of-phase acceleration, slip and sign errors also fail closed. */
    if (!(hypotf(dx,dy)<1.2f+dt*85.f && fabsf(w*dt-angle)<.016f &&
          fabsf(a+b-c-d)<400.f && hypotf(ops_x-old_x,ops_y-old_y)>.35f)) {
        wheel_reject();v7_motor_x=ops_x;v7_motor_y=ops_y;return;
    }
    v7_motor_vx=vx;v7_motor_vy=vy;
    v7_motor_x+=vx*dt;v7_motor_y+=vy*dt;
    od.valid_at=now;++v7_motor_groups;
    if (od.good<3) ++od.good;
    if (od.good>=3) {
        /* Correct only this interval's displacement. Cap the influence
           of wheel slip; the measurement wheels remain the main source. */
        float k=fminf(.15f,.30f/fmaxf(.001f,hypotf(dx,dy)));
        ops_x+=dx*k;ops_y+=dy*k;
        od.x=ops_x;od.y=ops_y;
        v7_wheel_fused=1;
    }
}

static int wheel_decode(unsigned i,const uint8_t *p,unsigned len,uint32_t now)
{
    for (unsigned j=0;j+8<=len;j++) {
        const uint8_t *q=p+j;
        if (q[0]!=motor_addr[i] || q[1]!=0x36 || q[2]>1 || q[3]>127 || q[7]!=0x6b) continue;
        int32_t pos=(int32_t)(((uint32_t)q[3]<<24)|((uint32_t)q[4]<<16)|((uint32_t)q[5]<<8)|q[6]);
        v7_wheel_sample(i,q[2]?-pos:pos,now);
        return 1;
    }
    return 0;
}

static void wheel_service(void)
{
    if (!huart5.hdmarx || V7_OPS_CALIBRATION) {base_pose_delay(5);return;}
    const uint32_t start=HAL_GetTick();
    base_pose_delay(2);
    uint32_t stamp=HAL_GetTick();
    int armed=0;
    if (stamp-start<4U && v613_nav_reason==NAV_OK && !v7_changed() &&
        MotorUart_TryWheel()) {
        if (huart5.gState==HAL_UART_STATE_READY && huart5.RxState==HAL_UART_STATE_READY) {
            __HAL_UART_CLEAR_OREFLAG(&huart5);
            wheel_tx[0]=motor_addr[slot];
            if (HAL_UART_Receive_DMA(&huart5,wheel_rx,sizeof wheel_rx)==HAL_OK) {
                armed=HAL_UART_Transmit_DMA(&huart5,wheel_tx,sizeof wheel_tx)==HAL_OK;
                if (!armed) HAL_UART_AbortReceive(&huart5);
            }
        }
        MotorUart_Unlock(&huart5);
    }
    uint32_t elapsed=HAL_GetTick()-start;
    if (elapsed<5U) base_pose_delay(5U-elapsed);
    if (armed) {
        unsigned len=sizeof wheel_rx-__HAL_DMA_GET_COUNTER(huart5.hdmarx);
        int ok=huart5.ErrorCode==HAL_UART_ERROR_NONE && len<=sizeof wheel_rx;
        HAL_UART_AbortReceive(&huart5);
        if (!ok || HAL_GetTick()-stamp>7U || !wheel_decode(slot,wheel_rx,len,stamp)) wheel_reject();
    } else wheel_reject();
    slot=(slot+1U)&3U;
}

/* 20 ms difference window suppresses encoder quantisation. The velocity
   PI trims the ramp, never asks for motion after crossing the goal line. */
typedef struct {
    float x,y,speed,bias,trim;
    uint32_t stamp;
} VelocityLoop;

#if V7_LIVE_RADAR
/* Changing map coordinates is not motion. Move the speed and encoder
   baselines by exactly the same delta. Never flush a pending wheel read. */
static float fuse_live_posts(VelocityLoop *loop,uint32_t now,uint32_t start)
{
    V7PoseDelta d;
    if (!v7_lidar_fix(now,start,&d)) return 0.f;
    ops_map_shift(d.x,d.y,d.yaw);
    od.x+=d.x;od.y+=d.y;od.yaw+=d.yaw;
    v7_motor_x+=d.x;v7_motor_y+=d.y;
    loop->x+=d.x;loop->y+=d.y;
    float degrees=d.yaw*57.2957795f;
    if (d.yaw!=0.f) {
        head0=ang_norm(head0+degrees);
        last_heading_offset=head0;
        fused_heading=ops_jiao;
    }
    return degrees;
}
#endif

static float speed_control(VelocityLoop *loop,float v,float ux,float uy,float rem,uint32_t now)
{
    uint32_t ms=now-loop->stamp;
    if (ms>=20U) {
        float dt=.001f*ms;
        float measured=((ops_x-loop->x)*ux+(ops_y-loop->y)*uy)/dt;
        loop->x=ops_x;loop->y=ops_y;loop->stamp=now;
        if (now-od.valid_at>40U) v7_wheel_fused=0;
        if (v7_wheel_fused) {
            float motor=v7_motor_vx*ux+v7_motor_vy*uy;
            if (fabsf(motor-measured)<100.f) measured+=.15f*(motor-measured);
        }
#if V7_LIVE_RADAR
        /* A velocity correction belongs to one fresh measurement window,
           never to the whole lifetime of a remembered or missing post. */
        if (v7_lidar_stats.fixes && now-v7_lidar_stats.fix_stamp<ms)
            measured+=v7_lidar_speed(ux,uy,now);
        else v7_lidar_stats.speed_delta=0.f;
#endif
        if (ms>65U || !(fabsf(measured)<1550.f)) {
            loop->bias=loop->trim=loop->speed=0;
        } else {
            loop->speed+=dt/(dt+.020f)*(measured-loop->speed);
            float error=v-loop->speed;
            if (v>100.f && rem>130.f && fabsf(error)<160.f)
                loop->bias=bound_sym(loop->bias+error*dt*1.4f,45.f);
            else loop->bias*=.8f;
            loop->trim=bound_sym(.28f*error+loop->bias,90.f);
        }
        v7_ops_speed=loop->speed;
    }
    /* No positive boost into the stopping zone. */
    v7_speed_trim=bound_sym(rem<100.f?fminf(0.f,loop->trim):loop->trim,.15f*v);
    return v+v7_speed_trim;
}
