/* One USB owner assembles sweeps. Only the original navigation task calls
   v7_report_post, at a plan boundary or during the current translation. */
#include "v7_lidar.h"
#if V7_LIVE_RADAR
#include "ops.h"
#include "Base_motor.h"
#include "stm32f4xx.h"
#include <math.h>
#include <string.h>

#define POINTS 768u
#define HISTORY 96u
#define RAD90 1.570796327f
#define TURN 6.283185307f
#define MIN_QUALITY 18u
#define ACQUIRE_MM 50.f
#define MATCH_MM 35.f
#define FRESH_MS 280u
#define CONFIRM_SWEEPS 2u
#define PLAN_SWEEPS 3u /* include sparse distant posts before the first route */
#define LANE_HALF_MM 150.f
volatile V7LidarStats v7_lidar_stats;
volatile uint8_t v7_lidar_enabled;
typedef struct {
    uint32_t seq, stamp, last;
    uint16_t expected, got;
    uint8_t active, prior, mounted;
    int16_t u,v;
    uint32_t pair_seq,pair_tick,window_ms;
    uint8_t pair_count,paired;
    uint8_t data[POINTS][5], seen[POINTS/8];
} Sweep;
static Sweep sweep[2];
typedef struct {float x,y,h;uint32_t t;} Pose;
static Pose history[HISTORY];
static unsigned samples;
static Pose still;
volatile uint32_t v7_result_pairs[2],v7_result_rejects[2],v7_result_used[2];
typedef struct {
    Point centre,last;
    uint32_t stamp;
    unsigned streak;
} Track;
static Track track[2][25];
/* A 50 mm post may only span one ray at four cells. Keep these candidates
   independent of live velocity/pose estimates, and independent per port. */
#define FAR_MM 950.f
typedef struct {
    Point sample,first,centre;
    uint32_t stamp;
    unsigned hits,pairs,strong,spread;
} Far;
static Far far_track[2][25];
static Point fixed[25]; /* published once per confirmed zone */
/* Keep the latest real cluster per port / zone across a stream restart.
   This also preserves evidence for SWD after the original view is cleared. */
volatile V7LidarCandidate v7_candidates[2][25];
volatile uint32_t v7_latest_zones[2];
static uint32_t confirmed,sent;
/* Publish one coherent sweep for each port. Never wait for the USB task
   in the motor loop. A preempted update can be read on the next tick. */
typedef struct {
    uint32_t version,stamp,visible;
    Point p[25];
    float vx,vy;
    unsigned speeds;
} View;
static View view[2];
static uint8_t plan_sweeps[2]; /* protected by each view version */
/* The raw centre for THIS sweep shares the view's publication lock.
   fixed[] contains the stationary references, never live observations. */
static struct {uint32_t mask; Point p[25];} live[2];
static uint32_t consumed[2],paired[2]; /* navigation task only */
#define FIX_MAX_AGE_MS 200u
#define PAIR_MS 40u

static struct {uint32_t stamp, rays;} bend[2];
#define BEND_CLEAR_MM 320.f
static void no_coverage(unsigned i)
{
    __atomic_store_n(&bend[i].rays,0U,__ATOMIC_RELEASE);
}

static uint16_t get16(const uint8_t *d){return d[0]|((uint16_t)d[1]<<8);}
static uint32_t get32(const uint8_t *d){return get16(d)|((uint32_t)get16(d+2)<<16);}
static float norm2(float x,float y){return x*x+y*y;}
static float dist2(Point a,Point b){return norm2(a.x-b.x,a.y-b.y);}
static float wrap(float a){return remainderf(a,TURN);}

void v7_lidar_step(uint32_t now,float x,float y,float yaw)
{
    if(!isfinite(x) || !isfinite(y) || !isfinite(yaw))return;
    if(samples){
        unsigned dt=now-history[(samples-1)%HISTORY].t;
        if(dt<4u)return;
        if(dt>40u)samples=0;
    }
    if(!samples || norm2(x-still.x,y-still.y)>10.f*10.f || fabsf(wrap(yaw-still.h))>.012f)
        still=(Pose){x,y,yaw,now};
    history[samples++%HISTORY]=(Pose){x,y,yaw,now};
}

/* The protocol has a sweep frequency but no per-ray timestamps. Use
   midpoint OPS and keep a yaw envelope for an in-place navigation turn. */
static int at_time(uint32_t stamp,uint32_t now,Pose *out,float *arc)
{
    unsigned n=samples<HISTORY?samples:HISTORY;
    if(n<2 || now-stamp>FRESH_MS)return 0;
    Pose live=history[(samples-1)%HISTORY],p=live;
    if(now-live.t>30u)return 0;
    unsigned axis=v7_drive_axis;
    int pivot=v61_transit && !axis && !v7_escaping;
    float yaw_limit=!v7_escaping && (axis==1 || axis==2)?.065f:.025f;
    *arc=0.f;
    for(unsigned j=1;j<n;j++){
        Pose a=history[(samples-1-j)%HISTORY];
        float angle=fabsf(wrap(live.h-a.h));
        if(angle>yaw_limit){
            if(!pivot || angle>.65f)return 0;
            *arc=fmaxf(*arc,angle);
        }
        if((int32_t)(stamp-a.t)>=0){
            float k=(float)(stamp-a.t)/(float)(p.t-a.t);
            if(k>1.f)return 0;
            if(*arc && norm2(a.x-live.x,a.y-live.y)>25.f*25.f)return 0;
            *out=(Pose){a.x+(p.x-a.x)*k,a.y+(p.y-a.y)*k,a.h+wrap(p.h-a.h)*k,stamp};
            return 1;
        }
        p=a;
    }
    return 0;
}

/* Apply field tests in OPS, never in a module's stored reference frame.
   A pole must fit within the map including projection error at long range.
   Check the work cells AND the physical station strips extending past them. */
static int zone_of(Point p,float range)
{
    int z=v7_zone(p.x,p.y);
    if(z<0 || v7_work(z) || z==6 || z==8 || z==16 || z==18)return -1;
    float x=fabsf(p.x),y=fabsf(p.y);
    float margin=V7_POST_RADIUS+15.f+.025f*range;
    if(x+margin>1200.f || y+margin>1200.f)return -1;
    if((p.x<=-1050.f+margin && y<=290.f+margin) ||
       (p.y<=-1050.f+margin && x<=290.f+margin) ||
       (p.y>=1115.f-margin && x<=250.f+margin))return -1;
    if(x>=200.f-V7_POST_RADIUS && x<=650.f+V7_POST_RADIUS &&
       y>=200.f-V7_POST_RADIUS && y<=650.f+V7_POST_RADIUS)return -1;
    return z;
}

static void begin_view(View *v,uint32_t t)
{
    __atomic_fetch_add(&v->version,1,__ATOMIC_ACQ_REL);
    live[v-view].mask=0;
    v->visible=v->speeds=0;
    v->vx=v->vy=0.f;v->stamp=t;
}
static void end_view(View *v)
{
    __atomic_fetch_add(&v->version,1,__ATOMIC_RELEASE);
}
static void missed(unsigned i)
{
    no_coverage(i);
    begin_view(view+i,0);
    plan_sweeps[i]=0;
    v7_latest_zones[i]=0;
    memset(track[i],0,sizeof track[i]);
    memset(far_track[i],0,sizeof far_track[i]);
    end_view(view+i);
}
void v7_lidar_reset_link(unsigned i)
{
    if(i>=2)return;
    memset(sweep+i,0,sizeof sweep[i]);
    missed(i);
}
void v7_lidar_drop(unsigned i)
{
    if(i>=2)return;
    sweep[i].paired=sweep[i].active=0;
    missed(i);++v7_lidar_stats.dropped[i];
}
void v7_lidar_preview(void)
{
    if(!samples)return;
    Pose a=history[(samples-1)%HISTORY];
    v7_preview_compute(a.x,a.y,a.h,__atomic_load_n(&confirmed,__ATOMIC_ACQUIRE),fixed);
}
void v7_lidar_mount(unsigned i,int u,int v)
{
    if(i>=2)return;
    sweep[i].u=u;sweep[i].v=v;sweep[i].mounted=1;
}

/* Keep the first confirmed centre until MCU reset, including on USB recovery. */
static void remember(unsigned z,Point p)
{
    uint32_t bit=1UL<<z;
    uint32_t irq=__get_PRIMASK();
    __disable_irq();
    if(!(__atomic_load_n(&confirmed,__ATOMIC_RELAXED)&bit)){
        fixed[z]=p;
        v7_lidar_stats.confirmed=__atomic_fetch_or(&confirmed,bit,__ATOMIC_RELEASE)|bit;
    }
    __set_PRIMASK(irq);
}

static void candidate(unsigned i,int z,Point p,unsigned n,unsigned q,float span,float dx,float dy)
{
    /* A coherent, post-width point group is enough in a single complete
       sweep. For a pair, require stronger returns near the cell centre. */
    uint32_t now=view[i].stamp;
    V7LidarCandidate old=v7_candidates[i][z];
    v7_candidates[i][z]=(V7LidarCandidate){p,now,n,q,(uint8_t)(sqrtf(span)+.5f),dy,-dx};
    if (n<2) return;
    float x=remainderf(p.x,480.f), y=remainderf(p.y,480.f);
    if (span>=10.f*10.f && span<=62.f*62.f &&
        ((n>=3 && q>=24) || (q>=30 && norm2(x,y)<=110.f*110.f))) {
        remember(z,p);
        return;
    }
    /* Two weaker multi-ray hits may straddle a lost sweep. Only use them
       to block a zone, never for live odometry. */
    uint32_t dt=now-old.stamp;
    if (old.points>=2 && dt>=60U && dt<=1200U && dist2(p,old.xy)<=ACQUIRE_MM*ACQUIRE_MM)
        remember(z,(Point){.5f*(p.x+old.xy.x),.5f*(p.y+old.xy.y)});
}

static void observe(unsigned i,int z,Point p,uint32_t known)
{
    View *v=&view[i];
    Track *a=&track[i][z];
    uint32_t dt=v->stamp-a->stamp,bit=1UL<<z;
    /* A new post first establishes a reference. Reacquisition may use
       a single valid cluster, but never a prediction or a track average. */
    if((known&bit) && dist2(fixed[z],p)<=MATCH_MM*MATCH_MM){
        live[i].p[z]=p;
        live[i].mask|=bit;
    }
    if(!a->streak || dt<60u || dt>FRESH_MS || dist2(a->centre,p)>ACQUIRE_MM*ACQUIRE_MM){
        *a=(Track){p,p,v->stamp,1};
        return;
    }
    if(a->streak<4u)++a->streak;
    a->centre.x+=(p.x-a->centre.x)/a->streak;
    a->centre.y+=(p.y-a->centre.y)/a->streak;
    /* Publish a two-sweep match immediately, even between motor ticks.
       Use the original tighter gate and third sweep for velocity feedback. */
    if(a->streak>=CONFIRM_SWEEPS){
        if(!(known&bit))remember(z,a->centre);
        v->visible|=bit;
        v->p[z]=a->centre;
    }
    if(a->streak>=3u){
        /* With a stationary post, change in projected position equals the
           OPS velocity error over the scan interval. Use only consecutive
           observations of the same post, from the same physical port. */
        float scale=1000.f/dt;
        float vx=(a->last.x-p.x)*scale,vy=(a->last.y-p.y)*scale;
        if(dist2(fixed[z],p)<=MATCH_MM*MATCH_MM && norm2(vx,vy)<100.f*100.f){
            v->vx+=vx;v->vy+=vy;++v->speeds;
        }
    }
    a->last=p;a->stamp=v->stamp;
}

static void observe_far(unsigned i,unsigned z,uint32_t stamp,int pair,int strong)
{
    Far *f=&far_track[i][z];
    Point p=f->sample;
    unsigned dt=stamp-f->stamp;
    if(!f->hits || dt<60u || dt>380u || f->hits>=6 ||
       dist2(f->centre,p)>ACQUIRE_MM*ACQUIRE_MM){
        f->first=f->centre=p;
        f->hits=f->pairs=f->strong=f->spread=0;
    }
    f->stamp=stamp;
    f->hits++;
    f->pairs+=pair;
    f->strong+=strong;
    f->centre.x+=(p.x-f->centre.x)/f->hits;
    f->centre.y+=(p.y-f->centre.y)/f->hits;
    if(dist2(p,f->first)>=6.f*6.f)f->spread=1;
    /* A repeating isolated pixel alone does not establish a post. */
    if((f->hits>=2 && f->pairs && f->strong>=1) ||
       (f->hits>=3 && f->strong>=2 && f->spread))
        remember(z,f->centre);
}

/* Each port needs a complete, fresh sweep with usable returns. Combine
   evidence per direction across ports. Bits 0..3 count pairs beyond the
   bend, 4..7 veto near returns and 8..11 record individual distant rays. */
#define BEND_VALID (1U<<12)
static void coverage(unsigned i,const Sweep *s,const Pose *pose)
{
    float cx=i?V7_REAR_REF_X:START_X_MM,cy=i?V7_REAR_REF_Y:START_Y_MM;
    unsigned once=0,bits=0,near=0,valid=0;
    float c=pose?cosf(pose->h):0.f, sn=pose?sinf(pose->h):0.f;
    for(unsigned j=0;j<s->got;j++){
        const uint8_t *d=s->data[j];
        if(d[4]<MIN_QUALITY)continue;
        float f=(int16_t)get16(d+2)-1200.f-cy;
        float l=(int16_t)get16(d)+cx-1200.f;
        float rr=norm2(f,l);
        if(rr<185.f*185.f)continue;
        ++valid;
        /* Only an interpolated OPS pose may discard a near echo beyond
           the mat. During rotation retain every near veto. */
        if(pose && rr<480.f*480.f &&
           v7_zone(pose->x+c*f-sn*l,pose->y+sn*f+c*l)<0)continue;
        if(rr<BEND_CLEAR_MM*BEND_CLEAR_MM){no_coverage(i);return;}
        unsigned ray=0;
        if(fabsf(l)<=.40f*fabsf(f))ray=f>0.f?1U:4U;
        if(fabsf(f)<=.40f*fabsf(l))ray=l>0.f?2U:8U;
        if(rr<480.f*480.f)near|=ray;
        else {bits|=once&ray;once|=ray;}
    }
    no_coverage(i);
    if(valid<2U)return;
    bend[i].stamp=s->stamp;
    __atomic_store_n(&bend[i].rays,BEND_VALID|bits|(near<<4)|(once<<8),__ATOMIC_RELEASE);
}

static void cluster(unsigned i,Pose a,float arc)
{
    Sweep *s=&sweep[i];
    View *b=&view[i];
    float c=cosf(a.h-RAD90),sn=sinf(a.h-RAD90);
    float ca=cosf(arc),sa=sinf(arc);
    float cx=i?V7_REAR_REF_X:START_X_MM,cy=i?V7_REAR_REF_Y:START_Y_MM;
    uint32_t seen=0,far_seen=0,ambiguous=0,pairs=0,strong=0;
    uint32_t known=__atomic_load_n(&confirmed,__ATOMIC_ACQUIRE);
    uint32_t dt=a.t-b->stamp;
    begin_view(b,a.t);
    for(unsigned j=0;j<s->got;){
        int x=(int16_t)get16(s->data[j]),y=(int16_t)get16(s->data[j]+2);
        int l=x,r=x,d=y,t=y,sx=x,sy=y;
        unsigned q=s->data[j][4],first=j++;
        while(j<s->got){
            int u=(int16_t)get16(s->data[j]),v=(int16_t)get16(s->data[j]+2);
            if(norm2((float)x-u,(float)y-v)>65.f*65.f)break;
            x=u;y=v;sx+=x;sy+=y;
            if(x<l)l=x;
            if(x>r)r=x;
            if(y<d)d=y;
            if(y>t)t=y;
            if(s->data[j][4]<q)q=s->data[j][4];
            ++j;
        }
        unsigned n=j-first;
        float span=norm2(r-l,t-d);
        if(q<MIN_QUALITY || (n>1 && (span<6.f*6.f || span>65.f*65.f)))continue;
        float u=(float)sx/n,v=(float)sy/n;
        float du=u-s->u,dv=v-s->v,range=sqrtf(norm2(du,dv));
        if(range<65.f || (n==1 && range<FAR_MM))continue;
        float k=V7_POST_RADIUS/range;
        float dx=1200.f-u-k*du-cx,dy=v+k*dv-1200.f-cy;
        if(norm2(dx,dy)<185.f*185.f)continue;
        /* OPS at sweep midpoint + yaw-rotated displacement from the
           calibrated centre of the car to the centre of the post. */
        Point p={a.x+c*dx-sn*dy,a.y+sn*dx+c*dy};
        int z=zone_of(p,range);
        if(z<0)continue;
        if(arc>0.f){
            /* During pivoting a wide bearing uncertainty must not put a
               single return in the adjacent aisle or beyond the map. */
            float rx=p.x-a.x,ry=p.y-a.y;
            Point lo={a.x+ca*rx+sa*ry,a.y+ca*ry-sa*rx};
            Point hi={a.x+ca*rx-sa*ry,a.y+ca*ry+sa*rx};
            if(zone_of(lo,range)!=z || zone_of(hi,range)!=z)continue;
        }
        uint32_t bit=1UL<<z;
        if(range>=FAR_MM && !(known&bit)){
            ambiguous|=far_seen&bit;
            far_seen|=bit;
            far_track[i][z].sample=p;
            if(n>1)pairs|=bit;
            if(q>=24)strong|=bit;
        }
        if(n==1) {
            if(!(seen&bit))candidate(i,z,p,n,q,span,dx,dy);
            continue;
        }
        candidate(i,z,p,n,q,span,dx,dy);
        if(seen&bit)continue;
        seen|=bit;
        ++v7_lidar_stats.cloud[i];
        observe(i,z,p,known);
    }
    for(unsigned z=0;z<25;++z){
        uint32_t bit=1UL<<z;
        if(!(seen&bit))track[i][z].streak=0;
        if(ambiguous&bit)far_track[i][z].hits=0;
        else if(far_seen&bit)observe_far(i,z,a.t,!!(pairs&bit),!!(strong&bit));
    }
    /* A clear field is valid data too. Count complete, pose-matched
       sweeps, never HELLOs, partial scans or a previous job's views. */
    if(dt<60u || dt>FRESH_MS)plan_sweeps[i]=0;
    if(plan_sweeps[i]<PLAN_SWEEPS)++plan_sweeps[i];
    v7_latest_zones[i]=seen|far_seen;
    end_view(b);
}

/* Each port delivers GRID before RESULT. The grid belongs to the radar's
   calibration frame. Transform the associated CENTRE (no radius offset)
   to OPS before assigning a moving car's world zone. Never use a 14-scan
   position as an instantaneous measurement for wheel or yaw correction. */
static void result(unsigned i,const uint8_t *d,unsigned n,uint32_t now)
{
    Sweep *s=&sweep[i];
    unsigned count=s->pair_count;
    if(!s->paired || n<8 || get32(d)!=s->pair_seq || now-s->pair_tick>120U ||
       d[4]!=14 || d[5]>1 || d[6] || d[7]!=count || n!=8+8*count){
        s->paired=0;
        ++v7_result_rejects[i];return;
    }
    s->paired=0;
    ++v7_result_pairs[i];
    if(!samples)return;
    Pose a=history[(samples-1)%HISTORY];
    if(now-a.t>30U)return;
    float c=cosf(a.h-RAD90),sn=sinf(a.h-RAD90);
    float cx=i?V7_REAR_REF_X:START_X_MM,cy=i?V7_REAR_REF_Y:START_Y_MM;
    for(unsigned j=0;j<count;j++){
        const uint8_t *b=d+8+8*j;
        if(b[4]<3 || b[4]>14 || b[5]<40 || b[5]>100 || !get16(b+6))continue;
        float u=(int16_t)get16(b),v=(int16_t)get16(b+2);
        float dx=1200.f-u-cx,dy=v-1200.f-cy;
        float range=sqrtf(norm2(u-s->u,v-s->v));
        if(range<65.f || norm2(dx,dy)<185.f*185.f)continue;
        Point p={a.x+c*dx-sn*dy,a.y+sn*dx+c*dy};
        int z=zone_of(p,range);
        if(z<0)continue;
        V7LidarCandidate m=v7_candidates[i][z];
        if(m.points && now-m.stamp<=FRESH_MS && dist2(m.xy,p)<=65.f*65.f){
            /* Motion can smear the batch centre. Prefer the timestamped ray. */
            p=m.xy;
        }else if(now-still.t>=s->window_ms && b[4]>=7 && b[5]>=60){
            v7_candidates[i][z]=(V7LidarCandidate){p,a.t,get16(b+6),b[5],0,dy,-dx};
        }else continue;
        remember(z,p);
        ++v7_result_used[i];
    }
}

void v7_lidar_frame(unsigned i,const link_message_t *m,uint32_t now)
{
    if(i>=2 || !v7_lidar_enabled || !sweep[i].mounted)return;
    Sweep *s=&sweep[i];
    const uint8_t *d=m->payload;
    unsigned n=m->payload_length;
    if(n<4)return;
    uint32_t seq=get32(d);
    switch(m->type) {
    case LINK_EVT_OBSTACLE_GRID:
        s->paired=0;
        if(n<5 || n!=5u+d[4] || d[4]>27 || !s->prior || seq!=s->last ||
           s->active || now-s->stamp>FRESH_MS){++v7_result_rejects[i];return;}
        for(unsigned j=5;j<n;j++)if(d[j]>24 && d[j]!=255){++v7_result_rejects[i];return;}
        s->pair_tick=now;s->pair_seq=seq;s->pair_count=d[4];s->paired=1;
        return;
    case LINK_EVT_RESULT:result(i,d,n,now);return;
    case LINK_EVT_SCAN_BEGIN: {
        s->paired=s->active=0;
        if(n!=14 || get16(d+10)>POINTS)goto bad;
        if(s->prior && (int32_t)(seq-s->last)<=0)return;
        if(s->prior && seq-s->last!=1u)missed(i);
        unsigned f=get16(d+8);
        if(f<20 || f>200)f=60;
        s->window_ms=140000u/f;
        s->stamp=now-5000u/f;
        s->seq=seq;s->expected=get16(d+10);s->got=0;
        memset(s->seen,0,sizeof s->seen);s->active=1;
        return;
    }
    case LINK_EVT_SCAN_POINTS:
        if(!s->active)return;
        if(n<7 || n!=7u+5u*d[6] || seq!=s->seq || get16(d+4)+d[6]>s->expected)goto bad;
        for(unsigned k=0;k<d[6];++k){
            unsigned j=get16(d+4)+k,bit=1u<<(j&7);
            const uint8_t *point=d+7+5*k;
            if(s->seen[j/8]&bit){
                if(memcmp(point,s->data[j],5))goto bad;
            } else {
                s->seen[j/8]|=bit;memcpy(s->data[j],point,5);++s->got;
            }
        }
        return;
    case LINK_EVT_SCAN_END: {
        if(!s->active || n!=9 || seq!=s->seq || d[6] || get16(d+4)!=s->expected ||
           s->got!=s->expected)goto bad;
        s->active=0;s->last=seq;s->prior=1;
        ++v7_lidar_stats.scans[i];
        Pose a;
        float arc;
        if(!at_time(s->stamp,now,&a,&arc)){
            missed(i);++v7_lidar_stats.dropped[i];return;
        }
        coverage(i,s,&a);
        cluster(i,a,arc);
        return;
    }
    default:return;
    }
bad:
    v7_lidar_drop(i);
}

static int report(unsigned z,Point p)
{
    uint32_t bit=1UL<<z;
    if(sent&bit)return 0;
    int rc=v7_report_post(-1,p.x,p.y);
    if(rc>=0){sent|=bit;v7_lidar_stats.published=sent;}
    return rc==1;
}

/* The USB producer only records evidence. MapTask alone publishes it.
   A confirmed post survives a lost view and a change of direction. */
static uint32_t pending_zones(void)
{
    return __atomic_load_n(&confirmed,__ATOMIC_ACQUIRE)&~sent;
}

int v7_lidar_corner_clear(float radius,int turn,uint32_t now)
{
    if(!v7_lidar_enabled || !radius || v7_changed())return 0;
    /* An occupied exit vetoes a proposed arc. During the arc, pass the
       actual confirmed centre to the same stop/recovery path as a straight. */
    uint32_t danger=pending_zones()&v7_bend_zones;
    if(danger){
        if(!turn){
            unsigned z=__builtin_ctz(danger);
            if(report(z,fixed[z]))++v7_lidar_stats.alerts;
        }
        return 0;
    }
    unsigned rays=0,singles=0,need=radius>0.f?1U:4U;
    if(turn)need|=(turn>0)==(radius>0.f)?2U:8U;
    for(unsigned i=0;i<2;i++){
        unsigned mask=__atomic_load_n(&bend[i].rays,__ATOMIC_ACQUIRE);
        if(!(mask&BEND_VALID) || ((mask>>4)&need) || now-bend[i].stamp>FRESH_MS)return 0;
        rays|=(mask&15U)|(singles&(mask>>8));
        singles|=(mask>>8)&15U;
    }
    if((rays&need)!=need)return 0;
    Point here={ops_x,ops_y};
    for(unsigned j=0;j<v7_map.n;j++)
        if(dist2(here,v7_map.p[j])<BEND_CLEAR_MM*BEND_CLEAR_MM)return 0;
    uint32_t mask=__atomic_load_n(&confirmed,__ATOMIC_ACQUIRE);
    while(mask){
        unsigned z=__builtin_ctz(mask);
        if(dist2(here,fixed[z])<BEND_CLEAR_MM*BEND_CLEAR_MM)return 0;
        mask&=mask-1;
    }
    return 1;
}

int v7_lidar_sync(void)
{
    uint32_t mask=pending_zones();
    if(!mask)return 0;
    /* A side return in our own cell must not trap the planner at a pivot.
       Keep it pending until we leave, or it becomes a direct threat below. */
    int here=v7_zone(ops_x,ops_y);
    if(here>=0)mask&=~(1UL<<here);
    int changed=0;
    while(mask){
        unsigned z=__builtin_ctz(mask);
        changed|=report(z,fixed[z]);
        mask&=mask-1;
    }
    return changed;
}

static int stable(View *v,uint32_t version)
{
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    return version==__atomic_load_n(&v->version,__ATOMIC_RELAXED);
}

int v7_lidar_plan_ready(uint32_t now)
{
    if(!v7_lidar_enabled)return 0;
    for(unsigned i=0;i<2;i++){
        View *v=&view[i];
        uint32_t ver=__atomic_load_n(&v->version,__ATOMIC_ACQUIRE);
        if((ver&1u) || plan_sweeps[i]<PLAN_SWEEPS ||
           now-v->stamp>FRESH_MS || !stable(v,ver))return 0;
    }
    return 1;
}

/* Both observations and references are in map coordinates. The cloud
   was already projected using the interpolated pose at the sweep time.
   Fit the small rigid transform from measured posts to their references
   and apply it at the current position, not at the old sweep position. */
int v7_lidar_fix(uint32_t now,uint32_t leg_start,V7PoseDelta *delta)
{
    *delta=(V7PoseDelta){0};
    if(!v7_lidar_enabled || !(v7_drive_axis==1 || v7_drive_axis==2 ||
                             v7_drive_axis==V7_LAUNCH))return 0;
    uint32_t ver[2],stamp[2],bits[2]={0},eligible[2]={0},used=0;
    for(unsigned i=0;i<2;i++){
        View *v=&view[i];
        ver[i]=__atomic_load_n(&v->version,__ATOMIC_ACQUIRE);
        stamp[i]=v->stamp;
        if(!(ver[i]&1u) && now-stamp[i]<=FIX_MAX_AGE_MS &&
           now-stamp[i]<=now-leg_start){
            eligible[i]=live[i].mask;
            if(ver[i]!=consumed[i]) bits[i]=eligible[i];
        }
    }
    if(!(bits[0]|bits[1]))return 0;
    unsigned recent=(!bits[1] || (bits[0] && now-stamp[0]<=now-stamp[1]))?0:1;
    unsigned other=1-recent;
    /* CH344 deliveries need not share a control tick. A previous single
       match from the opposite port may complete one angular baseline.
       Its translation has already been used and is never applied again. */
    int companion=0;
    if(stamp[recent]-stamp[other]>PAIR_MS){
        bits[other]=0;
    }else if(!bits[other] && !(bits[recent]&(bits[recent]-1)) &&
             ver[other]!=paired[other] && (eligible[other]&~bits[recent])){
        bits[other]=eligible[other];
        companion=1;
    }
    Point anchor={0},reference={0};
    Point src={0},dst={0};
    float dot=0.f,cross=0.f,spread=0.f;
    unsigned n=0;
    for(unsigned k=0;k<2;k++){
        unsigned i=recent^k;
        uint32_t mask=bits[i]&~used;
        used|=mask;
        while(mask){
            unsigned z=__builtin_ctz(mask);
            Point p=live[i].p[z],q=fixed[z];
            if(!n){anchor=p;reference=q;}
            /* Centred sums with online means avoid subtracting large
               map-coordinate squares for nearly coincident posts. */
            float x=p.x-src.x,y=p.y-src.y;
            float scale=1.f/(++n);
            src.x+=scale*x;src.y+=scale*y;
            dst.x+=scale*(q.x-dst.x);dst.y+=scale*(q.y-dst.y);
            dot+=x*(q.x-dst.x)+y*(q.y-dst.y);
            cross+=x*(q.y-dst.y)-y*(q.x-dst.x);
            spread+=x*(p.x-src.x)+y*(p.y-src.y);
            mask&=mask-1;
        }
    }
    for(unsigned i=0;i<2;i++)if(bits[i] && !stable(&view[i],ver[i]))return 0;
    for(unsigned i=0;i<2;i++)if(bits[i]){
        consumed[i]=ver[i];
        if(n>=2)paired[i]=ver[i];
    }
    /* A single post cannot independently determine yaw. Retain the IMU
       angle also when the posts are too close together to resolve it. */
    float a=0.f;
    if(n>=2 && spread>=45000.f && dot>0.f){
        float angle=atan2f(cross,dot);
        if(fabsf(angle)<=.035f){
            a=angle;
            ++v7_lidar_stats.yaw_fixes;
        }
    }
    if(companion){src=anchor;dst=reference;}
    float s=sinf(a),c=cosf(a)-1.f;
    float x=ops_x-src.x,y=ops_y-src.y;
    float dx=dst.x-src.x+c*x-s*y,dy=dst.y-src.y+s*x+c*y;
    float gain=fminf(n>1 && !companion?.22f:.12f,2.f/fmaxf(.001f,hypotf(dx,dy)));
    delta->x=dx*gain;delta->y=dy*gain;
    delta->yaw=fmaxf(-.0026f,fminf(.0026f,.16f*a));
    v7_lidar_stats.fix_zones=used;
    v7_lidar_stats.fix_stamp=now;
    v7_lidar_stats.dx_mm=delta->x;v7_lidar_stats.dy_mm=delta->y;
    v7_lidar_stats.dyaw_rad=delta->yaw;
    ++v7_lidar_stats.fixes;
    return 1;
}

/* ux,uy follow actual travel, including reverse. Also check cells the
   current straight will enter. Leave side streets for the next plan. */
void v7_lidar_front(float ux,float uy,float remaining,uint32_t now)
{
    if(!v7_lidar_enabled || !(remaining>0.f))return;
    float x=ops_x,y=ops_y;
    /* Also test confirmed centres between sweeps. A turn, lost frame or
       USB scheduling gap can replace the live view before this tick. */
    for(unsigned i=0;i<=2;i++){
        View *v=i<2?&view[i]:NULL;
        uint32_t ver=v?__atomic_load_n(&v->version,__ATOMIC_ACQUIRE):0;
        if(v && ((ver&1u) || now-v->stamp>FRESH_MS))continue;
        uint32_t mask=v?(v->visible&~sent):pending_zones();
        while(mask){
            unsigned z=__builtin_ctz(mask);
            Point p=v?v->p[z]:fixed[z];
            if(v && !stable(v,ver))break;
            float dx=p.x-x,dy=p.y-y,along=dx*ux+dy*uy;
            int ahead=along<=remaining && fabsf(dx*uy-dy*ux)<=LANE_HALF_MM;
            unsigned axis=v7_drive_axis;
            if(!v7_escaping && ((axis==1 && fabsf(ux)>.95f) ||
                                (axis==2 && fabsf(uy)>.95f))){
                /* All cells on this signed segment, including the entire
                   end cell. In the current cell only block a direct threat. */
                int cell=axis==1?v7_zone(p.x,v7_track_offset):v7_zone(v7_track_offset,p.y);
                int end=axis==1?v7_zone(x+copysignf(remaining,ux),v7_track_offset):
                                v7_zone(v7_track_offset,y+copysignf(remaining,uy));
                float d=axis==1?dx*copysignf(1.f,ux):dy*copysignf(1.f,uy);
                if((int)z!=v7_zone(x,y))
                    ahead=cell==(int)z && d>0.f && (d<=remaining || end==(int)z);
            }
            if(along>0.f && ahead){
                /* Preserve a front observation across a turn or USB pause. */
                if(v)remember(z,p);
                if(report(z,fixed[z]))++v7_lidar_stats.alerts;
            }
            mask&=mask-1;
        }
    }
}

/* A small measurement contribution to the original speed PI. No setpoint,
   OPS, yaw, motor feedback state, path, or motor command is written here. */
float v7_lidar_speed(float ux,float uy,uint32_t now)
{
    float dv=0.f;
    unsigned n=0;
    if(v7_lidar_enabled && (v7_drive_axis==1 || v7_drive_axis==2)){
        for(unsigned i=0;i<2;++i){
            View *v=&view[i];
            uint32_t ver=__atomic_load_n(&v->version,__ATOMIC_ACQUIRE);
            if((ver&1u) || now-v->stamp>FIX_MAX_AGE_MS)continue;
            unsigned count=v->speeds;
            float delta=v->vx*ux+v->vy*uy;
            if(count && stable(v,ver)){n+=count;dv+=delta;}
        }
    }
    if(n)++v7_lidar_stats.speed_samples;
    float adjusted=n?.10f*dv/n:0.f;
    v7_lidar_stats.speed_delta=adjusted;
    return adjusted;
}
#endif
