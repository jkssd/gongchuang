/* One USB owner assembles sweeps. Only the original navigation task calls
   v7_report_post, at a plan boundary or during the current translation. */
#include "v7_lidar.h"
#if V7_LIVE_RADAR
#include "ops.h"
#include "stm32f4xx.h"
#include <math.h>
#include <string.h>

#define POINTS 768u
#define HISTORY 96u
#define RAD90 1.570796327f
#define TURN 6.283185307f
#define MIN_QUALITY 24u
#define MATCH_MM 35.f
#define FRESH_MS 280u
#define LANE_HALF_MM 150.f
volatile V7LidarStats v7_lidar_stats;
volatile uint8_t v7_lidar_enabled;
typedef struct {
    uint32_t seq, stamp, last;
    uint16_t expected, got;
    uint8_t active, prior, mounted;
    int16_t u,v;
    uint8_t data[POINTS][5], seen[POINTS/8];
} Sweep;
static Sweep sweep[2];
typedef struct {float x,y,h;uint32_t t;} Pose;
static Pose history[HISTORY];
static unsigned samples;
typedef struct {
    Point centre,last;
    uint32_t stamp;
    unsigned streak,dense;
} Track;
static Track track[2][25];
static Point fixed[25]; /* published once per confirmed zone */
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
/* The raw centre for THIS sweep shares the view's publication lock.
   fixed[] contains the stationary references, never live observations. */
static struct {uint32_t mask; Point p[25];} live[2];
static uint32_t consumed[2],paired[2]; /* navigation task only */
#define FIX_MAX_AGE_MS 200u
#define PAIR_MS 40u
/* Body-frame evidence for rolling turns only. No projection of a rotating
   scan into the obstacle map. Missing coverage never means free space. */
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
    history[samples++%HISTORY]=(Pose){x,y,yaw,now};
}

/* Interpolate the OPS pose at the middle of this sweep. Discard scans
   straddling an in-place turn, a gap or an incomplete pose history. */
static int at_time(uint32_t stamp,uint32_t now,Pose *out)
{
    unsigned n=samples<HISTORY?samples:HISTORY;
    if(n<2 || now-stamp>FRESH_MS)return 0;
    Pose live=history[(samples-1)%HISTORY],p=live;
    if(now-live.t>30u)return 0;
    for(unsigned j=1;j<n;j++){
        Pose a=history[(samples-1-j)%HISTORY];
        if(fabsf(wrap(live.h-a.h))>.025f)return 0;
        if((int32_t)(stamp-a.t)>=0){
            float k=(float)(stamp-a.t)/(float)(p.t-a.t);
            if(k>1.f)return 0;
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
    begin_view(view+i,0);
    memset(track[i],0,sizeof track[i]);
    end_view(view+i);
}
void v7_lidar_reset_link(unsigned i)
{
    if(i>=2)return;
    no_coverage(i);
    memset(sweep+i,0,sizeof sweep[i]);
    missed(i);
}
/* The USB owner has reset both links. Preserve only confirmed zones
   and the set already committed to navigation across a stationary job. */
void v7_lidar_new_leg(void)
{
    samples=0;
    v7_lidar_stats.speed_delta=0.f;
}
void v7_lidar_mount(unsigned i,int u,int v)
{
    if(i>=2)return;
    sweep[i].u=u;sweep[i].v=v;sweep[i].mounted=1;
}

/* MapTask can confirm a dense front pair while the USB task is
   publishing a third scan. Keep the first confirmed centre until MCU reset. */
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

static void observe(unsigned i,int z,Point p,unsigned dense)
{
    View *v=&view[i];
    Track *a=&track[i][z];
    uint32_t dt=v->stamp-a->stamp,bit=1UL<<z;
    uint32_t known=__atomic_load_n(&confirmed,__ATOMIC_ACQUIRE);
    /* A new post first establishes a reference. Reacquisition may use
       a single valid cluster, but never a prediction or a track average. */
    if((known&bit) && dist2(fixed[z],p)<=MATCH_MM*MATCH_MM){
        live[i].p[z]=p;
        live[i].mask|=bit;
    }
    if(!a->streak || dt<60u || dt>FRESH_MS || dist2(a->centre,p)>MATCH_MM*MATCH_MM){
        *a=(Track){p,p,v->stamp,1,dense};
        return;
    }
    if(a->streak<4u)++a->streak;
    a->centre.x+=(p.x-a->centre.x)/a->streak;
    a->centre.y+=(p.y-a->centre.y)/a->streak;
    /* Two dense sweeps can interrupt an occupied straight. Side and rear
       observations always need three sweeps before entering the next plan. */
    if(a->streak>=3u || (dense && a->dense)){
        v->visible|=bit;
        v->p[z]=a->centre;
    }
    if(a->streak>=3u){
        if(!(known&bit))remember(z,a->centre);
        /* With a stationary post, change in projected position equals the
           OPS velocity error over the scan interval. Use only consecutive
           observations of the same post, from the same physical port. */
        float scale=1000.f/dt;
        float vx=(a->last.x-p.x)*scale,vy=(a->last.y-p.y)*scale;
        if(dist2(fixed[z],p)<=MATCH_MM*MATCH_MM && norm2(vx,vy)<100.f*100.f){
            v->vx+=vx;v->vy+=vy;++v->speeds;
        }
    }
    a->dense=dense;a->last=p;a->stamp=v->stamp;
}

static void cluster(unsigned i,Pose a)
{
    Sweep *s=&sweep[i];
    View *b=&view[i];
    float c=cosf(a.h-RAD90),sn=sinf(a.h-RAD90);
    float cx=i?V7_REAR_REF_X:START_X_MM,cy=i?V7_REAR_REF_Y:START_Y_MM;
    uint32_t seen=0;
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
        if(n<2 || q<MIN_QUALITY || span<6.f*6.f || span>65.f*65.f)continue;
        float u=(float)sx/n,v=(float)sy/n;
        float du=u-s->u,dv=v-s->v,range=sqrtf(norm2(du,dv));
        if(range<65.f)continue;
        float k=V7_POST_RADIUS/range;
        float dx=1200.f-u-k*du-cx,dy=v+k*dv-1200.f-cy;
        if(norm2(dx,dy)<185.f*185.f)continue;
        Point p={a.x+c*dx-sn*dy,a.y+sn*dx+c*dy};
        int z=zone_of(p,range);
        if(z<0 || (seen&(1UL<<z)))continue;
        seen|=1UL<<z;
        ++v7_lidar_stats.cloud[i];
        observe(i,z,p,n>=3 && q>=30u);
    }
    for(unsigned z=0;z<25;++z)if(!(seen&(1UL<<z)))track[i][z].streak=0;
    end_view(b);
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
int v7_lidar_corner_clear(float radius,int turn,uint32_t now)
{
    if(!v7_lidar_enabled || !radius || v7_changed())return 0;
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

/* Only complete SCAN_BEGIN / POINTS / END sweeps are evidence. The
   module's multi-turn RESULT and grid messages cannot add a post. */
void v7_lidar_frame(unsigned i,const link_message_t *m,uint32_t now)
{
    if(i>=2 || !v7_lidar_enabled || !sweep[i].mounted)return;
    Sweep *s=&sweep[i];
    const uint8_t *d=m->payload;
    unsigned n=m->payload_length;
    if(n<4)return;
    uint32_t seq=get32(d);
    switch(m->type) {
    case LINK_EVT_SCAN_BEGIN: {
        s->active=0;
        if(n!=14 || get16(d+10)>POINTS)goto bad;
        if(s->prior && (int32_t)(seq-s->last)<=0)return;
        if(s->prior && seq-s->last!=1u){no_coverage(i);missed(i);}
        unsigned f=get16(d+8);
        s->stamp=now-((f>=20 && f<=200)?5000u/f:83u);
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
        int located=at_time(s->stamp,now,&a);
        coverage(i,s,located?&a:NULL);
        if(!located){
            missed(i);++v7_lidar_stats.dropped[i];return;
        }
        cluster(i,a);
        return;
    }
    default:return;
    }
bad:
    no_coverage(i);s->active=0;missed(i);++v7_lidar_stats.dropped[i];
}

static int report(unsigned z,Point p)
{
    uint32_t bit=1UL<<z;
    if(sent&bit)return 0;
    int rc=v7_report_post(-1,p.x,p.y);
    if(rc>=0){sent|=bit;v7_lidar_stats.published=sent;}
    return rc==1;
}

/* Called only when already stopped at an original planning boundary. */
void v7_lidar_sync(void)
{
    uint32_t mask=__atomic_load_n(&confirmed,__ATOMIC_ACQUIRE)&~sent;
    while(mask){
        unsigned z=__builtin_ctz(mask);
        report(z,fixed[z]);
        mask&=mask-1;
    }
}

static int stable(View *v,uint32_t version)
{
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    return version==__atomic_load_n(&v->version,__ATOMIC_RELAXED);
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

/* ux,uy are the actual travel unit vector, including reverse. A post behind, to the side or past this endpoint cannot brake. */
void v7_lidar_front(float ux,float uy,float remaining,uint32_t now)
{
    if(!v7_lidar_enabled || !(remaining>0.f))return;
    float x=ops_x,y=ops_y;
    for(unsigned i=0;i<2;i++){
        View *v=&view[i];
        uint32_t ver=__atomic_load_n(&v->version,__ATOMIC_ACQUIRE);
        if((ver&1u) || now-v->stamp>FRESH_MS)continue;
        uint32_t mask=v->visible&~sent;
        while(mask){
            unsigned z=__builtin_ctz(mask);
            Point p=v->p[z];
            if(!stable(v,ver))break;
            float dx=p.x-x,dy=p.y-y,along=dx*ux+dy*uy;
            if(along>0.f && along<=remaining && fabsf(dx*uy-dy*ux)<=LANE_HALF_MM){
                /* Two dense scans ahead may trigger avoidance before the
                   third sweep. Save that position even if we turn away. */
                remember(z,p);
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
