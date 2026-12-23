/* MCU-only search. Neither a host waypoint stream nor the radar path service
   is used. The only fixed inputs are field geometry, work poses and posts. */
#include "v7_nav.h"
#include <math.h>
#include <string.h>

Posts v7_map;
wp_t route[V7_CAP];
unsigned v7_len;
volatile uint32_t v7_blocked,v7_visited;
volatile unsigned v7_plans;
volatile unsigned v7_plan_error;
volatile uint32_t v7_leg_detail;

#include "v7_config.h"
const unsigned v7_point_mode=V7_CENTER_ONLY;
/* Both profiles share orthogonal lanes. Edge lanes share the calibrated
   approach line so no transverse adjustment is needed at a station. */
static const float Xs[]={V7_STORE_X,-480,0,480,V7_SCAN_X};
static const float Ys[]={V7_PROC_Y,-480,0,480,V7_RAW_Y};
volatile int v7_zones[2]={V7_OBSTACLE_ZONE_A,V7_OBSTACLE_ZONE_B};
int v7_work(int z)
{
    return z==0 || z==2 || z==4 || z==10 || z==14 || z==22;
}
static uint32_t closed;
void v7_reset_recovery(void){closed=0;}
void v7_avoid(int z)
{
    if (z>=0 && z<25 && !v7_work(z)) closed|=1UL<<z;
}
/* Single producer publishes complete confirmed observations, count last.
   Only the navigation task mutates the active map, after stopping. */
static volatile Point reports[V7_POSTS];
static volatile unsigned published;
static unsigned applied;
static int fixture[2];
static uint8_t configured;
int v7_changed(void)
{
    return published!=applied ||
           (configured && (fixture[0]!=v7_zones[0] || fixture[1]!=v7_zones[1]));
}
static Point reference(int z)
{
    int b=z/5;
    int row=(b&1)?4-z%5:z%5;
    if (V7_CENTER_ONLY) return (Point){(2-b)*480.f,(row-2)*480.f};
    return (Point){Xs[4-b],Ys[row]};
}
#define FIXED_MASK ((1UL<<6)|(1UL<<8)|(1UL<<16)|(1UL<<18))

/* Retain the application input entry even in the build without a UART producer. */
#if defined(__GNUC__)
#define V7_INPUTS __attribute__((section(".text.v7_inputs")))
#else
#define V7_INPUTS
#endif
V7_INPUTS int v7_report_post(int z,float x,float y)
{
    if (z < -1 || z>=25) return -1;
    Point p=z<0?(Point){x,y}:reference(z);
    z=v7_zone(p.x,p.y);
    if (z<0) return -1;
    if (v7_work(z) || (FIXED_MASK & (1UL<<z))) return 0;
    unsigned n=published;
    if (n>V7_POSTS) return -2;
    for (unsigned i=0;i<n;i++) {
        float dx=p.x-reports[i].x,dy=p.y-reports[i].y;
        if (dx*dx+dy*dy<=45.f*45.f) return 0;
    }
    if (n==V7_POSTS) {published=n+1;return -2;}
    reports[n]=p;
    published=n+1;
    return 1;
}
V7_INPUTS void v7_fixture(void)
{
    fixture[0]=v7_zones[0];fixture[1]=v7_zones[1];configured=1;
    const unsigned rev=v7_map.rev;
    if (!rev) v7_reset_recovery();
    v7_blocked=closed|FIXED_MASK;
    applied=published;
    memset(&v7_map,0,sizeof v7_map);
    for (unsigned i=0;i<2;i++) {
        int z=fixture[i];
        if (z==-1 || (i && z==fixture[0])) continue;
        if (z<0 || z>24) {v7_map.overflow=1;return;}
        if (v7_work(z)) continue;
        v7_blocked|=1UL<<z;
        v7_map.p[v7_map.n++]=reference(z);
    }
    for (unsigned i=0;i<applied;i++) {
        if (v7_map.n>=V7_POSTS) {v7_map.overflow=1;return;}
        Point p=reports[i];
        int z=v7_zone(p.x,p.y);
        if (z<0) {v7_map.overflow=1;return;}
        v7_blocked|=1UL<<z;
        v7_map.p[v7_map.n++]=p;
    }
    v7_map.rev=rev+1;
}
static const float walls[][4]={
    {-650,-650,-200,-200},{200,-650,650,-200},
    {-650,200,-200,650},{200,200,650,650},
    {-1200,-290,-1050,290},{-290,-1200,290,-1050},{-250,1115,250,1200}
};
static const int station[]={2,14,10,22,4};
/* A station is active only during its own task, not on a pass through it.
   The camera/QR task can read this single aligned word from another task. */
static volatile unsigned local_phase;
void v7_station_work(unsigned phase)
{
    local_phase=(phase>=2 && phase<=5)?phase:0;
}
static const struct { float x,y; int h; } goal[]={
    {V7_SCAN_X,V7_SCAN_Y,V7_SCAN_H},{V7_RAW_X,V7_RAW_Y,V7_RAW_H},
    {V7_PROC_X,V7_PROC_Y,V7_PROC_H},{V7_STORE_X,V7_STORE_Y,V7_STORE_H},
    {START_X_MM,START_Y_MM,1}
};
static int cell(float x,float y)
{
    if (!(fabsf(x)<=1200 && fabsf(y)<=1200)) return -1;
    int col=(int)((x+1200)/480), row=(int)((y+1200)/480);
    return (col>4?4:col)+5*(row>4?4:row);
}
static int zone(int k)
{
    int b=4-k%5;
    return 5*b+((b&1)?4-k/5:k/5);
}
int v7_zone(float x,float y)
{
    int k=cell(x,y);
    return k<0?-1:zone(k);
}
static float sq(float a){return a*a;}
static float gap(float p,float a,float b){return p<a?a-p:p>b?p-b:0.f;}
int v7_clear(float x,float y,float X,float Y,int h,int spin)
{
    return v7_live_clear(x,y,X,Y,h,spin,spin?90.f:0.f);
}
static float half_extent(float a,float b,float s)
{
    return fminf(sqrtf(a*a+b*b)+V7_MARGIN,a+fmaxf(V7_MARGIN,2.f+s*b));
}
float v7_bay_y(float error)
{
    float s=sinf(fminf(fabsf(error),90.f)*.01745329252f);
    return fminf(START_Y_MM,1200.f-half_extent(V7_LENGTH/2.f,V7_WIDTH/2.f,s));
}
static const float bay_line=V7_RAW_Y;
static int launch_geometry(int h,float x,float y,float X,float Y)
{
    /* Allow a paused first leg to finish only inside its original strip. */
    const float dx=START_X_MM-X,dy=START_Y_MM-Y;
    return V7_CENTER_ONLY && h==1 && X==V7_SCAN_X && (Y==bay_line || Y==960.f) &&
           x<=START_X_MM+5.f && y<=START_Y_MM+5.f && x>=X-3.f && y>=Y-3.f &&
           fabsf((x-X)*dy-(y-Y)*dx)<=7.1f*hypotf(dx,dy) &&
           v7_zone(x,y)==4 && v7_zone(X,Y)==4;
}
static int clear_box(float x,float y,float X,float Y,int h,int spin,float error,int exit_zone)
{
    if (!isfinite(error)) return 0;
    error=fabsf(error);
    /* A small trim near the raw table does not sweep an entire disk.
       Bound both the measured orientation and intermediate projections. */
    if (spin && error<=12.f && x==X && y==Y) spin=0;
    if (v7_map.n>V7_POSTS || cell(x,y)<0 || cell(X,Y)<0 ||
        (spin && (x!=X || y!=Y)) || v7_map.overflow) return 0;
    /* Check every crossed zone, also on merged legs and local recovery. */
    const int start=cell(x,y),end=cell(X,Y);
    int i0=start%5,i1=end%5,j0=start/5,j1=end/5;
    if (i0>i1) {int tmp=i0;i0=i1;i1=tmp;}
    if (j0>j1) {int tmp=j0;j0=j1;j1=tmp;}
    for (int j=j0;j<=j1;j++) for (int i=i0;i<=i1;i++)
        if (zone(i+5*j)!=exit_zone && (v7_blocked & (1UL<<zone(i+5*j)))) return 0;
    const float a=V7_LENGTH/2.f,b=V7_WIDTH/2.f;
    const float radius=sqrtf(a*a+b*b)+V7_MARGIN;
    /* For a large yaw offset use the circumscribed radius on both axes.
       This still checks the full translation, not just the start disk. */
    float s=sinf(fminf(error,90.f)*.01745329252f);
    float ex=spin?radius:((h&1)?half_extent(b,a,s):half_extent(a,b,s));
    float ey=spin?radius:((h&1)?half_extent(a,b,s):half_extent(b,a,s));
    float l=fminf(x,X)-ex,r=fmaxf(x,X)+ex,d=fminf(y,Y)-ey,u=fmaxf(y,Y)+ey;
    /* Field exclusion applies to the outer edge of the swept body,
       including turns and retreat. Do not inflate internal walls by 25 mm. */
    /* The measured home pose has only 5 mm to the top edge. Confine
       the exception to the two docking legs, including small yaw trims.
       Even there, the rotated body must remain fully on the field. */
    int dock=!spin && error<=6.f && h==1 && zone(start)==4 && zone(end)==4 &&
        (launch_geometry(h,x,y,X,Y) ||
         (fabsf(x-START_X_MM)<=8.f && fabsf(X-START_X_MM)<=8.f &&
          fminf(y,Y)>=bay_line-12.f) ||
         (fabsf(y-bay_line)<=12.f && fabsf(Y-bay_line)<=12.f &&
          fminf(x,X)>=V7_SCAN_X-8.f && fmaxf(x,X)<=START_X_MM+8.f));
    if (dock) {
        float c=cosf(error*.01745329252f);
        if (fmaxf(x,X)+b*c+a*s>1200.f || fmaxf(y,Y)+a*c+b*s>1200.f) return 0;
    } else if (l < -V7_FIELD_LIMIT || r>V7_FIELD_LIMIT || d < -V7_FIELD_LIMIT ||
        u>V7_FIELD_LIMIT) return 0;
    for (unsigned i=0;i<sizeof walls/sizeof walls[0];++i) {
        const float *w=walls[i];
        if (spin) {
            if (sq(gap(x,w[0],w[2]))+sq(gap(y,w[1],w[3]))<=sq(radius)) return 0;
        } else if (l<=w[2] && r>=w[0] && d<=w[3] && u>=w[1]) return 0;
    }
    for (unsigned i=0;i<v7_map.n;i++) {
        Point p=v7_map.p[i];
        if (v7_work(v7_zone(p.x,p.y))) continue;
        float dist=spin?sq(p.x-x)+sq(p.y-y):sq(gap(p.x,l,r))+sq(gap(p.y,d,u));
        if (dist<=sq(V7_POST_RADIUS+V7_POST_EXTRA+(spin?radius:0))) return 0;
    }
    return 1;
}
int v7_live_clear(float x,float y,float X,float Y,int h,int spin,float error)
{
    return (x==X || y==Y) && clear_box(x,y,X,Y,h,spin,error,-1);
}
/* Bounding box of a straight lane including the lateral feedback band. */
int v7_lane_clear(float x,float y,float X,float Y,int h,float error)
{
    return clear_box(x,y,X,Y,h,0,error,-1);
}
/* No remaining-leg search in the speed loop. Only a measured incursion
   or a new observation can interrupt an otherwise healthy straight. */
int v7_transit_point_ok(float x,float y,float yaw)
{
    int z=v7_zone(x,y);
    if (!isfinite(yaw) || z<0 || fabsf(x)>V7_FIELD_LIMIT || fabsf(y)>V7_FIELD_LIMIT ||
        (v7_blocked&(1UL<<z))) return 0;
    for (unsigned i=0;i<sizeof walls/sizeof walls[0];++i) {
        const float *w=walls[i];
        if (x>=w[0] && x<=w[2] && y>=w[1] && y<=w[3]) return 0;
        /* Emergency guard only at work boundaries; never steer on yaw
           noise. The preflight also tests every yellow block and turn. */
        if (i>=4 && x>=w[0]-215.f && x<=w[2]+215.f && y>=w[1]-215.f && y<=w[3]+215.f) {
            float c=fabsf(cosf(yaw)),s=fabsf(sinf(yaw));
            float ex=.5f*(V7_LENGTH*c+V7_WIDTH*s)+V7_MARGIN;
            float ey=.5f*(V7_WIDTH*c+V7_LENGTH*s)+V7_MARGIN;
            if (gap(x,w[0],w[2])<=ex && gap(y,w[1],w[3])<=ey) return 0;
        }
    }
    return 1;
}

/* The only oblique translation is the first descent inside 04.
   The return path and all station entries are strictly axial. */
int v7_launch_clear(int h,float x,float y,float X,float Y)
{
    return launch_geometry(h,x,y,X,Y) && v7_lane_clear(x,y,X,Y,h,0.f);
}

/* An escape is never a graph edge. Only the last uninterrupted measured
   straight can be retraced, and only to its immediately preceding cell. */
static struct {
    float start,goal,line,stop;
    int vertical,h,from,to,sign;
    unsigned rev;
} trace={.h=-1};
volatile unsigned v7_escaping,v7_escape_count;
Point v7_return_point;
void v7_trace_begin(float x,float y,float X,float Y,int h)
{
    trace.h=-1;
    if (h<0 || h>3 || cell(x,y)<0 || cell(X,Y)<0) return;
    int v=h&1;
    if ((v?x!=X:y!=Y) || (x==X && y==Y)) return;
    trace.h=h;trace.vertical=v;
    trace.start=v?y:x;trace.goal=v?Y:X;trace.line=v?x:y;
    trace.sign=trace.goal>trace.start?1:-1;
}
/* Use measured start and stop, not the previous route[] index: multiple
   tiles were merged, and that index may be two turns or several cells back. */
int v7_entered(float x,float y)
{
    int v=trace.vertical;
    return trace.h>=0 && cell(x,y)>=0 &&
           cell(x,y)!=cell(v?trace.line:trace.start,v?trace.start:trace.line);
}
int v7_escape_clear(float x,float y,float X,float Y,int h,float error)
{
    int v=trace.vertical;
    float a=v?y:x,b=v?Y:X;
    int z=v7_zone(x,y);
    if (h<0 || h!=trace.h || !isfinite(error) || fabsf(error)>1.5f ||
        v7_changed() || v7_map.rev!=trace.rev || v7_map.overflow ||
        (z!=trace.from && z!=trace.to) || v7_zone(X,Y)!=trace.to ||
        X!=v7_return_point.x || Y!=v7_return_point.y ||
        fabsf((v?x:y)-trace.line)>12.f ||
        (a-trace.stop)*trace.sign>2.f || (b-a)*trace.sign>8.f) return 0;
    /* Ignore only the starting cell's logical flag, never the post,
       wall, track boundary, or the other cell. Pad for yaw drift. */
    return clear_box(x,y,X,Y,h,0,1.5f,trace.from);
}
int v7_prepare_escape(float x,float y,float heading)
{
    int k=cell(x,y),v=trace.vertical;
    if (k<0 || trace.h<0 || !isfinite(heading) || v7_changed()) return -1;
    int z=zone(k);
    if (!(v7_blocked&(1UL<<z))) return 0;
    if (v7_work(z) || (FIXED_MASK&(1UL<<z))) return -1;
    float a=v?y:x;
    float error=remainderf(heading-90.f*trace.h,360.f);
    int idx=(v?k/5:k%5)-trace.sign;
    if (idx<0 || idx>4 || (a-trace.start)*trace.sign<1.f ||
        (a-trace.goal)*trace.sign>10.f || fabsf(error)>1.f) return -1;
    float b=V7_CENTER_ONLY?(idx-2)*480.f:(v?Ys[idx]:Xs[idx]);
    if ((b-trace.start)*trace.sign<0) b=trace.start;
    float X=v?x:b,Y=v?b:y;
    int prev=k-trace.sign*(v?5:1);
    if (cell(X,Y)!=prev || (a-b)*trace.sign<16.f ||
        (a-b)*trace.sign>900.f || (v7_blocked&(1UL<<zone(prev)))) return -1;
    trace.from=z;trace.to=zone(prev);trace.stop=a;trace.rev=v7_map.rev;
    v7_return_point=(Point){X,Y};
    return v7_escape_clear(x,y,X,Y,trace.h,error)?1:-1;
}

typedef struct {float x,y;int h;unsigned phase;} Pen;
static int emit(Pen *p,float x,float y,int h)
{
    if (x==p->x && y==p->y && h==p->h) return 1;
    const int spin=h!=p->h;
    if (v7_len>=V7_CAP || !v7_clear(p->x,p->y,x,y,h,spin)) return 0;
    wp_t w={x,y,90.f*h,0,0,spin,0,p->phase,spin?0:(x!=p->x?1:2)};
    route[v7_len++]=w;
    p->x=x;p->y=y;p->h=h;
    return 1;
}
/* Change heading in place before travelling across the current axis. */
static int straight(Pen *p,float x,float y)
{
    if (p->x==x && p->y==y) return 1;
    if ((x==p->x)!=(p->h&1)) {
        int h=x==p->x?(y>p->y?1:3):(x>p->x?0:2);
        if (!emit(p,p->x,p->y,h)) return 0;
    }
    return emit(p,x,y,p->h);
}

/* Orthogonal return, also used to start the comparison profile. */
static int bay(Pen *p,int entering)
{
    const Point node[]={
        {START_X_MM,START_Y_MM},{START_X_MM,bay_line},{V7_SCAN_X,bay_line}
    };
    int step=entering?-1:1;
    for(int i=entering?2:0;i!=(entering?0:2);i+=step) {
        Point u=node[i],v=node[i+step];
        if(v7_len>=V7_CAP || v7_zone(u.x,u.y)!=4 || v7_zone(v.x,v.y)!=4 ||
           fabsf(v.x-u.x)>75.f || !v7_clear(u.x,u.y,v.x,v.y,1,0)) return 0;
        route[v7_len++]=(wp_t){v.x,v.y,90,0,0,0,0,p->phase,u.x!=v.x?3:2};
        p->x=v.x;p->y=v.y;p->h=1;
    }
    return 1;
}
static int join(Pen *p,float x,float y,int yfirst)
{
    Pen orig=*p;
    unsigned n=v7_len;
    for (int k=0;k<2;k++) {
        if (straight(p,yfirst?p->x:x,yfirst?y:p->y) && straight(p,x,y) &&
            emit(p,x,y,orig.h)) return 1;
        v7_len=n;*p=orig;yfirst=!yfirst;
    }
    return 0;
}

/* Forward/reverse edges only. Every direction change needs a clear turn. */
static struct {uint32_t cost; int parent; uint8_t done;} state[100];
static int path[100];
static void relax(int from,int to,uint32_t penalty)
{
    uint32_t g=state[from].cost+penalty;
    if (g<state[to].cost) {state[to].cost=g;state[to].parent=from;}
}
/* Line up with the processing pose before entering the central lane.
   A 10 mm offset here avoids a separate 10 mm jog after a turn. Search
   and collision checks use the same shifted line. Keep the original
   centreline available if a measured post constrains the lane. */
static float lane_x(int col,float centre)
{
    return col==2?centre:Xs[col];
}
static int solve(int start,int end,float centre)
{
    for (int j=0;j<100;j++) {state[j].cost=UINT32_MAX;state[j].done=0;}
    state[start].cost=0;state[start].parent=-1;
    for (;;) {
        int k=-1;uint32_t best=UINT32_MAX;
        for (int j=0;j<100;j++) if (!state[j].done && state[j].cost<best) {
            k=j;best=state[j].cost;
        }
        if (k<0) return 0;
        if (k==end) break;
        state[k].done=1;
        int q=k/4,h=k%4,col=q%5,row=q/5;
        Point node={lane_x(col,centre),Ys[row]};
        float x=node.x,y=node.y;
        if (v7_clear(x,y,x,y,h,1)) {
            relax(k,4*q+((h+1)&3),380U);
            relax(k,4*q+((h+3)&3),380U);
        }
        for (int dir=0;dir<4;dir++) {
            if ((dir&1)!=(h&1)) continue;
            const int dx[]={1,0,-1,0},dy[]={0,1,0,-1};
            int i=col+dx[dir],j=row+dy[dir];
            if (i<0 || i>4 || j<0 || j>4) continue;
            int next=i+5*j,z=zone(next);
            if (v7_blocked&(1UL<<z)) continue;
            Point dest={lane_x(i,centre),Ys[j]};
            if (!v7_clear(x,y,dest.x,dest.y,h,0)) continue;
            unsigned mm=(unsigned)(fabsf(dest.x-x)+fabsf(dest.y-y));
            relax(k,4*next+h,mm+20U*(z==12)+5U*v7_work(z)+15U*(dir!=h));
        }
    }
    int n=0;
    for (int k=end;k>=0;k=state[k].parent) path[n++]=k;
    return n;
}
/* Move a whole through lane as a unit. A lane tied to an endpoint
   keeps its calibrated approach. Never add a lateral jog at a tile edge.
   The left/bottom gap is [-1050,-650]; pivot near a station needs more
   space than the half-width of this gap. */
static void centre_lane(unsigned first,float x,float y,int vertical)
{
    float old=vertical?Xs[0]:Ys[0];
    if (first>=v7_len || (vertical?x:y)<=-720.f ||
        (vertical?route[v7_len-1].x:route[v7_len-1].y)==old) return;
    float target=-850.f;
    for(unsigned i=first;i<v7_len;i++) {
        const wp_t *w=&route[i];
        if (w->spin && (vertical?w->x:w->y)==old &&
            fabsf(vertical?w->y:w->x)<300.f) return;
    }
    /* Simulate all affected straight segments and pivots before committing.
       The original verified route survives if an adjacent post forbids it. */
    float px=x,py=y;
    for(unsigned i=first;i<v7_len;i++) {
        const wp_t *w=&route[i];
        float X=vertical && w->x==old?target:w->x;
        float Y=!vertical && w->y==old?target:w->y;
        if ((X==target || Y==target || px==target || py==target) &&
            (!v7_clear(px,py,X,Y,(int)(w->th/90.f),w->spin) ||
             v7_zone(X,Y)!=v7_zone(w->x,w->y))) return;
        px=X;py=Y;
    }
    for(unsigned i=first;i<v7_len;i++) {
        float *axis=vertical?&route[i].x:&route[i].y;
        if (*axis==old) *axis=target;
    }
}
/* Keep a measured on-axis start. Do not double back to the middle
   of the same free tile merely to start driving along that line. */
static int on_first_line(Pen *p,int n,float X,float Y)
{
    if (!V7_CENTER_ONLY || n<2) return 0;
    int q=path[n-1]/4;
    int i=n-2;
    while (i>=0 && path[i]/4==q) --i;
    if (i<0) return 0;
    if (i<n-2 && !v7_clear(p->x,p->y,p->x,p->y,p->h,1)) return 0;
    int next=path[i]/4;
    if (next/5==q/5 && p->y==Y && v7_clear(p->x,Y,X,Y,p->h,0)) return 1;
    return next%5==q%5 && p->x==X && v7_clear(X,p->y,X,Y,p->h,0);
}

static int plan(float x,float y,float heading,unsigned phase,int repair)
{
    v7_plan_error=1;
    if (phase<2 || phase>6 || !isfinite(heading) || v7_map.overflow ||
        v7_map.n>V7_POSTS || goal[phase-2].h<0 || goal[phase-2].h>3) return 0;
    const unsigned before=v7_len;
    int a=cell(x,y),b=cell(goal[phase-2].x,goal[phase-2].y);
    if (a<0 || b<0 || zone(b)!=station[phase-2]) return 0;
    int hd=(int)lroundf(remainderf(heading,360.f)/90.f);
    /* Grid heading describes the next leg. The driver trims actual yaw
       separately and checks the measured swept footprint before moving. */
    Pen p={x,y,(hd+4)%4,phase};
    ++v7_plans;
    v7_blocked=closed|FIXED_MASK;
    for (unsigned i=0;i<v7_map.n;i++) {
        int z=v7_zone(v7_map.p[i].x,v7_map.p[i].y);
        if (z<0) return 0;
        if (v7_work(z)) continue;
        v7_blocked|=1UL<<z;
    }
    v7_plan_error=2;
    if (v7_blocked&((1UL<<zone(a))|(1UL<<zone(b)))) return 0;
    float tracking=0.f;
    float centre=Xs[2];
    if ((phase==4 || phase==5) && fabsf(V7_PROC_X-Xs[2])<=15.f) centre=V7_PROC_X;
    int n=solve(4*a+p.h,4*b+goal[phase-2].h,centre);
    if (!n && centre!=Xs[2]) {
        centre=Xs[2];
        n=solve(4*a+p.h,4*b+goal[phase-2].h,centre);
    }
    v7_plan_error=3;
    if (!n) goto bad;
    v7_plan_error=4;
    if (!repair && phase==2 && zone(a)==4 && fabsf(x-START_X_MM)<5 && fabsf(y-START_Y_MM)<5) {
        if (V7_CENTER_ONLY) {
            /* On a straight exit towards 03 join the column at the
               centre of 04. When turning towards 05 join the raw lane
               directly, eliminating an extra short shift and stop. */
            float Y=n>1 && path[n-2]/4!=a?960.f:bay_line;
            if (before || v7_len>=V7_CAP || p.h!=1 ||
                !v7_launch_clear(1,x,y,V7_SCAN_X,Y)) goto bad;
            route[v7_len++]=(wp_t){V7_SCAN_X,Y,90,0,0,0,0,phase,V7_LAUNCH};
            p.x=V7_SCAN_X;p.y=Y;
        } else if (!bay(&p,0)) goto bad;
    } else {
        float X=lane_x(a%5,centre),Y=Ys[a/5];
        /* Mid-leg stop: reconnect to the first straight with the existing
           tracking loop, never a sideways jog. Validate its entire band
           from measured OPS after straight segments have been merged. */
        int v=p.h&1;
        const float lateral=v?x:y;
        const float off=fabsf(lateral-(v?X:Y));
        /* The left and bottom through lanes run at -850, while the
           station approach lines use Xs[0] or Ys[0]. Accept either
           reference without widening the drift band on other roads. */
        int outer=(v?a%5:a/5)==0 && fabsf(lateral+850.f)<=35.f;
        if (repair && V7_CENTER_ONLY && off>=8.f && (off<=35.f || outer) &&
            ((n>1 && path[n-2]/4!=a) || fabsf(v?y-Y:x-X)>40.f)) {
            tracking=off;
            if (v) p.x=X; else p.y=Y;
        }
        if (fabsf(p.x-X)<8) p.x=X;
        if (fabsf(p.y-Y)<8) p.y=Y;
        if (!on_first_line(&p,n,X,Y) && !join(&p,X,Y,1)) goto bad;
    }
    v7_plan_error=5;
    v7_visited=1UL<<zone(a);
    for (int i=n-2;i>=0;i--) {
        int q=path[i]/4;
        v7_visited|=1UL<<zone(q);
        /* Spin at the measured point if already on the first line. */
        if (q==a && path[i+1]/4==a) {
            if (!emit(&p,p.x,p.y,path[i]%4)) goto bad;
        } else if (!emit(&p,lane_x(q%5,centre),Ys[q/5],path[i]%4)) goto bad;
    }
    v7_plan_error=6;
    if (phase==6) {
        if (!bay(&p,1)) goto bad;
    } else if (!join(&p,goal[phase-2].x,goal[phase-2].y,0)) goto bad;
    /* Erase redundant stops/backtracks only within a straight, already
       collision-checked chain. Never merge across a job or a turn. */
    unsigned out=before;
    for (unsigned i=before;i<v7_len;i++) {
        wp_t w=route[i];
        /* Collapse two adjacent quarter turns into one in-place reversal. */
        if (repair && out>before && w.spin && route[out-1].spin &&
            route[out-1].x==w.x && route[out-1].y==w.y &&
            fabsf(w.th-route[out-1].th)!=180.f) --out;
        if (out>before && (w.axis==1 || w.axis==2) && route[out-1].axis==w.axis && route[out-1].th==w.th) --out;
        float px=out==before?x:route[out-1].x,py=out==before?y:route[out-1].y;
        if (w.spin || w.x!=px || w.y!=py) route[out++]=w;
    }
    v7_len=out;
    if (v7_len==before) {
        /* Replanning exactly at a station still owes its job. */
        if (before>=V7_CAP || !v7_clear(x,y,x,y,p.h,0)) goto bad;
        route[v7_len++]=(wp_t){x,y,90.f*p.h,0,0,0,0,phase,1};
    }
    centre_lane(before,x,y,1);
    centre_lane(before,x,y,0);
    /* A map update can interrupt a pivot at any yaw. The new first
       edge determines which way to finish turning, never the old edge. */
    if (repair && !route[before].spin &&
        fabsf(remainderf(heading-route[before].th,360.f))>1.f) {
        float e=remainderf(heading-route[before].th,360.f);
        if (v7_len>=V7_CAP || !v7_live_clear(x,y,x,y,(hd+4)%4,1,e)) goto bad;
        for (unsigned j=v7_len;j>before;j--) route[j]=route[j-1];
        route[before]=(wp_t){x,y,route[before+1].th,0,0,1,0,phase,0};
        ++v7_len;
    }
    /* Reject a mixed-axis route even if a future merge edits a vertex. */
    float lastx=x,lasty=y;
    for (unsigned i=before;i<v7_len;i++) {
        wp_t *w=&route[i];
        if (w->axis==V7_LAUNCH) {
            if (i || phase!=2 || !v7_launch_clear(1,lastx,lasty,w->x,w->y)) goto bad;
        } else if (repair && w->spin) {
            if (fabsf(w->x-lastx)>=8.f || fabsf(w->y-lasty)>=8.f ||
                !v7_live_clear(lastx,lasty,lastx,lasty,(int)(w->th/90.f),1,
                    i==before?remainderf(heading-w->th,360.f):90.f)) goto bad;
        } else if (tracking && !w->spin) {
            int h=(hd+4)%4;
            if (w->axis!=1+(h&1) || fabsf((h&1)?w->x-lastx:w->y-lasty)>tracking+.01f ||
                !v7_lane_clear(lastx,lasty,w->x,w->y,h,1.f)) goto bad;
            tracking=0.f;
        } else if (fabsf(w->x-lastx)>=8.f && fabsf(w->y-lasty)>=8.f) goto bad;
        lastx=w->x;lasty=w->y;
    }
    route[v7_len-1].dwell=phase!=6;
    v7_plan_error=0;
    return 1;
bad:
    v7_len=before;
    return 0;
}

int v7_append(float x,float y,float heading,unsigned phase)
{
    return plan(x,y,heading,phase,0);
}

int v7_repair(float x,float y,float heading,unsigned phase)
{
    return plan(x,y,heading,phase,1);
}

/* Local guard for station work. Commands use forward/left mm/s and rad/s. */
int v7_guard(float x,float y,float yaw,float f,float l,float w,float horizon)
{
    if (!isfinite(x) || !isfinite(y) || !isfinite(yaw) || !isfinite(f) ||
        !isfinite(l) || !isfinite(w) || !isfinite(horizon) || horizon<0.f) return 0;
    float c=cosf(yaw),s=sinf(yaw);
    float deg=yaw*57.2957795f;
    int h=(int)lroundf(remainderf(deg,360.f)/90.f);
    float e=fabsf(remainderf(deg,90.f))+fabsf(w)*horizon*57.2957795f;
    const float X=x+horizon*(c*f-s*l),Y=y+horizon*(s*f+c*l);
    const unsigned phase=local_phase;
    /* The job queues reports. Its return consumes them after stopping.
       Only the owning station cell is exempt, never a transit edge. */
    if (phase>=2 && phase<=5 && v7_zone(x,y)==station[phase-2])
        return v7_zone(X,Y)==station[phase-2];
    if (v7_changed()) return 0;
    return clear_box(x,y,X,Y,(h+4)%4,0,e,-1);
}
