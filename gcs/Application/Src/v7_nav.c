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

#include "v7_config.h"
static const float Xs[]={-830,-480,0,480,930}, Ys[]={-830,-480,0,480,875};
volatile int v7_zones[2]={V7_OBSTACLE_ZONE_A,V7_OBSTACLE_ZONE_B};
void v7_fixture(void)
{
    memset(&v7_map,0,sizeof v7_map);
    for (unsigned i=0;i<2;i++) {
        int z=v7_zones[i];
        if (z==-1 || (i && z==v7_zones[0])) continue;
        if (z<0 || z>24) {v7_map.overflow=1;return;}
        int b=z/5;
        v7_map.p[v7_map.n++]=(Point){Xs[4-b],Ys[(b&1)?4-z%5:z%5]};
    }
    v7_map.rev++;
}
static const float walls[][4]={
    {-650,-650,-200,-200},{200,-650,650,-200},
    {-650,200,-200,650},{200,200,650,650},
    {-1200,-290,-1050,290},{-290,-1200,290,-1050},{-250,1115,250,1200}
};
static const struct { float x,y; int h; } goal[]={
    {960,0,1},{124,925,2},{10,-790,0},{-810,48,3},{START_X_MM,START_Y_MM,1}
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
static int clear_box(float x,float y,float X,float Y,int h,int spin,float error)
{
    if (!isfinite(error)) return 0;
    error=fabsf(error);
    /* A small trim near the raw table does not sweep an entire disk.
       Bound both the measured orientation and intermediate projections. */
    if (spin && error<=12.f && x==X && y==Y) spin=0;
    if (cell(x,y)<0 || cell(X,Y)<0 ||
        (spin && (x!=X || y!=Y)) || v7_map.overflow) return 0;
    const float a=V7_LENGTH/2.f,b=V7_WIDTH/2.f;
    const float radius=sqrtf(a*a+b*b)+V7_MARGIN;
    /* For a large yaw offset use the circumscribed radius on both axes.
       This still checks the full translation, not just the start disk. */
    float s=sinf(fminf(error,90.f)*.01745329252f);
    float ex=spin?radius:((h&1)?half_extent(b,a,s):half_extent(a,b,s));
    float ey=spin?radius:((h&1)?half_extent(a,b,s):half_extent(b,a,s));
    float l=fminf(x,X)-ex,r=fmaxf(x,X)+ex,d=fminf(y,Y)-ey,u=fmaxf(y,Y)+ey;
    /* Bay 1 touches the upper margin. An existing overhang may only
       decrease, on a straight exit into the clear part of this same bay. */
    int leaving = !spin && h==1 && x==X && Y<y && Y+ey<=1200.f &&
                  zone(cell(x,y))==4 && zone(cell(X,Y))==4;
    if (l < -1200 || r>1200 || d < -1200 || (u>1200 && !leaving)) return 0;
    for (unsigned i=0;i<sizeof walls/sizeof walls[0];++i) {
        const float *w=walls[i];
        if (spin) {
            if (sq(gap(x,w[0],w[2]))+sq(gap(y,w[1],w[3]))<=sq(radius)) return 0;
        } else if (l<=w[2] && r>=w[0] && d<=w[3] && u>=w[1]) return 0;
    }
    for (unsigned i=0;i<v7_map.n;i++) {
        Point p=v7_map.p[i];
        float dist=spin?sq(p.x-x)+sq(p.y-y):sq(gap(p.x,l,r))+sq(gap(p.y,d,u));
        if (dist<=sq(V7_POST_RADIUS+V7_POST_EXTRA+(spin?radius:0))) return 0;
    }
    return 1;
}
int v7_live_clear(float x,float y,float X,float Y,int h,int spin,float error)
{
    return (x==X || y==Y) && clear_box(x,y,X,Y,h,spin,error);
}
/* Bounding box of a straight lane including the lateral feedback band. */
int v7_lane_clear(float x,float y,float X,float Y,int h,float error)
{
    return clear_box(x,y,X,Y,h,0,error);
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
static int join(Pen *p,float x,float y,int yfirst)
{
    Pen orig=*p;
    unsigned n=v7_len;
    for (int k=0;k<2;k++) {
        if (emit(p,yfirst?p->x:x,yfirst?y:p->y,p->h) && emit(p,x,y,p->h)) return 1;
        v7_len=n;*p=orig;yfirst=!yfirst;
    }
    return 0;
}

/* 25 cells x 4 headings. Penalties are lexicographic for the 5x5 field.
   90-degree turns, adjacent steps, centre usage, work-zone usage, reverse. */
static struct {uint32_t cost; int parent; uint8_t done;} state[100];
static int path[100];
static void relax(int from,int to,uint32_t penalty)
{
    uint32_t g=state[from].cost+penalty;
    if (g<state[to].cost) {state[to].cost=g;state[to].parent=from;}
}
static int solve(int start,int end)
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
        float x=Xs[col],y=Ys[row];
        if (v7_clear(x,y,x,y,h,1)) {
            relax(k,4*q+((h+1)&3),10000000U);
            relax(k,4*q+((h+3)&3),10000000U);
        }
        for (int sign=-1;sign<=1;sign+=2) {
            int i=col+(h&1?0:sign),j=row+(h&1?sign:0);
            if (i<0 || i>4 || j<0 || j>4) continue;
            if (!(h&1) && sign>0 && h!=0) continue; /* east always nose first */
            int next=i+5*j,z=zone(next);
            if (v7_blocked&(1UL<<z)) continue;
            if (!v7_clear(x,y,Xs[i],Ys[j],h,0)) continue;
            int work=(z==2 || z==14 || z==10 || z==22 || z==4 || z==0);
            int reverse=((h==0 || h==1)?sign<0:sign>0);
            relax(k,4*next+h,100000U+10000U*(z==12)+100U*work+reverse);
        }
    }
    int n=0;
    for (int k=end;k>=0;k=state[k].parent) path[n++]=k;
    return n;
}
int v7_append(float x,float y,float heading,unsigned phase)
{
    v7_plan_error=1;
    if (phase<2 || phase>6 || !isfinite(heading) || v7_map.overflow) return 0;
    const unsigned before=v7_len;
    int a=cell(x,y),b=cell(goal[phase-2].x,goal[phase-2].y);
    if (a<0 || b<0) return 0;
    int hd=(int)lroundf(remainderf(heading,360.f)/90.f);
    /* Grid heading describes the next leg. The driver trims actual yaw
       separately and checks the measured swept footprint before moving. */
    Pen p={x,y,(hd+4)%4,phase};
    ++v7_plans;
    v7_blocked=(1UL<<6)|(1UL<<8)|(1UL<<16)|(1UL<<18);
    for (unsigned i=0;i<v7_map.n;i++) {
        int z=v7_zone(v7_map.p[i].x,v7_map.p[i].y);
        if (z<0) return 0;
        v7_blocked|=1UL<<z;
    }
    v7_plan_error=2;
    if (v7_blocked&((1UL<<zone(a))|(1UL<<zone(b)))) return 0;
    int n=solve(4*a+p.h,4*b+goal[phase-2].h);
    v7_plan_error=3;
    if (!n) goto bad;
    v7_plan_error=4;
    if (!join(&p,Xs[a%5],Ys[a/5],1)) goto bad;
    v7_plan_error=5;
    v7_visited=1UL<<zone(a);
    for (int i=n-2;i>=0;i--) {
        int q=path[i]/4;
        v7_visited|=1UL<<zone(q);
        if (i && path[i+1]%4==path[i]%4 && path[i-1]%4==path[i]%4) continue;
        if (!emit(&p,Xs[q%5],Ys[q/5],path[i]%4)) goto bad;
    }
    v7_plan_error=6;
    if (!join(&p,goal[phase-2].x,goal[phase-2].y,0)) goto bad;
    /* Erase redundant stops/backtracks only within a straight, already
       collision-checked chain. Never merge across a job or a turn. */
    unsigned out=before;
    for (unsigned i=before;i<v7_len;i++) {
        wp_t w=route[i];
        if (out>before && w.axis && route[out-1].axis==w.axis) --out;
        float px=out==before?x:route[out-1].x,py=out==before?y:route[out-1].y;
        if (w.spin || w.x!=px || w.y!=py) route[out++]=w;
    }
    v7_len=out;
    if (v7_len==before) goto bad;
    route[v7_len-1].dwell=phase!=6;
    v7_plan_error=0;
    return 1;
bad:
    v7_len=before;
    return 0;
}
