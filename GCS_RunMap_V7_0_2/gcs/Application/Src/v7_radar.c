/* Qiming protocol 6. A private decoder and independent transaction per UART.
   Only the radar task owns the two links, candidates, locks and preview. */
#include "v7_radar.h"
#include "v7_config.h"
#include <math.h>
#include <string.h>
Radar v7_radar[2];
typedef struct {Point p;uint32_t seq,time;unsigned source;} Candidate;
static Candidate pending[2*V7_POSTS];
static uint16_t le16(const uint8_t *b){return b[0]|(uint16_t)b[1]<<8;}
static uint32_t le32(const uint8_t *b){return le16(b)|(uint32_t)le16(b+2)<<16;}
static float d2(Point a,Point b){float x=a.x-b.x,y=a.y-b.y;return x*x+y*y;}
static void observe(Radar *r,Point p)
{
    if (v7_zone(p.x,p.y)<0 || v7_work(v7_zone(p.x,p.y))) return;
    for (unsigned i=0;i<v7_map.n;i++) if (d2(p,v7_map.p[i])<=45*45) return;
    Candidate *slot=0;
    for (unsigned i=0;i<2*V7_POSTS;i++) {
        Candidate *q=&pending[i];
        if (!q->source || r->now-q->time>6000U) {slot=q;continue;}
        if (d2(p,q->p)>35*35) continue;
        if (q->source==r->port && (r->resultseq-q->seq<14U ||
            (int32_t)(r->resultseq-q->seq)<=0 || r->now-q->time<300U)) return;
        /* Two distinct 14-turn windows or a second calibrated sensor.
           Once locked, never delete a post on an empty scan or disconnect. */
        if (v7_map.n>=V7_POSTS) {v7_map.overflow=1;return;}
        v7_map.p[v7_map.n++]=(Point){(p.x+q->p.x)*.5f,(p.y+q->p.y)*.5f};
        ++v7_map.rev;
        q->source=0;
        return;
    }
    if (slot) *slot=(Candidate){p,r->resultseq,r->now,r->port};
    else v7_map.overflow=1;
}
void v7_pose(unsigned i,float x,float y,float yaw,int fresh,uint32_t now)
{
    Radar *r=&v7_radar[i];
    if (!fresh || !isfinite(yaw) || v7_zone(x,y)<0) {r->still=r->window=r->usable=0;return;}
    if (!r->still || hypotf(x-r->x,y-r->y)>2.f ||
        fabsf(remainderf(yaw-r->yaw,6.28318531f))>.005f) {
        r->x=x;r->y=y;r->yaw=yaw;r->still=1;r->settled=now;r->window=r->usable=0;
    }
}
static void result(Radar *r,const uint8_t *d,unsigned n)
{
    int paired=r->grid;
    r->grid=0;
    if (!paired || n<8 || n!=8U+8U*d[7] || r->count!=d[7] ||
        le32(d)!=r->gridseq || d[4]!=14 || d[5] || d[6] ||
        (r->previous && (int32_t)(le32(d)-r->resultseq)<=0)) {r->errors++;return;}
    for (unsigned k=8;k<n;k+=8)
        if (!d[k+4] || d[k+4]>14 || d[k+5]>100 || !le16(d+k+6)) {r->errors++;return;}
    r->previous=1;r->resultseq=le32(d);r->frames++;r->received=r->now;
    if (!r->valid || !r->still) return;
    if (!r->window) {r->firstseq=r->resultseq;r->window=1;return;}
    if (r->resultseq-r->firstseq<14U || r->now-r->settled<300U) return;
    r->usable=1;
    /* Each HELLO pose must describe the sensor when the car was at START.
       The radar already projects to that field frame. Undo the car start
       transform and apply OPS exactly once. A rolling fit is unusable in motion. */
    float a=r->yaw-1.570796327f,cs=cosf(a),sn=sinf(a);
    for (unsigned k=8;k<n;k+=8) {
        if (d[k+4]<3 || d[k+5]<50 || le16(d+k+6)<3) continue;
        float dx=1200.f-(int16_t)le16(d+k)-START_X_MM;
        float dy=(int16_t)le16(d+k+2)-1200.f-START_Y_MM;
        Point p={r->x+cs*dx-sn*dy,r->y+sn*dx+cs*dy};
        if (hypotf(p.x-r->x,p.y-r->y)>185.f) observe(r,p);
    }
}
static void request(Radar *r,uint8_t cmd)
{
    r->cmd=cmd;r->ack=r->reply=0;r->request=r->now-2000U;
}
static void restart(Radar *r)
{
    r->stream=r->grid=r->window=r->usable=r->previous=r->valid=0;
    link_decoder_reset_partial(&r->decoder);
    request(r,LINK_CMD_HELLO);
}
static void event(const link_message_t *m,void *ctx)
{
    Radar *r=ctx;
    if (m->node_id!=1) return;
    const uint8_t *d=m->payload;unsigned n=m->payload_length;
    switch (m->type) {
    case LINK_EVT_HELLO:
        if (n!=13 || d[2]!=6 || d[3]>2 || d[10]>1 || le16(d+8)>=23040 || !le16(d+11))
            {restart(r);return;}
        r->zone=d[3];r->running=d[10];r->u=le16(d+4);r->v=le16(d+6);r->heading=le16(d+8);
        r->valid=r->zone==1 && (r->port==1 ?
            (V7_R1_CALIBRATED && r->u==V7_R1_U && r->v==V7_R1_V && r->heading==V7_R1_Q6):
            (V7_R2_CALIBRATED && r->u==V7_R2_U && r->v==V7_R2_V && r->heading==V7_R2_Q6));
        if (r->stream && (r->zone!=1 || !r->running || !r->valid)) r->usable=0;
        if (r->stream && (r->zone!=1 || !r->running)) {restart(r);return;}
        if (r->cmd==LINK_CMD_HELLO || (r->cmd==LINK_CMD_SELECT_ZONE && r->zone==1)) r->reply=1;
        break;
    case LINK_EVT_ACK:
        if (n!=2 || d[0]!=r->cmd) return;
        if (d[1]) {++r->errors;restart(r);return;}
        r->ack=1;
        if (r->cmd==LINK_CMD_STOP) r->reply=1;
        break;
    case LINK_EVT_PERSISTED_STATE:
        if (r->cmd!=LINK_CMD_GET_PERSISTED_STATE || n<33 || d[10]>25 || n!=33U+d[10] ||
            d[6]>2 || d[9]>1) return;
        for (unsigned k=33;k<n;k++) if (d[k]>=25) return;
        r->reply=1;break;
    case LINK_EVT_STATUS:
        if (n!=5) return;
        if (d[4]) {r->grid=0;r->usable=0;return;}
        if (r->cmd==LINK_CMD_START && d[1]==0 && (d[0]==1 || d[0]==2) && d[2]==1) r->reply=1;
        if (r->stream && !d[2]) {restart(r);return;}
        break;
    case LINK_EVT_OBSTACLE_GRID:
        r->grid=0;
        if (!r->stream || n<5 || d[4]>25 || n!=5U+d[4]) return;
        for (unsigned k=5;k<n;k++) if (d[k]>=25 && d[k]!=255) return;
        r->gridseq=le32(d);r->count=d[4];r->grid=1;break;
    case LINK_EVT_RESULT:
        if (!r->stream) return;
        result(r,d,n);break;
    case LINK_EVT_ERROR:
        r->errors++;restart(r);return;
    default:return;
    }
    r->last=r->now;
    if (!r->ack || !r->reply) return;
    switch (r->cmd) {
    case LINK_CMD_HELLO:
        if (r->stream) request(r,0);
        else request(r,LINK_CMD_GET_PERSISTED_STATE);
        break;
    case LINK_CMD_GET_PERSISTED_STATE:
        request(r,r->running?LINK_CMD_STOP:r->zone==1?LINK_CMD_START:LINK_CMD_SELECT_ZONE);
        break;
    case LINK_CMD_STOP:
        r->running=0;request(r,r->zone==1?LINK_CMD_START:LINK_CMD_SELECT_ZONE);break;
    case LINK_CMD_SELECT_ZONE:request(r,LINK_CMD_START);break;
    case LINK_CMD_START:r->stream=1;r->probe=r->received=r->now;request(r,0);break;
    }
}
void v7_init(unsigned i,uint32_t now)
{
    Radar *r=&v7_radar[i];
    memset(r,0,sizeof *r);
    r->port=i+1;r->now=r->last=r->beat=now;
    link_decoder_init(&r->decoder);
    restart(r);
}
void v7_rx(unsigned i,const uint8_t *data,unsigned len,uint32_t now)
{
    Radar *r=&v7_radar[i];r->now=now;
    link_decoder_feed(&r->decoder,data,len,event,r);
}
unsigned v7_poll(unsigned i,uint32_t now,uint8_t *wire)
{
    Radar *r=&v7_radar[i];r->now=now;
    if (now-r->last>=5000U || (r->stream && now-r->received>=5000U)) {
        restart(r);r->last=now;
    }
    if (!r->still || !r->valid || now-r->received>1500U) r->usable=0;
    uint8_t cmd=0,zone=1;
    if (now-r->beat>=480U) {cmd=LINK_CMD_HEARTBEAT;r->beat=now;}
    else {
        if (!r->cmd && now-r->probe>=1700U) request(r,LINK_CMD_HELLO);
        if (r->cmd && now-r->request>=(r->cmd==LINK_CMD_HELLO?250U:1000U)) {
            cmd=r->cmd;r->request=now;
            if (cmd==LINK_CMD_HELLO) r->probe=now;
        }
    }
    return cmd?link_encode_message(1,cmd,r->seq++,&zone,cmd==LINK_CMD_SELECT_ZONE,wire,32):0;
}
