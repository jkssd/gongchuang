/* Included by app_usb_radar.c in the USB mapping build. The USB owner
   serializes transactions per physical interface. Neither zone nor node
   calibration is written. A heartbeat never consumes the outstanding ACK. */
/* A silent START may take longer than a running scan. The Qiming RTOS
   example specifies 3.5 s for scan silence. Expire live indication early
   without repeatedly stopping the device before it produces a first sweep. */
#define V7_SWEEP_STALE_MS   750U
#define V7_SWEEP_TIMEOUT_MS 3500U
static uint8_t zone_for_port(unsigned i) {return i==0?V7_FRONT_ZONE:V7_REAR_ZONE;}
static void request_next(Port *p,uint8_t cmd)
{
    p->cmd=cmd;
    p->ack=p->reply=p->waiting=0;
    p->retry=v7_usb.ms;
}
/* The bridge can split END and the matching STATS across bulk packets.
   Retain a single END per link, never spin or sleep waiting for STATS. */
static link_message_t ending[2];
static uint32_t end_time[2];
static void finish_scan(Port *p)
{
    unsigned i=p->index;
    link_message_t *end=&ending[i];
    if(!end->payload_length)return;
    uint32_t before=v7_lidar_stats.scans[i];
    v7_lidar_frame(i,end,v7_usb.ms);
    end->payload_length=0;
    if(v7_lidar_stats.scans[i]==before)return;
    p->scan_since=v7_usb.ms;
    if(!v7_usb.first_scan_ms[i])v7_usb.first_scan_ms[i]=v7_usb.ms;
    if(v61_transit)++v7_usb.active_sweeps[i];else ++v7_usb.station_sweeps[i];
    v7_usb.last_scan_ms[i]=v7_usb.ms;
    v7_usb.live_mask|=1u<<i;
}
static void reconnect(Port *p)
{
    v7_usb.ready_mask&=~(1u<<p->index);
    v7_usb.live_mask&=~(1u<<p->index);
    ending[p->index].payload_length=0;
    p->stream=p->have_state=p->cloud=0;
    v7_lidar_reset_link(p->index);
    link_decoder_reset_partial(&p->decoder);
    request_next(p,LINK_CMD_HELLO);
    p->retry+=200;
}
static void restart_scan(Port *p)
{
    ++v7_usb.stream_restarts[p->index];
    reconnect(p);
    request_next(p,LINK_CMD_STOP);
}
/* Streaming and command replies share this byte stream, but are processed
   independently. Interleaved heartbeats can never finish a request. */
static void event(const link_message_t *m,void *ctx)
{
    Port *p=ctx;
    unsigned i=p->index, n=m->payload_length;
    if(i>=2 || m->node_id!=node_for_port(i)) return;
    volatile V7UsbPortInfo *s=&v7_usb.port[i];
    const uint8_t *d=m->payload;
    s->node=m->node_id;s->last_type=m->type;
    if(p->stream && (m->type==LINK_EVT_SCAN_BEGIN || m->type==LINK_EVT_SCAN_POINTS ||
       m->type==LINK_EVT_SCAN_END || m->type==LINK_EVT_OBSTACLE_GRID ||
       m->type==LINK_EVT_RESULT || m->type==LINK_EVT_STATS)) {
        link_message_t *end=&ending[i];
        if(m->type==LINK_EVT_STATS){
            if(!end->payload_length)return;
            if(n!=25 || memcmp(end->payload,d,4) || (d[24]&3U)){
                ++v7_usb.bad_events[i];
                end->payload_length=0;v7_lidar_drop(i);return;
            }
            finish_scan(p);
        }else if(m->type==LINK_EVT_SCAN_END){
            if(n!=9 || end->payload_length){
                ++v7_usb.bad_events[i];
                end->payload_length=0;v7_lidar_drop(i);return;
            }
            end->type=m->type;end->payload_length=n;
            memcpy(end->payload,d,n);
            end_time[i]=v7_usb.ms;
        }else{
            if(m->type!=LINK_EVT_SCAN_POINTS)finish_scan(p);
            v7_lidar_frame(i,m,v7_usb.ms);
        }
        return;
    }
    if(m->type==LINK_EVT_ERROR) {
        if(n<3){++v7_usb.bad_events[i];return;}
        v7_usb.last_device_error[i]=d[0];
        ++s->errors;
        /* A delayed error from the old scan must not cancel its STOP. */
        if(p->cmd==LINK_CMD_STOP && !p->stream)return;
        /* An overflow invalidates this scan, not the UART or the next scan. */
        if(p->stream && (d[0]==3 || d[0]==4 || d[0]==7)) {
            ending[i].payload_length=0;v7_lidar_drop(i);
            return;
        }
        if(p->stream || p->cmd==LINK_CMD_START)restart_scan(p);
        else reconnect(p);
        return;
    }
    if(!p->waiting) return;
    if(m->type==LINK_EVT_ACK && n==2 && d[0]==p->cmd) {
        if(d[1]){++s->errors;reconnect(p);return;}
        p->ack=1;
    } else if(m->type==LINK_EVT_HELLO && (p->cmd==LINK_CMD_HELLO || p->cmd==LINK_CMD_SELECT_ZONE)) {
        if(n!=13 || d[2]!=LINK_PROTOCOL_VERSION || d[3]>2 || d[10]>1 ||
           u16(d+8)>=23040 || !u16(d+11)) return;
        if(p->cmd==LINK_CMD_SELECT_ZONE && d[3]!=zone_for_port(i)) return;
        s->firmware_major=d[0];s->firmware_minor=d[1];s->zone=d[3];s->running=d[10];
        if(d[3]==zone_for_port(i)) v7_lidar_mount(i,(int16_t)u16(d+4),(int16_t)u16(d+6));
        p->reply=1;
    } else if(m->type==LINK_EVT_PERSISTED_STATE && p->cmd==LINK_CMD_GET_PERSISTED_STATE) {
        if(!persisted_ok(d,n)) return;
        s->storage_version=u16(d);s->grid_count=d[10];p->reply=1;
    } else if(m->type==LINK_EVT_STATUS && n==5) {
        s->running=d[2];
        if(p->cmd==LINK_CMD_START && d[1]==0 && (d[0]==1 || d[0]==2) && d[2]==1) p->reply=1;
        if(p->cmd==LINK_CMD_STOP && d[0]==3) p->reply=1;
    } else return;
    if(!p->ack || (!p->reply && p->cmd!=LINK_CMD_SET_POINT_CLOUD_OUTPUT && p->cmd!=LINK_CMD_STOP))return;
    s->last_ok_ms=v7_usb.ms;
    switch(p->cmd) {
    case LINK_CMD_HELLO:
        ++s->hello_ok;
        /* Enumeration clears state_ok. On the same attachment a verified
           HELLO already supplied the current zone and mounting coordinates. */
        if(!p->have_state && s->state_ok && s->zone==zone_for_port(i)) {
            p->have_state=1;
            v7_usb.ready_mask|=1u<<i;
        }
        if(!p->have_state) {request_next(p,LINK_CMD_GET_PERSISTED_STATE);return;}
        break;
    case LINK_CMD_GET_PERSISTED_STATE:
        ++s->state_ok;p->have_state=1;v7_usb.ready_mask|=1u<<i;break;
    case LINK_CMD_STOP:
        p->stream=0;s->running=0;v7_lidar_reset_link(i);
        request_next(p,LINK_CMD_HELLO);return;
    case LINK_CMD_SET_POINT_CLOUD_OUTPUT: p->cloud=p->argument;break;
    case LINK_CMD_START: p->stream=1;p->scan_since=v7_usb.ms;break;
    default:break;
    }
    if(s->running && (!p->stream || !v7_lidar_enabled || s->zone!=zone_for_port(i)))
        request_next(p,LINK_CMD_STOP);
    else if(v7_lidar_enabled && s->zone!=zone_for_port(i)) request_next(p,LINK_CMD_SELECT_ZONE);
    else if(p->cloud!=v7_lidar_enabled) request_next(p,LINK_CMD_SET_POINT_CLOUD_OUTPUT);
    else if(v7_lidar_enabled && !s->running) request_next(p,LINK_CMD_START);
    else {request_next(p,LINK_CMD_HELLO);p->retry+=1800;}
}
static void prepare_tx(Port *p,uint32_t now)
{
    if(p->index>=2) return;
    uint8_t cmd,len=0;
    /* A working HELLO is not proof of streaming. On a silent port, STOP
       preempts housekeeping; reacquire its mount and explicitly enable
       point output again. Do not reset the other UART or the stored map. */
    if(p->stream && v7_lidar_enabled) {
        uint32_t silent=now-p->scan_since;
        if(now-v7_usb.last_scan_ms[p->index]>=V7_SWEEP_STALE_MS)
            v7_usb.live_mask&=~(1u<<p->index);
        if(silent>=V7_SWEEP_TIMEOUT_MS)restart_scan(p);
    }
    if(p->waiting && due(now,p->retry)) {
        ++v7_usb.port[p->index].errors;
        if(p->stream && p->cmd==LINK_CMD_HELLO && now-p->scan_since<V7_SWEEP_TIMEOUT_MS){
            request_next(p,LINK_CMD_HELLO);
            p->retry=now+200U;
        } else reconnect(p);
        return;
    }
    if(p->have_state && due(now,p->heartbeat)){
        cmd=LINK_CMD_HEARTBEAT;p->heartbeat=now+450;
    } else {
        if(p->waiting) return;
        if(p->stream && !v7_lidar_enabled) request_next(p,LINK_CMD_STOP);
        if(!due(now,p->retry)) return;
        cmd=p->cmd;
        if(cmd==LINK_CMD_SELECT_ZONE){len=1;p->argument=zone_for_port(p->index);}
        if(cmd==LINK_CMD_SET_POINT_CLOUD_OUTPUT){len=1;p->argument=v7_lidar_enabled;}
        p->waiting=1;p->retry=now+(cmd==LINK_CMD_STOP?400:1500);
    }
    p->tx_len=link_encode_message(node_for_port(p->index),cmd,p->seq++,&p->argument,len,p->tx,sizeof p->tx);
    p->tx_since=now;
}
