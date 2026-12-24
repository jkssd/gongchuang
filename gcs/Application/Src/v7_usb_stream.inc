/* Included by app_usb_radar.c in the USB mapping build. The USB owner
   serializes transactions per physical interface. Neither zone nor node
   calibration is written. A heartbeat never consumes the outstanding ACK. */
static uint8_t zone_for_port(unsigned i) {return i==0?V7_FRONT_ZONE:V7_REAR_ZONE;}
static void request_next(Port *p,uint8_t cmd)
{
    p->cmd=cmd;
    p->ack=p->reply=p->waiting=0;
    p->retry=v7_usb.ms;
}
static void reconnect(Port *p)
{
    v7_usb.ready_mask&=~(1u<<p->index);
    p->stream=p->have_state=p->cloud=0;
    v7_lidar_reset_link(p->index);
    link_decoder_reset_partial(&p->decoder);
    request_next(p,LINK_CMD_HELLO);
    p->retry+=200;
}
/* On resumption, a bridge can still contain points generated at the
   station. Keep each port out of streaming mode until the existing
   HELLO / state / STOP-if-running / START exchange has completed.
   Do not overwrite in-flight TX or re-submit an active USB channel. */
static void restart_after_station(uint32_t now)
{
    for (unsigned i=0; i<2; ++i) {
        Port *p=&ports[i];
        reconnect(p);
        p->retry=now;
        p->heartbeat=now+500u;
        p->tx_since=p->rx_since=now;
    }
    v7_lidar_new_leg();
    resync=0U;
    v7_lidar_enabled=1U;
}
static void event(const link_message_t *m,void *ctx)
{
    if (resync) return;
    Port *p=ctx;
    unsigned i=p->index, n=m->payload_length;
    if(i>=2 || m->node_id!=node_for_port(i)) return;
    volatile V7UsbPortInfo *s=&v7_usb.port[i];
    const uint8_t *d=m->payload;
    s->node=m->node_id;s->last_type=m->type;
    if(p->stream && (m->type==LINK_EVT_SCAN_BEGIN || m->type==LINK_EVT_SCAN_POINTS ||
       m->type==LINK_EVT_SCAN_END || m->type==LINK_EVT_OBSTACLE_GRID ||
       m->type==LINK_EVT_RESULT || m->type==LINK_EVT_STATS)) {
        v7_lidar_frame(i,m,v7_usb.ms);
        return;
    }
    if(m->type==LINK_EVT_ERROR) {
        ++s->errors;reconnect(p);return;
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
        if(!p->have_state) {request_next(p,LINK_CMD_GET_PERSISTED_STATE);return;}
        break;
    case LINK_CMD_GET_PERSISTED_STATE:
        ++s->state_ok;p->have_state=1;v7_usb.ready_mask|=1u<<i;break;
    case LINK_CMD_STOP:
        p->stream=0;s->running=0;v7_lidar_reset_link(i);
        request_next(p,LINK_CMD_HELLO);return;
    case LINK_CMD_SET_POINT_CLOUD_OUTPUT: p->cloud=p->argument;break;
    case LINK_CMD_START: p->stream=1;break;
    default:break;
    }
    if(s->running && (!p->stream || !v7_lidar_enabled || s->zone!=zone_for_port(i)))
        request_next(p,LINK_CMD_STOP);
    else if(v7_lidar_enabled && s->zone!=zone_for_port(i)) request_next(p,LINK_CMD_SELECT_ZONE);
    else if(p->cloud!=v7_lidar_enabled) request_next(p,LINK_CMD_SET_POINT_CLOUD_OUTPUT);
    else if(v7_lidar_enabled && !s->running) request_next(p,LINK_CMD_START);
    else {request_next(p,LINK_CMD_HELLO);p->retry+=1400;}
}
static void prepare_tx(Port *p,uint32_t now)
{
    if(p->index>=2) return;
    uint8_t cmd,len=0;
    if(p->waiting && due(now,p->retry)) {
        ++v7_usb.port[p->index].errors;
        reconnect(p);return;
    }
    if(p->have_state && due(now,p->heartbeat)){
        cmd=LINK_CMD_HEARTBEAT;p->heartbeat=now+500;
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
