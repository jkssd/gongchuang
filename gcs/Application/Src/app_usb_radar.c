/* STM32F407 OTG_FS, direct-connected CH344 in CDC-ACM mode.
 * EP0 uses channels 0/1 only while enumerating. Afterwards the eight
 * hardware channels carry all four bulk pairs. No USB hub or PC required.
 * USB_Radar_Paired retains read-only queries. The driving build also
 * enables range data on the two independently calibrated links.
 */
#include "v7_usb_radar.h"
#include "link_protocol.h"
#include "usb_otg.h"
#ifdef V7_USB_PAIRED_STANDALONE
#define radar_delay(ms) HAL_Delay(ms)
#else
#include "cmsis_os.h"
#include "v7_lidar.h"
#if V7_LIVE_RADAR
#include "ops.h"
#include "Base_motor.h"
#include "FreeRTOS.h"
#include "task.h"
#endif
#define radar_delay(ms) osDelay(ms)
#endif
#include <string.h>

#define H (&hhcd_USB_OTG_FS)
#define HPRT (*(volatile uint32_t *)(USB_OTG_FS_PERIPH_BASE + USB_OTG_HOST_PORT_BASE))
#define PORTS 4u
#define ADDRESS 1u
#define CTRL_TIMEOUT 350u
#define BULK_TIMEOUT 250u

/* Verified on the vehicle. CH344 UART0 is the front module, UART1 the rear.
 * Spare interfaces keep the factory discovery address until two ports reply. */
static uint8_t node_for_port(unsigned index)
{
#if V7_LIVE_RADAR
    return index==0u ? V7_FRONT_NODE : V7_REAR_NODE;
#else
    return index == 0u ? 2u : 1u;
#endif
}

volatile V7UsbRadarInfo v7_usb;
typedef struct {
    link_decoder_t decoder;
    uint8_t rx[64], tx[32];
    uint32_t rx_since, tx_since, retry, heartbeat;
    uint16_t seq;
    uint8_t rx_mps, tx_mps, rx_pending, tx_len;
    uint8_t cmd, ack, reply, waiting, index;
#if V7_LIVE_RADAR
    uint8_t stream, have_state, cloud, argument;
    uint32_t scan_since;
#endif
} Port;
static Port ports[PORTS];
static uint8_t descriptor[512] __attribute__((aligned(4)));
static volatile uint32_t detach;

#ifdef V7_USB_PACED_IN
/* Only a completed NAK halt (CHH) transfers ownership back to poll_port.
   Keep transaction errors and endpoint zero under the original HCD. */
static volatile uint8_t nak_halted[PORTS*2];
volatile uint32_t v7_usb_nak_deferred;

void v7_usb_in_nak(uint8_t channel)
{
    if (channel < PORTS*2) {
        nak_halted[channel] = 1U;
        ++v7_usb_nak_deferred;
    }
}
#endif

#if V7_LIVE_RADAR
extern osThreadId_t defaultTaskHandle;
#define V7_USB_BULK_DONE 2U
static volatile uint8_t anchored;
volatile uint32_t v7_usb_timing_errors;

/* Only wake on useful completions. Never parse, wait or issue motion from IRQ. */
void HAL_HCD_HC_NotifyURBChange_Callback(HCD_HandleTypeDef *h,uint8_t ch,HCD_URBStateTypeDef state)
{
    if (state==URB_DONE && ch<4U && h==H && v7_usb.stage==7U &&
        v7_lidar_enabled && defaultTaskHandle)
        (void)osThreadFlagsSet(defaultTaskHandle,V7_USB_BULK_DONE);
}

/* Launch once. The bridge and heartbeat run even while the tower homes.
   Until the starting pose is anchored we collect scans but no map evidence. */
void v7_usb_start(void)
{
    if (v7_lidar_enabled) return;
    v7_lidar_enabled=1U;
    if (!defaultTaskHandle ||
        (osThreadFlagsSet(defaultTaskHandle,V7_USB_PREPARE)&osFlagsError)) {
        v7_lidar_enabled=0U;
        ++v7_usb_timing_errors;
    }
}

uint32_t v7_usb_begin_plan(void)
{
    if (!v61_transit || !v7_lidar_enabled) return 0U;
    if (anchored) return V7_USB_NEXT_PLAN_MS;
    anchored=1U;
    return V7_USB_FIRST_PLAN_MS;
}
#endif

static uint16_t u16(const uint8_t *p)
{
    return p[0] | ((uint16_t)p[1] << 8);
}
static int due(uint32_t now, uint32_t deadline)
{
    return (int32_t)(now - deadline) >= 0;
}
void HAL_HCD_Disconnect_Callback(HCD_HandleTypeDef *h)
{
    if (h == H) detach = 1;
}
static int connected(void)
{
    v7_usb.ms = HAL_GetTick();
    v7_usb.gpioa = GPIOA->IDR;
    v7_usb.hprt = HPRT;
    return (v7_usb.hprt & USB_OTG_HPRT_PCSTS) && !detach;
}
static int open_pipe(uint8_t ch, uint8_t ep, uint8_t address, uint8_t type, uint16_t mps)
{
    H->hc[ch].toggle_in = H->hc[ch].toggle_out = 0;
    return HAL_HCD_HC_Init(H, ch, ep, address, HCD_DEVICE_SPEED_FULL, type, mps) == HAL_OK;
}
static int control_pipes(uint8_t address, uint8_t mps)
{
    return open_pipe(0, 0, address, EP_TYPE_CTRL, mps) &&
           open_pipe(1, 0x80, address, EP_TYPE_CTRL, mps);
}

/* Bounded setup/data/status stages only during enumeration. Retry NAK on
 * the same stage. A STALL, short descriptor or disconnect ends the attempt. */
static int stage(uint8_t in, uint8_t data, uint8_t *buf, uint16_t len)
{
    uint32_t start = HAL_GetTick();
    v7_usb.last_channel = in;
    for (;;) {
        if (!connected() || HAL_GetTick() - start >= CTRL_TIMEOUT) return 0;
        if (HAL_HCD_HC_SubmitRequest(H, in, in, EP_TYPE_CTRL, data, buf, len, 0) != HAL_OK)
            return 0;
        HCD_URBStateTypeDef s;
        do {
            if (!connected() || HAL_GetTick() - start >= CTRL_TIMEOUT) return 0;
            s = HAL_HCD_HC_GetURBState(H, in);
#ifndef V7_USB_PAIRED_STANDALONE
            if (s == URB_IDLE || (in && s == URB_NOTREADY)) radar_delay(1u);
#endif
        /* CubeF4 HCD already reactivates CTRL/BULK IN after a NAK.
         * A second submit races the automatic retry and loses its ACK. */
        } while (s == URB_IDLE || (in && s == URB_NOTREADY));
        v7_usb.last_urb = s;
        if (s == URB_DONE)
            return !in || HAL_HCD_HC_GetXferCount(H, in) == len;
        if (s != URB_NOTREADY && s != URB_NYET) return 0;
        radar_delay(1);
    }
}
static int control(uint8_t type, uint8_t req, uint16_t val, uint16_t idx,
                   uint8_t *buf, uint16_t len)
{
    uint8_t setup[8] __attribute__((aligned(4))) = {
        type, req, val, val >> 8, idx, idx >> 8, len, len >> 8
    };
    uint8_t in = type >> 7;
    v7_usb.last_request = ((uint32_t)type << 24) | ((uint32_t)req << 16) | idx;
    if (!stage(0, 0, setup, sizeof setup)) return 0;
    H->hc[0].toggle_out = H->hc[1].toggle_in = 1;
    if (len && !stage(in, 1, buf, len)) return 0;
    return stage(!in, 1, setup, 0);
}
static int mps_ok(uint16_t mps)
{
    return mps == 8 || mps == 16 || mps == 32 || mps == 64;
}

/* Walk each Communications interface and its associated CDC Data interface.
 * Ignore notification endpoints. Never assume endpoint numbers or fixed
 * descriptor offsets. Reject duplicate or truncated interface pairs. */
static int parse_config(const uint8_t *d, unsigned n)
{
    int control_if = -1, data_if = -1, active = -1;
    unsigned count = 0;
    uint32_t used = 0;
    if (n < 9 || d[0] != 9 || d[1] != 2 || !d[5] || u16(d+2) != n) return 0;
    for (unsigned pos = 0; pos < n; ) {
        const uint8_t *p = d + pos;
        if (n-pos < 2 || p[0] < 2 || p[0] > n-pos) return 0;
        pos += p[0];
        if (p[1] == 4) {
            if (p[0] < 9) return 0;
            active = -1;
            if (p[3]) continue;
            if (p[5] == 2 && p[6] == 2) {
                control_if = p[2];
                data_if = -1;
            } else if (p[5] == 10 && control_if >= 0) {
                if (count >= PORTS || (data_if >= 0 && data_if != p[2])) return 0;
                for (unsigned k = 0; k < count; ++k)
                    if (v7_usb.port[k].data_if == p[2] ||
                        v7_usb.port[k].control_if == (unsigned)control_if) return 0;
                active = (int)count++;
                v7_usb.port[active].control_if = control_if;
                v7_usb.port[active].data_if = p[2];
                control_if = -1;
            }
        } else if (p[1] == 0x24 && p[0] >= 5 && p[2] == 6 && control_if >= 0) {
            if (p[3] != control_if) return 0;
            data_if = p[4]; /* CDC Union functional descriptor */
        } else if (p[1] == 5 && active >= 0) {
            if (p[0] < 7) return 0;
            if ((p[3] & 3) != 2) continue;
            unsigned address = p[2], mps = u16(p+4);
            unsigned bit = (address & 15u) + ((address & 128u) ? 16u : 0u);
            if (!(address & 15u) || (address & 0x70) || mps < 16 || !mps_ok(mps) ||
                (used & (1UL << bit))) return 0;
            used |= 1UL << bit;
            if (address & 128u) {
                if (ports[active].rx_mps) return 0;
                v7_usb.port[active].ep_in = address;
                ports[active].rx_mps = mps;
            } else {
                if (ports[active].tx_mps) return 0;
                v7_usb.port[active].ep_out = address;
                ports[active].tx_mps = mps;
            }
        }
    }
    v7_usb.ports = count;
    for (unsigned i = 0; i < count; ++i)
        if (!ports[i].rx_mps || !ports[i].tx_mps) return 0;
    return count == PORTS;
}

static int enumerate(void)
{
    uint8_t *d = descriptor;
    uint8_t line[8] __attribute__((aligned(4))) = {0x00,0xc2,0x01,0,0,0,8,0};
    ++v7_usb.attempts;
    v7_usb.stage = 2;
    radar_delay(120);
    if (!connected() || HAL_HCD_ResetPort(H) != HAL_OK) return 2;
    radar_delay(25);
    if (!(HPRT & USB_OTG_HPRT_PENA) ||
        HAL_HCD_GetCurrentSpeed(H) != HCD_DEVICE_SPEED_FULL) return 3;
    v7_usb.stage = 3;
    if (!control_pipes(0, 8) || !control(0x80,6,0x0100,0,d,8) ||
        d[0] != 18 || d[1] != 1 || !mps_ok(d[7])) return 4;
    uint8_t mps = d[7];
    if (!control_pipes(0, mps) || !control(0,5,ADDRESS,0,0,0)) return 5;
    radar_delay(10);
    v7_usb.stage = 4;
    if (!control_pipes(ADDRESS, mps) || !control(0x80,6,0x0100,0,d,18)) return 6;
    v7_usb.vid = u16(d+8);
    v7_usb.pid = u16(d+10);
    if (v7_usb.vid != 0x1a86 || v7_usb.pid != 0x55d5) return 7;
    if (!control(0x80,6,0x0200,0,d,9)) return 8;
    unsigned size = u16(d+2);
    v7_usb.config_bytes = size;
    if (size < 9 || size > sizeof descriptor || !control(0x80,6,0x0200,0,d,size)) return 9;
    v7_usb.stage = 5;
    if (!parse_config(d, size)) return 10;
    if (!control(0,9,d[5],0,0,0)) return 11;
    radar_delay(10);
    v7_usb.stage = 6;
    for (unsigned i = 0; i < PORTS; ++i) {
        unsigned iface = v7_usb.port[i].control_if;
        /* Let the bridge finish updating its UART before the next SETUP. */
        radar_delay(15);
        if (!control(0x21,0x20,0,iface,line,7)) return 12;
        radar_delay(10);
        if (!control(0x21,0x22,3,iface,0,0)) return 13;
    }
    for (unsigned i = 0; i < PORTS; ++i) {
        Port *p = &ports[i];
        if (!open_pipe(2*i, v7_usb.port[i].ep_out, ADDRESS, EP_TYPE_BULK, p->tx_mps) ||
            !open_pipe(2*i+1, v7_usb.port[i].ep_in, ADDRESS, EP_TYPE_BULK, p->rx_mps))
            return 14;
        link_decoder_init(&p->decoder);
        p->index = i;
        /* Stagger discovery so two quick replies can silence unused ports. */
        p->retry = HAL_GetTick() + 30u + 80u*i;
        p->heartbeat = p->retry + 500u;
        p->cmd = LINK_CMD_HELLO;
    }
    return 0;
}

static int persisted_ok(const uint8_t *d, unsigned n)
{
    if (n < 33 || d[6] > 2 || d[9] > 1 || d[10] > 25 || n != 33u + d[10]) return 0;
    uint32_t seen = 0;
    for (unsigned i = 33; i < n; ++i) {
        if (d[i] > 24 || (seen & (1u << d[i]))) return 0;
        seen |= 1u << d[i];
    }
    return 1;
}

#if V7_LIVE_RADAR
#include "v7_usb_stream.inc"
#else
static void event(const link_message_t *m, void *ctx)
{
    Port *p = ctx;
    volatile V7UsbPortInfo *s = &v7_usb.port[p->index];
    const uint8_t *d = m->payload;
    unsigned n = m->payload_length;
    if (!p->waiting || m->node_id != node_for_port(p->index)) return;
    s->node = m->node_id;
    s->last_type = m->type;
    if (m->type == LINK_EVT_ACK && n == 2 && d[0] == p->cmd) {
        if (d[1]) {
            ++s->errors;
            p->waiting = 0;
            p->cmd = LINK_CMD_HELLO;
            return;
        }
        p->ack = 1;
    } else if (m->type == LINK_EVT_HELLO && p->cmd == LINK_CMD_HELLO) {
        if (n != 13 || d[2] != LINK_PROTOCOL_VERSION || d[3] > 2 ||
            u16(d+8) >= 23040 || d[10] > 1 || !u16(d+11)) {
            ++s->errors;
            return;
        }
        s->firmware_major = d[0];
        s->firmware_minor = d[1];
        s->zone = d[3];
        s->running = d[10];
        p->reply = 1;
    } else if (m->type == LINK_EVT_PERSISTED_STATE && p->cmd == LINK_CMD_GET_PERSISTED_STATE) {
        if (!persisted_ok(d, n)) { ++s->errors; return; }
        s->storage_version = u16(d);
        s->grid_count = d[10];
        p->reply = 1;
    } else {
        if (m->type == LINK_EVT_ERROR) ++s->errors;
        return;
    }
    /* The reply and its ACK may arrive in different USB packets. */
    if (!p->ack || !p->reply) return;
    p->waiting = 0;
    if (p->cmd == LINK_CMD_HELLO) {
        ++s->hello_ok;
        p->cmd = LINK_CMD_GET_PERSISTED_STATE;
        p->retry = v7_usb.ms;
    } else {
        ++s->state_ok;
        s->last_ok_ms = v7_usb.ms;
        v7_usb.ready_mask |= 1u << p->index;
        p->cmd = LINK_CMD_HELLO;
        p->retry = v7_usb.ms + 1500u;
    }
}

static void prepare_tx(Port *p, uint32_t now)
{
    unsigned bit = 1u << p->index;
    volatile V7UsbPortInfo *s = &v7_usb.port[p->index];
    if ((v7_usb.ready_mask & bit) && now - s->last_ok_ms >= 5000u) {
        v7_usb.ready_mask &= ~bit;
        link_decoder_reset_partial(&p->decoder);
        p->waiting = 0;
        p->cmd = LINK_CMD_HELLO;
        p->retry = now;
    }
    /* Once two radars are identified, stop probing the other TTL outputs.
     * A link timeout automatically reopens discovery on unassigned ports. */
    unsigned mask = v7_usb.ready_mask;
    if (!(mask & bit) && (mask & (mask - 1u))) {
        p->waiting = 0;
        p->cmd = LINK_CMD_HELLO;
        return;
    }
    uint8_t cmd;
    if ((v7_usb.ready_mask & bit) && due(now, p->heartbeat)) {
        cmd = LINK_CMD_HEARTBEAT;
        p->heartbeat = now + 500u;
    } else if (due(now, p->retry)) {
        /* Expire unanswered transactions before issuing another query.
         * No broadcast, START, STOP, SELECT_ZONE or calibration writes. */
        if (p->waiting && p->cmd == LINK_CMD_GET_PERSISTED_STATE) {
            ++s->errors;
            p->cmd = LINK_CMD_HELLO;
        }
        cmd = p->cmd;
        p->ack = p->reply = 0;
        p->waiting = 1;
        p->retry = now + (cmd == LINK_CMD_HELLO ? 200u : 800u);
    } else return;
    p->tx_len = link_encode_message(node_for_port(p->index), cmd, p->seq++,
                                     NULL, 0, p->tx, sizeof p->tx);
    p->tx_since = now;
}

#endif
static int bulk_error(unsigned ch, unsigned status)
{
    v7_usb.last_channel = ch;
    v7_usb.last_urb = status;
    return 15;
}

/* Each UART has a dedicated IN pipe, OUT pipe and decoder. Polling an
 * unpopulated port returns NAK, which must not block the other three. */
static int poll_port(unsigned i, uint32_t now)
{
    unsigned out = 2*i, in = out+1;
    Port *p = &ports[i];
    volatile V7UsbPortInfo *s = &v7_usb.port[i];
    uint8_t completed[64];
    unsigned received=0;
    if (p->rx_pending) {
        HCD_URBStateTypeDef rx = HAL_HCD_HC_GetURBState(H, in);
        if (rx == URB_DONE) {
            unsigned n = HAL_HCD_HC_GetXferCount(H, in);
            if (n > p->rx_mps) return bulk_error(in, rx);
            s->rx_bytes += n;
            received=n;
            memcpy(completed,p->rx,n);
#if V7_LIVE_RADAR
            if (n) v7_usb.last_rx_ms[i]=now;
#endif
        } else if (rx != URB_IDLE && rx != URB_NOTREADY && rx != URB_NYET) {
            return bulk_error(in, rx);
        }
#if !V7_LIVE_RADAR
        if (rx == URB_IDLE && now - p->rx_since > BULK_TIMEOUT) return bulk_error(in, rx);
#endif
        p->rx_pending = rx == URB_IDLE || rx == URB_NOTREADY;
#ifdef V7_USB_PACED_IN
        if (rx == URB_NOTREADY && nak_halted[in]) {
            nak_halted[in] = 0U;
            p->rx_pending = 0U;
        }
#endif
    }
    /* Arm the next CH344 transfer BEFORE decoding this one. RX stays open
       across ACK, STATUS, HELLO and heartbeat, even with no TX pending. */
#if V7_LIVE_RADAR
    if (!p->rx_pending) {
#else
    if (!p->rx_pending && p->waiting) {
#endif
        if (HAL_HCD_HC_SubmitRequest(H, in, 1, EP_TYPE_BULK, 1,
                                      p->rx, p->rx_mps, 0) != HAL_OK)
            return bulk_error(in, URB_ERROR);
        p->rx_since = now;
        p->rx_pending = 1;
    }
    if (received) {
        link_decoder_feed(&p->decoder,completed,received,event,p);
        s->good_frames=p->decoder.good_frames;
        s->bad_frames=p->decoder.bad_frames;
    }
#if V7_LIVE_RADAR
    if (p->stream && ending[i].payload_length && now-end_time[i]>=12U) finish_scan(p);
#endif
    if (p->tx_len) {
        HCD_URBStateTypeDef tx = HAL_HCD_HC_GetURBState(H, out);
        if (tx == URB_DONE) {
            p->tx_len = 0;
            ++s->tx_packets;
        } else if (now - p->tx_since > BULK_TIMEOUT) return bulk_error(out, tx);
        else if (tx == URB_IDLE) return 0;
        else if (tx != URB_NOTREADY && tx != URB_NYET) return bulk_error(out, tx);
    }
    if (!p->tx_len) prepare_tx(p, now);
    if (p->tx_len && HAL_HCD_HC_SubmitRequest(H, out, 0, EP_TYPE_BULK, 1,
                                               p->tx, p->tx_len, 0) != HAL_OK)
        return bulk_error(out, URB_ERROR);
    return 0;
}

void v7_usb_radar_run(void)
{
    for (;;) {
        detach = 0;
#if V7_LIVE_RADAR
        /* USART3 and its DMA stay at priority 5. */
        HAL_NVIC_SetPriority(OTG_FS_IRQn,6U,0U);
#endif
        if (H->State!=HAL_HCD_STATE_READY || HAL_HCD_Start(H) != HAL_OK) {
            v7_usb.stage=8U;
            v7_usb.error=15U;
            ++v7_usb.usb_errors;
            HAL_HCD_DeInit(H);
            radar_delay(500U);
            MX_USB_OTG_FS_HCD_Init();
            continue;
        }
        v7_usb.stage = 1;
        while (!connected()) {
            detach = 0;
            radar_delay(10u);
        }
#if V7_LIVE_RADAR
        memset(ending,0,sizeof ending);
        v7_usb.live_mask = 0U;
        v7_lidar_reset_link(0);v7_lidar_reset_link(1);
#endif
        memset(ports, 0, sizeof ports);
#ifdef V7_USB_PACED_IN
        memset((void *)nak_halted, 0, sizeof nak_halted);
#endif
        memset((void *)v7_usb.port, 0, sizeof v7_usb.port);
        v7_usb.vid = v7_usb.pid = v7_usb.config_bytes = v7_usb.ports = 0;
        int error = enumerate();
        if (!error) {
            v7_usb.stage = 7;
            v7_usb.error = 0;
#if V7_LIVE_RADAR
            uint32_t previous=HAL_GetTick();
#endif
            while (connected() && !error) {
                uint32_t now = v7_usb.ms;
#if V7_LIVE_RADAR
                if(now-previous>v7_usb.max_service_gap_ms)v7_usb.max_service_gap_ms=now-previous;
                previous=now;
                if (anchored && ops_pose_fresh()) {
                    /* MapTask can preempt the reader. Sample the three words together. */
                    taskENTER_CRITICAL();
                    float x=ops_x,y=ops_y,h=ops_jiao;
                    taskEXIT_CRITICAL();
                    v7_lidar_step(now,x,y,h);
                }
#endif
                /* Enumerate all four interfaces, service the two mounted
                   radars on every pass, including turns and plan changes. */
#if V7_LIVE_RADAR
                for (unsigned i = 0; !error && i < 2U; ++i) {

#else
                for (unsigned i = 0; !error && i < PORTS; ++i) {
#endif
                    error = poll_port(i, now);
                }
#ifdef V7_USB_PAIRED_STANDALONE
                while (now == HAL_GetTick()) __WFI();
#elif V7_LIVE_RADAR
                if (!error && anchored && ops_pose_fresh()) v7_lidar_preview();
                (void)osThreadFlagsWait(V7_USB_BULK_DONE,osFlagsWaitAny,1U);
#else
                radar_delay(1u);
#endif
            }
        }
        v7_usb.ready_mask = 0;
        v7_usb.live_mask = 0;
        if (connected() && error) {
            v7_usb.error = error;
            ++v7_usb.usb_errors;
        } else {
            ++v7_usb.disconnects;
        }
        v7_usb.stage = 8;
        HAL_HCD_Stop(H);
        HAL_HCD_DeInit(H);
        radar_delay(500);
        MX_USB_OTG_FS_HCD_Init();
    }
}
