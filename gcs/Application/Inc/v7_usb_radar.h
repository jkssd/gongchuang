#ifndef V7_USB_RADAR_H
#define V7_USB_RADAR_H
#include <stdint.h>

/* One independent Qiming connection per CH344 interface pair, in USB order.
   All fields are 32-bit for live SWD reads without compiler-specific padding. */
typedef struct {
    uint32_t control_if, data_if, ep_in, ep_out;
    uint32_t tx_packets, rx_bytes, good_frames, bad_frames;
    uint32_t hello_ok, state_ok, last_ok_ms, errors;
    uint32_t firmware_major, firmware_minor, zone, running;
    uint32_t node, last_type, storage_version, grid_count;
} V7UsbPortInfo;

typedef struct {
    uint32_t ms, stage, error, attempts;
    uint32_t hprt, gpioa, vid, pid;
    uint32_t config_bytes, ports, ready_mask, disconnects;
    uint32_t last_request, last_urb, last_channel, usb_errors;
    V7UsbPortInfo port[4];
    /* ready_mask = handshake. live_mask requires a complete point sweep. */
    uint32_t live_mask, last_scan_ms[2], stream_restarts[2], last_device_error[2];
    uint32_t last_rx_ms[2], max_service_gap_ms, active_sweeps[2], station_sweeps[2];
    uint32_t first_scan_ms[2], bad_events[2];
} V7UsbRadarInfo;

extern volatile V7UsbRadarInfo v7_usb;
#ifdef V7_USB_PACED_IN
void v7_usb_in_nak(uint8_t channel);
#endif
#define V7_USB_PREPARE 1U
void v7_usb_start(void);
uint32_t v7_usb_begin_plan(void);
void v7_usb_radar_run(void) __attribute__((noreturn));
#endif
