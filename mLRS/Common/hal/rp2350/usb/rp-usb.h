//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
//*******************************************************
// RP2350 USB, two CDC ports, TinyUSB runs on core 1
//
// Core 0 runs mLRS and only touches the ring buffers below.
// Core 1 runs tud_task() and moves bytes between the rings and
// the TinyUSB fifos. Each ring has one writer core and one reader
// core, so head/tail need no lock, only memory barriers.
//
// CDC0: mLRS serial (Tx: MAVLink to GCS, Rx: serial port)
// CDC1: Tx: CLI, Rx: debug
//*******************************************************
#ifndef RP_USB_H
#define RP_USB_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RP_USB_PORT_SERIAL  0
#define RP_USB_PORT_COM     1

// start TinyUSB on core 1, call once from core 0 before using the ports
void rp_usb_init(const char* product, const char* port1_name);

// core 0 side
uint16_t rp_usb_tx_free(uint8_t port);
void rp_usb_putbuf(uint8_t port, const uint8_t* buf, uint16_t len);
uint16_t rp_usb_rx_available(uint8_t port);
uint8_t rp_usb_getc(uint8_t port);
void rp_usb_rx_flush(uint8_t port);
void rp_usb_tx_flush(uint8_t port);

// counters for checking over SWD
typedef struct {
    uint32_t core1_loops;
    uint32_t tx_bytes[2];   // device -> host
    uint32_t rx_bytes[2];   // host -> device
    uint32_t tx_dropped[2];
} rp_usb_stats_t;

extern volatile rp_usb_stats_t rp_usb_stats;

#ifdef __cplusplus
}
#endif

#endif // RP_USB_H
