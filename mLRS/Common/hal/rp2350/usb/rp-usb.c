//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
//*******************************************************
// RP2350 USB, two CDC ports, TinyUSB runs on core 1
//*******************************************************

#include <string.h>
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "pico/unique_id.h"
#include "pico/bootrom.h"
#include "hardware/sync.h"
#include "tusb.h"
#include "rp-usb.h"


//-------------------------------------------------------
// ring buffers, one writer core and one reader core each
//-------------------------------------------------------

#define RING_TX_SIZE  4096 // device -> host, MUST be 2^N
#define RING_RX_SIZE  4096 // host -> device, MUST be 2^N

typedef struct {
    volatile uint32_t head; // written by the producer
    volatile uint32_t tail; // written by the consumer
    uint32_t mask;
    uint8_t* buf;
} ring_t;

static uint8_t tx_mem[2][RING_TX_SIZE];
static uint8_t rx_mem[2][RING_RX_SIZE];

static ring_t ring_tx[2]; // core 0 writes, core 1 reads
static ring_t ring_rx[2]; // core 1 writes, core 0 reads

volatile rp_usb_stats_t rp_usb_stats;

static const char* usb_product = "mLRS";
static const char* usb_port1_name = "mLRS CLI";
static volatile bool usb_core1_ready = false;


static inline uint32_t ring_used(ring_t* r)
{
    return (r->head - r->tail) & r->mask;
}

static inline uint32_t ring_free(ring_t* r)
{
    return r->mask - ring_used(r);
}

static uint32_t ring_put(ring_t* r, const uint8_t* data, uint32_t len)
{
    uint32_t head = r->head;
    uint32_t n = ring_free(r);
    if (len > n) len = n;
    for (uint32_t i = 0; i < len; i++) {
        r->buf[head] = data[i];
        head = (head + 1) & r->mask;
    }
    __dmb(); // data before index
    r->head = head;
    return len;
}

static uint32_t ring_get(ring_t* r, uint8_t* data, uint32_t len)
{
    uint32_t tail = r->tail;
    uint32_t n = ring_used(r);
    if (len > n) len = n;
    __dmb(); // index before data
    for (uint32_t i = 0; i < len; i++) {
        data[i] = r->buf[tail];
        tail = (tail + 1) & r->mask;
    }
    __dmb();
    r->tail = tail;
    return len;
}


//-------------------------------------------------------
// core 0 side
//-------------------------------------------------------

uint16_t rp_usb_tx_free(uint8_t port)
{
    uint32_t n = ring_free(&ring_tx[port]);
    return (n > UINT16_MAX) ? UINT16_MAX : n;
}

void rp_usb_putbuf(uint8_t port, const uint8_t* buf, uint16_t len)
{
    uint32_t n = ring_put(&ring_tx[port], buf, len);
    if (n < len) rp_usb_stats.tx_dropped[port] += len - n;
}

uint16_t rp_usb_rx_available(uint8_t port)
{
    uint32_t n = ring_used(&ring_rx[port]);
    return (n > UINT16_MAX) ? UINT16_MAX : n;
}

uint8_t rp_usb_getc(uint8_t port)
{
    uint8_t c = 0;
    ring_get(&ring_rx[port], &c, 1);
    return c;
}

void rp_usb_rx_flush(uint8_t port)
{
    ring_t* r = &ring_rx[port];
    r->tail = r->head;
}

void rp_usb_tx_flush(uint8_t port)
{
    // nothing queued in hardware we could wait for from core 0
    (void)port;
}


//-------------------------------------------------------
// core 1
//-------------------------------------------------------

static void usb_pump(uint8_t port)
{
    uint8_t buf[64];

    // host -> device, only take what fits into the ring, TinyUSB keeps the rest
    if (tud_cdc_n_available(port)) {
        uint32_t n = ring_free(&ring_rx[port]);
        if (n > sizeof(buf)) n = sizeof(buf);
        if (n) {
            n = tud_cdc_n_read(port, buf, n);
            ring_put(&ring_rx[port], buf, n);
            rp_usb_stats.rx_bytes[port] += n;
        }
    }

    // device -> host
    // CDC0 (serial) sends as soon as the device is configured: Android GCS apps
    // (QGC, MAVLink usb-serial libs) do not always raise DTR. If nobody reads,
    // the TinyUSB fifo and then our ring fill up and new bytes are dropped,
    // mLRS never blocks. CDC1 (cli/debug) still waits for DTR, as a terminal sets it.
    bool open = (port == RP_USB_PORT_SERIAL) ? tud_mounted() : tud_cdc_n_connected(port);
    if (!open) {
        uint32_t used = ring_used(&ring_tx[port]);
        if (used) {
            ring_t* r = &ring_tx[port];
            r->tail = (r->tail + used) & r->mask;
        }
        return;
    }
    uint32_t n = tud_cdc_n_write_available(port);
    if (n > sizeof(buf)) n = sizeof(buf);
    if (n) {
        n = ring_get(&ring_tx[port], buf, n);
        if (n) {
            tud_cdc_n_write(port, buf, n);
            tud_cdc_n_write_flush(port);
            rp_usb_stats.tx_bytes[port] += n;
        }
    }
}


static void core1_main(void)
{
    multicore_lockout_victim_init(); // core 0 may write the setup to flash

    tusb_init();
    usb_core1_ready = true;

    while (1) {
        tud_task();
        usb_pump(RP_USB_PORT_SERIAL);
        usb_pump(RP_USB_PORT_COM);
        rp_usb_stats.core1_loops++;
    }
}


void rp_usb_init(const char* product, const char* port1_name)
{
    static bool started = false;
    if (started) return;
    started = true;

    if (product) usb_product = product;
    if (port1_name) usb_port1_name = port1_name;

    for (uint8_t i = 0; i < 2; i++) {
        ring_tx[i].buf = tx_mem[i];
        ring_tx[i].mask = RING_TX_SIZE - 1;
        ring_tx[i].head = ring_tx[i].tail = 0;
        ring_rx[i].buf = rx_mem[i];
        ring_rx[i].mask = RING_RX_SIZE - 1;
        ring_rx[i].head = ring_rx[i].tail = 0;
    }

    // core 1 may be left parked by a debugger reset or a previous run, reset it before the launch handshake
    multicore_reset_core1();
    multicore_launch_core1(core1_main);
    absolute_time_t until = make_timeout_time_ms(1000);
    while (!usb_core1_ready && !time_reached(until)) tight_loop_contents();
}


// 1200 baud touch on the COM port reboots into BOOTSEL, as on Arduino boards
void tud_cdc_line_coding_cb(uint8_t itf, cdc_line_coding_t const* p_line_coding)
{
    if (itf == RP_USB_PORT_COM && p_line_coding->bit_rate == 1200) {
        reset_usb_boot(0, 0);
    }
}


//-------------------------------------------------------
// descriptors
//-------------------------------------------------------

#define USB_VID   0x2E8A // Raspberry Pi
#define USB_PID   0x4D4C // "ML", bench use only, not an allocated PID
#define USB_BCD   0x0200

static tusb_desc_device_t const desc_device = {
    .bLength            = sizeof(tusb_desc_device_t),
    .bDescriptorType    = TUSB_DESC_DEVICE,
    .bcdUSB             = USB_BCD,
    .bDeviceClass       = TUSB_CLASS_MISC,
    .bDeviceSubClass    = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol    = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0    = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor           = USB_VID,
    .idProduct          = USB_PID,
    .bcdDevice          = 0x0100,
    .iManufacturer      = 0x01,
    .iProduct           = 0x02,
    .iSerialNumber      = 0x03,
    .bNumConfigurations = 0x01
};

uint8_t const* tud_descriptor_device_cb(void)
{
    return (uint8_t const*)&desc_device;
}


enum {
    ITF_NUM_CDC_0 = 0,
    ITF_NUM_CDC_0_DATA,
    ITF_NUM_CDC_1,
    ITF_NUM_CDC_1_DATA,
    ITF_NUM_TOTAL
};

#define EPNUM_CDC_0_NOTIF   0x81
#define EPNUM_CDC_0_OUT     0x02
#define EPNUM_CDC_0_IN      0x82
#define EPNUM_CDC_1_NOTIF   0x83
#define EPNUM_CDC_1_OUT     0x04
#define EPNUM_CDC_1_IN      0x84

#define CONFIG_TOTAL_LEN    (TUD_CONFIG_DESC_LEN + CFG_TUD_CDC * TUD_CDC_DESC_LEN)

static uint8_t const desc_configuration[] = {
    TUD_CONFIG_DESCRIPTOR(1, ITF_NUM_TOTAL, 0, CONFIG_TOTAL_LEN, 0x00, 250),
    TUD_CDC_DESCRIPTOR(ITF_NUM_CDC_0, 4, EPNUM_CDC_0_NOTIF, 8, EPNUM_CDC_0_OUT, EPNUM_CDC_0_IN, 64),
    TUD_CDC_DESCRIPTOR(ITF_NUM_CDC_1, 5, EPNUM_CDC_1_NOTIF, 8, EPNUM_CDC_1_OUT, EPNUM_CDC_1_IN, 64),
};

uint8_t const* tud_descriptor_configuration_cb(uint8_t index)
{
    (void)index;
    return desc_configuration;
}


static uint16_t desc_str[33];

uint16_t const* tud_descriptor_string_cb(uint8_t index, uint16_t langid)
{
    (void)langid;
    char serial[2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1];
    const char* str;

    switch (index) {
    case 0:
        desc_str[1] = 0x0409; // English
        desc_str[0] = (uint16_t)((TUSB_DESC_STRING << 8) | 4);
        return desc_str;
    case 1: str = "mLRS"; break;
    case 2: str = usb_product; break;
    case 3:
        pico_get_unique_board_id_string(serial, sizeof(serial));
        str = serial;
        break;
    case 4: str = "mLRS Serial"; break;
    case 5: str = usb_port1_name; break;
    default: return NULL;
    }

    uint8_t len = strlen(str);
    if (len > 32) len = 32;
    for (uint8_t i = 0; i < len; i++) desc_str[1 + i] = str[i];
    desc_str[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2 * len + 2));
    return desc_str;
}
