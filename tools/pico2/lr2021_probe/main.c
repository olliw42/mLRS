// LR2021 SPI probe for Pico 2 + Core2021-HF
// Wiring: docs/Pico2-Core2021-pinout.md (SPI0 GP16..GP19, BUSY GP20, DIO11 GP21, RESET GP22)
// Resets the LR2021, reads GetStatus (0x0100) and GetVersion (0x0101) like
// mLRS/modules/sx12xx-lib/src/lr20xx.cpp, prints on USB CDC and keeps the
// result in g_probe so it can be read over SWD.

#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/spi.h"
#include "hardware/gpio.h"

#define LR_SPI      spi0
#define PIN_MISO    16
#define PIN_NSS     17
#define PIN_SCK     18
#define PIN_MOSI    19
#define PIN_BUSY    20
#define PIN_DIO11   21
#define PIN_RESET   22

typedef struct {
    uint32_t magic;          // 0x4C523231 "LR21"
    uint32_t loops;
    uint32_t busy_before_reset;
    uint32_t busy_in_reset;
    uint32_t busy_wait_us;   // time for BUSY to drop after reset
    uint32_t busy_timeout;
    uint8_t  status[2];      // from GetStatus
    uint8_t  version[4];     // stat1 stat2 fw_major fw_minor
    uint32_t ok;             // 1 when version looks valid
} probe_t;

volatile probe_t g_probe = { .magic = 0x4C523231 };

static bool wait_busy(uint32_t timeout_us, uint32_t *took)
{
    absolute_time_t t0 = get_absolute_time();
    while (gpio_get(PIN_BUSY)) {
        if (absolute_time_diff_us(t0, get_absolute_time()) > timeout_us) return false;
    }
    if (took) *took = (uint32_t)absolute_time_diff_us(t0, get_absolute_time());
    return true;
}

static inline void nss(bool level) { gpio_put(PIN_NSS, level); }

static void lr_cmd(uint16_t op, uint8_t *st)
{
    uint8_t tx[2] = { (uint8_t)(op >> 8), (uint8_t)op };
    wait_busy(100000, NULL);
    nss(0);
    spi_write_read_blocking(LR_SPI, tx, st, 2);
    nss(1);
}

static void lr_read(uint16_t op, uint8_t *rx, size_t len)
{
    uint8_t st[2];
    lr_cmd(op, st);
    uint8_t zeros[8] = {0};
    wait_busy(100000, NULL);
    nss(0);
    spi_write_read_blocking(LR_SPI, zeros, rx, len);
    nss(1);
}

static void lr_reset(void)
{
    g_probe.busy_before_reset = gpio_get(PIN_BUSY);
    gpio_put(PIN_RESET, 0);
    sleep_ms(2);
    g_probe.busy_in_reset = gpio_get(PIN_BUSY);
    gpio_put(PIN_RESET, 1);
    sleep_ms(1);
    uint32_t took = 0;
    g_probe.busy_timeout = wait_busy(500000, &took) ? 0 : 1;
    g_probe.busy_wait_us = took;
}

int main(void)
{
    stdio_init_all();

    gpio_init(PIN_RESET); gpio_set_dir(PIN_RESET, GPIO_OUT); gpio_put(PIN_RESET, 1);
    gpio_init(PIN_NSS);   gpio_set_dir(PIN_NSS, GPIO_OUT);   gpio_put(PIN_NSS, 1);
    gpio_init(PIN_BUSY);  gpio_set_dir(PIN_BUSY, GPIO_IN);   gpio_pull_up(PIN_BUSY);
    gpio_init(PIN_DIO11); gpio_set_dir(PIN_DIO11, GPIO_IN);  gpio_pull_down(PIN_DIO11);

    spi_init(LR_SPI, 4 * 1000 * 1000);
    spi_set_format(LR_SPI, 8, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);
    gpio_set_function(PIN_MISO, GPIO_FUNC_SPI);
    gpio_set_function(PIN_SCK, GPIO_FUNC_SPI);
    gpio_set_function(PIN_MOSI, GPIO_FUNC_SPI);

    lr_reset();

    while (true) {
        uint8_t st[2], ver[4];
        lr_cmd(0x0100, st);
        lr_read(0x0101, ver, 4);
        g_probe.status[0] = st[0]; g_probe.status[1] = st[1];
        for (int i = 0; i < 4; i++) g_probe.version[i] = ver[i];
        // a missing chip reads 0x00 or 0xFF everywhere
        bool all00 = !(ver[0] | ver[1] | ver[2] | ver[3]);
        bool allff = (ver[0] & ver[1] & ver[2] & ver[3]) == 0xFF;
        g_probe.ok = (!all00 && !allff) ? 1 : 0;
        g_probe.loops++;

        printf("LR2021 probe #%lu: busy(before/in reset)=%lu/%lu busy_wait=%luus timeout=%lu "
               "status=%02X %02X version=%02X %02X %02X %02X fw=%u.%u dio11=%d %s\n",
               (unsigned long)g_probe.loops,
               (unsigned long)g_probe.busy_before_reset, (unsigned long)g_probe.busy_in_reset,
               (unsigned long)g_probe.busy_wait_us, (unsigned long)g_probe.busy_timeout,
               st[0], st[1], ver[0], ver[1], ver[2], ver[3], ver[2], ver[3],
               gpio_get(PIN_DIO11), g_probe.ok ? "OK" : "NO CHIP");
        sleep_ms(1000);
    }
}
