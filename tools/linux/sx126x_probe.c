//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
//*******************************************************
// SX126x probe for Linux spidev + gpio character device
//*******************************************************
// Checks wiring of a SX126x module (e.g. Heltec HT-RA62) and measures
// SPI, GPIO and DIO1 event latencies.
//
// build: gcc -O2 -Wall -o sx126x_probe sx126x_probe.c
// run:   ./sx126x_probe -s /dev/spidev0.0 [-g /dev/gpiochip3] [-r 20 -b 21 -d 22]
//
// If -g is omitted, the gpiochip is searched on the same USB device as the
// spidev, which is the case for DLN2 adapters like the pico-usb-io-board.
// For DLN2 adapters the spidev nodes and their permissions come from
// https://github.com/ipmgroup/dln2-spidev (load with max_speed_hz >= -f).
//*******************************************************

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <poll.h>
#include <time.h>
#include <dirent.h>
#include <limits.h>
#include <sys/ioctl.h>
#include <linux/gpio.h>
#include <linux/spi/spidev.h>


static int spi_fd = -1;
static uint32_t spi_speed = 5681818; // highest error-free SCK for HT-RA62 on pico-usb-io-board
static int rst_fd = -1, busy_fd = -1, dio1_fd = -1;


static uint64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + ts.tv_nsec;
}

static void sleep_ms(unsigned ms)
{
    struct timespec ts = { ms / 1000, (ms % 1000) * 1000000l };
    nanosleep(&ts, NULL);
}

static void die(const char* msg)
{
    perror(msg);
    exit(1);
}


//-- SPI

static void spi_open(const char* path)
{
    spi_fd = open(path, O_RDWR);
    if (spi_fd < 0) die(path);

    uint8_t mode = SPI_MODE_0;
    uint8_t bits = 8;
    if (ioctl(spi_fd, SPI_IOC_WR_MODE, &mode) < 0) die("SPI_IOC_WR_MODE");
    if (ioctl(spi_fd, SPI_IOC_WR_BITS_PER_WORD, &bits) < 0) die("SPI_IOC_WR_BITS_PER_WORD");
    if (ioctl(spi_fd, SPI_IOC_WR_MAX_SPEED_HZ, &spi_speed) < 0) die("SPI_IOC_WR_MAX_SPEED_HZ");
}

static void spi_transfer(const uint8_t* tx, uint8_t* rx, uint32_t len)
{
    struct spi_ioc_transfer xfer;
    memset(&xfer, 0, sizeof(xfer));
    xfer.tx_buf = (uintptr_t)tx;
    xfer.rx_buf = (uintptr_t)rx;
    xfer.len = len;
    xfer.speed_hz = spi_speed;
    xfer.bits_per_word = 8;
    if (ioctl(spi_fd, SPI_IOC_MESSAGE(1), &xfer) < 0) die("SPI_IOC_MESSAGE");
}


//-- GPIO

static int gpio_request(int chip_fd, unsigned line, uint64_t flags, int out_value)
{
    struct gpio_v2_line_request req;
    memset(&req, 0, sizeof(req));
    req.offsets[0] = line;
    req.num_lines = 1;
    strcpy(req.consumer, "sx126x_probe");
    req.config.flags = flags;
    if (flags & GPIO_V2_LINE_FLAG_OUTPUT) {
        req.config.num_attrs = 1;
        req.config.attrs[0].attr.id = GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES;
        req.config.attrs[0].attr.values = out_value ? 1 : 0;
        req.config.attrs[0].mask = 1;
    }
    if (ioctl(chip_fd, GPIO_V2_GET_LINE_IOCTL, &req) < 0) {
        fprintf(stderr, "gpio line %u: ", line);
        die("GPIO_V2_GET_LINE_IOCTL");
    }
    return req.fd;
}

static void gpio_write(int fd, int value)
{
    struct gpio_v2_line_values v = { .bits = value ? 1 : 0, .mask = 1 };
    if (ioctl(fd, GPIO_V2_LINE_SET_VALUES_IOCTL, &v) < 0) die("GPIO_V2_LINE_SET_VALUES_IOCTL");
}

static int gpio_read(int fd)
{
    struct gpio_v2_line_values v = { .bits = 0, .mask = 1 };
    if (ioctl(fd, GPIO_V2_LINE_GET_VALUES_IOCTL, &v) < 0) die("GPIO_V2_LINE_GET_VALUES_IOCTL");
    return (v.bits & 1) ? 1 : 0;
}

// finds the gpiochip of the DLN2 adapter which provides the spidev
static int find_gpiochip_for_spidev(const char* spidev_path, char* out, size_t outlen)
{
    char resolved[PATH_MAX];
    if (!realpath(spidev_path, resolved)) return -1; // resolves /dev/mlrs/spidev-<serial>
    const char* name = strrchr(resolved, '/');
    name = name ? name + 1 : resolved;

    char link[PATH_MAX + 64], dir[PATH_MAX];
    snprintf(link, sizeof(link), "/sys/class/spidev/%s/device", name);
    if (!realpath(link, dir)) return -1;

    // walk up until a directory contains a dln2-gpio.* entry
    for (int up = 0; up < 6; up++) {
        char* slash = strrchr(dir, '/');
        if (!slash || slash == dir) return -1;
        *slash = '\0';

        DIR* d = opendir(dir);
        if (!d) return -1;
        struct dirent* e;
        while ((e = readdir(d))) {
            if (strncmp(e->d_name, "dln2-gpio.", 10)) continue;
            char sub[PATH_MAX + 256];
            snprintf(sub, sizeof(sub), "%s/%s", dir, e->d_name);
            DIR* d2 = opendir(sub);
            if (!d2) continue;
            struct dirent* e2;
            while ((e2 = readdir(d2))) {
                if (!strncmp(e2->d_name, "gpiochip", 8)) {
                    snprintf(out, outlen, "/dev/%s", e2->d_name);
                    closedir(d2);
                    closedir(d);
                    return 0;
                }
            }
            closedir(d2);
        }
        closedir(d);
    }
    return -1;
}


//-- SX126x

#define SX126X_STATUS_MODE(s)    (((s) >> 4) & 0x07)
#define SX126X_STATUS_CMD(s)     (((s) >> 1) & 0x07)
#define SX126X_IRQ_RX_TX_TIMEOUT 0x0200
#define SX126X_XOSC_START_ERR    0x0020

static const char* mode_str(uint8_t mode)
{
    switch (mode) {
        case 2: return "STBY_RC";
        case 3: return "STBY_XOSC";
        case 4: return "FS";
        case 5: return "RX";
        case 6: return "TX";
    }
    return "?";
}

static int wait_on_busy(unsigned timeout_ms)
{
    uint64_t tmo = now_ns() + (uint64_t)timeout_ms * 1000000ull;
    while (gpio_read(busy_fd)) {
        if (now_ns() > tmo) return -1;
    }
    return 0;
}

static void sx_cmd(const uint8_t* tx, uint8_t* rx, uint32_t len)
{
    uint8_t dummy[64];
    if (wait_on_busy(100) < 0) fprintf(stderr, "  warning: BUSY stuck high before cmd 0x%02X\n", tx[0]);
    spi_transfer(tx, rx ? rx : dummy, len);
}

static uint8_t sx_get_status(void)
{
    uint8_t tx[2] = { 0xC0, 0x00 }, rx[2];
    sx_cmd(tx, rx, 2);
    return rx[1];
}

static void sx_read_register(uint16_t adr, uint8_t* data, uint8_t len)
{
    uint8_t tx[64] = { 0x1D, adr >> 8, adr & 0xFF, 0x00 }, rx[64];
    sx_cmd(tx, rx, 4 + len);
    memcpy(data, rx + 4, len);
}

static uint16_t sx_get_device_errors(void)
{
    uint8_t tx[4] = { 0x17, 0, 0, 0 }, rx[4];
    sx_cmd(tx, rx, 4);
    return ((uint16_t)rx[2] << 8) | rx[3];
}

static uint16_t sx_get_irq_status(void)
{
    uint8_t tx[4] = { 0x12, 0, 0, 0 }, rx[4];
    sx_cmd(tx, rx, 4);
    return ((uint16_t)rx[2] << 8) | rx[3];
}

#define SX_CMD(...) do { const uint8_t _c[] = { __VA_ARGS__ }; sx_cmd(_c, NULL, sizeof(_c)); } while (0)


//-- stats

typedef struct { double min, max, sum; int n; } tStat;

static void stat_add(tStat* s, double v)
{
    if (!s->n || v < s->min) s->min = v;
    if (!s->n || v > s->max) s->max = v;
    s->sum += v;
    s->n++;
}

static void stat_print(const char* name, tStat* s)
{
    if (!s->n) { printf("  %-28s no samples\n", name); return; }
    printf("  %-28s avg %8.1f us   min %8.1f us   max %8.1f us   (n=%d)\n",
           name, s->sum / s->n, s->min, s->max, s->n);
}


static void usage(const char* prog)
{
    fprintf(stderr,
        "usage: %s -s SPIDEV [-g GPIOCHIP] [-r RST] [-b BUSY] [-d DIO1] [-f HZ] [-n N]\n"
        "  defaults: -r 20 -b 21 -d 22 -f 5681818 -n 200, gpiochip found from spidev\n", prog);
    exit(2);
}


int main(int argc, char** argv)
{
    const char* spidev = NULL;
    char gpiochip[PATH_MAX] = "";
    unsigned rst_line = 20, busy_line = 21, dio1_line = 22;
    int n = 200;

    int opt;
    while ((opt = getopt(argc, argv, "s:g:r:b:d:f:n:h")) != -1) {
        switch (opt) {
            case 's': spidev = optarg; break;
            case 'g': snprintf(gpiochip, sizeof(gpiochip), "%s", optarg); break;
            case 'r': rst_line = atoi(optarg); break;
            case 'b': busy_line = atoi(optarg); break;
            case 'd': dio1_line = atoi(optarg); break;
            case 'f': spi_speed = atoi(optarg); break;
            case 'n': n = atoi(optarg); break;
            default: usage(argv[0]);
        }
    }
    if (!spidev) usage(argv[0]);
    if (!gpiochip[0] && find_gpiochip_for_spidev(spidev, gpiochip, sizeof(gpiochip)) < 0) {
        fprintf(stderr, "no gpiochip found for %s, use -g\n", spidev);
        return 1;
    }

    printf("spidev %s @ %u Hz, %s: RST=%u BUSY=%u DIO1=%u\n",
           spidev, spi_speed, gpiochip, rst_line, busy_line, dio1_line);

    spi_open(spidev);
    int chip_fd = open(gpiochip, O_RDWR);
    if (chip_fd < 0) die(gpiochip);
    rst_fd = gpio_request(chip_fd, rst_line, GPIO_V2_LINE_FLAG_OUTPUT, 1);
    busy_fd = gpio_request(chip_fd, busy_line, GPIO_V2_LINE_FLAG_INPUT, 0);
    dio1_fd = gpio_request(chip_fd, dio1_line,
                           GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_EDGE_RISING | GPIO_V2_LINE_FLAG_EDGE_FALLING, 0);

    int fails = 0;

    //-- reset

    printf("\n[1] reset\n");
    gpio_write(rst_fd, 0);
    sleep_ms(5);
    gpio_write(rst_fd, 1);
    uint64_t t0 = now_ns();
    if (wait_on_busy(500) < 0) {
        printf("  FAIL: BUSY did not go low after reset\n");
        fails++;
    } else {
        printf("  BUSY low %.1f ms after reset\n", (now_ns() - t0) / 1e6);
    }

    //-- identification

    printf("\n[2] identification\n");
    uint8_t status = sx_get_status();
    printf("  status 0x%02X, mode %s\n", status, mode_str(SX126X_STATUS_MODE(status)));
    if (status == 0x00 || status == 0xFF) {
        printf("  FAIL: no response on MISO\n");
        fails++;
    }

    char version[17] = { 0 };
    sx_read_register(0x0320, (uint8_t*)version, 16);
    for (int i = 0; i < 16; i++) if (version[i] && (version[i] < 32 || version[i] > 126)) version[i] = '.';
    printf("  version string \"%s\"\n", version);
    if (strncmp(version, "SX126", 5)) {
        printf("  FAIL: version string does not start with \"SX126\"\n");
        fails++;
    }

    //-- TCXO on DIO3, as done by the mLRS driver

    printf("\n[3] TCXO 1.8 V on DIO3, 1 ms start\n");
    SX_CMD(0x80, 0x00);                   // SetStandby(STDBY_RC)
    SX_CMD(0x07, 0x00, 0x00);             // ClearDeviceErrors
    SX_CMD(0x97, 0x02, 0x00, 0x00, 0x40); // SetDio3AsTcxoCtrl(1.8 V, 1 ms)
    SX_CMD(0x07, 0x00, 0x00);             // ClearDeviceErrors, XOSC_START_ERR is expected here
    SX_CMD(0x89, 0x7F);                   // Calibrate(all), takes a few ms with BUSY high
    int busy_during_cal = gpio_read(busy_fd);
    uint64_t t_cal = now_ns();
    wait_on_busy(100);
    printf("  BUSY %s during calibration, low after %.1f ms\n",
           busy_during_cal ? "high" : "LOW", (now_ns() - t_cal) / 1e6);
    if (!busy_during_cal) {
        printf("  FAIL: BUSY not high during calibration (BUSY not wired?)\n");
        fails++;
    }
    uint16_t errors = sx_get_device_errors();
    SX_CMD(0x80, 0x01);                   // SetStandby(STDBY_XOSC)
    status = sx_get_status();
    printf("  device errors 0x%04X, mode %s\n", errors, mode_str(SX126X_STATUS_MODE(status)));
    if (errors & SX126X_XOSC_START_ERR) {
        printf("  FAIL: XOSC_START_ERR, TCXO did not start\n");
        fails++;
    } else if (SX126X_STATUS_MODE(status) != 3) {
        printf("  FAIL: not in STBY_XOSC\n");
        fails++;
    } else if (errors) {
        printf("  warning: calibration errors\n");
    } else {
        printf("  ok\n");
    }

    //-- latencies

    printf("\n[4] latencies\n");
    tStat st_spi = { 0 }, st_gpio = { 0 }, st_cmd = { 0 };
    for (int i = 0; i < n; i++) {
        uint8_t tx[2] = { 0xC0, 0x00 }, rx[2];
        uint64_t t = now_ns();
        spi_transfer(tx, rx, 2);
        stat_add(&st_spi, (now_ns() - t) / 1e3);

        t = now_ns();
        gpio_read(busy_fd);
        stat_add(&st_gpio, (now_ns() - t) / 1e3);

        t = now_ns();
        sx_get_status();
        stat_add(&st_cmd, (now_ns() - t) / 1e3);
    }
    {
        uint8_t tx[4 + 64] = { 0x1E, 0x00, 0x00 }, rx[4 + 64];
        tStat st_buf = { 0 };
        for (int i = 0; i < n; i++) {
            uint64_t t = now_ns();
            spi_transfer(tx, rx, sizeof(tx));
            stat_add(&st_buf, (now_ns() - t) / 1e3);
        }
        stat_print("SPI 2 bytes", &st_spi);
        stat_print("SPI 67 bytes (ReadBuffer)", &st_buf);
    }
    stat_print("GPIO read", &st_gpio);
    stat_print("BUSY wait + SPI command", &st_cmd);

    //-- DIO1 event, RX timeout of 1 ms at 868 MHz, nothing is transmitted

    printf("\n[5] DIO1 event (868 MHz, 1 ms TCXO start + 1 ms RX timeout)\n");
    SX_CMD(0x8A, 0x01);                         // SetPacketType(LoRa)
    SX_CMD(0x98, 0xD7, 0xDB);                   // CalibrateImage(863-870 MHz)
    SX_CMD(0x86, 0x36, 0x40, 0x00, 0x00);       // SetRfFrequency(868 MHz)
    SX_CMD(0x08, 0x02, 0x00, 0x02, 0x00, 0, 0, 0, 0); // SetDioIrqParams(timeout -> DIO1)
    SX_CMD(0x93, 0x40);                         // SetRxTxFallbackMode(FS), as mLRS does
    // the TCXO start delay still applies to every SetRx, so it is subtracted below

    struct gpio_v2_line_event ev;
    while (1) { // flush stale events
        struct pollfd p = { .fd = dio1_fd, .events = POLLIN };
        if (poll(&p, 1, 0) <= 0) break;
        if (read(dio1_fd, &ev, sizeof(ev)) <= 0) break;
    }

    tStat st_kernel = { 0 }, st_user = { 0 };
    int missed = 0, irq_mismatch = 0;
    int m = n / 4 > 0 ? n / 4 : 1;
    for (int i = 0; i < m; i++) {
        SX_CMD(0x02, 0xFF, 0xFF);               // ClearIrqStatus
        wait_on_busy(100);
        uint8_t tx[4] = { 0x82, 0x00, 0x00, 0x40 }; // SetRx(64 * 15.625 us = 1 ms)
        spi_transfer(tx, (uint8_t[4]){ 0 }, 4);
        uint64_t t_rx = now_ns();

        int got = 0;
        while (!got) {
            struct pollfd p = { .fd = dio1_fd, .events = POLLIN };
            if (poll(&p, 1, 100) <= 0) break;
            if (read(dio1_fd, &ev, sizeof(ev)) != sizeof(ev)) break;
            if (ev.id == GPIO_V2_LINE_EVENT_RISING_EDGE) got = 1;
        }
        uint64_t t_user = now_ns();
        if (!got) {
            missed++;
            continue;
        }
        stat_add(&st_kernel, ((double)ev.timestamp_ns - t_rx) / 1e3 - 2000.0);
        stat_add(&st_user, ((double)t_user - t_rx) / 1e3 - 2000.0);
        if (!(sx_get_irq_status() & SX126X_IRQ_RX_TX_TIMEOUT)) irq_mismatch++;
    }
    // reference: the same timeout seen by polling the irq status over SPI
    tStat st_poll = { 0 };
    for (int i = 0; i < m; i++) {
        SX_CMD(0x02, 0xFF, 0xFF);
        wait_on_busy(100);
        uint8_t tx[4] = { 0x82, 0x00, 0x00, 0x40 };
        spi_transfer(tx, (uint8_t[4]){ 0 }, 4);
        uint64_t t_rx = now_ns();
        uint64_t tmo = t_rx + 100000000ull;
        while (!(sx_get_irq_status() & SX126X_IRQ_RX_TX_TIMEOUT) && now_ns() < tmo) {}
        stat_add(&st_poll, (now_ns() - t_rx) / 1e3 - 2000.0);
    }
    while (1) {
        struct pollfd p = { .fd = dio1_fd, .events = POLLIN };
        if (poll(&p, 1, 0) <= 0) break;
        if (read(dio1_fd, &ev, sizeof(ev)) <= 0) break;
    }

    SX_CMD(0x02, 0xFF, 0xFF);
    SX_CMD(0x80, 0x00);                         // SetStandby(STDBY_RC)

    stat_print("irq flag by SPI polling - 2 ms", &st_poll);
    stat_print("DIO1 kernel timestamp - 2 ms", &st_kernel);
    stat_print("DIO1 in userspace - 2 ms", &st_user);
    if (missed) {
        printf("  FAIL: %d of %d DIO1 events missed (DIO1 not wired?)\n", missed, m);
        fails++;
    }
    if (irq_mismatch) printf("  warning: %d events without RX_TX_TIMEOUT irq flag\n", irq_mismatch);

    printf("\n%s\n", fails ? "FAILED" : "PASSED");

    close(dio1_fd);
    close(busy_fd);
    close(rst_fd);
    close(chip_fd);
    close(spi_fd);
    return fails ? 1 : 0;
}
