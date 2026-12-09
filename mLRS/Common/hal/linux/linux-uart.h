//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
//*******************************************************
// Linux serial ports.
// SPEC is "pty", "stdio", "tcp:PORT" or a device path.
//*******************************************************
#ifndef LINUX_UART_H
#define LINUX_UART_H
#pragma once


#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <pthread.h>
#include <poll.h>
#include <termios.h>
#include <stdlib.h>
#include <errno.h>
// The firmware has a global named bind. Hide the libc function.
#define bind linux_sock_bind
#include <netinet/in.h>
#include <sys/socket.h>
#undef bind
#include "linux-config.h"


typedef enum {
    XUART_PARITY_NO = 0,
    XUART_PARITY_EVEN,
    XUART_PARITY_ODD,
    XUART_PARITY_MAKEITU32 = UINT32_MAX,
} UARTPARITYENUM;

typedef enum {
    UART_STOPBIT_1 = 0,
    UART_STOPBIT_2,
    UART_STOPBIT_MAKEITU32 = UINT32_MAX,
} UARTSTOPBITENUM;


struct tLinuxPort {
    int fd;
    int listen_fd;
    bool is_stdio;
    bool is_tty;
    pthread_mutex_t mu;
    uint8_t rx[4096];
    uint8_t tx[8192];
    uint16_t rx_r, rx_n;
    uint16_t tx_r, tx_n;
    const char* label;
};


static tLinuxPort linux_port_b;
static tLinuxPort linux_port_c;


static uint16_t linux_port_space(tLinuxPort* p, uint16_t cap)
{
    return cap - p->tx_n;
}


static void linux_port_push_rx(tLinuxPort* p, const uint8_t* data, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++) {
        if (p->rx_n >= sizeof(p->rx)) break;
        uint16_t w = (p->rx_r + p->rx_n) % sizeof(p->rx);
        p->rx[w] = data[i];
        p->rx_n++;
    }
}


static void* linux_port_thread(void* arg)
{
    tLinuxPort* p = (tLinuxPort*)arg;
    uint8_t buf[512];
    for (;;) {
        if (p->listen_fd >= 0 && p->fd < 0) {
            p->fd = accept(p->listen_fd, nullptr, nullptr);
            if (p->fd < 0) continue;
            fprintf(stderr, "%s    client connected\n", p->label);
        }
        if (p->fd < 0) { usleep(10000); continue; }

        pthread_mutex_lock(&p->mu);
        uint16_t n = p->tx_n;
        uint16_t r = p->tx_r;
        if (n > sizeof(buf)) n = sizeof(buf);
        for (uint16_t i = 0; i < n; i++) buf[i] = p->tx[(r + i) % sizeof(p->tx)];
        pthread_mutex_unlock(&p->mu);

        if (n) {
            int wr = p->is_stdio ? (int)write(1, buf, n) : (int)write(p->fd, buf, n);
            if (wr > 0) {
                pthread_mutex_lock(&p->mu);
                p->tx_r = (p->tx_r + wr) % sizeof(p->tx);
                p->tx_n -= wr;
                pthread_mutex_unlock(&p->mu);
            }
        }

        int rfd = p->is_stdio ? 0 : p->fd;
        struct pollfd pol = { .fd = rfd, .events = POLLIN };
        // Always wait a little. A zero timeout busy-spins when the peer
        // is not reading, and that starves the bytes coming the other way.
        if (poll(&pol, 1, 5) <= 0) continue;
        int rd = (int)read(rfd, buf, sizeof(buf));
        if (rd > 0) {
            pthread_mutex_lock(&p->mu);
            linux_port_push_rx(p, buf, rd);
            pthread_mutex_unlock(&p->mu);
        } else if (rd == 0 && p->listen_fd >= 0) {
            close(p->fd);
            p->fd = -1;
            fprintf(stderr, "%s    client closed\n", p->label);
        }
    }
    return nullptr;
}


static void linux_port_tty(int fd, uint32_t baud)
{
    struct termios t;
    if (tcgetattr(fd, &t)) return;
    cfmakeraw(&t);
    t.c_cflag |= CLOCAL | CREAD;
    speed_t sp = B115200;
    if (baud == 57600) sp = B57600;
    else if (baud == 230400) sp = B230400;
    else if (baud == 460800) sp = B460800;
    else if (baud == 921600) sp = B921600;
    cfsetispeed(&t, sp);
    cfsetospeed(&t, sp);
    tcsetattr(fd, TCSANOW, &t);
}


static int linux_port_listen(int port)
{
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    int yes = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
    struct sockaddr_in a;
    memset(&a, 0, sizeof(a));
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    a.sin_port = htons(port);
    if (linux_sock_bind(fd, (struct sockaddr*)&a, sizeof(a)) || listen(fd, 1)) {
        perror("tcp listen");
        _exit(1);
    }
    return fd;
}


static void linux_port_open(tLinuxPort* p, const char* label, const char* spec, uint32_t baud)
{
    memset(p, 0, sizeof(*p));
    p->fd = -1;
    p->listen_fd = -1;
    p->label = label;
    pthread_mutex_init(&p->mu, nullptr);

    if (!strcmp(spec, "pty")) {
        p->fd = posix_openpt(O_RDWR | O_NOCTTY);
        if (p->fd < 0 || grantpt(p->fd) || unlockpt(p->fd)) {
            perror("pty");
            _exit(1);
        }
        fprintf(stderr, "%s    %s\n", label, ptsname(p->fd));
        // MAVLink is binary. The default pty line discipline is canonical
        // and holds bytes until a newline, so the GCS never sees a heartbeat.
        struct termios t;
        if (tcgetattr(p->fd, &t) == 0) {
            cfmakeraw(&t);
            tcsetattr(p->fd, TCSANOW, &t);
        }
        int flags = fcntl(p->fd, F_GETFL, 0);
        if (flags >= 0) fcntl(p->fd, F_SETFL, flags | O_NONBLOCK);
    } else if (!strcmp(spec, "stdio")) {
        p->is_stdio = true;
        fprintf(stderr, "%s    stdio\n", label);
    } else if (!strncmp(spec, "tcp:", 4)) {
        p->listen_fd = linux_port_listen(atoi(spec + 4));
        fprintf(stderr, "%s    tcp %s\n", label, spec + 4);
    } else {
        p->fd = open(spec, O_RDWR | O_NOCTTY);
        if (p->fd < 0) {
            perror(spec);
            _exit(1);
        }
        p->is_tty = true;
        linux_port_tty(p->fd, baud);
        fprintf(stderr, "%s    %s\n", label, spec);
    }

    pthread_t thread;
    pthread_create(&thread, nullptr, linux_port_thread, p);
}


static void linux_port_put(tLinuxPort* p, uint8_t* buf, uint16_t len)
{
    pthread_mutex_lock(&p->mu);
    for (uint16_t i = 0; i < len; i++) {
        if (p->tx_n >= sizeof(p->tx)) break;
        uint16_t w = (p->tx_r + p->tx_n) % sizeof(p->tx);
        p->tx[w] = buf[i];
        p->tx_n++;
    }
    pthread_mutex_unlock(&p->mu);
}


static uint16_t linux_port_notfull(tLinuxPort* p)
{
    pthread_mutex_lock(&p->mu);
    uint16_t free = sizeof(p->tx) - p->tx_n;
    pthread_mutex_unlock(&p->mu);
    return free > 64;
}


static uint16_t linux_port_available(tLinuxPort* p)
{
    pthread_mutex_lock(&p->mu);
    uint16_t n = p->rx_n;
    pthread_mutex_unlock(&p->mu);
    return n ? 1 : 0;
}


static uint16_t linux_port_bytes(tLinuxPort* p)
{
    pthread_mutex_lock(&p->mu);
    uint16_t n = p->rx_n;
    pthread_mutex_unlock(&p->mu);
    return n;
}


static char linux_port_getc(tLinuxPort* p)
{
    pthread_mutex_lock(&p->mu);
    char c = 0;
    if (p->rx_n) {
        c = p->rx[p->rx_r];
        p->rx_r = (p->rx_r + 1) % sizeof(p->rx);
        p->rx_n--;
    }
    pthread_mutex_unlock(&p->mu);
    return c;
}


static void linux_port_rx_flush(tLinuxPort* p)
{
    pthread_mutex_lock(&p->mu);
    p->rx_r = 0;
    p->rx_n = 0;
    pthread_mutex_unlock(&p->mu);
}


static void linux_port_tx_flush(tLinuxPort* p)
{
    pthread_mutex_lock(&p->mu);
    p->tx_r = 0;
    p->tx_n = 0;
    pthread_mutex_unlock(&p->mu);
}


static bool linux_uartb_opened = false;

void uartb_init(void)
{
    if (linux_uartb_opened) return;
    linux_uartb_opened = true;
#ifdef DEVICE_IS_TRANSMITTER
    uint32_t baud = TX_SERIAL_BAUDRATE;
#else
    uint32_t baud = RX_SERIAL_BAUDRATE;
#endif
    linux_port_open(&linux_port_b, "serial", linux_config.serial_spec, baud);
}

void uartb_setprotocol(uint32_t baud, UARTPARITYENUM parity, UARTSTOPBITENUM stopbits)
{
    (void)parity; (void)stopbits;
    if (!linux_uartb_opened) uartb_init();
    if (linux_port_b.is_tty) linux_port_tty(linux_port_b.fd, baud);
}

uint16_t uartb_tx_notfull(void) { return linux_port_notfull(&linux_port_b); }
void uartb_putbuf(uint8_t* buf, uint16_t len) { linux_port_put(&linux_port_b, buf, len); }
void uartb_tx_flush(void) { linux_port_tx_flush(&linux_port_b); }
uint16_t uartb_rx_available(void) { return linux_port_available(&linux_port_b); }
uint16_t uartb_rx_bytesavailable(void) { return linux_port_bytes(&linux_port_b); }
char uartb_getc(void) { return linux_port_getc(&linux_port_b); }
void uartb_rx_flush(void) { linux_port_rx_flush(&linux_port_b); }
uint8_t uartb_has_systemboot(void) { return 0; }


void uartc_init(void)
{
    // runs again after a parameter store; keep the first pty
    static bool opened = false;
    if (opened) return;
    opened = true;
    linux_port_open(&linux_port_c, "cli   ", linux_config.cli_spec, TX_COM_BAUDRATE);
}
uint16_t uartc_tx_notfull(void) { return linux_port_notfull(&linux_port_c); }
void uartc_putbuf(uint8_t* buf, uint16_t len) { linux_port_put(&linux_port_c, buf, len); }
uint16_t uartc_rx_available(void) { return linux_port_available(&linux_port_c); }
char uartc_getc(void) { return linux_port_getc(&linux_port_c); }


void uartf_init(void) {}
void uartf_putbuf(uint8_t* buf, uint16_t len)
{
    fwrite(buf, 1, len, stderr);
    fflush(stderr);
}


#endif // LINUX_UART_H
