//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
//*******************************************************
// Linux GPIO character device, plus the DIO1 thread
//*******************************************************
#ifndef LINUX_GPIO_H
#define LINUX_GPIO_H
#pragma once


#include <stdio.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <poll.h>
#include <pthread.h>
#include <sys/ioctl.h>
#include <linux/gpio.h>
#include "linux-glue.h"
#include "linux-config.h"


static int linux_gpio_chip = -1;
static int linux_gpio_fd[32];
static int linux_dio_fd = -1;
extern "C" typedef void (*linux_dio_fn_t)(void);
static linux_dio_fn_t linux_dio_fn = nullptr;
static pthread_t linux_dio_thread;
static bool linux_dio_thread_started = false;


static void linux_gpio_open_chip(void)
{
    if (linux_gpio_chip >= 0) return;
    linux_gpio_chip = open(linux_config.gpiochip, O_RDWR);
    if (linux_gpio_chip < 0) {
        perror(linux_config.gpiochip);
        _exit(1);
    }
    for (int i = 0; i < 32; i++) linux_gpio_fd[i] = -1;
}


static int linux_gpio_request(unsigned line, uint64_t flags, int out_value)
{
    linux_gpio_open_chip();
    if (line >= 32) {
        fprintf(stderr, "gpio line %u out of range\n", line);
        _exit(1);
    }
    if (linux_gpio_fd[line] >= 0) return linux_gpio_fd[line];

    struct gpio_v2_line_request req;
    memset(&req, 0, sizeof(req));
    req.offsets[0] = line;
    req.num_lines = 1;
    snprintf(req.consumer, sizeof(req.consumer), "mlrs");
    req.config.flags = flags;
    if (flags & GPIO_V2_LINE_FLAG_OUTPUT) {
        req.config.num_attrs = 1;
        req.config.attrs[0].attr.id = GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES;
        req.config.attrs[0].attr.values = out_value ? 1 : 0;
        req.config.attrs[0].mask = 1;
    }
    if (ioctl(linux_gpio_chip, GPIO_V2_GET_LINE_IOCTL, &req) < 0) {
        fprintf(stderr, "gpio line %u: ", line);
        perror("GPIO_V2_GET_LINE_IOCTL");
        _exit(1);
    }
    linux_gpio_fd[line] = req.fd;
    return req.fd;
}


static void linux_gpio_output(unsigned line, int value)
{
    int fd = linux_gpio_request(line, GPIO_V2_LINE_FLAG_OUTPUT, value);
    struct gpio_v2_line_values v = { .bits = value ? 1u : 0u, .mask = 1 };
    if (ioctl(fd, GPIO_V2_LINE_SET_VALUES_IOCTL, &v) < 0) perror("gpio set");
}


static inline void gpio_low(unsigned line) { linux_gpio_output(line, 0); }
static inline void gpio_high(unsigned line) { linux_gpio_output(line, 1); }


static int linux_gpio_input(unsigned line)
{
    int fd = linux_gpio_request(line, GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_BIAS_DISABLED, 0);
    struct gpio_v2_line_values v = { .bits = 0, .mask = 1 };
    if (ioctl(fd, GPIO_V2_LINE_GET_VALUES_IOCTL, &v) < 0) perror("gpio get");
    return (v.bits & 1) ? 1 : 0;
}


static void* linux_dio_thread_fn(void*)
{
    while (1) {
        struct pollfd p = { .fd = linux_dio_fd, .events = POLLIN };
        if (poll(&p, 1, 100) <= 0) continue;
        struct gpio_v2_line_event ev;
        while (read(linux_dio_fd, &ev, sizeof(ev)) == (ssize_t)sizeof(ev)) {
            if (ev.id != GPIO_V2_LINE_EVENT_RISING_EDGE) continue;
            linux_dio_fn_t fn = linux_dio_fn;
            if (!fn) continue;
            linux_radio_lock();
            fn();
            linux_radio_unlock();
        }
    }
    return nullptr;
}


static void linux_dio_prepare(unsigned line)
{
    linux_dio_fd = linux_gpio_request(line,
        GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_BIAS_DISABLED |
        GPIO_V2_LINE_FLAG_EDGE_RISING | GPIO_V2_LINE_FLAG_EDGE_FALLING, 0);
}


static void linux_dio_enable(linux_dio_fn_t fn)
{
    linux_dio_fn = fn;
    if (linux_dio_thread_started) return;
    linux_dio_thread_started = true;
    pthread_create(&linux_dio_thread, nullptr, linux_dio_thread_fn, nullptr);
}


static void linux_dio_disable(void)
{
    linux_dio_fn = nullptr;
}


#endif // LINUX_GPIO_H
