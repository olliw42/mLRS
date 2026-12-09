//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
//*******************************************************
// Receiver frame clock. One thread serves the 1 ms tick and
// the post-receive event. Reset() realigns it when a frame arrives.
//*******************************************************
#ifndef LINUX_RXCLOCK_H
#define LINUX_RXCLOCK_H
#pragma once


#include <stdint.h>
#include <time.h>
#include <pthread.h>
#include "linux-timer.h"


// Same 1 ms as the STM32 post-receive. The reply has to start quickly
// or it runs into the next transmit slot.
#define LINUX_RXCLOCK_SHIFT_US  1000

volatile bool doPostReceive;

static uint32_t linux_rxclock_period_us;
static uint64_t linux_rxclock_next_tick_us;
static uint64_t linux_rxclock_next_rx_us;
static pthread_mutex_t linux_rxclock_mu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t linux_rxclock_cv;
static bool linux_rxclock_started = false;


static uint64_t linux_rxclock_now(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000ull + ts.tv_nsec / 1000ull;
}


static void linux_rxclock_wait_until(uint64_t target_us)
{
    struct timespec abs;
    abs.tv_sec = target_us / 1000000ull;
    abs.tv_nsec = (target_us % 1000000ull) * 1000ull;
    pthread_cond_timedwait(&linux_rxclock_cv, &linux_rxclock_mu, &abs);
}


static void* linux_rxclock_thread(void*)
{
    pthread_mutex_lock(&linux_rxclock_mu);
    for (;;) {
        uint64_t now = linux_rxclock_now();
        uint64_t target = linux_rxclock_next_tick_us;
        if (linux_rxclock_next_rx_us < target) target = linux_rxclock_next_rx_us;
        if (target > now) {
            linux_rxclock_wait_until(target);
            continue;
        }
        now = linux_rxclock_now();
        if (now >= linux_rxclock_next_tick_us) {
            HAL_IncTick();
            linux_rxclock_next_tick_us += 1000;
            int guard = 0;
            while (linux_rxclock_now() >= linux_rxclock_next_tick_us && guard++ < 20) {
                HAL_IncTick();
                linux_rxclock_next_tick_us += 1000;
            }
        }
        if (now >= linux_rxclock_next_rx_us) {
            doPostReceive = true;
            linux_rxclock_next_rx_us += linux_rxclock_period_us;
            int guard = 0;
            while (linux_rxclock_now() >= linux_rxclock_next_rx_us && guard++ < 5) {
                linux_rxclock_next_rx_us += linux_rxclock_period_us;
            }
        }
    }
    return nullptr;
}


class tRxClock
{
  public:
    void Init(uint16_t period_ms);
    void SetPeriod(uint16_t period_ms);
    void Reset(void);
};


void tRxClock::Init(uint16_t period_ms)
{
    linux_rxclock_period_us = (uint32_t)period_ms * 1000u;
    doPostReceive = false;
    if (linux_rxclock_started) return;

    pthread_condattr_t attr;
    pthread_condattr_init(&attr);
    pthread_condattr_setclock(&attr, CLOCK_MONOTONIC);
    pthread_cond_init(&linux_rxclock_cv, &attr);
    pthread_condattr_destroy(&attr);

    uint64_t now = linux_rxclock_now();
    linux_rxclock_next_tick_us = now + 1000;
    linux_rxclock_next_rx_us = now + linux_rxclock_period_us;

    pthread_t thread;
    pthread_create(&thread, nullptr, linux_rxclock_thread, nullptr);
    linux_rxclock_started = true;
}


void tRxClock::SetPeriod(uint16_t period_ms)
{
    pthread_mutex_lock(&linux_rxclock_mu);
    linux_rxclock_period_us = (uint32_t)period_ms * 1000u;
    pthread_mutex_unlock(&linux_rxclock_mu);
}


void tRxClock::Reset(void)
{
    pthread_mutex_lock(&linux_rxclock_mu);
    linux_rxclock_next_rx_us = linux_rxclock_now() + LINUX_RXCLOCK_SHIFT_US;
    pthread_cond_signal(&linux_rxclock_cv);
    pthread_mutex_unlock(&linux_rxclock_mu);
}


#endif // LINUX_RXCLOCK_H
