//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
//*******************************************************
// millis from a 1 ms thread, micros from CLOCK_MONOTONIC.
// On a receiver the 1 ms tick is owned by the rx clock.
//*******************************************************
#ifndef LINUX_TIMER_H
#define LINUX_TIMER_H
#pragma once


#include <stdint.h>
#include <time.h>
#include <pthread.h>


#define SYSTICK_DELAY_MS(x)  (uint16_t)(((uint32_t)(x)*(uint32_t)1000)/SYSTICK_TIMESTEP)


uint32_t doSysTask_done = 0;
volatile uint32_t uwTick = 0;


void resetSysTask() { doSysTask_done = uwTick; }

volatile bool doSysTask()
{
    if (uwTick != doSysTask_done) {
        doSysTask_done++;
        return true;
    }
    return false;
}


void HAL_IncTick(void) { uwTick++; }

volatile uint32_t millis32(void) { return uwTick; }


static uint64_t linux_monotonic_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000ull + ts.tv_nsec / 1000ull;
}


void micros_init(void) {}

uint16_t micros16(void) { return (uint16_t)linux_monotonic_us(); }


#ifndef DEVICE_IS_RECEIVER

static void* linux_millis_thread(void*)
{
    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);
    for (;;) {
        next.tv_nsec += 1000000l;
        if (next.tv_nsec >= 1000000000l) {
            next.tv_nsec -= 1000000000l;
            next.tv_sec++;
        }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, nullptr);
        HAL_IncTick();
    }
    return nullptr;
}

static void systick_millis_init(void)
{
    // init_hw() runs again after a parameter store (GOTO_RESTARTCONTROLLER).
    // A second thread would make uwTick count at 2 kHz and the Tx frame
    // clock run twice as fast, so the link never syncs.
    static bool started = false;
    if (started) return;
    started = true;
    pthread_t thread;
    pthread_create(&thread, nullptr, linux_millis_thread, nullptr);
}

#else
static void systick_millis_init(void) {}
#endif


void timer_init(void)
{
    uwTick = 0;
    systick_millis_init();
    micros_init();
    resetSysTask();
}


#endif // LINUX_TIMER_H
