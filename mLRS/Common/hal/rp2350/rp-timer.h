//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
//*******************************************************
// RP2350 millis, micros
// On a transmitter a 1 ms repeating timer counts uwTick.
// On a receiver the 1 ms tick is owned by the rx clock.
//*******************************************************
#ifndef RP_TIMER_H
#define RP_TIMER_H
#pragma once


#include "pico/time.h"


#define SYSTICK_DELAY_MS(x)       (uint16_t)(((uint32_t)(x)*(uint32_t)1000)/SYSTICK_TIMESTEP)


uint32_t doSysTask_done = 0; // never changed in ISR; incremented when (uwTick != doSysTask_done)
volatile uint32_t uwTick = 0; // only changed in ISR; incremented to signal tick


void resetSysTask()
{
    doSysTask_done = uwTick;
}

volatile bool doSysTask()
{
    if (uwTick != doSysTask_done) {
        doSysTask_done++;
        return true;
    }
    return false;
}

void HAL_IncTick(void)
{
    uwTick++;
}

volatile uint32_t millis32(void)
{
    return uwTick;
}


void micros_init(void) {}

uint16_t micros16(void) { return (uint16_t)time_us_32(); }

uint64_t micros64(void) { return time_us_64(); }


#ifdef DEVICE_IS_TRANSMITTER

static repeating_timer_t rp_systick_timer;

static bool rp_systick_callback(repeating_timer_t*)
{
    HAL_IncTick();
    return true;
}

static void systick_millis_init(void)
{
    // init_hw() runs again after a parameter store, a second timer would double the tick rate
    static bool started = false;
    if (started) return;
    started = true;
    add_repeating_timer_us(-1000, rp_systick_callback, nullptr, &rp_systick_timer);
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


#endif // RP_TIMER_H
