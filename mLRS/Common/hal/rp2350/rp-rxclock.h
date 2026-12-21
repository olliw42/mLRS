//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
//*******************************************************
// RP2350 receiver frame clock. One hardware alarm serves the
// 1 ms tick and the post-receive event, as esp-rxclock.h does.
//*******************************************************
#ifndef RP_RXCLOCK_H
#define RP_RXCLOCK_H
#pragma once


#include "hardware/timer.h"
#include "hardware/sync.h"


#define CLOCK_SHIFT_US  1000 // 1 ms

volatile bool doPostReceive;

static uint32_t CLOCK_PERIOD_US;
static volatile uint64_t next_tick_us;
static volatile uint64_t next_rx_us;
static int rxclock_alarm = -1;


static void rxclock_schedule_next(uint64_t now)
{
    int64_t diff_tick = (int64_t)(next_tick_us - now);
    int64_t diff_rx = (int64_t)(next_rx_us - now);

    if (diff_tick < 10) diff_tick = 10;
    if (diff_rx < 10) diff_rx = 10;

    uint64_t target = now + (uint64_t)((diff_tick < diff_rx) ? diff_tick : diff_rx);

    // returns true if the target is already in the past, then the callback would never come
    while (hardware_alarm_set_target(rxclock_alarm, from_us_since_boot(target))) {
        target = time_us_64() + 10;
    }
}


static void rxclock_callback(uint)
{
    uint64_t now = time_us_64();

    if (now >= next_tick_us) {
        HAL_IncTick();
        next_tick_us += 1000;
        while (time_us_64() >= next_tick_us) {
            next_tick_us += 1000;
            HAL_IncTick();
        }
    }

    if (now >= next_rx_us) {
        doPostReceive = true;
        next_rx_us += CLOCK_PERIOD_US;
        while (time_us_64() >= next_rx_us) {
            next_rx_us += CLOCK_PERIOD_US;
        }
    }

    rxclock_schedule_next(time_us_64());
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
    CLOCK_PERIOD_US = (uint32_t)period_ms * 1000;
    doPostReceive = false;

    if (rxclock_alarm >= 0) return;

    rxclock_alarm = hardware_alarm_claim_unused(true);
    hardware_alarm_set_callback(rxclock_alarm, rxclock_callback);

    uint64_t now = time_us_64();
    next_tick_us = now + 1000;
    next_rx_us = now + CLOCK_PERIOD_US;
    rxclock_schedule_next(now);
}


void tRxClock::SetPeriod(uint16_t period_ms)
{
    uint32_t irq = save_and_disable_interrupts();
    CLOCK_PERIOD_US = (uint32_t)period_ms * 1000;
    restore_interrupts(irq);
}


void tRxClock::Reset(void)
{
    uint32_t irq = save_and_disable_interrupts();
    uint64_t now = time_us_64();
    next_rx_us = now + CLOCK_SHIFT_US;
    rxclock_schedule_next(now);
    restore_interrupts(irq);
}


//-- no power-up counter, bind via button or cli

typedef enum {
    POWERUPCNT_TASK_NONE = 0,
    POWERUPCNT_TASK_BIND,
} POWERUPCNT_TASK_ENUM;

class tPowerupCounter
{
  public:
    void Init(void) {}
    void Do(void) {}
    uint8_t Task(void) { return POWERUPCNT_TASK_NONE; }
};


#endif // RP_RXCLOCK_H
