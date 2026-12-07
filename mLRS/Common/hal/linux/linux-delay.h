//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
//*******************************************************
// Linux delays. Below 1 us the USB round trip dominates, so delay_ns
// only keeps the compiler from deleting the call.
//*******************************************************
#ifndef LINUX_DELAY_H
#define LINUX_DELAY_H
#pragma once


#include <stdint.h>
#include <time.h>


static inline void delay_ns(uint32_t ns)
{
    (void)ns;
    __asm__ __volatile__("" ::: "memory");
}


extern "C" void delay_us(uint32_t us)
{
    if (!us) return;
    struct timespec ts;
    ts.tv_sec = us / 1000000u;
    ts.tv_nsec = (long)(us % 1000000u) * 1000l;
    nanosleep(&ts, NULL);
}


extern "C" void delay_ms(uint16_t ms)
{
    delay_us((uint32_t)ms * 1000u);
}


void delay_init(void) {}


#endif // LINUX_DELAY_H
