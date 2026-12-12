//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
//*******************************************************
// RP2350 glue, pico-sdk
//*******************************************************
#ifndef RP_GLUE_H
#define RP_GLUE_H
#pragma once


#include <inttypes.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/sync.h"

// stdstm32.h defines its own, without #ifndef
#undef MIN
#undef MAX


#define __NOP()                 __asm volatile ("nop")
#define __REV(x)                __builtin_bswap32(x)
#define __REV16(x)              __builtin_bswap16(x)
#define __REVSH(x)              ((int16_t)__builtin_bswap16((uint16_t)(x)))

static inline void __disable_irq(void) { __asm volatile ("cpsid i" ::: "memory"); }
static inline void __enable_irq(void) { __asm volatile ("cpsie i" ::: "memory"); }

void _atomic_enter(void) { __disable_irq(); }
void _atomic_exit(void) { __enable_irq(); }
#define ATOMIC(x) _atomic_enter(); x; _atomic_exit();


typedef enum {
    DISABLE = 0,
    ENABLE = !DISABLE
} FunctionalState;


static uint8_t restart_controller = 0;
void main_loop(void);

int main(void)
{
    for (;;) main_loop();
    return 0;
}

#define INITCONTROLLER_ONCE \
    if (restart_controller <= 1) { \
    if (restart_controller == 0) {
#define RESTARTCONTROLLER \
    }
#define INITCONTROLLER_END \
    restart_controller = UINT8_MAX; \
    }
#define GOTO_RESTARTCONTROLLER \
    restart_controller = 1; \
    return;


#endif // RP_GLUE_H
