//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
//*******************************************************
// Linux glue
//*******************************************************
#ifndef LINUX_GLUE_H
#define LINUX_GLUE_H
#pragma once


#include <stdint.h>
#include <pthread.h>


#define __NOP()                 __asm__ __volatile__("nop")
#define __REV(x)                __builtin_bswap32(x)
#define __REV16(x)              __builtin_bswap16(x)
#define __REVSH(x)              ((int16_t)__builtin_bswap16((uint16_t)(x)))

#undef IRQHANDLER
#define IRQHANDLER(__Declaration__)  extern "C" { __Declaration__ }


// The radio is used from the main thread and from the DIO thread.
// Recursive, so a section that already holds the lock (init_hw disables
// interrupts for its whole body) can call ATOMIC.
static pthread_mutex_t linux_radio_mu;
static pthread_once_t linux_radio_mu_once = PTHREAD_ONCE_INIT;

static void linux_radio_mu_init(void)
{
    pthread_mutexattr_t attr;
    pthread_mutexattr_init(&attr);
    pthread_mutexattr_settype(&attr, PTHREAD_MUTEX_RECURSIVE);
    pthread_mutex_init(&linux_radio_mu, &attr);
    pthread_mutexattr_destroy(&attr);
}

static inline void linux_radio_lock(void)
{
    pthread_once(&linux_radio_mu_once, linux_radio_mu_init);
    pthread_mutex_lock(&linux_radio_mu);
}

static inline void linux_radio_unlock(void)
{
    pthread_mutex_unlock(&linux_radio_mu);
}

static inline void __disable_irq(void) { linux_radio_lock(); }
static inline void __enable_irq(void) { linux_radio_unlock(); }

#define ATOMIC(x)  linux_radio_lock(); x; linux_radio_unlock();


typedef enum {
    DISABLE = 0,
    ENABLE = !DISABLE
} FunctionalState;


static uint8_t restart_controller = 0;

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


#endif // LINUX_GLUE_H
