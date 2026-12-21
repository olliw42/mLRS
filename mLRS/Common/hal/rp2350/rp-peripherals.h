//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
//*******************************************************
// RP2350 gpio, delay, mcu, stack, trng
//*******************************************************
#ifndef RP_PERIPHERALS_H
#define RP_PERIPHERALS_H
#pragma once


#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "pico/unique_id.h"
#include "pico/bootrom.h"
#include "pico/rand.h"


//-- gpio

typedef enum {
    IO_MODE_INPUT = 0,
    IO_MODE_INPUT_PU,
    IO_MODE_INPUT_PD,
    IO_MODE_OUTPUT_PP_LOW,
    IO_MODE_OUTPUT_PP_HIGH,
} IOMODEENUM;

// gpio_init() is taken by the pico-sdk
void rp_gpio_init(uint8_t pin, IOMODEENUM mode)
{
    gpio_init(pin);
    switch (mode) {
    case IO_MODE_INPUT:
        gpio_disable_pulls(pin);
        gpio_set_dir(pin, GPIO_IN);
        break;
    case IO_MODE_INPUT_PU:
        gpio_pull_up(pin);
        gpio_set_dir(pin, GPIO_IN);
        break;
    case IO_MODE_INPUT_PD:
        gpio_pull_down(pin);
        gpio_set_dir(pin, GPIO_IN);
        break;
    case IO_MODE_OUTPUT_PP_LOW:
        gpio_put(pin, 0);
        gpio_set_dir(pin, GPIO_OUT);
        break;
    case IO_MODE_OUTPUT_PP_HIGH:
        gpio_put(pin, 1);
        gpio_set_dir(pin, GPIO_OUT);
        break;
    }
}

static inline void gpio_low(uint8_t pin) { gpio_put(pin, 0); }
static inline void gpio_high(uint8_t pin) { gpio_put(pin, 1); }
static inline void gpio_toggle(uint8_t pin) { gpio_xor_mask(1u << pin); }
static inline uint16_t gpio_read_activehigh(uint8_t pin) { return gpio_get(pin) ? 1 : 0; }
static inline uint16_t gpio_read_activelow(uint8_t pin) { return gpio_get(pin) ? 0 : 1; }


//-- delay

static inline void delay_ns(uint32_t ns)
{
    // 150 MHz, a nop is ~7 ns, the SPI chip select setup times are 50 ns
    for (uint32_t i = 0; i < (ns + 6) / 7; i++) __NOP();
}

extern "C" void delay_us(uint32_t us) { busy_wait_us_32(us); }

extern "C" void delay_ms(uint16_t ms) { busy_wait_us_32((uint32_t)ms * 1000u); }

void delay_init(void) {}


//-- mcu

#define RP_MCU_UID_LEN  12 // must be same as that for STM32

void mcu_uid(uint8_t uid[RP_MCU_UID_LEN])
{
    pico_unique_board_id_t id;
    pico_get_unique_board_id(&id);
    memcpy(uid, id.id, 8);
    for (uint8_t i = 0; i < 4; i++) uid[8 + i] = id.id[i] ^ id.id[4 + i];
}

uint32_t mcu_cpu_id(void) { return 0x2350; }

void BootLoaderInit(void)
{
    reset_usb_boot(0, 0); // BOOTSEL USB mass storage + picotool
}


//-- stack

uint32_t stack_check_used(void) { return 0; }
void stack_check_init(void) {}


//-- trng

void trng_init(void) {}
uint32_t trng_get32(void) { return get_rand_32(); }


#endif // RP_PERIPHERALS_H
