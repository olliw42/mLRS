//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
//*******************************************************
// Linux, one SX1262 on a spidev.
// HT-RA62: antenna switch on DIO2, TCXO on DIO3 (the driver default),
// RST / BUSY / DIO1 on gpio lines from the command line.
//*******************************************************
#ifndef HAL_LINUX_SX1262_H
#define HAL_LINUX_SX1262_H
#pragma once


#include "linux-config.h"
#include "linux-gpio.h"


#define SX_USE_DIO2_AS_RF_SWITCH
#define SX_USE_REGULATOR_MODE_DCDC
// 64 * 15.625 us = 1 ms. The HT-RA62 TCXO is up by then. The stock 3.9 ms
// is waited on every SetRx and SetTx, and the 31 Hz reply then no longer
// fits in the frame once USB is added.
#define SX_TCXO_STARTUP_TICKS     64


#define SX_RESET                  linux_config.rst_line
#define SX_DIO                    linux_config.dio_line
#define SX_BUSY                   linux_config.busy_line


IRQHANDLER(void SX_DIO_EXTI_IRQHandler(void);)


void sx_init_gpio(void)
{
    gpio_high(SX_RESET);
    linux_dio_prepare(SX_DIO);
}

bool sx_busy_read(void)
{
    return linux_gpio_input(SX_BUSY) ? true : false;
}

void sx_amp_transmit(void) {}
void sx_amp_receive(void) {}

void sx_dio_init_exti_isroff(void) { linux_dio_disable(); }

void sx_dio_enable_exti_isr(void) { linux_dio_enable(SX_DIO_EXTI_IRQHandler); }

void sx_dio_exti_isr_clearflag(void) {}


void button_init(void) {}
bool button_pressed(void) { return false; }


#define POWER_PA_NONE_SX126X
#include "../hal-power-pa.h"

// 0 dBm until an antenna is fitted. Index 1 of the list above.
#undef RFPOWER_DEFAULT
#define RFPOWER_DEFAULT           1


#endif // HAL_LINUX_SX1262_H
