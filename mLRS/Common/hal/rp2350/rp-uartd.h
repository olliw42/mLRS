//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
//*******************************************************
// RP2350 hardware UART as mLRS uartd (Serial2)
// interrupt driven, ring buffers, runs on core 0
//*******************************************************
#ifndef RP_UARTD_H
#define RP_UARTD_H
#pragma once


#include "hardware/uart.h"
#include "hardware/irq.h"
#include "hardware/sync.h"


#ifndef UARTD_UARTx
  #error UARTD_UARTx must be defined!
#endif
#ifndef UARTD_BAUD
  #define UARTD_BAUD              115200
#endif
#ifndef UARTD_TXBUFSIZE
  #define UARTD_TXBUFSIZE         2048 // MUST be 2^N
#endif
#ifndef UARTD_RXBUFSIZE
  #define UARTD_RXBUFSIZE         2048 // MUST be 2^N
#endif

#define UARTD_TXBUFSIZEMASK       (UARTD_TXBUFSIZE - 1)
#define UARTD_RXBUFSIZEMASK       (UARTD_RXBUFSIZE - 1)

static volatile uint8_t uartd_txbuf[UARTD_TXBUFSIZE];
static volatile uint16_t uartd_txwritepos; // written by putbuf
static volatile uint16_t uartd_txreadpos;  // written by isr
static volatile uint8_t uartd_rxbuf[UARTD_RXBUFSIZE];
static volatile uint16_t uartd_rxwritepos; // written by isr
static volatile uint16_t uartd_rxreadpos;  // written by getc

volatile uint32_t uartd_rx_overflow_cnt;
volatile uint32_t uartd_rx_err_cnt;


// move bytes from the ring into the hardware fifo, disable the tx irq when the ring is empty
static void uartd_tx_fill(void)
{
    while (uartd_txreadpos != uartd_txwritepos && uart_is_writable(UARTD_UARTx)) {
        uart_get_hw(UARTD_UARTx)->dr = uartd_txbuf[uartd_txreadpos];
        uartd_txreadpos = (uartd_txreadpos + 1) & UARTD_TXBUFSIZEMASK;
    }
    if (uartd_txreadpos == uartd_txwritepos) {
        hw_clear_bits(&uart_get_hw(UARTD_UARTx)->imsc, UART_UARTIMSC_TXIM_BITS);
    } else {
        hw_set_bits(&uart_get_hw(UARTD_UARTx)->imsc, UART_UARTIMSC_TXIM_BITS);
    }
}


static void uartd_irq_handler(void)
{
    uart_hw_t* hw = uart_get_hw(UARTD_UARTx);

    while (uart_is_readable(UARTD_UARTx)) {
        uint32_t dr = hw->dr;
        if (dr & 0xF00) { uartd_rx_err_cnt++; } // framing, parity, break, overrun
        uint16_t next = (uartd_rxwritepos + 1) & UARTD_RXBUFSIZEMASK;
        if (next != uartd_rxreadpos) {
            uartd_rxbuf[uartd_rxwritepos] = (uint8_t)dr;
            uartd_rxwritepos = next;
        } else {
            uartd_rx_overflow_cnt++;
        }
    }

    uartd_tx_fill();
}


//-- tx

void uartd_putbuf(uint8_t* buf, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++) {
        uint16_t next = (uartd_txwritepos + 1) & UARTD_TXBUFSIZEMASK;
        if (next == uartd_txreadpos) break; // full, drop the rest
        uartd_txbuf[uartd_txwritepos] = buf[i];
        uartd_txwritepos = next;
    }
    uint32_t irq = save_and_disable_interrupts();
    uartd_tx_fill(); // the tx irq only fires on a fifo level change, so prime it
    restore_interrupts(irq);
}

uint16_t uartd_tx_notfull(void)
{
    uint16_t next = (uartd_txwritepos + 1) & UARTD_TXBUFSIZEMASK;
    return (next != uartd_txreadpos);
}

void uartd_tx_flush(void)
{
    uint32_t irq = save_and_disable_interrupts();
    uartd_txreadpos = uartd_txwritepos;
    restore_interrupts(irq);
}


//-- rx

uint16_t uartd_rx_bytesavailable(void)
{
    return (uartd_rxwritepos - uartd_rxreadpos) & UARTD_RXBUFSIZEMASK;
}

uint16_t uartd_rx_available(void)
{
    return (uartd_rxwritepos != uartd_rxreadpos);
}

char uartd_getc(void)
{
    if (uartd_rxwritepos == uartd_rxreadpos) return 0;
    char c = uartd_rxbuf[uartd_rxreadpos];
    uartd_rxreadpos = (uartd_rxreadpos + 1) & UARTD_RXBUFSIZEMASK;
    return c;
}

void uartd_rx_flush(void)
{
    uartd_rxreadpos = uartd_rxwritepos;
}


//-- init

void uartd_setprotocol(uint32_t baud, UARTPARITYENUM parity, UARTSTOPBITENUM stopbits)
{
    uart_set_baudrate(UARTD_UARTx, baud);
    uart_parity_t p = (parity == XUART_PARITY_EVEN) ? UART_PARITY_EVEN :
                      (parity == XUART_PARITY_ODD) ? UART_PARITY_ODD : UART_PARITY_NONE;
    uart_set_format(UARTD_UARTx, 8, (stopbits == UART_STOPBIT_2) ? 2 : 1, p);
}

void uartd_init(void)
{
    static bool irq_installed = false;
    uint irq_num = UART_IRQ_NUM(UARTD_UARTx);

    irq_set_enabled(irq_num, false);

    uart_init(UARTD_UARTx, UARTD_BAUD);
    uart_set_hw_flow(UARTD_UARTx, false, false);
    uart_set_format(UARTD_UARTx, 8, 1, UART_PARITY_NONE);
    uart_set_fifo_enabled(UARTD_UARTx, true);
    gpio_set_function(UARTD_TX_IO, GPIO_FUNC_UART);
    gpio_set_function(UARTD_RX_IO, GPIO_FUNC_UART);
    gpio_pull_up(UARTD_RX_IO); // idle high when nothing is connected

    uartd_txwritepos = uartd_txreadpos = 0;
    uartd_rxwritepos = uartd_rxreadpos = 0;

    if (!irq_installed) { // init_hw() runs again after a parameter store
        irq_set_exclusive_handler(irq_num, uartd_irq_handler);
        irq_installed = true;
    }
    uart_set_irqs_enabled(UARTD_UARTx, true, false); // rx + rx timeout, tx is enabled when there is data
    irq_set_enabled(irq_num, true);
}

uint8_t uartd_has_systemboot(void) { return 0; }


#endif // RP_UARTD_H
