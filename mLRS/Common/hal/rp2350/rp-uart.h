//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
//*******************************************************
// RP2350 serial ports, all on USB CDC (usb/rp-usb.c)
//   uartb (serial)  -> CDC0
//   uartc (com/cli) -> CDC1, transmitter
//   uartf (debug)   -> CDC1, receiver
//*******************************************************
#ifndef RP_UART_H
#define RP_UART_H
#pragma once


#include "usb/rp-usb.h"


typedef enum {
    XUART_PARITY_NO = 0,
    XUART_PARITY_EVEN,
    XUART_PARITY_ODD,
} UARTPARITYENUM;

typedef enum {
    UART_STOPBIT_1 = 0,
    UART_STOPBIT_2,
} UARTSTOPBITENUM;


static void rp_usb_start(void)
{
#ifdef DEVICE_IS_TRANSMITTER
    rp_usb_init(DEVICE_NAME " Tx", "mLRS CLI");
#else
    rp_usb_init(DEVICE_NAME " Rx", "mLRS Debug");
#endif
}


//-- serial, CDC0

#ifdef USE_SERIAL
void uartb_init(void) { rp_usb_start(); }
void uartb_setprotocol(uint32_t baud, UARTPARITYENUM parity, UARTSTOPBITENUM stopbits) {} // USB, baud has no meaning
uint16_t uartb_tx_notfull(void) { return rp_usb_tx_free(RP_USB_PORT_SERIAL) > 0; }
void uartb_putbuf(uint8_t* buf, uint16_t len) { rp_usb_putbuf(RP_USB_PORT_SERIAL, buf, len); }
void uartb_tx_flush(void) { rp_usb_tx_flush(RP_USB_PORT_SERIAL); }
uint16_t uartb_rx_available(void) { return rp_usb_rx_available(RP_USB_PORT_SERIAL) > 0; }
uint16_t uartb_rx_bytesavailable(void) { return rp_usb_rx_available(RP_USB_PORT_SERIAL); }
char uartb_getc(void) { return (char)rp_usb_getc(RP_USB_PORT_SERIAL); }
void uartb_rx_flush(void) { rp_usb_rx_flush(RP_USB_PORT_SERIAL); }
uint8_t uartb_has_systemboot(void) { return 0; }
#endif


//-- com/cli, CDC1

#if defined USE_COM && !defined DEVICE_HAS_COM_ON_USB
void uartc_init(void) { rp_usb_start(); }
uint16_t uartc_tx_notfull(void) { return rp_usb_tx_free(RP_USB_PORT_COM) > 0; }
void uartc_putbuf(uint8_t* buf, uint16_t len) { rp_usb_putbuf(RP_USB_PORT_COM, buf, len); }
uint16_t uartc_rx_available(void) { return rp_usb_rx_available(RP_USB_PORT_COM) > 0; }
char uartc_getc(void) { return (char)rp_usb_getc(RP_USB_PORT_COM); }
#endif


//-- debug, CDC1 on the receiver; on the transmitter CDC1 is the cli

#ifdef USE_DEBUG
void uartf_init(void) { rp_usb_start(); }
void uartf_putbuf(uint8_t* buf, uint16_t len)
{
#ifdef DEVICE_IS_RECEIVER
    rp_usb_putbuf(RP_USB_PORT_COM, buf, len);
#endif
}
#endif


#endif // RP_UART_H
