//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
//*******************************************************
// Linux spidev. Hardware CS rises at the end of each
// SPI_IOC_MESSAGE, and an SX126x command must stay selected
// for the whole opcode and payload. spi_select() starts a
// buffer, spi_transfer/read/write append to it, and
// spi_deselect() sends one message. Read bytes are copied
// back to the caller's pointers at deselect, which returns
// before the command function does.
//*******************************************************
#ifndef LINUX_SPI_H
#define LINUX_SPI_H
#pragma once


#include <stdio.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/spi/spidev.h>
#include "linux-config.h"


static int linux_spi_fd = -1;
static uint8_t linux_spi_nop = 0x00;

static uint8_t linux_spi_tx[256];
static uint8_t linux_spi_rx[256];
static uint8_t* linux_spi_rx_at[256];
static uint16_t linux_spi_len = 0;
static bool linux_spi_held = false;


static void linux_spi_xfer(const uint8_t* tx, uint8_t* rx, uint16_t len)
{
    struct spi_ioc_transfer xfer;
    memset(&xfer, 0, sizeof(xfer));
    xfer.tx_buf = (uintptr_t)tx;
    xfer.rx_buf = (uintptr_t)rx;
    xfer.len = len;
    xfer.speed_hz = linux_config.spi_hz;
    xfer.bits_per_word = 8;
    if (ioctl(linux_spi_fd, SPI_IOC_MESSAGE(1), &xfer) < 0) perror("SPI_IOC_MESSAGE");
}


static void linux_spi_append(const uint8_t* tx, uint8_t* rx, uint16_t len)
{
    if (!linux_spi_held) {
        uint8_t noptx[256];
        uint8_t scratch[256];
        const uint8_t* out = tx;
        uint8_t* in = rx ? rx : scratch;
        if (len > sizeof(scratch)) len = sizeof(scratch);
        if (!out) {
            memset(noptx, linux_spi_nop, len);
            out = noptx;
        }
        linux_spi_xfer(out, in, len);
        return;
    }
    for (uint16_t i = 0; i < len; i++) {
        if (linux_spi_len >= sizeof(linux_spi_tx)) {
            fprintf(stderr, "spi command longer than %zu bytes\n", sizeof(linux_spi_tx));
            return;
        }
        linux_spi_tx[linux_spi_len] = tx ? tx[i] : linux_spi_nop;
        linux_spi_rx_at[linux_spi_len] = rx ? rx + i : nullptr;
        linux_spi_len++;
    }
}


void spi_init(void)
{
    if (linux_spi_fd >= 0) return;
    linux_spi_fd = open(linux_config.spidev, O_RDWR);
    if (linux_spi_fd < 0) {
        perror(linux_config.spidev);
        _exit(1);
    }
    uint8_t mode = SPI_MODE_0, bits = 8;
    if (ioctl(linux_spi_fd, SPI_IOC_WR_MODE, &mode) < 0) perror("SPI_IOC_WR_MODE");
    if (ioctl(linux_spi_fd, SPI_IOC_WR_BITS_PER_WORD, &bits) < 0) perror("SPI_IOC_WR_BITS_PER_WORD");
    if (ioctl(linux_spi_fd, SPI_IOC_WR_MAX_SPEED_HZ, &linux_config.spi_hz) < 0) perror("SPI_IOC_WR_MAX_SPEED_HZ");
    uint32_t actual = 0;
    ioctl(linux_spi_fd, SPI_IOC_RD_MAX_SPEED_HZ, &actual);
    fprintf(stderr, "spi    %u Hz\n", actual);
    if (actual && actual < linux_config.spi_hz) {
        fprintf(stderr, "spi clock clamped: reload dln2-spidev with max_speed_hz >= %u\n", linux_config.spi_hz);
    }
}


void spi_setnop(uint8_t nop) { linux_spi_nop = nop; }

void spi_select(void)
{
    linux_spi_len = 0;
    linux_spi_held = true;
}

void spi_deselect(void)
{
    linux_spi_held = false;
    if (!linux_spi_len) return;
    linux_spi_xfer(linux_spi_tx, linux_spi_rx, linux_spi_len);
    for (uint16_t i = 0; i < linux_spi_len; i++) {
        if (linux_spi_rx_at[i]) *linux_spi_rx_at[i] = linux_spi_rx[i];
    }
    linux_spi_len = 0;
}


void spi_transfer(uint8_t* dataout, uint8_t* datain, uint16_t len)
{
    linux_spi_append(dataout, datain, len);
}


void spi_read(uint8_t* data, uint16_t len)
{
    linux_spi_append(nullptr, data, len);
}


void spi_write(uint8_t* data, uint16_t len)
{
    linux_spi_append(data, nullptr, len);
}


#endif // LINUX_SPI_H
