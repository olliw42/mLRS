//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
//*******************************************************
// Linux spidev. Chip select is the controller's hardware CS and
// rises at the end of each SPI_IOC_MESSAGE. The SX126x command
// helpers therefore send opcode and payload in one transfer.
// spi_select/spi_deselect do not drive a second CS.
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

void spi_select(void) {}
void spi_deselect(void) {}


void spi_transfer(uint8_t* dataout, uint8_t* datain, uint16_t len)
{
    linux_spi_xfer(dataout, datain, len);
}


void spi_read(uint8_t* data, uint16_t len)
{
    uint8_t tx[256];
    if (len > sizeof(tx)) len = sizeof(tx);
    memset(tx, linux_spi_nop, len);
    linux_spi_xfer(tx, data, len);
}


void spi_write(uint8_t* data, uint16_t len)
{
    uint8_t rx[256];
    if (len > sizeof(rx)) len = sizeof(rx);
    linux_spi_xfer(data, rx, len);
}


#endif // LINUX_SPI_H
