//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
//*******************************************************
// RP2350 SPI, software chip select
// spi_init(void) overloads the pico-sdk spi_init(spi_inst_t*, uint)
//*******************************************************
#ifndef RP_SPI_H
#define RP_SPI_H
#pragma once


#include "hardware/spi.h"


#ifndef SPI_SPIx
  #error SPI_SPIx must be defined!
#endif
#ifndef SPI_FREQUENCY
  #define SPI_FREQUENCY  8000000
#endif


static uint8_t rp_spi_nop = 0x00;


void spi_select(void) { gpio_put(SPI_CS_IO, 0); }

void spi_deselect(void) { gpio_put(SPI_CS_IO, 1); }


void spi_transfer(const uint8_t* dataout, uint8_t* datain, uint16_t len)
{
    spi_write_read_blocking(SPI_SPIx, dataout, datain, len);
}

void spi_read(uint8_t* datain, uint16_t len)
{
    spi_read_blocking(SPI_SPIx, rp_spi_nop, datain, len);
}

void spi_write(const uint8_t* dataout, uint16_t len)
{
    spi_write_blocking(SPI_SPIx, dataout, len);
}

void spi_setnop(uint8_t nop) { rp_spi_nop = nop; }


void spi_init(void)
{
    rp_gpio_init(SPI_CS_IO, IO_MODE_OUTPUT_PP_HIGH);

    spi_init(SPI_SPIx, SPI_FREQUENCY);
    spi_set_format(SPI_SPIx, 8, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);
    gpio_set_function(SPI_SCK_IO, GPIO_FUNC_SPI);
    gpio_set_function(SPI_MOSI_IO, GPIO_FUNC_SPI);
    gpio_set_function(SPI_MISO_IO, GPIO_FUNC_SPI);
}


#endif // RP_SPI_H
