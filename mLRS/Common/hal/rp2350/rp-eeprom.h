//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
//*******************************************************
// RP2350 setup storage in the last flash sector
//*******************************************************
#ifndef RP_EEPROM_H
#define RP_EEPROM_H
#pragma once


#include "hardware/flash.h"
#include "pico/flash.h"


typedef enum {
    EE_STATUS_FLASH_FAIL = 0,
    EE_STATUS_PAGE_UNDEF,
    EE_STATUS_PAGE_EMPTY,
    EE_STATUS_PAGE_FULL,
    EE_STATUS_OK
} EE_STATUS_ENUM;


#define EE_FLASH_OFFSET   (PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE)
#define EE_BUF_LEN        1024 // multiple of FLASH_PAGE_SIZE, tSetup is ~650 bytes

static uint8_t ee_buf[EE_BUF_LEN];
static uint16_t ee_buf_len;


static void ee_do_write(void*)
{
    flash_range_erase(EE_FLASH_OFFSET, FLASH_SECTOR_SIZE);
    flash_range_program(EE_FLASH_OFFSET, ee_buf, ee_buf_len);
}


EE_STATUS_ENUM ee_init(void)
{
    return EE_STATUS_OK;
}


EE_STATUS_ENUM ee_readdata(void* data, uint16_t datalen)
{
    if (datalen > EE_BUF_LEN) return EE_STATUS_FLASH_FAIL;
    memcpy(data, (const void*)(XIP_BASE + EE_FLASH_OFFSET), datalen);
    return EE_STATUS_OK;
}


EE_STATUS_ENUM ee_writedata(void* data, uint16_t datalen)
{
    if (datalen > EE_BUF_LEN) return EE_STATUS_FLASH_FAIL;
    memset(ee_buf, 0xFF, sizeof(ee_buf));
    memcpy(ee_buf, data, datalen);
    ee_buf_len = (datalen + FLASH_PAGE_SIZE - 1) & ~(FLASH_PAGE_SIZE - 1);
    if (flash_safe_execute(ee_do_write, nullptr, 100) != PICO_OK) return EE_STATUS_FLASH_FAIL;
    if (memcmp(data, (const void*)(XIP_BASE + EE_FLASH_OFFSET), datalen)) return EE_STATUS_FLASH_FAIL;
    return EE_STATUS_OK;
}


#endif // RP_EEPROM_H
