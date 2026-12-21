//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
//*******************************************************
// Setup stored as one file. Same calls as the flash eeprom.
//*******************************************************
#ifndef LINUX_EEPROM_H
#define LINUX_EEPROM_H
#pragma once


#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>
#include <sys/stat.h>
#include "linux-config.h"


typedef enum {
    EE_STATUS_FLASH_FAIL = 0,
    EE_STATUS_PAGE_UNDEF,
    EE_STATUS_PAGE_EMPTY,
    EE_STATUS_PAGE_FULL,
    EE_STATUS_OK
} EE_STATUS_ENUM;


static int linux_ee_mkdir(const char* path)
{
    char dir[PATH_MAX];
    snprintf(dir, sizeof(dir), "%s", path);
    char* slash = strrchr(dir, '/');
    if (!slash) return 0;
    *slash = 0;
    // one level is not enough for ~/.config/mlrs, so walk
    for (char* p = dir + 1; *p; p++) {
        if (*p != '/') continue;
        *p = 0;
        if (mkdir(dir, 0755) && errno != EEXIST) return -1;
        *p = '/';
    }
    if (mkdir(dir, 0755) && errno != EEXIST) return -1;
    return 0;
}


EE_STATUS_ENUM ee_init(void)
{
    FILE* f = fopen(linux_config.eeprom_path, "rb");
    if (!f) return EE_STATUS_PAGE_EMPTY;
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fclose(f);
    return (n > 16) ? EE_STATUS_OK : EE_STATUS_PAGE_EMPTY;
}


EE_STATUS_ENUM ee_readdata(void* data, uint16_t datalen)
{
    FILE* f = fopen(linux_config.eeprom_path, "rb");
    if (!f) return EE_STATUS_PAGE_EMPTY;
    size_t n = fread(data, 1, datalen, f);
    fclose(f);
    return (n == datalen) ? EE_STATUS_OK : EE_STATUS_PAGE_UNDEF;
}


EE_STATUS_ENUM ee_writedata(void* data, uint16_t datalen)
{
    if (linux_ee_mkdir(linux_config.eeprom_path)) return EE_STATUS_FLASH_FAIL;
    char tmp[PATH_MAX];
    snprintf(tmp, sizeof(tmp), "%s.tmp", linux_config.eeprom_path);
    FILE* f = fopen(tmp, "wb");
    if (!f) return EE_STATUS_FLASH_FAIL;
    size_t n = fwrite(data, 1, datalen, f);
    fflush(f);
    fclose(f);
    if (n != datalen) return EE_STATUS_FLASH_FAIL;
    if (rename(tmp, linux_config.eeprom_path)) return EE_STATUS_FLASH_FAIL;
    return EE_STATUS_OK;
}


#endif // LINUX_EEPROM_H
