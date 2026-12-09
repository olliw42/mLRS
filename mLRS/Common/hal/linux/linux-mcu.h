//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
//*******************************************************
// Linux identity. The uid comes from the adapter, so two boards
// on one PC stay distinct and a board keeps its uid across replugs.
//*******************************************************
#ifndef LINUX_MCU_H
#define LINUX_MCU_H
#pragma once


#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "linux-config.h"


#define STM32_MCU_UID_LEN  12


void mcu_uid(uint8_t uid[STM32_MCU_UID_LEN])
{
    memset(uid, 0, STM32_MCU_UID_LEN);
    const char* s = linux_config.board_id;
    for (int i = 0; s[i] && i < 16; i++) {
        char hex[3] = { s[i], s[i + 1] ? s[i + 1] : '0', 0 };
        uid[i / 2] = (uint8_t)strtoul(hex, NULL, 16);
        if (!s[i + 1]) break;
        i++;
    }
}


uint32_t mcu_cpu_id(void)
{
    return 0;
}


void BootLoaderInit(void)
{
    fprintf(stderr, "bootloader request ignored on Linux\n");
}


#endif // LINUX_MCU_H
