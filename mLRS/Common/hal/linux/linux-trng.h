//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
//*******************************************************
#ifndef LINUX_TRNG_H
#define LINUX_TRNG_H
#pragma once


#include <stdint.h>
#include <sys/random.h>


void trng_init(void) {}


uint32_t trng_get32(void)
{
    uint32_t v = 0;
    if (getrandom(&v, sizeof(v), 0) != (ssize_t)sizeof(v)) return 0;
    return v;
}


#endif // LINUX_TRNG_H
