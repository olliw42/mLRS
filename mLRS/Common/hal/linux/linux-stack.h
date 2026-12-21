//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
//*******************************************************
#ifndef LINUX_STACK_H
#define LINUX_STACK_H
#pragma once


#include <stdint.h>


uint32_t stack_check_used(void) { return 0; }
void stack_check_init(void) {}


#endif // LINUX_STACK_H
