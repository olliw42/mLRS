
//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
//*******************************************************
// PX4 Protocol Stuff
//*******************************************************
#pragma once
#ifndef PX4_PROTOCOL_H
#define PX4_PROTOCOL_H

#include <stdint.h>
#include <string.h>


//-------------------------------------------------------
// PX4 flight modes
//-------------------------------------------------------

// enums from PX4-Autopilot: src/modules/commander/px4_custom_mode.h
typedef enum {
    PX4_CUSTOM_MAIN_MODE_MANUAL = 1,
    PX4_CUSTOM_MAIN_MODE_ALTCTL = 2,
    PX4_CUSTOM_MAIN_MODE_POSCTL = 3,
    PX4_CUSTOM_MAIN_MODE_AUTO = 4,
    PX4_CUSTOM_MAIN_MODE_ACRO = 5,
    PX4_CUSTOM_MAIN_MODE_OFFBOARD = 6,
    PX4_CUSTOM_MAIN_MODE_STABILIZED = 7,
    PX4_CUSTOM_MAIN_MODE_RATTITUDE_LEGACY = 8,
    PX4_CUSTOM_MAIN_MODE_SIMPLE = 9, // unused, but reserved for future use
    PX4_CUSTOM_MAIN_MODE_TERMINATION = 10,
    PX4_CUSTOM_MAIN_MODE_ALTITUDE_CRUISE = 11,
    PX4_CUSTOM_MAIN_MODE_MANUAL_PARKING = 12,
} PX4_CUSTOM_MAIN_MODE_ENUM;


typedef enum {
    PX4_CUSTOM_SUB_MODE_AUTO_READY = 1,
    PX4_CUSTOM_SUB_MODE_AUTO_TAKEOFF = 2,
    PX4_CUSTOM_SUB_MODE_AUTO_LOITER = 3,
    PX4_CUSTOM_SUB_MODE_AUTO_MISSION = 4,
    PX4_CUSTOM_SUB_MODE_AUTO_RTL = 5,
    PX4_CUSTOM_SUB_MODE_AUTO_LAND = 6,
    PX4_CUSTOM_SUB_MODE_AUTO_RESERVED_DO_NOT_USE = 7, // was PX4_CUSTOM_SUB_MODE_AUTO_RTGS, deleted 2020-03-05
    PX4_CUSTOM_SUB_MODE_AUTO_FOLLOW_TARGET = 8,
    PX4_CUSTOM_SUB_MODE_AUTO_PRECLAND = 9,
    PX4_CUSTOM_SUB_MODE_AUTO_VTOL_TAKEOFF = 10,
    PX4_CUSTOM_SUB_MODE_EXTERNAL1 = 11,
    PX4_CUSTOM_SUB_MODE_EXTERNAL2 = 12,
    PX4_CUSTOM_SUB_MODE_EXTERNAL3 = 13,
    PX4_CUSTOM_SUB_MODE_EXTERNAL4 = 14,
    PX4_CUSTOM_SUB_MODE_EXTERNAL5 = 15,
    PX4_CUSTOM_SUB_MODE_EXTERNAL6 = 16,
    PX4_CUSTOM_SUB_MODE_EXTERNAL7 = 17,
    PX4_CUSTOM_SUB_MODE_EXTERNAL8 = 18,
    PX4_CUSTOM_SUB_MODE_GUIDED_COURSE = 19,
    PX4_CUSTOM_SUB_MODE_AUTO_DESCEND = 20,
} PX4_CUSTOM_SUB_MODE_AUTO_ENUM;


typedef enum {
    PX4_CUSTOM_SUB_MODE_POSCTL_POSCTL = 0,
    PX4_CUSTOM_SUB_MODE_POSCTL_ORBIT = 1,
    PX4_CUSTOM_SUB_MODE_POSCTL_SLOW = 2,
} PX4_CUSTOM_SUB_MODE_POSCTL_ENUM;


void px4_flight_mode_name4(char* const name4, uint32_t custom_mode)
{
    uint8_t main_mode = (custom_mode >> 16) & 0xFF;
    uint8_t sub_mode  = (custom_mode >> 24) & 0xFF;

    switch (main_mode) {
    case PX4_CUSTOM_MAIN_MODE_MANUAL:                strcpy(name4, "MANU"); break;
    case PX4_CUSTOM_MAIN_MODE_ALTCTL:                strcpy(name4, "ALTH"); break;

    case PX4_CUSTOM_MAIN_MODE_POSCTL:
        switch (sub_mode) {
        case PX4_CUSTOM_SUB_MODE_POSCTL_POSCTL:      strcpy(name4, "POSI"); break;
        case PX4_CUSTOM_SUB_MODE_POSCTL_ORBIT:       strcpy(name4, "ORBT"); break;
        case PX4_CUSTOM_SUB_MODE_POSCTL_SLOW:        strcpy(name4, "SLOW"); break;
        default:
            strcpy(name4, "?   ");
            break;
        }
        break;

    case PX4_CUSTOM_MAIN_MODE_AUTO:
        switch (sub_mode) {
        case PX4_CUSTOM_SUB_MODE_AUTO_READY:         strcpy(name4, "RDY "); break;
        case PX4_CUSTOM_SUB_MODE_AUTO_TAKEOFF:       strcpy(name4, "TKOF"); break;
        case PX4_CUSTOM_SUB_MODE_AUTO_LOITER:        strcpy(name4, "LOIT"); break;
        case PX4_CUSTOM_SUB_MODE_AUTO_MISSION:       strcpy(name4, "MISS"); break;
        case PX4_CUSTOM_SUB_MODE_AUTO_RTL:           strcpy(name4, "RTL "); break;
        case PX4_CUSTOM_SUB_MODE_AUTO_LAND:          strcpy(name4, "LAND"); break;
        case PX4_CUSTOM_SUB_MODE_AUTO_FOLLOW_TARGET: strcpy(name4, "FOLL"); break;
        case PX4_CUSTOM_SUB_MODE_AUTO_PRECLAND:      strcpy(name4, "PLND"); break;
        case PX4_CUSTOM_SUB_MODE_AUTO_VTOL_TAKEOFF:  strcpy(name4, "VTKO"); break;
        case PX4_CUSTOM_SUB_MODE_GUIDED_COURSE:      strcpy(name4, "GUID"); break;
        case PX4_CUSTOM_SUB_MODE_AUTO_DESCEND:       strcpy(name4, "DESC"); break;
        default:
            strcpy(name4, "?   ");
            break;
        }
        break;

    case PX4_CUSTOM_MAIN_MODE_ACRO:                  strcpy(name4, "ACRO"); break;
    case PX4_CUSTOM_MAIN_MODE_OFFBOARD:              strcpy(name4, "OFFB"); break;
    case PX4_CUSTOM_MAIN_MODE_STABILIZED:            strcpy(name4, "STAB"); break;
    case PX4_CUSTOM_MAIN_MODE_RATTITUDE_LEGACY:      strcpy(name4, "RATT"); break;
    case PX4_CUSTOM_MAIN_MODE_SIMPLE:                strcpy(name4, "SIMP"); break;
    case PX4_CUSTOM_MAIN_MODE_TERMINATION:           strcpy(name4, "TERM"); break;
    case PX4_CUSTOM_MAIN_MODE_ALTITUDE_CRUISE:       strcpy(name4, "CRUS"); break;
    case PX4_CUSTOM_MAIN_MODE_MANUAL_PARKING:        strcpy(name4, "PARK"); break;

    default:
        strcpy(name4, "?   ");
        break;
    }
}


#endif // PX4_PROTOCOL_H
