//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
// OlliW @ www.olliw.eu
//*******************************************************
// rx hal splicer for ESP targets
//*******************************************************

//-------------------------------------------------------
//-- ESP Receivers
//-------------------------------------------------------

//-- 868/915 MHz ESP Generic Devices (SX127x)

#ifdef RX_ELRS_GENERIC_900_ESP8285
#include "rx-hal-generic-900-esp8285.h"
#endif

#ifdef RX_ELRS_GENERIC_900_PA_ESP8285
#include "rx-hal-generic-900-pa-esp8285.h"
#endif

#ifdef RX_ELRS_GENERIC_900_TD_PA_ESP32
#include "rx-hal-generic-900-td-pa-esp32.h"
#endif

#ifdef RX_ELRS_GENERIC_LR1121_TD_ESP32
#include "rx-hal-generic-lr1121-td-esp32.h"
#endif

#ifdef RX_ELRS_GENERIC_C3_LR1121_ESP32C3
#include "rx-hal-generic-c3-lr1121-esp32c3.h"
#endif

//-- 868/915 MHz ESP devices (SX127x) with overlays or other variations

#ifdef RX_RADIOMASTER_BR3_900_ESP8285
#include "rx-hal-radiomaster-br3-900-esp8285.h"
#endif

#ifdef RX_IFLIGHT_ELRS_TD_900_ESP32
#include "rx-hal-generic-900-td-pa-esp32.h"
#endif


//-- 2.4 GHz ESP Generic Devices (SX128x)

#ifdef RX_ELRS_GENERIC_2400_ESP8285
#include "rx-hal-generic-2400-esp8285.h"
#endif

#ifdef RX_ELRS_GENERIC_2400_PA_ESP8285
#include "rx-hal-generic-2400-pa-esp8285.h"
#endif

#ifdef RX_ELRS_GENERIC_2400_D_PA_ESP8285
#include "rx-hal-generic-2400-d-pa-esp8285.h"
#endif

#ifdef RX_ELRS_GENERIC_2400_TD_PA_ESP32
#include "rx-hal-generic-2400-td-pa-esp32.h"
#endif

//-- 2.4 GHz ESP devices (SX128x) with overlays or other variations

#ifdef RX_IFLIGHT_ELRS_TD_2400_ESP32
#include "rx-hal-iflight-elrs-td-2400-esp32.h"
#endif

#ifdef RX_IFLIGHT_ELRS_2400_ESP8285
#include "rx-hal-iflight-elrs-2400-esp8285.h"
#endif

#ifdef RX_FLYSKY_PR02_2400_TD_ESP32S3
#include "rx-hal-flysky-pr02-2400-td-esp32s3.h"
#endif


//-- 2.4 GHz & 868/915 MHz ESP Generic Devices (LR1121)

#ifdef RX_BAYCK_UR1000_LR1121_ESP32C3
#include "rx-hal-bayck-ur1000-lr1121-esp32c3.h"
#endif


//-- ESP Selected Receivers

#ifdef RX_BAYCK_NANO_PRO_900_ESP8285
#include "rx-hal-generic-900-pa-esp8285.h"
#endif

#ifdef RX_SPEEDYBEE_NANO_2400_ESP8285
#include "rx-hal-generic-2400-pa-esp8285.h"
#endif

#ifdef RX_RADIOMASTER_RP4TD_2400_ESP32
#include "rx-hal-radiomaster-rp4td-2400-esp32.h"
#endif

#ifdef RX_BETAFPV_SUPERD_2400_ESP32
#include "rx-hal-generic-2400-td-pa-esp32.h"
#endif

#ifdef RX_RADIOMASTER_XR4_ESP32
#include "rx-hal-radiomaster-xr4-esp32.h"
#endif

#ifdef RX_RADIOMASTER_XR1_ESP32C3
#include "rx-hal-radiomaster-xr1-esp32c3.h"
#endif

#ifdef TX_RADIOMASTER_RP4TD_2400_ESP32
#include "tx-hal-radiomaster-rp4td-2400-esp32.h"
#endif


//-------------------------------------------------------
//-- ESP Tx Modules (external)
//-------------------------------------------------------

#ifdef TX_BETAFPV_MICRO_1W_2400_ESP32
#include "tx-hal-betafpv-micro-1w-2400-esp32.h"
#endif

#ifdef TX_RADIOMASTER_BANDIT_MICRO_900_ESP32
#include "tx-hal-radiomaster-bandit-series-900-esp32.h"
#endif

#ifdef TX_RADIOMASTER_BANDIT_900_ESP32
#include "tx-hal-radiomaster-bandit-series-900-esp32.h"
#endif

#ifdef TX_RADIOMASTER_RANGER_2400_ESP32
#include "tx-hal-radiomaster-ranger-2400-esp32.h"
#endif

#ifdef TX_RADIOMASTER_NOMAD_ESP32
#include "tx-hal-radiomaster-nomad-esp32.h"
#endif


//-------------------------------------------------------
//-- ESP Internal Tx Modules
//-------------------------------------------------------

#ifdef TX_JUMPER_INTERNAL_2400_ESP32
#include "tx-hal-jumper-int-2400-esp32.h"
#endif

#ifdef TX_JUMPER_INTERNAL_900_ESP32
#include "tx-hal-jumper-int-900-esp32.h"
#endif

#ifdef TX_JUMPER_INTERNAL_LR1121_ESP32
#include "tx-hal-jumper-int-lr1121-esp32.h"
#endif

#ifdef TX_RADIOMASTER_INTERNAL_2400_ESP32
#include "tx-hal-radiomaster-int-2400-esp32.h"
#endif

#ifdef TX_RADIOMASTER_INTERNAL_BOXER_2400_ESP32
#include "tx-hal-radiomaster-int-boxer-2400-esp32.h"
#endif

#ifdef TX_RADIOMASTER_INTERNAL_TX15_ESP32
#include "tx-hal-radiomaster-int-tx15-esp32.h"
#endif

#ifdef TX_RADIOMASTER_INTERNAL_TX16SMK3_ESP32
#include "tx-hal-radiomaster-int-tx16smk3-esp32.h"
#endif

#ifdef TX_RADIOMASTER_INTERNAL_GX10_ESP32
#include "tx-hal-radiomaster-int-gx10-esp32.h"
#endif

#ifdef TX_RADIOMASTER_INTERNAL_GX12_ESP32
#include "tx-hal-radiomaster-int-gx12-esp32.h"
#endif

#ifdef TX_RADIOMASTER_INTERNAL_GX15_ESP32
#include "tx-hal-radiomaster-int-gx15-esp32.h"
#endif

#ifdef TX_RADIOMASTER_INTERNAL_AX12_ESP32
#include "tx-hal-radiomaster-int-ax12-esp32.h"
#endif

#ifdef TX_FLYSKY_INTERNAL_PA01_2400_ESP32S3
#include "tx-hal-flysky-int-pa01-2400-esp32s3.h"
#endif

#ifdef TX_ELRS_SENDUWING_INTERNAL_2400_ESP32
#include "tx-hal-senduwing-int-2400-esp32.h"
#endif
