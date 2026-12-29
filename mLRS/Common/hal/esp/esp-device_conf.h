//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
// OlliW @ www.olliw.eu
//*******************************************************
// device configuration splicer for ESP targets
//*******************************************************

//-------------------------------------------------------
// ESP Boards
//-------------------------------------------------------

//-------------------------------------------------------
//-- ESP Receivers
//-------------------------------------------------------

//-- 868/915 MHz ESP Generic Devices (SX127x)

#ifdef RX_ELRS_GENERIC_900_ESP8285
  #define DEVICE_NAME "GENERIC 900"
  #define DEVICE_IS_RECEIVER
  #define DEVICE_HAS_SX127x
  #define FREQUENCY_BAND_868_MHZ
  #define FREQUENCY_BAND_915_MHZ_FCC
#endif

#ifdef RX_ELRS_GENERIC_900_PA_ESP8285
  #define DEVICE_NAME "GENERIC 900 PA"
  #define DEVICE_IS_RECEIVER
  #define DEVICE_HAS_SX127x
  #define FREQUENCY_BAND_868_MHZ
  #define FREQUENCY_BAND_915_MHZ_FCC
#endif

#ifdef RX_ELRS_GENERIC_900_TD_PA_ESP32
  #define DEVICE_NAME "GENERIC 900 TD PA"
  #define DEVICE_IS_RECEIVER
  #define DEVICE_HAS_SX127x
  #define FREQUENCY_BAND_868_MHZ
  #define FREQUENCY_BAND_915_MHZ_FCC
#endif

//-- 868/915 MHz ESP devices (SX127x) with overlays or other variations

#ifdef RX_RADIOMASTER_BR3_900_ESP8285
  #define DEVICE_NAME "RM BR3 900"
  #define DEVICE_IS_RECEIVER
  #define DEVICE_HAS_SX127x
  #define FREQUENCY_BAND_868_MHZ
  #define FREQUENCY_BAND_915_MHZ_FCC
#endif

#ifdef RX_IFLIGHT_ELRS_TD_900_ESP32
  #define DEVICE_NAME "IFLIGHT 900 TD"
  #define DEVICE_IS_RECEIVER
  #define DEVICE_HAS_SX127x
  #define FREQUENCY_BAND_868_MHZ
  #define FREQUENCY_BAND_915_MHZ_FCC
#endif

//-- 2.4 GHz ESP Generic Devices (SX128x)

#ifdef RX_ELRS_GENERIC_2400_ESP8285
  #define DEVICE_NAME "GENERIC 2400"
  #define DEVICE_IS_RECEIVER
  #define DEVICE_HAS_SX128x
  #define FREQUENCY_BAND_2P4_GHZ
#endif

#ifdef RX_ELRS_GENERIC_2400_PA_ESP8285
  #define DEVICE_NAME "GENERIC 2400 PA"
  #define DEVICE_IS_RECEIVER
  #define DEVICE_HAS_SX128x
  #define FREQUENCY_BAND_2P4_GHZ
#endif

#ifdef RX_ELRS_GENERIC_2400_D_PA_ESP8285
  #define DEVICE_NAME "GENERIC 2400 D PA"
  #define DEVICE_IS_RECEIVER
  #define DEVICE_HAS_SX128x
  #define FREQUENCY_BAND_2P4_GHZ
#endif

#ifdef RX_ELRS_GENERIC_2400_TD_PA_ESP32
  #define DEVICE_NAME "GENERIC 2400 TD PA"
  #define DEVICE_IS_RECEIVER
  #define DEVICE_HAS_SX128x
  #define FREQUENCY_BAND_2P4_GHZ
#endif

//-- 2.4 GHz ESP devices (SX128x) with overlays or other variations

#ifdef RX_IFLIGHT_ELRS_TD_2400_ESP32
  #define DEVICE_NAME "IFLIGHT 2400 TD"
  #define DEVICE_IS_RECEIVER
  #define DEVICE_HAS_SX128x
  #define FREQUENCY_BAND_2P4_GHZ
#endif

#ifdef RX_IFLIGHT_ELRS_2400_ESP8285
  #define DEVICE_NAME "IFLIGHT 2400"
  #define DEVICE_IS_RECEIVER
  #define DEVICE_HAS_SX128x
  #define FREQUENCY_BAND_2P4_GHZ
#endif

#ifdef RX_FLYSKY_PR02_2400_TD_ESP32S3
  #define DEVICE_NAME "Flysky PR02 2400"
  #define DEVICE_IS_RECEIVER
  #define DEVICE_HAS_SX128x
  #define FREQUENCY_BAND_2P4_GHZ
#endif

//-- 2.4 GHz & 868/915 MHz ESP Generic Devices (LR1121)

#ifdef RX_ELRS_GENERIC_LR1121_TD_ESP32
  #define DEVICE_NAME "GENERIC LR1121 TD"
  #define DEVICE_IS_RECEIVER
  #define DEVICE_HAS_LR11xx
  #define FREQUENCY_BAND_2P4_GHZ
  #define FREQUENCY_BAND_868_MHZ
  #define FREQUENCY_BAND_915_MHZ_FCC
#endif

#ifdef RX_ELRS_GENERIC_C3_LR1121_ESP32C3
  #define DEVICE_NAME "GENERIC C3 LR1121"
  #define DEVICE_IS_RECEIVER
  #define DEVICE_HAS_LR11xx
  #define FREQUENCY_BAND_2P4_GHZ
  #define FREQUENCY_BAND_868_MHZ
  #define FREQUENCY_BAND_915_MHZ_FCC
#endif

//-- 2.4 GHz & 868/915 MHz ESP devices (LR1121) with overlays or other variations

#ifdef RX_BAYCK_UR1000_LR1121_ESP32C3
  #define DEVICE_NAME "BAYCK UR1000"
  #define DEVICE_IS_RECEIVER
  #define DEVICE_HAS_LR11xx
  #define FREQUENCY_BAND_2P4_GHZ
  #define FREQUENCY_BAND_868_MHZ
  #define FREQUENCY_BAND_915_MHZ_FCC
#endif


//-- ESP Selected Receivers

#ifdef RX_BAYCK_NANO_PRO_900_ESP8285
  #define DEVICE_NAME "BAYCK NANO PRO 900"
  #define DEVICE_IS_RECEIVER
  #define DEVICE_HAS_SX127x
  #define FREQUENCY_BAND_868_MHZ
  #define FREQUENCY_BAND_915_MHZ_FCC
#endif

#ifdef RX_SPEEDYBEE_NANO_2400_ESP8285
  #define DEVICE_NAME "SPEEDYBEE NANO 2.4G"
  #define DEVICE_IS_RECEIVER
  #define DEVICE_HAS_SX128x
  #define FREQUENCY_BAND_2P4_GHZ
#endif

#ifdef RX_BETAFPV_SUPERD_2400_ESP32
  #define DEVICE_NAME "BetaFPV SuperD 2.4G"
  #define DEVICE_IS_RECEIVER
  #define DEVICE_HAS_SX128x
  #define FREQUENCY_BAND_2P4_GHZ
#endif

#ifdef RX_RADIOMASTER_RP4TD_2400_ESP32
  #define DEVICE_NAME "RM RP4TD 2.4G"
  #define DEVICE_IS_RECEIVER
  #define DEVICE_HAS_SX128x
  #define FREQUENCY_BAND_2P4_GHZ
#endif

#ifdef RX_RADIOMASTER_XR4_ESP32
  #define DEVICE_NAME "RM XR4"
  #define DEVICE_IS_RECEIVER
  #define DEVICE_HAS_LR11xx
  #define FREQUENCY_BAND_2P4_GHZ
  #define FREQUENCY_BAND_868_MHZ
  #define FREQUENCY_BAND_915_MHZ_FCC
#endif

#ifdef RX_RADIOMASTER_XR1_ESP32C3
  #define DEVICE_NAME "RM XR1"
  #define DEVICE_IS_RECEIVER
  #define DEVICE_HAS_LR11xx
  #define FREQUENCY_BAND_2P4_GHZ
  #define FREQUENCY_BAND_868_MHZ
  #define FREQUENCY_BAND_915_MHZ_FCC
#endif

#ifdef RX_GEPRC_LR20_ESP32C3
  #define DEVICE_NAME "GEPRC LR20"
  #define DEVICE_IS_RECEIVER
  #define DEVICE_HAS_LR20xx
  #define FREQUENCY_BAND_2P4_GHZ
  #define FREQUENCY_BAND_868_MHZ
  #define FREQUENCY_BAND_915_MHZ_FCC
#endif


//-------------------------------------------------------
//-- ESP Tx Modules (external)
//-------------------------------------------------------

#ifdef TX_RADIOMASTER_RP4TD_2400_ESP32 // receiver used as Tx module, SiK only
  #define DEVICE_NAME "RM RP4TD 2.4G"
  #define DEVICE_IS_TRANSMITTER
  #define DEVICE_HAS_SX128x
  #define FREQUENCY_BAND_2P4_GHZ
#endif

#ifdef TX_BETAFPV_MICRO_1W_2400_ESP32
  #define DEVICE_NAME "BetaFPV Micro1W 2.4G"
  #define DEVICE_IS_TRANSMITTER
  #define DEVICE_HAS_SX128x
  #define FREQUENCY_BAND_2P4_GHZ
#endif

#ifdef TX_RADIOMASTER_BANDIT_MICRO_900_ESP32
  #define DEVICE_NAME "RM Bandit Micro 900"
  #define DEVICE_IS_TRANSMITTER
  #define DEVICE_HAS_SX127x
  #define FREQUENCY_BAND_868_MHZ
  #define FREQUENCY_BAND_915_MHZ_FCC
#endif

#ifdef TX_RADIOMASTER_BANDIT_900_ESP32
  #define DEVICE_NAME "RM Bandit 900"
  #define DEVICE_IS_TRANSMITTER
  #define DEVICE_HAS_SX127x
  #define FREQUENCY_BAND_868_MHZ
  #define FREQUENCY_BAND_915_MHZ_FCC
#endif

#ifdef TX_RADIOMASTER_RANGER_2400_ESP32
  #define DEVICE_NAME "RM Ranger 2.4G"
  #define DEVICE_IS_TRANSMITTER
  #define DEVICE_HAS_SX128x
  #define FREQUENCY_BAND_2P4_GHZ
#endif

#ifdef TX_RADIOMASTER_NOMAD_ESP32
  #define DEVICE_NAME "RM Nomad"
  #define DEVICE_IS_TRANSMITTER
  #define DEVICE_HAS_LR11xx
  #define FREQUENCY_BAND_2P4_GHZ
  #define FREQUENCY_BAND_868_MHZ
  #define FREQUENCY_BAND_915_MHZ_FCC
#endif


//-------------------------------------------------------
//-- ESP Internal Tx Modules
//-------------------------------------------------------

#ifdef TX_JUMPER_INTERNAL_2400_ESP32
  #define DEVICE_NAME "Jumper Int 2.4G"
  #define DEVICE_IS_TRANSMITTER
  #define DEVICE_HAS_SX128x
  #define FREQUENCY_BAND_2P4_GHZ
#endif

#ifdef TX_JUMPER_INTERNAL_900_ESP32
  #define DEVICE_NAME "Jumper Int 900"
  #define DEVICE_IS_TRANSMITTER
  #define DEVICE_HAS_SX127x
  #define FREQUENCY_BAND_868_MHZ
  #define FREQUENCY_BAND_915_MHZ_FCC
#endif

#ifdef TX_JUMPER_INTERNAL_LR1121_ESP32
  #define DEVICE_NAME "Jumper Int LR1121"
  #define DEVICE_IS_TRANSMITTER
  #define DEVICE_HAS_LR11xx
  #define FREQUENCY_BAND_2P4_GHZ
  #define FREQUENCY_BAND_868_MHZ
  #define FREQUENCY_BAND_915_MHZ_FCC
#endif

#ifdef TX_RADIOMASTER_INTERNAL_2400_ESP32
  #define DEVICE_NAME "RM Int 2.4G"
  #define DEVICE_IS_TRANSMITTER
  #define DEVICE_HAS_SX128x
  #define FREQUENCY_BAND_2P4_GHZ
#endif

#ifdef TX_RADIOMASTER_INTERNAL_BOXER_2400_ESP32
  #define DEVICE_NAME "RM Int Boxer 2.4G"
  #define DEVICE_IS_TRANSMITTER
  #define DEVICE_HAS_SX128x
  #define FREQUENCY_BAND_2P4_GHZ
#endif

#ifdef TX_RADIOMASTER_INTERNAL_TX15_ESP32
  #define DEVICE_NAME "RadioMaster Int TX15"
  #define DEVICE_IS_TRANSMITTER
  #define DEVICE_HAS_LR11xx
  #define FREQUENCY_BAND_2P4_GHZ
  #define FREQUENCY_BAND_868_MHZ
  #define FREQUENCY_BAND_915_MHZ_FCC
#endif

#ifdef TX_RADIOMASTER_INTERNAL_TX16SMK3_ESP32
  #define DEVICE_NAME "RM Int TX16S MK3"
  #define DEVICE_IS_TRANSMITTER
  #define DEVICE_HAS_LR11xx
  #define FREQUENCY_BAND_2P4_GHZ
  #define FREQUENCY_BAND_868_MHZ
  #define FREQUENCY_BAND_915_MHZ_FCC
#endif

#ifdef TX_RADIOMASTER_INTERNAL_GX10_ESP32
  #define DEVICE_NAME "RadioMaster Int GX10"
  #define DEVICE_IS_TRANSMITTER
  #define DEVICE_HAS_LR11xx
  #define FREQUENCY_BAND_2P4_GHZ
  #define FREQUENCY_BAND_868_MHZ
  #define FREQUENCY_BAND_915_MHZ_FCC
#endif

#ifdef TX_RADIOMASTER_INTERNAL_GX12_ESP32
  #define DEVICE_NAME "RadioMaster Int GX12"
  #define DEVICE_IS_TRANSMITTER
  #define DEVICE_HAS_LR11xx
  #define FREQUENCY_BAND_2P4_GHZ
  #define FREQUENCY_BAND_868_MHZ
  #define FREQUENCY_BAND_915_MHZ_FCC
#endif

#ifdef TX_RADIOMASTER_INTERNAL_GX15_ESP32
  #define DEVICE_NAME "RadioMaster Int GX15"
  #define DEVICE_IS_TRANSMITTER
  #define DEVICE_HAS_SX128x
  #define FREQUENCY_BAND_2P4_GHZ
#endif

#ifdef TX_RADIOMASTER_INTERNAL_AX12_ESP32
  #define DEVICE_NAME "RadioMaster Int AX12"
  #define DEVICE_IS_TRANSMITTER
  #define DEVICE_HAS_LR11xx
  #define FREQUENCY_BAND_2P4_GHZ
  #define FREQUENCY_BAND_868_MHZ
  #define FREQUENCY_BAND_915_MHZ_FCC
#endif

#ifdef TX_FLYSKY_INTERNAL_PA01_2400_ESP32S3
  #define DEVICE_NAME "Flysky Int PA01 2.4G"
  #define DEVICE_IS_TRANSMITTER
  #define DEVICE_HAS_SX128x
  #define FREQUENCY_BAND_2P4_GHZ
#endif
