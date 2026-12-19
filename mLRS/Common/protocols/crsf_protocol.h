//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
// OlliW @ www.olliw.eu
//*******************************************************
// CRSF Protocol
//
// The CRSF protocol details have been thankfully released by TBS
// https://github.com/tbs-fpv/tbs-crsf-spec/blob/main/crsf.md

// CRSF frame format:
//   address (aka sync byte)
//   len
//   type/frame_id
//   payload
//   crc8
// len is the length including type, payload, crc8, so it is len(frame)-2
// crc8 includes type, payload
// maximal frame length is 64 bytes
// maximal len value is thus 62 bytes
// maximal payload length is thus 60 bytes
//
// baudrate:
// 416666 for receiver -> autopilot
// 400000 for radio -> tx module
//
// depending on type/frame_id, the payload can have additional sub-struture
// CMD frame structure (frame type 0x32):
//   address
//   len
//   frame type (0x32)
//   destination address
//   origin address
//   command ID
//   command payload
//   command crc8
//   crc8
//
//*******************************************************
#ifndef CRSF_PROTOCOL_H
#define CRSF_PROTOCOL_H
#pragma once


#ifndef PACKED
  #define CRSF_PACKED(__Declaration__)  __Declaration__ __attribute__((packed)) // that's for __GNUC__
#else
  #define CRSF_PACKED  PACKED
#endif


#define CRSF_FRAME_LEN_MAX  64 // some implementations seem to assume more, when using it add some bytes


typedef enum {
    CRSF_ADDRESS_BROADCAST              = 0x00,
    CRSF_ADDRESS_FLIGHT_CONTROLLER      = 0xC8,
    CRSF_ADDRESS_RADIO                  = 0xEA, // tx module -> radio
    CRSF_ADDRESS_RECEIVER               = 0xEC,
    CRSF_ADDRESS_TRANSMITTER_MODULE     = 0xEE, // radio -> tx module

    CRSF_OPENTX_SYNC                    = 0xC8, // also defined as such in the TBS specs
} CRSF_ADDRESS_ENUM;


typedef enum {
    // normal frames
    CRSF_FRAME_ID_GPS                   = 0x02,
    CRSF_FRAME_ID_GPS_TIME              = 0x03,
    CRSF_FRAME_ID_VARIOMETER            = 0x07,
    CRSF_FRAME_ID_BATTERY               = 0x08,
    CRSF_FRAME_ID_BARO_ALTITUDE         = 0x09,
    CRSF_FRAME_ID_AIRSPEED              = 0x0A,
    CRSF_FRAME_ID_TEMP                  = 0x0D,
    CRSF_FRAME_ID_BAROMETER             = 0x11,
    CRSF_FRAME_ID_LINK_STATISTICS       = 0x14,
    CRSF_FRAME_ID_RC_CHANNELS           = 0x16, // Note: EdgeTx adds a 25th byte for arming state !! https://github.com/olliw42/mLRS/issues/297
    CRSF_FRAME_ID_SUBSET_RC_CHANNELS_PACKED = 0x17,
    CRSF_FRAME_ID_LINK_STATISTICS_RX    = 0x1C,
    CRSF_FRAME_ID_LINK_STATISTICS_TX    = 0x1D,
    CRSF_FRAME_ID_ATTITUDE              = 0x1E,
    CRSF_FRAME_ID_MAVLINK_FC            = 0x1F,
    CRSF_FRAME_ID_FLIGHT_MODE           = 0x21,

    // extended frames
    CRSF_FRAME_ID_PING_DEVICES          = 0x28,
    CRSF_FRAME_ID_DEVICE_INFO           = 0x29,
    CRSF_FRAME_ID_REQUEST_SETTINGS      = 0x2A, // ??? not in TBS spec ???
    CRSF_FRAME_ID_PARAMETER_SETTINGS_ENTRY = 0x2B,
    CRSF_FRAME_ID_PARAMETER_READ        = 0x2C,
    CRSF_FRAME_ID_PARAMETER_WRITE       = 0x2D,
    CRSF_FRAME_ID_COMMAND               = 0x32,
    CRSF_FRAME_ID_RADIO                 = 0x3A,

    CRSF_FRAME_ID_KISS_REQUEST          = 0x78,
    CRSF_FRAME_ID_KISS_RESPONSE         = 0x79,
    CRSF_FRAME_ID_MSP_REQUSET           = 0x7A,
    CRSF_FRAME_ID_MSP_RESPONSE          = 0x7B,
    CRSF_FRAME_ID_MSP_WRITE             = 0x7C, // ??? not in TBS spec ???
    CRSF_FRAME_ID_AP_CUSTOM_TELEM_LEGACY = 0x7F, // ??? not in TBS spec ???
    CRSF_FRAME_ID_AP_CUSTOM_TELEM       = 0x80,

    CRSF_FRAME_ID_MBRIDGE_TO_MODULE     = 0x81, // radio -> tx module
    CRSF_FRAME_ID_MBRIDGE_TO_RADIO      = 0x82, // tx module -> radio

    CRSF_FRAME_ID_MAVLINK_ENVELOPE      = 0xAA,
    CRSF_FRAME_ID_MAVLINK_SYSTEM_STATUS = 0xAC,
} CRSF_FRAME_ID_ENUM;


typedef enum {
    CRSF_COMMAND_ID                     = 0x10, // 0x32.0x10 Crossfire
} CRSF_COMMAND_ID_ENUM;


// 0x32.0x10 Crossfire command options
typedef enum {
    CRSF_COMMAND_SET_BIND_MODE          = 0x01, // command to enter bind mode
    CRSF_COMMAND_CANCEL_BIND_MODE       = 0x02, // command to cancel bind mode
    CRSF_COMMAND_SET_MODEL_SELECTION    = 0x05, // command to select model/receiver
    CRSF_COMMAND_QUERY_MODEL_SELECTION  = 0x06, // query frame of current selection
    CRSF_COMMAND_REPLY_MODEL_SELECTION  = 0x07, // reply frame of current selection
} CRSF_COMMAND_ENUM;


// SubType IDs for CRSF_FRAME_ID_AP_CUSTOM_TELEM
typedef enum {
    CRSF_AP_CUSTOM_TELEM_TYPE_SINGLE_PACKET_PASSTHROUGH = 0xF0,
    CRSF_AP_CUSTOM_TELEM_TYPE_STATUS_TEXT = 0xF1,
    CRSF_AP_CUSTOM_TELEM_TYPE_MULTI_PACKET_PASSTHROUGH = 0xF2,
} CRSF_AP_CUSTOM_TELEM_TYPE_ENUM;


typedef enum {
    CRSF_POWER_0_mW = 0,
    CRSF_POWER_10_mW,
    CRSF_POWER_25_mW,
    CRSF_POWER_100_mW,
    CRSF_POWER_500_mW,
    CRSF_POWER_1000_mW,
    CRSF_POWER_2000_mW,
    CRSF_POWER_250_mW,
    CRSF_POWER_50_mW
} CRSF_POWER_ENUM;


typedef enum {
    CRSF_RFMODE_4_HZ = 0,
    CRSF_RFMODE_50_HZ,
    CRSF_RFMODE_150_HZ,
    CRSF_RFMODE_250_HZ,
} CRSF_RFMODE_ENUM;


//-- Frame Structure

// final crc8 included in payload or cmd_data, hence these fields are one byte longer
CRSF_PACKED(
typedef union
{
    uint8_t c[64];
    CRSF_PACKED(struct {
        uint8_t address;  // [0]
        uint8_t len;      // [1]
        uint8_t frame_id; // [2]
        CRSF_PACKED(union {
            uint8_t payload[64 - 4 + 1];  // [3], +1 for crc
            CRSF_PACKED(struct {
                uint8_t cmd_dest_address; // [3]
                uint8_t cmd_src_address;  // [4]
                uint8_t cmd_id;           // [5]
                uint8_t cmd_data[64 - 4 - 3 + 1]; // [6], +1 for crc
            });
        });
    });
}) tCrsfFrame;


//-- RC Channel frame
// do not confuse with sbus, it is similar to sbus packet format, but not sbus values
// #define TICKS_TO_US(x)  ((x - 992) * 5 / 8 + 1500)
// #define US_TO_TICKS(x)  ((x - 1500) * 8 / 5 + 992)

CRSF_PACKED(
typedef struct {
    uint16_t ch0  : 11; // 11 bits per channel * 16 channels = 22 bytes
    uint16_t ch1  : 11;
    uint16_t ch2  : 11;
    uint16_t ch3  : 11;
    uint16_t ch4  : 11;
    uint16_t ch5  : 11;
    uint16_t ch6  : 11;
    uint16_t ch7  : 11;
    uint16_t ch8  : 11;
    uint16_t ch9  : 11;
    uint16_t ch10 : 11;
    uint16_t ch11 : 11;
    uint16_t ch12 : 11;
    uint16_t ch13 : 11;
    uint16_t ch14 : 11;
    uint16_t ch15 : 11;
}) tCrsfRcChannelV1;

#define CRSF_RCCHANNEL_V1_LEN  22 // LEN vs SIZE style guide ??


// frame: adr, len, frame id, data, crc
CRSF_PACKED(
typedef struct
{
    uint8_t address;
    uint8_t len;
    uint8_t frame_id;
    tCrsfRcChannelV1 ch;
    uint8_t crc;
}) tCrsfRcChannelV1Frame;

#define CRSF_RCCHANNEL_V1_FRAME_LEN  (CRSF_RCCHANNEL_V1_LEN + 4)


CRSF_PACKED(
typedef struct {
    uint16_t ch0  : 11; // 11 bits per channel * 16 channels = 22 bytes
    uint16_t ch1  : 11;
    uint16_t ch2  : 11;
    uint16_t ch3  : 11;
    uint16_t ch4  : 11;
    uint16_t ch5  : 11;
    uint16_t ch6  : 11;
    uint16_t ch7  : 11;
    uint16_t ch8  : 11;
    uint16_t ch9  : 11;
    uint16_t ch10 : 11;
    uint16_t ch11 : 11;
    uint16_t ch12 : 11;
    uint16_t ch13 : 11;
    uint16_t ch14 : 11;
    uint16_t ch15 : 11;
    uint8_t status;
    uint16_t ch16 : 11;
    uint16_t ch17 : 11;
    uint16_t ch18 : 11;
    uint16_t ch19 : 11;
    uint16_t ch20 : 11;
    uint16_t ch21 : 11;
    uint16_t ch22 : 11;
    uint16_t ch23 : 11;
    uint16_t ch24 : 11;
    uint16_t ch25 : 11;
    uint16_t ch26 : 11;
    uint16_t ch27 : 11;
    uint16_t ch28 : 11;
    uint16_t ch29 : 11;
    uint16_t ch30 : 11;
    uint16_t ch31 : 11;
}) tCrsfRcChannelV2;

#define CRSF_RCCHANNEL_V2_LEN  (22 + 1 + 22)


CRSF_PACKED(
typedef struct
{
    uint8_t address;
    uint8_t len;
    uint8_t frame_id;
    tCrsfRcChannelV2 ch;
    uint8_t crc;
}) tCrsfRcChannelV2Frame;

#define CRSF_RCCHANNEL_V2_FRAME_LEN  (CRSF_RCCHANNEL_V2_LEN + 4)


//-- Subset RC Channels Packed frame
// ArduPilot 0x17, 11 bit: pwm = x / 2 + 988
//   => x =    0 for pwm = 988
//      x = 1024 for pwm = 1500
//      x = 2047 for pwm = 2011

CRSF_PACKED(
typedef struct
{
    uint8_t starting_channel    : 5; // channel number of the first channel in the frame
    uint8_t res_configuration   : 2; // configuration for the RC data resolution, 10 - 13 bits
    uint8_t digital_switch_flag : 1; // configuration bit for digital channel
    tCrsfRcChannelV1 ch_16x11bit;
}) tCrsfSubsetRcChannelsPacked_16x11bit;

#define CRSF_SUBSET_RCCHANNELS_PACKED_16X11BIT_LEN  (1 + 22)


CRSF_PACKED(
typedef struct
{
    uint8_t address;
    uint8_t len;
    uint8_t frame_id;
    tCrsfSubsetRcChannelsPacked_16x11bit ch;
    uint8_t crc;
}) tCrsfSubsetRcChannelsPackedFrame_16x11bit;

#define CRSF_SUBSET_RCCHANNELS_PACKED_16X11BIT_FRAME_LEN  (CRSF_SUBSET_RCCHANNELS_PACKED_16X11BIT_LEN + 4)


//-- Link statistics frames

/* 0x14 Link Statistics

  uint8_t     up_rssi_ant1;       // Uplink RSSI Antenna 1 (dBm * -1)
  uint8_t     up_rssi_ant2;       // Uplink RSSI Antenna 2 (dBm * -1)
  uint8_t     up_link_quality;    // Uplink Package success rate / Link quality (%)
  int8_t      up_snr;             // Uplink SNR (dB)
  uint8_t     active_antenna;     // number of currently best antenna
  uint8_t     rf_profile;         // enum {4fps = 0 , 50fps, 150fps}
  uint8_t     up_rf_power;        // enum {0mW = 0, 10mW, 25mW, 100mW, 500mW, 1000mW, 2000mW, 250mW, 50mW}
  uint8_t     down_rssi;          // Downlink RSSI (dBm * -1)
  uint8_t     down_link_quality;  // Downlink Package success rate / Link quality (%)
  int8_t      down_snr;           // Downlink SNR (dB)
*/
CRSF_PACKED(
typedef struct
{
    uint8_t uplink_rssi1;               // EdgeTx -> "1RSS"   dBm
    uint8_t uplink_rssi2;               // EdgeTx -> "2RSS"   dBm
    uint8_t uplink_LQ;                  // EdgeTx -> "RQly"   %
    int8_t uplink_snr;                  // EdgeTx -> "RSNR"   dB
    uint8_t active_antenna;             // EdgeTx -> "ANT"
    uint8_t mode;                       // EdgeTx -> "RFMD"
    uint8_t uplink_transmit_power;      // EdgeTx -> "TPWR"   mW    ?OpenTx -> "TPw2", in CRSF units
    uint8_t downlink_rssi;              // EdgeTx -> "TRSS"   dBm
    uint8_t downlink_LQ;                // EdgeTx -> "TQly"   %
    int8_t downlink_snr;                // EdgeTx -> "TSNR"   dB
}) tCrsfLinkStatistics;

#define CRSF_LINK_STATISTICS_LEN  10


// adr, len, frame id, data, crc
CRSF_PACKED(
typedef struct {
    uint8_t address;
    uint8_t len;
    uint8_t frame_id;
    tCrsfLinkStatistics ls;
    uint8_t crc;
}) tCrsfLinkStatisticsFrame;

#define CRSF_LINK_STATISTICS_FRAME_LEN  (CRSF_LINK_STATISTICS_LEN + 4)


/* 0x1C Link Statistics RX

  uint8_t rssi_db;        // RSSI (dBm * -1)
  uint8_t rssi_percent;   // RSSI in percent
  uint8_t link_quality;   // Package success rate / Link quality (%)
  int8_t  snr;            // SNR (dB)
  uint8_t rf_power_db;    // rf power in dBm
*/
CRSF_PACKED(
typedef struct
{
    uint8_t downlink_rssi;
    uint8_t downlink_rssi_percent;      // EdgeTx -> "RRSP"   %
    uint8_t downlink_LQ;
    int8_t downlink_snr;
    uint8_t uplink_transmit_power;      // EdgeTx -> "TPWR"   dBm   !duplicate name!
}) tCrsfLinkStatisticsRx;

#define CRSF_LINK_STATISTICS_RX_LEN  5


/* 0x1D Link Statistics TX

  uint8_t rssi_db;        // RSSI (dBm * -1)
  uint8_t rssi_percent;   // RSSI in percent
  uint8_t link_quality;   // Package success rate / Link quality (%)
  int8_t  snr;            // SNR (dB)
  uint8_t rf_power_db;    // rf power in dBm
  uint8_t fps;            // rf frames per second (fps / 10)
*/
CRSF_PACKED(
typedef struct
{
    uint8_t uplink_rssi;
    uint8_t uplink_rssi_percent;        // EdgeTx -> "TRSP"   %
    uint8_t uplink_LQ;
    int8_t uplink_snr;
    uint8_t downlink_transmit_power;    // EdgeTx -> "RPWR"   dBm
    uint8_t uplink_fps;                 // EdgeTx -> "TFPS"   Hz
}) tCrsfLinkStatisticsTx;

#define CRSF_LINK_STATISTICS_TX_LEN  6


/* 0x29 Device Info

  char[]      Device_name; // null-terminated string
  uint32_t    Serial_number;
  uint32_t    Hardware_ID;
  uint32_t    Firmware_ID;
  uint8_t     Parameters_total; // total amount of parameters
  uint8_t     Parameter_version_number;

  this cannot be put into a fixed struct, so we only define the last fragment here
*/
CRSF_PACKED(
typedef struct
{
    uint32_t serial_number;
    uint32_t hardware_id;
    uint32_t firmware_id;
    uint8_t  parameters_total;
    uint8_t  parameter_version_number;
}) tCrsfDeviceInfoFragment;

#define CRSF_DEVICE_INFO_FRAGMENT_LEN  14


//-- Telemetry data frames

// CRSF_FRAME_ID_GPS  0x02
CRSF_PACKED(
typedef struct
{
    int32_t latitude; // degree / 1e7                 // OpenTx -> "GPS"
    int32_t longitude; // degree / 1e7                // OpenTx -> "GPS"
    uint16_t groundspeed; // km/h / 100               // OpenTx -> "GSpd"
    uint16_t gps_heading; // degree / 100             // OpenTx -> "Hdg"
    uint16_t altitude; // meter - 1000m offset        // OpenTx -> "GAlt" NO: OTX2.15 has a bug, shows it also as "Alt"!!
    uint8_t satellites;                               // OpenTx -> "Sats"
}) tCrsfGps;

#define CRSF_GPS_LEN  15


// CRSF_FRAME_ID_GPS_TIME  0x03
CRSF_PACKED(
typedef struct
{
    int16_t year;           // EdgeTx since v2.??.?=? -> "GPS" ????
    uint8_t month;
    uint8_t day;
    uint8_t hour;
    uint8_t minute;
    uint8_t second;
    uint16_t millisecond;
}) tCrsfGpsTime;

#define CRSF_GPS_TIME_LEN  9


// CRSF_FRAME_ID_VARIOMETER  0x07
CRSF_PACKED(
typedef struct
{
    int16_t v_speed; // Vertical speed cm/s           // OpenTx -> "VSpd"
}) tCrsfVariometer;

#define CRSF_VARIOMETER_LEN  2


// CRSF_FRAME_ID_BATTERY  0x08
CRSF_PACKED(
typedef struct
{
    uint16_t voltage; // mV * 100                     // OpenTx -> "RxBt"
    uint16_t current; // mA * 100                     // OpenTx -> "Curr"
    uint8_t capacity[3]; // mAh                       // openTx -> "Capa"
    uint8_t remaining; // percent                     // OpenTx -> "Bat%"
}) tCrsfBattery;

#define CRSF_BATTERY_LEN  8


// CRSF_FRAME_ID_ATTITUDE  0x1E
CRSF_PACKED(
typedef struct
{
    int16_t pitch; // rad * 1e4                       // OpenTx -> "Ptch"
    int16_t roll; // rad * 1e4                        // OpenTx -> "Roll"
    int16_t yaw; // rad * 1e4                         // OpenTx -> "Yaw"
}) tCrsfAttitude;

#define CRSF_ATTITUDE_LEN  6


// CRSF_FRAME_ID_FLIGHT_MODE  0x21
CRSF_PACKED(
typedef struct
{
    char flight_mode[16]; // null-terminated string   // OpenTx -> "FM"
}) tCrsfFlightMode;

#define CRSF_FLIGHT_MODE_LEN  16


// CRSF_FRAME_ID_BARO_ALTITUDE  0x09
CRSF_PACKED(
typedef struct
{
//??    uint16_t altitude; // dm -1000m if 0x8000 not set, else in m    // OpenTx -> "Alt"
    uint16_t altitude_packed; // Altitude above start (calibration) point
    int8_t vertical_speed_packed; // vertical speed
}) tCrsfBaroAltitude;

#define CRSF_BARO_ALTITUDE_LEN  3 // 2


// CRSF_FRAME_ID_AIRSPEED  0x0A
CRSF_PACKED(
typedef struct
{
    uint16_t speed; // Airspeed in 0.1 * km/h (hectometers/h)       // EdgeTx -> "ASpd"
}) tCrsfAirspeed;

#define CRSF_AIRSPEED_LEN  2


// CRSF_FRAME_ID_TEMP  0x0D
CRSF_PACKED(
typedef struct
{
    uint8_t temp_source_id; // Identifies the source of the temperature data (e.g., 0 = FC including all ESCs, 1 = Ambient, etc.)
    int16_t temperature; // up to 20 temperature values in deci-degree (tenths of a degree) Celsius (e.g., 250 = 25.0 Celsius, -50 = -5.0 Celsius)
}) tCrsfTemp;

#define CRSF_TEMP_LEN  3


// CRSF_FRAME_ID_BAROMETER  0x11
CRSF_PACKED(
typedef struct
{
    int32_t pressure_pa; // Pascals
    int32_t baro_temp; // centidegrees
}) tCrsfBarometer;

#define CRSF_BAROMETER_LEN  8


//-- Command payload frames

CRSF_PACKED(
typedef struct
{
    uint8_t dest_adress;
    uint8_t src_adress;
    uint8_t cmd_id;
    uint8_t cmd;
    uint8_t model_id;
    uint8_t crc8b;
}) tCrsfCmdModelSelectId;

#define CRSF_COMMAND_MODEL_SELECT_ID_LEN  8


//-- Passthrough payload frames

CRSF_PACKED(
typedef struct
{
    uint8_t sub_type;
    uint16_t packet_type;
    uint32_t data;
}) tCrsfPassthroughSingle;

#define CRSF_PASSTHROUGH_SINGLE_LEN  7


CRSF_PACKED(
typedef struct
{
    uint8_t sub_type;
    uint8_t count;
    CRSF_PACKED(struct {
        uint16_t packet_type;
        uint32_t data;
    }) packet[9];
}) tCrsfPassthroughMulti;

#define CRSF_PASSTHROUGH_MULTI_COUNT_MAX  9


//-- MAVLink envelope frame

CRSF_PACKED(
typedef struct
{
    uint8_t total_chunks  : 4;  // zero-based last chunk index
    uint8_t current_chunk : 4;  // zero-based current chunk index
    uint8_t data_size;          // size of data (max 58)
    uint8_t data[58];           // data array (58 bytes max)
}) tCrsfMavlinkEnvelope;

#define CRSF_MAVLINK_ENVELOPE_LEN_MAX  60
#define CRSF_MAVLINK_ENVELOPE_DATA_LEN_MAX  58


//-- 0x81/0x82 envelope frame

typedef enum {
    CRSF_MBENVELOPE_PROTOCOL_UNKNOWN = 0,
    CRSF_MBENVELOPE_PROTOCOL_MAVLINK,
    CRSF_MBENVELOPE_PROTOCOL_MSP,
} CRSF_MBENVELOPE_PROTOCOL_ENUM;

CRSF_PACKED(
typedef struct
{
    uint8_t cmd;       // always 0x66
    uint8_t seq : 4;
    uint8_t protocol : 3;
    uint8_t first : 1; // may or may not be used if protocol is unknown, else must be set for first chunk
    uint8_t data_size; // size of data (max 57)
    uint8_t data[57];  // data array (57 bytes max)
}) tCrsfMbEnvelope;

#define CRSF_MB_ENVELOPE_CMD  0x66
#define CRSF_MB_ENVELOPE_LEN_MAX  60
#define CRSF_MB_ENVELOPE_DATA_LEN_MAX  57


#endif // CRSF_PROTOCOL_H
