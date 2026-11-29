//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
// OlliW @ www.olliw.eu
//*******************************************************
// Mavlink Interface TX Side
//*******************************************************
#ifndef MAVLINK_INTERFACE_TX_H
#define MAVLINK_INTERFACE_TX_H
#pragma once


#include "../Common/mavlink/fmav_extension.h"
#include "../Common/protocols/ardupilot_protocol.h"
#include "../Common/thirdparty/mavlinkx.h"
#include "../Common/libs/fifo.h"
#define FASTMAVLINK_ROUTER_LINKS_MAX  4
#define FASTMAVLINK_ROUTER_COMPONENTS_MAX  12
#define FASTMAVLINK_ROUTER_LINK_PROPERTY_DEFAULT  FASTMAVLINK_ROUTER_LINK_PROPERTY_FLAG_ALWAYS_SEND_HEARTBEAT
#include "../Common/mavlink/out/lib/fastmavlink_router.h"
#include "tasks.h"


extern volatile uint32_t millis32(void);
extern bool connected_and_rx_setup_available(void);
extern bool link_task_free(void);
extern tSetup Setup;
extern tGlobalConfig Config;
extern tSerialPorts Serials;
extern tTxCrsf crsf;
extern tStats stats;
extern tTxTasks tasks;


//#define RADIO_LINK_SYSTEM_ID      51 // SiK uses 51, 68
//#define RADIO_LINK_SYSTEM_ID      TX_RADIO_LINK_SYSTEM_ID // moved to common_conf.h
#define RADIO_LINK_SYSTEM_ID      (51 + Setup.Rx.MavlinkSystemID)

#define MAVLINK_BUF_SIZE          300 // needs to be larger than max MAVLink frame size = 286 bytes


// keeps info on the vehicle
// currently only used to send vehicle state in mBridge info
// we react only to heartbeats from ArduPilot (not yet PX4), so whenever sysid > 0 we can assume ArduPilot
class tTxVehicle
{
  public:
    void Init(void);
    void Do(void);

    uint8_t State(void);
    bool RequestParamBattCapacity(void);

    bool is_seen_and_msg_is_for_autopilot(fmav_message_t* const msg);
    void handle_heartbeat(fmav_message_t* const msg, fmav_heartbeat_t* const payload);
    void handle_extended_sys_state(fmav_extended_sys_state_t* const payload);
    void handle_param_value(fmav_message_t* const msg);

    uint8_t sysid; // 0 indicates autopilot not detected, indicates data is invalid
    uint8_t autopilot;
  private:
    uint8_t is_armed;
    uint8_t is_flying;

    // to request BATT_CAPACITY
    int8_t param_request_cnt; // <= 0 means off
    uint32_t param_request_tlast_ms;
    bool trigger_param_request;
};


class tTxMavlink
{
  public:
    void Init(tSerialBase* const _crsfbridge);
    void Do(void);
    uint8_t VehicleState(void);
    void FrameLost(void);

    void PutBuf(uint8_t* const buf, uint16_t len);
    bool Available(void);
    uint8_t Getc(void);
    void Flush(void);

  private:
    void send_msg_fifo_link_out(fmav_message_t* const msg);
    void handle_msg_serial_out(fmav_message_t* const msg);
    void send_msg_serial_out(void);

    void send_radio_status(void); // to serial_out
    void send_param_request_read(const char* const requested_param_id); // to link_out

    uint16_t task_pending_mask;
    uint32_t task_pending_delay_ms;

    tSerialBase* ser;
    tSerialBase* ser2;
    bool do_router(void) { return (ser2 != nullptr); }

    // fields for link in -> parser -> serial out
    fmav_status_t status_link_in; // status for link in parser
    uint8_t buf_link_in[MAVLINK_BUF_SIZE]; // buffer for link in parser
    fmav_status_t status_serial_out; // status for serial out (ser and ser2) messages
    tFifo<char,128> fifo_link_in; // should need to only hold one OTA payload
    void parse_link_in_serial_out(void);

    // fields for ser/ser2 in -> parser -> link out
    fmav_status_t status_ser_in; // status for ser in parser
    uint8_t buf_ser_in[MAVLINK_BUF_SIZE]; // buffer for ser in parser
    fmav_status_t status_ser2_in;
    uint8_t buf_ser2_in[MAVLINK_BUF_SIZE];
    tFifo<char,512> fifo_link_out; // needs to be at least 82 + 280
    void parse_serial_in_link_out(void);

    fmav_message_t msg_buf; // temporary working buffer, to not burden stack
    uint8_t _buf[MAVLINK_BUF_SIZE]; // temporary working buffer, to not burden stack

    // to inject RADIO_STATUS messages
    uint32_t radio_status_tlast_ms;

    // keep info on vehicle
    tTxVehicle vehicle;

    // MAVLink packet link quality
    bool msg_seq_initialized;
    uint8_t msg_seq_last;

    // MAVLink component handling
#ifdef USE_FEATURE_MAVLINK_COMPONENT
    void send_heartbeat(void);
    void send_autopilot_version(void);
    //void send_protocol_version(void); // not used
    void send_cmd_ack(uint16_t cmd, uint8_t res, uint8_t tsysid, uint8_t tcompid);
    void send_param_value(uint16_t param_idx);
    void component_init(void);
    void component_do(void);
    bool component_task(uint8_t* const task);
    void component_handle_msg(fmav_message_t* const msg);

    uint16_t inject_task;
    uint32_t heartbeat_tlast_ms;
    bool param_request_list;
    uint16_t param_send_param_idx;
    uint32_t param_send_tlast_ms;
#endif

    // for relay operation
    uint32_t main_radio_stats_tlast_ms;
    void send_main_radio_stats(void);
};


void tTxMavlink::Init(tSerialBase* const _crsfbridge)
{
    // if ChannelsSource = MBRIDGE:
    //   SerialPort = SERIAL or SERIAL2 => router with ser = mbridge & ser2 = serial/serial2
    //   SerialPort = MBRIDGE           => no router, only ser = mbridge (ser2 = null)
    // => ser2 != nullptr indicates that router is to be used
    //
    // 2\1      | SERIAL            | WBRIDGE/SERIAL2   | COM               | CRSF
    // ----------------------------------------------------------------------------------------
    // NONE     | ser = serial      | ser = serial2     | ser = com         | ser = crsfbridge
    //          | ser2 = null       | ser2 = null       | ser2 = null       | ser2 = null
    // ----------------------------------------------------------------------------------------
    // SERIAL   | should not        | ser = serial2     | should not        | ser = crsfbridge
    //          | happen            | ser2 = serial     | happen            | ser2 = serial
    // ----------------------------------------------------------------------------------------
    // WBRIDGE/ | ser = serial      | should not        | ser = com         | ser = crsfbridge
    // SERIAL2  | ser2 = serial2    | happen            | ser2 = serial2    | ser2 = serial2
    // ----------------------------------------------------------------------------------------
    // CRSF     | ser = serial      | ser = serial2     | ser = com         | should not
    //          | ser2 = crsfbridge | ser2 = crsfbridge | ser2 = crsfbridge | happen
    // ----------------------------------------------------------------------------------------
    switch (Setup.Tx[Config.ConfigId].SerialPort) {
    case TX_SERIAL_PORT_SERIAL:
    case TX_SERIAL_PORT_SERIAL2:
    case TX_SERIAL_PORT_WIRELESS_BRIDGE:
    case TX_SERIAL_PORT_COM:
        ser = Serials.serial; // already sorted out in serialports.Init()
//        ser2 = (Setup.Tx[Config.ConfigId].ChannelsSource == CHANNEL_SOURCE_MBRIDGE) ? _crsfbridge : nullptr;
        ser2 = nullptr;
        break;
    case TX_SERIAL_PORT_CRSF_BRIDGE:
        ser = _crsfbridge;
        ser2 = nullptr;
        break;
    default:
        while(1){} // must not happen
    }

    switch (Setup.Tx[Config.ConfigId].SerialPort2) {
    case TX_SERIAL_PORT2_SERIAL:
    case TX_SERIAL_PORT2_SERIAL2:
    case TX_SERIAL_PORT2_WIRELESS_BRIDGE:
        ser2 = Serials.serial2; // already sorted out in serialports.Init(), can be nullptr
        break;
    case TX_SERIAL_PORT2_CRSF_BRIDGE: // setup sanitize() must prevent that CRSF_BRIDGE is set for both ports
        ser2 = _crsfbridge;
        break;
    }

    if (!ser) while(1){} // must not happen
    if (ser == ser2) while(1){} // must not happen

    fmav_init();

    status_link_in = {};
    status_serial_out = {};
    fifo_link_in.Init();

    fmavX_init();
    fmavX_config_compression((Config.Mode == MODE_19HZ || Config.Mode == MODE_19HZ_7X) ? 1 : 0); // use compression only in 19 Hz mode

    status_ser_in = {};
    status_ser2_in = {};
    fifo_link_out.Init();

    fmav_router_init();

    radio_status_tlast_ms = millis32() + 1000;

    vehicle.Init();

    msg_seq_initialized = false;
    msg_seq_last = 0;

    task_pending_mask = 0;
    task_pending_delay_ms = 0; // 0 means delay is disabled

#ifdef USE_FEATURE_MAVLINK_COMPONENT
    component_init();
#endif

    main_radio_stats_tlast_ms = millis32() + 1050;
}


uint8_t tTxMavlink::VehicleState(void) // currently not used
{
    return vehicle.State();
}


void tTxMavlink::FrameLost(void)
{
    // reset parser link in -> serial out
    fmav_parse_reset(&status_link_in);
}


void tTxMavlink::Do(void)
{
    uint32_t tnow_ms = millis32();
    bool inject_radio_status = false;
    bool inject_main_radio_stats = false;

    if (!connected_and_rx_setup_available()) {
        //Init();
        radio_status_tlast_ms = tnow_ms;
        fifo_link_in.Flush();
        fifo_link_out.Flush();
        msg_seq_initialized = false;
    }

    if (!SERIAL_LINK_MODE_IS_MAVLINK(Setup.Rx.SerialLinkMode)) return; // not selected

    // parse link in -> serial out, do it before parse_serial_in_link_out()
    parse_link_in_serial_out();

    // parse ser in -> link out
    parse_serial_in_link_out();

    if (Setup.Tx[Config.ConfigId].SendRadioStatus) {
        if ((tnow_ms - radio_status_tlast_ms) >= 1000) {
            radio_status_tlast_ms = tnow_ms;
            inject_radio_status = true;
        }
    } else {
        radio_status_tlast_ms = tnow_ms;
    }

    vehicle.Do();

    if (crsf.IsRelayMain()) {
        if ((tnow_ms - main_radio_stats_tlast_ms) >= 100) {
            main_radio_stats_tlast_ms = tnow_ms;
            inject_main_radio_stats = true;
        }
    } else {
        main_radio_stats_tlast_ms = tnow_ms;
    }

    if (crsf.IsRelayMain() || crsf.IsRelaySecondary()) { // this is a inner tx module
        inject_radio_status = false;
        inject_main_radio_stats = false;
    }

    if (inject_radio_status) { // && serial.tx_is_empty()) {
        inject_radio_status = false;
        send_radio_status();
        return; // only one per loop
    }

    if (inject_main_radio_stats) { // check available size!?
        inject_main_radio_stats = false;
        send_main_radio_stats();
        return;
    }

    if (vehicle.RequestParamBattCapacity()) {
        send_param_request_read("BATT_CAPACITY"); // this goes to link_out, not serial_out
    }

#ifdef USE_FEATURE_MAVLINK_COMPONENT
    component_do(); // may send to serial_out, so should come last

    uint8_t task;
    if (component_task(&task)) {
        // if true, can be TX_TASK_RX_PARAM_SET, TASK_NONE, TX_TASK_PARAM_STORE
        // TASK_NONE then means to wait with processing of next task
        if (task != TASK_NONE) tasks.SetMavlinkTask(task);
        return;
    }
    task_pending_mask = 0; // should not be needed, but play it safe
#endif
}


void tTxMavlink::parse_serial_in_link_out(void)
{
fmav_result_t result;

if (!do_router()) {
    // without router, parse ser in -> link out
    if (fifo_link_out.HasSpace(290)) { // we have space for a full MAVLink message, so can safely parse
        while (ser->available()) {
            char c = ser->getc();
            if (fmav_parse_and_check_to_frame_buf(&result, buf_ser_in, &status_ser_in, c)) {
                if (result.res == FASTMAVLINK_PARSE_RESULT_OK) {
                    fmav_frame_buf_to_msg(&msg_buf, &result, buf_ser_in); // requires RESULT_OK
                    send_msg_fifo_link_out(&msg_buf);
#ifdef USE_FEATURE_MAVLINK_COMPONENT
                    component_handle_msg(&msg_buf);
#endif
                }
                break; // do only one message per loop
            }
        }
    }
} else {
    // with router, parse ser in, ser2 in -> link out
    if (fifo_link_out.HasSpace(290)) { // we have space for a full MAVLink message, so can safely parse
        // link 0 = fifo_link_out
        // link 1 = ser
        // link 2 = ser2

        static uint8_t scheduled_ser = 0;
        INCc(scheduled_ser, 2);
        if ((scheduled_ser == 0) && !ser->available()) scheduled_ser = 1; // take next if nothing to do
        if ((scheduled_ser == 1) && !ser2->available()) scheduled_ser = 0; // take next if nothing to do

        while ((scheduled_ser == 0) && ser->available()) {
            char c = ser->getc();
            if (fmav_parse_and_check_to_frame_buf(&result, buf_ser_in, &status_ser_in, c)) {
                fmav_router_handle_message(1, &result);
                if (fmav_router_send_to_link(1)) {} // DO NOT REFLECT, SO THIS MUST NEVER HAPPEN !!
                if (fmav_router_send_to_link(2)) {
                    ser2->putbuf(buf_ser_in, result.frame_len);
                }
                if (result.res == FASTMAVLINK_PARSE_RESULT_OK) {
                    fmav_frame_buf_to_msg(&msg_buf, &result, buf_ser_in); // requires RESULT_OK
                    if (fmav_router_send_to_link(0)) {
                        send_msg_fifo_link_out(&msg_buf);
                    }
#ifdef USE_FEATURE_MAVLINK_COMPONENT
                    component_handle_msg(&msg_buf);
#endif
                }
                break; // do only one message per loop
            }
        }

        while ((scheduled_ser == 1) && ser2->available()) {
            char c = ser2->getc();
            if (fmav_parse_and_check_to_frame_buf(&result, buf_ser2_in, &status_ser2_in, c)) {
                fmav_router_handle_message(2, &result);
                if (fmav_router_send_to_link(1)) {
                    ser->putbuf(buf_ser2_in, result.frame_len);
                }
                if (fmav_router_send_to_link(2)) {} // DO NOT REFLECT, SO THIS MUST NEVER HAPPEN !!
                if (result.res == FASTMAVLINK_PARSE_RESULT_OK) {
                    fmav_frame_buf_to_msg(&msg_buf, &result, buf_ser2_in); // requires RESULT_OK
                    if (fmav_router_send_to_link(0)) {
                        send_msg_fifo_link_out(&msg_buf);
                    }
#ifdef USE_FEATURE_MAVLINK_COMPONENT
                    component_handle_msg(&msg_buf);
#endif
                }
                break; // do only one message per loop
            }
        }

    }
} // end if(do_router())
}


void tTxMavlink::parse_link_in_serial_out(void)
{
fmav_result_t result;

    while (fifo_link_in.Available()) {
        char c = fifo_link_in.Get();

        // parse link in -> serial out
        if (Setup.Rx.SerialLinkMode == SERIAL_LINK_MODE_MAVLINK_X) {
            fmavX_parse_and_checkX_to_frame_buf(&result, buf_link_in, &status_link_in, c);
        } else {
            fmav_parse_and_check_to_frame_buf(&result, buf_link_in, &status_link_in, c);
        }
        if (result.res == FASTMAVLINK_PARSE_RESULT_OK) {

if (!do_router()) {
            // without router
            ser->putbuf(buf_link_in, result.frame_len);
} else {
            // with router
            fmav_router_handle_message(0, &result);
            if (fmav_router_send_to_link(1)) {
                ser->putbuf(buf_link_in, result.frame_len);
            }
            if (fmav_router_send_to_link(2)) {
                ser2->putbuf(buf_link_in, result.frame_len);
            }
            if (fmav_router_send_to_link(0)) {} // DO NOT REFLECT, SO THIS MUST NEVER HAPPEN !!
} // end if(do_router())

            fmav_frame_buf_to_msg(&msg_buf, &result, buf_link_in); // requires RESULT_OK

            // allow CRSF to capture it
            crsf.TelemetryHandleMavlinkMsg(&msg_buf);

            // we also want to capture it to extract some info
            handle_msg_serial_out(&msg_buf);

#ifdef DEBUG_ENABLEDx
// test if _buf = buf_link_in
uint16_t len = fmav_msg_to_frame_buf(_buf, &msg_buf); // _buf should be equal buf_link_in !?!
if (len != result.frame_len) while(1){}
for (uint16_t i = 0; i < len; i++) if (_buf[i] != buf_link_in[i]) while(1){}
#endif

            // Note: makes logically sense
            // for some time it seemed important to not jump out early here, but appears to give issues with WLE however
            // so return was re-enabled again
            // https://github.com/olliw42/mLRS/issues/283
            return; // do only one message per loop
        } // if (result.res == FASTMAVLINK_PARSE_RESULT_OK)

    } // while (fifo_link_in.Available())
}


void tTxMavlink::send_msg_fifo_link_out(fmav_message_t* const msg)
{
    uint16_t len;
    if (Setup.Rx.SerialLinkMode == SERIAL_LINK_MODE_MAVLINK_X) {
        len = fmavX_msg_to_frame_bufX(_buf, msg);
    } else {
        len = fmav_msg_to_frame_buf(_buf, msg);
    }

    fifo_link_out.PutBuf(_buf, len);
}


void tTxMavlink::send_msg_serial_out(void)
{
    // TODO: this could be be done more efficiently by not going via msg_serial_out
    // but by generating directly into _buf

    uint16_t len = fmav_msg_to_frame_buf(_buf, &msg_buf);

    // always has ids RADIO_LINK_SYSTEM_ID, MAV_COMP_ID_TELEMETRY_RADIO, so go out to both serials
    ser->putbuf(_buf, len);
    if (ser2) ser2->putbuf(_buf, len);
}


void tTxMavlink::PutBuf(uint8_t* const buf, uint16_t len)
{
    fifo_link_in.PutBuf(buf, len);
}


bool tTxMavlink::Available(void)
{
    return fifo_link_out.Available();
}


uint8_t tTxMavlink::Getc(void)
{
    return fifo_link_out.Get();
}


void tTxMavlink::Flush(void)
{
    fifo_link_out.Flush();
    ser->flush();
    if (ser2) ser2->flush();
}


//-------------------------------------------------------
// Handle Messages
//-------------------------------------------------------

void tTxMavlink::handle_msg_serial_out(fmav_message_t* const msg)
{
    if ((msg->sysid == RADIO_LINK_SYSTEM_ID) &&
        (msg->compid == MAV_COMP_ID_TELEMETRY_RADIO) &&
        (msg->msgid == FASTMAVLINK_MSG_ID_MLRS_MAIN_RADIO_STATS)) {
        crsf.HandleMainRadioStatsMavlinkMsg(msg);
        return;
    }

    if ((msg->msgid == FASTMAVLINK_MSG_ID_HEARTBEAT) && (msg->compid == MAV_COMP_ID_AUTOPILOT1)) {
        fmav_heartbeat_t payload;
        fmav_msg_heartbeat_decode(&payload, msg);
        if (payload.autopilot != MAV_AUTOPILOT_INVALID) {
            // this is an autopilot
            vehicle.handle_heartbeat(msg, &payload);
        }
    }

    // continue only if vehicle has been seen and if msg is for autopilot
    if (!vehicle.is_seen_and_msg_is_for_autopilot(msg)) return;

    switch (msg->msgid) {
    case FASTMAVLINK_MSG_ID_EXTENDED_SYS_STATE: {
        fmav_extended_sys_state_t payload;
        fmav_msg_extended_sys_state_decode(&payload, msg);
        vehicle.handle_extended_sys_state(&payload);
        }break;
    case FASTMAVLINK_MSG_ID_PARAM_VALUE: {
        // this is special, handling is by vehicle class, but needs to be related to passthrough class
        vehicle.handle_param_value(msg);
        }break;
    }

    // calculate MAVLink packet link quality from seq field, for stream from autopilot only
    if (msg_seq_initialized) {
        uint8_t expected_seq = msg_seq_last + 1;
        stats.doMavlinkCnt(msg->seq == expected_seq);
    }
    msg_seq_initialized = true;
    msg_seq_last = msg->seq;
}


//-------------------------------------------------------
// Generate Messages
//-------------------------------------------------------

void tTxMavlink::send_radio_status(void)
{
uint8_t rssi, remrssi, txbuf, noise;

    rssi = rssi_i8_to_ap(stats.GetLastRssi());
    remrssi = rssi_i8_to_ap(stats.received_rssi);

    // we don't have a reasonable noise measurement, but can use this field to report on the snr
    // the snr can be positive and negative however, so we artificially set snr = 10 to zero
    int16_t snr = -stats.GetLastSnr() + 10;
    noise = (snr < 0) ? 0 : (snr > 127) ? 127 : snr;

    // we do nothing, I'm not aware that any GCS respect this, and if so, it needs detailed investigation
    txbuf = 100;

    fmav_msg_radio_status_pack(
        &msg_buf,
        RADIO_LINK_SYSTEM_ID, // sysid, SiK uses 51, 68
        MAV_COMP_ID_TELEMETRY_RADIO + (crsf.IsRelaySecondary() ? 1 : 0),
        rssi, remrssi, txbuf, noise, UINT8_MAX, 0, 0,
        //uint8_t rssi, uint8_t remrssi, uint8_t txbuf, uint8_t noise, uint8_t remnoise, uint16_t rxerrors, uint16_t fixed,
        &status_serial_out);

    send_msg_serial_out();
}


// ensure it's called only if vehicle.sysid is known
void tTxMavlink::send_param_request_read(const char* const requested_param_id)
{
char param_id[16+1];

    strbufstrcpy(param_id, requested_param_id, 16);

    // goes to link out send_msg_serial_out();

    fmav_msg_param_request_read_pack(
        &msg_buf,
        RADIO_LINK_SYSTEM_ID, MAV_COMP_ID_TELEMETRY_RADIO, // sysid, compid, SiK uses 51, 68
        vehicle.sysid, MAV_COMP_ID_AUTOPILOT1,
        param_id,
        -1,
        //uint8_t target_system, uint8_t target_component, const char* param_id, int16_t param_index,
        &status_serial_out);

    send_msg_fifo_link_out(&msg_buf); // goes to link out
}

// for relay operation

void tTxMavlink::send_main_radio_stats(void)
{
    fmav_msg_mlrs_main_radio_stats_pack(
        &msg_buf,
        RADIO_LINK_SYSTEM_ID,
        MAV_COMP_ID_TELEMETRY_RADIO,

        crsf_cvt_rssi_tx(stats.received_rssi),
        stats.received_LQ_rc,
        stats.received_antenna,
        crsf_cvt_mode(Config.Mode),
        crsf_cvt_power(sx.RfPower_dbm()),
        crsf_cvt_rssi_tx(stats.GetLastRssi()),
        stats.GetLQ_serial(),
        stats.GetLastSnr(),

        crsf_cvt_rssi_percent(stats.GetLastRssi(), sx.ReceiveSensitivity_dbm()),
        crsf_cvt_fps(Config.Mode),

        crsf_cvt_rssi_percent(stats.received_rssi, sx.ReceiveSensitivity_dbm()),
        sx.RfPower_dbm(),

        //uint8_t uplink_rssi1, uint8_t uplink_LQ, uint8_t active_antenna, uint8_t mode,
        //uint8_t uplink_transmit_power2, uint8_t downlink_rssi, uint8_t downlink_LQ, int8_t downlink_snr,
        //uint8_t uplink_rssi_percent, uint8_t uplink_fps,
        //uint8_t downlink_rssi_percent, uint8_t uplink_transmit_power,
        &status_serial_out);

    send_msg_serial_out();
}


//-------------------------------------------------------
// Component/Parameter Handling
//-------------------------------------------------------
// MissionPlanner inconveniences
// - connection possible only with autopilot present
// - one needs to call RefreshParams explicitly
// - it doesn't disconnect/connect component upon loss of heartbeat and re-appearance of heartbeat
// - doesn't update list if PARAM_VALUE are send voluntarily
// MissionPlanner goodies
// - sends MAV_CMD_PREFLIGHT_STORAGE ca 10 seconds after WriteParams
#ifdef USE_FEATURE_MAVLINK_COMPONENT

// my mcselec usb vid/pids
#define MAVLINK_VID               0x16D0
#define MAVLINK_PID               0x0FCB


typedef enum {
    INJECT_TASK_NONE                = 0,
    INJECT_TASK_HEARTBEAT           = 0x0001,
    INJECT_TASK_AUTOPILOT_VERSION   = 0x0002,
    INJECT_TASK_PROTOCOL_VERSION    = 0x0004,
    INJECT_TASK_PARAM_VALUE         = 0x0010,
} INJECT_TASK;


// the parameter list needs to be mangled
uint8_t pstore_u8 = 0;
uint32_t bindphrase_u32;

#define PARAM_LIST_TYPE_LIST  MAV_PARAM_TYPE_UINT8
#define PARAM_LIST_TYPE_INT8  MAV_PARAM_TYPE_INT8

// we don't put it in flash but ram, since some pointers need to be modified on init
fmav_param_entry_t fmav_param_list[] = {
    { (uint8_t*)&(pstore_u8), MAV_PARAM_TYPE_UINT8, "PSTORE" },
    { (uint8_t*)&(Setup._ConfigId), MAV_PARAM_TYPE_UINT8, "CONFIG ID" }, // we don't use config_id class here
    { (uint32_t*)&(bindphrase_u32), MAV_PARAM_TYPE_UINT32, "BIND_PHRASE_U32" },
    #define X(p,t, n,mn, d,mi,ma,u, s, amp) { \
            .ptr = (t*)&(p), \
            .type = PARAM_LIST_TYPE_##t, \
            .name = mn },
    SETUP_PARAMETER_LIST_COMMON_FURTHER \
    SETUP_PARAMETER_LIST_TX \
    SETUP_PARAMETER_LIST_RX
    #undef X
};

#define MAV_PARAM_PSTORE_IDX      0
#define MAV_PARAM_BINDPHRASE_IDX  2

#define FASTMAVLINK_PARAM_NUM     sizeof(fmav_param_list)/sizeof(fmav_param_entry_t)
STATIC_ASSERT(FASTMAVLINK_PARAM_NUM == SETUP_PARAMETER_NUM + MAV_PARAM_BINDPHRASE_IDX, "FASTMAVLINK_PARAM_NUM missmatch")
#include "../Common/mavlink/out/lib/fastmavlink_parameters.h"


void tTxMavlink::send_heartbeat(void)
{
    fmav_msg_heartbeat_pack(
        &msg_buf,
        RADIO_LINK_SYSTEM_ID, MAV_COMP_ID_TELEMETRY_RADIO, // sysid, compid, SiK uses 51, 68
        MAV_TYPE_GENERIC, // type ???
        MAV_AUTOPILOT_INVALID,
        MAV_MODE_FLAG_SAFETY_ARMED,
        0,
        MAV_STATE_ACTIVE,
        //uint8_t type, uint8_t autopilot, uint8_t base_mode, uint32_t custom_mode, uint8_t system_status,
        &status_serial_out);

    send_msg_serial_out();
}


void tTxMavlink::send_autopilot_version(void)
{
uint8_t dummy[18+2] = {};

    fmav_msg_autopilot_version_pack(
        &msg_buf,
        RADIO_LINK_SYSTEM_ID, MAV_COMP_ID_TELEMETRY_RADIO, // sysid, compid, SiK uses 51, 68
        MAV_PROTOCOL_CAPABILITY_MAVLINK2 | MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_BYTEWISE | MAV_PROTOCOL_CAPABILITY_COMMAND_INT,
        VERSION, 0, 0, 0,
        dummy, dummy, dummy,
        MAVLINK_VID, MAVLINK_PID, 0, dummy, // TODO: set a uid
        //uint64_t capabilities,
        //uint32_t flight_sw_version, uint32_t middleware_sw_version, uint32_t os_sw_version, uint32_t board_version,
        //const uint8_t* flight_custom_version, const uint8_t* middleware_custom_version, const uint8_t* os_custom_version,
        //uint16_t vendor_id, uint16_t product_id, uint64_t uid, const uint8_t* uid2,
        &status_serial_out);

    send_msg_serial_out();
}


void tTxMavlink::send_cmd_ack(uint16_t cmd, uint8_t res, uint8_t tsysid, uint8_t tcompid)
{
    fmav_msg_command_ack_pack(
        &msg_buf,
        RADIO_LINK_SYSTEM_ID, MAV_COMP_ID_TELEMETRY_RADIO, // sysid, compid, SiK uses 51, 68
        cmd, res, 0, 0,
        tsysid, tcompid,
        //uint16_t command, uint8_t result, uint8_t progress, int32_t result_param2,
        //uint8_t target_system, uint8_t target_component,
        &status_serial_out);

    send_msg_serial_out();
}


void tTxMavlink::send_param_value(uint16_t param_idx)
{
    // if BIND_PHRASE_U32, then do special handling, get bind_phrase_u32 from bind_phrase
    if (param_idx == MAV_PARAM_BINDPHRASE_IDX) {
        bindphrase_u32 = u32_from_bindphrase(Setup.Common[Config.ConfigId].BindPhrase);
    }

    fmav_param_value_t payload;
    if (!fmav_param_get_param_value(&payload, param_idx)) return; // fill fmav_param_value_t structure from list

    fmav_msg_param_value_encode(
        &msg_buf,
        RADIO_LINK_SYSTEM_ID, MAV_COMP_ID_TELEMETRY_RADIO, // sysid, compid, SiK uses 51, 68
        &payload,
        &status_serial_out);

    send_msg_serial_out();
}


void tTxMavlink::component_handle_msg(fmav_message_t* const msg)
{
    if (Setup.Tx[Config.ConfigId].MavlinkComponent != TX_MAVLINK_COMPONENT_ENABLED) return;

    if (!fmav_msg_is_for_me(RADIO_LINK_SYSTEM_ID, MAV_COMP_ID_TELEMETRY_RADIO, msg)) return; // not for us

    switch (msg->msgid) {
        case FASTMAVLINK_MSG_ID_PARAM_REQUEST_READ: {
            fmav_param_request_read_t payload;
            fmav_msg_param_request_read_decode(&payload, msg);
            uint16_t param_idx;
            if (fmav_param_do_param_request_read(&param_idx, &payload)) { // search list for param idx
                param_send_param_idx = param_idx;
                inject_task |= INJECT_TASK_PARAM_VALUE;
            }
            break;}

        case FASTMAVLINK_MSG_ID_PARAM_REQUEST_LIST: {
            param_request_list = true;
            param_send_param_idx = 0;
            param_send_tlast_ms = millis32() - 100;
            break;}

        case FASTMAVLINK_MSG_ID_PARAM_SET: {
            if (msg->target_sysid != RADIO_LINK_SYSTEM_ID ||
                msg->target_compid != MAV_COMP_ID_TELEMETRY_RADIO) break; // only accept if targeted at us

            fmav_param_set_t payload;
            fmav_msg_param_set_decode(&payload, msg);
            uint16_t param_idx;
            if (fmav_param_do_param_set(&param_idx, &payload)) { // search list for param idx
                fmav_param_set_value(param_idx, payload.param_value); // set value
                // sanitize settings
                setup_sanitize_config(Config.ConfigId);
                // don't allow setting TX_MAV_PARAMS
                Setup.Tx[Config.ConfigId].MavlinkComponent = TX_MAVLINK_COMPONENT_ENABLED;
                // don't allow disabling setting RX_SER_LNK_MODE
                if (Setup.Rx.SerialLinkMode == SERIAL_LINK_MODE_TRANSPARENT) {
                    Setup.Rx.SerialLinkMode = SERIAL_LINK_MODE_MAVLINK;
                }
                // if BIND_PHRASE_U32 do special handling
                if (param_idx == MAV_PARAM_BINDPHRASE_IDX) {
                    bindphrase_from_u32(Setup.Common[Config.ConfigId].BindPhrase, bindphrase_u32);
                }
                // if PSTORE invoke paramstore
                if (param_idx == MAV_PARAM_PSTORE_IDX && pstore_u8) {
                    pstore_u8 = 0;
                    task_pending_mask = (1 << TASK_RX_PARAM_SET) | (1 << TASK_PARAM_STORE);
                    task_pending_delay_ms = millis32();
                    if (task_pending_delay_ms == 0) task_pending_delay_ms = -1; // 0 indicates disabled
                }
                // send a PARAM_VALUE response
                param_send_param_idx = param_idx;
                inject_task |= INJECT_TASK_PARAM_VALUE;
            }
            break;}

        case FASTMAVLINK_MSG_ID_COMMAND_INT:
        case FASTMAVLINK_MSG_ID_COMMAND_LONG: {
            if (msg->target_sysid != RADIO_LINK_SYSTEM_ID ||
                msg->target_compid != MAV_COMP_ID_TELEMETRY_RADIO) break; // only accept if targeted at us

            uint16_t command;
            uint32_t param1;
            if (msg->msgid == FASTMAVLINK_MSG_ID_COMMAND_LONG) {
                command = fmav_msg_command_long_get_field_command(msg);
                param1 = (uint32_t)fmav_msg_command_long_get_field_param1(msg);
            } else {
                command = fmav_msg_command_int_get_field_command(msg);
                param1 = (uint32_t)fmav_msg_command_int_get_field_param1(msg);
            }

            uint8_t res = MAV_RESULT_DENIED;

            switch (command) {
                case MAV_CMD_REQUEST_MESSAGE: // #512
                    switch (param1) { // param1: MAVLink message id of requested message
                        case FASTMAVLINK_MSG_ID_AUTOPILOT_VERSION: // #148
                            inject_task |= INJECT_TASK_AUTOPILOT_VERSION;
                            res = MAV_RESULT_ACCEPTED;
                            break;
                        case FASTMAVLINK_MSG_ID_PROTOCOL_VERSION: // #300
                            inject_task |= INJECT_TASK_PROTOCOL_VERSION;
                            res = MAV_RESULT_ACCEPTED;
                            break;
                    }
                    // we ignore param7 (target address for requested message, if message has target address fields, 0,1,2)
                    break;
                case MAV_CMD_REQUEST_PROTOCOL_VERSION: // #519, replaced by MAV_CMD_REQUEST_MESSAGE
                    // we ignore param1 (should test for 0,1, and ignore else)
                    inject_task |= INJECT_TASK_PROTOCOL_VERSION;
                    res = MAV_RESULT_ACCEPTED;
                    break;
                case MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES: // #520, replaced by MAV_CMD_REQUEST_MESSAGE
                    // we ignore param1 (should test for 0,1, and ignore else)
                    inject_task |= INJECT_TASK_AUTOPILOT_VERSION;
                    res = MAV_RESULT_ACCEPTED;
                    break;
            } //end of switch (command)

            // that's a small message, so let's hope buf has enough space
            send_cmd_ack(command, res, msg->sysid, msg->compid);
            break;}

      } // end of switch (msg->msgid)
}


void tTxMavlink::component_do(void)
{
    if (Setup.Tx[Config.ConfigId].MavlinkComponent != TX_MAVLINK_COMPONENT_ENABLED) return;

    uint32_t tnow_ms = millis32();

    // heartbeat

    if ((tnow_ms - heartbeat_tlast_ms) >= 1000) {
        heartbeat_tlast_ms = tnow_ms;
        inject_task |= INJECT_TASK_HEARTBEAT;
    }

    // param handling

    if (param_request_list) {
        if ((tnow_ms - param_send_tlast_ms) >= 50) { // send next param in 50 ms
            param_send_tlast_ms = tnow_ms;
            inject_task |= INJECT_TASK_PARAM_VALUE;
        }
    }

    // send pending messages

    if (inject_task & INJECT_TASK_PARAM_VALUE) {
        inject_task &=~ INJECT_TASK_PARAM_VALUE;
        send_param_value(param_send_param_idx);
        param_send_param_idx++;
        if (param_send_param_idx >= FASTMAVLINK_PARAM_NUM) param_request_list = false;
        return; // only one per loop
    }

    if (inject_task & INJECT_TASK_AUTOPILOT_VERSION) {
        inject_task &=~ INJECT_TASK_AUTOPILOT_VERSION;
        send_autopilot_version();
        return; // only one per loop
    }

    if (inject_task & INJECT_TASK_PROTOCOL_VERSION) {
        inject_task &=~ INJECT_TASK_PROTOCOL_VERSION;
        // note: message PROTOCOL_VERSION (#300) is deprecated and replaced by nothing
        send_autopilot_version();
        return; // only one per loop
    }

    if (inject_task & INJECT_TASK_HEARTBEAT) { // check available size!?
        inject_task &=~ INJECT_TASK_HEARTBEAT;
        send_heartbeat();
        return; // only one per loop
    }
}


bool tTxMavlink::component_task(uint8_t* const task)
{
    if (Setup.Tx[Config.ConfigId].MavlinkComponent != TX_MAVLINK_COMPONENT_ENABLED) {
        *task = TASK_NONE;
        return false;
    }

    if (task_pending_mask & (1 << TASK_RX_PARAM_SET)) {
        task_pending_mask &=~ (1 << TASK_RX_PARAM_SET);
        *task = TASK_RX_PARAM_SET;
        return true;
    }

    if (task_pending_mask & (1 << TASK_PARAM_STORE)) {
        // we need to wait for the previous link task to finish
        // link task is not free in connection stage, so skip if not in connection stage
        if (connected_and_rx_setup_available() && !link_task_free()) {
            *task = TASK_NONE;
            return true;
        }
        // delay by 50 ms, so a response message is send
        if (task_pending_delay_ms) {
            if ((millis32() - task_pending_delay_ms) < 50) {
                *task = TASK_NONE;
                return true;
            }
            task_pending_delay_ms = 0;
        }
        task_pending_mask &=~ (1 << TASK_PARAM_STORE);
        *task = TASK_PARAM_STORE;
        return true;
    }

    *task = TASK_NONE;
    return false;
}


void tTxMavlink::component_init(void)
{
    heartbeat_tlast_ms = millis32();

    param_request_list = false;
    param_send_param_idx = 0;
    param_send_tlast_ms = 0;

    inject_task = INJECT_TASK_NONE;

    pstore_u8 = 0;
    bindphrase_u32 = u32_from_bindphrase(Setup.Common[Config.ConfigId].BindPhrase);
    // set pointers, taking into account ConfigId
    // idx points into SetupParameter[], not fmav_param_list
    // all extra parameters need to come before bind phrase
    for (uint8_t idx = MAV_PARAM_BINDPHRASE_IDX; idx < SETUP_PARAMETER_NUM; idx++) {
        fmav_param_list[MAV_PARAM_BINDPHRASE_IDX + idx].ptr = SetupParameterPtr(idx);
    }
}

#endif // USE_FEATURE_MAVLINK_COMPONENT


//-------------------------------------------------------
// Vehicle class implementation
//-------------------------------------------------------

void tTxVehicle::Init(void)
{
    sysid = 0;
    autopilot = MAV_AUTOPILOT_INVALID;
    is_armed = UINT8_MAX;
    is_flying = UINT8_MAX;

    param_request_cnt = 10; // <= 0 means off
    param_request_tlast_ms = 0;
    trigger_param_request = false;
}


uint8_t tTxVehicle::State(void) // currently not used
{
    if (is_armed == UINT8_MAX) return UINT8_MAX;
    if (is_armed == 1 && is_flying == 1) return 2;
    return is_armed;
}


void tTxVehicle::Do(void)
{
    uint32_t tnow_ms = millis32(); // we need to get fresh time, since a HEARTBEAT might be received in the main Do loop

    // we want to start requests only on first connection
    // this is achieved by checking for sysid, which is valid only if the autopilot was seen
    // request are stopped when a response is obtained
    // TODO: should we add a counter to limit number of tries?

    if (!sysid) {
        param_request_tlast_ms = tnow_ms + 1563; // first request in ca 1.5 sec after receive of first heartbeat
    }

    if (!sysid) return; // from here on assume we have seen the vehicle's heartbeat

    // we want to request for PARAM BATT_CAPACITY when
    // sysid > 0 (which means we see a fc) and
    // param_request_cnt > 0 (which means we don't have gotten that value yet)

    if (autopilot != MAV_AUTOPILOT_ARDUPILOTMEGA) return; // BATT_CAPACITY is specific to ArduPilot

    if (param_request_cnt > 0) {
        if ((tnow_ms - param_request_tlast_ms) > 1563) {
            param_request_tlast_ms = tnow_ms;
            param_request_cnt--;
            trigger_param_request = true;
        }
    }
}


// called by tTxMavlink.Do()
bool tTxVehicle::RequestParamBattCapacity(void)
{
    if (trigger_param_request) {
        trigger_param_request = false;
//dbg.puts("\nsend param request");
        return true;
    }
    return false;
}


void tTxVehicle::handle_heartbeat(fmav_message_t* const msg, fmav_heartbeat_t* const payload)
{
    if (payload->autopilot == MAV_AUTOPILOT_ARDUPILOTMEGA || payload->autopilot == MAV_AUTOPILOT_PX4) {
        sysid = msg->sysid;
        autopilot = payload->autopilot;
        is_armed = (payload->base_mode & MAV_MODE_FLAG_SAFETY_ARMED) ? 1 : 0;
    }
}


bool tTxVehicle::is_seen_and_msg_is_for_autopilot(fmav_message_t* const msg)
{
    if (!sysid) return false;
    if (msg->sysid != sysid || msg->compid != MAV_COMP_ID_AUTOPILOT1) return false;
    return true;
}


// only called if is_seen_and_msg_is_for_autopilot() returns true
void tTxVehicle::handle_param_value(fmav_message_t* const msg)
{
    if (param_request_cnt < 0) return; // we do have it already, so let's save time and not process again

    fmav_param_value_t payload;
    fmav_msg_param_value_decode(&payload, msg);

    // note: ArduPilot converts from/to float
    // we should detect AUTOPILOT_VERSION.capabilities,
    // but for AP we know it's MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_C_CAST

    // note: 'BATT_CAPACITY' is shorter than 16 chars, so we don't need to worry using str
    if (!strcmp(payload.param_id, "BATT_CAPACITY")) {
        uint32_t batt_capacity = payload.param_value;

        // allow the user to set BATT_CAPACITY to 0 to disable sending it to yaapu
        if (batt_capacity > 0) {
            // communicate to the passthrough class
            crsf.PassthroughSetBattery0Capacity(batt_capacity);
        }

        param_request_cnt = -1; // <= 0 means off
//dbg.puts("\nparam batt cap received");
    }
}


// only called if is_seen_and_msg_is_for_autopilot() returns true
void tTxVehicle::handle_extended_sys_state(fmav_extended_sys_state_t* const payload)
{
    is_flying = (payload->landed_state == MAV_LANDED_STATE_IN_AIR) ? 1 : 0;
}


#endif // MAVLINK_INTERFACE_TX_H

/*
mlrs-tx: calls only sx_serial
  prepare_transmit_frame() -> sx_serial.available(), sx_serial.getc(), sx_serial.flush()
  process_received_frame() -> sx_serial.putbuf()

sx_serial:

               TxSerialPort
  serial     o --\ :                  RxLinkMode
  serial2    o ---\:                      :
  wbridge    o --- o <=====> transp. o --\:
  com        o ---/          msp     o -- o  sx_serial  ---> sx_serial.available() ---> transmit ~~~>
  crsfbridge o --/           mavlink o --/                   sx_serial.putc()
                                                        <--- sx_serial.getc()      <--- receive <~~~

mavlink (without router):

               TxSerialPort
  serial     o --\ :
  serial2    o ---\:
  wbridge    o --- o <====> o mavlink  ---> fifo_link_out ---> available(), getc() ---> sx_serial
  com        o ---/                    <--- fifo_link_in  <--- getc()              <---
  crsfbridge o --/

  Do:
    ser->available()  --->  parse&check  --->  msg_to_buf(X)
    ser->getc()             buf_serial_in      fifo_link_out.PutBuf()
                            status_serial_in

  read serialport, send fifo_link_in:
    available():  fifo_link_out.Available()
    getc()        fifo_link_out.Get()

  read link, send serialport:
    putc():       parse&check(X)  --->  but_to_msg(), msgtobuf(), ser->putbuf()
                  buf_link_in
                  status_link_in
*/
