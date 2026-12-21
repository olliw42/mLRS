//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
// OlliW @ www.olliw.eu
//*******************************************************
// mLRS TX
//*******************************************************


#define DBG_MAIN(x)
#define DBG_MAIN_SLIM(x)
#define WDG_ENABLED
#define DEBUG_ENABLED
#define FAIL_ENABLED


// we set the priorities here to have an overview, SysTick is at 15, I2C is at 15, USB is at 0
#define UART_IRQ_PRIORITY           10 // jrpin5 bridge, this needs to be high, when lower than DIO1, the module could stop sending via the bridge
#define UARTB_IRQ_PRIORITY          11 // serial
#define UARTC_IRQ_PRIORITY          11 // com
#define UARTD_IRQ_PRIORITY          15 // serial2/ESP/BT
#define UARTF_IRQ_PRIORITY          15 // debug
#define SX_DIO_EXTI_IRQ_PRIORITY    13
#define SX2_DIO_EXTI_IRQ_PRIORITY   13 // on single spi diversity systems must be equal to DIO priority
#define SWUART_TIM_IRQ_PRIORITY      9 // debug on swuart
#define BUZZER_TIM_IRQ_PRIORITY     14

#include "../Common/common_conf.h"
#include "../Common/common_types.h" // includes setup_types.h
#include "../Common/sx-drivers/sx12xx.h"

#if defined ESP8266 || defined ESP32

#include "../Common/hal/esp-glue.h"
#include "../modules/stm32ll-lib/src/stdstm32.h"
#include "../modules/esp-lib/esp-peripherals.h"
#include "../modules/esp-lib/esp-mcu.h"
//xx #include "../modules/esp-lib/esp-adc.h"
#include "../modules/esp-lib/esp-stack.h"
#include "../modules/esp-lib/esp-trng.h"
#include "../Common/hal/hal.h"
#include "../modules/esp-lib/esp-delay.h" // these are dependent on hal
#include "../modules/esp-lib/esp-eeprom.h"
#include "../modules/esp-lib/esp-spi.h"
#ifdef USE_SERIAL
#include "../modules/esp-lib/esp-uartb.h"
#endif
#if defined USE_COM && !defined DEVICE_HAS_COM_ON_USB
#include "../modules/esp-lib/esp-uartc.h"
#endif
#ifdef USE_SERIAL2 // is set when either HAS_SERIAL2 or USE_WIRELESS_BRIDGE
#include "../modules/esp-lib/esp-uartd.h"
#endif
#ifdef USE_DEBUG
#ifdef DEVICE_HAS_DEBUG_SWUART
#include "../modules/esp-lib/esp-uart-sw.h"
#else
#include "../modules/esp-lib/esp-uartf.h"
#endif
#endif
#ifdef USE_I2C
#include "../modules/esp-lib/esp-i2c.h"
#endif
#include "../Common/hal/esp-timer.h"

#elif defined MLRS_LINUX

#include "../Common/hal/linux/linux-glue.h"
#include "../modules/stm32ll-lib/src/stdstm32.h"
#include "../Common/hal/linux/linux-stack.h"
#include "../Common/hal/linux/linux-trng.h"
#include "../Common/hal/linux/linux-gpio.h"
#include "../Common/hal/hal.h"
#include "../Common/hal/linux/linux-mcu.h"
#include "../Common/hal/linux/linux-delay.h"
#include "../Common/hal/linux/linux-eeprom.h"
#include "../Common/hal/linux/linux-spi.h"
#include "../Common/hal/linux/linux-uart.h"
#include "../Common/hal/linux/linux-timer.h"
#include "../Common/hal/linux/linux-main.h"

#else

#include "../Common/hal/glue.h"
#include "../modules/stm32ll-lib/src/stdstm32.h"
#include "../modules/stm32ll-lib/src/stdstm32-peripherals.h"
#include "../modules/stm32ll-lib/src/stdstm32-mcu.h"
#include "../modules/stm32ll-lib/src/stdstm32-adc.h"
#include "../modules/stm32ll-lib/src/stdstm32-stack.h"
#include "../Common/thirdparty/stdstm32-exti.h"
#include "../Common/thirdparty/stdstm32-trng.h"
#ifdef STM32WL
#include "../modules/stm32ll-lib/src/stdstm32-subghz.h"
#endif
#include "../Common/hal/hal.h"
#include "../Common/thirdparty/stdstm32-wdg.h"
#include "../modules/stm32ll-lib/src/stdstm32-delay.h" // these are dependent on hal
#include "../modules/stm32ll-lib/src/stdstm32-eeprom.h"
#include "../modules/stm32ll-lib/src/stdstm32-spi.h"
#ifdef USE_SX2
#include "../modules/stm32ll-lib/src/stdstm32-spib.h"
#endif
#ifdef USE_SERIAL
#include "../modules/stm32ll-lib/src/stdstm32-uartb.h"
#endif
#if defined USE_COM && !defined DEVICE_HAS_COM_ON_USB
#include "../modules/stm32ll-lib/src/stdstm32-uartc.h"
#endif
#ifdef USE_SERIAL2 // is set when either HAS_SERIAL2 or USE_WIRELESS_BRIDGE
#include "../modules/stm32ll-lib/src/stdstm32-uartd.h"
#endif
#ifdef USE_USB
#include "../modules/stm32-usb-device/stdstm32-usb-vcp.h"
#endif
#ifdef USE_DEBUG
#ifdef DEVICE_HAS_DEBUG_SWUART
#include "../modules/stm32ll-lib/src/stdstm32-uart-sw.h"
#else
#include "../modules/stm32ll-lib/src/stdstm32-uartf.h"
#endif
#endif
#ifdef USE_I2C
#include "../modules/stm32ll-lib/src/stdstm32-i2c.h"
#endif
#include "../Common/hal/timer.h"
#include "clock_tx.h"

#endif //#if defined ESP8266 || defined ESP32

#include "../Common/mavlink/fmav.h"
#include "../Common/setup.h"
#include "../Common/common.h"
#include "../Common/arq.h"
#include "../Common/channel_order.h"
//#include "../Common/time_stats.h" // un-comment if you want to use
//#include "../Common/test.h" // un-comment if you want to compile for board test

#include "tasks.h"
#include "config_id.h"
#include "info.h"
#include "cli.h"
#include "mbridge_interface.h" // this includes uart.h as it needs callbacks, declares tMBridge mbridge
#include "crsf_interface_tx.h" // this includes uart.h as it needs callbacks, declares tTxCrsf crsf
#include "in_interface.h" // this includes uarte.h, in.h, declares tIn in


tReceiveArq rarq;
tChannelOrder channelOrder(tChannelOrder::DIRECTION_TX_TO_MLRS);
tTxTasks tasks;
tConfigId config_id;
tTxInfo info;
tTxCli cli;
tMBridge mbridge;
tTxCrsf crsf;
tIn in;
tRfPower rfpower_rx;


//-------------------------------------------------------
// MAVLink & MSP
//-------------------------------------------------------

#include "mavlink_interface_tx.h"

tTxMavlink mavlink;

#include "msp_interface_tx.h"

tTxMsp msp;

#include "sx_serial_interface_tx.h"

tTxSxSerial sx_serial;


//-------------------------------------------------------
// Display
//-------------------------------------------------------
// doing one, draw or update, every cycle in 50 Hz mode works, but
// doing both every cycle does not work! why ???

#include "disp.h"

tTxDisp disp;


//-------------------------------------------------------
// Wifi Bridge
//-------------------------------------------------------

#include "esp-wifi-bridge.h"

tTxEspWifiBridge espbridge;

#include "hc04-bridge.h"

tTxHc04Bridge hc04bridge;


//-------------------------------------------------------
// While transmit/receive tasks
//-------------------------------------------------------

#include "../Common/while.h"


class tWhileTransmit : public tWhileBase
{
  public:
    uint32_t dtmax_us(void) override { return sx.TimeOverAir_us() - 1000; }
    void handle_once(void) override;
};

tWhileTransmit whileTransmit;


void tWhileTransmit::handle_once(void)
{
    cli.Do();

#ifdef USE_DISPLAY
    uint32_t tnow_ms = millis32();

    static uint32_t main_tlast_ms = 0;
    if (tnow_ms - main_tlast_ms >= 250) { // Update Main page at 4 Hz
        main_tlast_ms = tnow_ms;
        disp.UpdateMain();
    }

    if (bind.IsInBind()) disp.SetBind();

    // postpone to next cycle if just updated and it's a short time slot
    bool allow_draw = (dtmax_us() > 2000) || (main_tlast_ms != tnow_ms);

    static uint32_t draw_tlast_ms = 0;
    if (allow_draw && (tnow_ms - draw_tlast_ms >= 50)) { // effectively slows down (drawing takes time, ca 30 ms on G4, slower on other mcu)
        draw_tlast_ms = tnow_ms;
        disp.Draw();
    }
#endif
}


//-------------------------------------------------------
// Some helper
//-------------------------------------------------------

// simulates the Rx's power setting
int8_t rx_power_dBm(void)
{
    int8_t power = SetupMetaData.rx_actual_power_dbm;
    if (Setup.Rx.PowerSwitchChannel != POWER_SWITCH_CHANNEL_OFF && rfpower_rx.Get() < 8) {
        int16_t rx_power_mW = SetupMetaData.rx_power_list[rfpower_rx.Get()];
        if (rx_power_mW < INT16_MAX) power = cvt_power_mW_to_dBm(rx_power_mW);
    }
    return power;
}


void enter_system_bootloader(void)
{
    disp.DrawBoot();
    BootLoaderInit();
}


//-------------------------------------------------------
// Init
//-------------------------------------------------------

void init_once(void)
{
    usb_port.InitOnce();
}


void init_hw(void)
{
    // disable all interrupts, they may be enabled with restart
    __disable_irq();

    delay_init();
    systembootloader_init(); // after delay_init() since it may need delay
    timer_init();
    trng_init();

    leds_init();
    button_init();
    esp_init();
    fiveway_init();

    uartb_port.Init();
    uartc_port.Init();
    uartd_port.Init();

    buzzer.Init();
    fan.Init();
    dbg.Init();

    setup_init();

    esp_enable(Setup.Tx[Config.ConfigId].SerialPort, Setup.Tx[Config.ConfigId].SerialPort2);
    Serials.Init(Setup.Tx[Config.ConfigId].SerialPort, Config.SerialBaudrate, Setup.Tx[Config.ConfigId].SerialPort2, Config.SerialBaudrate2);
#ifdef DEVICE_HAS_ESP_WIFI_BRIDGE_W_PASSTHRU_VIA_JRPIN5
    Serials.jrpin5serial = &jrpin5serial; // TODO: at some point we should make it a proper class in common.h
#endif

    sx.Init(); // these take time
    sx2.Init();

    mbridge.Init(Config.UseCrsf); // these affect peripherals, hence do here
    crsf.Init(Config.UseCrsf, Config.UseCrsfBridge);
    in.Init(Config.UseIn);

    __enable_irq();
}


//-------------------------------------------------------
// SX12xx
//-------------------------------------------------------

volatile uint32_t irq_pending; // 0, 0x01, 0x02
volatile uint32_t irq_status;
volatile uint32_t irq2_status;

IRQHANDLER(
void SX_DIO_EXTI_IRQHandler(void)
{
    sx_dio_exti_isr_clearflag();
    irq_pending |= 0x01;
#ifdef STM32WL // this is nasty, WLE dio isr is level not edge triggered, so this must come here
    irq_status = sx.GetAndClearIrqStatus(SX_IRQ_ALL);
#endif
})
#ifdef USE_SX2
IRQHANDLER(
void SX2_DIO_EXTI_IRQHandler(void)
{
    sx2_dio_exti_isr_clearflag();
    irq_pending |= 0x02;
})
#endif

void sx_isr_handler(void)
{
    ATOMIC(
        uint32_t pending = irq_pending;
        irq_pending = 0;
    )

    if (pending & 0x01) {
#ifndef STM32WL
        irq_status = sx.GetAndClearIrqStatus(SX_IRQ_ALL);
#endif
        if (irq_status & SX_IRQ_RX_DONE) {
            if (bind.IsInBind()) {
                uint64_t bind_signature;
                sx.ReadBuffer(0, (uint8_t*)&bind_signature, 8);
                if (bind_signature != bind.RxSignature) irq_status = 0; // not binding frame, so ignore it
            } else {
                uint16_t sync_word;
                sx.ReadBuffer(0, (uint8_t*)&sync_word, 2); // rxStartBufferPointer is always 0, so no need for sx.GetRxBufferStatus()
                if (sync_word != Config.FrameSyncWord) irq_status = 0; // not for us, so ignore it
            }
        }
    }
#ifdef USE_SX2
    if (pending & 0x02) {
        irq2_status = sx2.GetAndClearIrqStatus(SX2_IRQ_ALL);
        if (irq2_status & SX2_IRQ_RX_DONE) {
            if (bind.IsInBind()) {
                uint64_t bind_signature;
                sx2.ReadBuffer(0, (uint8_t*)&bind_signature, 8);
                if (bind_signature != bind.RxSignature) irq2_status = 0;
            } else {
                uint16_t sync_word;
                sx2.ReadBuffer(0, (uint8_t*)&sync_word, 2);
                if (sync_word != Config.FrameSyncWord) irq2_status = 0;
            }
        }
    }
#endif
}


uint8_t link_rx1_status;
uint8_t link_rx2_status;


//-- Tx/Rx cmd frame handling

uint8_t link_task;
uint8_t transmit_frame_type;
uint16_t link_task_delay_ms;
bool doParamsStore;


void link_task_init(void)
{
    link_task = LINK_TASK_NONE;
    link_task_delay_ms = 0;
    transmit_frame_type = TRANSMIT_FRAME_TYPE_NORMAL;

    doParamsStore = false;
}


bool link_task_free(void)
{
    if (link_task != LINK_TASK_NONE) return false; // a task is running
    return true;
}


bool link_task_set(uint8_t task)
{
    if (link_task != LINK_TASK_NONE) return false; // a task is running

    link_task = task;
    transmit_frame_type = TRANSMIT_FRAME_TYPE_CMD;

    link_task_delay_ms = 0;

    // set a timeout if relevant, or do other things as needed
    switch (link_task) {
    case LINK_TASK_TX_GET_RX_SETUPDATA:
    case LINK_TASK_TX_GET_RX_SETUPDATA_WRELOAD:
    case LINK_TASK_TX_GET_RX_SETUPDATA_STARTUP:
        SetupMetaData.rx_available = false;
        break;
    case LINK_TASK_TX_STORE_RX_PARAMS: // store rx parameters
        link_task_delay_ms = 500; // we set a delay, the actual store is triggered when it expires
        break;
    }

    return true;
}


void link_task_reset(void)
{
    link_task = LINK_TASK_NONE;
    link_task_delay_ms = 0;
    transmit_frame_type = TRANSMIT_FRAME_TYPE_NORMAL;
}


void link_task_tick_ms(void)
{
    // if a delay has been set, count it down
    if (link_task_delay_ms) {
        link_task_delay_ms--;
        if (!link_task_delay_ms) {
            switch (link_task) {
            case LINK_TASK_TX_STORE_RX_PARAMS: doParamsStore = true; break;
            }
            link_task_reset();
            mbridge.Unlock();
        }
    }
}


void process_received_rxcmdframe(tRxFrame* const frame)
{
tCmdFrameHeader* head = (tCmdFrameHeader*)(frame->payload);

    switch (head->cmd) {
    case FRAME_CMD_RX_SETUPDATA:
        // received rx setup data
        unpack_rxcmdframe_rxsetupdata(frame);
        link_task_reset();
#ifdef DEVICE_HAS_JRPIN5
        switch (mbridge.cmd_in_process) {
        case MBRIDGE_CMD_REQUEST_INFO: mbridge.HandleCmdRequest(MBRIDGE_CMD_REQUEST_INFO); break;
        }
        mbridge.Unlock();
#endif
        break;
    }
}


void pack_txcmdframe(tTxFrame* const frame, tFrameStats* const frame_stats, tRcData* const rc)
{
    switch (link_task) {
    case LINK_TASK_TX_GET_RX_SETUPDATA:
        pack_txcmdframe_cmd(frame, frame_stats, rc, FRAME_CMD_GET_RX_SETUPDATA);
        break;
    case LINK_TASK_TX_GET_RX_SETUPDATA_WRELOAD:
        pack_txcmdframe_cmd(frame, frame_stats, rc, FRAME_CMD_GET_RX_SETUPDATA_WRELOAD);
        break;
    case LINK_TASK_TX_GET_RX_SETUPDATA_STARTUP:
        pack_txcmdframe_cmd(frame, frame_stats, rc, FRAME_CMD_GET_RX_SETUPDATA_STARTUP);
        break;
    case LINK_TASK_TX_SET_RX_PARAMS:
        pack_txcmdframe_setrxparams(frame, frame_stats, rc);
        break;
    case LINK_TASK_TX_STORE_RX_PARAMS:
        pack_txcmdframe_cmd(frame, frame_stats, rc, FRAME_CMD_STORE_RX_PARAMS);
        transmit_frame_type = TRANSMIT_FRAME_TYPE_NORMAL;
        break;
    }
}


//-- normal Tx, Rx frames handling
// transmit
//   -> do_transmit_prepare(antenna, fhss1_curr_i, fhss2_curr_i)
//       -> prepare_transmit_frame(antenna, fhss1_curr_i, fhss2_curr_i)
//           -> pack_txframe(...) or pack_txcmdframe(...)
//   -> do_transmit_send(antenna)
// receive
//   isr:        -> irq_status
//   isr loop:   -> do_receive(antenna)
//               -> link_rx1_status
//   post loop:  -> handle_receive(antenna) or handle_receive_none()
//                  if valid -> process_received_frame(do_payload, frame)
//                               -> decrypt_rxframe(frame)
//                                  process_received_rxcmdframe(frame)

void prepare_transmit_frame(uint8_t antenna, uint8_t fhss1_curr_i, uint8_t fhss2_curr_i)
{
uint8_t payload[FRAME_TX_PAYLOAD_LEN];
uint8_t payload_len = 0;

    if (transmit_frame_type == TRANSMIT_FRAME_TYPE_NORMAL) {
        // read data from serial port
        if (connected()) {
            for (uint8_t i = 0; i < FRAME_TX_PAYLOAD_LEN - crypto.NonceLen(); i++) {
                if (!sx_serial.available()) break;
                uint8_t c = sx_serial.getc();
                payload[payload_len++] = c;
            }

            stats.bytes_transmitted.Add(payload_len);
            stats.serial_data_transmitted.Inc();
        } else {
            sx_serial.flush();
        }
    }

    stats.last_transmit_antenna = antenna;

    tFrameStats frame_stats;
    frame_stats.seq_no = stats.transmit_seq_no;
    frame_stats.ack = rarq.AckSeqNo();
    frame_stats.antenna = stats.last_antenna;
    frame_stats.transmit_antenna = antenna;
    frame_stats.rssi = stats.GetLastRssi();

    // Note: the receiver wants to see both bands, also single band receivers.
    // It is then important however that fhss1_curr_i and fhss2_curr_i are identical, as otherwise
    // the receiver would jump to wrong frequencies
    // this must be ensured by setup
    uint8_t fhss_band = fhss_band_next(); // this randomly toggles between 0 and 1, but never has more than two symbols in a row
    frame_stats.tx_fhss_index_band = fhss_band;
    frame_stats.tx_fhss_index = ((fhss_band & 0x01) == 0) ? fhss1_curr_i : fhss2_curr_i;

if (!Config.IsDualBand && (fhss1_curr_i != fhss2_curr_i)) while(1){} // must not happen, catch it

    frame_stats.LQ_serial = stats.GetLQ_serial();

    if (transmit_frame_type == TRANSMIT_FRAME_TYPE_NORMAL) {
        pack_txframe(&txFrame, &frame_stats, &rcData, payload, payload_len);
    } else {
        pack_txcmdframe(&txFrame, &frame_stats, &rcData);
    }
}


void process_received_frame(bool do_payload, tRxFrame* const frame)
{
    bool accept_payload = rarq.AcceptPayload();

    stats.received_antenna = frame->status.antenna;
    stats.received_transmit_antenna = frame->status.transmit_antenna;
    stats.received_rssi = rssi_i8_from_u7(frame->status.rssi_u7);
    stats.received_LQ_rc = frame->status.LQ_rc;
    stats.received_LQ_serial = frame->status.LQ_serial;

    if (!do_payload) {
        return;
    }

    if (!accept_payload) return; // frame has no fresh payload

    // handle cmd frame
    if (frame->status.frame_type == FRAME_TYPE_CMD) {
        process_received_rxcmdframe(frame);
        return;
    }

    // output data on serial
    sx_serial.putbuf(frame->payload, frame->status.payload_len);

    stats.bytes_received.Add(frame->status.payload_len);
    stats.serial_data_received.Inc();
}


//-- transmit/receive handling api

void do_transmit_prepare(uint8_t antenna, uint8_t fhss1_curr_i, uint8_t fhss2_curr_i) // we prepare a TX frame to be send to receiver
{
    if (bind.IsInBind()) {
        bind.do_transmit(antenna);
        return;
    }

    stats.transmit_seq_no++;

    prepare_transmit_frame(antenna, fhss1_curr_i, fhss2_curr_i);
}


void do_transmit_send(uint8_t antenna) // we send a TX frame to receiver
{
    if (bind.IsInBind()) {
       sxSendFrame(antenna, &txBindFrame, FRAME_TX_RX_LEN, SEND_FRAME_TMO_MS);
       return;
    }

    sxSendFrame(antenna, &txFrame, FRAME_TX_RX_LEN, SEND_FRAME_TMO_MS); // 10 ms tmo
}


// called in isr loop
uint8_t do_receive(uint8_t antenna) // we receive a RX frame from receiver
{
uint8_t res;
uint8_t rx_status = RX_STATUS_INVALID; // this also signals that a frame was received

    if (bind.IsInBind()) {
        return bind.do_receive(antenna, false);
    }

    // we don't need to read sx.GetRxBufferStatus(), but hey
    // we could save 2 byte's time by not reading sync_word again, but hey
    sxReadFrame(antenna, &rxFrame, &rxFrame2, FRAME_TX_RX_LEN);
    res = (antenna == ANTENNA_1) ? check_rxframe(&rxFrame) : check_rxframe(&rxFrame2);

    if (res != CHECK_OK) {
        DBG_MAIN(dbg.puts("fail ");dbg.putc('\n');)
//dbg.puts("fail a");dbg.putc(antenna+'0');dbg.puts(" ");dbg.puts(u8toHEX_s(res));dbg.putc('\n');
    }

    if (res == CHECK_ERROR_SYNCWORD) return RX_STATUS_INVALID; // must not happen !

    // can be CHECK_ERROR_HEADER, CHECK_ERROR_CRC, CHECK_OK

    if (res == CHECK_OK) {
        rx_status = RX_STATUS_VALID;
    }

    // we want to have the rssi,snr stats even if it's a bad packet
    sxGetPacketStatus(antenna, &stats);

    return rx_status; // INVALID, VALID
}


// called in doPreTransmit loop
bool handle_receive(uint8_t antenna) // called if INVALID, VALID
{
uint8_t rx_status;
tRxFrame* frame;

    if (antenna == ANTENNA_1) {
        rx_status = link_rx1_status;
        frame = &rxFrame;
    } else {
        rx_status = link_rx2_status;
        frame = &rxFrame2;
    }

    if (bind.IsInBind()) {
        bind.handle_receive(antenna, rx_status);
        return true;
    }

    // can be INVALID, VALID (NONE is handled elsewhere)

    if (rx_status < RX_STATUS_INVALID) { // = RX_STATUS_NONE, must not happen
        FAIL_WSTATE(BLINK_4, "rx_status failure", 0,0, link_rx1_status, link_rx2_status);
    }

    // check decrypt_rxframe()
    bool decrypt_ok = false;
    if (rx_status > RX_STATUS_INVALID) {
        decrypt_ok = decrypt_rxframe(frame); // don't do for INVALID, payload is nonsense
    }

    // handle receive ARQ, must come before process_received_frame()
    if (rx_status == RX_STATUS_VALID && decrypt_ok) { // we have valid information on ack
        rarq.Received(frame->status.seq_no);
    } else {
        rarq.FrameMissed();
    }
    // check this before received data may be passed to parsers
    if (rarq.FrameLost()) {
        mavlink.FrameLost();
        msp.FrameLost();
    }

    if (rx_status > RX_STATUS_INVALID && decrypt_ok) { // = RX_STATUS_VALID

        bool do_payload = true; // has no rc data, so do_payload is always

        process_received_frame(do_payload, frame);

        stats.doValidFrameReceived(); // counts both rx and cmd frames, but cmd frames are rare, so no worry

    } else { // RX_STATUS_INVALID or !decrypt_ok
    }

    // we set it for all received frames
    stats.last_antenna = antenna;

    // we count all received frames
    stats.doFrameReceived();

    return decrypt_ok;
}


// called in doPreTransmit loop
void handle_receive_none(void) // called if RX_STATUS_NONE
{
    rarq.FrameMissed();
}


//##############################################################################################################
//*******************************************************
// MAIN routine
//*******************************************************

// the tx transmit needs to be jitter free, much less than the receiver's 1 ms gap
// the strategy is
// - block hard work one a first tx_tick, to ensure the next tx_tick comes in time
// - start a timer of 750 us, and do the preparation work for the next transmit frame
// - transmit
uint16_t tx_tick;
bool isInTimeGuard;
bool doPreTransmit;
uint16_t pretransmit_tstamp_us;

uint16_t tick_1hz;
uint16_t tick_1hz_commensurate;

uint16_t link_state;
uint8_t link_tx_status;
uint8_t connect_state;
uint16_t connect_tmo_cnt;
uint8_t connect_sync_cnt;
bool connect_occured_once;

bool rc_data_updated;


bool connected(void)
{
    return (connect_state == CONNECT_STATE_CONNECTED);
}

bool connected_and_rx_setup_available(void)
{
    return (connected() && SetupMetaData.rx_available);
}


void main_loop(void)
{
#ifdef BOARD_TEST_H
    main_test();
#endif
INITCONTROLLER_ONCE
    stack_check_init();
    wdg_init();
    init_once();
RESTARTCONTROLLER
    init_hw();
    DBG_MAIN(dbg.puts("\n\n\nHello\n\n");)

    // startup sign of life
    leds.Init();
    info.Init();

    // start up sx
    if (!sx.isOk()) { FAILALWAYS(BLINK_RD_GR_OFF, "Sx not ok"); } // fail!
    if (!sx2.isOk()) { FAILALWAYS(BLINK_GR_RD_OFF, "Sx2 not ok"); } // fail!
    irq_pending = irq_status = irq2_status = 0;
    IF_SX(sx.StartUp(&Config.Sx));
    IF_SX2(sx2.StartUp(&Config.Sx2));
    bind.Init();
    fhss.Init(&Config.Fhss, &Config.Fhss2);
    fhss.Start();
    rfpower.Init();
    rfpower_rx.Init();

    sx.SetRfFrequency(fhss.GetCurrFreq());
    sx2.SetRfFrequency(fhss.GetCurrFreq2());

    tx_tick = 0;
    isInTimeGuard = false;
    doPreTransmit = false;
    pretransmit_tstamp_us = 0;
    link_state = LINK_STATE_IDLE;
    connect_state = CONNECT_STATE_LISTEN;
    connect_tmo_cnt = 0;
    connect_sync_cnt = 0;
    connect_occured_once = false;
    link_rx1_status = link_rx2_status = RX_STATUS_NONE;
    link_tx_status = TX_STATUS_NONE;
    link_task_init();
    link_task_set(LINK_TASK_TX_GET_RX_SETUPDATA_STARTUP); // we start with wanting to get rx setup data

    stats.Init(Config.LQAveragingPeriod, Config.frame_rate_hz, Config.frame_rate_ms);
    rdiversity.Init();
    tdiversity.Init(Config.frame_rate_ms);
    rarq.Init();
    crypto.Init(tCrypto::TX,
        Setup.Common[Config.ConfigId].BindPhrase,
        Config.Uid, Setup.peer_uid[Config.ConfigId], Setup.tx_random[Config.ConfigId],
        Setup.Common[Config.ConfigId].Privacy);
    crypto.SetSessionKey(Config.SessionRandom);

    rcData.Init();
    in.Configure(Setup.Tx[Config.ConfigId].InMode);
    mavlink.Init(&crsf); // serial ports selected by SerialPort, SerialPort2, ChannelsSource
    msp.Init(&crsf); // serial port selected by SerialPort, ChannelsSource
    sx_serial.Init(&crsf); // serial port selected by SerialPort, ChannelsSource
    cli.Init();
    espbridge.Init();
    hc04bridge.Init();
    fan.SetPower(SX_OR_SX2(sx.RfPower_dbm(),sx2.RfPower_dbm()));
    whileTransmit.Init();
    disp.Init();
    tasks.Init();

    config_id.Init();

    rc_data_updated = false;

    tick_1hz = 0;
    tick_1hz_commensurate = 0;
    resetSysTask(); // helps in avoiding too short first loop
INITCONTROLLER_END

    //-- SysTask handling

    if (doSysTask()) {
        // when we do long tasks, like display transfer, we miss ticks, so we need to catch up
        // the commands below must not be sensitive to strict ms timing

        if (connect_tmo_cnt) {
            connect_tmo_cnt--;
        }

        DECc(tx_tick, SYSTICK_DELAY_MS(Config.frame_rate_ms));

        if (tx_tick == 1) {
            isInTimeGuard = true; // prevent extra work
        }
        if (tx_tick == 0) {
            doPreTransmit = true; // trigger next cycle
            pretransmit_tstamp_us = micros16();
        }

        link_task_tick_ms();

        if (!doPreTransmit) {
            leds.Tick_ms(connected()); // can take long

            DECc(tick_1hz, SYSTICK_DELAY_MS(1000));

            if (!tick_1hz) {
                if (Setup.Tx[Config.ConfigId].Buzzer == BUZZER_RX_LQ && connect_occured_once) {
                    buzzer.BeepLQ(stats.GetReceivedLQ_rc());
                }
            }

            bind.Tick_ms();
            disp.Tick_ms(); // can take long
            fan.SetPower(SX_OR_SX2(sx.RfPower_dbm(),sx2.RfPower_dbm()));
            fan.Tick_ms();
            espbridge.Tick_ms();

            if (!tick_1hz) {
#ifdef MLRS_LINUX
                fprintf(stderr, "  %s  rssi %d  lq %u\n",
                        connected() ? "connected" : "search",
                        (int)stats.received_rssi, (unsigned)stats.GetReceivedLQ_rc());
#endif
                dbg.puts(".");
/*                dbg.puts("\nTX: ");
                dbg.puts(u8toBCD_s(stats.GetLQ_serial()));
                dbg.puts("(");
                dbg.puts(u8toBCD_s(stats.frames_received.GetLQ())); dbg.putc(',');
                dbg.puts(u8toBCD_s(stats.valid_frames_received.GetLQ()));
                dbg.puts("),");
                dbg.puts(u8toBCD_s(stats.received_LQ_rc)); dbg.puts(", ");

                dbg.puts(s8toBCD_s(stats.last_rssi1)); dbg.putc(',');
                dbg.puts(s8toBCD_s(stats.received_rssi)); dbg.puts(", ");
                dbg.puts(s8toBCD_s(stats.last_snr1)); dbg.puts("; ");

                dbg.puts(u16toBCD_s(stats.bytes_transmitted.GetBytesPerSec())); dbg.puts(", ");
                dbg.puts(u16toBCD_s(stats.bytes_received.GetBytesPerSec())); dbg.puts("; "); */
            }
        } // end of if (!doPreTransmit)
    }

    //-- SX handling

    switch (link_state) {
    case LINK_STATE_IDLE:
        break;

    case LINK_STATE_TRANSMIT:
        fhss.HopToNext();
        do_transmit_prepare(tdiversity.Antenna(), fhss.GetCurrI(), fhss.GetCurrI2());
        link_state = LINK_STATE_TRANSMIT_SEND;
        DBG_MAIN_SLIM(dbg.puts("\nt");)
        break;

    case LINK_STATE_TRANSMIT_SEND: {
        uint16_t dt = micros16() - pretransmit_tstamp_us;
        if (dt < 750) break;
        isInTimeGuard = false;
        rfpower.Update();
        sx.SetRfFrequency(fhss.GetCurrFreq());
        sx2.SetRfFrequency(fhss.GetCurrFreq2());
        do_transmit_send(tdiversity.Antenna());
        link_state = LINK_STATE_TRANSMIT_WAIT;
        link_tx_status = TX_STATUS_NONE;
        irq_pending = irq_status = irq2_status = 0;
        DBG_MAIN_SLIM(dbg.puts(">");)
        // auxiliaries
        crsf.TelemetryStart();
        whileTransmit.Trigger();
        break; }

    case LINK_STATE_RECEIVE:
        IF_ANTENNA1(sx.SetToRx());
        IF_ANTENNA2(sx2.SetToRx());
        link_state = LINK_STATE_RECEIVE_WAIT;
        link_rx1_status = link_rx2_status = RX_STATUS_NONE;
#ifdef MLRS_LINUX
        // SetToRx takes milliseconds, and the reply can raise DIO1 before
        // we get here. Dropping irq_pending would throw that frame away.
        irq_status = irq2_status = 0;
#else
        irq_pending = irq_status = irq2_status = 0;
#endif
        DBG_MAIN_SLIM(dbg.puts("r");)
        break;
    }//end of switch(link_state)

    sx_isr_handler();
IF_SX(
    if (irq_status) {
        if (link_state == LINK_STATE_TRANSMIT_WAIT) {
            if (irq_status & SX_IRQ_TX_DONE) {
                irq_status = 0;
                link_tx_status |= TX_STATUS_TX1_DONE;
                if (!Config.IsDualBand || (link_tx_status & TX_STATUS_TX2_DONE)) { link_state = LINK_STATE_RECEIVE; }
                DBG_MAIN_SLIM(dbg.puts("1!");)
            }
        } else
        if (link_state == LINK_STATE_RECEIVE_WAIT) {
            if (irq_status & SX_IRQ_RX_DONE) {
                irq_status = 0;
                link_rx1_status = do_receive(ANTENNA_1);
                DBG_MAIN_SLIM(dbg.puts("1<");)
            }
        }

        if (irq_status) { // these should not happen
            if (irq_status & SX_IRQ_TIMEOUT) {
            }
            if (irq_status & SX_IRQ_RX_DONE) {
                FAIL_WSTATE(BLINK_RD_GR_OFF, "IRQ RX DONE FAIL", irq_status, link_state, link_rx1_status, link_rx2_status);
            }
            if (irq_status & SX_IRQ_TX_DONE) {
                FAIL_WSTATE(BLINK_GR_RD_OFF, "IRQ TX DONE FAIL", irq_status, link_state, link_rx1_status, link_rx2_status);
            }
            irq_status = 0;
            link_state = LINK_STATE_IDLE;
            link_rx1_status = link_rx2_status = RX_STATUS_NONE;
            DBG_MAIN_SLIM(dbg.puts("1?");)
        }
    }//end of if(irq_status)
);
IF_SX2(
    if (irq2_status) {
        if (link_state == LINK_STATE_TRANSMIT_WAIT) {
            if (irq2_status & SX2_IRQ_TX_DONE) {
                irq2_status = 0;
                link_tx_status |= TX_STATUS_TX2_DONE;
                if (!Config.IsDualBand || (link_tx_status & TX_STATUS_TX1_DONE)) { link_state = LINK_STATE_RECEIVE; }
                DBG_MAIN_SLIM(dbg.puts("2!");)
            }
        } else
        if (link_state == LINK_STATE_RECEIVE_WAIT) {
            if (irq2_status & SX2_IRQ_RX_DONE) {
                irq2_status = 0;
                link_rx2_status = do_receive(ANTENNA_2);
                DBG_MAIN_SLIM(dbg.puts("2<");)
            }
        }

        if (irq2_status) { // this should not happen
            if (irq2_status & SX2_IRQ_TIMEOUT) {
            }
            if (irq2_status & SX2_IRQ_RX_DONE) {
                FAIL_WSTATE(BLINK_RD_GR_ON, "IRQ2 RX DONE FAIL", irq2_status, link_state, link_rx1_status, link_rx2_status);
            }
            if (irq2_status & SX2_IRQ_TX_DONE) {
                FAIL_WSTATE(BLINK_GR_RD_ON, "IRQ2 TX DONE FAIL", irq2_status, link_state, link_rx1_status, link_rx2_status);
            }
            irq2_status = 0;
            link_state = LINK_STATE_IDLE;
            link_rx1_status = link_rx2_status = RX_STATUS_NONE;
            DBG_MAIN_SLIM(dbg.puts("2?");)
        }
    }//end of if(irq2_status)
);

    // this happens before switching to transmit, i.e. after a frame was or should have been received
    if (doPreTransmit) {
        doPreTransmit = false;

        sx.SetToIdle();
        sx2.SetToIdle();

        bool frame_received, valid_frame_received;
        if (USE_ANTENNA1 && USE_ANTENNA2) {
            frame_received = (link_rx1_status > RX_STATUS_NONE) || (link_rx2_status > RX_STATUS_NONE);
            valid_frame_received = (link_rx1_status > RX_STATUS_INVALID) || (link_rx2_status > RX_STATUS_INVALID);
        } else if (USE_ANTENNA2) {
            frame_received = (link_rx2_status > RX_STATUS_NONE);
            valid_frame_received = (link_rx2_status > RX_STATUS_INVALID);
        } else { // use antenna1
            frame_received = (link_rx1_status > RX_STATUS_NONE);          // INVALID, VALID
            valid_frame_received = (link_rx1_status > RX_STATUS_INVALID); // VALID
        }

        if (frame_received) { // frame received
            uint8_t antenna = ANTENNA_1;
            if (USE_ANTENNA1 && USE_ANTENNA2) {
                antenna = rdiversity.Antenna(link_rx1_status, link_rx2_status, stats.last_rssi1, stats.last_rssi2);
            } else if (USE_ANTENNA2) {
                antenna = ANTENNA_2;
            }
            bool decrypt_ok = handle_receive(antenna);
            if (!decrypt_ok) { // if decrypt fails, count it as invalid
                valid_frame_received = false;
            }
        } else {
            handle_receive_none();
        }

        if (TRANSMIT_USE_ANTENNA1 && TRANSMIT_USE_ANTENNA2) {
            tdiversity.DoEstimate(link_rx1_status, link_rx2_status, stats.last_rssi1, stats.last_rssi2);
        } else if (TRANSMIT_USE_ANTENNA2) {
            tdiversity.SetAntenna(ANTENNA_2);
        } else {
            tdiversity.SetAntenna(ANTENNA_1);
        }

        // serial data is received if !IsInBind() && RX_STATUS_VALID && !FRAME_TYPE_CMD && sx_serial.IsEnabled()
        // valid_frame/frame lost logic is modified by ARQ
#ifndef USE_ARQ
        if (!valid_frame_received) {
            mavlink.FrameLost();
            msp.FrameLost();
        }
#endif

        if (valid_frame_received) { // valid frame received
            switch (connect_state) {
            case CONNECT_STATE_LISTEN:
                connect_state = CONNECT_STATE_SYNC;
                connect_sync_cnt = 0;
                break;
            case CONNECT_STATE_SYNC:
                connect_sync_cnt++;
                uint8_t connect_sync_cnt_max = CONNECT_SYNC_CNT;
                if (!connect_occured_once) {
                    connect_sync_cnt_max = Config.connect_sync_cnt_max;
                }
                if (connect_sync_cnt >= connect_sync_cnt_max) {
                    if (!SetupMetaData.rx_available && !bind.IsInBind()) {
                        // should not happen, but does very occasionally happen, so let's cope with it
                        // We must have gotten it at least once, on first connect, since we need it.
                        // Later on we can accept to be gentle and be ok with not getting it again.
                        // Bottom line: the receiver must not change after first connection.
                        if (connect_occured_once) {
                            link_task_reset();
                            SetupMetaData.rx_available = true;
                        } else {
                            // we could be more gentle and postpone connection by one cnt
                            FAILALWAYS(BLINK_3, "rx_available not true");
                        }
                    }
                    if (!connect_occured_once) {
                        stats.JustConnected();
                    }
                    if (crypto.ValidKeys()) { // allow connect only if also crypto allows
                        connect_state = CONNECT_STATE_CONNECTED;
                        connect_occured_once = true;
                    }
                }
                break;
            }
            connect_tmo_cnt = CONNECT_TMO_SYSTICKS;
        }

        // we are connected but tmo ran out
        if (connected() && !connect_tmo_cnt) {
            // so disconnect
            connect_state = CONNECT_STATE_LISTEN;
            // link_state will be set to LINK_STATE_TRANSMIT below
        }

        // we are connected but didn't receive a valid frame
        if (connected() && !valid_frame_received) {
            // reset sync counter, relevant if in sync
            //connect_sync_cnt = 0; //isn't needed, right? since when connected we can't be in sync
        }

        link_state = LINK_STATE_TRANSMIT;
        link_rx1_status = link_rx2_status = RX_STATUS_NONE;

        if (!connected()) rarq.Disconnected();

        if (connect_state == CONNECT_STATE_LISTEN) {
            link_task_reset(); // to ensure that the following set is enforced
            if (connect_occured_once && crypto.IsAuthenticated()) {
                link_task_set(LINK_TASK_TX_GET_RX_SETUPDATA);
            } else {
                link_task_set(LINK_TASK_TX_GET_RX_SETUPDATA_STARTUP);
            }
        }

        DECc(tick_1hz_commensurate, Config.frame_rate_hz);
        if (!tick_1hz_commensurate) {
            stats.Update1Hz();
        }
        stats.Next();
        if (!connected()) stats.Clear();

        if (Setup.Tx[Config.ConfigId].Buzzer == BUZZER_LOST_PACKETS && connect_occured_once && !bind.IsInBind()) {
            if (!valid_frame_received) buzzer.BeepLP();
        }

        bind.Do();
        switch (bind.Task()) {
        case BIND_TASK_CHANGED_TO_BIND:
            bind.ConfigForBind();
            fhss.SetToBind();
            leds.SetToBind();
            connect_state = CONNECT_STATE_LISTEN;
            // link_state was set to LINK_STATE_TRANSMIT already
            break;
        case BIND_TASK_TX_RESTART_CONTROLLER:
            doParamsStore = true;
            break;
        }

        // store parameters
        if (doParamsStore) {
            sx.SetToIdle(); // should not be needed, should not hurt either
            sx2.SetToIdle();
            leds.SetToParamStore();
            setup_store_to_EEPROM();
            GOTO_RESTARTCONTROLLER;
        }

//dbg.puts((valid_frame_received) ? "\nvalid" : "\ninval");

        return; // link state might have changed, process immediately
    }//end of if(doPreTransmit)

    //-- Update channels, MBridge handling, Crsf handling, In handling, etc

IF_CRSF(
    crsf.Do();
    if (crsf.ChannelsUpdated(&rcData)) {
        rc_data_updated = true;
    }
    uint8_t crsftask; uint8_t crsfcmd;
    uint8_t* buf; uint8_t len;
    if (crsf.TelemetryUpdate(&crsftask, Config.frame_rate_ms)) {
        switch (crsftask) {
        case TXCRSF_SEND_LINK_STATISTICS: crsf.SendLinkStatistics(); break;
        case TXCRSF_SEND_LINK_STATISTICS_TX: crsf.SendLinkStatisticsTx(); break;
        case TXCRSF_SEND_LINK_STATISTICS_RX: crsf.SendLinkStatisticsRx(); break;
        case TXCRSF_SEND_LINK_STATISTICS_ALL: crsf.SendLinkStatisticsAll(); break;
        case TXCRSF_SEND_TELEMETRY_FRAME:
            if (mbridge.CrsfFrameAvailable(&buf, &len)) {
                crsf.SendMBridgeFrame(buf, len);
            } else
            if (connected_and_rx_setup_available() &&
                (SERIAL_LINK_MODE_IS_MAVLINK(Setup.Rx.SerialLinkMode) || SERIAL_LINK_MODE_IS_MSP(Setup.Rx.SerialLinkMode))) {
                crsf.SendTelemetryFrame();
            }
            break;
        case TXCRSF_SEND_DEVICE_INFO: crsf.SendDeviceInfo(); break;
        }
    }
    if (crsf.CommandReceived(&crsfcmd)) {
        switch (crsfcmd) {
        case TXCRSF_CMD_MODELID_SET:
//dbg.puts("\ncrsf model select id "); dbg.puts(u8toBCD_s(crsf.GetCmdModelId()));
            config_id.Change(crsf.GetCmdModelId());
            break;
        case TXCRSF_CMD_BIND_START: tasks.SetCrsfTask(TASK_BIND_START); break;
        case TXCRSF_CMD_BIND_STOP: tasks.SetCrsfTask(TASK_BIND_STOP); break;

        case MBRIDGE_CMD_REQUEST_INFO:
            setup_reload();
            if (connected()) {
                link_task_set(LINK_TASK_TX_GET_RX_SETUPDATA_WRELOAD);
                mbridge.Lock(MBRIDGE_CMD_REQUEST_INFO); // lock mBridge
            } else {
                mbridge.HandleCmdRequest(&crsfcmd);
            }
            break;
        case MBRIDGE_CMD_REQUEST_CMD: mbridge.HandleCmdRequest(); break;
        case MBRIDGE_CMD_PARAM_SET: {
            bool rx_param_changed = mbridge.HandleCmdParamSet();
            if (rx_param_changed && connected()) {
                tasks.SetCrsfTask(TASK_RX_PARAM_SET);
            }
            }break;
        case MBRIDGE_CMD_PARAM_STORE: tasks.SetCrsfTask(TASK_PARAM_STORE); break;
        case MBRIDGE_CMD_BIND_START: tasks.SetCrsfTask(TASK_BIND_START); break;
        case MBRIDGE_CMD_BIND_STOP: tasks.SetCrsfTask(TASK_BIND_STOP); break;
        case MBRIDGE_CMD_SYSTEM_BOOTLOADER: tasks.SetCrsfTask(TASK_SYSTEM_BOOT); break;
        case MBRIDGE_CMD_FLASH_ESPBRIDGE: tasks.SetCrsfTask(TASK_ESPBRIDGE_FLASH); break;
        case MBRIDGE_CMD_MODELID_SET:
//dbg.puts("\nmbridge model id "); dbg.puts(u8toBCD_s(mbridge.GetModelId()));
            config_id.Change(mbridge.GetModelId());
            break;
        }
    }
);
IF_IN(
    if (in.ChannelsUpdated(&rcData)) {
        rc_data_updated = true;
    }
);
    if (rc_data_updated) {
        rc_data_updated = false;
        channelOrder.SetAndApply(&rcData, Setup.Tx[Config.ConfigId].ChannelOrder);
        rfpower.Set(&rcData, Setup.Tx[Config.ConfigId].PowerSwitchChannel, Setup.Tx[Config.ConfigId].Power);
        if (connected_and_rx_setup_available()) {
            rfpower_rx.Set(&rcData, Setup.Rx.PowerSwitchChannel, Setup.Rx.Power);
        }
    }

    if (irq_pending) return; // dio isr pending, so process immediately
    if (isInTimeGuard || link_state == LINK_STATE_TRANSMIT_SEND) return; // don't do anything else in this time slot, is important!

    //-- Do MAVLink & MSP

    mavlink.Do();
    msp.Do();

    //-- Do WhileTransmit stuff

    whileTransmit.Do();

    //-- Handle display or CLI or MAVLink task

    uint8_t tx_task = tasks.Task();
    switch (tx_task) {
    case TASK_RX_PARAM_SET:
        if (connected()) {
            link_task_set(LINK_TASK_TX_SET_RX_PARAMS);
            mbridge.Lock(); // lock mBridge
        }
        break;
    case TASK_PARAM_STORE:
        if (connected()) {
            link_task_set(LINK_TASK_TX_STORE_RX_PARAMS);
            mbridge.Lock(); // lock mBridge
        } else {
            doParamsStore = true;
        }
        break;
    case TASK_PARAM_RELOAD:
        setup_reload();
        if (connected()) {
            link_task_set(LINK_TASK_TX_GET_RX_SETUPDATA_WRELOAD);
            mbridge.Lock(); // lock mBridge
        }
        break;
    case TASK_BIND_START: bind.StartBind(); break;
    case TASK_BIND_STOP: bind.StopBind(); break;
    case TASK_SYSTEM_BOOT: enter_system_bootloader(); break;
    case TASK_CHANGE_CONFIG_ID: config_id.Change(tasks.GetConfigIdValue()); break;
    }
    espbridge.HandleTask(tx_task, tasks.GetEspBridgeStr());
    hc04bridge.HandleTask(tx_task, tasks.GetHc04BridgeValue());
    if (tx_task == TASK_RESTART_CONTROLLER) { GOTO_RESTARTCONTROLLER; }

    //-- Handle ESP wifi bridge

    espbridge.Do();

    //-- more

    if (config_id.Do()) {
        doParamsStore = true;
    }

    //-- Watchdog
    wdg_refresh();

}//end of main_loop

