//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
//*******************************************************
// hal
//*******************************************************

/*
  Flashing ESP32C3 backpack WiFi bridge:
  - Board: Generic ESP32C3 Dev Module, use MODULE_ESP32C3_ELRS_TX target
  - First flash can be via web browser/ELRS WiFi
  - Need ELRS version of esptool from https://github.com/ExpressLRS/Backpack
  - Power up radio, plug in USB, select VCP
  - Run something like "Backpack/python/external/esptool/esptool.py --passthrough --port /dev/ttyACM0 --baud 115200 --before etx --after hard_reset
  - PUT ADDITIONAL LINES HERE

  Flashing ESP32 module:
  - Need ELRS python folder from https://github.com/ExpressLRS/ExpressLRS
  - Power up radio, plug in USB, select VCP
  - Run something like "python ExpressLRS/src/python/ETXinitPassthrough.py"
  - Use Visual Studio Code or esptool to flash via ACM serial port.
*/

//-------------------------------------------------------
// ESP32, Radiomaster Tx GX10, Internal LR1121 2400 & 900
//-------------------------------------------------------
// uses same layout as TX15, with overlays https://github.com/ExpressLRS/targets/blob/master/TX/Radiomaster%20TX15.json

#define DEVICE_HAS_JRPIN5
#define DEVICE_HAS_SINGLE_LED_RGB
#define DEVICE_HAS_FAN_ONOFF
#define DEVICE_HAS_NO_SERIAL
#define DEVICE_HAS_NO_COM
#define DEVICE_HAS_ESP_WIFI_BRIDGE_ESP32C3
#define DEVICE_HAS_ESP_WIFI_BRIDGE_CONFIGURE
#define DEVICE_HAS_ESP_WIFI_BRIDGE_W_PASSTHRU_VIA_JRPIN5
#define DEVICE_HAS_NO_DEBUG


//-- UARTS
// UARTB = serial port
// UARTC (or USB) = com (CLI) port
// UARTD = serial2 port or wireless bridge port
// UART  = JR bay pin5, full duplex CRSF serial connection to radio - code still calls it JR bay pin5
// UARTE = in port, SBus or whatever
// UARTF or SWUART = debug port

#define UARTD_USE_SERIAL // serial2 or wireless bridge
#define UARTD_BAUD                TX_SERIAL_BAUDRATE
#define UARTD_USE_TX_IO           IO_P5
#define UARTD_USE_RX_IO           IO_P18
#define UARTD_TXBUFSIZE           TX_SERIAL_TXBUFSIZE
#define UARTD_RXBUFSIZE           TX_SERIAL_RXBUFSIZE

#define UART_USE_SERIAL1 // full duplex CRSF/MBridge (JR pin5)
#define UART_BAUD                 400000
#define UART_USE_TX_IO            IO_P1
#define UART_USE_RX_IO            IO_P3
#define UART_TXBUFSIZE            0  // TX FIFO = 128
#define UART_RXBUFSIZE            0  // RX FIFO = 128 + 1

#define JR_PIN5_FULL_DUPLEX


//-- SX1: LR11xx & SPI

#define SPI_CS_IO                 IO_P27
#define SPI_MISO                  IO_P33
#define SPI_MOSI                  IO_P32
#define SPI_SCK                   IO_P25
#define SPI_FREQUENCY             16000000L
#define SX_RESET                  IO_P15
#define SX_DIO                    IO_P37
#define SX_BUSY                   IO_P36

#define SX_USE_RFSW_CTRL  {15, 0, 4, 12, 12, 2, 0, 1}

#define SX_USE_REGULATOR_MODE_DCDC

IRQHANDLER(void SX_DIO_EXTI_IRQHandler(void);)

void sx_init_gpio(void)
{
    gpio_init(SX_RESET, IO_MODE_OUTPUT_PP_LOW);
    gpio_init(SX_DIO, IO_MODE_INPUT_ANALOG);
    gpio_init(SX_BUSY, IO_MODE_INPUT_ANALOG);
}

IRAM_ATTR bool sx_busy_read(void) { return (gpio_read_activehigh(SX_BUSY)) ? true : false; }

IRAM_ATTR void sx_amp_transmit(void) {}
IRAM_ATTR void sx_amp_receive(void) {}

void sx_dio_enable_exti_isr(void) { attachInterrupt(SX_DIO, SX_DIO_EXTI_IRQHandler, RISING); }
void sx_dio_init_exti_isroff(void) { detachInterrupt(SX_DIO); }
IRAM_ATTR void sx_dio_exti_isr_clearflag(void) {}


//-- Button

void button_init(void) {}
IRAM_ATTR bool button_pressed(void) { return false; }


//-- LEDs

#define LED_RGB                   IO_P22 // the LED is visible for translucent housings
#define LED_RGB_PIXEL_NUM         1
#include "esp-hal-led-rgb.h"


//-- Cooling Fan

#define FAN_IO                    IO_P4

void fan_init(void) { analogWriteFrequency(25000); }

IRAM_ATTR void fan_set_power(int8_t power_dbm)
{
    if (power_dbm >= POWER_27_DBM) {
        analogWrite(FAN_IO, 255);
    } else if (power_dbm >= POWER_23_DBM) {
        analogWrite(FAN_IO, 127);
    } else {
        analogWrite(FAN_IO, 0);
    }
}


//-- ESP32 Wifi Bridge

#define ESP_RESET                 IO_P19 // backpack_en
#define ESP_GPIO0                 IO_P23 // backpack_boot inverted?
#define ESP_BOOTPIN               IO_P0  // will always be IO_P0

uint8_t esp_bootpin()
{
    return gpio_read_activelow(ESP_BOOTPIN);
}

void esp_init(void)
{
    // no need to configure ESP_BOOTPIN which will always be IO_P0 and is pull-up by default
    gpio_init(ESP_GPIO0, IO_MODE_OUTPUT_PP_LOW); // high -> esp will start in bootloader mode
    gpio_init(ESP_RESET, IO_MODE_OUTPUT_PP_LOW); // low -> esp is in reset
}

IRAM_ATTR void esp_reset_high(void) { gpio_high(ESP_RESET); }
IRAM_ATTR void esp_reset_low(void) { gpio_low(ESP_RESET); }

IRAM_ATTR void esp_gpio0_high(void) { gpio_low(ESP_GPIO0); }
IRAM_ATTR void esp_gpio0_low(void) { gpio_high(ESP_GPIO0); }


//-- POWER

#include "../../setup_types.h" // needed for frequency band condition in rfpower calc
#define SX_USE_LP_PA              // "radio_rfo_hf: true": selects LP PA for Sub-GHz (LR11XX_RADIO_PA_SEL_LP), maximum +14 dBm
#define SX_PA_DAC_IO              IO_P26  // "power_apc2"

#define RFPOWER_DEFAULT           0 // index into rfpower_list array

const rfpower_t rfpower_list[] = {
    { .dbm = POWER_10_DBM, .mW = 10 },
    { .dbm = POWER_14_DBM, .mW = 25 },
    { .dbm = POWER_17_DBM, .mW = 50 },
    { .dbm = POWER_20_DBM, .mW = 100 },
    { .dbm = POWER_24_DBM, .mW = 250 },
    { .dbm = POWER_27_DBM, .mW = 500 },
    { .dbm = POWER_30_DBM, .mW = 1000 },
};

void lr11xx_rfpower_calc(const int8_t power_dbm, int8_t* sx_power, int8_t* actual_power_dbm, const uint8_t frequency_band)
{
const uint8_t power_values_dac[] = {140, 135, 135, 135, 135, 135, 115}; // "power_values"
const int8_t  power_values_900[] = {-18, -15, -12, -9,  -5,  -1,  3}; // "power_values2"
const int8_t  power_values_2p4[] = {-18, -15, -11, -8,  -5,  -1,  2}; // "power_values_dual"

    // find the index corresponding to power level <= requested power
    uint8_t num_levels = sizeof(rfpower_list) / sizeof(rfpower_list[0]);
    uint8_t i;
    for (i = 0; i < num_levels - 1; i++) {
        if (power_dbm < rfpower_list[i + 1].dbm) break;
    }

    if (frequency_band == SX_FHSS_FREQUENCY_BAND_2P4_GHZ) {
        *sx_power = power_values_2p4[i];
    } else {
        *sx_power = power_values_900[i];
        dacWrite(SX_PA_DAC_IO, power_values_dac[i]);
    }

    *actual_power_dbm = rfpower_list[i].dbm;
}


/*
void lr11xx_rfpower_calc(const int8_t power_dbm, int8_t* sx_power, int8_t* actual_power_dbm, const uint8_t frequency_band)
{
const uint8_t power_values_dac[] = {140, 135, 135, 135, 135, 135, 115}; // "power_values"
const int8_t  power_values_900[] = {-18, -15, -12, -9,  -5,  -1,  3}; // "power_values2"
const int8_t  power_values_2p4[] = {-18, -15, -11, -8,  -5,  -1,  2}; // "power_values_dual"

    if (frequency_band == SX_FHSS_FREQUENCY_BAND_2P4_GHZ) {
        if (power_dbm >= POWER_30_DBM) { // -> 30
            *sx_power = power_values_2p4[6];
            *actual_power_dbm = 30;
        } else if (power_dbm >= POWER_27_DBM) { // -> 27
            *sx_power = power_values_2p4[5];
            *actual_power_dbm = 27;
        } else if (power_dbm >= POWER_24_DBM) { // -> 24
            *sx_power = power_values_2p4[4];
            *actual_power_dbm = 24;
        } else if (power_dbm >= POWER_20_DBM) { // -> 20
            *sx_power = power_values_2p4[3];
            *actual_power_dbm = 20;
        } else if (power_dbm >= POWER_17_DBM) { // -> 17
            *sx_power = power_values_2p4[2];
            *actual_power_dbm = 17;
        } else if (power_dbm >= POWER_14_DBM) { // -> 14
            *sx_power = power_values_2p4[1];
            *actual_power_dbm = 14;
        } else {
            *sx_power = power_values_2p4[0];
            *actual_power_dbm = 10;
        }
    } else {
        uint8_t dac = 120;
        if (power_dbm >= POWER_30_DBM) { // -> 30
            dac = power_values_dac[6];
            *sx_power = power_values_900[6];
            *actual_power_dbm = 30;
        } else if (power_dbm >= POWER_27_DBM) { // -> 27
            dac = power_values_dac[5];
            *sx_power = power_values_900[5];
            *actual_power_dbm = 27;
        } else if (power_dbm >= POWER_24_DBM) { // -> 24
            dac = power_values_dac[4];
            *sx_power = power_values_900[4];
            *actual_power_dbm = 24;
        } else if (power_dbm >= POWER_20_DBM) { // -> 20
            dac = power_values_dac[3];
            *sx_power = power_values_900[3];
            *actual_power_dbm = 20;
        } else if (power_dbm >= POWER_17_DBM) { // -> 17
            dac = power_values_dac[2];
            *sx_power = power_values_900[2];
            *actual_power_dbm = 17;
        } else if (power_dbm >= POWER_14_DBM) { // -> 14
            dac = power_values_dac[1];
            *sx_power = power_values_900[1];
            *actual_power_dbm = 14;
        } else {
            dac = power_values_dac[0];
            *sx_power = power_values_900[0];
            *actual_power_dbm = 10;
        }
        dacWrite(SX_PA_DAC_IO, dac);
    }
} */
