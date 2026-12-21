//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
//*******************************************************
// hal
//*******************************************************

//-------------------------------------------------------
// TX/RX Raspberry Pi Pico 2 (RP2350) + Waveshare Core2021-HF (LR2021)
//-------------------------------------------------------
// wiring: docs/Pico2-Core2021-pinout.md
// 32 MHz crystal, no TCXO, no RF switch, IRQ on DIO11

// USB: one device with two CDC ports, TinyUSB on core 1
//   CDC0: serial (Tx: MAVLink to GCS, Rx: to FC)
//   CDC1: Tx: CLI, Rx: debug
#define DEVICE_HAS_SINGLE_LED
#define DEVICE_HAS_SERIAL2        // hardware UART0, select with 'Tx Ser Port' / 'Rx Ser Port' = serial2


//-- Serial2: UART0 on GP0 (TX, pin 1) / GP1 (RX, pin 2)

#define UARTD_UARTx               uart0
#define UARTD_TX_IO               0
#define UARTD_RX_IO               1
#ifdef DEVICE_IS_TRANSMITTER
#define UARTD_BAUD                TX_SERIAL_BAUDRATE
#else
#define UARTD_BAUD                RX_SERIAL_BAUDRATE
#endif
#define UARTD_TXBUFSIZE           2048
#define UARTD_RXBUFSIZE           2048


//-- SX1: LR2021 & SPI

#define SPI_SPIx                  spi0
#define SPI_MISO_IO               16
#define SPI_CS_IO                 17
#define SPI_SCK_IO                18
#define SPI_MOSI_IO               19
#define SPI_FREQUENCY             8000000

#define SX_BUSY                   20
#define SX_DIO                    21 // DIO11
#define SX_RESET                  22

#define SX_USE_IRQ_DIO_NO         LR20XX_DIO_11

IRQHANDLER(void SX_DIO_EXTI_IRQHandler(void);)

static void sx_dio_gpio_callback(uint gpio, uint32_t events)
{
    if (gpio == SX_DIO && (events & GPIO_IRQ_EDGE_RISE)) SX_DIO_EXTI_IRQHandler();
}

void sx_init_gpio(void)
{
    rp_gpio_init(SX_RESET, IO_MODE_OUTPUT_PP_HIGH);
    rp_gpio_init(SX_DIO, IO_MODE_INPUT_PD);
    rp_gpio_init(SX_BUSY, IO_MODE_INPUT_PU);
}

bool sx_busy_read(void)
{
    return gpio_get(SX_BUSY);
}

void sx_amp_transmit(void) {}
void sx_amp_receive(void) {}
void sx_band(bool high_band) {}

void sx_dio_init_exti_isroff(void)
{
    // with enabled = false the sdk registers the callback but leaves IO_IRQ_BANK0 off in the NVIC
    gpio_set_irq_enabled_with_callback(SX_DIO, GPIO_IRQ_EDGE_RISE, false, sx_dio_gpio_callback);
}

void sx_dio_enable_exti_isr(void)
{
    gpio_acknowledge_irq(SX_DIO, GPIO_IRQ_EDGE_RISE);
    gpio_set_irq_enabled(SX_DIO, GPIO_IRQ_EDGE_RISE, true);
    irq_set_enabled(IO_IRQ_BANK0, true);
}

void sx_dio_exti_isr_clearflag(void)
{
    gpio_acknowledge_irq(SX_DIO, GPIO_IRQ_EDGE_RISE);
}


//-- Button

#define BUTTON                    2

void button_init(void)
{
    rp_gpio_init(BUTTON, IO_MODE_INPUT_PU);
}

bool button_pressed(void)
{
    return gpio_read_activelow(BUTTON) ? true : false;
}


//-- LEDs
// on-board LED of the Pico 2

#define LED_RED                   25

void leds_init(void)
{
    rp_gpio_init(LED_RED, IO_MODE_OUTPUT_PP_LOW);
}

void led_red_off(void) { gpio_low(LED_RED); }
void led_red_on(void) { gpio_high(LED_RED); }
void led_red_toggle(void) { gpio_toggle(LED_RED); }


//-- POWER

#define POWER_GAIN_DBM_HF         0 // gain of a PA stage if present
#define POWER_GAIN_DBM_LF         0
#define POWER_USE_DEFAULT_RFPOWER_CALC

#define RFPOWER_DEFAULT           1 // index into rfpower_list array, 0 dBm on the bench

const rfpower_t rfpower_list[] = {
    { .dbm = POWER_MIN, .mW = INT8_MIN },
    { .dbm = POWER_0_DBM, .mW = 1 },
    { .dbm = POWER_10_DBM, .mW = 10 },
    { .dbm = POWER_14_DBM, .mW = 25 },
    { .dbm = POWER_20_DBM, .mW = 100 },
    { .dbm = POWER_22_DBM, .mW = 158 },
};
