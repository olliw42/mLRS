# mLRS on Raspberry Pi Pico 2 (RP2350) + Core2021-XF (LR2021)

Branch `Pico2`. This file fixes the wiring before the HAL is written.

Module used: **Core2021-HF** (Waveshare SKU 34522, 850-930 MHz + 2.4 GHz), run at **868 MHz**
(mLRS `SX_FHSS_FREQUENCY_BAND_868_MHZ`). LoRa antenna on IPEX ANT2.

## Core2021-XF module pads (top view, antennas up)

![Core2021-XF pinout (Waveshare)](images/Core2021-XF-pinout.jpg)

Source: https://www.waveshare.com/core2021-xf.htm?sku=34522 (pinout definition).

```
                  Core2021-HF, top view (shield up)
                 +-----------------------------+
   Pico2 pin --  | 16 LORA_ANT     2.4G_ANT  1 |  -- (IPEX "2.4G")
   23 GND -----  | 15 GND               GND  2 |  -- 38 GND
   22 GP17 ----  | 14 CS              DIO11  3 |  -- 27 GP21
   24 GP18 ----  | 13 CLK              DIO8  4 |     NC
   25 GP19 ----  | 12 MOSI             DIO7  5 |     NC
   21 GP16 ----  | 11 MISO               NC  6 |
   29 GP22 ----  | 10 RESET             GND  7 |  -- 28 GND
   26 GP20 ----  |  9 BUSY              3V3  8 |  -- 36 3V3(OUT)
                 +-----------------------------+
                  IPEX "LoRa" (868 MHz) is at the pad-16 end
```

![Core2021-XF dimensions (Waveshare)](images/Core2021-XF-size.jpg)

| # | Left pad | # | Right pad |
|---|----------|---|-----------|
| 16 | LORA_ANT (Sub-GHz, via R3 NC; use IPEX ANT2) | 1 | 2.4G_ANT (via R2 NC; use IPEX ANT1) |
| 15 | GND | 2 | GND |
| 14 | CS (NSS) | 3 | DIO11 (IRQ) |
| 13 | CLK (SCK) | 4 | DIO8 |
| 12 | MOSI | 5 | DIO7 |
| 11 | MISO | 6 | NC |
| 10 | RESET (NRESET) | 7 | GND |
| 9 | BUSY | 8 | 3V3 |

Pad numbers are those of footprint U2 in the Waveshare schematic. The board
has no printed numbers. Pad 1 is 2.4G_ANT; pads run 1..8 down one row and
9..16 back up the other row (DIP order).

### Connector / header (Core2021-HF / -LF, and -M with pre-soldered header)

- 16 castellated pads, 2 rows x 8, pitch 2.54 mm. On the -M variant these carry 2 x 8 male pins.
- Row-to-row spacing 15.24 mm (600 mil), so the module fits a breadboard or a DIP-16 wide socket footprint.
- Board 22.00 x 19.00 mm, height 3.27 mm (PCB + shield). Pad 1.60 x 2.80 mm, hole 1.00 mm.
- The rows run along the 22 mm edges. Both IPEX-4 connectors are on one 19 mm edge, between the rows:
  ANT1 "2.4G" next to pad 1, ANT2 "LoRa" next to pad 16.

| Pad | Signal | Type | Series R | Pico 2 GPIO | Pico 2 pin |
|----:|--------|------|----------|-------------|-----------:|
| 1  | 2.4G_ANT | RF | R2 NC/0R | - | - |
| 2  | GND | power | - | GND | 18 |
| 3  | DIO11 | out, IRQ | - | GP21 | 27 |
| 4  | DIO8 | I/O | - | NC | - |
| 5  | DIO7 | I/O | - | NC | - |
| 6  | NC | - | - | - | - |
| 7  | GND | power | - | GND | 28 |
| 8  | 3V3 | power in (3.3 V, max 3.7 V) | TVS D3 | 3V3(OUT) | 36 |
| 9  | BUSY | out | R8 0R | GP20 | 26 |
| 10 | NRESET | in, active low | R7 0R | GP22 | 29 |
| 11 | MISO | out | R6 0R | GP16 (SPI0 RX) | 21 |
| 12 | MOSI | in | - | GP19 (SPI0 TX) | 25 |
| 13 | SCK | in | R5 0R | GP18 (SPI0 SCK) | 24 |
| 14 | NSS | in | R4 0R | GP17 (SPI0 CSn pin, driven as GPIO) | 22 |
| 15 | GND | power | - | GND | 23 |
| 16 | LORA_ANT | RF | R3 NC/0R | - | - |

Pads 1 and 16 are not connected to RF by default (R2/R3 not fitted); use the IPEX connectors.

From the Waveshare schematic (Core2021-HF-Schematics.pdf):

- 32 MHz crystal + NTC divider, no TCXO: do not define `SX_USE_TCXO_VOLTAGE`.
- No external RF switch, no PA/LNA: each band uses a direct-tie match. No `SX_USE_RFSW_DIO_CONFIG`.
- RFO_HF/RFI_HF go to ANT1 (2.4 GHz), RFO_LF/RFI_LF go to ANT2. Our HF variant is matched for 850-930 MHz; mLRS bands to enable: 868 MHz (used), 915 MHz FCC, 2.4 GHz. 433 MHz is not usable on HF (LF variant only).
- Only DIO7, DIO8, DIO11 reach the pads. DIO5/6/9/10 are not connected.
- No pull-ups on SPI/RESET/BUSY. 0R series resistors only. Logic is 3.3 V.

## Wiring to Pico 2

SPI0 on the Pico default SPI pins (GP16..GP19, `PICO_DEFAULT_SPI`), control lines on the next GPIOs GP20..GP22.
All on the right header side of the Pico 2, pins 21..29.

| Core2021 pad | Signal | Pico 2 GPIO | Pico 2 pin | RP2350 function |
|---:|----------|-------------|-----------:|-----------------|
| 11 | MISO     | GP16 | 21 | SPI0 RX |
| 14 | CS (NSS) | GP17 | 22 | GPIO out (software NSS, SPI0 CSn pin) |
| 15 | GND      | GND  | 23 | |
| 13 | CLK      | GP18 | 24 | SPI0 SCK |
| 12 | MOSI     | GP19 | 25 | SPI0 TX |
| 9  | BUSY     | GP20 | 26 | GPIO in |
| 3  | DIO11    | GP21 | 27 | GPIO in, rising-edge IRQ |
| 7  | GND      | GND  | 28 | |
| 10 | RESET    | GP22 | 29 | GPIO out, active low |
| 8  | 3V3      | 3V3(OUT) | 36 | ~105 mA at 22 dBm TX |
| 2  | GND      | GND  | 38 | |
| 5  | DIO7     | NC   | -  | (unused) |
| 4  | DIO8     | NC   | -  | (unused) |

Note: this differs from the Waveshare Pico examples (spi1 on GP10..GP15, RESET GP5).
To run those examples on this wiring, change their pin defines to SPI_PORT spi0,
MISO 16, NSS 17, SCK 18, MOSI 19, BUSY 20, IRQ 21, RST 22.

mLRS config: `SX_USE_IRQ_DIO_NO = LR20XX_DIO_11`.

## Other mLRS pins (proposal)

| Function | GPIO | Pico pin | Note |
|----------|------|---------:|------|
| Serial (RX: to FC MAVLink) UART0 TX | GP0 | 1 | |
| Serial UART0 RX | GP1 | 2 | |
| Out (SBUS/CRSF) UART1 TX | GP8 | 11 | RP2350 can invert in the pad (GPIO OUTOVER), no inverter needed |
| Button | GP2 | 4 | to GND, internal pull-up |
| LED green | GP25 | - | on-board LED |
| LED red | GP3 | 5 | external LED + resistor to GND |

USB: one composite CDC device with two ports.

- CDC0: mLRS serial (Tx module: MAVLink to GCS).
- CDC1: CLI / debug.

Cores:

- Core 0: radio loop (SPI, DIO11 IRQ, FHSS timing).
- Core 1: TinyUSB task + UART/USB bridging.