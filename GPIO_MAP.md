# GPIO map

Assigned pins, from `include/pins.h` — that file is the source of truth; this is a
quick-reference copy of it. If the two disagree, `pins.h` wins. For what each pin
connects to and the parts it needs, see `WIRING.md`.

This matches the main node carrier PCB, **rev T**. J1–J9 are its connectors; J10 (left)
and J11 (right) are the sockets the core board plugs into.

**Bold** = wired on the carrier to a connector that a loom plugs into. Everything else is
already on the core board (LCD, SD slot, USB-C, onboard button) or on an expansion header.

| Pin | Function | Carrier |
|---|---|---|
| **PD0** | **FDCAN1_RX (main bus)** | J11-19 → J1 RX |
| **PD1** | **FDCAN1_TX (main bus)** | J11-18 → J1 TX |
| **PB12** | **FDCAN2_RX (servo bus)** | J11-44 → U2 → J5 H/L |
| **PB13** | **FDCAN2_TX (servo bus)** | J11-43 → U2 → J5 H/L |
| **PA2** | **HALL_LEFT (ADC12_INP14)** | J10-19 → J2 HL, through the 5 V divider |
| **PA3** | **HALL_RIGHT (ADC12_INP15)** | J10-20 → J2 HR, through the 5 V divider |
| **PA0** | **RPM_IN (TIM2_CH1/ETR)** — also the variant's default UART4 TX, see note | J10-17 → U3 → J4 SIG |
| **PC6** | **MATRIX_DATA (NeoMatrix, TIM8_CH1)** | J11-32 → U1 → J6 DATA |
| **PC4** | **SHIFT_UP (EXTI4)** | J10-25 → J2 UP |
| **PC5** | **SHIFT_DOWN (EXTI5)** | J10-26 → J2 DN |
| **PB0** | **NEUTRAL (EXTI0)** | J10-27 → J2 NEU |
| **PB1** | **MANUAL_MODE** | J10-28 → J2 MAN |
| **PE7** | **LOG_MARK (EXTI7)** | J10-30 → J3 LOG |
| **PB10** | **ARM_SAFE — wired, but no firmware reads it** | J10-39 → J3 ARM |
| PC0 | spare, ADC123_INP10 | J8-2 |
| PC1 | spare, ADC123_INP11 | J8-3 |
| PB8 | spare, I2C1_SCL | J9-3 |
| PB9 | spare, I2C1_SDA | J9-4 |
| PD14 | spare, TIM4_CH3 | J7-1 |
| PD15 | spare, TIM4_CH4 | J7-2 |
| PB14 | spare, USART1_TX or SPI2_MISO | J7-7 |
| PB15 | spare, USART1_RX or SPI2_MOSI | J7-8 |
| PC13 | USER_BTN (onboard WeAct button) | — |
| PE10 | LCD_BLK (backlight, active low) | — |
| PE11 | LCD_CS | — |
| PE12 | LCD_SCK | — |
| PE13 | LCD_DC | — |
| PE14 | LCD_MOSI (panel RST tied to NRST) | — |
| PC8 | SD_D0 | — |
| PC9 | SD_D1 | — |
| PC10 | SD_D2 | — |
| PC11 | SD_D3 | — |
| PC12 | SD_CK | — |
| PD2 | SD_CMD | — |
| PD8 | fallback console TX (USART3) — only in a build with the USB flags removed | J7-5 |
| PD9 | fallback console RX (USART3) — only in a build with the USB flags removed | J7-6 |
| PA9 | **reserved** — USB_OTG_HS_VBUS, claimed by the USB stack | — |
| PA10 | **reserved** — USB_OTG_HS_ID, claimed by the USB stack | — |
| PA11 | USB_DM — **console** (`Serial` = USB CDC, OTG_HS internal FS PHY) | — |
| PA12 | USB_DP — **console** (`Serial` = USB CDC, OTG_HS internal FS PHY) | — |

Not wired on the carrier: PA6 (freed when the clutch servo stopped being PWM) and PA8
(freed when the NeoMatrix moved to PC6 to clear USB). The KY-040 diagnostic encoder on
PE0–PE2 never had a driver and is not on the carrier, so it is gone from the map.

The five switch inputs were PB4–PB8 on the bench. PB4 and PB6 belong to the core board's
own flash chips, and PB8/PB9 are now the I2C pins on J9.

## Console

| Build | `Serial` is | Pins | Set by |
|---|---|---|---|
| Default | USB CDC (OTG_HS, internal FS PHY) | PA11 D− / PA12 D+, on the board's USB-C | `-DUSBCON -DUSBD_USE_CDC -DUSE_USB_HS -DUSE_USB_HS_IN_FS` |
| Fallback | USART3 | PD8 TX / PD9 RX, on J7 pins 5 and 6 | `-DPIN_SERIAL_TX=PD8 -DPIN_SERIAL_RX=PD9`, live only once the four USB flags are removed |

Both are set in `platformio.ini`. Enabling USB also claims PA8–PA10 (below). The
connection is 115200 8N1, local echo off (the node echoes), and CR, LF or CRLF all end
a line. The node is bike-powered, so the USB link is data-only: VBUS sensing is off,
and nothing should be powered from, or feed power back into, the host's VBUS.

## Two pins that are not as free as they look

The USB device stack configures **every** pin in the OTG_HS pin map, not just D-/D+.
With USB CDC enabled that is PA8, PA9, PA10, PA11 and PA12.

- **PA9 / PA10** carry VBUS and ID. Nothing else may use them, which is why they are
  listed above despite no `PIN_` define naming them.
- **PA8** is in that map as SOF, and used to be `PIN_MATRIX_DATA`. That was survivable
  as an ordering rule — claim it back after `Serial.begin()` — but it was a trap set
  for whoever writes the matrix driver, so the matrix moved to PC6 and PA8 is now
  spare.
- **PA0** is the generic H723ZG variant's default UART4 TX for `Serial`, and is
  `PIN_RPM_IN`. That is why the console is USB CDC rather than a UART. The fallback
  UART is pinned to PD8/PD9 so that a build with USB disabled cannot land back on
  PA0 and quietly corrupt the RPM count.

## Verified against the pin tables

Checked against `PeripheralPins.c` for this exact variant
(`STM32H7xx/H723Z(E-G)T_H730ZBT_H733ZGT`) in the Arduino core, which is generated from
ST's package data:

PD0/PD1 FDCAN1 RX/TX (AF9) · PB12/PB13 FDCAN2 RX/TX (AF9) · PA2/PA3 ADC12_INP14/INP15
· PA0 TIM2_CH1 · PC6 TIM8_CH1 (AF3) · PC8–PC12 + PD2 SDMMC1 · PA11/PA12 USB · PD8/PD9
USART3 (AF7).

The chip on the core board is the 100-pin VGT6, not the ZGT6 this variant is named for.
Every pin above exists on both. Keep the Z variant: the core's V variant runs PLL1Q at
twice the rate, which would double both CAN bit rates.

The LCD pins are stronger than that: they are proven in service on
`stm32h723_transmitter_node`, same board, same panel. The SD pins are proven here:
`sd_log.cpp` mounts the onboard card and writes to it.

Two near-misses worth knowing, neither of them live: **PB13** is also SDMMC1_D0 (we
use PC8 for D0), and **PB8/PB9** are also FDCAN1 RX/TX alternates (we use PD0/PD1).
