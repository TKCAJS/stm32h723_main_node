#pragma once

// ============================================================================
// T89 main node pin map — WeAct Mini STM32H723 (STM32H723VGT6) on the main node
// carrier PCB, rev V
// ============================================================================
// The carrier is laid out, so these pins are copper. Changing one here means a
// new board. J1-J9 are the carrier's connectors; J10 (left) and J11 (right) are
// the sockets the core board plugs into. Two hard constraints shaped the map:
//
//  1. EXTI lines are per PIN NUMBER, not per port. PB4 and PC4 cannot both be
//     interrupt inputs — they share EXTI4. Every interrupt-driven input below
//     therefore has a distinct pin number: 4 and 5 on port C, 0 on B, 7 on E.
//
//  2. Never call Arduino analogRead() in this project. It resolves a pin to the
//     first ADC in the pinmap (ADC1 for most pins) and reconfigures it out from
//     under whatever else was using it. Analog reads go through hall_adc.h,
//     which owns ADC2 explicitly. The paddle halls are the ONLY analog inputs
//     left — clutch position now arrives over the servo CAN bus below.
// ============================================================================


// ---------------------------------------------------------------------------
// MAIN CAN bus — FDCAN1, 500 kbit/s classic, 29-bit extended IDs
// ---------------------------------------------------------------------------
// Same pins as stm32h723_transmitter_node, so the two nodes stay
// interchangeable on the bench and the bring-up code ports verbatim.
//
// The transceiver for this bus is on the separate input board: J1 carries logic
// level RX and TX to it, not CANH/CANL.
#define PIN_CAN_RX          PD0     // FDCAN1_RX, AF9 — J11 pin 19, via R1 to J1
#define PIN_CAN_TX          PD1     // FDCAN1_TX, AF9 — J11 pin 18, via R2 to J1


// ---------------------------------------------------------------------------
// SERVO CAN bus — FDCAN2, 250 kbit/s classic, 29-bit extended IDs
// ---------------------------------------------------------------------------
// The clutch servo (Wingxine ASMG-MD, native-CAN "ZDY" variant) is commanded
// and read over its own bus. It gets a SECOND controller, not a second address
// on the main bus, for three reasons:
//
//   1. Rate. Clutch telemetry is polled request/reply at 50 Hz — every poll is
//      two frames. On the main bus that traffic would sit underneath the shift
//      commands and gear reports, for no benefit to any other node.
//   2. Bit rate. The servo ships at 250 kbit/s; the bike bus is 500 kbit/s and
//      is not being re-rated to suit one actuator.
//   3. Blast radius. The servo's arbitration IDs are the manufacturer's
//      (0x18EF0201, J1939-shaped) and sit outside our can_ids.h scheme
//      entirely. A confused servo cannot talk over a gear report it can't see.
//
// FDCAN2_RX/TX are only offered on PB5/PB6 or PB12/PB13. PB6 is the core
// board's flash chip select, so PB12/PB13 it is — neither is an interrupt
// input, so no EXTI line is consumed. The transceiver (U2) and one split 120 ohm
// termination are on the carrier; J5 is CANH/CANL.
#define PIN_SERVO_CAN_RX    PB12    // FDCAN2_RX, AF9 — J11 pin 44, U2 RXD
#define PIN_SERVO_CAN_TX    PB13    // FDCAN2_TX, AF9 — J11 pin 43, U2 TXD

// ---------------------------------------------------------------------------
// Freed by the servo CAN migration — do not silently reuse
// ---------------------------------------------------------------------------
// PC0 / PC1 carried the ADS1115-replacement differential feedback pair, and PA6
// carried the servo's PWM. Both paths are gone: the servo reports its own
// position in counts over CAN and is commanded the same way, so there is no
// analog feedback to divide, no ground return to run back, and no pulse to
// keep exact. The divider, the feedback conductor and the PWM line all come out
// of the loom.
//
// Left unassigned deliberately. PC0/PC1 are the only ADC1 differential pair
// brought out on this board, so they are worth keeping free for a future
// differential sensor rather than spending on a spare GPIO. The carrier brings
// them out on J8 (see the expansion block below).
//
// PA8 joins them: freed when the NeoMatrix moved to PC6 to get clear of USB.
// PA6 and PA8 are not wired on the carrier.

// ---------------------------------------------------------------------------
// Clutch paddle hall sensors — ADC2, single-ended
// ---------------------------------------------------------------------------
// Two paddles, scaled and blended in firmware exactly as HallSensorControl.h
// does today. The only analog inputs left on the node. Kept on ADC2 rather
// than ADC1 so that PC0/PC1's differential pair stays available untouched.
//
// The halls run from 3.3 V. The carrier divides each output by 0.591 (4k7 over
// 6k8), so 3.3 V at J2 reads as 1.95 V here. Capture the paddles again on the
// carrier: anything captured on a bench without that divider is wrong. An
// unplugged hall is pulled to 0 V by the divider.
#define PIN_HALL_LEFT       PA2     // ADC12_INP14 — J10 pin 19, J2 HL
#define PIN_HALL_RIGHT      PA3     // ADC12_INP15 — J10 pin 20, J2 HR
#define ADC_CH_HALL_LEFT    ADC_CHANNEL_14
#define ADC_CH_HALL_RIGHT   ADC_CHANNEL_15


// ---------------------------------------------------------------------------
// RPM — MAX9926 clean digital pulse, timed by a hardware counter
// ---------------------------------------------------------------------------
// TIM2 captures: it stamps every tooth with its own 1 us count, so the timing
// does not depend on when the CPU gets to it. TIM2 is 32-bit and only differences
// are used, so there is no wrap to manage. The timer's input filter reaches
// 3.8 us, short of the ESP32's pcnt_set_filter_value(800) (~10 us); rpm.h refuses
// the pulses that are left.
//
// Keeping the MAX9926 for now — its adaptive peak threshold tracks a VR
// amplitude that varies ~1000:1 across the rev range, which an internal
// comparator on a fixed DAC threshold does badly.
//
// PA0 is ALSO the generic H723ZG variant's default UART4 TX for `Serial`. The
// console is on USB CDC so nothing contends for it today, but a build with USB
// turned off would silently put a UART back on this pin, and the symptom would
// be the one you notice least: an RPM reading that is quietly wrong. The
// fallback UART is therefore pinned to PD8/PD9 in platformio.ini rather than
// left on the variant default. Confirmed TIM2_CH1 on PA0 from the core's
// PeripheralPins.c for this variant.
//
// On the carrier the MAX9926's open-drain output is pulled up to 3.3 V (R28) and
// squared up by a Schmitt buffer (U3), which does not invert.
#define PIN_RPM_IN          PA0     // TIM2_CH1, AF1 — J10 pin 17, J4 SIG via U3

// ---------------------------------------------------------------------------
// 16x16 NeoMatrix (4x 8x8 WS2812 panels)
// ---------------------------------------------------------------------------
// TIM8_CH1 + DMA. 256 LEDs is ~7.7 ms of bitstream that costs the CPU nothing,
// versus the ESP32's blocking show(). TIM8 is on APB2 with DMA burst support.
//
// This was PA8 / TIM1_CH1, which does not survive USB being enabled: the USB
// device stack configures EVERY pin in the OTG_HS map, and PA8 is in it as
// USB_OTG_HS_SOF. That was workable — SOF is not needed for CDC, so claiming
// PA8 back after Serial.begin() would have held — but it left a rule that only
// bites the person who writes the matrix driver, months from now, with a
// symptom (dead matrix) that points nowhere near USB.
//
// Nothing is soldered, so the trap is not worth keeping. PC6 has no such
// caveat: TIM8's complementary outputs land on PA5/PA7, both free, so there is
// no "as long as nobody enables it" attached to this choice either.
//
// PC6 is also SDMMC1_D6, which only matters in 8-bit mode. The SD block below
// is 4-bit.
//
// U1 on the carrier shifts this to the matrix supply (VLED) and does not invert.
// It takes its power from VLED on J6, so no matrix supply means no data out.
#define PIN_MATRIX_DATA     PC6     // TIM8_CH1, AF3 — J11 pin 32, J6 DATA via U1


// ---------------------------------------------------------------------------
// Inputs — distinct pin numbers, as the presses are EXTI (see note 1 at top)
// ---------------------------------------------------------------------------
// The whole point of the migration: a paddle press raises an interrupt and is
// timestamped immediately. It cannot be missed by a busy main loop, which is
// exactly how presses were being lost on the ESP32's polled edge detect.
// All active LOW, with a 10k pull-up to 3.3 V on the carrier.
//
// These were PB4-PB8. PB4 and PB6 belong to the core board's own flash chips,
// and PB8/PB9 are now the I2C pins on J9, so the carrier moved all five.
#define PIN_SHIFT_UP        PC4     // EXTI4 — J10 pin 25, J2 UP
#define PIN_SHIFT_DOWN      PC5     // EXTI5 — J10 pin 26, J2 DN
#define PIN_NEUTRAL         PB0     // EXTI0 — J10 pin 27, J2 NEU
#define PIN_MANUAL_MODE     PB1     // real toggle switch, not a long-press: read as a level — J10 pin 28, J2 MAN
#define PIN_LOG_MARK        PE7     // EXTI7 — J10 pin 30, J3 LOG, stamp a marker into the SD log

// ARM/SAFE. The carrier wires this switch to J3 with the same pull-up and filter
// as the others, but NOTHING READS IT: the firmware dropped the switch and gates
// settings changes on the engine being stopped instead (see serial_cli.cpp). As
// it stands, flicking it does nothing. It must not be relied on in the pits.
#define PIN_ARM_SAFE        PB10    // not read — J10 pin 39, J3 ARM

#define PIN_USER_BTN        PC13    // WeAct onboard button, active LOW


// ---------------------------------------------------------------------------
// Onboard 0.96" ST7735 status LCD (160x80) — fixed by the WeAct board
// ---------------------------------------------------------------------------
// Software SPI on its own pins, as in the transmitter node: at a few Hz of text
// the bit-bang cost is negligible and it can never contend with another bus.
// Diagnostics only — the rider reads the NeoMatrix, not this.
//
// SETTLED. These are not a proposal: the same five pins drive the same panel on
// stm32h723_transmitter_node, on this same board, and that display works. The
// driver here was lifted from it. Nothing to check against a schematic.
#define PIN_LCD_BLK         PE10    // active low (P-FET switch)
#define PIN_LCD_CS          PE11
#define PIN_LCD_SCK         PE12
#define PIN_LCD_DC          PE13
#define PIN_LCD_MOSI        PE14    // panel RST tied to NRST


// ---------------------------------------------------------------------------
// SD logging — SDMMC1, 4-bit
// ---------------------------------------------------------------------------
// Fixed peripheral pins — SDMMC1 has little choice about where it lands, and
// this set is confirmed valid for the peripheral in the core's PeripheralPins.c
// for this variant.
//
// Proven: sd_log.cpp mounts the onboard card and writes to it on these pins.
//
// The rule: writes go to a RAM ring and flush when idle. Never touch the card
// inside a shift.
#define PIN_SD_D0           PC8
#define PIN_SD_D1           PC9
#define PIN_SD_D2           PC10
#define PIN_SD_D3           PC11
#define PIN_SD_CK           PC12
#define PIN_SD_CMD          PD2

// ---------------------------------------------------------------------------
// USB CDC — the serial console (serial_cli.cpp)
// ---------------------------------------------------------------------------
// H72x/H73x has no OTG_FS; the single USB peripheral is OTG_HS driven from its
// internal full-speed PHY, which is what puts D-/D+ on PA11/PA12. Enabled by
// the four USB flags in platformio.ini, which also reserve PA9 (VBUS) and
// PA10 (ID) — leave both free.
//
// The node is powered by the bike, so nothing here should draw from the host's
// VBUS or feed back into it. VBUS sensing is off by default in this core, so a
// data-only connection is the intended wiring.
//
// Fallback console, for a build with USB disabled: USART3 on PD8/PD9, pinned
// in platformio.ini. The variant would otherwise default to UART4 on PA0/PA1
// and put a UART on the RPM counter's pin. These two come out on J7, so it gives
// bring-up a second port that does not depend on USB enumerating at all. It was
// PD5/PD6, which the carrier does not bring out.
#define PIN_SERIAL_FALLBACK_TX  PD8     // USART3_TX, AF7 — J7 pin 5
#define PIN_SERIAL_FALLBACK_RX  PD9     // USART3_RX, AF7 — J7 pin 6
#define PIN_USB_DM          PA11
#define PIN_USB_DP          PA12


// ---------------------------------------------------------------------------
// Expansion headers J7, J8, J9 — nothing uses these yet
// ---------------------------------------------------------------------------
// Bare 3.3 V pins with no protection: for a module mounted next to the board,
// not for a loom. PD8/PD9 on J7 are the fallback console above.
//
// EXTI: PB14 and PD14 share line 14, PB15 and PD15 share line 15, PB8 and PD8
// line 8, PB9 and PD9 line 9. Only one pin of each pair can be an interrupt.
#define PIN_EXP_ADC0        PC0     // J8 pin 2, ADC123_INP10
#define PIN_EXP_ADC1        PC1     // J8 pin 3, ADC123_INP11
#define PIN_EXP_SCL         PB8     // J9 pin 3, I2C1_SCL, 4k7 pull-up on the core board
#define PIN_EXP_SDA         PB9     // J9 pin 4, I2C1_SDA, 4k7 pull-up on the core board
#define PIN_EXP_IO1         PD14    // J7 pin 1, TIM4_CH3
#define PIN_EXP_IO2         PD15    // J7 pin 2, TIM4_CH4
#define PIN_EXP_UART1_TX    PB14    // J7 pin 7, USART1_TX or SPI2_MISO
#define PIN_EXP_UART1_RX    PB15    // J7 pin 8, USART1_RX or SPI2_MOSI
