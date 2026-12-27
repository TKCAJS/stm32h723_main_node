# Wiring sheet — main node carrier PCB, rev V

What each connector on the carrier goes to, and whether firmware drives it yet. Pin
choices come from `include/pins.h`, which is the source of truth; `GPIO_MAP.md` is the
short table.

J1–J6 are MX3.0 / Micro-Fit 3.0 double-row connectors. The signal names are printed on the
**underside** of the board beside each pin. Wire by those names.

**Driver column:** *yes* = firmware in this repo drives the pin today; *not yet* = wired on
the board, but no driver exists, so nothing will happen.

**J3, J4, J5 and J6 are the same 4-way connector,** so any of those plugs fits any of those
sockets. Mark both halves.

## J1 — power and main CAN, from the input board (2×3)

| Pin | Name | Core pin | Goes to | Driver |
|---|---|---|---|---|
| 1, 4 | 5V | — | input board 5 V | — |
| 2, 5 | GND | — | input board GND | — |
| 3 | RX | PD0 | transceiver RXD on the input board | yes |
| 6 | TX | PD1 | transceiver TXD on the input board | yes |

- RX and TX are 3.3 V logic, not CANH/CANL. The transceiver is on the input board, so keep
  this cable short (under about 150 mm).
- The input board has no 120 Ω. The main bus needs one at each end, fitted elsewhere.
- Main bus: 500 kbit/s.

## J2 — steering wheel (2×4)

| Pin | Name | Core pin | Goes to | Driver |
|---|---|---|---|---|
| 1 | MAN | PB1 | manual mode toggle switch | yes |
| 2 | DN | PC5 | shift down button | yes |
| 3 | HR | PA3 | right paddle hall output | yes |
| 4 | 3V3 | — | supply for the halls | — |
| 5 | GND | — | halls and switch common | — |
| 6 | NEU | PB0 | neutral button | yes |
| 7 | UP | PC4 | shift up button | yes |
| 8 | HL | PA2 | left paddle hall output | yes |

- Switches go **between the pin and GND**. The board has a 10k pull-up, 220 Ω in series, a
  filter capacitor and a TVS on each one.
- Power the halls from this connector's **3.3 V**. The board divides their outputs by 0.591,
  so 3.3 V reads as 1.95 V at the chip. Do not add a divider of your own.
- **Capture the paddles again on this board.** Values captured without the divider are
  wrong here.
- Only one paddle wired? Switch the other off:
  `cal set paddle_r_pulled <same value as paddle_r_idle>`. Then capture the wired one:
  `cal capture paddle_l_idle` at rest, `cal capture paddle_l_pulled` held fully in,
  `cal save`.

## J3 — panel switches (2×2)

| Pin | Name | Core pin | Goes to | Driver |
|---|---|---|---|---|
| 1 | NC | — | nothing | — |
| 2 | GND | — | switch common | — |
| 3 | ARM | PB10 | ARM/SAFE switch | **not read** |
| 4 | LOG | PE7 | log mark button | yes |

- **The ARM/SAFE switch does nothing at the moment.** The firmware dropped it and gates
  settings changes on the engine being stopped instead. Do not rely on it in the pits.

## J4 — RPM, from the remote MAX9926 board (2×2)

| Pin | Name | Core pin | Goes to | Driver |
|---|---|---|---|---|
| 1 | 5V | — | MAX9926 board supply | — |
| 2 | GND | — | MAX9926 board GND, and the cable shield | — |
| 3 | SIG | PA0 | MAX9926 digital output | yes |
| 4 | RTN | — | signal return, twisted with SIG | — |

- The output is open-drain and the carrier pulls it up to 3.3 V. Check that the MAX9926
  board does not also pull it up to 5 V.
- Keep the VR front end and this cable away from the coils and from any radio.

## J5 — clutch servo CAN (2×2)

| Pin | Name | Core pin | Goes to | Driver |
|---|---|---|---|---|
| 1 | NC | — | **leave empty**: the servo's 5 V output must not be connected | — |
| 2 | GND | — | servo CAN −ve | — |
| 3 | H | PB12 / PB13 through U2 | servo CANH | yes |
| 4 | L | PB12 / PB13 through U2 | servo CANL | yes |

- The transceiver and one 120 Ω termination are on the board. Check whether the servo has
  its own before adding another.
- Servo bus: 250 kbit/s, the servo's factory rate.

## J6 — NeoMatrix (2×2)

| Pin | Name | Core pin | Goes to | Driver |
|---|---|---|---|---|
| 1 | VLED | — | the matrix's own supply | — |
| 2 | GND | — | matrix GND | — |
| 3 | DATA | PC6 | matrix DIN | not yet |
| 4 | NC | — | nothing | — |

- VLED powers the level shifter only. The board does not power the matrix.
- The level shifter and the 330 Ω series resistor are on the board.

## J7, J8, J9 — expansion headers (2.54 mm)

Bare 3.3 V pins with **no protection**: for a module beside the board, not for a loom.

| Header | Pins |
|---|---|
| J7 | 1 PD14 · 2 PD15 · 3 5V · 4 3V3 · 5 PD8 · 6 PD9 · 7 PB14 · 8 PB15 · 9 GND · 10 GND |
| J8 | 1 3V3 · 2 PC0 · 3 PC1 · 4 GND |
| J9 | 1 3V3 · 2 GND · 3 PB8 (SCL) · 4 PB9 (SDA) |

- J7 pins 5 (PD8, TX) and 6 (PD9, RX) are the fallback console, in a build with the USB
  flags removed. Cross them over to a USB-UART's RX and TX.

## On the core board already — no wiring

| Pin(s) | Function | Driver |
|---|---|---|
| PE10–PE14 | 0.96" ST7735 status LCD (BLK, CS, SCK, DC, MOSI) | yes |
| PC8–PC12, PD2 | microSD slot, SDMMC1 4-bit | yes |
| PA11 / PA12 | USB-C, the console: 115200 8N1, local echo off | yes |
| PC13 | onboard user button | not yet |
| PA13 / PA14 | SWD for the ST-Link | — |

PA9 and PA10 are claimed by the USB stack. The carrier leaves them unconnected.

## Power

- The clutch servo and the matrix have their own supplies. Only their signals and ground
  come to this board.
- Once the node runs from the input board, the USB link must be data-only: don't let the
  board and the host feed each other's 5 V.
- First power-up: servo bus connected but servo unpowered. Check the LCD comes up and
  `status` answers on the console, then power the servo.
