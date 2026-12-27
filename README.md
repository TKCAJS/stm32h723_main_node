# T89 main node — STM32H723VGT6

Replacement for the ESP32-S3 main node. Bench/bring-up stage. The pin map in
`include/pins.h` matches the main node carrier PCB, rev U, so changing a pin there means
changing the board. The KiCad files are in [`hardware/`](hardware/README.md).

## Why move

Two separate reasons, worth keeping distinct because they need different fixes.

**Interference.** `MAX9926_EMI_notes.md` in the T89 repo records RPM dropping to zero
*in step with WiFi TX*. The dominant RF aggressor was the main node's own radio, sitting
next to the VR front end. This node has no radio at all, and the display node's radio
moves to the other end of the bike.

**Blocking.** The paddles went unresponsive at high revs because a blocking I2C read sat
in `loop()` next to a *polled* paddle edge-detect: a press that began and ended inside a
stall was never seen. That is an architecture bug, and an STM32 would have reproduced it
faithfully. It is fixed here by construction — paddles are EXTI interrupts, timestamped
in the handler.

## The rule

Nothing in `loop()` may block. No bus wait, no `delay()`, no retry loop. Where a
peripheral could stall, it gets DMA, a hardware counter, or a free-running conversion.
`maxLoopUs` on the status LCD is the check: low hundreds of microseconds, and `drop`
must never leave 0.

## Pin map

Full detail and rationale in `include/pins.h`. Summary:

| Function | Pins | Notes |
|---|---|---|
| FDCAN1 — bike bus | PD0 RX / PD1 TX | same as `stm32h723_transmitter_node`, 500k classic |
| FDCAN2 — servo bus | **PB12 RX / PB13 TX** | clutch servo only, 250k classic |
| Paddle halls | PA2 / PA3 | ADC2, single-ended — the only analog left |
| RPM | PA0 | TIM2 input capture, one timestamp per tooth |
| NeoMatrix | **PC6** | TIM8_CH1 + DMA — moved off PA8, which USB claims |
| Paddles/switches | PC4, PC5, PB0, PB1, PE7 | EXTI, distinct pin numbers, active LOW |
| ARM/SAFE | PB10 | wired on the carrier, not read by the firmware |
| Expansion | PC0/PC1, PB8/PB9, PD14/PD15, PB14/PB15 | carrier headers J7–J9, unused |
| Status LCD | PE10–PE14 | onboard ST7735, fixed by the board |
| SD | PC8–PC12, PD2 | SDMMC1 4-bit |
| USB CDC | PA11 / PA12 | calibration link (the console also runs on a UART) |

### Replacing the ADS1115 — and then the whole analog path

First pass kept the measurement and dropped the bus: ADC1 read the servo's feedback
pot **differentially** (PC0/PC1) against the servo's own ground, 16-bit and 64×
oversampled, free-running so a read could not block. That was the right answer while
the actuator was a hobby servo with a pot and three wires.

The actuator is now a **Wingxine ASMG-MD** on native CAN, so the analog path is gone
entirely rather than improved:

- **No PWM out.** Position is a `0x01` frame carrying target and travel speed.
- **No feedback in.** The servo reports its own position, in counts, in reply to a
  `0x07` poll — along with present current, which the pot never offered.
- **No divider, no feedback conductor, no ADS1115, no `clutchVoltage`.** PC0/PC1 and
  PA6 come out of the loom. PC0/PC1 are spare on carrier header J8.

What the differential read was buying — rejection of ground bounce across the loom —
is not needed by a number that was never analog on the wire. What it could never buy
is the distinction the CAN path gets for free: **steady and dead now look different.**
A stuck ADC reading and a clutch holding still were the same number. A servo that has
stopped answering is visible as such, and every predicate in `clutch.h` answers false
while the feedback is stale rather than deciding on a position nobody confirmed.

### Why the servo gets its own controller

FDCAN2, not a second address on the bike bus. Three reasons, in order of weight:

1. **Rate.** Clutch telemetry is request/reply at 50 Hz — two frames per poll, all
   day, of interest to exactly one node.
2. **Bit rate.** The servo ships at 250 kbit/s. The bike bus is 500 kbit/s and is not
   being re-rated to suit one actuator.
3. **Blast radius.** The servo's arbitration IDs are the manufacturer's
   (`0x18EF0201`, J1939-shaped) and sit outside `can_ids.h` entirely. A confused
   servo cannot talk over a gear report it cannot see.

The transport is a port of `ServoBus.cpp` from `esp32_T89Display_cansniff` — the
touchscreen sniffer that proved the protocol on the bench. The frame codec
(`lib/asmg_servo/asmg_md_can.h`) is that project's file byte for byte, so a
correction found on the bench is a correction here, in one place. Its `[VERIFY]`
items — reply arbitration ID, 16-bit word order, what the `0xFD` reply actually
carries — are still bench questions; the console below can settle each one on the
real node, and the acceptance filter is left fully open so a wrong assumption shows
up as an odd ID rather than as silence.

Two deliberate differences from the bench tool. A position command **jumps the poll
queue**: the sniffer sent nothing while a reply was outstanding, which is right for a
diagnostic and wrong for a clutch — it would put a stall of up to a reply timeout
back into the shift path. And the last target is **repeated every 50 ms**: a position
frame is sent once and never acknowledged, so a lost one would leave the clutch where
it was.

### Two triggers, carried across intact

Every clutch decision on the ESP32 node was a comparison against a captured voltage:

```
clutchPulled      = (clutchVoltage <  clutchDisengageV)
clutchJustEngaged = (clutchVoltage >= clutchDisengageV && clutchVoltage <= clutchJustEngagedV)
```

Both survive in `clutch.h` as `clutch_disengaged()` and `clutch_just_engaged()`, with
the same meaning. Only the quantity changed, from divided volts to servo counts.

The gearbox asks a stricter question, `clutch_confirmed_pulled()`: past the same
trigger on a reading at most 30 ms old, with one before it to show that the clutch is
not on its way back out, and both asked for *after* the shift was. For the other two a
reading up to 200 ms old still counts as fresh.

The **inversion did not survive, on purpose.** The old feedback ran backwards —
pulling drove the voltage down — and that fact was written into every comparison in
the codebase. Which way the servo's counts run depends on how the arm is mounted, so
direction is derived from the calibration instead: whichever of `engaged`/`disengaged`
is numerically larger defines "toward disengaged" for every threshold test.

## Confirm before wiring

The package-level questions are now answered — every peripheral assignment has been
checked against `PeripheralPins.c` for this exact variant in the Arduino core, which
is generated from ST's package data. See the table at the end of `GPIO_MAP.md`.

The **LCD pins are settled** — the same five drive the same panel on
`stm32h723_transmitter_node`, on this same board, and that display works. The **SD set
works**: `sd_log.cpp` mounts the onboard card and writes to it on these pins.

What genuinely remains is wiring, not pin choice:

- The servo bus has its own transceiver and split 120 Ω termination on the carrier. It is
  a second bus, not a stub off the first. The far end still needs its own 120 Ω.
- The paddles need capturing again on the carrier, because its hall inputs go through a
  divider.
- USB is data-only: the node is bike-powered, so nothing should draw from the host's
  VBUS or feed back into it.
- The `[VERIFY]` items in `asmg_md_can.h` — reply arbitration ID and 16-bit word order
  — are bench questions the console settles on the real node, not desk work.

## State

Implemented: pin map, EXTI input capture with debounce and a timestamped event queue,
FDCAN1 to the rear node, FDCAN2 to the clutch servo with the polled position engine,
the clutch position/trigger layer, calibration in flash, ADC2 halls, the serial
console, diagnostic LCD, loop-time watchdog.

**Gearbox state machine — ported** (`gearbox.h`) from
`src/main_node/GearboxStateMachine.*`: the states, the transition table and the stacked
downshifts. Unlike that one, it does not assume that every shift lands. It passes the
tests below; it has not run on hardware yet.

- **The box never leaves neutral for 1st or 2nd before the clutch is confirmed in.**
  With the engine running that breaks the gearbox, and a dead rpm signal looks just like
  a stopped engine, so it holds always, in manual mode too. `_mayBe` keeps every position the box *could* be
  in: a shift adds everywhere it may end, and only a report made after it narrows that
  down. The first reports after a loose plug do not: the rear node had been holding
  them back. While neutral is one of the positions, a press waits up to 1 s for the
  driver's clutch, which is then held in until the rear node says where the box went
  (at most 500 ms).
- **The clutch position lets a shift go; the timers only give up.** A clutch not
  confirmed pulled within 500 ms aborts the downshift. A shift not confirmed within
  500 ms has failed, and the gear switch is believed again.
- **Every press counts.** The rear node ignores a command until it is done with the last
  one, about 0.25 s, so quick presses are kept here: downs stack, ups queue. A down
  takes back one waiting up; an up cancels all the waiting downs.
- **Between stacked downshifts the clutch goes back only to the bite point.** On the
  ESP32 that was a voltage, so the servo was walked out a step at a time; it is a
  position now, so it is commanded directly.
- **Manual mode** sends raw 100 ms pulses as `ManualMode.h` did. One is refused while
  the rear node is busy, or if it could take the box out of neutral or through it from
  2nd to 1st with the clutch out.

A shift command that cannot get onto the bus within 20 ms is withdrawn, so a loose plug
cannot make it fire on reconnect. Each one carries a number (`data[7]`), and the rear
node sends it back when that shift is over (`data[6]` of `CAN_REAR_ACK_COMPLETE`), so the
report on an earlier shift cannot pass for this one's. The console's `gb` shows state,
counters and the last 16 transitions; `status` counts withdrawn shifts and bus-offs.

**Paddle → clutch response — ported** (`paddle.h`) from `HallSensorControl.h`: the
linear / log / exp / smooth / power curves and the piecewise bite-zone map with its
rounded corners, checked on the host against the ESP32's own formulas. The paddle
drives the clutch while the gearbox is idle or waiting for it; the state machine owns it
during a shift; manual mode is a straight map over the calibrated travel. Either paddle
works the clutch (the further-pulled wins). Its settings live in the same calibration blob as
the clutch (`cal`, `cal capture`, `cal set`, one `cal save`):

- `paddle_l_idle` / `paddle_l_pulled` / `paddle_r_idle` / `paddle_r_pulled` — capture
  each with the paddle held there. Setting a paddle's idle equal to its pulled switches
  that paddle off, for a bench with one wired.
- `curve` (`linear|log|exp|smooth|power|piecewise`), `strength` (×100, 10–500).
- `pw_paddle_start/end` (capture from the paddle), `pw_clutch_start/end` (capture from
  the servo) and `pw_blend` — 0..10000 of paddle travel and of clutch travel, so
  recapturing either end of travel never invalidates the zone.

A hall reading well outside its paddle's calibrated range (a disconnected sensor) is
treated as idle, never as pulled, and counted (`paddle`). The console's `pos`, `nudge`
and `pull` take the clutch off the paddle until `release` or `paddle on`. The
calibration layout changed (version 2), so anything saved before this loads as
defaults.

Shift timings are in the same blob (version 3, so anything saved before this also
loads as defaults): `shift_up_ms`, `shift_down_ms`, `neutral_up_ms`, `neutral_down_ms`
(1–499, below the state machine's 500 ms shift timeout) and `ign_cut_ms` (0–499).
Defaults are the ESP32 node's: 150/150/40/40 and a 30 ms cut. `cal set` only.

**SD session log — mounts and writes on the node** (`sd_log.h`, `shift_log.h`). The file has
not yet been read back on a PC, and no real shift has been logged. One
CSV file per boot on the onboard microSD, `T89_0001.CSV` upward: a `BOOT` line, a
`SHIFT` line per shift (from, to, rpm, time in ms, kind, ok) and a `MARK` line per press
of the log-mark button. A shift is timed as the ESP32 `ShiftLogger` did, from the moment
the state machine starts it until the rear node reports the gear, but it is only called
failed after 1000 ms: the ESP32's 300 ms cut-off sat inside the range real downshifts
take, so slow but good shifts were logged as "300, failed".
`shifts` on the console shows totals and the last 16; `sd` shows the file, bytes written
and the worst write time; `mark` writes a test line.

Lines queue in RAM and reach the card only while the gearbox is idle, one sector at a
time. A write still stalls the loop for as long as the card takes — a paddle press in
that window is queued, not lost, but acted on late — so the worst write time in `sd` is
the number that says whether a card is fit to ride with. The SD library's own waits on
the card have no time limit; `sd_log.cpp` bounds them at 500 ms, so a card that dies
mid-ride costs one stall of about a second and the rest of the log, not the node.

**Engine speed — written, not yet tried on an engine** (`rpm.h`). TIM2 stamps every pulse
from the MAX9926 in hardware and the reading covers the last full turn, 12 teeth. The
ESP32 counted pulses in 100 ms windows instead.

- A pulse that comes too soon after the last tooth is refused; a tooth that never comes is
  filled in from the gap. Simulated ignition noise at two sparks a turn moves the reading
  by less than 1 %.
- It needs two clean turns to start reading, so stray pulses on a stopped engine hardly
  ever show as rpm: in simulation at most a flicker below about 1300 rpm, under 0.5 % of
  the time, at up to 200 strays a second. From about 5000 a second they look like teeth.
- A signal lost for less than 300 ms is bridged. Longer, and the reading goes to 0 and an
  `RPMLOST` line goes into the SD log with the speed it fell from.
- A stalled loop cannot fake a zero: the handler does the timing.
- `rpm` on the console shows the counters. **`noise refused` climbing, or any `whole signal`
  losses, is wiring or interference**, and the thing to look at on the first run.

First check on the engine: compare it with the bike's own tacho at idle and at a few
thousand rpm. A steady multiple out means `RPM_TEETH` is wrong for the wheel.

Not yet: NeoMatrix driver.

**Never call `analogRead()` in this project.** It resolves most pins to ADC1 and
reconfigures whatever it finds there. Analog goes through `hall_adc.h`.

## Tests

`pio test -e native` runs the gearbox state machine, the clutch predicates, the
calibration rules, the paddle curves, the input filter and the rpm logic on the PC,
against a simulated servo, rear node, contacts, halls, flash and engine
(`test/support/sim.h`, `test/test_rpm`). It takes a few seconds and needs no board.
It does need a host `g++` on PATH; on Windows that is WinLibs MinGW-w64.

What it covers is the logic: that no downshift is ever sent before the clutch is
confirmed pulled, that a jammed servo or stale feedback aborts instead, that nothing
leaves neutral without the clutch (also after a shift that missed or stopped halfway,
with gear reports missing or held back by a loose plug, after a loop stall, and in
manual mode), quick presses, the stacked downshift sequence with the rear node
confirming early or late, the neutral paths, contact bounce and noise, and every curve
end to end in both servo directions. What it cannot cover is anything physical — bus
timing, real servo travel, the solenoids.

## Calibration UI

No radio here, so this node cannot serve the pages. The driving requirement is the pit
lane: an Android tablet, no internet.

**Built — a page over USB.** `tools/calibration.html` is one self-contained file: copy
it to the tablet or laptop and open it in Chrome straight from the file system. It
shows the live readouts and edits, captures, saves and reloads every calibration field.
Its Piecewise tab is the ESP32 node's piecewise mapping page carried over: the paddle
and clutch bite zones as two bars with draggable edges and live position markers, plus
a slider that moves the clutch directly for testing. Above them is a graph of the
selected response curve with the bite point, the downshift trigger and a live dot; the
dot is the node's own paddle position and clutch target, so it also shows up any
difference between the page's copy of the curve maths and the firmware's.

- On Android it uses **WebUSB**. Checked on a Lenovo M10 with Chrome 154: a page opened
  from a file is a secure context, and WebUSB claims the node's CDC interface and
  exchanges data both ways. Tablet in USB host mode (OTG cable), node as the device.
- On a desktop it uses **Web Serial**, because the OS serial driver owns the port there
  and WebUSB cannot claim it.
- `tools/usb_probe.html` is the check to run first on a new tablet: it reports what the
  browser offers and tries each route.

The page talks to the console's machine protocol — lines starting with `@`, described
at the top of that section in `src/serial_cli.cpp`. Requests are not echoed and every
reply line starts with `@`, so it shares the port with the typed commands below and
goes through the same validation.

The node is bike-powered, so the connection is data-only: nothing should draw from the
tablet's VBUS or feed back into it. VBUS sensing is off in this build, which is what
makes that wiring legal.

**Planned — through the display node.** `P4Display_node`'s `PitServer.cpp`
serves `VIEWER_HTML` from PROGMEM over the SoftAP the C6 brings up. The calibration pages
belong there, next to the viewer page, with the dash proxying get/set to this node over
CAN. Tablet joins the AP, browses to the dash. No internet, no USB, works on Android.

`CAN_MAIN_CFG_REQ` (MSGTYPE 0x40) is already reserved for this. A key/value protocol fits
an 8-byte frame: `[seq][status][key:2][value:4]`, with the key table in a shared header so
the dash and this node cannot disagree about the meaning of a parameter.

Two rules for that channel:
- **Edits work with the engine running** — bite points are found that way — but the
  write to flash waits for the engine to stop, because the erase stalls the core.
- Values live in this node's own flash. The dash is an editor, never the source of truth —
  the node must run standalone with the dash unplugged.

None of that is written yet: the message type is reserved in `can_ids.h` and nothing
handles it.

**A terminal app also works** (e.g. Kai Morich's *Serial USB Terminal* on Android),
115200 8N1, **local echo off** — the node echoes. Every typed command below.

**Always available.** A plain text command set on the serial port —
`src/serial_cli.cpp`. This is the web interface's replacement, not a stopgap: there is
no server on this node and there never will be, so every knob `WebInterface.h` had is
here, plus the sniffer's bench controls, because settling the servo protocol has to
stay repeatable on the real node.

`Serial` is USB CDC on PA11/PA12, set by four flags in `platformio.ini`. Not a
preference: the generic H723ZG variant defaults `Serial` to UART4 on **PA0**, which is
`PIN_RPM_IN`. H72x/H73x has no OTG_FS, so the peripheral is OTG_HS on its internal FS
PHY (`USE_USB_HS` + `USE_USB_HS_IN_FS`). The 48 MHz clock needs no work — the
variant's `SystemClock_Config` already enables HSI48, selects it for USB and trims it
with CRS. The console does not block: input is drained a bounded
number of bytes per pass, output goes into a ring emptied only as fast as the port
will take it without waiting. Under pressure it drops **whole lines** and counts them
— a half-written line is worse than a missing one, and a console is never allowed to
be the thing that stalls `loop()`.

```
status              full health dump: both buses, clutch, loop time
rpm                 engine speed, noise refused, dropouts
mon [ms|off]        one live line, streaming
trace on|off        raw servo-bus frames — ms, direction, ID, 8 bytes

poll on|off         position polling (ON at boot: it is the only position sense)
pollms <ms>         poll period          pollcmd 2|7   0x02 pos+cmdpos, 0x07 pos+current
addr <n> / adopt    servo payload address, or take it from the last readid reply
endian be|le        16-bit word order at runtime
readid readpid readcfg      one-shot reads          clear   zero the counters

pos <counts> [spd]  raw position, NOT clamped by calibration
nudge <+/-delta>    relative, clamped to calibrated travel
pull <percent>      0 = engaged, 100 = disengaged
release             command the engaged limit

cal                        show it, alongside the live position
cal capture <field>        name the CURRENT position: engaged|disengaged|trigger|bite
cal set <field> <value>    engaged|disengaged|trigger|bite|speed
cal save | load | defaults
```

`cal capture` is the direct equivalent of the web page's "capture live voltage as the
threshold" buttons: drive the clutch to the point that matters, then name it. Values
are rejected rather than clamped, and a single field is validated against the whole
struct — firmware is the authority, exactly as `calValidate()` was on the ESP32.

`pos` is deliberately the one command that ignores the calibrated travel. Finding a
worn clutch's real stop means going outside the current limits to look for it; `nudge`
and `pull` stay inside them.

Two rules, enforced not just documented:

- **`cal save` never runs with the engine running** (`rpm_engine_running()`: 500 rpm
  and up, and for 2 s after): it is queued and written once the engine has stopped. If the
  rpm signal is dead the node cannot tell, so do not save with the engine running. Everything else — `pos`, `pull`,
  `cal capture`, `cal set` — works with the engine running, which is how bite points
  are found.
- **Values live in this node's own flash** (`cal_store.cpp`, last 128 KB sector).
  `cal save` erases that sector, which stalls the core for the best part of a second
  on a single-bank part — the one place this firmware knowingly breaks its own rule,
  which is why it only ever runs with the engine stopped and never from a control path.

Destructive servo commands — save centre `0x08`, set bitrate `0x09`, set ID `0xFE`,
factory reset `0xFC` — are unreachable from the console, the same line the sniffer
drew.

### Bench sequence on the real node

The sniffer's bring-up list, minus the steps it already answered:

1. `poll off`, then `readid` → `status` shows the reply's arbitration ID. If it is not
   `kReplyCanIdAssumed`, fix that constant in `asmg_md_can.h` (and in the sniffer).
2. `adopt`, or `addr 0x00`.
3. `pos 256 1280` — a small move means big-endian is right. A lunge toward half scale
   means `endian le`; retest, then bake the answer into `ASMG_WORD_BIG_ENDIAN`.
4. `poll on`, `mon` — nudge to each mechanical stop with the arm **disconnected**, and
   `cal capture engaged` / `cal capture disengaged` at them.
5. Reconnect, find the bite point and the downshift gate by feel: `cal capture bite`,
   `cal capture trigger`. Then `cal save`.
6. Watch `status` over a few thousand polls — `latency max` and `timeouts` are the two
   numbers that say whether this bus is trustworthy inside a shift.

### Before it shifts a real gearbox

1. Flash both nodes, never just this one. An older rear node redraws its display in the
   middle of a shift, and the 40 ms neutral stroke then runs on through neutral into 1st
   or 2nd. The ESP32 main node must be off the bus: it would send shifts too, and its
   manual mode checks no clutch.
2. `status` while the clutch goes over its full travel: the reported position must follow
   it. Every shift that needs the clutch goes on that number.
3. `cal capture trigger` where the clutch really lets go. The default, 60 % of travel, is
   a placeholder.
4. Engine off: select neutral from 1st and from 2nd, twenty times each. It is a timed
   half stroke with the clutch out, so it must stop in neutral every time. If not, adjust
   `neutral_up_ms` / `neutral_down_ms`. The 40 ms comes from the ESP32 node, and an older
   rear node often stretched it.
5. On the bench in 4th: pull the CAN plug, press UP once, plug back in. `status` must
   count one withdrawn shift and no relay may click.
6. Time a clutch pull from `gb`, DOWNSHIFT_CLUTCH_ENGAGING to DOWNSHIFT_SHIFTING.
   `DOWNSHIFT_SERVO_TIMEOUT_MS` should be about twice that.
