#pragma once
#include <stdint.h>
#include <stdbool.h>

// FDCAN1 on PIN_CAN_RX/PIN_CAN_TX (PD0/PD1), 500 kbit/s classic, 29-bit extended IDs.
//
// Bit timing, filter setup and the data[0]=seq / data[1]=status payload
// convention are lifted verbatim from stm32h723_transmitter_node — same board,
// same bus, already proven against the rear node.
//
// Nothing here blocks: TX queues into the hardware FIFO and returns, RX drains
// whatever has arrived. There is no wait-for-ACK anywhere in the shift path.
//
// The clutch servo is NOT on this bus — it has its own controller, see
// servo_can.h and the SERVO CAN section of pins.h.

// FDCAN1 and FDCAN2 share one 10 KB message RAM. FDCAN1 sits at offset 0 and
// occupies this many 32-bit words; FDCAN2 must start at or after it. The
// arithmetic is spelled out beside the Init struct in can_main.cpp — if the
// filter, buffer or FIFO element counts there change, this changes with them.
#define CAN_MAIN_MSG_RAM_WORDS   172

bool can_init();

// Route an RX/TX pin pair (Arduino pin numbers from pins.h) to an FDCAN
// instance, taking the alternate function from the core's PeripheralPins table
// rather than hard-coding it. Returns false if either pin cannot carry that
// instance — so a pins.h edit that picks a wrong pin fails init instead of
// silently driving a dead pair. Shared by can_main.cpp and servo_can.cpp.
bool can_pins_init(uint32_t rxPin, uint32_t txPin, void *instance);

// Drain the RX FIFO. Call every loop.
void can_poll();

// Periodic traffic (heartbeat, RPM broadcast). Call every loop; self-rates.
void can_tick(uint16_t rpm, bool manualMode);

// --- Commands to the rear node (it owns the relays and the ignition cut) ---
// A shift command that cannot get out within 20 ms is withdrawn, never sent late.
void can_send_shift_up(uint16_t shiftMs, uint16_t ignCutMs, uint8_t targetGear);
void can_send_shift_down(uint16_t shiftMs, uint8_t targetGear);
void can_send_shift_stack(uint8_t targetGear);

// --- Rear node state ---
uint8_t  can_gear();            // GEAR_UNKNOWN until the rear node reports
bool     can_gear_valid();      // false once the report goes stale
uint32_t can_gear_age_ms();
uint32_t can_gear_reports();    // the regular ones, ten a second: how many have come in

// True once, when the rear node has reported that the last shift sent is over: the
// gear the box was in then (GEAR_UNKNOWN or GEAR_BETWEEN if the switch did not say).
bool     can_take_shift_report(uint8_t *gear);

uint32_t can_rx_count();
bool     can_bus_live();        // heard at least one frame — the bus is up and ACKing
uint32_t can_bus_off_count();
uint32_t can_shifts_withdrawn();
