#pragma once
#include <stdint.h>
#include <stdbool.h>

// Engine speed from the MAX9926's pulses on PIN_RPM_IN.
//
// TIM2 stamps every rising edge with a 1 us hardware timestamp (rpm_capture.cpp),
// and the handler passes it to rpm_edge(). Everything else in this file is plain
// logic and runs in the PC tests.
//
// The ESP32 node counted pulses in 100 ms windows. That smooths a noise pulse in
// rather than refusing it, and the reading trails the engine by several hundred ms.
// Timing each tooth allows both to be better:
//
//   - A pulse less than about two thirds of a tooth after the last one is not a tooth.
//     The ESP32's PCNT ignored pulses under 10 us; TIM2's own filter only reaches
//     3.8 us, so this check does the rest, and does more: at 9000 rpm it is blind for
//     360 us of every 556.
//   - If noise lands later than that and is taken for a tooth, the real one behind
//     it is refused instead, so the count over a turn still comes out right.
//   - A tooth that goes missing leaves a gap of two or three teeth, and is counted
//     as that many.
//
// The reading covers the last full turn, 7 ms at 9000 rpm. Above cranking speed it
// leaves out the longest and shortest teeth, which are the intervals that noise has
// stretched or cut short.
//
// It never reads zero because the loop was busy. That was the ESP32's false zero:
// here the handler does the timing, and a stalled loop only reads the answer late.

// Pulses per crankshaft turn, as on the ESP32 node. If the reading is a steady
// multiple out against the bike's own tacho, this is the number to change.
#define RPM_TEETH           12

#define RPM_LIMIT           16000   // edges closer together than this allows are noise
#define RPM_HOLD_MS         300     // signal gone this long: the reading goes to 0
#define RPM_RUNNING         500     // the engine counts as running from here up ...
#define RPM_STOPPED_MS      2000    // ... until it has been below for this long

typedef struct {
    uint32_t teeth;         // edges taken as teeth
    uint32_t noise;         // edges refused — climbing with the engine off is pickup
    uint32_t missed;        // teeth that never came, filled in from the gap
    uint32_t relocks;       // lost track of the teeth with the engine turning
    uint32_t drops;         // reading fell to 0 from a running engine — should stay 0
    uint32_t toothUs;       // last tooth period
    bool     locked;        // following the teeth now
} RpmStats;

// Start the timer. rpm_capture.cpp; not part of the PC tests.
void rpm_init();

// One edge, at a free-running microsecond count that may wrap. From the handler.
void rpm_edge(uint32_t us);

// Call every loop pass, before reading rpm().
void rpm_tick();

uint16_t rpm();

// True from RPM_RUNNING up, and for RPM_STOPPED_MS after it was last there. It is
// what holds `cal save` back, so it errs towards "running". It cannot help with a
// broken wire: with no pulses at all the engine looks stopped.
bool rpm_engine_running();

// True once for each drop, with the reading it fell from. For the SD log.
bool rpm_take_drop(uint16_t *from);

void rpm_stats(RpmStats *out);
void rpm_clear_counters();
