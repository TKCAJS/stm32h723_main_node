#pragma once
// The world outside gearbox.cpp / paddle.cpp / clutch.cpp / inputs.cpp,
// simulated: a clock, a loop that can hang, a clutch servo that travels at a finite
// speed and answers one pass later, a rear node that is deaf during a shift, reports
// when it is done and holds its reports back while a plug is out, the driver's paddle
// and switch contacts, the halls and the calibration flash.
//
// Included by exactly one .cpp per test program, so the definitions live here.

#include <unity.h>
#include <Arduino.h>
#include "clutch.h"
#include "paddle.h"
#include "gearbox.h"
#include "cal_store.h"
#include "can_main.h"
#include "can_ids.h"
#include "servo_can.h"
#include "hall_adc.h"
#include "inputs.h"
#include "shift_log.h"
#include "sd_log.h"
#include <stdarg.h>
#include <stdio.h>

#define SIM_LOG_LEN 32
#define SIM_QUEUE   6           // frames the rear node holds back while it cannot send

typedef struct {
    bool     up;
    uint16_t ms;
    uint16_t ignCutMs;
    uint8_t  target;
} SimShift;

typedef enum { REPORT_CHANGE, REPORT_REGULAR, REPORT_DONE } SimReportKind;

typedef struct {
    uint8_t       gear;
    SimReportKind kind;
    int           shift;        // REPORT_DONE: which one
} SimReport;

typedef struct {
    uint32_t ms;
    uint32_t resetMs;

    // --- clutch servo ---
    uint16_t servoPos;          // where the arm is
    uint16_t servoCmd;          // where it was last told to go
    uint16_t servoNext;         // what it is told on the next pass
    bool     asked;             // a reading is on its way, taken here and then
    uint16_t askedPos;
    uint32_t askedMs;
    uint16_t servoRate;         // counts per ms; 0 = jammed
    bool     servoLink;         // false = no fresh feedback
    bool     servoMute;         // true = no new replies: the last reading stays

    // --- rear node and box ---
    uint8_t  gear;
    bool     gearValid;
    bool     rearResponds;      // false = the box never moves
    int      boxStopsAt;        // where the next shift really ends, -1 = where it should
    uint16_t rearConfirmMs;     // command -> new gear reported
    bool     confirmPending;
    uint8_t  confirmGear;
    uint32_t confirmAt;
    uint32_t gearMs;            // when the gear was last reported as a matter of routine
    uint8_t  gearSeen;

    int       reportsPerMs;     // that get through; 0 = a plug is out
    SimReport queue[SIM_QUEUE];
    int       queued;
    uint8_t   gearHeard;        // the last one that arrived
    uint32_t  heardMs;
    uint32_t  heardCount;       // regular ones

    bool     rearBusy;          // cut, pulse and 100 ms of settling: deaf
    uint32_t rearFreeAt;
    int      rearIgnored;       // commands lost that way — must stay 0
    bool     rearSilent;        // its report on a finished shift never arrives
    int      rearShift;         // the one it is busy with, or was last
    bool     reportWaiting;
    uint8_t  reportGear;

    SimShift shifts[SIM_LOG_LEN];
    int      shiftCount;
    uint8_t  stacks[SIM_LOG_LEN];
    int      stackCount;

    uint16_t hallLeft, hallRight;
    bool     manual;
    uint16_t rpm;

    uint8_t  flash[128];
    uint32_t flashLen;          // 0 = nothing stored

    char     lastLogLine[128];  // what would have gone to the SD card
    int      logLines;
} Sim;

static Sim sim;
static ServoStatus _simServo;               // the last reading
static bool  _simClosed[SIM_PINS];          // contacts and their handlers outlive a sim_reset()
static void (*_simHandler[SIM_PINS])(void);

// ---- what the firmware calls -------------------------------------------------

uint32_t millis() { return sim.ms; }

int  digitalRead(uint32_t pin) { return _simClosed[pin] ? LOW : HIGH; }
void attachInterrupt(uint32_t pin, void (*handler)(void), int) { _simHandler[pin] = handler; }

const ServoStatus *servo_status() { return &_simServo; }
uint16_t servo_position() { return _simServo.position; }
bool     servo_link_ok()  { return sim.servoLink && sim.ms - _simServo.positionMs < SERVO_STALE_MS; }
void     servo_command_position(uint16_t counts, uint16_t) { sim.servoNext = counts; }

void sd_log_line(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(sim.lastLogLine, sizeof(sim.lastLogLine), fmt, ap);
    va_end(ap);
    sim.logLines++;
}

uint16_t hall_read_left()  { return sim.hallLeft; }
uint16_t hall_read_right() { return sim.hallRight; }

bool cal_store_read(void *blob, uint32_t len) {
    if (sim.flashLen != len) return false;
    memcpy(blob, sim.flash, len);
    return true;
}

bool cal_store_write(const void *blob, uint32_t len) {
    if (len > sizeof(sim.flash)) return false;
    memcpy(sim.flash, blob, len);
    sim.flashLen = len;
    return true;
}

// One stroke along 1 N 2 3 4 5 6, past neutral when it does not start there.
static uint8_t _simStroke(uint8_t gear, bool up) {
    if (gear == 0) return up ? 2 : 1;
    return up ? min(gear + 1, 6) : max(gear - 1, 1);
}

static void _simShift(bool up, uint16_t ms, uint16_t ignCutMs, uint8_t target) {
    if (sim.shiftCount < SIM_LOG_LEN) sim.shifts[sim.shiftCount] = { up, ms, ignCutMs, target };
    sim.shiftCount++;
    if (sim.reportsPerMs == 0) return;      // plug out: withdrawn, the rear node never gets it
    if (sim.rearBusy) {
        sim.rearIgnored++;
        return;
    }
    sim.rearBusy   = true;
    sim.rearFreeAt = sim.ms + ignCutMs + ms + 100;
    sim.rearShift  = sim.shiftCount;
    if (!sim.rearResponds) return;
    sim.confirmPending = true;
    sim.confirmGear    = sim.boxStopsAt >= 0    ? (uint8_t)sim.boxStopsAt
                       : target != GEAR_UNKNOWN ? target : _simStroke(sim.gear, up);
    sim.confirmAt      = sim.ms + sim.rearConfirmMs;
}

void can_send_shift_up(uint16_t ms, uint16_t ignCutMs, uint8_t target) { _simShift(true, ms, ignCutMs, target); }
void can_send_shift_down(uint16_t ms, uint8_t target)                  { _simShift(false, ms, 0, target); }
void can_send_shift_stack(uint8_t target) {
    if (sim.stackCount < SIM_LOG_LEN) sim.stacks[sim.stackCount] = target;
    sim.stackCount++;
}

uint8_t  can_gear()         { return sim.gearHeard; }
bool     can_gear_valid()   { return sim.gearValid && sim.ms - sim.heardMs < 1000; }
uint32_t can_gear_reports() { return sim.heardCount; }
bool     can_take_shift_report(uint8_t *gear) {
    if (!sim.reportWaiting) return false;
    sim.reportWaiting = false;
    *gear = sim.reportGear;
    return true;
}

// The rear node's frames leave in the order they were made. With the queue full a
// new one is dropped, not an old one.
static void _simSend(SimReportKind kind) {
    if (sim.queued < SIM_QUEUE) sim.queue[sim.queued++] = { sim.gear, kind, sim.rearShift };
}

// A reading comes in.
static void sim_reading(uint16_t counts, uint32_t askedMs) {
    _simServo.positionBefore   = _simServo.position;
    _simServo.positionBeforeMs = _simServo.positionMs;
    _simServo.position         = counts;
    _simServo.positionMs       = askedMs;
}

// One pass of the servo bus: last pass's reading comes in, the newest target goes
// out, and the position is asked for again.
static void _simServoPoll() {
    if (sim.asked && !sim.servoMute) sim_reading(sim.askedPos, sim.askedMs);
    sim.servoCmd = sim.servoNext;
    sim.asked    = true;
    sim.askedPos = sim.servoPos;
    sim.askedMs  = sim.ms;
}

static void _simReceive() {
    for (int n = 0; n < sim.reportsPerMs && sim.queued > 0; n++) {
        const SimReport r = sim.queue[0];
        memmove(sim.queue, sim.queue + 1, --sim.queued * sizeof(SimReport));
        sim.gearHeard = r.gear;
        sim.heardMs   = sim.ms;
        if (r.kind == REPORT_REGULAR) sim.heardCount++;
        if (r.kind == REPORT_DONE && r.shift == sim.shiftCount) {
            sim.reportWaiting = true;
            sim.reportGear    = r.gear;
        }
    }
}

// ---- what the tests call -----------------------------------------------------

// The driver's left paddle: pulled in, or let go.
static inline void sim_paddle(bool pulled) {
    sim.hallLeft = pulled ? clutch_cal()->hallLeftPulled : clutch_cal()->hallLeftIdle;
}

// One edge on a contact, and the interrupt it raises.
static inline void sim_contact(uint32_t pin, bool closed) {
    _simClosed[pin] = closed;
    if (_simHandler[pin]) _simHandler[pin]();
}

// One millisecond of everything outside the main node: the servo moves, the box
// shifts, the rear node reports.
static void _simWorld() {
    sim.ms++;

    int32_t d = (int32_t)sim.servoCmd - (int32_t)sim.servoPos;
    if (d >  (int32_t)sim.servoRate) d =  (int32_t)sim.servoRate;
    if (d < -(int32_t)sim.servoRate) d = -(int32_t)sim.servoRate;
    sim.servoPos = (uint16_t)(sim.servoPos + d);

    if (sim.confirmPending && (int32_t)(sim.ms - sim.confirmAt) >= 0) {
        sim.confirmPending = false;
        sim.gear = sim.confirmGear;
    }
    if (sim.rearBusy && (int32_t)(sim.ms - sim.rearFreeAt) >= 0) {
        sim.rearBusy = false;
        if (!sim.rearSilent) _simSend(REPORT_DONE);
    }
    if (sim.gear != sim.gearSeen) {
        sim.gearSeen = sim.gear;
        _simSend(REPORT_CHANGE);
    }
    if (sim.ms - sim.gearMs >= 100) {
        sim.gearMs = sim.ms;
        _simSend(REPORT_REGULAR);
    }
}

// The same, followed by one pass of the loop. The paddle has the clutch whenever the
// gearbox does not (as in main.cpp).
static void sim_step() {
    TEST_ASSERT_TRUE_MESSAGE(sim.ms - sim.resetMs < 60000, "waiting for something that never happens");
    _simWorld();
    _simReceive();
    _simServoPoll();

    gearbox_tick(sim.manual);
    paddle_tick(sim.hallLeft, sim.hallRight, gearbox_holds_clutch() ? PADDLE_OFF
                                           : sim.manual             ? PADDLE_DIRECT
                                                                    : PADDLE_CURVED);
    shift_log_tick(sim.rpm);
}

static void sim_run(uint32_t ms) { while (ms--) sim_step(); }

// The loop hangs this long, while the world goes on.
static inline void sim_stall(uint32_t ms) { while (ms--) _simWorld(); }

// Run until the gearbox reaches a state, or give up. True if it got there.
static bool sim_run_until(GearboxState s, uint32_t maxMs) {
    while (maxMs--) {
        if (gearbox_state() == s) return true;
        sim_step();
    }
    return gearbox_state() == s;
}

// A healthy bike sitting in `gear`: factory calibration, clutch engaged, paddles
// at rest, servo answering, rear node confirming 250 ms after a command (after a
// 150 ms pulse). gearbox.cpp keeps its state in file statics with no reset, so
// this goes through manual mode and back, which is its own documented resync.
static void sim_reset(uint8_t gear) {
    const uint32_t now = sim.ms, heard = sim.heardCount;
    memset(&sim, 0, sizeof(sim));
    sim.ms         = sim.resetMs = now + 1000;
    sim.heardCount = heard;

    clutch_cal_defaults();
    sim.servoPos  = sim.servoCmd = sim.servoNext = clutch_cal()->engagedCounts;
    sim.servoRate = 200;        // full travel in about 86 ms
    sim.servoLink = true;

    sim.gear = sim.gearHeard = gear;
    sim.heardMs   = sim.ms;
    sim.gearValid = true;
    sim.reportsPerMs = SIM_QUEUE;
    sim.rearResponds = true;
    sim.rearConfirmMs = 250;
    sim.boxStopsAt = -1;
    sim.hallLeft  = clutch_cal()->hallLeftIdle;
    sim.hallRight = clutch_cal()->hallRightIdle;

    paddle_set_override(false);
    clutch_release();
    gearbox_tick(true);
    gearbox_tick(false);
    // Let any shift the last test left being timed run out, so the next
    // test's totals start clean.
    sim.ms += SHIFT_LOG_TIMEOUT_MS;
    shift_log_tick(0);
    // Then gear reports newer than that shift, so the gearbox knows where it is.
    for (int i = 0; i <= SIM_QUEUE + 1; i++) {
        sim.gearMs = 0;
        sim_step();
    }
    sim.shiftCount = sim.stackCount = sim.logLines = 0;
}
