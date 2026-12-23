#include <Arduino.h>
#include "gearbox.h"
#include "clutch.h"
#include "paddle.h"
#include "can_main.h"
#include "can_ids.h"
#include "shift_log.h"

// ---------------------------------------------------------------------------
// Timeouts
// ---------------------------------------------------------------------------
// None of these lets a shift go: the clutch's reported position does that. They
// only say when to give up. (GEARBOX_SHIFT_TIMEOUT_MS is in gearbox.h.)

// A press that needs the clutch waits this long for the driver to pull it.
#define CLUTCH_WAIT_TIMEOUT_MS      1000

// The servo is being waited on to pull the clutch past the trigger (downshift
// path). On expiry the shift is ABORTED, never sent: an unconfirmed clutch means
// shifting against drive. Sized for the ESP32 node's servo. About twice the real
// pull is right, and `gb` shows that: the time from DOWNSHIFT_CLUTCH_ENGAGING to
// DOWNSHIFT_SHIFTING.
#define DOWNSHIFT_SERVO_TIMEOUT_MS  500

// Longest stay at the bite point between stacked downshifts. On expiry the
// clutch returns fully to idle rather than aborting — a missed bite point costs
// speed, not the shift.
#define STACK_BITE_TIMEOUT_MS       300

// The rear node ignores a command until it is done with the last one: the
// ignition cut, the pulse, then 100 ms for the gear switch to settle. It reports
// when that is; this replaces the 100 ms when the report is lost.
#define REAR_SETTLE_MS              170

// What the rear node can hold back while it cannot send: 5 frames in its queue
// (tx_queue_len in its RearCan.h) and 1 in its CAN controller.
#define REAR_BACKLOG                6

// A press that had to wait is still carried out as an ordinary shift this long
// after it was made (see _endWait).
#define PRESS_FRESH_MS              300

// Manual mode checks the clutch at the moment of the press, on readings no older
// than this: three polls, as it takes two readings.
#define MANUAL_CLUTCH_AGE_MS        60

#define TRACE_LEN                   16      // power of two

typedef enum {
    EV_NEUTRAL_DOWN_PRESSED,
    EV_NEUTRAL_UP_PRESSED,
    EV_SHIFT_DOWN_PRESSED,
    EV_SHIFT_UP_PRESSED,
    EV_CLUTCH_PULLED,
    EV_GEAR_CHANGED,
} GearboxEvent;

typedef struct {
    GearboxState from;
    GearboxEvent event;
    GearboxState to;
} Transition;

// Shift completion is not in this table: _updateShiftTiming() transitions
// straight to the idle state for the expected gear when the timing expires.
static const Transition _table[] = {
    // FROM NEUTRAL — between 1st and 2nd, full shift either way (clutch required)
    { GB_IDLE_NEUTRAL, EV_SHIFT_DOWN_PRESSED, GB_WAITING_FOR_CLUTCH_SHIFT_DOWN },  // N -> 1st
    { GB_IDLE_NEUTRAL, EV_SHIFT_UP_PRESSED,   GB_WAITING_FOR_CLUTCH_SHIFT_UP   },  // N -> 2nd

    // FROM 1ST
    { GB_IDLE_GEAR_1, EV_NEUTRAL_UP_PRESSED, GB_NEUTRAL_UP_SHIFTING },             // 1st -> N (no clutch)
    { GB_IDLE_GEAR_1, EV_SHIFT_UP_PRESSED,   GB_UPSHIFTING          },             // 1st -> 2nd (ign cut)

    // FROM 2ND
    { GB_IDLE_GEAR_2, EV_NEUTRAL_DOWN_PRESSED, GB_NEUTRAL_DOWN_SHIFTING     },     // 2nd -> N (no clutch)
    { GB_IDLE_GEAR_2, EV_SHIFT_DOWN_PRESSED,   GB_DOWNSHIFT_CLUTCH_ENGAGING },     // 2nd -> 1st (servo, skip N)
    { GB_IDLE_GEAR_2, EV_SHIFT_UP_PRESSED,     GB_UPSHIFTING                },     // 2nd -> 3rd (ign cut)

    // FROM 3RD-5TH — up/down only, no neutral access
    { GB_IDLE_GEAR_3, EV_SHIFT_DOWN_PRESSED, GB_DOWNSHIFT_CLUTCH_ENGAGING },
    { GB_IDLE_GEAR_3, EV_SHIFT_UP_PRESSED,   GB_UPSHIFTING                },
    { GB_IDLE_GEAR_4, EV_SHIFT_DOWN_PRESSED, GB_DOWNSHIFT_CLUTCH_ENGAGING },
    { GB_IDLE_GEAR_4, EV_SHIFT_UP_PRESSED,   GB_UPSHIFTING                },
    { GB_IDLE_GEAR_5, EV_SHIFT_DOWN_PRESSED, GB_DOWNSHIFT_CLUTCH_ENGAGING },
    { GB_IDLE_GEAR_5, EV_SHIFT_UP_PRESSED,   GB_UPSHIFTING                },

    // FROM 6TH — top gear, down only
    { GB_IDLE_GEAR_6, EV_SHIFT_DOWN_PRESSED, GB_DOWNSHIFT_CLUTCH_ENGAGING },

    // CLUTCH INTERLOCK — shifts out of neutral wait for the clutch
    { GB_WAITING_FOR_CLUTCH_SHIFT_DOWN, EV_CLUTCH_PULLED, GB_NEUTRAL_DOWN_SHIFTING },
    { GB_WAITING_FOR_CLUTCH_SHIFT_UP,   EV_CLUTCH_PULLED, GB_NEUTRAL_UP_SHIFTING   },

    // RACING DOWNSHIFT — the shift fires the moment the clutch is confirmed pulled
    { GB_DOWNSHIFT_CLUTCH_ENGAGING, EV_CLUTCH_PULLED, GB_DOWNSHIFT_SHIFTING },
};
#define TABLE_LEN (sizeof(_table) / sizeof(_table[0]))

static GearboxState _state       = GB_IDLE_NEUTRAL;
static uint32_t     _stateStart  = 0;

static int  _gear      = 0;     // 0 = N, 1..6 — confirmed by CAN
static int  _from      = 0;     // gear the current shift started from
static int  _expected  = 0;     // gear expected once the current shift completes
static int  _target    = 0;     // stacked downshift target, 0 = none
static int  _upsQueued = 0;     // up presses waiting for the shift before them

static bool     _shiftActive  = false;
static bool     _shiftIsUp    = false;
static uint32_t _shiftStart   = 0;
static uint16_t _shiftDur     = 0;

// ---------------------------------------------------------------------------
// Where the box could be
// ---------------------------------------------------------------------------
// _gear is the last report and _state takes it that every shift lands. After a
// shift that did not engage, or stopped halfway, neither can answer the question
// THE RULE turns on: could this be neutral? So every position the box COULD be
// in is kept too, one bit each in shift order, 1 N 2 3 4 5 6. A shift adds
// everywhere it may end, not moving included; only a report made after that
// shift narrows it down again.
#define AT(g)       ((uint8_t)(1u << ((g) == 1 ? 0 : (g) == 0 ? 1 : (g))))
#define ANYWHERE    0x7F

static uint8_t  _mayBe       = ANYWHERE;
static uint8_t  _mayBeBefore = ANYWHERE;    // when the last shift was sent
static int      _sentTo      = -1;          // where that shift should end, -1 = raw manual pulse
static bool     _awaiting    = false;       // and nobody has confirmed it yet
static bool     _shiftOver   = false;       // the rear node has said that it is over
static uint32_t _newFrom     = REAR_BACKLOG + 1;    // see _resync()
static uint32_t _rearFreeMs  = 0;           // when the rear node will take the next one

static bool     _wasManual    = false;
static bool     _manualHold   = false;      // a manual shift through neutral: clutch held in

static char     _letter       = 0;

static uint32_t _aborts = 0, _timeouts = 0, _rejected = 0;

static GearboxTrace _trace[TRACE_LEN];
static uint32_t     _traceSeq = 0;

static bool _processEvent(GearboxEvent ev);

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

static bool _isIdle(GearboxState s)     { return s >= GB_IDLE_NEUTRAL && s <= GB_IDLE_GEAR_6; }
static bool _isShifting(GearboxState s) { return s >= GB_NEUTRAL_DOWN_SHIFTING && s <= GB_DOWNSHIFT_TO_BITE_POINT; }

static GearboxState _idleFor(int gear) {
    if (gear < 0 || gear > 6) return GB_IDLE_NEUTRAL;
    return (GearboxState)(GB_IDLE_NEUTRAL + gear);
}

static bool _isWaiting() {
    return _state == GB_WAITING_FOR_CLUTCH_SHIFT_DOWN || _state == GB_WAITING_FOR_CLUTCH_SHIFT_UP;
}

static uint32_t _elapsed()  { return millis() - _stateStart; }
static bool     _rearBusy() { return (int32_t)(millis() - _rearFreeMs) < 0; }

// The gear the rear node reports, or -1: gone quiet, or not exactly one contact closed.
static int _reported() { return can_gear_valid() && can_gear() <= 6 ? can_gear() : -1; }

// Next to neutral with no gear reported counts as maybe neutral.
static bool _maybeNeutral() {
    return _gear == 0 || _state == GB_IDLE_NEUTRAL || (_mayBe & AT(0))
        || ((_mayBe & (AT(1) | AT(2))) && _reported() < 0);
}

// Downshifts still to come after the one in progress.
static bool _stackPending() { return _target > 0 && _expected > _target; }

static void _clearStack() {
    if (_target > 0) {
        _target = 0;
        can_send_shift_stack(0);
    }
}

static void _noteShiftSent(bool up, uint32_t busyMs, int to) {
    _shiftStart  = millis();
    _rearFreeMs  = _shiftStart + busyMs + REAR_SETTLE_MS;
    _awaiting    = true;
    _shiftOver   = false;
    _sentTo      = to;
    _mayBeBefore = _mayBe;
    // One place along the pattern, or from 1st or 2nd also straight past neutral.
    _mayBe |= up ? (_mayBe << 1) | ((_mayBe & AT(1)) << 2)
                 : (_mayBe >> 1) | ((_mayBe & AT(2)) >> 2);
    _mayBe &= ANYWHERE;
}

static void _activateShift(bool up, uint16_t ms, uint16_t ignCutMs, uint8_t target) {
    if (up) can_send_shift_up(ms, ignCutMs, target);
    else    can_send_shift_down(ms, target);
    _shiftActive = true;
    _shiftIsUp   = up;
    _shiftDur    = ms;
    _noteShiftSent(up, ms + ignCutMs, target);
}

// ---------------------------------------------------------------------------
// State entry
// ---------------------------------------------------------------------------

static void _enterIdle() {
    clutch_release();
    _shiftActive = false;
}

static void _enterShifting() {
    // Track the expected gear so completion lands in the right idle state.
    const int from = _from;
    switch (_state) {
        case GB_NEUTRAL_DOWN_SHIFTING:     _expected = (from == 2) ? 0 : 1; break;
        case GB_NEUTRAL_UP_SHIFTING:       _expected = (from == 1) ? 0 : 2; break;
        case GB_UPSHIFTING:                _expected = from + 1;            break;
        case GB_DOWNSHIFT_CLUTCH_ENGAGING:
        case GB_DOWNSHIFT_SHIFTING:        _expected = from - 1;            break;
        default:                           _expected = from;                break;
    }

    const ClutchCal *t = clutch_cal();
    switch (_state) {
        case GB_NEUTRAL_DOWN_SHIFTING:
            // Downshift solenoid: 2nd -> N (half-shift) or N -> 1st (full shift)
            shift_log_start((uint8_t)from, (uint8_t)_expected, (from == 2) ? SHIFT_KIND_NEUTRAL : SHIFT_KIND_DOWN);
            _activateShift(false, (from == 0) ? t->shiftDownMs : t->neutralDownMs,
                           0, (uint8_t)_expected);
            _letter = (_expected == 0) ? 'N' : 'D';
            break;

        case GB_NEUTRAL_UP_SHIFTING:
            // Upshift solenoid, no ignition cut: 1st -> N (half-shift) or N -> 2nd (full shift)
            shift_log_start((uint8_t)from, (uint8_t)_expected, (from == 1) ? SHIFT_KIND_NEUTRAL : SHIFT_KIND_UP);
            _activateShift(true, (from == 0) ? t->shiftUpMs : t->neutralUpMs,
                           0, (uint8_t)_expected);
            _letter = (_expected == 0) ? 'N' : 'U';
            break;

        case GB_UPSHIFTING:
            shift_log_start((uint8_t)from, (uint8_t)_expected, SHIFT_KIND_UP);
            _activateShift(true, t->shiftUpMs, t->ignCutMs, (uint8_t)_expected);
            _letter = 'U';
            break;

        case GB_DOWNSHIFT_CLUTCH_ENGAGING:
            // Pull the clutch; the shift fires when the servo confirms it.
            // Timed from here, so a downshift's time includes the clutch pull.
            shift_log_start((uint8_t)from, (uint8_t)_expected, SHIFT_KIND_DOWN);
            clutch_command_pull(1.0f);
            _letter = 'D';
            break;

        case GB_DOWNSHIFT_SHIFTING:
            _activateShift(false, t->shiftDownMs, 0, (uint8_t)_expected);
            break;

        default:
            break;
    }
}

static void _enterBitePoint() {
    // On the ESP32 the bite point was a voltage with no volts-to-degrees map,
    // so the servo was walked out a step at a time while the feedback was
    // watched. It is a position now, so it is simply commanded; the servo's
    // own speed setting shapes the stroke.
    clutch_command_bite();
    _letter = 'D';
}

static void _enterError() {
    _shiftActive = false;
    clutch_release();
    _clearStack();      // aborted shift — drop any queued downshifts
}

static void _transitionTo(GearboxState next) {
    if (next == _state) return;

    GearboxTrace *t = &_trace[_traceSeq++ & (TRACE_LEN - 1)];
    t->ms       = millis();
    t->from     = _state;
    t->to       = next;
    t->gear     = (uint8_t)_gear;
    t->expected = (uint8_t)_expected;
    t->target   = (uint8_t)_target;

    // From where this node takes the box to be, as the report may still be on its
    // way. Leaving a wait for the clutch it is neutral.
    if      (_isIdle(_state)) _from = _state - GB_IDLE_NEUTRAL;
    else if (_isWaiting())    _from = 0;

    _state      = next;
    _stateStart = millis();

    if (_isIdle(next)) {
        _enterIdle();
    } else if (next == GB_DOWNSHIFT_TO_BITE_POINT) {
        // Deliberately NOT through _enterShifting(): that recomputes the
        // expected gear, and would rewind it to the gear just left.
        _enterBitePoint();
    } else if (_isShifting(next)) {
        _enterShifting();
    } else if (next == GB_WAITING_FOR_CLUTCH_SHIFT_DOWN || next == GB_WAITING_FOR_CLUTCH_SHIFT_UP) {
        _letter = 'C';
    } else if (next == GB_ERROR_SHIFT_TIMEOUT) {
        _enterError();
    }
}

// Come to rest and drop whatever was queued. With no gear given, neutral if the
// box could be there, as that is the one that asks for the clutch.
static void _rest(int gear = -1) {
    _clearStack();
    _upsQueued = 0;
    if (gear < 0) gear = (_mayBe & AT(0)) ? 0 : _gear;
    _transitionTo(_idleFor(gear));
}

// This press may be about to take the box out of neutral. Pressing again starts
// the wait over.
static void _waitForClutch(GearboxState wait) {
    _upsQueued = 0;
    _transitionTo(wait);
    _stateStart = millis();
}

// ---------------------------------------------------------------------------
// State update
// ---------------------------------------------------------------------------

static void _updateDownshiftClutchWait() {
    // The servo is travelling. Only once its feedback confirms the clutch is
    // actually pulled is it safe to send the downshift, and only once the rear
    // node is done with the shift before will it take one.
    if (clutch_confirmed_pulled(_stateStart) && !_rearBusy()) {
        _processEvent(EV_CLUTCH_PULLED);
        return;
    }

    // Never send the shift unconfirmed — abort instead. _enterError() returns
    // the clutch and drops any stack; the error state then recovers to the
    // current gear.
    if (_elapsed() >= DOWNSHIFT_SERVO_TIMEOUT_MS) {
        _aborts++;
        _transitionTo(GB_ERROR_SHIFT_TIMEOUT);
    }
}

static void _updateToBitePoint() {
    // The driver can always hold the clutch in further than the bite point.
    const uint16_t hold = clutch_further_in(clutch_cal()->biteCounts, paddle_target());
    if (clutch_commanded() != hold) clutch_command_counts(hold);

    // The next shift fires from here the moment CAN confirms the gear (_setGear).
    // If that takes too long, return fully to idle: that costs speed rather than
    // the shift, and hands the stack back to the ordinary path.
    if (_elapsed() >= STACK_BITE_TIMEOUT_MS) _transitionTo(_idleFor(_expected));
}

static void _updateWaiting() {
    if (clutch_confirmed_pulled(_stateStart) && !_rearBusy()) {
        // Held in from here until the rear node says where the box went, whatever
        // the paddle does meanwhile.
        clutch_command_pull(1.0f);
        _processEvent(EV_CLUTCH_PULLED);
    } else if (_elapsed() >= CLUTCH_WAIT_TIMEOUT_MS) {
        _rest();
    }
}

static void _updateShiftTiming() {
    if (!_shiftActive || (millis() - _shiftStart) < _shiftDur) return;

    // The clutch is in for this one and neutral is on its way. If the box is slow
    // or stops there, letting the clutch out now is just what THE RULE forbids, so
    // it stays in until the rear node answers, or GEARBOX_SHIFT_TIMEOUT_MS.
    if (_awaiting && (_mayBe & AT(0)) && (_from == 0 || _state == GB_DOWNSHIFT_SHIFTING)) return;
    _shiftActive = false;

    // With a stacked downshift still pending, hold at the bite point instead
    // of returning to idle — idle releases the clutch fully and the next shift
    // would have to pull back through the whole dead travel.
    if (!_shiftIsUp && _stackPending()) {
        _transitionTo(GB_DOWNSHIFT_TO_BITE_POINT);
        return;
    }

    // Straight to the expected gear's idle state — don't wait for CAN, which
    // arrives later and would leave a gap where the next press lands wrong.
    _transitionTo(_idleFor(_expected));
}

// The gear never came: this shift did not engage. Believe the gear switch again.
static void _checkShiftTimeout() {
    if (!_awaiting || (millis() - _shiftStart) < GEARBOX_SHIFT_TIMEOUT_MS) return;
    _timeouts++;
    _awaiting    = false;
    _shiftActive = false;
    _rearFreeMs  = millis();
    // The next shift may already be waiting for its clutch; that one carries on.
    if (_state != GB_DOWNSHIFT_CLUTCH_ENGAGING && !_isWaiting()) _rest();
}

static void _updateState() {
    switch (_state) {
        case GB_DOWNSHIFT_CLUTCH_ENGAGING:      _updateDownshiftClutchWait(); break;
        case GB_DOWNSHIFT_TO_BITE_POINT:        _updateToBitePoint();         break;
        case GB_WAITING_FOR_CLUTCH_SHIFT_DOWN:
        case GB_WAITING_FOR_CLUTCH_SHIFT_UP:    _updateWaiting();             break;
        case GB_ERROR_SHIFT_TIMEOUT:
            // RACING: recover immediately, to the idle state for the real gear.
            _rest();
            break;
        default:
            // Idle states are event-driven; shifting states complete via
            // _updateShiftTiming().
            break;
    }
}

// ---------------------------------------------------------------------------
// Events
// ---------------------------------------------------------------------------

static bool _processEvent(GearboxEvent ev) {
    // Stacked downshift: a down press queues while any shift is in progress, or
    // while others are still queued.
    if (ev == EV_SHIFT_DOWN_PRESSED) {
        if (!_isIdle(_state) || _stackPending()) {
            _target = max(1, (_stackPending() ? _target : _expected) - 1);
            can_send_shift_stack((uint8_t)_target);
            return true;
        }
        _clearStack();
    }

    if (ev == EV_SHIFT_UP_PRESSED) {
        // It cancels the downshifts still to come, and that is all it does then.
        const bool cancels = _stackPending();
        _clearStack();
        if (cancels) return true;

        // During a shift, or before the rear node can take it, it is kept.
        if (_isShifting(_state) || (_isIdle(_state) && _rearBusy())) {
            const bool room = _expected + _upsQueued < 6;
            if (room) _upsQueued++;
            else      _rejected++;
            return room;
        }
    }

    if (ev == EV_GEAR_CHANGED) {
        _transitionTo(_idleFor(_gear));
        return true;
    }

    for (unsigned i = 0; i < TABLE_LEN; i++) {
        if (_table[i].from == _state && _table[i].event == ev) {
            _transitionTo(_table[i].to);
            return true;
        }
    }
    _rejected++;
    return false;
}

// A press was waiting for the clutch because this might have been neutral, and
// now the gear is known. In neutral it goes on waiting. In gear it becomes an
// ordinary shift, unless it was made too long ago.
static void _endWait(int gear) {
    if (gear == 0) return;
    const bool up    = _state == GB_WAITING_FOR_CLUTCH_SHIFT_UP;
    const bool fresh = _elapsed() < PRESS_FRESH_MS;
    _transitionTo(_idleFor(gear));
    if (!fresh) return;
    if (up) gearbox_shift_up_pressed();
    else    gearbox_shift_down_pressed();
}

static void _setGear(int gear) {
    if (gear == _gear) return;
    _gear = gear;

    // Passing the neutral contact between 1st and 2nd is not arriving there.
    if (gear == 0 && _shiftActive && _expected != 0) return;

    if (_awaiting) {
        // Where the box could already have been: late news of the shift before, or
        // it has not moved. The rear node's report or the timeout decides which.
        if (_mayBeBefore & AT(gear)) return;
        if (_sentTo < 0 || gear == _sentTo) _mayBe = AT(gear);
        _awaiting = false;
    }

    // The shift before has landed while the next one waits for its clutch.
    if (_state == GB_DOWNSHIFT_CLUTCH_ENGAGING && gear == _from) return;

    if (_isWaiting()) _endWait(gear);
    else              _processEvent(EV_GEAR_CHANGED);
    shift_log_gear_changed((uint8_t)gear);

    // Stacked downshift: CAN confirmed the gear — fire the next or clear.
    if (_target > 0) {
        if (_gear > _target && _isIdle(_state)) {
            // Straight in — _processEvent() must NOT be used here: it would take
            // this for another down press and lower the target.
            _transitionTo(GB_DOWNSHIFT_CLUTCH_ENGAGING);
        } else {
            _clearStack();      // reached the target, or the shift failed
        }
    }
}

// The rear node has finished the last shift, and found the box in `gear` 100 ms after
// the pulse.
static void _onShiftReport(int gear) {
    _shiftOver  = true;
    _newFrom    = can_gear_reports() + 3;
    _rearFreeMs = millis();
    const bool known = gear <= 6;                       // else not exactly one contact closed

    // The next downshift is already waiting for its clutch, from the wrong gear.
    if (_state == GB_DOWNSHIFT_CLUTCH_ENGAGING && known && gear != _from) {
        if (gear <= 1) {
            _rest(gear);
        } else {
            _from     = gear;
            _expected = gear - 1;
        }
    }

    // Where it was before: not engaged, or the gear switch is slow. Give it until
    // the timeout.
    const bool moved = known && !(_mayBeBefore & AT(gear));
    if (_awaiting && known && !moved) return;

    _awaiting    = false;
    _shiftActive = false;
    if (moved) _mayBe = AT(gear);
    if (known) _setGear(gear);

    if (_state == GB_DOWNSHIFT_CLUTCH_ENGAGING || _isWaiting()) return;
    if (known) {
        if (_state != _idleFor(gear)) _rest(gear);
    } else if (!_isIdle(_state)) {
        _rest((_mayBe & AT(0)) ? 0 : _expected);
    }
}

// With nothing in flight, a report made well after the last shift is the truth. It
// settles any doubt, and corrects a gear this node only assumed.
//
// Made after it, not just received after it: with a plug out the rear node holds its
// reports back, and the first to come in say where the box WAS. They come in the order
// they were made, at least 100 ms apart. So the third one after the word that the shift
// is over was made 200 ms after it, whenever it comes in. Without that word it takes
// one more than the rear node can hold back.
static void _resync(int gear) {
    const bool inFlight = _awaiting || _rearBusy();
    if (inFlight && !_shiftOver) _newFrom = can_gear_reports() + REAR_BACKLOG + 1;
    if (inFlight || gear < 0 || (int32_t)(can_gear_reports() - _newFrom) < 0) return;

    _mayBe = AT(gear);
    if      (_isWaiting())    _endWait(gear);
    else if (_isIdle(_state)) _transitionTo(_idleFor(gear));
}

// ---------------------------------------------------------------------------
// Public
// ---------------------------------------------------------------------------

void gearbox_init() {
    _state      = _idleFor(_gear);
    _stateStart = millis();
}

void gearbox_shift_up_pressed() {
    if (_isWaiting() || (_isIdle(_state) && _maybeNeutral() && !_rearBusy())) {
        _waitForClutch(GB_WAITING_FOR_CLUTCH_SHIFT_UP);
        return;
    }
    _processEvent(EV_SHIFT_UP_PRESSED);
}

void gearbox_shift_down_pressed() {
    if (_upsQueued > 0) {               // takes one of them back, no more
        _upsQueued--;
        return;
    }
    if (_isWaiting() || (_isIdle(_state) && _maybeNeutral())) {
        _waitForClutch(GB_WAITING_FOR_CLUTCH_SHIFT_DOWN);
        return;
    }
    _processEvent(EV_SHIFT_DOWN_PRESSED);
}

void gearbox_neutral_pressed() {
    // Up from 1st, down from 2nd: only when it is certain which of the two it is.
    const bool certain = _mayBe == AT(_gear) && !_maybeNeutral() && !_rearBusy();
    if      (certain && _gear == 1) _processEvent(EV_NEUTRAL_UP_PRESSED);
    else if (certain && _gear == 2) _processEvent(EV_NEUTRAL_DOWN_PRESSED);
    else                            _rejected++;
}

void gearbox_tick(bool manualMode) {
    // The rear node is authoritative for gear position, in either mode.
    uint8_t ended;
    if (can_take_shift_report(&ended)) _onShiftReport(ended);
    const int gear = _reported();
    if (gear >= 0) _setGear(gear);
    _resync(gear);
    _checkShiftTimeout();       // last, so that what it gives up on needs a report still to come

    if (_manualHold && !(_awaiting && (_mayBe & AT(0)))) _manualHold = false;

    if (manualMode) {
        // A shift in flight is seen through; anything else is dropped.
        if (!_isIdle(_state) && !_awaiting) _rest();
        _wasManual = true;
        return;
    }

    if (_wasManual) {
        // Back from manual: whatever state was left behind is stale.
        _wasManual   = false;
        _shiftActive = false;
        _rest();
    }

    _updateShiftTiming();
    _updateState();

    if (_upsQueued > 0 && _isIdle(_state) && !_rearBusy() && !_awaiting) {
        _upsQueued--;
        gearbox_shift_up_pressed();
    }
}

void gearbox_manual_shift(bool up) {
    if (_rearBusy()) {
        _rejected++;
        return;
    }
    // THE RULE holds here too, and 2nd -> 1st goes through neutral.
    if (_maybeNeutral() || (!up && (_mayBe & AT(2)))) {
        if (!clutch_confirmed_pulled(millis() - MANUAL_CLUTCH_AGE_MS)) {
            _rejected++;
            _letter = 'C';
            return;
        }
        clutch_command_pull(1.0f);
        _manualHold = true;
    }
    if (up) can_send_shift_up(MANUAL_SHIFT_DURATION_MS, IGN_CUT_DEFAULT_MS, GEAR_UNKNOWN);
    else    can_send_shift_down(MANUAL_SHIFT_DURATION_MS, GEAR_UNKNOWN);
    _noteShiftSent(up, MANUAL_SHIFT_DURATION_MS + (up ? IGN_CUT_DEFAULT_MS : 0), -1);
}

bool gearbox_holds_clutch() { return _manualHold || !(_isIdle(_state) || _isWaiting()); }
bool gearbox_mode_locked()  { return _manualHold || _isShifting(_state) || _awaiting || _rearBusy(); }

GearboxState gearbox_state()        { return _state; }
bool     gearbox_is_idle()          { return _isIdle(_state); }
bool     gearbox_is_shifting()      { return _isShifting(_state) ||
                                             _state == GB_WAITING_FOR_CLUTCH_SHIFT_DOWN ||
                                             _state == GB_WAITING_FOR_CLUTCH_SHIFT_UP; }
uint8_t  gearbox_gear()             { return (uint8_t)_gear; }
uint8_t  gearbox_expected_gear()    { return (uint8_t)_expected; }
uint8_t  gearbox_target_gear()      { return (uint8_t)_target; }
char     gearbox_shift_letter()     { return _letter; }
uint32_t gearbox_abort_count()      { return _aborts; }
uint32_t gearbox_timeout_count()    { return _timeouts; }
uint32_t gearbox_rejected_count()   { return _rejected; }

const char *gearbox_state_name(GearboxState s) {
    switch (s) {
        case GB_IDLE_NEUTRAL:                   return "IDLE_N";
        case GB_IDLE_GEAR_1:                    return "IDLE_1";
        case GB_IDLE_GEAR_2:                    return "IDLE_2";
        case GB_IDLE_GEAR_3:                    return "IDLE_3";
        case GB_IDLE_GEAR_4:                    return "IDLE_4";
        case GB_IDLE_GEAR_5:                    return "IDLE_5";
        case GB_IDLE_GEAR_6:                    return "IDLE_6";
        case GB_NEUTRAL_DOWN_SHIFTING:          return "NEUTRAL_DOWN_SHIFTING";
        case GB_NEUTRAL_UP_SHIFTING:            return "NEUTRAL_UP_SHIFTING";
        case GB_UPSHIFTING:                     return "UPSHIFTING";
        case GB_DOWNSHIFT_CLUTCH_ENGAGING:      return "DOWNSHIFT_CLUTCH_ENGAGING";
        case GB_DOWNSHIFT_SHIFTING:             return "DOWNSHIFT_SHIFTING";
        case GB_DOWNSHIFT_TO_BITE_POINT:        return "DOWNSHIFT_TO_BITE_POINT";
        case GB_WAITING_FOR_CLUTCH_SHIFT_DOWN:  return "WAIT_CLUTCH_DOWN";
        case GB_WAITING_FOR_CLUTCH_SHIFT_UP:    return "WAIT_CLUTCH_UP";
        case GB_ERROR_SHIFT_TIMEOUT:            return "ERROR_SHIFT_TIMEOUT";
        default:                                return "?";
    }
}

uint8_t gearbox_trace(GearboxTrace *out, uint8_t max) {
    uint32_t n     = _traceSeq < TRACE_LEN ? _traceSeq : TRACE_LEN;
    if (n > max) n = max;
    uint32_t first = _traceSeq - n;
    for (uint32_t i = 0; i < n; i++) out[i] = _trace[(first + i) & (TRACE_LEN - 1)];
    return (uint8_t)n;
}
