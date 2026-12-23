#include <Arduino.h>
#include "inputs.h"
#include "pins.h"

// A press is a contact that stays closed for PRESS_MS. Ignition noise on the
// wire and the first bounces of a real press are shorter, so they never count,
// and they do not mask a real press right behind them.
#define PRESS_MS      2

// After a press the contact must stay open this long before it can count again.
// Anything sooner is that same press bouncing as it lets go.
#define RELEASE_MS    25

#define QUEUE_LEN     16      // power of two

static const uint32_t _pin[INPUT_COUNT] = {
    PIN_SHIFT_UP, PIN_SHIFT_DOWN, PIN_NEUTRAL, PIN_LOG_MARK, PIN_MANUAL_MODE
};

typedef struct {
    bool     closed;            // at the last edge
    bool     counted;           // already queued, or a bounce of the one before
    uint32_t closedMs;
    uint32_t openedMs;          // when the last press that counted let go
} Contact;

static volatile Contact    _contact[INPUT_PRESS_COUNT];
static volatile InputEvent _q[QUEUE_LEN];
static volatile uint8_t    _head = 0;
static volatile uint8_t    _tail = 0;      // written by inputs_pop() only
static volatile uint32_t   _dropped = 0;

// Queue the press if it has lasted long enough. The handlers share one priority
// and inputs_pop() masks them, so this is never entered twice at once.
static void _count(int id, uint32_t now) {
    volatile Contact *c = &_contact[id];
    if (!c->closed || c->counted || now - c->closedMs < PRESS_MS) return;
    c->counted = true;

    uint8_t next = (uint8_t)((_head + 1) & (QUEUE_LEN - 1));
    if (next == _tail) {          // full — drop, and say so
        _dropped++;
        return;
    }
    _q[_head].id    = (InputId)id;
    _q[_head].at_ms = c->closedMs;
    _head = next;
}

static void _edge(InputId id) {
    const uint32_t now    = millis();
    const bool     closed = digitalRead(_pin[id]) == LOW;
    volatile Contact *c   = &_contact[id];
    if (closed == c->closed) return;

    if (closed) {
        c->closedMs = now;
        c->counted  = now - c->openedMs < RELEASE_MS;
    } else {
        _count(id, now);        // a press that began and ended inside a loop stall
        if (c->counted) c->openedMs = now;
    }
    c->closed = closed;
}

static void _isr_shift_up()    { _edge(INPUT_SHIFT_UP); }
static void _isr_shift_down()  { _edge(INPUT_SHIFT_DOWN); }
static void _isr_neutral()     { _edge(INPUT_NEUTRAL); }
static void _isr_log_mark()    { _edge(INPUT_LOG_MARK); }

void inputs_init() {
    for (int i = 0; i < INPUT_COUNT; i++) pinMode(_pin[i], INPUT_PULLUP);

    // CHANGE, not FALLING: how long the contact was closed is what tells a press
    // from a spike.
    attachInterrupt(digitalPinToInterrupt(PIN_SHIFT_UP),    _isr_shift_up,   CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_SHIFT_DOWN),  _isr_shift_down, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_NEUTRAL),     _isr_neutral,    CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_LOG_MARK),    _isr_log_mark,   CHANGE);
}

bool inputs_pop(InputEvent *out) {
    // A press still being held has had no second edge to decide it, so look here.
    // Interrupts are off for well under a microsecond.
    noInterrupts();
    const uint32_t now = millis();
    for (int i = 0; i < INPUT_PRESS_COUNT; i++)
        if (digitalRead(_pin[i]) == LOW) _count(i, now);
    interrupts();

    if (_tail == _head) return false;
    // C++ has no copy assignment for volatile structs — copy field by field.
    out->id    = _q[_tail].id;
    out->at_ms = _q[_tail].at_ms;
    _tail = (uint8_t)((_tail + 1) & (QUEUE_LEN - 1));
    return true;
}

bool inputs_level(InputId id) {
    return digitalRead(_pin[id]) == LOW;
}

uint32_t inputs_dropped() {
    return _dropped;
}
