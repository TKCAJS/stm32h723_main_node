#include <Arduino.h>
#include "rpm.h"

#define MIN_TOOTH_US    (60000000UL / ((uint32_t)RPM_LIMIT * RPM_TEETH))

// Finding the teeth takes two full turns of believable intervals from standstill, so
// that stray pulses on a stopped engine do not read as RPM. After a dropout on an
// engine that was turning a moment ago, a few teeth are enough.
#define LOCK_TEETH          (2 * RPM_TEETH)
#define RELOCK_TEETH        4
#define LOCK_MAX_BAD        5       // teeth on the way there that may have noise behind them

// Two signs, over the last 12 teeth, that this is not following teeth at all:
#define UNLOCK_HALVES       10      // refused edges halfway between them: every other tooth
#define UNLOCK_GAPS         4       // gaps: random noise

// Below 1000 rpm a turn is uneven (compression), so there an edge has to be sooner
// to be refused, and one long interval is a slow tooth rather than a missing one.
#define SLOW_TOOTH_US       (60000000UL / (1000UL * RPM_TEETH))

// ---------------------------------------------------------------------------
// The handler's side
// ---------------------------------------------------------------------------

static uint8_t  _at = 0;                    // next slot in _ring
static uint32_t _last = 0;                  // last edge taken as a tooth
static bool     _haveLast = false;
static uint32_t _ref = 0;                   // tooth period to expect next, 0 = no idea
static uint8_t  _good = 0, _bad = 0;        // while finding the teeth
static bool     _soon = false;              // an edge refused since the last tooth
static bool     _half = false;              // ... about halfway to the next one
static uint16_t _halves = 0, _gaps = 0;     // one bit per tooth, newest lowest

// Read by the loop, under noInterrupts().
static volatile uint32_t _ring[RPM_TEETH];  // the last turn, tooth by tooth
static volatile uint8_t  _n = 0;            // filled entries in it
static volatile bool     _locked = false;
static volatile uint32_t _goodMs = 0;       // last time there was a full turn to read
static volatile uint32_t _teeth = 0, _noise = 0, _missed = 0, _relocks = 0, _toothUs = 0;

static volatile uint16_t _rpm = 0;          // the loop's answer; tells _edge how to lock

static void _start(uint32_t us) {
    if (_locked) _relocks++;
    _locked = false;
    _n = 0; _at = 0;
    _ref = 0;
    _good = _bad = 0;
    _soon = _half = false;
    _halves = _gaps = 0;
    _last = us;
    _haveLast = true;
}

static uint8_t _count(uint16_t bits) {
    uint8_t n = 0;
    for (uint8_t i = 0; i < RPM_TEETH; i++) n += (bits >> i) & 1;
    return n;
}

static void _push(uint32_t period) {
    if (_n < RPM_TEETH) _n++;
    _ring[_at] = period;
    _at = (uint8_t)((_at + 1) % RPM_TEETH);
}

static void _tooth(uint32_t us, uint32_t dt, uint8_t teeth) {
    for (uint8_t i = 0; i < teeth; i++) _push(dt / teeth);
    if (teeth == 1) _ref += (int32_t)(dt - _ref) / 4;
    _last    = us;
    _toothUs = dt / teeth;
    _teeth++;
    _missed += teeth - 1;
    _halves = (uint16_t)((_halves << 1) | (_half ? 1 : 0));
    _gaps   = (uint16_t)((_gaps << 1) | (teeth > 1 ? 1 : 0));
    _soon = _half = false;
    if (_locked && _n == RPM_TEETH) _goodMs = millis();
}

void rpm_edge(uint32_t us) {
    if (!_haveLast) { _start(us); return; }

    const uint32_t dt = us - _last;             // right across a wrap
    if (dt < MIN_TOOTH_US) { _noise++; return; }
    if (dt > RPM_HOLD_MS * 1000UL) { _start(us); return; }

    if (_ref == 0) {                            // the first interval sets the scale
        _ref = dt;
        _good = 1;
        _tooth(us, dt, 1);
        return;
    }

    const bool slow = _ref >= SLOW_TOOTH_US;
    if (dt < (slow ? _ref / 2 : _locked ? _ref / 20 * 13 : _ref / 4 * 3)) {    // too soon to be a tooth
        _noise++;
        if (dt >= _ref / 5 * 2) _half = true;
        if (_soon) return;                      // a burst counts against the lock once
        _soon = true;
        if (!_locked && ++_bad > LOCK_MAX_BAD) _start(us);
        return;
    }

    if (!_locked) {
        // Above cranking speed the teeth come evenly. Noise does not.
        if (dt > (slow ? _ref * 2 : _ref / 4 * 5)) { _start(us); return; }
        _tooth(us, dt, 1);
        if (++_good >= (_rpm ? RELOCK_TEETH : LOCK_TEETH)) {
            _locked = true;
            if (_n == RPM_TEETH) _goodMs = millis();
        }
        return;
    }

    // A long interval has teeth missing from it. Not if an edge was refused on the way:
    // that was the tooth, turned away because noise had just been taken for it.
    uint32_t teeth = 1;
    if (slow) {
        if (dt > _ref * 5 / 2) { _start(us); return; }
    } else if (dt > (_soon ? _ref * 2 : _ref / 5 * 8)) {
        teeth = (dt + _ref / 2) / _ref;
        if (teeth > 3) { _start(us); return; }
    }
    _tooth(us, dt, (uint8_t)teeth);
    if (_count(_halves) >= UNLOCK_HALVES || _count(_gaps) >= UNLOCK_GAPS) _start(us);
}

// ---------------------------------------------------------------------------
// The loop's side
// ---------------------------------------------------------------------------

static bool     _running = false;
static uint32_t _runMs   = 0;
static uint32_t _drops   = 0;
static bool     _dropWaiting = false;
static uint16_t _dropFrom    = 0;

// One turn's tooth periods to rpm. Cranking is uneven, so there it takes the whole
// turn. Above that the teeth are close to even, and noise shows as intervals cut short
// or stretched. They come in pairs, so dropping the three longest and three shortest
// removes them evenly; after a bad turn, what is still far from the middle goes too.
static uint16_t _to_rpm(uint32_t *t) {
    for (uint8_t i = 1; i < RPM_TEETH; i++)         // sort
        for (uint8_t j = i; j > 0 && t[j] < t[j - 1]; j--) {
            const uint32_t x = t[j]; t[j] = t[j - 1]; t[j - 1] = x;
        }
    const uint32_t mid  = (t[RPM_TEETH / 2 - 1] + t[RPM_TEETH / 2]) / 2;
    const bool     slow = mid >= SLOW_TOOTH_US;
    const uint32_t band = slow ? UINT32_MAX : mid / 8;
    const uint8_t  cut  = slow ? 0 : RPM_TEETH / 4;

    uint32_t sum = 0;
    uint8_t  n   = 0;
    for (uint8_t i = cut; i < RPM_TEETH - cut; i++) {
        const uint32_t off = t[i] > mid ? t[i] - mid : mid - t[i];
        if (off <= band) { sum += t[i]; n++; }
    }
    if (n == 0) { sum = mid; n = 1; }               // the middle two were far apart
    return (uint16_t)((60000000UL / RPM_TEETH * n + sum / 2) / sum);
}

void rpm_tick() {
    uint32_t period[RPM_TEETH];
    noInterrupts();
    for (uint8_t i = 0; i < RPM_TEETH; i++) period[i] = _ring[i];
    const bool     ready  = _locked && _n == RPM_TEETH;
    const uint32_t goodMs = _goodMs;
    const uint32_t now    = millis();
    interrupts();

    if (_rpm != 0 || ready) {
        if (now - goodMs > RPM_HOLD_MS) {
            if (_rpm >= RPM_RUNNING) {
                _drops++;
                _dropFrom    = _rpm;
                _dropWaiting = true;
            }
            _rpm = 0;
            noInterrupts();                 // nothing left to follow
            if (millis() - _goodMs > RPM_HOLD_MS) {
                _locked = false;
                _n = 0;
                _haveLast = false;
            }
            interrupts();
        } else if (ready) {
            _rpm = _to_rpm(period);
        }
        // Neither: finding the teeth again after a dropout. Keep the last reading.
    }

    if (_rpm >= RPM_RUNNING) { _running = true; _runMs = now; }
    else if (_running && now - _runMs >= RPM_STOPPED_MS) _running = false;
}

uint16_t rpm()                { return _rpm; }
bool     rpm_engine_running() { return _running; }

bool rpm_take_drop(uint16_t *from) {
    if (!_dropWaiting) return false;
    _dropWaiting = false;
    *from = _dropFrom;
    return true;
}

void rpm_stats(RpmStats *out) {
    noInterrupts();
    out->teeth   = _teeth;
    out->noise   = _noise;
    out->missed  = _missed;
    out->relocks = _relocks;
    out->toothUs = _toothUs;
    out->locked  = _locked;
    interrupts();
    out->drops   = _drops;
}

void rpm_clear_counters() {
    noInterrupts();
    _teeth = _noise = _missed = _relocks = 0;
    interrupts();
    _drops = 0;
}
