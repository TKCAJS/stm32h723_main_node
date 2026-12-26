// The RPM reading in rpm.cpp against a simulated engine: uneven cranking, hard blips,
// ignition noise, a cable that drops out and a loop that stalls.
// Run with: pio test -e native

#include <unity.h>
#include "sim.h"
#include "rpm.h"

// ---- the engine ----------------------------------------------------------------
// Turns in steps of 5 us. Every pulse, tooth or noise, goes to rpm_edge() with the
// microsecond it happened, as TIM2 would stamp it. The timestamp starts just short of
// its 32-bit wrap, so every test runs across one.

static uint64_t _us;                // since the test program started
static double   _rpmTrue;
static double   _slope;             // rpm per second
static double   _ripple;            // cranking: +/- this fraction, twice a turn
static double   _angle;             // in teeth
static bool     _wire = true;       // false = the sensor cable is out
static int      _missingTooth = -1; // this tooth of the twelve never arrives
static double   _sparks;            // noise bursts per turn
static int      _burst = 3;         // pulses in each
static double   _strayPerSecond;    // noise that has nothing to do with the engine
static double   _sparkAngle;
static uint32_t _rng = 1;
static uint16_t _low, _high;        // readings seen since watch()

static double chance() { _rng = _rng * 1664525u + 1013904223u; return (_rng >> 8) / 16777216.0; }

static void edge(uint32_t late = 0) { rpm_edge((uint32_t)(0xFFFFFFFFu - 200000u + _us + late)); }

static void watch() { _low = 65535; _high = 0; }

static void run(double ms, bool stalled = false) {
    const double dt = 5e-6;
    for (uint64_t end = _us + (uint64_t)(ms * 1000); _us < end; ) {
        _us += 5;
        sim.ms = (uint32_t)(_us / 1000);

        _rpmTrue += _slope * dt;
        if (_rpmTrue < 0) _rpmTrue = 0;
        const double rate = _rpmTrue / 60.0 * RPM_TEETH *
                            (1.0 + _ripple * sin(_angle / RPM_TEETH * 2 * 2 * 3.14159265358979));
        const double before = _angle;
        _angle += rate * dt;
        if (floor(_angle) != floor(before) && _wire &&
            (int)((long long)floor(_angle) % RPM_TEETH) != _missingTooth) edge();

        if (_sparks > 0 && _angle >= _sparkAngle) {     // anywhere between two teeth
            for (int i = 0; i < _burst; i++) edge(i * 40);
            _sparkAngle += RPM_TEETH / _sparks * (0.8 + 0.4 * chance());
        }
        if (_strayPerSecond > 0 && chance() < _strayPerSecond * dt) edge();

        if (_us % 1000 == 0 && !stalled) {
            rpm_tick();
            if (rpm() < _low)  _low  = rpm();
            if (rpm() > _high) _high = rpm();
        }
    }
}

static void at(double rpm) { _rpmTrue = rpm; _slope = 0; }

#define ASSERT_ALWAYS_NEAR(rpm, percent) do { \
    TEST_ASSERT_UINT16_WITHIN((rpm) * (percent) / 100, rpm, _low); \
    TEST_ASSERT_UINT16_WITHIN((rpm) * (percent) / 100, rpm, _high); } while (0)

static RpmStats stats() { RpmStats s; rpm_stats(&s); return s; }

void setUp() {
    _ripple = _sparks = _strayPerSecond = 0;
    _burst = 3;
    _wire = true;
    _missingTooth = -1;
    at(0);
    run(3000);                      // stopped, and known to be
    _sparkAngle = _angle;
    uint16_t from;
    while (rpm_take_drop(&from)) {}
    rpm_clear_counters();
    watch();
}
void tearDown() {}

// ---- tests ---------------------------------------------------------------------

void test_it_reads_right_from_cranking_to_past_the_limiter() {
    const uint16_t speeds[] = { 250, 600, 1200, 3000, 6000, 9000, 11500, 13000, 14500 };
    for (uint16_t s : speeds) {
        at(s);
        run(1500);
        watch();
        rpm_clear_counters();
        run(500);
        ASSERT_ALWAYS_NEAR(s, 1);
        TEST_ASSERT_EQUAL_UINT32(0, stats().noise);
        TEST_ASSERT_EQUAL_UINT32(0, stats().missed);
        TEST_ASSERT_EQUAL_UINT32(0, stats().relocks);
    }
}

void test_uneven_cranking_is_followed() {
    at(250);
    _ripple = 0.4;
    run(1500);
    watch();
    run(3000);
    TEST_ASSERT_GREATER_THAN_UINT16(200, _low);
    TEST_ASSERT_LESS_THAN_UINT16(300, _high);
    TEST_ASSERT_EQUAL_UINT32(0, stats().relocks);
}

void test_an_engine_start_and_a_hard_blip_never_lose_the_teeth() {
    at(250);
    _ripple = 0.4;
    run(1000);
    _slope = 5000;                              // fires up
    run(250);
    _ripple = 0.05;
    at(1500);
    run(500);
    rpm_clear_counters();
    _slope = 40000;                             // 1500 to 13000 in 0.29 s
    for (int i = 0; i < 287; i++) {
        const double before = _rpmTrue;
        run(1);
        // The last turn's average trails a rising engine by up to a turn, never leads it.
        TEST_ASSERT_LESS_THAN(before * 1.05 + 100, rpm());
        TEST_ASSERT_GREATER_THAN(before * 0.95 - 40000 * 60 / before - 100, rpm());
    }
    _slope = -20000;                            // and shut
    run(500);
    at(3000);
    run(100);
    watch();
    run(100);
    ASSERT_ALWAYS_NEAR(3000, 1);
    TEST_ASSERT_EQUAL_UINT32(0, stats().relocks);
    TEST_ASSERT_EQUAL_UINT32(0, stats().missed);
}

void test_ignition_noise_does_not_move_the_reading() {
    const uint16_t speeds[] = { 1300, 5000, 9000, 13000 };
    for (uint16_t s : speeds) {
        at(s);
        _sparks = 2;                            // four cylinders: two sparks a turn
        _sparkAngle = _angle;
        run(1000);
        watch();
        run(5000);
        ASSERT_ALWAYS_NEAR(s, 1);
    }
    TEST_ASSERT_GREATER_THAN_UINT32(1000, stats().noise);
    TEST_ASSERT_EQUAL_UINT32(0, stats().drops);
}

void test_stray_pulses_on_a_running_engine_do_not_move_the_reading() {
    at(5000);
    run(1000);
    _strayPerSecond = 100;
    watch();
    run(10000);
    ASSERT_ALWAYS_NEAR(5000, 3);
    TEST_ASSERT_EQUAL_UINT32(0, stats().drops);
}

void test_it_finds_the_teeth_while_cranking_with_the_ignition_on() {
    at(250);
    _ripple = 0.4;
    _sparks = 2;
    _sparkAngle = _angle;
    run(3000);
    TEST_ASSERT_UINT16_WITHIN(60, 250, rpm());
}

void test_noise_behind_every_tooth_does_not_double_the_reading() {
    at(3000);                                   // slow enough to get past RPM_LIMIT
    run(500);
    _sparks = RPM_TEETH;
    _burst = 1;
    _sparkAngle = floor(_angle) + 1.2;
    for (int i = 0; i < 2000; i++) {            // a fifth of a tooth after each one
        _sparkAngle = floor(_angle) + 1.2;
        const double next = _sparkAngle;
        while (_sparkAngle == next) run(0.005);
        rpm_tick();
        TEST_ASSERT_UINT16_WITHIN(60, 3000, rpm());
    }
}

void test_a_short_dropout_is_bridged() {
    at(9000);
    run(1000);
    watch();
    for (int i = 0; i < 20; i++) {
        _wire = false; run(5 + i * 10);         // up to 195 ms
        _wire = true;  run(200);
    }
    ASSERT_ALWAYS_NEAR(9000, 1);
    TEST_ASSERT_EQUAL_UINT32(0, stats().drops);
}

void test_a_dead_cable_reads_zero_and_is_reported_once() {
    uint16_t from = 0;
    at(9000);
    run(1000);
    _wire = false;
    run(250);
    TEST_ASSERT_UINT16_WITHIN(90, 9000, rpm());
    run(100);
    TEST_ASSERT_EQUAL_UINT16(0, rpm());
    TEST_ASSERT_TRUE(rpm_take_drop(&from));
    TEST_ASSERT_UINT16_WITHIN(90, 9000, from);
    TEST_ASSERT_FALSE(rpm_take_drop(&from));
    TEST_ASSERT_EQUAL_UINT32(1, stats().drops);
    _wire = true;
    run(200);
    TEST_ASSERT_UINT16_WITHIN(90, 9000, rpm());
}

void test_switching_off_is_not_a_drop() {
    uint16_t from;
    at(1300);
    run(1000);
    _slope = -2000;                             // runs down in 0.65 s
    run(1500);
    TEST_ASSERT_EQUAL_UINT16(0, rpm());
    TEST_ASSERT_FALSE(rpm_take_drop(&from));
}

void test_a_stalled_loop_never_reads_as_a_stopped_engine() {
    at(9000);
    run(1000);
    watch();
    for (int i = 0; i < 5; i++) { run(900, true); run(20); }
    ASSERT_ALWAYS_NEAR(9000, 1);
    TEST_ASSERT_TRUE(rpm_engine_running());
    TEST_ASSERT_EQUAL_UINT32(0, stats().drops);
}

void test_the_engine_counts_as_running_until_it_has_been_stopped_two_seconds() {
    TEST_ASSERT_FALSE(rpm_engine_running());
    at(250);
    run(1000);
    TEST_ASSERT_FALSE(rpm_engine_running());    // cranking
    at(1300);
    run(500);
    TEST_ASSERT_TRUE(rpm_engine_running());
    at(0);
    run(1900);
    TEST_ASSERT_EQUAL_UINT16(0, rpm());
    TEST_ASSERT_TRUE(rpm_engine_running());
    run(600);
    TEST_ASSERT_FALSE(rpm_engine_running());
}

void test_stray_pulses_on_a_stopped_engine_are_not_rpm() {
    // Pulses per second. Around 5000 they come as evenly as teeth and would be believed.
    const double rates[] = { 5, 50, 200, 1000, 2000 };
    for (double r : rates) {
        _strayPerSecond = r;
        run(20000);
        TEST_ASSERT_FALSE(rpm_engine_running());
    }
    TEST_ASSERT_LESS_THAN_UINT16(RPM_RUNNING, _high);
}

void test_a_tooth_that_goes_missing_is_filled_in() {
    const uint16_t speeds[] = { 1500, 6000, 13000 };
    for (uint16_t s : speeds) {
        _missingTooth = -1;
        at(s);
        run(1000);
        watch();
        _missingTooth = 5;                      // a weak one, gone every turn
        run(500);
        ASSERT_ALWAYS_NEAR(s, 2);
    }
    TEST_ASSERT_GREATER_THAN_UINT32(100, stats().missed);
}

void test_following_every_other_tooth_is_noticed() {
    at(3000);
    run(500);
    at(6300);                                   // a jump no engine makes
    run(150);
    TEST_ASSERT_UINT16_WITHIN(63, 6300, rpm());
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_it_reads_right_from_cranking_to_past_the_limiter);
    RUN_TEST(test_uneven_cranking_is_followed);
    RUN_TEST(test_an_engine_start_and_a_hard_blip_never_lose_the_teeth);
    RUN_TEST(test_ignition_noise_does_not_move_the_reading);
    RUN_TEST(test_stray_pulses_on_a_running_engine_do_not_move_the_reading);
    RUN_TEST(test_it_finds_the_teeth_while_cranking_with_the_ignition_on);
    RUN_TEST(test_noise_behind_every_tooth_does_not_double_the_reading);
    RUN_TEST(test_a_short_dropout_is_bridged);
    RUN_TEST(test_a_dead_cable_reads_zero_and_is_reported_once);
    RUN_TEST(test_switching_off_is_not_a_drop);
    RUN_TEST(test_a_stalled_loop_never_reads_as_a_stopped_engine);
    RUN_TEST(test_the_engine_counts_as_running_until_it_has_been_stopped_two_seconds);
    RUN_TEST(test_stray_pulses_on_a_stopped_engine_are_not_rpm);
    RUN_TEST(test_a_tooth_that_goes_missing_is_filled_in);
    RUN_TEST(test_following_every_other_tooth_is_noticed);
    return UNITY_END();
}
