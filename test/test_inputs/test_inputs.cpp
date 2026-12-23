// The press filter in inputs.cpp: bounce, noise spikes and a stalled loop.
// Run with: pio test -e native

#include <unity.h>
#include "sim.h"
#include "pins.h"

static int _presses[INPUT_COUNT];
static uint32_t _lastAt;

// What loop() does with the queue.
static void drain() {
    InputEvent e;
    while (inputs_pop(&e)) {
        _presses[e.id]++;
        _lastAt = e.at_ms;
    }
}

// A loop pass every millisecond, or none at all while the loop is stalled.
static void run(uint32_t ms, bool stalled = false) {
    while (ms--) {
        sim.ms++;
        if (!stalled) drain();
    }
}

static void bounce(uint32_t pin) {
    for (int i = 0; i < 6; i++) sim_contact(pin, i % 2 == 0);
}

void setUp() {
    for (uint32_t pin = 0; pin < SIM_PINS; pin++) sim_contact(pin, false);
    run(1000);
    memset(_presses, 0, sizeof(_presses));
}
void tearDown() {}

static void test_a_press_is_one_event_two_ms_after_the_contact_closed() {
    sim_contact(PIN_SHIFT_UP, true);
    const uint32_t closed = sim.ms;
    run(1);
    TEST_ASSERT_EQUAL(0, _presses[INPUT_SHIFT_UP]);
    run(1);
    TEST_ASSERT_EQUAL(1, _presses[INPUT_SHIFT_UP]);
    TEST_ASSERT_EQUAL_UINT32(closed, _lastAt);

    run(500);                                   // held
    sim_contact(PIN_SHIFT_UP, false);
    run(100);
    TEST_ASSERT_EQUAL(1, _presses[INPUT_SHIFT_UP]);
}

static void test_bounce_is_not_a_second_press() {
    bounce(PIN_SHIFT_DOWN);
    sim_contact(PIN_SHIFT_DOWN, true);
    run(40);
    bounce(PIN_SHIFT_DOWN);                     // letting go: closed again for 10 ms
    run(5);
    sim_contact(PIN_SHIFT_DOWN, true);
    run(10);
    sim_contact(PIN_SHIFT_DOWN, false);
    run(20);
    sim_contact(PIN_SHIFT_DOWN, true);          // still within 25 ms of the last contact
    run(10);
    sim_contact(PIN_SHIFT_DOWN, false);
    run(100);
    TEST_ASSERT_EQUAL(1, _presses[INPUT_SHIFT_DOWN]);
}

static void test_a_quick_second_press_counts() {
    for (int i = 0; i < 2; i++) {
        sim_contact(PIN_SHIFT_DOWN, true);
        run(30);
        sim_contact(PIN_SHIFT_DOWN, false);
        run(30);
    }
    TEST_ASSERT_EQUAL(2, _presses[INPUT_SHIFT_DOWN]);
}

static void test_noise_never_counts_and_does_not_mask_a_press() {
    for (uint32_t gap = 0; gap < 30; gap++) {
        setUp();
        for (int i = 0; i < 50; i++) {          // a spike every 3 ms
            sim_contact(PIN_SHIFT_UP, true);
            sim_contact(PIN_SHIFT_UP, false);
            run(3);
        }
        TEST_ASSERT_EQUAL(0, _presses[INPUT_SHIFT_UP]);

        sim_contact(PIN_SHIFT_UP, true);
        sim_contact(PIN_SHIFT_UP, false);
        run(gap);
        sim_contact(PIN_SHIFT_UP, true);
        run(40);
        sim_contact(PIN_SHIFT_UP, false);
        run(100);
        TEST_ASSERT_EQUAL(1, _presses[INPUT_SHIFT_UP]);
    }
}

static void test_presses_inside_a_loop_stall_are_kept_and_noise_is_not() {
    for (int i = 0; i < 2; i++) {
        bounce(PIN_SHIFT_DOWN);
        sim_contact(PIN_SHIFT_DOWN, true);
        run(40, true);
        sim_contact(PIN_SHIFT_DOWN, false);
        bounce(PIN_SHIFT_DOWN);
        sim_contact(PIN_SHIFT_DOWN, false);
        run(60, true);
        sim_contact(PIN_SHIFT_UP, true);
        sim_contact(PIN_SHIFT_UP, false);
    }
    drain();
    TEST_ASSERT_EQUAL(2, _presses[INPUT_SHIFT_DOWN]);
    TEST_ASSERT_EQUAL(0, _presses[INPUT_SHIFT_UP]);
    TEST_ASSERT_EQUAL_UINT32(0, inputs_dropped());
}

static void test_the_mode_switch_is_a_level_and_gives_no_events() {
    sim_contact(PIN_MANUAL_MODE, true);
    run(100);
    TEST_ASSERT_TRUE(inputs_level(INPUT_MANUAL_MODE));
    sim_contact(PIN_MANUAL_MODE, false);
    run(100);
    TEST_ASSERT_FALSE(inputs_level(INPUT_MANUAL_MODE));
    for (int i = 0; i < INPUT_COUNT; i++) TEST_ASSERT_EQUAL(0, _presses[i]);
}

int main(int, char **) {
    inputs_init();
    UNITY_BEGIN();
    RUN_TEST(test_a_press_is_one_event_two_ms_after_the_contact_closed);
    RUN_TEST(test_bounce_is_not_a_second_press);
    RUN_TEST(test_a_quick_second_press_counts);
    RUN_TEST(test_noise_never_counts_and_does_not_mask_a_press);
    RUN_TEST(test_presses_inside_a_loop_stall_are_kept_and_noise_is_not);
    RUN_TEST(test_the_mode_switch_is_a_level_and_gives_no_events);
    return UNITY_END();
}
