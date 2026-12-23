// Gearbox state machine against a simulated clutch servo and rear node.
// Run with: pio test -e native

#include <unity.h>
#include "sim.h"

void setUp() {}
void tearDown() {}

static const ClutchCal *cal() { return clutch_cal(); }

static void expect_shift(int i, bool up, uint16_t ms, uint16_t ignCutMs, uint8_t target) {
    TEST_ASSERT_TRUE_MESSAGE(i < sim.shiftCount, "shift command was never sent");
    TEST_ASSERT_EQUAL(up, sim.shifts[i].up);
    TEST_ASSERT_EQUAL_UINT16(ms, sim.shifts[i].ms);
    TEST_ASSERT_EQUAL_UINT16(ignCutMs, sim.shifts[i].ignCutMs);
    TEST_ASSERT_EQUAL_UINT8(target, sim.shifts[i].target);
}

// ---------------------------------------------------------------------------
// Upshift
// ---------------------------------------------------------------------------

static void test_upshift_sends_one_pulse_and_completes_on_time() {
    sim_reset(2);
    gearbox_shift_up_pressed();

    TEST_ASSERT_EQUAL(GB_UPSHIFTING, gearbox_state());
    TEST_ASSERT_EQUAL(1, sim.shiftCount);
    expect_shift(0, true, 150, 30, 3);

    sim_run(149);
    TEST_ASSERT_EQUAL(GB_UPSHIFTING, gearbox_state());
    sim_run(1);
    // Lands in the expected gear's idle state without waiting for the rear node.
    TEST_ASSERT_EQUAL(GB_IDLE_GEAR_3, gearbox_state());

    // An upshift is an ignition cut, never a clutch move.
    TEST_ASSERT_EQUAL_UINT16(cal()->engagedCounts, clutch_commanded());
}

static void test_upshift_timing_follows_the_calibration() {
    sim_reset(2);
    const char *err = "";
    TEST_ASSERT_TRUE(clutch_cal_set("shift_up_ms", 80, &err));
    TEST_ASSERT_TRUE(clutch_cal_set("ign_cut_ms", 12, &err));

    gearbox_shift_up_pressed();
    expect_shift(0, true, 80, 12, 3);

    sim_run(79);
    TEST_ASSERT_EQUAL(GB_UPSHIFTING, gearbox_state());
    sim_run(1);
    TEST_ASSERT_EQUAL(GB_IDLE_GEAR_3, gearbox_state());
}

static void test_no_upshift_from_sixth_and_no_downshift_from_first() {
    sim_reset(6);
    uint32_t rejected = gearbox_rejected_count();
    gearbox_shift_up_pressed();
    TEST_ASSERT_EQUAL(GB_IDLE_GEAR_6, gearbox_state());

    sim_reset(1);
    gearbox_shift_down_pressed();       // 1st -> N is the neutral button's job
    TEST_ASSERT_EQUAL(GB_IDLE_GEAR_1, gearbox_state());

    TEST_ASSERT_EQUAL(0, sim.shiftCount);
    TEST_ASSERT_EQUAL_UINT32(rejected + 2, gearbox_rejected_count());
}

// ---------------------------------------------------------------------------
// Downshift
// ---------------------------------------------------------------------------

static void test_downshift_waits_for_the_clutch_before_shifting() {
    sim_reset(3);
    gearbox_shift_down_pressed();

    TEST_ASSERT_EQUAL(GB_DOWNSHIFT_CLUTCH_ENGAGING, gearbox_state());
    TEST_ASSERT_EQUAL_UINT16(cal()->disengagedCounts, clutch_commanded());
    TEST_ASSERT_EQUAL_MESSAGE(0, sim.shiftCount, "shift sent before the clutch was confirmed pulled");

    // Not a millisecond before the servo is seen past the trigger.
    while (clutch_position() < cal()->triggerCounts) {
        TEST_ASSERT_EQUAL(0, sim.shiftCount);
        sim_step();
    }
    TEST_ASSERT_EQUAL(GB_DOWNSHIFT_SHIFTING, gearbox_state());
    expect_shift(0, false, 150, 0, 2);

    sim_run(150);
    TEST_ASSERT_EQUAL(GB_IDLE_GEAR_2, gearbox_state());
    TEST_ASSERT_EQUAL_UINT16(cal()->engagedCounts, clutch_commanded());
}

static void test_downshift_is_aborted_when_the_servo_never_gets_there() {
    sim_reset(3);
    sim.servoRate = 0;                  // jammed
    uint32_t aborts = gearbox_abort_count();

    gearbox_shift_down_pressed();
    sim_run(499);
    TEST_ASSERT_EQUAL(GB_DOWNSHIFT_CLUTCH_ENGAGING, gearbox_state());
    sim_run(2);

    TEST_ASSERT_EQUAL(GB_IDLE_GEAR_3, gearbox_state());
    TEST_ASSERT_EQUAL_MESSAGE(0, sim.shiftCount, "shifted against drive");
    TEST_ASSERT_EQUAL_UINT32(aborts + 1, gearbox_abort_count());
    TEST_ASSERT_EQUAL_UINT16(cal()->engagedCounts, clutch_commanded());
}

static void test_downshift_is_aborted_on_stale_feedback() {
    sim_reset(3);
    sim.servoLink = false;              // the arm moves, but nothing confirms it
    uint32_t aborts = gearbox_abort_count();

    gearbox_shift_down_pressed();
    sim_run(499);
    TEST_ASSERT_EQUAL_UINT16(cal()->disengagedCounts, sim.servoPos);    // it really is pulled
    sim_run(2);

    TEST_ASSERT_EQUAL(GB_IDLE_GEAR_3, gearbox_state());
    TEST_ASSERT_EQUAL_MESSAGE(0, sim.shiftCount, "shifted on a position nobody confirmed");
    TEST_ASSERT_EQUAL_UINT32(aborts + 1, gearbox_abort_count());
}

// ---------------------------------------------------------------------------
// Neutral
// ---------------------------------------------------------------------------

static void test_neutral_from_first_is_a_half_upshift_without_ignition_cut() {
    sim_reset(1);
    gearbox_neutral_pressed();
    TEST_ASSERT_EQUAL(GB_NEUTRAL_UP_SHIFTING, gearbox_state());
    expect_shift(0, true, 40, 0, 0);
    sim_run(40);
    TEST_ASSERT_EQUAL(GB_IDLE_NEUTRAL, gearbox_state());
}

static void test_neutral_from_second_is_a_half_downshift() {
    sim_reset(2);
    gearbox_neutral_pressed();
    TEST_ASSERT_EQUAL(GB_NEUTRAL_DOWN_SHIFTING, gearbox_state());
    expect_shift(0, false, 40, 0, 0);
    sim_run(40);
    TEST_ASSERT_EQUAL(GB_IDLE_NEUTRAL, gearbox_state());
}

static void test_neutral_button_does_nothing_above_second() {
    sim_reset(4);
    uint32_t rejected = gearbox_rejected_count();
    gearbox_neutral_pressed();
    TEST_ASSERT_EQUAL(GB_IDLE_GEAR_4, gearbox_state());
    TEST_ASSERT_EQUAL(0, sim.shiftCount);
    TEST_ASSERT_EQUAL_UINT32(rejected + 1, gearbox_rejected_count());
}

// ---------------------------------------------------------------------------
// THE RULE: nothing leaves neutral before the clutch is confirmed in
// ---------------------------------------------------------------------------

static void test_leaving_neutral_needs_the_clutch_pulled() {
    sim_reset(0);
    gearbox_shift_down_pressed();
    TEST_ASSERT_EQUAL(GB_WAITING_FOR_CLUTCH_SHIFT_DOWN, gearbox_state());

    // Nobody pulls it: back to neutral, nothing sent.
    sim_run(999);
    TEST_ASSERT_EQUAL(GB_WAITING_FOR_CLUTCH_SHIFT_DOWN, gearbox_state());
    sim_run(1);
    TEST_ASSERT_EQUAL(GB_IDLE_NEUTRAL, gearbox_state());
    TEST_ASSERT_EQUAL(0, sim.shiftCount);

    // The rider pulls the paddle first, then asks: a full downshift into 1st.
    sim_paddle(true);
    sim_run(100);
    gearbox_shift_down_pressed();
    sim_run(3);                         // two readings made since
    TEST_ASSERT_EQUAL(GB_NEUTRAL_DOWN_SHIFTING, gearbox_state());
    expect_shift(0, false, 150, 0, 1);

    // And up into 2nd the same way, with no ignition cut.
    sim_reset(0);
    sim_paddle(true);
    sim_run(100);
    gearbox_shift_up_pressed();
    sim_run(3);
    TEST_ASSERT_EQUAL(GB_NEUTRAL_UP_SHIFTING, gearbox_state());
    expect_shift(0, true, 150, 0, 2);
}

static void test_a_press_in_neutral_waits_for_a_clutch_pulled_afterwards() {
    sim_reset(0);
    gearbox_shift_down_pressed();
    sim_run(700);
    gearbox_shift_down_pressed();       // pressed again: the wait starts over
    sim_run(700);
    TEST_ASSERT_EQUAL(GB_WAITING_FOR_CLUTCH_SHIFT_DOWN, gearbox_state());

    sim_paddle(true);
    while (clutch_position() < cal()->triggerCounts) {
        TEST_ASSERT_EQUAL_MESSAGE(0, sim.shiftCount, "left neutral before the clutch was in");
        sim_step();
    }
    expect_shift(0, false, 150, 0, 1);
    sim_run(400);
    TEST_ASSERT_EQUAL(GB_IDLE_GEAR_1, gearbox_state());
}

static void test_the_last_press_decides_the_way_out_of_neutral() {
    sim_reset(0);
    gearbox_shift_down_pressed();
    gearbox_shift_up_pressed();
    sim_paddle(true);
    sim_run(500);
    TEST_ASSERT_EQUAL(1, sim.shiftCount);
    TEST_ASSERT_EQUAL_UINT8(2, sim.gear);
}

// The servo stops answering with the clutch in, and the driver lets it out. The
// last reading still counts as fresh, and still says "in".
static void test_a_reading_from_before_the_press_is_not_enough() {
    sim_reset(0);
    sim_paddle(true);
    sim_run(100);
    sim.servoMute = true;
    sim_paddle(false);
    sim_run(5);
    sim_paddle(true);                   // told to go back in, but nobody has seen it there
    sim_run(1);
    TEST_ASSERT_TRUE(clutch_disengaged());
    gearbox_shift_down_pressed();
    sim_run(1500);
    TEST_ASSERT_EQUAL(0, sim.shiftCount);
}

static void test_a_clutch_on_its_way_out_is_not_enough() {
    sim_reset(0);
    sim_paddle(true);
    sim_run(100);
    sim_paddle(false);
    sim_run(1);
    TEST_ASSERT_TRUE_MESSAGE(clutch_disengaged(), "the test let the clutch out too far");
    gearbox_shift_down_pressed();
    sim_run(1500);
    TEST_ASSERT_EQUAL(0, sim.shiftCount);
}

// The driver lets go, asks for a gear and pulls again, and the loop hangs. The first
// reading to come in after that was made with the clutch still in.
static void test_a_reading_from_before_a_loop_stall_is_not_enough() {
    for (int passes = 1; passes <= 4; passes++) {
        for (uint32_t stall = 0; stall <= 300; stall++) {
            sim_reset(0);
            sim_paddle(true);
            sim_run(100);
            sim_paddle(false);
            sim_run(1);
            gearbox_shift_up_pressed();
            sim_paddle(true);
            sim_run(passes);
            sim_stall(stall);
            while (sim.shiftCount == 0) sim_step();

            // The box starts to move some 25 ms after the command.
            sim_run(20);
            TEST_ASSERT_TRUE_MESSAGE(sim.servoPos >= cal()->triggerCounts, "left neutral with the clutch out");
        }
    }
}

// The driver lets go as soon as the shift is on its way.
static void run_clutch_stays_in(uint8_t from, bool up) {
    sim_reset(from);
    sim_paddle(from == 0);
    sim_run(100);
    if (up) gearbox_shift_up_pressed();
    else    gearbox_shift_down_pressed();
    while (sim.shiftCount == 0) sim_step();
    sim_paddle(false);

    const uint32_t sentMs = sim.ms;
    while (sim.ms - sentMs < 249) {
        sim_step();
        TEST_ASSERT_EQUAL_UINT16(cal()->disengagedCounts, clutch_commanded());
    }
    sim_run(5);
    TEST_ASSERT_EQUAL_UINT16(cal()->engagedCounts, clutch_commanded());
}

static void test_the_clutch_stays_in_until_the_box_has_left_neutral() {
    run_clutch_stays_in(0, false);      // N -> 1st
    run_clutch_stays_in(0, true);       // N -> 2nd
    run_clutch_stays_in(2, false);      // 2nd -> 1st, past neutral
}

// N -> 1st does not engage and the clutch goes out. This node expected 1st, the
// box is still in neutral, and an up press must not be taken for 1st -> 2nd.
static void test_a_shift_that_did_not_engage_still_needs_the_clutch() {
    for (int silent = 0; silent < 2; silent++) {
        for (uint32_t wait = 50; wait <= 1200; wait += 50) {
            sim_reset(0);
            sim.rearResponds = false;
            sim.rearSilent   = silent;
            sim_paddle(true);
            sim_run(100);
            gearbox_shift_down_pressed();
            sim_run(3);
            TEST_ASSERT_EQUAL(1, sim.shiftCount);
            sim_paddle(false);
            sim_run(wait);
            gearbox_shift_up_pressed();
            sim_run(1600);
            TEST_ASSERT_EQUAL(1, sim.shiftCount);
            TEST_ASSERT_EQUAL(GB_IDLE_NEUTRAL, gearbox_state());
        }
    }
}

// 2nd -> 1st stops in neutral, with and without the rear node's word for it.
static void test_a_shift_that_stopped_in_neutral_needs_the_clutch() {
    for (int silent = 0; silent < 2; silent++) {
        sim_reset(2);
        sim.boxStopsAt = 0;
        sim.rearSilent = silent;
        gearbox_shift_down_pressed();
        sim_run(700);
        TEST_ASSERT_EQUAL(1, sim.shiftCount);
        TEST_ASSERT_EQUAL(GB_IDLE_NEUTRAL, gearbox_state());

        sim.boxStopsAt = -1;
        gearbox_shift_down_pressed();
        sim_run(500);
        TEST_ASSERT_EQUAL_MESSAGE(1, sim.shiftCount, "left neutral with the clutch out");
        sim_paddle(true);
        sim_run(500);
        TEST_ASSERT_EQUAL(2, sim.shiftCount);
        TEST_ASSERT_EQUAL_UINT8(1, sim.gear);
    }
}

// 1st -> 2nd without the clutch, no gear reported at all: it may have stopped in
// neutral, so the next shift asks for the clutch. In 4th there is no such doubt.
static void test_no_gear_report_next_to_neutral_needs_the_clutch() {
    sim_reset(1);
    sim.gearValid  = false;
    sim.rearSilent = true;
    gearbox_shift_up_pressed();
    TEST_ASSERT_EQUAL(GB_WAITING_FOR_CLUTCH_SHIFT_UP, gearbox_state());
    sim_run(1100);
    TEST_ASSERT_EQUAL(0, sim.shiftCount);

    sim_reset(4);
    sim.gearValid  = false;
    sim.rearSilent = true;
    gearbox_shift_up_pressed();
    TEST_ASSERT_EQUAL(1, sim.shiftCount);
}

// 1st -> 2nd stops in neutral and a plug comes out. The first reports to arrive when
// it is back in had been waiting, and still say 1st: an up press must not go by them.
// `shownMs` is when the gear switch says neutral, the shift being over after 280 ms.
// `contactMs` is how often a bad contact lets a report through, 1 = a good one.
static void run_old_reports(uint32_t shownMs, uint32_t outAfterMs, uint32_t pressMs, uint32_t contactMs) {
    char what[96];
    snprintf(what, sizeof(what), "neutral after %u ms, out after %u, press %u ms before it is in, contact every %u",
             (unsigned)shownMs, (unsigned)outAfterMs, (unsigned)pressMs, (unsigned)contactMs);
    sim_reset(1);
    sim.boxStopsAt    = 0;
    sim.rearConfirmMs = (uint16_t)shownMs;
    gearbox_shift_up_pressed();
    sim_run(outAfterMs);
    sim.reportsPerMs = 0;
    sim_run(1500 - pressMs);
    sim.boxStopsAt    = -1;
    sim.rearConfirmMs = 250;
    gearbox_shift_up_pressed();
    sim_run(pressMs);
    for (int i = 0; i < 30; i++) {
        sim.reportsPerMs = 1;
        sim_step();
        if (i % 3 == 2) gearbox_shift_up_pressed();
        if (contactMs > 1) sim.reportsPerMs = 0;
        sim_run(contactMs - 1);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(0, sim.gear, what);
    }

    // Everything in order again: it knows this is neutral, and goes with the clutch.
    sim.reportsPerMs = SIM_QUEUE;
    sim_run(1500);
    TEST_ASSERT_EQUAL_MESSAGE(GB_IDLE_NEUTRAL, gearbox_state(), what);
    sim_paddle(true);
    sim_run(100);
    gearbox_shift_up_pressed();
    sim_run(500);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(2, sim.gear, what);
}

static void test_reports_that_had_to_wait_are_not_believed() {
    for (uint32_t shown = 250; shown <= 460; shown += 70) {
        for (uint32_t out = 1; out < 600; out += 23) {
            for (uint32_t press = 10; press <= 910; press += 100) {
                run_old_reports(shown, out, press, 1);
                run_old_reports(shown, out, press, 7);
                run_old_reports(shown, out, press, 40);
            }
        }
    }
}

// 2nd -> 1st is missed with a plug out. The next try gets through as the plug makes
// contact for a moment, and stops in neutral. What comes in with it is the report on
// the one before, "over, still in 2nd": that must not pass for this one.
static void test_a_late_report_on_the_shift_before_is_not_taken_for_this_one() {
    for (uint32_t contactMs = 1; contactMs <= 60; contactMs++) {
        sim_reset(2);
        sim.boxStopsAt = 2;
        gearbox_shift_down_pressed();
        while (sim.shiftCount == 0) sim_step();
        sim.reportsPerMs = 0;
        sim_run(700);

        sim_paddle(true);
        sim_run(100);
        sim.boxStopsAt = 0;
        gearbox_shift_down_pressed();
        sim_run(2);
        sim.reportsPerMs = 1;
        sim_run(contactMs);
        TEST_ASSERT_EQUAL(2, sim.shiftCount);
        sim.reportsPerMs = 0;
        sim_paddle(false);
        sim_run(800);
        TEST_ASSERT_EQUAL_UINT8(0, sim.gear);

        sim.boxStopsAt = -1;
        for (int i = 0; i < 30; i++) {
            gearbox_shift_up_pressed();
            sim.reportsPerMs = 1;
            sim_step();
            TEST_ASSERT_EQUAL_MESSAGE(2, sim.shiftCount, "left neutral with the clutch out");
        }
    }
}

static void test_manual_mode_obeys_the_rule() {
    sim_reset(0);
    sim.manual = true;
    sim_run(1);
    gearbox_manual_shift(true);
    gearbox_manual_shift(false);
    TEST_ASSERT_EQUAL_MESSAGE(0, sim.shiftCount, "left neutral with the clutch out");

    sim_paddle(true);
    sim_run(100);
    gearbox_manual_shift(true);
    TEST_ASSERT_EQUAL(1, sim.shiftCount);
    sim_paddle(false);
    sim_run(200);
    TEST_ASSERT_EQUAL_UINT16(cal()->disengagedCounts, clutch_commanded());
    sim_run(100);
    TEST_ASSERT_EQUAL_UINT8(2, sim.gear);
    TEST_ASSERT_EQUAL_UINT16(cal()->engagedCounts, clutch_commanded());

    sim_run(200);
    gearbox_manual_shift(false);        // 2nd -> 1st goes past neutral
    TEST_ASSERT_EQUAL(1, sim.shiftCount);
    gearbox_manual_shift(true);         // 2nd -> 3rd does not
    TEST_ASSERT_EQUAL(2, sim.shiftCount);
}

// ---------------------------------------------------------------------------
// Presses faster than the box
// ---------------------------------------------------------------------------

// Presses `gap` ms apart, then enough time to work them off.
static void press_all(uint8_t from, const char *presses, uint32_t gap) {
    sim_reset(from);
    for (const char *p = presses; *p; p++) {
        if (*p == 'U') gearbox_shift_up_pressed();
        else           gearbox_shift_down_pressed();
        sim_run(gap);
    }
    sim_run(3000);
}

static void test_every_quick_press_counts() {
    static const struct { uint8_t from; const char *presses; uint8_t to; } cases[] = {
        { 2, "UU", 4 }, { 5, "UU", 6 }, { 5, "DD", 3 }, { 5, "DDD", 2 },
        { 3, "UD", 3 }, { 4, "DU", 4 }, { 3, "UUD", 4 }, { 3, "UDU", 4 },
        { 5, "DUD", 4 }, { 5, "DDU", 4 }, { 5, "UUD", 5 }, { 2, "UUU", 5 },
        { 4, "UDD", 3 }, { 4, "DUU", 5 }, { 3, "UUDD", 3 }, { 2, "UUUUUU", 6 },
    };
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        for (uint32_t gap = 0; gap <= 400; gap += 10) {
            press_all(cases[i].from, cases[i].presses, gap);
            char what[48];
            snprintf(what, sizeof(what), "%u %s, %u ms apart", cases[i].from, cases[i].presses, (unsigned)gap);
            TEST_ASSERT_EQUAL_UINT8_MESSAGE(cases[i].to, sim.gear, what);
            TEST_ASSERT_EQUAL_MESSAGE(GB_IDLE_NEUTRAL + cases[i].to, gearbox_state(), what);
            TEST_ASSERT_EQUAL_MESSAGE(0, sim.rearIgnored, what);
            TEST_ASSERT_EQUAL_UINT16_MESSAGE(cal()->engagedCounts, clutch_commanded(), what);
        }
    }
}

static void test_a_missed_shift_is_noticed_and_the_next_press_is_right() {
    sim_reset(3);
    sim.rearResponds = false;
    uint32_t timeouts = gearbox_timeout_count();
    gearbox_shift_up_pressed();
    gearbox_shift_up_pressed();         // queued behind it, and dropped with it
    sim_run(GEARBOX_SHIFT_TIMEOUT_MS);
    TEST_ASSERT_EQUAL(GB_IDLE_GEAR_3, gearbox_state());
    TEST_ASSERT_EQUAL_UINT32(timeouts + 1, gearbox_timeout_count());

    sim.rearResponds = true;
    sim_run(200);
    TEST_ASSERT_EQUAL(1, sim.shiftCount);
    gearbox_shift_up_pressed();
    expect_shift(1, true, 150, 30, 4);
}

static void test_a_stack_does_not_hang_at_the_bite_point() {
    sim_reset(5);
    gearbox_shift_down_pressed();
    gearbox_shift_down_pressed();
    TEST_ASSERT_TRUE(sim_run_until(GB_DOWNSHIFT_SHIFTING, 200));
    sim.rearResponds   = false;         // the first shift never lands
    sim.confirmPending = false;
    TEST_ASSERT_TRUE(sim_run_until(GB_DOWNSHIFT_TO_BITE_POINT, 200));

    // Meanwhile the driver may hold the clutch in further than the bite point.
    sim_paddle(true);
    sim_run(2);
    TEST_ASSERT_EQUAL_UINT16(cal()->disengagedCounts, clutch_commanded());
    sim_paddle(false);

    sim_run(600);
    TEST_ASSERT_EQUAL(GB_IDLE_GEAR_5, gearbox_state());
    TEST_ASSERT_EQUAL_UINT8(0, gearbox_target_gear());
    TEST_ASSERT_EQUAL_UINT16(cal()->engagedCounts, clutch_commanded());
}

// ---------------------------------------------------------------------------
// Stacked downshifts
// ---------------------------------------------------------------------------

// 5th, three quick down presses: must end in 2nd after exactly three shifts.
static void run_stack_5_to_2(uint16_t rearConfirmMs, bool expectBiteHold) {
    sim_reset(5);
    sim.rearConfirmMs = rearConfirmMs;
    uint32_t aborts = gearbox_abort_count();

    gearbox_shift_down_pressed();
    gearbox_shift_down_pressed();
    gearbox_shift_down_pressed();
    TEST_ASSERT_EQUAL(2, sim.stackCount);
    TEST_ASSERT_EQUAL_UINT8(3, sim.stacks[0]);
    TEST_ASSERT_EQUAL_UINT8(2, sim.stacks[1]);
    TEST_ASSERT_EQUAL_UINT8(2, gearbox_target_gear());

    bool sawBiteHold = false;
    for (int i = 0; i < 3000; i++) {
        sim_step();
        if (gearbox_state() == GB_DOWNSHIFT_TO_BITE_POINT) {
            sawBiteHold = true;
            TEST_ASSERT_EQUAL_UINT16(cal()->biteCounts, clutch_commanded());
        }
        // No shift may ever be sent with the clutch short of the trigger.
        if (gearbox_state() == GB_DOWNSHIFT_SHIFTING && i > 0)
            TEST_ASSERT_TRUE(sim.servoCmd == cal()->disengagedCounts);
    }

    TEST_ASSERT_EQUAL(3, sim.shiftCount);
    expect_shift(0, false, 150, 0, 4);
    expect_shift(1, false, 150, 0, 3);
    expect_shift(2, false, 150, 0, 2);
    TEST_ASSERT_EQUAL_UINT8(2, sim.gear);
    TEST_ASSERT_EQUAL(GB_IDLE_GEAR_2, gearbox_state());
    TEST_ASSERT_EQUAL_UINT8(0, gearbox_target_gear());
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(0, sim.stacks[sim.stackCount - 1], "the display was never told the stack cleared");
    TEST_ASSERT_EQUAL_UINT16(cal()->engagedCounts, clutch_commanded());
    TEST_ASSERT_EQUAL_UINT32(aborts, gearbox_abort_count());
    TEST_ASSERT_EQUAL(expectBiteHold, sawBiteHold);
}

static void test_stack_when_the_rear_node_confirms_after_the_pulse() { run_stack_5_to_2(250, true); }
static void test_stack_when_the_rear_node_confirms_during_the_pulse() { run_stack_5_to_2(100, false); }

static void test_stack_never_goes_below_first() {
    sim_reset(2);
    for (int i = 0; i < 4; i++) gearbox_shift_down_pressed();
    TEST_ASSERT_EQUAL_UINT8(1, gearbox_target_gear());

    sim_run(2000);
    TEST_ASSERT_EQUAL(1, sim.shiftCount);
    TEST_ASSERT_EQUAL_UINT8(1, sim.gear);
    TEST_ASSERT_EQUAL(GB_IDLE_GEAR_1, gearbox_state());
}

static void test_an_up_press_cancels_the_stack_but_not_the_shift_in_flight() {
    sim_reset(5);
    gearbox_shift_down_pressed();
    gearbox_shift_down_pressed();
    TEST_ASSERT_EQUAL_UINT8(3, gearbox_target_gear());

    gearbox_shift_up_pressed();
    TEST_ASSERT_EQUAL_UINT8(0, gearbox_target_gear());

    sim_run(2000);
    TEST_ASSERT_EQUAL(1, sim.shiftCount);
    TEST_ASSERT_EQUAL_UINT8(4, sim.gear);
    TEST_ASSERT_EQUAL(GB_IDLE_GEAR_4, gearbox_state());
}

static void test_a_stack_is_dropped_when_the_downshift_aborts() {
    sim_reset(5);
    sim.servoRate = 0;
    gearbox_shift_down_pressed();
    gearbox_shift_down_pressed();
    sim_run(600);

    TEST_ASSERT_EQUAL(0, sim.shiftCount);
    TEST_ASSERT_EQUAL_UINT8(0, gearbox_target_gear());
    TEST_ASSERT_EQUAL(GB_IDLE_GEAR_5, gearbox_state());
}

// ---------------------------------------------------------------------------
// Manual mode
// ---------------------------------------------------------------------------

static void test_manual_mode_sends_raw_pulses_one_at_a_time() {
    sim_reset(3);
    sim.manual = true;
    sim_run(1);

    gearbox_manual_shift(true);
    gearbox_manual_shift(true);         // ignored: one is still in progress
    TEST_ASSERT_EQUAL(1, sim.shiftCount);
    expect_shift(0, true, MANUAL_SHIFT_DURATION_MS, IGN_CUT_DEFAULT_MS, GEAR_UNKNOWN);

    // The cut, the pulse and the rear node's settling time: it would not hear one.
    const int busyMs = IGN_CUT_DEFAULT_MS + MANUAL_SHIFT_DURATION_MS + 100;
    sim_run(busyMs - 1);
    gearbox_manual_shift(false);
    TEST_ASSERT_EQUAL(1, sim.shiftCount);
    sim_run(1);
    gearbox_manual_shift(false);
    TEST_ASSERT_EQUAL(2, sim.shiftCount);
    expect_shift(1, false, MANUAL_SHIFT_DURATION_MS, 0, GEAR_UNKNOWN);

    // Away from neutral, manual mode never touches the clutch.
    TEST_ASSERT_EQUAL_UINT16(cal()->engagedCounts, clutch_commanded());
}

static void test_leaving_manual_mode_resyncs_to_the_reported_gear() {
    sim_reset(3);
    gearbox_shift_down_pressed();       // leave a shift half done
    sim.manual = true;
    sim_run(1);
    sim.gear = 5;                       // the rider shifted by hand meanwhile
    sim_run(1);
    sim.manual = false;
    sim_run(1);

    TEST_ASSERT_EQUAL(GB_IDLE_GEAR_5, gearbox_state());
    TEST_ASSERT_EQUAL_UINT8(5, gearbox_gear());
}

// ---------------------------------------------------------------------------
// Shift timing log
// ---------------------------------------------------------------------------

static void test_a_confirmed_shift_is_logged_with_its_time() {
    sim_reset(2);
    sim.rpm = 9000;
    sim_run(1);
    sim.rearConfirmMs = 180;
    uint32_t total = shift_log_total(), failed = shift_log_failed();

    gearbox_shift_up_pressed();
    sim_run(400);

    TEST_ASSERT_EQUAL_UINT32(total + 1, shift_log_total());
    TEST_ASSERT_EQUAL_UINT32(failed, shift_log_failed());

    ShiftRecord r[SHIFT_LOG_RECENT];
    uint8_t n = shift_log_recent(r, SHIFT_LOG_RECENT);
    TEST_ASSERT_TRUE(n > 0);
    const ShiftRecord *last = &r[n - 1];
    TEST_ASSERT_EQUAL_UINT8(2, last->from);
    TEST_ASSERT_EQUAL_UINT8(3, last->to);
    TEST_ASSERT_EQUAL_UINT8(SHIFT_KIND_UP, last->kind);
    TEST_ASSERT_TRUE(last->ok);
    TEST_ASSERT_EQUAL_UINT16(9000, last->rpm);
    TEST_ASSERT_UINT16_WITHIN(1, 180, last->timeMs);

    TEST_ASSERT_EQUAL_STRING("SHIFT,2,3,9000,180,up,1", sim.lastLogLine);
}

static void test_a_shift_the_rear_node_never_confirms_is_logged_as_failed() {
    sim_reset(4);
    sim.rearResponds = false;
    uint32_t total = shift_log_total(), failed = shift_log_failed();

    gearbox_shift_up_pressed();
    sim_run(SHIFT_LOG_TIMEOUT_MS - 1);
    TEST_ASSERT_EQUAL_UINT32(total, shift_log_total());
    sim_run(2);

    TEST_ASSERT_EQUAL_UINT32(total + 1, shift_log_total());
    TEST_ASSERT_EQUAL_UINT32(failed + 1, shift_log_failed());
    TEST_ASSERT_EQUAL_STRING("SHIFT,4,5,0,1000,up,0", sim.lastLogLine);
}

static void test_a_downshift_time_includes_the_clutch_pull() {
    sim_reset(3);
    sim.rearConfirmMs = 100;
    gearbox_shift_down_pressed();
    sim_run(400);

    ShiftRecord r[SHIFT_LOG_RECENT];
    uint8_t n = shift_log_recent(r, SHIFT_LOG_RECENT);
    const ShiftRecord *last = &r[n - 1];
    TEST_ASSERT_EQUAL_UINT8(SHIFT_KIND_DOWN, last->kind);
    TEST_ASSERT_TRUE(last->ok);
    // Pull to the trigger at 200 counts/ms is about 52 ms, then 100 to confirm.
    TEST_ASSERT_UINT16_WITHIN(5, 152, last->timeMs);
}

// The ESP32 logger called anything over 300 ms failed and wrote 300.
static void test_a_slow_shift_is_logged_with_its_real_time_not_as_failed() {
    sim_reset(4);
    sim.servoRate = 40;                 // a lazy servo: about 260 ms to the trigger
    sim.rearConfirmMs = 200;
    uint32_t failed = shift_log_failed();

    gearbox_shift_down_pressed();
    sim_run(900);

    ShiftRecord r[SHIFT_LOG_RECENT];
    uint8_t n = shift_log_recent(r, SHIFT_LOG_RECENT);
    const ShiftRecord *last = &r[n - 1];
    TEST_ASSERT_TRUE(last->ok);
    TEST_ASSERT_UINT16_WITHIN(5, 460, last->timeMs);
    TEST_ASSERT_EQUAL_UINT32(failed, shift_log_failed());
}

// 2nd -> 1st passes the neutral contact, slowly enough to be reported.
static void test_a_shift_past_neutral_is_logged_as_done() {
    sim_reset(2);
    sim.rearConfirmMs = 200;
    gearbox_shift_down_pressed();
    TEST_ASSERT_TRUE(sim_run_until(GB_DOWNSHIFT_SHIFTING, 200));
    sim_run(60);
    sim.gear = 0;
    sim_run(400);
    TEST_ASSERT_EQUAL(GB_IDLE_GEAR_1, gearbox_state());
    TEST_ASSERT_EQUAL_STRING_LEN("SHIFT,2,1,0,", sim.lastLogLine, 12);
    TEST_ASSERT_EQUAL_STRING("down,1", strstr(sim.lastLogLine, "down"));
}

static void test_neutral_shifts_are_logged_as_neutral() {
    sim_reset(1);
    sim.rearConfirmMs = 60;
    gearbox_neutral_pressed();
    sim_run(200);
    TEST_ASSERT_EQUAL_STRING("SHIFT,1,0,0,60,neutral,1", sim.lastLogLine);
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_upshift_sends_one_pulse_and_completes_on_time);
    RUN_TEST(test_upshift_timing_follows_the_calibration);
    RUN_TEST(test_no_upshift_from_sixth_and_no_downshift_from_first);
    RUN_TEST(test_downshift_waits_for_the_clutch_before_shifting);
    RUN_TEST(test_downshift_is_aborted_when_the_servo_never_gets_there);
    RUN_TEST(test_downshift_is_aborted_on_stale_feedback);
    RUN_TEST(test_neutral_from_first_is_a_half_upshift_without_ignition_cut);
    RUN_TEST(test_neutral_from_second_is_a_half_downshift);
    RUN_TEST(test_neutral_button_does_nothing_above_second);
    RUN_TEST(test_leaving_neutral_needs_the_clutch_pulled);
    RUN_TEST(test_a_press_in_neutral_waits_for_a_clutch_pulled_afterwards);
    RUN_TEST(test_the_last_press_decides_the_way_out_of_neutral);
    RUN_TEST(test_a_reading_from_before_the_press_is_not_enough);
    RUN_TEST(test_a_clutch_on_its_way_out_is_not_enough);
    RUN_TEST(test_a_reading_from_before_a_loop_stall_is_not_enough);
    RUN_TEST(test_the_clutch_stays_in_until_the_box_has_left_neutral);
    RUN_TEST(test_a_shift_that_did_not_engage_still_needs_the_clutch);
    RUN_TEST(test_a_shift_that_stopped_in_neutral_needs_the_clutch);
    RUN_TEST(test_no_gear_report_next_to_neutral_needs_the_clutch);
    RUN_TEST(test_reports_that_had_to_wait_are_not_believed);
    RUN_TEST(test_a_late_report_on_the_shift_before_is_not_taken_for_this_one);
    RUN_TEST(test_manual_mode_obeys_the_rule);
    RUN_TEST(test_every_quick_press_counts);
    RUN_TEST(test_a_missed_shift_is_noticed_and_the_next_press_is_right);
    RUN_TEST(test_a_stack_does_not_hang_at_the_bite_point);
    RUN_TEST(test_stack_when_the_rear_node_confirms_after_the_pulse);
    RUN_TEST(test_stack_when_the_rear_node_confirms_during_the_pulse);
    RUN_TEST(test_stack_never_goes_below_first);
    RUN_TEST(test_an_up_press_cancels_the_stack_but_not_the_shift_in_flight);
    RUN_TEST(test_a_stack_is_dropped_when_the_downshift_aborts);
    RUN_TEST(test_manual_mode_sends_raw_pulses_one_at_a_time);
    RUN_TEST(test_leaving_manual_mode_resyncs_to_the_reported_gear);
    RUN_TEST(test_a_confirmed_shift_is_logged_with_its_time);
    RUN_TEST(test_a_shift_the_rear_node_never_confirms_is_logged_as_failed);
    RUN_TEST(test_a_downshift_time_includes_the_clutch_pull);
    RUN_TEST(test_a_slow_shift_is_logged_with_its_real_time_not_as_failed);
    RUN_TEST(test_a_shift_past_neutral_is_logged_as_done);
    RUN_TEST(test_neutral_shifts_are_logged_as_neutral);
    return UNITY_END();
}
