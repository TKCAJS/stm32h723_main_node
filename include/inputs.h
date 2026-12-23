#pragma once
#include <stdint.h>
#include <stdbool.h>

// Paddle and switch inputs, captured by EXTI interrupt.
//
// This is the reason the node is moving to STM32 at all. On the ESP32 these
// were polled edge-detects in loop(), so a press that began and ended inside a
// loop stall was not delayed — it was never seen. Here the edge raises an
// interrupt, and the handler filters, timestamps and queues the press. The main
// loop can be as busy as it likes; the press is already recorded.

typedef enum {
    INPUT_SHIFT_UP = 0,
    INPUT_SHIFT_DOWN,
    INPUT_NEUTRAL,
    INPUT_LOG_MARK,
    INPUT_PRESS_COUNT,                      // the ones above give press events
    INPUT_MANUAL_MODE = INPUT_PRESS_COUNT,  // a switch: inputs_level() only
    INPUT_COUNT
} InputId;

typedef struct {
    InputId  id;
    uint32_t at_ms;      // millis() when the contact closed, not at drain time
} InputEvent;

void inputs_init();

// Pop the oldest press. Returns false when the queue is empty.
// Call until it returns false; never blocks.
bool inputs_pop(InputEvent *out);

// Live level, for the switch where state matters more than the edge.
bool inputs_level(InputId id);

// Diagnostics: presses dropped because the queue was full. Should stay 0 —
// anything else means the loop is not draining often enough.
uint32_t inputs_dropped();
