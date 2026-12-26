#pragma once
// Stand-in for the Arduino core in the PC-side tests (pio test -e native). Only
// what the sources under test actually use. The clock and the pins are the
// simulated ones in sim.h.

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

uint32_t millis();

// --- pins, for inputs.cpp ---
enum { PC4, PC5, PB0, PB1, PE7, SIM_PINS };
enum { LOW, HIGH };
enum { INPUT_PULLUP };
enum { CHANGE };

int  digitalRead(uint32_t pin);
void attachInterrupt(uint32_t pin, void (*handler)(void), int mode);
static inline void pinMode(uint32_t, int) {}
#define digitalPinToInterrupt(pin) (pin)
#define noInterrupts()
#define interrupts()

#ifndef min
#define min(a, b) ((a) < (b) ? (a) : (b))
#define max(a, b) ((a) > (b) ? (a) : (b))
#endif
