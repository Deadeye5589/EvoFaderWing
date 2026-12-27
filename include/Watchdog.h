// Watchdog.h
#ifndef WATCHDOG_H
#define WATCHDOG_H

#include <Arduino.h>

// Hardware watchdog (i.MX RT WDOG1). If the firmware stops progressing (CPU lockup, endless loop,
// even one that keeps calling yield()/delay()), the Teensy resets itself after WATCHDOG_TIMEOUT_MS
// and the next boot log reports "watchdog". Fed from loop() and explicitly inside the known long
// but healthy steps (boot stages, calibration, startup animation, fader wait, web responses,
// touch sensor register setup). Any new blocking code longer than ~3 s must call watchdogFeed().
#define WATCHDOG_TIMEOUT_MS 4000

void watchdogBegin();
void watchdogFeed();

// Prints the reason for the last reset ("power-on", "watchdog", "CPU lockup", ...) and clears it
void printResetCause();
void clearResetCause();  // Call after CrashReport has been printed (it reads the same register)

// Run trace kept in the Teensy breadcrumb RAM, which survives a watchdog/crash reset (not power-off).
// After an unexpected reset, printLastRunTrace() shows where the previous run stopped.
enum MotionTraceStep : uint8_t {
  TRACE_MOTION_WAIT_LOOP = 1,   // waitForFaderMoves() loop
  TRACE_MOTION_SERVICE_ENTER,   // serviceFaderMotion() entered
  TRACE_MOTION_ANALOG_READ,     // reading a fader position
  TRACE_MOTION_DRIVE,           // writing motor PWM/direction
  TRACE_MOTION_SERVICE_EXIT     // serviceFaderMotion() finished
};

void traceStage(const char* name);  // Must be a string literal (its flash address is stored)
void traceMotion(MotionTraceStep step, uint8_t fader = 0xFF);
void printLastRunTrace();

#endif // WATCHDOG_H
