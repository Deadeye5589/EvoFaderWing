// FaderControl.cpp
#include "FaderControl.h"
#include "NetworkOSC.h"
#include "TouchSensor.h"
#include "WebServer.h"
#include "Utils.h"
#include "NeoPixelControl.h"
#include "Watchdog.h"
#include <EventResponder.h>

static const uint8_t MANUAL_DETECT_DELTA = 1;
static const unsigned long MANUAL_OVERRIDE_HOLD_MS = 500;
static const unsigned long REMOTE_CONTROL_LOCKOUT_MS = 800;

static inline bool allowFaderOscWithoutTouchMode() {
  return Fconfig.allowFaderOscWithoutTouch;
}

//================================
// MOTOR CONTROL
//================================


void driveMotorWithPWM(Fader& f, int direction, int pwmValue) {
  if (!f.motorEnabled) {
    // Keep motor off when disabled
    digitalWrite(f.dirPin1, LOW);
    digitalWrite(f.dirPin2, LOW);
    analogWrite(f.pwmPin, 0);
    return;
  }

  if (direction == 0) {
    // Stop the motor
    digitalWrite(f.dirPin1, LOW);
    digitalWrite(f.dirPin2, LOW);
    analogWrite(f.pwmPin, 0);
    return;
  }
  
  // Set direction pins
  if (direction > 0) {
    // Move up/forward
    digitalWrite(f.dirPin1, HIGH);
    digitalWrite(f.dirPin2, LOW);
  } else {
    // Move down/backward
    digitalWrite(f.dirPin1, LOW);
    digitalWrite(f.dirPin2, HIGH);
  }
  
  // Apply custom PWM speed
  analogWrite(f.pwmPin, pwmValue);
}

int calculateVelocityPWM(int difference) {
  int absDifference = abs(difference);
  
  // Define PWM ranges
  const int minPWM = Fconfig.minPwm;   // Minimum PWM to ensure movement (adjust as needed)
  const int maxPWM = Fconfig.maxPwm;  // Use the configured maximum PWM
  
  // Define distance thresholds for different speeds
  int slowZone = Fconfig.slowZone;   // OSC units - start slowing earlier for smoother approach
  int fastZone = Fconfig.fastZone;   // OSC units - when to use full speed
  // Guard against invalid values (OSC is 0-100)
  if (slowZone < 0) slowZone = 0;
  if (fastZone < 0) fastZone = 0;
  if (slowZone > 100) slowZone = 100;
  if (fastZone > 100) fastZone = 100;
  if (fastZone <= slowZone) {
    slowZone = SLOW_ZONE;
    fastZone = FAST_ZONE;
  }
  
  
  int pwmValue;
  
  if (absDifference >= fastZone) {
    // Far from target - use full speed
    pwmValue = maxPWM;
  } else if (absDifference <= slowZone) {
    // Close to target - use minimum speed
    pwmValue = minPWM;
  } else {
    // In between - linear interpolation
    float ratio = (float)(absDifference - slowZone) / (fastZone - slowZone);
    pwmValue = minPWM + (int)(ratio * (maxPWM - minPWM));
  }
  
  return pwmValue;
}


//================================
// NON-BLOCKING FADER MOVEMENT
//================================
// moveAllFadersToSetpoints() only starts moves; serviceFaderMotion() drives each moving fader a
// little every call. It is called from loop() and also from yield() (via an EventResponder), so
// motors stay under control even while other code blocks in delay() or a slow web response.

static const unsigned long FADER_SERVICE_INTERVAL_US = 1000;  // Max motor control rate (1 kHz)
static const unsigned long FADER_FAIL_FLASH_MS = 600;         // Red flash after a move timeout

static EventResponder faderMotionEvent;
static bool faderMotionHookAttached = false;

// Run serviceFaderMotion() from yield() so blocking code elsewhere cannot leave a motor running unattended
static void attachFaderMotionHook() {
  if (faderMotionHookAttached) {
    return;
  }
  faderMotionHookAttached = true;
  faderMotionEvent.attach([](EventResponderRef r) {
    serviceFaderMotion();
    r.triggerEvent();  // Re-arm for the next yield()
  });
  faderMotionEvent.triggerEvent();
}

static void stopFaderMove(Fader& f) {
  driveMotorWithPWM(f, 0, 0);
  f.moving = false;
}

// A move made no progress for FADER_MOVE_TIMEOUT: count the failure, flash, then retry or disable
static void handleFaderMoveTimeout(Fader& f, unsigned long now) {
  stopFaderMove(f);
  f.failureCount++;
  f.lastFailureTime = now;
  f.failFlashUntil = now + FADER_FAIL_FLASH_MS;

  if (f.failureCount >= FADER_MAX_FAILURES) {
    f.motorEnabled = false;
    f.retryPending = false;
    f.red = 255;
    f.green = 0;
    f.blue = 0;
    FADER_ERROR_PRINTF("Fader %d disabled after %u consecutive failures", f.oscID, f.failureCount);
  } else {
    f.retryPending = true;
    f.retryAt = now + RETRY_INTERVAL;
    FADER_ERROR_PRINTF("Fader %d movement timeout - will retry in %lu ms", f.oscID, RETRY_INTERVAL);
  }
}

// True while a fader ADC conversion is running. Teensy 4 analogRead() calls yield() while it waits,
// and yield() runs serviceFaderMotion() via the EventResponder hook. A nested analogRead() there
// would steal the outer conversion's "complete" flag and leave the outer call waiting forever.
static volatile bool faderAdcBusy = false;

int readFaderAnalog(uint8_t pin) {
  faderAdcBusy = true;
  int value = analogRead(pin);
  faderAdcBusy = false;
  return value;
}

void serviceFaderMotion() {
  static bool inService = false;
  // Never run inside a fader analogRead() or inside itself (both reachable through yield())
  if (inService || faderAdcBusy) {
    return;
  }

  static unsigned long lastServiceUs = 0;
  const unsigned long nowUs = micros();
  if (nowUs - lastServiceUs < FADER_SERVICE_INTERVAL_US) {
    return;
  }
  lastServiceUs = nowUs;

  // Calibration drives the motors itself
  if (calibrationInProgress) {
    return;
  }

  if (!anyFaderMoving()) {
    return;  // Nothing to do; also keeps the trace pointing at the last real motor activity
  }
  traceMotion(TRACE_MOTION_SERVICE_ENTER);
  inService = true;

  const unsigned long now = millis();

  for (int i = 0; i < NUM_FADERS; i++) {
    Fader& f = faders[i];
    if (!f.moving) {
      continue;
    }

    if (!f.motorEnabled) {
      stopFaderMove(f);
      continue;
    }

    // Touched or manually owned faders are left alone (not a failure)
    bool manualOwnershipActive = allowFaderOscWithoutTouchMode() && f.manualOverride;
    if (f.touched || manualOwnershipActive) {
      stopFaderMove(f);
      continue;
    }

    // Target changed while moving: restart stall tracking for the new target
    if (f.setpoint != f.moveTarget) {
      f.moveTarget = f.setpoint;
      f.moveBestDiff = 255;
      f.moveProgressTime = now;
    }

    traceMotion(TRACE_MOTION_ANALOG_READ, i);
    int currentOscValue = readFadertoOSC(f);
    int difference = f.setpoint - currentOscValue;
    int absDifference = abs(difference);

    if (absDifference <= Fconfig.targetTolerance) {
      // Arrived
      stopFaderMove(f);
      f.failureCount = 0;
      f.retryPending = false;
      continue;
    }

    // Stall detection: time out only when the fader stops getting closer
    if (absDifference < f.moveBestDiff) {
      f.moveBestDiff = (uint8_t)absDifference;
      f.moveProgressTime = now;
    } else if (now - f.moveProgressTime > FADER_MOVE_TIMEOUT) {
      handleFaderMoveTimeout(f, now);
      continue;
    }

    // Soft start: ramp from minPwm to the speed-zone PWM over MOTOR_SOFTSTART_MS so that many motors
    // starting together (boot, page change) do not pull the supply down with their inrush current
    int pwm = calculateVelocityPWM(difference);
    const unsigned long runTime = now - f.motorStartTime;
    if (runTime < MOTOR_SOFTSTART_MS && pwm > Fconfig.minPwm) {
      pwm = Fconfig.minPwm + (int)((long)(pwm - Fconfig.minPwm) * (long)runTime / MOTOR_SOFTSTART_MS);
    }

    traceMotion(TRACE_MOTION_DRIVE, i);
    driveMotorWithPWM(f, difference > 0 ? 1 : -1, pwm);
  }
  traceMotion(TRACE_MOTION_SERVICE_EXIT);
  inService = false;
}

static void startFaderMove(Fader& f, unsigned long now) {
  if (!f.motorEnabled) {
    return;
  }
  if (!f.moving) {
    f.motorStartTime = now;  // Motor was stopped: start the soft start ramp
  }
  if (!f.moving || f.moveTarget != f.setpoint) {
    f.moveTarget = f.setpoint;
    f.moveBestDiff = 255;
    f.moveProgressTime = now;
  }
  f.moving = true;
  f.retryPending = false;
}

// Start moving every fader toward its setpoint. Returns immediately; faders already at
// their setpoint finish on the first service pass. Faders already moving keep their stall timer
// unless their target changed.
void moveAllFadersToSetpoints() {
  attachFaderMotionHook();

  const unsigned long now = millis();
  for (int i = 0; i < NUM_FADERS; i++) {
    startFaderMove(faders[i], now);
  }
  serviceFaderMotion();
}

bool anyFaderMoving() {
  for (int i = 0; i < NUM_FADERS; i++) {
    if (faders[i].moving) {
      return true;
    }
  }
  return false;
}

// Blocking wait used during setup, where the next step needs the faders parked.
// Each move ends on arrival or on its stall timeout; the overall guard is only a backstop.
void waitForFaderMoves(unsigned long maxWaitMs) {
  const unsigned long start = millis();
  while (anyFaderMoving() && (millis() - start < maxWaitMs)) {
    traceMotion(TRACE_MOTION_WAIT_LOOP);
    serviceFaderMotion();
    watchdogFeed();  // Bounded by maxWaitMs, so progress is guaranteed
  }
  if (anyFaderMoving()) {
    FADER_ERROR_PRINT("waitForFaderMoves guard expired; stopping all moves");
    cancelAllFaderMoves();
  }
}

// Stop all motors and drop pending moves and retries (used before calibration)
void cancelAllFaderMoves() {
  for (int i = 0; i < NUM_FADERS; i++) {
    stopFaderMove(faders[i]);
    faders[i].retryPending = false;
  }
}

// Function to set a new setpoint for a specific fader (called when OSC message received)
void setFaderSetpoint(int faderIndex, int oscValue) {
  if (faderIndex >= 0 && faderIndex < NUM_FADERS) {
    Fader& f = faders[faderIndex];
    f.setpoint = constrain(oscValue, 0, 100);

    if (allowFaderOscWithoutTouchMode()) {
      f.manualOverride = false;
      f.remoteControlLockoutUntil = millis() + REMOTE_CONTROL_LOCKOUT_MS;
    } else {
      f.manualOverride = false;
      f.remoteControlLockoutUntil = 0;
    }
    
    FADER_DEBUG_PRINTF("Setpoint updated: fader %d -> %d", f.oscID, f.setpoint);
  }
}



void handleFaders() {
  unsigned long now = millis();
  bool allowUntouchedOsc = allowFaderOscWithoutTouchMode();

  for (int i = 0; i < NUM_FADERS; i++) {
    Fader& f = faders[i];

    int currentOscValue = readFadertoOSC(f);

    if (f.lastSampledOscValue < 0) {
      f.lastSampledOscValue = currentOscValue;
    }

    if (!allowUntouchedOsc) {
      f.manualOverride = false;
      f.remoteControlLockoutUntil = 0;
      f.lastSampledOscValue = currentOscValue;

      if (!f.touched) {
        continue;
      }
    } else {
      int sampledDelta = abs(currentOscValue - f.lastSampledOscValue);
      bool localMovement = (sampledDelta >= MANUAL_DETECT_DELTA);
      bool remoteLockoutActive = (now < f.remoteControlLockoutUntil);

      if (f.touched) {
        f.manualOverride = false;
      } else {
        if (!f.moving && !calibrationInProgress && !remoteLockoutActive && localMovement) {
          if (!f.manualOverride) {
            FADER_DEBUG_PRINTF("Fader %d manual override ON", f.oscID);
          }
          f.manualOverride = true;
          f.manualLastMoveTime = now;
          f.setpoint = currentOscValue;
        } else if (f.manualOverride) {
          if (localMovement) {
            f.manualLastMoveTime = now;
            f.setpoint = currentOscValue;
          } else if (now - f.manualLastMoveTime >= MANUAL_OVERRIDE_HOLD_MS) {
            f.manualOverride = false;
            FADER_DEBUG_PRINTF("Fader %d manual override OFF", f.oscID);
          }
        }
      }

      if (!f.touched && !f.manualOverride) {
        f.lastSampledOscValue = currentOscValue;
        continue;
      }
    }

    // Force send when at top or bottom and ignore rate limiting
    bool forceSend = (currentOscValue == 0 && f.lastReportedValue != 0) ||
                    (currentOscValue == 100 && f.lastReportedValue != 100);

    if (abs(currentOscValue - f.lastReportedValue) >= Fconfig.sendTolerance || forceSend) {
        f.lastReportedValue = currentOscValue;
        
        // If forcesend because fast move to top or bottom then ignore rate limiting
        if (forceSend) {
          sendFaderOsc(f, currentOscValue, true);
        } else {
          sendFaderOsc(f, currentOscValue, false);
        }
        
        f.setpoint = currentOscValue;

    }

    f.lastSampledOscValue = currentOscValue;
  }
}





// Read fader analog pin and return OSC value (0-100) using fader's calibrated range, with clamping at both ends
int readFadertoOSC(Fader& f) {
  int analogValue = readFaderAnalog(f.analogPin);

  // Suppress tiny jitter in the raw reading to avoid 0/1 flicker in OSC
  if (f.lastAnalogValue >= 0) {
    if (abs(analogValue - f.lastAnalogValue) <= ANALOG_NOISE_TOLERANCE) {
      analogValue = f.lastAnalogValue;
    } else {
      f.lastAnalogValue = analogValue;
    }
  } else {
    f.lastAnalogValue = analogValue;
  }

  // Clamp near-bottom analog values to force OSC = 0
  if (analogValue <= f.minVal + 4) {
    return 0;
  }

  // Clamp near-top analog values to force OSC = 100
  if (analogValue >= f.maxVal - 4) {
    return 100;
  }

  int oscValue = map(analogValue, f.minVal, f.maxVal, 0, 100);
  return constrain(oscValue, 0, 100);
}




void resetFaderOwnership() {
  unsigned long lockoutUntil = millis() + 500; // 500ms window for setpoints to arrive
  for (int i = 0; i < NUM_FADERS; i++) {
    faders[i].manualOverride = false;
    faders[i].remoteControlLockoutUntil = lockoutUntil;
  }
}

void sendFaderOsc(Fader& f, int value, bool force) {
  if (deskLocked) {
    return;
  }

  unsigned long now = millis();

  // Only send if value changed significantly or enough time passed or force flag is set
  if (force || (abs(value - f.lastSentOscValue) >= Fconfig.sendTolerance && 
      now - f.lastOscSendTime > OSC_RATE_LIMIT)) {
    
    char oscAddress[32];
    snprintf(oscAddress, sizeof(oscAddress), "/Page%d/Fader%d", currentOSCPage, f.oscID);
    
    FADER_POS_DEBUG_PRINTF("Sent Fader %d -> %d", f.oscID, value);

    sendOscMessage(oscAddress, ",i", &value);
    
    f.lastOscSendTime = now;
    f.lastSentOscValue = value;
  }
}


// Returns the index of the fader with the given OSC ID, or -1 if not found
int getFaderIndexFromID(int id) {
  for (int i = 0; i < NUM_FADERS; i++) {
    if (faders[i].oscID == id) {
      return i;
    }
  }
  return -1;
}


// Restart timed-out moves once their retry interval has passed (per fader)
void checkFaderRetry() {
  const unsigned long now = millis();
  for (int i = 0; i < NUM_FADERS; i++) {
    Fader& f = faders[i];
    if (f.retryPending && (long)(now - f.retryAt) >= 0) {
      FADER_ERROR_PRINTF("Retrying fader %d movement...", f.oscID);
      startFaderMove(f, now);
    }
  }
}
