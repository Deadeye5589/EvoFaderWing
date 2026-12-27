// TouchSensor.cpp

#include "TouchSensor.h"
#include "Utils.h"
#include "i2cPolling.h"
#include "Watchdog.h"

//================================
// COMMON GLOBALS
//================================

unsigned long touchDebugIntervalMs = 500;  // Minimum time between debug prints
bool irqDebugOnly = true;  // When true, only print touch debug on IRQ-triggered reads
unsigned long lastTouchDebugTime = 0;

volatile bool touchStateChanged = false;
bool touchErrorOccurred = false;
String lastTouchError = "";
int reinitializationAttempts = 0;
unsigned long lastReinitTime = 0;
const int MAX_REINIT_ATTEMPTS = 5;
const unsigned long REINIT_DELAY_BASE = 1000;  // 1 second base delay

bool touchConfirmed[NUM_FADERS] = {false};


//================================
// INTERRUPT HANDLER
//================================

void handleTouchInterrupt() {
  touchStateChanged = true;
}

// Called when the sensor is offline and could not be recovered: release every touched fader so
// brightness and motor ownership do not stay stuck on "touched". Returns true if anything changed.
static bool releaseAllTouchesOnSensorFailure() {
  bool anyReleased = false;
  for (int i = 0; i < NUM_FADERS; i++) {
    if (touchConfirmed[i] || faders[i].touched) {
      touchConfirmed[i] = false;
      updateTouchTiming(i, false);
      anyReleased = true;
    }
  }
  if (anyReleased) {
    TOUCH_ERROR_PRINT("Touch sensor offline - released all touched faders");
  }
  return anyReleased;
}

//================================
// MTCH2120 IMPLEMENTATION
//================================
#if defined(TOUCH_SENSOR_MTCH2120)

// MTCH2120 tuning defaults (edit here to change sensitivity/clock/drift)
// --- Primary Sensitivity & Timing Fixes ---
static constexpr uint8_t DEFAULT_THRESHOLD = 20;              // Lowered from 40; tune to ~55% of measured delta
static constexpr uint8_t DEFAULT_GAIN = 2;                   // Increased from 0 (4x analog gain) to overcome high Cx
static constexpr uint8_t DEFAULT_OVERSAMPLING = 4;           // Increased from 3 (16 samples) for better SNR on 300mm cable
static constexpr uint8_t DEFAULT_MEAS_CLK = 5;               // Slower clock (increased from 3) to fully charge 500mm line
static constexpr uint8_t DEFAULT_CSD = 15;                   // Increased from 1 to allow full RC settling across 500mm

// --- Stability & Noise Adjustments ---
static constexpr uint8_t DEFAULT_HYSTERESIS = 1;             // Keep at 1 (or 2 if chatter occurs near threshold)
static constexpr uint8_t DEFAULT_AKS = 0;                    // Keep at 0 unless adjacent wires false-trigger together
static constexpr uint8_t DEFAULT_DETECTION_INTEGRATOR = 4;   // Good balance (4 consecutive samples = ~120ms response)
static constexpr uint8_t DEFAULT_ANTI_TOUCH_INTEGRATOR = 5;
static constexpr uint8_t DEFAULT_TOUCH_DRIFT = 20;
static constexpr uint8_t DEFAULT_ANTI_TOUCH_DRIFT = 5;
static constexpr uint8_t DEFAULT_DRIFT_HOLD = 25;
static constexpr uint8_t DEFAULT_AT_RECAL_THR = 0;

// --- Frequency Hopping & Noise ---
static constexpr uint16_t DEFAULT_NOISE_THRESHOLD = 25;      // Slightly raised from 20 to account for Gain = 2
static constexpr uint8_t DEFAULT_NOISE_INTEGRATION = 3;
static constexpr uint8_t DEFAULT_HOP_0 = 0;
static constexpr uint8_t DEFAULT_HOP_1 = 3;
static constexpr uint8_t DEFAULT_HOP_2 = 7;

// --- Scan Timing ---
static constexpr uint16_t DEFAULT_TOUCH_PERIOD_MS = 30;
static constexpr uint16_t DEFAULT_LP_PERIOD_MS = 100;
static constexpr uint8_t DEFAULT_MAX_ON_TIME = 0;

static constexpr uint16_t DEFAULT_DEVICE_CONTROL =
    MTCH2120::DEVCTRL_FREQHOP |
    MTCH2120::DEVCTRL_WDT |
    MTCH2120::DEVCTRL_BOD |
    MTCH2120::DEVCTRL_DSP;

MTCH2120 touchSensor(Wire, MTCH2120_ADDRESS, IRQ_PIN);

static unsigned long lastTouchPollTime = 0;
static unsigned long releaseDebounceStart[NUM_FADERS] = {0};
static bool releaseDebounceActive[NUM_FADERS] = {false};

// Helper to dump current MTCH2120 configuration snapshot for debugging.
static void dumpSensorConfigSnapshot() {
  if (!touchSensor.communicating()) {
    TOUCH_ERROR_PRINT("MTCH2120 not responding");
    return;
  }

  uint8_t id = 0;
  uint8_t ver = 0;
  touchSensor.readDeviceId(id);
  touchSensor.readDeviceVersion(ver);

  MTCH2120::Status status{};
  touchSensor.readStatus(status);

  uint16_t devCtrl = 0;
  if (touchSensor.readDeviceControl(devCtrl)) {
    TOUCH_RAW_DEBUG_PRINTF("DevCtrl=0x%04X AT=%d ET=%d SAVE=%d FREQHOP=%d",
                           devCtrl,
                           (devCtrl & MTCH2120::DEVCTRL_AT) ? 1 : 0,
                           (devCtrl & MTCH2120::DEVCTRL_ET) ? 1 : 0,
                           (devCtrl & MTCH2120::DEVCTRL_SAVE) ? 1 : 0,
                           (devCtrl & MTCH2120::DEVCTRL_FREQHOP) ? 1 : 0);
  }

  MTCH2120::GroupConfig cfg{};
  if (touchSensor.readGroupConfig(cfg)) {
    TOUCH_RAW_DEBUG_PRINTF("TouchPeriod=%u LowPowerPeriod=%u DI=%u ATint=%u MaxOn=%u DHT=%u TDrift=%u ATDrift=%u ATR=%u NoiseThr=%u NoiseInt=%u Hop=%u,%u,%u",
                           cfg.touchMeasurementPeriod,
                           cfg.lowPowerMeasurementPeriod,
                           cfg.detectIntegration,
                           cfg.sensorAntiTouchIntegration,
                           cfg.sensorMaxOnTime,
                           cfg.sensorDriftHoldTime,
                           cfg.sensorTouchDriftRate,
                           cfg.sensorAntiTouchDriftRate,
                           cfg.sensorAntiTouchRecalThr,
                           cfg.noiseThreshold,
                           cfg.noiseIntegration,
                           cfg.hopFrequency[0],
                           cfg.hopFrequency[1],
                           cfg.hopFrequency[2]);
  }
}

// Apply MTCH2120 defaults to keys and group configuration.
static bool applyMtchDefaults() {
  bool ok = true;

  ok &= touchSensor.writeDeviceControl(DEFAULT_DEVICE_CONTROL);
  ok &= touchSensor.setTouchMeasurementPeriod(DEFAULT_TOUCH_PERIOD_MS);
  ok &= touchSensor.setLowPowerMeasurementPeriod(DEFAULT_LP_PERIOD_MS);
  ok &= touchSensor.setDetectIntegration(DEFAULT_DETECTION_INTEGRATOR);
  ok &= touchSensor.setAntiTouchIntegration(DEFAULT_ANTI_TOUCH_INTEGRATOR);
  ok &= touchSensor.setMaxOnTime(DEFAULT_MAX_ON_TIME);
  ok &= touchSensor.setDriftHoldTime(DEFAULT_DRIFT_HOLD);
  ok &= touchSensor.setTouchDriftRate(DEFAULT_TOUCH_DRIFT);
  ok &= touchSensor.setAntiTouchDriftRate(DEFAULT_ANTI_TOUCH_DRIFT);
  ok &= touchSensor.setAntiTouchRecalThreshold(DEFAULT_AT_RECAL_THR);
  ok &= touchSensor.setNoiseThreshold(DEFAULT_NOISE_THRESHOLD);
  ok &= touchSensor.setNoiseIntegration(DEFAULT_NOISE_INTEGRATION);
  ok &= touchSensor.setHopFrequencies(DEFAULT_HOP_0, DEFAULT_HOP_1, DEFAULT_HOP_2);

  const uint8_t threshold = (touchThreshold == 0) ? DEFAULT_THRESHOLD : touchThreshold;
  const uint8_t hysteresis = (releaseThreshold == 0) ? DEFAULT_HYSTERESIS : releaseThreshold;

  for (uint8_t key = 0; key < MTCH2120::KEY_COUNT; ++key) {
    watchdogFeed();  // ~100 register writes; slow when every I2C transfer runs into its timeout
    const bool enable = key < NUM_FADERS;  // Keys 0-9 on, 10-11 off
    ok &= touchSensor.setKeyEnabled(key, enable);
    ok &= touchSensor.setThreshold(key, threshold);
    ok &= touchSensor.setGain(key, DEFAULT_GAIN);
    ok &= touchSensor.setOversampling(key, DEFAULT_OVERSAMPLING);
    ok &= touchSensor.setMeasurementClock(key, DEFAULT_MEAS_CLK);
    ok &= touchSensor.setCSD(key, DEFAULT_CSD);
    ok &= touchSensor.setHysteresis(key, hysteresis);
    ok &= touchSensor.setAKS(key, DEFAULT_AKS);
  }

  return ok;
}

// Used for debug and touch timing
void updateTouchTiming(int i, bool newTouchState) {
  unsigned long currentTime = millis();

  if (newTouchState && !faders[i].touched) {
    faders[i].touchStartTime = currentTime;
    faders[i].touchDuration = 0;
  } else if (!newTouchState && faders[i].touched) {
    faders[i].releaseTime = currentTime;
    faders[i].touchDuration = (currentTime >= faders[i].touchStartTime)
                                  ? (currentTime - faders[i].touchStartTime)
                                  : 0;
  } else if (newTouchState && faders[i].touched) {
    // Guard against millis wrap or stale start times
    if (currentTime >= faders[i].touchStartTime) {
      faders[i].touchDuration = currentTime - faders[i].touchStartTime;
    } else {
      faders[i].touchStartTime = currentTime;
      faders[i].touchDuration = 0;
    }
  }

  faders[i].touched = newTouchState;
}

bool setupTouch() {
  pinMode(IRQ_PIN, INPUT_PULLUP);

  if (!touchSensor.begin()) {
    touchErrorOccurred = true;
    lastTouchError = "MTCH2120 not found at address 0x" + String(MTCH2120_ADDRESS, HEX) + ". Check wiring!";
    return false;
  }

  touchSensor.attachChangeCallback(handleTouchInterrupt);

  if (!applyMtchDefaults()) {
    touchErrorOccurred = true;
    lastTouchError = "MTCH2120 default config write failed";
    return false;
  }

  configureAutoCalibration();

  for (int i = 0; i < NUM_FADERS; i++) {
    touchConfirmed[i] = false;
  }
  
  touchErrorOccurred = false;
  lastTouchError = "";

  // Initialization successful. Process changes right away to clear latched /CHANGE.
  processTouchChanges();
  return true;
}

static void printFaderTouchStatesInternal(unsigned long now, bool wasIrq) {
  if (!debugEnabled(DBG_CH_TOUCH_RAW, DBG_DEBUG)) {
    return;
  }

  const bool intervalHit = (now - lastTouchDebugTime >= touchDebugIntervalMs);
  const bool shouldDebug = (wasIrq || intervalHit) && (!irqDebugOnly || wasIrq);
  if (!shouldDebug) {
    return;
  }

  lastTouchDebugTime = now;
  TOUCH_RAW_DEBUG_PRINT("Raw Touch Values:");
  for (int j = 0; j < NUM_FADERS; j++) {
    MTCH2120::RawKeyData data{};
    if (touchSensor.readRawKey(j, data)) {
      int32_t delta = static_cast<int32_t>(data.reference) - static_cast<int32_t>(data.signal);
      const bool touched = touchConfirmed[j];
      const unsigned long duration = touched ? faders[j].touchDuration : 0;
      TOUCH_RAW_DEBUG_PRINTF("F%d - %s - %lums - Base: %u - Signal: %u - Delta: %ld",
                             j,
                             touched ? "TOUCHED" : "NOTOUCH",
                             duration,
                             data.reference,
                             data.signal,
                             delta);
    } else {
      TOUCH_ERROR_PRINTF("Fader %d - read error", j);
    }
  }
  dumpSensorConfigSnapshot();
}

bool processTouchChanges() {
  const unsigned long now = millis();
  bool due = touchStateChanged;
  if (TOUCH_BACKUP_POLL_MS > 0) {
    // Periodic poll: normal release path and safety net for missed IRQ
    due = due || (now - lastTouchPollTime >= TOUCH_BACKUP_POLL_MS);
  }
  if (!due) {
    return false;
  }

  bool wasIrq = touchStateChanged;

  touchStateChanged = false;
  lastTouchPollTime = now;

  uint16_t currentTouches = 0;
  bool stateUpdated = false;

  if (!touchSensor.readButtons(currentTouches)) {
    handleTouchError();
    // touchErrorOccurred is still set only if the recovery failed
    return touchErrorOccurred ? releaseAllTouchesOnSensorFailure() : false;
  }

  for (int i = 0; i < NUM_FADERS; i++) {
    const bool rawTouch = bitRead(currentTouches, i);

    if (rawTouch) {
      // Clear release debounce when touched
      releaseDebounceActive[i] = false;

      if (!touchConfirmed[i]) {
        touchConfirmed[i] = true;
        updateTouchTiming(i, true);
        stateUpdated = true;
      }
      // While held, update duration
      faders[i].touchDuration = (now >= faders[i].touchStartTime)
                                    ? (now - faders[i].touchStartTime)
                                    : 0;
    } else {
    // Debounce release: require stable "not touched" for RELEASE_DEBOUNCE_MS
      if (touchConfirmed[i]) {
        if (!releaseDebounceActive[i]) {
          releaseDebounceActive[i] = true;
          releaseDebounceStart[i] = now;
        } else if (now - releaseDebounceStart[i] >= RELEASE_DEBOUNCE_MS) {
          releaseDebounceActive[i] = false;
          touchConfirmed[i] = false;
          updateTouchTiming(i, false);
          stateUpdated = true;
        }
      } else {
        releaseDebounceActive[i] = false;
      }
    }
  }

  printFaderTouchStatesInternal(now, wasIrq);

  return stateUpdated;
}

//================================
// CALIBRATION FUNCTIONS
//================================

void runTouchCalibration() {
  touchSensor.setEasyTune(true);  // Optional EasyTune pulse before calibration

  if (!applyMtchDefaults()) {
    touchErrorOccurred = true;
    lastTouchError = "MTCH2120 calibration config failed";
    return;
  }
  configureAutoCalibration();
  touchSensor.triggerCalibration();

  touchSensor.setEasyTune(false); // Optional disable after calibration
}

void manualTouchCalibration() {
  runTouchCalibration();
}

void recalibrateBaselines() {
  runTouchCalibration();
}

//================================
// AUTO-CALIBRATION FUNCTIONS
//================================

void setAutoTouchCalibration(int mode) {
  // Validate input
  if (mode < 0 || mode > 1) {
    touchErrorOccurred = true;
    lastTouchError = "Invalid auto-calibration mode. Use 0 or 1.";
    return;
  }
  
  // Update global mode variable
  autoCalibrationMode = mode;
  
  // Apply the new calibration settings
  configureAutoCalibration();
}

void configureAutoCalibration() {
  const bool enableAutoTune = autoCalibrationMode != 0;
  touchSensor.setAutoTune(enableAutoTune);
}

//================================
// ERROR HANDLING
//================================

void handleTouchError() {
  touchErrorOccurred = true;
  // Always attempt immediate reinit; keep existing I2C reset behavior
  resetI2CBus();

  if (!touchSensor.begin()) {
    lastTouchError = "MTCH2120 reinit failed";
    return;
  }

  // Reinit successful - restore settings
  touchSensor.attachChangeCallback(handleTouchInterrupt);
  runTouchCalibration();

  touchErrorOccurred = false;
  reinitializationAttempts = 0;
  lastTouchError = "Recovered from error";
}

String getLastTouchError() {
  return lastTouchError;
}

bool hasTouchError() {
  return touchErrorOccurred;
}

void clearTouchError() {
  touchErrorOccurred = false;
  lastTouchError = "";
  reinitializationAttempts = 0;
}

//================================
// UTILITY FUNCTIONS
//================================

void printFaderTouchStates() {
  printFaderTouchStatesInternal(millis(), true);
}

//================================
// MPR121 IMPLEMENTATION
//================================
#elif defined(TOUCH_SENSOR_MPR121)

// MPR121 sensor object
Adafruit_MPR121 mpr121 = Adafruit_MPR121();

static unsigned long lastTouchPollTime = 0;
static unsigned long releaseDebounceStart[NUM_FADERS] = {0};
static bool releaseDebounceActive[NUM_FADERS] = {false};

// Used for debug and touch timing
void updateTouchTiming(int i, bool newTouchState) {
  unsigned long currentTime = millis();
  
  // If state changed from released to touched
  if (newTouchState && !faders[i].touched) {
    faders[i].touchStartTime = currentTime;
    faders[i].touchDuration = 0;
  }
  // If state changed from touched to released
  else if (!newTouchState && faders[i].touched) {
    faders[i].releaseTime = currentTime;
    // Calculate how long it was touched
    faders[i].touchDuration = (currentTime >= faders[i].touchStartTime)
                                  ? (currentTime - faders[i].touchStartTime)
                                  : 0;
  }
  // If continuing to be touched, update duration
  else if (newTouchState && faders[i].touched) {
    if (currentTime >= faders[i].touchStartTime) {
      faders[i].touchDuration = currentTime - faders[i].touchStartTime;
    } else {
      faders[i].touchStartTime = currentTime;
      faders[i].touchDuration = 0;
    }
  }
  
  faders[i].touched = newTouchState;
}

//================================
// MAIN SETUP FUNCTION
//================================

bool setupTouch() {
  // Configure IRQ pin as input with internal pullup resistor
  pinMode(IRQ_PIN, INPUT_PULLUP);
  
  // Start I2C communication using the shared bus settings
  resetI2CBus();
  
  // Try to initialize the MPR121 sensor
  if (!mpr121.begin(MPR121_ADDRESS)) {
    touchErrorOccurred = true;
    lastTouchError = "MPR121 not found at address 0x5A. Check wiring!";
    return false;
  }

  // Configure auto-calibration using the library's autoconfig path
  configureAutoCalibration();

  // Set global touch and release thresholds for all electrodes (after autoconfig)
  mpr121.setThresholds(touchThreshold, releaseThreshold);
  
  // Initialize debounce and state arrays
  for (int i = 0; i < NUM_FADERS; i++) {
    releaseDebounceStart[i] = 0;
    releaseDebounceActive[i] = false;
    touchConfirmed[i] = false;
  }
  
  // Attach interrupt handler to IRQ pin
  attachInterrupt(digitalPinToInterrupt(IRQ_PIN), handleTouchInterrupt, FALLING);
  
  // Initialization successful
  return true;
}

//================================
// MAIN PROCESSING FUNCTION
//================================

bool processTouchChanges() {
  unsigned long now = millis();
  bool due = touchStateChanged;
  if (TOUCH_BACKUP_POLL_MS > 0) {
    due = due || (now - lastTouchPollTime >= TOUCH_BACKUP_POLL_MS);
  }
  if (!due) {
    return false;
  }

  bool wasIrq = touchStateChanged;
  touchStateChanged = false;
  lastTouchPollTime = now;

  uint16_t currentTouches = mpr121.touched();
  bool stateUpdated = false;

  if (debugEnabled(DBG_CH_TOUCH_RAW, DBG_DEBUG)) {
    const bool intervalHit = (now - lastTouchDebugTime >= touchDebugIntervalMs);
    const bool shouldDebug = (wasIrq || intervalHit) && (!irqDebugOnly || wasIrq);
    if (shouldDebug) {
      lastTouchDebugTime = now;
      TOUCH_RAW_DEBUG_PRINT("Raw Touch Values:");
      for (int j = 0; j < NUM_FADERS; j++) {
        uint16_t baseline = mpr121.baselineData(j);
        uint16_t filtered = mpr121.filteredData(j);
        int16_t delta = baseline - filtered;
        TOUCH_RAW_DEBUG_PRINTF("Fader %d - Base: %u, Filtered: %u, Delta: %d", j, baseline, filtered, delta);
      }
    }
  }

  if (currentTouches == 0xFFFF) {
    handleTouchError();
    // touchErrorOccurred is still set only if the recovery failed
    return touchErrorOccurred ? releaseAllTouchesOnSensorFailure() : false;
  }

  for (int i = 0; i < NUM_FADERS; i++) {
    int touchRead = i;
    if (i < 2) {
      touchRead = i + 10;  // Faders 0 and 1 are on electrodes 10 and 11
    }
    //touchRead = 2 + i;
    bool rawTouch = bitRead(currentTouches, touchRead);

    if (rawTouch) {
      releaseDebounceActive[i] = false;
      if (!touchConfirmed[i]) {
        touchConfirmed[i] = true;
        updateTouchTiming(i, true);
        stateUpdated = true;
      }
      if (touchConfirmed[i]) {
        faders[i].touchDuration = (now >= faders[i].touchStartTime)
                                      ? (now - faders[i].touchStartTime)
                                      : 0;
      }
    } else {
      if (touchConfirmed[i]) {
        if (!releaseDebounceActive[i]) {
          releaseDebounceActive[i] = true;
          releaseDebounceStart[i] = now;
        } else if (now - releaseDebounceStart[i] >= RELEASE_DEBOUNCE_MS) {
          releaseDebounceActive[i] = false;
          touchConfirmed[i] = false;
          updateTouchTiming(i, false);
          stateUpdated = true;
        }
      } else {
        releaseDebounceActive[i] = false;
      }
    }

  }

  return stateUpdated;
}

//================================
// CALIBRATION FUNCTIONS
//================================

static void applyAutoconfig(bool enable) {
  if (enable) {
    // Enable Adafruit's autoconfig with standard limits for 3.3V
    mpr121.writeRegister(MPR121_AUTOCONFIG0, 0x0B);
    mpr121.writeRegister(MPR121_UPLIMIT, 200);
    mpr121.writeRegister(MPR121_TARGETLIMIT, 180);
    mpr121.writeRegister(MPR121_LOWLIMIT, 130);
  } else {
    // Disable autoconfig
    mpr121.writeRegister(MPR121_AUTOCONFIG0, 0x00);
  }
}

static void recalibrateBaselines();

void manualTouchCalibration() {
  recalibrateBaselines();
}

void runTouchCalibration() {
  recalibrateBaselines();
}

static void recalibrateBaselines() {
  configureAutoCalibration();
  mpr121.setThresholds(touchThreshold, releaseThreshold);
}

//================================
// AUTO-CALIBRATION FUNCTIONS
//================================

void setAutoTouchCalibration(int mode) {
  // Validate input
  if (mode < 0 || mode > 1) {
    touchErrorOccurred = true;
    lastTouchError = "Invalid auto-calibration mode. Use 0 or 1.";
    return;
  }
  
  // Update global mode variable
  autoCalibrationMode = mode;
  
  // Apply the new calibration settings
  configureAutoCalibration();
}

void configureAutoCalibration() {
  // Toggle autoconfig based on mode: 0 = off, 1/2 = on
  mpr121.writeRegister(MPR121_ECR, 0x00);  // Stop electrodes while reconfiguring
  bool enableAutoconfig = autoCalibrationMode != 0;
  applyAutoconfig(enableAutoconfig);
  mpr121.writeRegister(MPR121_ECR, 0x8C);  // Enable 12 electrodes (0x80 + 12)
}

//================================
// ERROR HANDLING
//================================

void handleTouchError() {
  touchErrorOccurred = true;
  // Always attempt immediate reinit; keep existing I2C reset behavior
  resetI2CBus();

  if (!mpr121.begin(MPR121_ADDRESS)) {
    lastTouchError = "MPR121 reinit failed";
    return;
  }

  // Reinit successful - restore settings
  mpr121.setThresholds(touchThreshold, releaseThreshold);
  configureAutoCalibration();

  touchErrorOccurred = false;
  reinitializationAttempts = 0;
  lastTouchError = "Recovered from error";
}

String getLastTouchError() {
  return lastTouchError;
}

bool hasTouchError() {
  return touchErrorOccurred;
}

void clearTouchError() {
  touchErrorOccurred = false;
  lastTouchError = "";
  reinitializationAttempts = 0;
}

//================================
// UTILITY FUNCTIONS
//================================

void printFaderTouchStates() {
  if (!debugEnabled(DBG_CH_TOUCH_CORE, DBG_DEBUG)) {
    return;
  }
  TOUCH_DEBUG_PRINT("Fader Touch States:");
  for (int i = 0; i < NUM_FADERS; i++) {
    if (faders[i].touched) {
      TOUCH_DEBUG_PRINTF("  Fader %d: TOUCHED (%lums)", i, faders[i].touchDuration);
    } else {
      TOUCH_DEBUG_PRINTF("  Fader %d: released", i);
    }
  }
}

//================================
// MCP23017 + MTCH101 IMPLEMENTATION
//================================
#elif defined(TOUCH_SENSOR_MCP23017)

// Each fader has its own MTCH101 with an open-drain output (LOW = touched) on an MCP23017 input.
// MCP23017 setup:
//  - Touch pins: input + internal pull-up, interrupt on change (INTCON=0) -> IRQ on touch AND release
//  - Unused pins (GPA5-7, GPB5-7): output LOW, interrupt disabled -> can never trigger the IRQ
//  - IOCON: MIRROR=1 (INTA reports both ports), ODR=1 (open-drain, active LOW)
//    -> matches the Teensy side: IRQ_PIN with pull-up, attachInterrupt(FALLING)
// RESET is tied high, so the chip keeps its old settings across Teensy reboots; every
// relevant register is written explicitly on setup and read back for verification.

// Register addresses (IOCON.BANK = 0, sequential addressing enabled)
static constexpr uint8_t MCP_REG_IODIRA   = 0x00;
static constexpr uint8_t MCP_REG_IPOLA    = 0x02;
static constexpr uint8_t MCP_REG_IPOLB    = 0x03;
static constexpr uint8_t MCP_REG_IOCON    = 0x0A;
static constexpr uint8_t MCP_REG_INTFA    = 0x0E;  // INTFA, INTFB, INTCAPA, INTCAPB, GPIOA, GPIOB follow in order

static constexpr uint8_t MCP_IOCON_MIRROR = 0x40;
static constexpr uint8_t MCP_IOCON_ODR    = 0x04;
static constexpr uint8_t MCP_IOCON_EXPECTED = MCP_IOCON_MIRROR | MCP_IOCON_ODR;

// Max back-to-back reads per call while INTA stays LOW (a change arrived during the previous read)
static constexpr uint8_t MCP_MAX_READS_PER_CALL = 4;

Adafruit_MCP23X17 mcp;

static unsigned long lastTouchPollTime = 0;
static unsigned long releaseDebounceStart[NUM_FADERS] = {0};
static bool releaseDebounceActive[NUM_FADERS] = {false};
static bool rawTouched[NUM_FADERS] = {false};
// Last processed pin levels (bit = 1 -> HIGH -> released). Every 10-bit read is compared against this.
static uint16_t lastPinState = MCP23017_TOUCH_MASK;

// Map fader index to its bit in the 16-bit (GPIOB << 8 | GPIOA) value
// Faders 0-4 are wired to GPB0-GPB4, faders 5-9 to GPA0-GPA4
static inline uint8_t faderBit(int fader) {
  return (fader < 5) ? (8 + fader) : (fader - 5);
}

static inline char faderPort(int fader) {
  return (fader < 5) ? 'B' : 'A';
}

static inline uint8_t faderPortPin(int fader) {
  return (fader < 5) ? fader : (fader - 5);
}

static bool mcpWriteReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MCP23017_ADDRESS);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

static bool mcpReadRegs(uint8_t startReg, uint8_t* buf, uint8_t len) {
  Wire.beginTransmission(MCP23017_ADDRESS);
  Wire.write(startReg);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  if (Wire.requestFrom((uint8_t)MCP23017_ADDRESS, len) != len) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (uint8_t i = 0; i < len; i++) {
    buf[i] = Wire.read();
  }
  return true;
}

// One I2C burst: INTF (which pins fired), INTCAP (pin levels at IRQ time) and GPIO (current levels).
// Reading INTCAP/GPIO clears the interrupt; doing it in one transaction means nothing can slip in between.
static bool mcpReadState(uint16_t& intf, uint16_t& intcap, uint16_t& gpio) {
  uint8_t buf[6];
  if (!mcpReadRegs(MCP_REG_INTFA, buf, sizeof(buf))) {
    return false;
  }
  intf   = (uint16_t(buf[1]) << 8) | buf[0];
  intcap = (uint16_t(buf[3]) << 8) | buf[2];
  gpio   = (uint16_t(buf[5]) << 8) | buf[4];
  return true;
}

// Read back the configuration registers and check they match what setup wrote
static bool verifyMcpConfig() {
  uint8_t r[14];  // IODIRA .. GPPUB
  if (!mcpReadRegs(MCP_REG_IODIRA, r, sizeof(r))) {
    TOUCH_ERROR_PRINT("MCP23017 config read-back failed");
    return false;
  }
  const uint16_t iodir   = (uint16_t(r[1]) << 8) | r[0];
  const uint16_t ipol    = (uint16_t(r[3]) << 8) | r[2];
  const uint16_t gpinten = (uint16_t(r[5]) << 8) | r[4];
  const uint16_t intcon  = (uint16_t(r[9]) << 8) | r[8];
  const uint8_t  iocon   = r[10];
  const uint16_t gppu    = (uint16_t(r[13]) << 8) | r[12];

  TOUCH_RAW_DEBUG_PRINTF("MCP23017 cfg IODIR=0x%04X IPOL=0x%04X GPINTEN=0x%04X INTCON=0x%04X IOCON=0x%02X GPPU=0x%04X",
                         iodir, ipol, gpinten, intcon, iocon, gppu);

  const bool ok = (iodir == MCP23017_TOUCH_MASK) &&
                  (ipol == 0) &&
                  (gpinten == MCP23017_TOUCH_MASK) &&
                  ((intcon & MCP23017_TOUCH_MASK) == 0) &&
                  ((iocon & (MCP_IOCON_MIRROR | MCP_IOCON_ODR)) == MCP_IOCON_EXPECTED) &&
                  ((gppu & MCP23017_TOUCH_MASK) == MCP23017_TOUCH_MASK);
  if (!ok) {
    TOUCH_ERROR_PRINT("MCP23017 config verify failed");
  }
  return ok;
}

// Detect the chip and write the full pin/interrupt configuration
static bool initMcp() {
  static bool mcpBegun = false;

  // Probe first: begin_I2C() allocates a new device object on every call, so only call it once
  Wire.beginTransmission(MCP23017_ADDRESS);
  if (Wire.endTransmission() != 0) {
    TOUCH_ERROR_PRINTF("MCP23017 NOT found at 0x%02X", MCP23017_ADDRESS);
    return false;
  }
  if (!mcpBegun) {
    if (!mcp.begin_I2C(MCP23017_ADDRESS, &Wire)) {
      TOUCH_ERROR_PRINTF("MCP23017 NOT found at 0x%02X", MCP23017_ADDRESS);
      return false;
    }
    mcpBegun = true;
    Wire.setClock(400000);  // begin_I2C() re-runs Wire.begin(), restore the shared bus speed
  }
  TOUCH_DEBUG_PRINTF("MCP23017 found at 0x%02X", MCP23017_ADDRESS);

  // Polarity not inverted: GPIO reflects the real pin level (LOW = touched)
  bool ok = mcpWriteReg(MCP_REG_IPOLA, 0x00) && mcpWriteReg(MCP_REG_IPOLB, 0x00);

  // INTA mirrors both ports, open-drain (external pull-up), active LOW
  mcp.setupInterrupts(true, true, LOW);

  for (uint8_t pin = 0; pin < 16; pin++) {
    watchdogFeed();  // ~100 register transfers; slow when every I2C transfer runs into its timeout
    if (bitRead(MCP23017_TOUCH_MASK, pin)) {
      mcp.pinMode(pin, INPUT_PULLUP);
      mcp.setupInterruptPin(pin, CHANGE);
    } else {
      mcp.disableInterruptPin(pin);
      mcp.digitalWrite(pin, LOW);   // Latch LOW before switching to output to avoid a HIGH glitch
      mcp.pinMode(pin, OUTPUT);
    }
  }

  ok &= verifyMcpConfig();
  return ok;
}

// Used for debug and touch timing
void updateTouchTiming(int i, bool newTouchState) {
  unsigned long currentTime = millis();

  if (newTouchState && !faders[i].touched) {
    faders[i].touchStartTime = currentTime;
    faders[i].touchDuration = 0;
  } else if (!newTouchState && faders[i].touched) {
    faders[i].releaseTime = currentTime;
    faders[i].touchDuration = (currentTime >= faders[i].touchStartTime)
                                  ? (currentTime - faders[i].touchStartTime)
                                  : 0;
  } else if (newTouchState && faders[i].touched) {
    if (currentTime >= faders[i].touchStartTime) {
      faders[i].touchDuration = currentTime - faders[i].touchStartTime;
    } else {
      faders[i].touchStartTime = currentTime;
      faders[i].touchDuration = 0;
    }
  }

  faders[i].touched = newTouchState;
}

// Compare every touch bit of 'from' against 'to' and handle each touch / release edge.
// 'source' tells the debug output whether the edge was seen in INTCAP or GPIO.
static bool applyPinEdges(uint16_t from, uint16_t to, const char* source,
                          uint16_t intf, uint16_t intcap, uint16_t gpio) {
  const uint16_t changed = (from ^ to) & MCP23017_TOUCH_MASK;
  if (changed == 0) {
    return false;
  }

  bool stateUpdated = false;
  for (int i = 0; i < NUM_FADERS; i++) {
    const uint8_t bit = faderBit(i);
    if (!bitRead(changed, bit)) {
      continue;
    }

    const bool touched = !bitRead(to, bit);  // MTCH101 pulls LOW when touched
    rawTouched[i] = touched;

    TOUCH_DEBUG_PRINTF("F%d (GP%c%u) %s [%s] pin=%s INTF=0x%04X INTCAP=0x%04X GPIO=0x%04X",
                       i, faderPort(i), faderPortPin(i),
                       touched ? "TOUCH" : "RELEASE", source,
                       touched ? "LOW" : "HIGH",
                       intf, intcap, gpio);

    if (touched) {
      releaseDebounceActive[i] = false;
      if (!touchConfirmed[i]) {
        touchConfirmed[i] = true;
        updateTouchTiming(i, true);
        stateUpdated = true;
      }
    }
    // Releases are confirmed by the debounce in processTouchChanges()
  }
  return stateUpdated;
}

// Read the expander once and process all edges since the last read.
static bool readAndApplyMcp(bool& stateUpdated) {
  uint16_t intf = 0, intcap = 0, gpio = 0;
  if (!mcpReadState(intf, intcap, gpio)) {
    TOUCH_ERROR_PRINT("MCP23017 read failed");
    return false;
  }

  TOUCH_RAW_DEBUG_PRINTF("MCP23017 INTF=0x%04X INTCAP=0x%04X GPIO=0x%04X (A=0x%02X B=0x%02X) last=0x%04X",
                         intf, intcap, gpio, gpio & 0xFF, gpio >> 8, lastPinState);

  // INTCAP is only valid for a port whose INTF shows a pending interrupt; otherwise it is stale
  uint16_t capValid = 0;
  if (intf & 0x00FF) capValid |= 0x00FF;
  if (intf & 0xFF00) capValid |= 0xFF00;
  const uint16_t captured = (intcap & capValid) | (lastPinState & ~capValid);

  // Two steps: last -> state at IRQ time, then IRQ time -> now.
  // A touch shorter than the I2C latency appears only in INTCAP and is still registered.
  stateUpdated |= applyPinEdges(lastPinState, captured, "INTCAP", intf, intcap, gpio);
  stateUpdated |= applyPinEdges(captured, gpio, "GPIO", intf, intcap, gpio);

  lastPinState = gpio & MCP23017_TOUCH_MASK;
  return true;
}

// After a failed recovery: forget the pin state so any fader still held when the chip comes back
// produces a fresh TOUCH edge, then release all touched faders.
static bool releaseAllOnMcpFailure() {
  for (int i = 0; i < NUM_FADERS; i++) {
    rawTouched[i] = false;
    releaseDebounceActive[i] = false;
  }
  lastPinState = MCP23017_TOUCH_MASK;
  return releaseAllTouchesOnSensorFailure();
}

bool setupTouch() {
  pinMode(IRQ_PIN, INPUT_PULLUP);

  // Start I2C communication using the shared bus settings
  resetI2CBus();

  for (int i = 0; i < NUM_FADERS; i++) {
    releaseDebounceStart[i] = 0;
    releaseDebounceActive[i] = false;
    rawTouched[i] = false;
    touchConfirmed[i] = false;
  }
  lastPinState = MCP23017_TOUCH_MASK;  // Assume all released, so faders touched at boot produce a TOUCH edge

  if (!initMcp()) {
    touchErrorOccurred = true;
    lastTouchError = "MCP23017 not found/config failed at address 0x" + String(MCP23017_ADDRESS, HEX) + ". Check wiring!";
    return false;
  }

  attachInterrupt(digitalPinToInterrupt(IRQ_PIN), handleTouchInterrupt, FALLING);

  touchErrorOccurred = false;
  lastTouchError = "";

  // Initial read: clears a pending INTA and picks up the starting pin state
  touchStateChanged = true;
  processTouchChanges();
  return true;
}

bool processTouchChanges() {
  const unsigned long now = millis();
  bool due = touchStateChanged;
  if (TOUCH_BACKUP_POLL_MS > 0) {
    // Periodic poll: completes release debounce and catches a missed IRQ
    due = due || (now - lastTouchPollTime >= TOUCH_BACKUP_POLL_MS);
  }
  if (!due) {
    return false;
  }

  const bool wasIrq = touchStateChanged;
  touchStateChanged = false;
  lastTouchPollTime = now;

  // On backup polls also check the chip still holds our config (e.g. after a power glitch on the MCP)
  if (!wasIrq) {
    uint8_t iocon = 0;
    if (!mcpReadRegs(MCP_REG_IOCON, &iocon, 1) ||
        (iocon & (MCP_IOCON_MIRROR | MCP_IOCON_ODR)) != MCP_IOCON_EXPECTED) {
      TOUCH_ERROR_PRINTF("MCP23017 config lost (IOCON=0x%02X), reinitializing", iocon);
      handleTouchError();
      return touchErrorOccurred ? releaseAllOnMcpFailure() : false;
    }
  }

  bool stateUpdated = false;

  // If INTA is still LOW after a read, a new change arrived during the read. INTA never went
  // HIGH, so there will be no new FALLING edge: read again right away.
  for (uint8_t attempt = 0; attempt < MCP_MAX_READS_PER_CALL; attempt++) {
    if (!readAndApplyMcp(stateUpdated)) {
      handleTouchError();
      if (touchErrorOccurred) {
        stateUpdated |= releaseAllOnMcpFailure();
      }
      return stateUpdated;
    }
    if (digitalRead(IRQ_PIN) == HIGH) {
      break;
    }
  }

  for (int i = 0; i < NUM_FADERS; i++) {
    if (rawTouched[i]) {
      // While held, update duration
      faders[i].touchDuration = (now >= faders[i].touchStartTime)
                                    ? (now - faders[i].touchStartTime)
                                    : 0;
    } else if (touchConfirmed[i]) {
      // Debounce release: require stable "not touched" for RELEASE_DEBOUNCE_MS
      if (!releaseDebounceActive[i]) {
        releaseDebounceActive[i] = true;
        releaseDebounceStart[i] = now;
      } else if (now - releaseDebounceStart[i] >= RELEASE_DEBOUNCE_MS) {
        releaseDebounceActive[i] = false;
        touchConfirmed[i] = false;
        updateTouchTiming(i, false);
        stateUpdated = true;
        TOUCH_DEBUG_PRINTF("F%d release confirmed after debounce (%lums touch)", i, faders[i].touchDuration);
      }
    } else {
      releaseDebounceActive[i] = false;
    }
  }

  return stateUpdated;
}

//================================
// CALIBRATION FUNCTIONS
//================================

// MTCH101 sensors calibrate themselves and have no I2C settings, so these are no-ops.

void runTouchCalibration() {
  TOUCH_DEBUG_PRINT("MCP23017/MTCH101: no software touch calibration");
}

void manualTouchCalibration() {
  runTouchCalibration();
}

void setAutoTouchCalibration(int mode) {
  // Validate input
  if (mode < 0 || mode > 1) {
    touchErrorOccurred = true;
    lastTouchError = "Invalid auto-calibration mode. Use 0 or 1.";
    return;
  }

  // Keep the value so it is still saved to EEPROM, but it has no effect on the MTCH101
  autoCalibrationMode = mode;
}

void configureAutoCalibration() {
}

//================================
// ERROR HANDLING
//================================

void handleTouchError() {
  touchErrorOccurred = true;
  // Always attempt immediate reinit; keep existing I2C reset behavior
  resetI2CBus();

  if (!initMcp()) {
    lastTouchError = "MCP23017 reinit failed";
    return;
  }

  // Re-read the pins right away so no touch or release is lost during recovery
  touchStateChanged = true;

  touchErrorOccurred = false;
  reinitializationAttempts = 0;
  lastTouchError = "Recovered from error";
}

String getLastTouchError() {
  return lastTouchError;
}

bool hasTouchError() {
  return touchErrorOccurred;
}

void clearTouchError() {
  touchErrorOccurred = false;
  lastTouchError = "";
  reinitializationAttempts = 0;
}

//================================
// UTILITY FUNCTIONS
//================================

void printFaderTouchStates() {
  if (!debugEnabled(DBG_CH_TOUCH_CORE, DBG_DEBUG)) {
    return;
  }
  TOUCH_DEBUG_PRINTF("Fader Touch States (last GPIO=0x%04X):", lastPinState);
  for (int i = 0; i < NUM_FADERS; i++) {
    TOUCH_DEBUG_PRINTF("  F%d (GP%c%u) pin=%s %s",
                       i, faderPort(i), faderPortPin(i),
                       bitRead(lastPinState, faderBit(i)) ? "HIGH" : "LOW",
                       touchConfirmed[i] ? "TOUCHED" : "released");
  }
}

#else
#error "No touch sensor selected"
#endif
