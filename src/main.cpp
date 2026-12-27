// EvoFaderWing
// Main.cpp

// Teensy 4.1

#include <Arduino.h>
#include <QNEthernet.h>
#include <LiteOSCParser.h>

#include "Config.h"
#include "EEPROMStorage.h"
#include "TouchSensor.h"
#include "NetworkOSC.h"
#include "NetworkManager.h"
#include "FaderControl.h"
#include "NeoPixelControl.h"
#include "WebServer.h"
#include "Utils.h"
#include "i2cPolling.h"
#include "OLED.h"
#include "Keysend.h"
#include "KeyLedControl.h"
#include "Watchdog.h"

using namespace qindesign::network;
using qindesign::osc::LiteOSCParser;


unsigned long lastI2CPollTime = 0;     // Time of last I2C poll cycle

OLED display;             // define display 
//================================
// MAIN ARDUINO FUNCTIONS
//================================

// Always-on startup trace (independent of debug levels): stage name, result and time since power-up.
// Shows where a slow or failed boot gets stuck.
static void bootLog(const char* stage, const char* result = "ok") {
  watchdogFeed();     // Each completed boot stage counts as progress
  traceStage(stage);  // Survives a watchdog reset, so the next boot can tell where this run stopped
  Serial.printf("[BOOT] %6lu ms  %-22s %s\n", millis(), stage, result);
}

void setup() {
  // Start the keyboard interface early so the USB device enumerates consistently on Windows
  initKeyboard();

  Serial.begin(SERIAL_BAUD);
  while (!Serial && millis() < 4000) {}

  Serial.printf("[BOOT] %s v%s starting\n", PROJECT_NAME, SW_VERSION);
  bootLog("serial", Serial ? "host connected" : "no host (4 s wait)");

  // Why did the Teensy (re)start? power-on, watchdog (lock-up recovered), crash, ...
  printResetCause();
  printLastRunTrace();  // Where the previous run was when it stopped (after watchdog/crash resets)

  // Report a crash from the previous run (the Teensy restarts automatically after a fault)
  if (CrashReport) {
    Serial.println("[BOOT] Previous run CRASHED:");
    Serial.print(CrashReport);
  }
  CrashReport.clear();  // Also clears the breadcrumb trace for this run
  clearResetCause();

  // From here on a lock-up resets the Teensy instead of leaving it dead
  watchdogBegin();
  char wdMsg[24];
  snprintf(wdMsg, sizeof(wdMsg), "started (%u ms)", (unsigned)WATCHDOG_TIMEOUT_MS);
  bootLog("watchdog", wdMsg);

  // Free the I2C bus before anything uses it; a slave without reset (MCP23017) may still hold SDA low
  int i2cRecovery = recoverI2CBus();
  if (i2cRecovery == 0) {
    bootLog("i2c bus", "free");
  } else if (i2cRecovery > 0) {
    char msg[40];
    snprintf(msg, sizeof(msg), "was STUCK, freed (%d clocks)", i2cRecovery);
    bootLog("i2c bus", msg);
  } else {
    bootLog("i2c bus", "STUCK - SDA held low");
  }

  SYSTEM_DEBUG_PRINT("EvoFaderWing init...");

  // Initialize faders
  initializeFaders();
  configureFaderPins();
  bootLog("fader pins");

  // Initialize touch sensor (MTCH2120 / MPR121 / MCP23017, selected in platformio.ini)
  if (!setupTouch()) {
    TOUCH_ERROR_PRINT("Touch sensor init failed!");
    bootLog("touch sensor", "FAILED");
  } else {
    bootLog("touch sensor");
  }

  // Start NeoPixels
  setupNeoPixels();
  setupKeyLeds();
  bootLog("pixels");

    // Check calibration will load calibration data if present ortherwise it will run calibration
  checkCalibration();
  bootLog("calibration");

  // Load configurations from EEPROM
  loadAllConfig();
  bootLog("config loaded");

  bootLog("faders moving", "all motors start");
  Serial.flush();  // Make sure this line is out before the motor inrush current hits the supply
  moveAllFadersToSetpoints();
  waitForFaderMoves();  // Moves are non-blocking; wait here so touch calibration sees parked faders
  bootLog("faders parked");
  // Calibrate touch sensor once faders are parked at center
  runTouchCalibration();
  bootLog("touch calibration");

  //Setup I2C Slaves so we can also check for network reset
  setupI2cPolling();
  bootLog("i2c polling");

  // Setup OLED before network to watch for no dhcp server and know were booting
  display.setupOLED();
  bootLog("oled", display.isInitialized() ? "ok" : "NOT FOUND");

  // Set up network manager and network-facing services
  initNetworkManager();
  bootLog("network");

  // Start web server for configuration
  startWebServer();
  bootLog("web server");

  fadeSequence(50,1000); // Startup indication after initialization completes
  bootLog("startup animation");

  //Network reset check
  resetCheckStartTime = millis();

  SYSTEM_DEBUG_PRINT("Initialization complete");
  bootLog("init complete");
  traceStage("main loop");
}

void loop() {
  watchdogFeed();
  Ethernet.loop();

  static unsigned long lastNetworkServiceMs = 0;
  const unsigned long now = millis();
  const unsigned long networkServiceIntervalMs = networkIsConnected() ? 100UL : 50UL;
  if (now - lastNetworkServiceMs >= networkServiceIntervalMs) {
    lastNetworkServiceMs = now;
    serviceNetwork();
  }

  // Network reset check exiry PRESS 401 5 times during this time for network reset

  if (checkForReset && (millis() - resetCheckStartTime > 5000)) {
    checkForReset = false;
    SYSTEM_DEBUG_PRINT("[RESET] Reset check window expired.");
  }
  
  checkFaderRetry();  // Restart timed-out fader moves after their retry interval

  // Drive moving faders (non-blocking). Called several times per loop for a steady control rate;
  // it is rate-limited internally and also runs from yield() so blocking code (web responses,
  // startup animation) cannot leave a motor running unattended.
  serviceFaderMotion();

  // Check for manual fader movement
  handleFaders();

  // Handle I2C Polling for encoders keypresses and encoder key press
  handleI2c();
  serviceFaderMotion();

  // Process queued OSC packets from UDP callback
  processOscQueue();
  serviceFaderMotion();

    
  // Process touch changes 
  if (processTouchChanges()) { updateBrightnessOnFaderTouchChange(); }

  // Check for web requests
  pollWebServer();
  serviceFaderMotion();


  // Handle touch sensor errors, no longer needed used for debugging
  if (hasTouchError()) {
    TOUCH_ERROR_PRINT(getLastTouchError().c_str());
    clearTouchError();
  }
  
    // Update NeoPixels
  updateNeoPixels();
  updateKeyLeds();

  // Check for reboot from serial, used for uploading firmware without having to press physical button
  checkSerialForReboot();

}


// oled display functions

void displayIPAddress(){
  display.showIPAddress(networkGetLocalIP(), netConfig.oscPort, netConfig.sendToIP);
}

void displayShowResetHeader(){
  display.clear();
  display.showHeader("Network Reset");
}
