// Watchdog.cpp

#include "Watchdog.h"

static bool watchdogRunning = false;

void watchdogFeed() {
  if (!watchdogRunning) {
    return;
  }
  // Service sequence: 0x5555 followed by 0xAAAA reloads the counter
  WDOG1_WSR = 0x5555;
  WDOG1_WSR = 0xAAAA;
}

void watchdogBegin() {
  if (watchdogRunning) {
    return;
  }

  CCM_CCGR3 |= CCM_CCGR3_WDOG1(CCM_CCGR_ON);
  WDOG1_WMCR = 0;  // Disable the 16 s power-down counter

  // Timeout = (WT + 1) * 0.5 s. WDE enables the watchdog (write-once until the next reset).
  // SRS/WDA = 1: no software reset / no software WDOG_B assertion, only the timeout resets.
  const uint16_t wt = (WATCHDOG_TIMEOUT_MS / 500) - 1;
  WDOG1_WCR = WDOG_WCR_WT(wt) | WDOG_WCR_SRS | WDOG_WCR_WDA | WDOG_WCR_WDE;
  watchdogRunning = true;
  watchdogFeed();
  // Deliberately NOT fed from yield(): a hang in a loop that keeps calling yield()/delay()
  // must still trigger the watchdog. Long but healthy steps feed it explicitly.
}

void printResetCause() {
  const uint32_t srsr = SRC_SRSR;
  const uint32_t gpr5 = SRC_GPR5;

  Serial.printf("[BOOT] reset cause (SRSR=0x%03lX):", srsr);
  if (srsr & SRC_SRSR_IPP_RESET_B)        Serial.print(" power-on/reset-pin/upload");
  if (srsr & SRC_SRSR_LOCKUP_SYSRESETREQ) {
    Serial.print(gpr5 == 0x0BAD00F1 ? " auto-reboot-after-CRASH" : " software-reset-or-CPU-LOCKUP");
  }
  if (srsr & SRC_SRSR_WDOG_RST_B)         Serial.print(" WATCHDOG");
  if (srsr & SRC_SRSR_WDOG3_RST_B)        Serial.print(" WATCHDOG3");
  if (srsr & SRC_SRSR_TEMPSENSE_RST_B)    Serial.print(" OVER-TEMPERATURE");
  if (srsr & SRC_SRSR_CSU_RESET_B)        Serial.print(" security-monitor");
  if (srsr & SRC_SRSR_IPP_USER_RESET_B)   Serial.print(" power-button");
  if (srsr & (SRC_SRSR_JTAG_RST_B | SRC_SRSR_JTAG_SW_RST)) Serial.print(" JTAG");
  if (srsr == 0)                          Serial.print(" none recorded");
  Serial.println();
}

// Clear the sticky reset flags so the next boot shows only the newest cause.
// Called after CrashReport (which reads the same register) has been printed.
void clearResetCause() {
  SRC_SRSR = SRC_SRSR;  // Write-1-to-clear
}

//================================
// RUN TRACE (breadcrumbs)
//================================
// Layout of the Teensy core breadcrumb block at 0x2027FFC0 (see CrashReport.h)
struct BreadcrumbBlock {
  uint32_t value[6];
  uint32_t bitmask;
  uint32_t checksum;
};
static volatile BreadcrumbBlock* const kBreadcrumbs = (volatile BreadcrumbBlock*)0x2027FFC0;

static const unsigned int TRACE_SLOT_STAGE  = 1;  // Flash address of the last boot stage name
static const unsigned int TRACE_SLOT_MOTION = 2;  // (step << 8) | fader
static const unsigned int TRACE_SLOT_TIME   = 3;  // millis() of the last motion trace

void traceStage(const char* name) {
  CrashReport.breadcrumb(TRACE_SLOT_STAGE, (uint32_t)name);
}

void traceMotion(MotionTraceStep step, uint8_t fader) {
  CrashReport.breadcrumb(TRACE_SLOT_MOTION, ((uint32_t)step << 8) | fader);
  CrashReport.breadcrumb(TRACE_SLOT_TIME, millis());
}

static const char* motionStepName(uint8_t step) {
  switch (step) {
    case TRACE_MOTION_WAIT_LOOP:     return "waitForFaderMoves loop";
    case TRACE_MOTION_SERVICE_ENTER: return "serviceFaderMotion enter";
    case TRACE_MOTION_ANALOG_READ:   return "analogRead fader";
    case TRACE_MOTION_DRIVE:         return "drive motor";
    case TRACE_MOTION_SERVICE_EXIT:  return "serviceFaderMotion exit";
    default:                         return "?";
  }
}

void printLastRunTrace() {
  // The breadcrumb RAM only survives resets while running (watchdog, crash/lockup, software reset).
  // After power-on or the reset button its content is random, so do not interpret it then.
  if (!(SRC_SRSR & (SRC_SRSR_WDOG_RST_B | SRC_SRSR_WDOG3_RST_B | SRC_SRSR_LOCKUP_SYSRESETREQ))) {
    Serial.println("[BOOT] last run trace: n/a (power-on / reset button)");
    return;
  }

  arm_dcache_delete((void*)kBreadcrumbs, sizeof(BreadcrumbBlock));  // Read what is really in RAM
  const uint32_t mask = kBreadcrumbs->bitmask;
  if (mask == 0 || kBreadcrumbs->checksum != CrashReportClass::checksum(kBreadcrumbs, 28)) {
    Serial.println("[BOOT] last run trace: none (clean power-up)");
    return;
  }

  Serial.print("[BOOT] last run trace:");
  if (mask & (1 << (TRACE_SLOT_STAGE - 1))) {
    const uint32_t addr = kBreadcrumbs->value[TRACE_SLOT_STAGE - 1];
    // Stage names are string literals in program flash; only print pointers that land there
    if (addr >= 0x60000000 && addr < 0x60800000) {
      Serial.printf(" stage='%s'", (const char*)addr);
    } else {
      Serial.printf(" stage=0x%08lX", addr);
    }
  }
  if (mask & (1 << (TRACE_SLOT_MOTION - 1))) {
    const uint32_t m = kBreadcrumbs->value[TRACE_SLOT_MOTION - 1];
    const uint8_t fader = m & 0xFF;
    Serial.printf(" motion='%s'", motionStepName((m >> 8) & 0xFF));
    if (fader != 0xFF) {
      Serial.printf(" fader=%u", fader);
    }
  }
  if (mask & (1 << (TRACE_SLOT_TIME - 1))) {
    Serial.printf(" at=%lu ms", kBreadcrumbs->value[TRACE_SLOT_TIME - 1]);
  }
  Serial.println();
}
