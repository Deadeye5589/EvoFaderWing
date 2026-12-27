// FaderControl.h
#ifndef FADER_CONTROL_H
#define FADER_CONTROL_H

#include <Arduino.h>
#include "Config.h"


// Fader initialization
void initializeFaders();
void configureFaderPins();
void calibrateFaders();

// Main fader processing
void handleFaders();


//Fader movement
void setFaderSetpoint(int faderIndex, int oscValue);
void moveAllFadersToSetpoints();   // Non-blocking: starts moves, serviceFaderMotion() drives them
void serviceFaderMotion();         // Call often; also runs from yield()
bool anyFaderMoving();
void waitForFaderMoves(unsigned long maxWaitMs = 10000);  // Blocking, for setup only
void cancelAllFaderMoves();
void resetFaderOwnership();  // Clear manualOverride on all faders (call on desk unlock)


int readFadertoOSC(Fader& f);
int readFaderAnalog(uint8_t pin);  // Use instead of analogRead() for fader pins (guards against nesting via yield())
int getFaderIndexFromID(int id);

// Fader retry
void checkFaderRetry();

#endif // FADER_CONTROL_H