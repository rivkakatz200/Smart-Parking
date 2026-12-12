
#ifndef FUNCTIONS_H
#define FUNCTIONS_H

#include "Variables.h"

// ==================== HAL ====================

void halInit();

void halGates(bool in, bool out);
void halLED(bool occupiedSpot);

bool halDistance(int16_t &cm);
void halPIR(bool &rise, bool &high);

bool halLCDProbe();
void halLCDLine(uint8_t row, const char *s);

// ==================== INTERRUPTS ====================

void pirISR();

// ==================== STATE NAMES ====================

const __FlashStringHelper* zoneName(Zone z);
const __FlashStringHelper* gateName();
const __FlashStringHelper* spotName();

// ==================== SPOT FSM ====================

void setSpot(SpotState s);
void updateSpot(uint32_t now);

// ==================== DISTANCE FILTER ====================

Zone classify(int16_t d);

bool confirmed(Zone z);
bool clearConfirmed();

void resetFilter();
void sampleDistance(uint32_t now);

// ==================== GATE FSM ====================

void setGate(GateState s);
void updateGate(uint32_t now);

// ==================== LCD ====================

void updateLCD(uint32_t now);

// ==================== UART ====================

void status();
void printHelp();

bool number(const char *s, int &v);
bool idleConfig();

void command(char *s);
void updateUART();

#endif
