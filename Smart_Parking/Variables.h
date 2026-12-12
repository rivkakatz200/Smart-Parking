
#ifndef VARIABLES_H
#define VARIABLES_H

#include <Arduino.h>
#include <Servo.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <util/atomic.h>
#include <avr/wdt.h>
#include <avr/power.h>
#include <string.h>

// ==================== TIMING ====================

const uint32_t PIR_WARMUP = 30000UL;
const uint32_t QUIET_MS = 2000UL;

const uint32_t SAMPLE_MS = 65;
const uint32_t GATE_MIN_MS = 1500;
const uint32_t GATE_MAX_MS = 15000;

const uint32_t ENTRY_CONFIRM_MS = 350;
const uint32_t EXIT_CONFIRM_MS = 350;
const uint32_t CLEAR_CONFIRM_MS = 300;
const uint32_t SERVO_SETTLE_MS = 400;

const uint32_t PIR_HIGH_CONFIRM_MS = 100;

// ==================== PINS ====================

const uint8_t PIR = 2;
const uint8_t TRIG = 4;
const uint8_t ECHO = 5;

const uint8_t GREEN = 6;
const uint8_t RED = 7;

const uint8_t ENTRY_PIN = 9;
const uint8_t EXIT_PIN = 10;

const uint8_t LCD_ADDR = 0x27;

// ==================== SERVO ANGLES ====================

const uint8_t ENTRY_CLOSED = 40;
const uint8_t ENTRY_OPEN_ANGLE = 0;

const uint8_t EXIT_CLOSED = 0;
const uint8_t EXIT_OPEN_ANGLE = 90;

// ==================== DISTANCES ====================

const int16_t ENTRY_MIN_CM = 5;
const int16_t ENTRY_MAX_CM = 10;

const int16_t EXIT_MIN_CM = 11;
const int16_t EXIT_MAX_CM = 15;

const int16_t CLEAR_CM = 16;

const uint8_t DEFAULT_CAPACITY = 3;

// ==================== TYPES ====================

enum Zone : uint8_t {
  UNKNOWN,
  ENTRY,
  EXIT,
  CLEAR,
  INVALID
};

enum GateState : uint8_t {
  IDLE,
  ENTRY_OPEN,
  EXIT_OPEN,
  SENSOR_ERROR,
  GATE_ERROR,
  RECOVERY,
  TEST_MODE
};

enum SpotState : uint8_t {
  SPOT_FREE,
  WAIT_QUIET,
  WAIT_EXIT
};

struct Range {
  int16_t lo;
  int16_t hi;
};

// ==================== HARDWARE OBJECTS ====================

extern Servo entryServo;
extern Servo exitServo;

extern LiquidCrystal_I2C lcd;

// ==================== SYSTEM STATES ====================

extern Range entryRange;
extern Range exitRange;

extern GateState gate;
extern SpotState spot;

extern Zone raw;
extern Zone candidate;

// ==================== COUNTERS ====================

extern uint8_t streak;
extern uint8_t capacity;
extern uint8_t occupied;

extern int16_t distanceCm;

// ==================== SYSTEM FLAGS ====================

extern bool armed;
extern bool dirty;
extern bool debug;
extern bool lcdReady;

extern bool quietActive;
extern bool pirReady;
extern bool pirHigh;
extern bool prevPir;

extern bool countUncertain;
extern bool entryCommand;
extern bool exitCommand;

// ==================== TIMERS ====================

extern uint32_t bootAt;
extern uint32_t quietSince;
extern uint32_t gateSince;

extern uint32_t lastSample;
extern uint32_t lastLCD;
extern uint32_t lastDebug;

extern uint32_t candidateSince;
extern uint32_t lastGateClose;
extern uint32_t maxLoopUs;

// ==================== PIR VARIABLES ====================

extern uint32_t pirHighSince;
extern uint32_t pirLowSince;

extern bool pirLowActive;
extern bool pirPending;
extern bool pirHighHandled;
extern bool pirWarned;

// Shared between ISR and main loop
extern volatile bool pirRise;

// ==================== UART BUFFER ====================

extern char rx[48];
extern uint8_t rxLen;
extern bool overflow;

#endif
