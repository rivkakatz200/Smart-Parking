
#include <Arduino.h>
#include <Servo.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <util/atomic.h>
#include <avr/wdt.h>
#include <avr/power.h>
#include <string.h>

// ==================== CONFIGURATION ====================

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

// Arduino pins
const uint8_t PIR = 2;
const uint8_t TRIG = 4;
const uint8_t ECHO = 5;
const uint8_t GREEN = 6;
const uint8_t RED = 7;

const uint8_t ENTRY_PIN = 9;
const uint8_t EXIT_PIN = 10;

const uint8_t LCD_ADDR = 0x27;

// Servo angles
const uint8_t ENTRY_CLOSED = 40;
const uint8_t ENTRY_OPEN_ANGLE = 0;

const uint8_t EXIT_CLOSED = 0;
const uint8_t EXIT_OPEN_ANGLE = 90;

const int16_t CLEAR_CM = 16;

Servo entryServo, exitServo;
LiquidCrystal_I2C lcd(LCD_ADDR, 16, 2);

// ==================== STATE MACHINES ====================

enum Zone : uint8_t {
  UNKNOWN, ENTRY, EXIT, CLEAR, INVALID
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
  int16_t lo, hi;
};

// Detection distances in centimeters
Range entryRange = {5, 10};
Range exitRange = {11, 15};

GateState gate = IDLE;
SpotState spot = SPOT_FREE;

Zone raw = UNKNOWN;
Zone candidate = UNKNOWN;

uint8_t streak = 0;
uint8_t capacity = 3;
uint8_t occupied = 0;

uint32_t candidateSince = 0;
uint32_t lastGateClose = 0;

int16_t distanceCm = -1;

bool armed = false;
bool dirty = true;
bool debug = true;
bool lcdReady = false;

bool quietActive = false;
bool pirReady = false;
bool pirHigh = false;
bool prevPir = false;

bool countUncertain = false;
bool entryCommand = false;
bool exitCommand = false;

uint32_t bootAt = 0;
uint32_t quietSince = 0;
uint32_t gateSince = 0;
uint32_t lastSample = 0;
uint32_t lastLCD = 0;
uint32_t lastDebug = 0;
uint32_t maxLoopUs = 0;

uint32_t pirHighSince = 0;
uint32_t pirLowSince = 0;

bool pirLowActive = false;
bool pirPending = false;
bool pirHighHandled = false;
bool pirWarned = false;

volatile bool pirRise = false;

char rx[48];
uint8_t rxLen = 0;
bool overflow = false;

// ==================== DECLARATIONS ====================

const __FlashStringHelper* zoneName(Zone z);
void setSpot(SpotState s);
Zone classify(int16_t d);
bool confirmed(Zone z);
void setGate(GateState s);

// ==================== HARDWARE ABSTRACTION ====================

void pirISR() {
  pirRise = true;
}

void halInit() {
  pinMode(PIR, INPUT);
  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);

  pinMode(GREEN, OUTPUT);
  pinMode(RED, OUTPUT);

  digitalWrite(TRIG, LOW);

  entryServo.attach(ENTRY_PIN);
  exitServo.attach(EXIT_PIN);

  Wire.begin();

#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(25000, true);
#endif

  attachInterrupt(
    digitalPinToInterrupt(PIR),
    pirISR,
    RISING
  );
}

void halGates(bool in, bool out) {
  entryCommand = in;
  exitCommand = out;

  entryServo.write(
    in ? ENTRY_OPEN_ANGLE : ENTRY_CLOSED
  );

  exitServo.write(
    out ? EXIT_OPEN_ANGLE : EXIT_CLOSED
  );
}

void halLED(bool occupiedSpot) {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    PORTD =
      (PORTD & ~(_BV(PD6) | _BV(PD7))) |
      (occupiedSpot ? _BV(PD7) : _BV(PD6));
  }
}

// ==================== ULTRASONIC SENSOR ====================

bool halDistance(int16_t &cm) {
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);

  digitalWrite(TRIG, LOW);

  uint32_t us = pulseIn(ECHO, HIGH, 30000UL);

  if (!us) return false;

  uint32_t d =
    (us * 343UL + 10000UL) / 20000UL;

  if (d < 2 || d > 400) return false;

  cm = (int16_t)d;
  return true;
}

// ==================== PIR SENSOR ====================

void halPIR(bool &rise, bool &high) {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    rise = pirRise;
    pirRise = false;
    high = digitalRead(PIR) == HIGH;
  }
}

// ==================== LCD HARDWARE ====================

bool halLCDProbe() {
  Wire.beginTransmission(LCD_ADDR);
  return Wire.endTransmission() == 0;
}

void halLCDLine(uint8_t row, const char *s) {
  lcd.setCursor(0, row);

  bool end = false;

  for (uint8_t i = 0; i < 16; i++) {
    if (!end && !s[i]) end = true;

    lcd.print(end ? ' ' : s[i]);
  }
}

// ==================== STATE NAMES ====================

const __FlashStringHelper* zoneName(Zone z) {
  switch (z) {
    case ENTRY: return F("ENTRY");
    case EXIT: return F("EXIT");
    case CLEAR: return F("CLEAR");
    case INVALID: return F("INVALID");
    default: return F("NEUTRAL");
  }
}

const __FlashStringHelper* gateName() {
  switch (gate) {
    case ENTRY_OPEN: return F("ENTRY_OPEN");
    case EXIT_OPEN: return F("EXIT_OPEN");
    case SENSOR_ERROR: return F("SENSOR_ERROR");
    case GATE_ERROR: return F("GATE_ERROR");
    case RECOVERY: return F("RECOVERY");
    case TEST_MODE: return F("TEST_MODE");
    default: return F("IDLE");
  }
}

const __FlashStringHelper* spotName() {
  switch (spot) {
    case WAIT_QUIET: return F("WAIT_QUIET");
    case WAIT_EXIT: return F("WAIT_EXIT");
    default: return F("FREE");
  }
}

// ==================== PARKING SPOT FSM ====================

void setSpot(SpotState s) {
  spot = s;
  quietActive = false;

  halLED(s != SPOT_FREE);

  Serial.print(F("SPOT="));
  Serial.println(spotName());
}

void updateSpot(uint32_t now) {
  bool rise, high;

  halPIR(rise, high);

  bool newHigh = high && !prevPir;

  if (newHigh) {
    pirHighSince = now;
    pirWarned = false;
  }

  if (rise || newHigh) {
    pirPending = true;
    pirLowActive = false;
    quietActive = false;
  }

  prevPir = high;
  pirHigh = high;

  // Wait for warmup and continuous LOW baseline
  if (!pirReady) {
    pirPending = false;
    pirHighHandled = false;

    if (now - bootAt < PIR_WARMUP) {
      pirLowActive = false;
      return;
    }

    if (high || rise) {
      pirLowActive = false;
      return;
    }

    if (!pirLowActive) {
      pirLowActive = true;
      pirLowSince = now;
    }

    if (now - pirLowSince >= QUIET_MS) {
      pirReady = true;
      quietActive = false;

      Serial.println(
        F("PIR READY: LOW baseline confirmed")
      );
    }

    return;
  }

  // Confirm motion and count each HIGH pulse once
  bool motion = false;

  if (!high) {
    pirPending = false;
    pirHighHandled = false;
  }

  else if (
    pirPending &&
    !pirHighHandled &&
    now - pirHighSince >= PIR_HIGH_CONFIRM_MS
  ) {
    pirHighHandled = true;
    pirPending = false;
    motion = true;

    Serial.println(F("PIR MOTION CONFIRMED"));
  }

  switch (spot) {

    case SPOT_FREE:
      if (motion) {
        setSpot(WAIT_QUIET);
      }
      break;

    case WAIT_QUIET:

      if (high || rise) {
        quietActive = false;
        break;
      }

      if (!quietActive) {
        quietActive = true;
        quietSince = now;
      }

      if (now - quietSince >= QUIET_MS) {
        setSpot(WAIT_EXIT);
      }

      break;

    case WAIT_EXIT:
      if (motion) {
        setSpot(SPOT_FREE);
      }
      break;
  }
}

// ==================== DISTANCE CLASSIFICATION ====================

Zone classify(int16_t d) {
  if (d < 0) return INVALID;

  if (d >= entryRange.lo && d <= entryRange.hi) {
    return ENTRY;
  }

  if (d >= exitRange.lo && d <= exitRange.hi) {
    return EXIT;
  }

  if (d >= CLEAR_CM) return CLEAR;

  return UNKNOWN;
}

bool confirmed(Zone z) {
  uint32_t required =
    (z == ENTRY) ? ENTRY_CONFIRM_MS :
    (z == EXIT) ? EXIT_CONFIRM_MS :
    (z == CLEAR) ? CLEAR_CONFIRM_MS : 250UL;

  return raw == z &&
         candidate == z &&
         streak >= 3 &&
         millis() - candidateSince >= required;
}

bool clearConfirmed() {
  return confirmed(CLEAR);
}

void resetFilter() {
  raw = UNKNOWN;
  candidate = UNKNOWN;
  streak = 0;
  armed = false;

  candidateSince = millis();
}

void sampleDistance(uint32_t now) {
  if (now - lastSample < SAMPLE_MS) return;

  lastSample = now;

  if (!halDistance(distanceCm)) {
    distanceCm = -1;
  }

  raw = classify(distanceCm);

  if (raw != candidate || streak == 0) {
    candidate = raw;
    streak = 1;
    candidateSince = millis();
  }

  else if (streak < 255) {
    ++streak;
  }
}

// ==================== GATE FSM ====================

void setGate(GateState s) {
  gate = s;
  dirty = true;

  Serial.print(F("GATE="));
  Serial.println(gateName());
}

void updateGate(uint32_t now) {

  if (gate == RECOVERY || gate == TEST_MODE) {
    return;
  }

  // Recover after invalid or timed-out passage
  if (gate == GATE_ERROR) {

    if (clearConfirmed()) {
      halGates(false, false);

      lastGateClose = now;

      setGate(IDLE);
      resetFilter();

      Serial.println(
        F("AUTO RECOVER: passage NOT counted; verify count")
      );
    }

    return;
  }

  // Handle an open gate
  if (gate == ENTRY_OPEN || gate == EXIT_OPEN) {

    if (
      clearConfirmed() &&
      now - gateSince >= GATE_MIN_MS
    ) {

      if (gate == ENTRY_OPEN && occupied < capacity) {
        ++occupied;

        Serial.println(F("CAR ENTERED"));
      }

      else if (gate == EXIT_OPEN) {

        if (occupied > 0) {
          --occupied;

          Serial.println(F("CAR EXITED"));
        }

        else {
          Serial.println(
            F("EXIT CLOSED: count remains zero")
          );
        }
      }

      halGates(false, false);

      lastGateClose = now;

      setGate(IDLE);
      resetFilter();
    }

    else if (
      now - gateSince >= GATE_MAX_MS ||
      confirmed(INVALID)
    ) {
      countUncertain = true;
      armed = false;

      setGate(GATE_ERROR);

      Serial.println(F("ERR GATE HELD OPEN"));
    }

    return;
  }

  // Invalid distance readings
  if (confirmed(INVALID)) {
    armed = false;

    if (gate != SENSOR_ERROR) {
      setGate(SENSOR_ERROR);
    }

    return;
  }

  if (raw == INVALID) return;

  // Arm only after confirmed clear area
  if (clearConfirmed()) {

    if (gate == SENSOR_ERROR) {
      setGate(IDLE);
    }

    if (now - lastGateClose >= SERVO_SETTLE_MS) {
      armed = true;
    }

    return;
  }

  if (gate != IDLE || !armed) return;

  // Entry detection
  if (confirmed(ENTRY)) {
    armed = false;

    if (occupied >= capacity) {
      Serial.println(F("ERR FULL"));
      return;
    }

    halGates(true, false);

    gateSince = now;

    setGate(ENTRY_OPEN);
  }

  // Exit detection
  else if (confirmed(EXIT)) {
    armed = false;

    if (!occupied) {
      countUncertain = true;

      Serial.println(
        F("WARN EMPTY COUNT: exit allowed, count stays zero")
      );
    }

    halGates(false, true);

    gateSince = now;

    setGate(EXIT_OPEN);
  }
}

// ==================== LCD UPDATE ====================

void updateLCD(uint32_t now) {
  if (now - lastLCD < 500) return;

  lastLCD = now;

  if (!halLCDProbe()) {

    if (lcdReady) {
      Serial.println(F("ERR LCD"));
    }

    lcdReady = false;
    dirty = true;
    return;
  }

  if (!lcdReady) {
    lcd.init();
    lcd.backlight();

    lcdReady = true;
    dirty = true;
  }

  if (!dirty) return;

  const char *line = "SMART PARKING";

  switch (gate) {

    case IDLE:

      if (countUncertain) {
        line = "CHECK CAR COUNT";
      }

      else if (occupied == capacity) {
        line = "PARKING FULL";
      }

      break;

    case ENTRY_OPEN:
      line = "CAR ENTERING";
      break;

    case EXIT_OPEN:
      line = "CAR EXITING";
      break;

    case SENSOR_ERROR:
      line = "SENSOR ERROR";
      break;

    case GATE_ERROR:
      line = "GATE ERROR";
      break;

    case RECOVERY:
      line = "CHECK CAR COUNT";
      break;

    case TEST_MODE:
      line = "SERVO TEST";
      break;
  }

  char buf[17];

  snprintf(
    buf,
    sizeof(buf),
    "Free: %u/%u",
    (unsigned)(capacity - occupied),
    (unsigned)capacity
  );

  halLCDLine(0, line);
  halLCDLine(1, buf);

  dirty = false;
}

// ==================== SERIAL LOGGING ====================

void status() {

  Serial.print(F("CM="));
  Serial.print(distanceCm);

  Serial.print(F(" ZONE="));
  Serial.print(zoneName(raw));

  Serial.print(F(" STREAK="));
  Serial.print(streak);

  Serial.print(F(" ARMED="));
  Serial.print(armed);

  Serial.print(F(" GATE="));
  Serial.print(gateName());

  Serial.print(F(" ENTRY_PIN="));
  Serial.print(ENTRY_PIN);

  Serial.print(F(" ANGLE="));
  Serial.print(
    entryCommand ? ENTRY_OPEN_ANGLE : ENTRY_CLOSED
  );

  Serial.print(F(" EXIT_PIN="));
  Serial.print(EXIT_PIN);

  Serial.print(F(" ANGLE="));
  Serial.print(
    exitCommand ? EXIT_OPEN_ANGLE : EXIT_CLOSED
  );

  Serial.print(F(" PIR="));
  Serial.print(pirHigh ? F("HIGH") : F("LOW"));

  Serial.print(F(" READY="));
  Serial.print(pirReady);

  Serial.print(F(" SPOT="));
  Serial.print(spotName());

  Serial.print(F(" COUNT="));
  Serial.print(occupied);
  Serial.print('/');
  Serial.print(capacity);

  Serial.print(F(" UNCERTAIN="));
  Serial.println(countUncertain);
}

void printHelp() {
  Serial.println(F("AVAILABLE COMMANDS:"));
  Serial.println(F("STATUS"));
  Serial.println(F("SET_SPACES N"));
  Serial.println(F("SET_ENTRY MIN MAX"));
  Serial.println(F("SET_EXIT MIN MAX"));
  Serial.println(F("DEBUG ON"));
  Serial.println(F("DEBUG OFF"));
  Serial.println(F("RESET"));
  Serial.println(F("RECOVER N"));
  Serial.println(F("SPOT_FREE"));
  Serial.println(F("SPOT_OCCUPIED"));
  Serial.println(F("TEST_ENTRY"));
  Serial.println(F("TEST_EXIT"));
  Serial.println(F("TEST_CLOSE"));
}

bool number(const char *s, int &v) {
  if (!s || !*s) return false;

  unsigned n = 0;

  while (*s) {
    if (*s < '0' || *s > '9') {
      return false;
    }

    n = n * 10 + (*s++ - '0');

    if (n > 400) return false;
  }

  v = n;
  return true;
}

bool idleConfig() {
  return gate == IDLE || gate == SENSOR_ERROR;
}

// ==================== SERIAL COMMANDS ====================

void command(char *s) {

  for (char *p = s; *p; p++) {

    if (*p >= 'a' && *p <= 'z') {
      *p -= 32;
    }
  }

  char *c = strtok(s, " \t");
  char *a = strtok(NULL, " \t");
  char *b = strtok(NULL, " \t");

  if (!c) return;

  if (strtok(NULL, " \t")) {
    Serial.println(F("ERR ARGUMENTS"));
    return;
  }

  int x, y;

  if (!strcmp(c, "HELP") && !a) {
    printHelp();
    return;
  }

  if (!strcmp(c, "STATUS") && !a) {
    status();

    Serial.print(F("Max loop us="));
    Serial.println(maxLoopUs);

    return;
  }

  if (
    !strcmp(c, "DEBUG") &&
    a && !b &&
    (!strcmp(a, "ON") || !strcmp(a, "OFF"))
  ) {
    debug = !strcmp(a, "ON");
  }

  else if (
    !strcmp(c, "SET_SPACES") &&
    !b &&
    idleConfig() &&
    number(a, x) &&
    x >= 1 &&
    x <= 10 &&
    x >= occupied
  ) {
    capacity = x;
    dirty = true;
  }

  else if (
    (!strcmp(c, "SET_ENTRY") ||
     !strcmp(c, "SET_EXIT")) &&
    idleConfig() &&
    number(a, x) &&
    number(b, y) &&
    x >= 2 &&
    x <= y &&
    y < CLEAR_CM
  ) {

    if (!strcmp(c, "SET_ENTRY") && y < exitRange.lo) {
      entryRange = {(int16_t)x, (int16_t)y};
    }

    else if (
      !strcmp(c, "SET_EXIT") &&
      x > entryRange.hi
    ) {
      exitRange = {(int16_t)x, (int16_t)y};
    }

    else {
      Serial.println(F("ERR RANGE"));
      return;
    }

    resetFilter();
  }

  else if (
    !strcmp(c, "RESET") &&
    !a &&
    idleConfig() &&
    clearConfirmed()
  ) {
    occupied = 0;
    countUncertain = false;

    setSpot(SPOT_FREE);
    halGates(false, false);

    lastGateClose = millis();

    setGate(IDLE);
    resetFilter();
  }

  else if (
    !strcmp(c, "RECOVER") &&
    !b &&
    gate != ENTRY_OPEN &&
    gate != EXIT_OPEN &&
    clearConfirmed() &&
    number(a, x) &&
    x <= capacity
  ) {
    occupied = x;
    countUncertain = false;

    halGates(false, false);

    lastGateClose = millis();

    setGate(IDLE);
    resetFilter();
  }

  else if (!strcmp(c, "SPOT_FREE") && !a) {
    setSpot(SPOT_FREE);
  }

  else if (!strcmp(c, "SPOT_OCCUPIED") && !a) {
    setSpot(WAIT_QUIET);
  }

  else if (
    (!strcmp(c, "TEST_ENTRY") ||
     !strcmp(c, "TEST_EXIT")) &&
    !a &&
    (gate == IDLE || gate == TEST_MODE) &&
    clearConfirmed()
  ) {
    bool in = !strcmp(c, "TEST_ENTRY");

    halGates(in, !in);

    setGate(TEST_MODE);

    armed = false;
  }

  else if (
    !strcmp(c, "TEST_CLOSE") &&
    !a &&
    gate == TEST_MODE &&
    clearConfirmed()
  ) {
    halGates(false, false);

    lastGateClose = millis();

    setGate(IDLE);
    resetFilter();
  }

  else {
    Serial.println(F("ERR COMMAND OR STATE"));
    return;
  }

  Serial.println(F("OK"));
}

// ==================== UART UPDATE ====================

void updateUART() {

  for (
    uint8_t budget = 0;
    budget < 32 && Serial.available();
    ++budget
  ) {

    char c = Serial.read();

    if (c == '\n' || c == '\r') {

      if (overflow) {
        Serial.println(F("ERR LINE TOO LONG"));
      }

      else if (rxLen) {
        rx[rxLen] = 0;
        command(rx);
      }

      rxLen = 0;
      overflow = false;
    }

    else if (!overflow) {

      if (rxLen < sizeof(rx) - 1) {
        rx[rxLen++] = c;
      }

      else {
        overflow = true;
      }
    }
  }
}

// ==================== SETUP ====================

void setup() {

  uint8_t resetFlags = MCUSR;

  MCUSR = 0;

  wdt_disable();

  Serial.begin(115200);

  halInit();

  power_adc_disable();

  halGates(false, false);
  halLED(false);

  bootAt = millis();
  lastGateClose = bootAt;

  if (resetFlags & _BV(WDRF)) {
    gate = RECOVERY;
    countUncertain = true;

    Serial.println(
      F("WATCHDOG RESET: verify count")
    );
  }

  Serial.println(F("================================"));
  Serial.println(F("SMART PARKING V6"));
  Serial.println(F("ENTRY PIN: D9"));
  Serial.println(F("EXIT PIN: D10"));
  Serial.println(F("ENTRY 5-10 EXIT 11-15 CLEAR 18+"));
  Serial.println(F("ENTRY: CLOSED 90, OPEN 0"));
  Serial.println(F("EXIT: CLOSED 0, OPEN 90"));
  Serial.println(F("PIR WARMUP: 60 SECONDS"));
  Serial.println(F("================================"));

  printHelp();

  wdt_enable(WDTO_4S);
}

// ==================== MAIN LOOP ====================

void loop() {

  uint32_t start = micros();

  updateUART();

  updateSpot(millis());
  sampleDistance(millis());
  updateGate(millis());
  updateLCD(millis());

  uint32_t now = millis();

  if (
    now - bootAt >= PIR_WARMUP &&
    pirHigh &&
    !pirWarned &&
    now - pirHighSince >= 30000UL
  ) {
    pirWarned = true;

    Serial.println(
      F("WARN PIR STUCK HIGH: check OUT, TIME, wiring")
    );
  }

  if (debug && now - lastDebug >= 500) {
    lastDebug = now;
    status();
  }

  uint32_t elapsed = micros() - start;

  if (elapsed > maxLoopUs) {
    maxLoopUs = elapsed;
  }

  wdt_reset();
}
