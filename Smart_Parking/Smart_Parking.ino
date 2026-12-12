
#include "Variables.h"
#include "Functions.h"

// ==================== SETUP ====================

void setup() {

  // Read and clear reset flags
  uint8_t resetFlags = MCUSR;

  MCUSR = 0;

  wdt_disable();

  // Initialize UART and hardware
  Serial.begin(115200);

  halInit();

  // Disable unused ADC peripheral
  power_adc_disable();

  // Initial system state
  halGates(false, false);
  halLED(false);

  bootAt = millis();
  lastGateClose = bootAt;

  // Watchdog recovery
  if (resetFlags & _BV(WDRF)) {
    gate = RECOVERY;
    countUncertain = true;

    Serial.println(
      F("WATCHDOG RESET: verify count")
    );
  }

  // Print current configuration
  Serial.println(F("================================"));
  Serial.println(F("SMART PARKING V6 - MODULAR"));

  Serial.print(F("ENTRY PIN: D"));
  Serial.println(ENTRY_PIN);

  Serial.print(F("EXIT PIN: D"));
  Serial.println(EXIT_PIN);

  Serial.print(F("ENTRY RANGE: "));
  Serial.print(entryRange.lo);
  Serial.print('-');
  Serial.println(entryRange.hi);

  Serial.print(F("EXIT RANGE: "));
  Serial.print(exitRange.lo);
  Serial.print('-');
  Serial.println(exitRange.hi);

  Serial.print(F("CLEAR CM: "));
  Serial.println(CLEAR_CM);

  Serial.print(F("ENTRY CLOSED: "));
  Serial.println(ENTRY_CLOSED);

  Serial.print(F("ENTRY OPEN: "));
  Serial.println(ENTRY_OPEN_ANGLE);

  Serial.print(F("EXIT CLOSED: "));
  Serial.println(EXIT_CLOSED);

  Serial.print(F("EXIT OPEN: "));
  Serial.println(EXIT_OPEN_ANGLE);

  Serial.print(F("PIR WARMUP SEC: "));
  Serial.println(PIR_WARMUP / 1000UL);

  Serial.println(F("================================"));

  printHelp();

  // Enable watchdog
  wdt_enable(WDTO_4S);
}

// ==================== MAIN LOOP ====================

void loop() {

  uint32_t start = micros();

  // Cooperative task scheduling
  updateUART();

  updateSpot(millis());

  sampleDistance(millis());

  updateGate(millis());

  updateLCD(millis());

  uint32_t now = millis();

  // PIR diagnostic warning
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

  // Periodic system logging
  if (debug && now - lastDebug >= 500) {
    lastDebug = now;
    status();
  }

  // Measure maximum loop execution time
  uint32_t elapsed = micros() - start;

  if (elapsed > maxLoopUs) {
    maxLoopUs = elapsed;
  }

  // Reset watchdog counter
  wdt_reset();
}
