# Smart Parking System

An Arduino-based smart parking prototype developed as a final project in Embedded Systems. The system automates entry and exit gates, tracks available parking spaces, and demonstrates motion-based parking spot indication.

## Features

- Automatic entry and exit gates controlled by two servo motors.
- Ultrasonic distance measurement and configurable entry/exit detection ranges.
- Parking capacity tracking with a default capacity of three vehicles.
- PIR motion-based parking spot indication using red and green LEDs.
- Real-time parking information on a 16×2 I2C LCD.
- Serial commands for configuration, diagnostics, and manual gate testing.
- Finite state machines (FSMs), cooperative scheduling with `millis()`, interrupt-based PIR event capture, atomic operations, hardware abstraction, and watchdog recovery.

## Project Structure

The V6 sketch is organized into four files to separate configuration, shared state, function interfaces, and implementation.

```text
Smart-Parking/
├── README.md
└── Smart_Parking/
    ├── Smart_Parking.ino
    ├── Variables.h
    ├── Functions.h
    └── Functions.cpp
```

| File | Responsibility |
| --- | --- |
| `Smart_Parking.ino` | System initialization (`setup()`), cooperative task scheduling (`loop()`), periodic diagnostics, and watchdog servicing. |
| `Variables.h` | Hardware pins, calibration constants, timing parameters, enums, structures, and `extern` declarations of shared variables. |
| `Functions.h` | Function prototypes for hardware access, state machines, distance filtering, display updates, and serial commands. |
| `Functions.cpp` | Global variable definitions, hardware objects, ISR, and function implementations. |

Header guards prevent repeated inclusion within a translation unit. Shared mutable variables are declared with `extern` and defined once in `Functions.cpp`. The Arduino build process compiles the sketch and C++ source file and links them into one firmware image.

Keep all four source files in the same sketch folder, whose name must match the main `.ino` file. Do not retain an older complete `.ino` sketch in that folder, since it would introduce duplicate definitions.

## Hardware

| Component | Quantity |
| --- | ---: |
| Arduino Uno (ATmega328P compatible) | 1 |
| HC-SR04 ultrasonic sensor | 1 |
| HC-SR501 PIR motion sensor | 1 |
| Servo motor | 2 |
| 16×2 I2C LCD | 1 |
| Red LED | 1 |
| Green LED | 1 |
| 220 Ω resistor | 2 |
| Breadboard and jumper wires | As needed |
| Regulated external 5 V servo power supply | Recommended |

## Wiring

| Component | Signal | Arduino Uno pin |
| --- | --- | --- |
| PIR | OUT | D2 |
| HC-SR04 | TRIG | D4 |
| HC-SR04 | ECHO | D5 |
| Green LED | Anode through 220 Ω resistor | D6 |
| Red LED | Anode through 220 Ω resistor | D7 |
| Entry servo | Signal | D9 |
| Exit servo | Signal | D10 |
| I2C LCD | SDA | A4 |
| I2C LCD | SCL | A5 |

Connect the sensors and LCD to 5 V and GND, and the LED cathodes to GND. A separate regulated 5 V supply rated for both servos is recommended. Connect its ground to Arduino GND, but do not join its positive rail to the Arduino 5 V rail when the Arduino is USB-powered. Disconnect power before changing wiring.

## How It Works

1. The ultrasonic sensor must detect a clear passage before the gate controller is armed.
2. A stable reading within the configured entry or exit range opens the corresponding gate.
3. When a clear passage is confirmed after the minimum opening time, the gate closes and the vehicle count is updated. Entry is blocked when the parking lot is full.
4. The LCD displays the remaining capacity and system status.
5. After PIR warm-up and a continuous LOW baseline, a confirmed motion event marks the demonstration spot as occupied (red LED). After a quiet interval, the next confirmed event marks it as free (green LED).
6. Invalid distance readings or passage timeouts are handled by the gate state machine. An uncertain count can be reconciled manually using a serial command.

The PIR spot indication is independent of the overall capacity counter.

## Configuration

All compile-time configuration is centralized in `Smart_Parking/Variables.h`. The following are the modular V6 reference settings; adjust them to match the final physical layout.

| Parameter | Reference value |
| --- | --- |
| Entry detection | 5–10 cm |
| Exit detection | 11–15 cm |
| Clear passage | 18 cm or more |
| Entry servo closed / open | 40° / 0° |
| Exit servo closed / open | 0° / 90° |
| Default capacity | 3 vehicles |
| Distance sampling interval | 65 ms |
| Entry / exit confirmation | 350 ms and at least 3 samples |
| Clear confirmation | 300 ms and at least 3 samples |
| Minimum / maximum gate opening time | 1.5 s / 15 s |
| Post-close settling time | 400 ms |
| Watchdog timeout | 4 s |
| PIR warm-up | 30 seconds |
| Required LOW interval | 2 seconds |
| PIR HIGH confirmation | 100 ms |
| LCD I2C address | `0x27` |
| Serial baud rate | 115200 |

Keep entry and exit ranges non-overlapping and below `CLEAR_CM`. Calibrate the clear distance and servo angles for the physical model. Configuration commands modify runtime values and are not retained after reset.

## Getting Started

1. Install Arduino IDE and the Arduino AVR Boards package.
2. Install the `Servo` and compatible `LiquidCrystal_I2C` libraries through Library Manager. `Wire` is included with the Arduino AVR core.
3. Clone or download the repository and open `Smart_Parking/Smart_Parking.ino` in Arduino IDE. Keep the three companion files alongside it.
4. Select **Tools → Board → Arduino AVR Boards → Arduino Uno** and the correct serial port.
5. Upload the sketch.
6. Open Serial Monitor at **115200 baud** with **Newline** selected.
7. Keep the passage clear until `ARMED=1`. For spot detection, wait for `PIR READY: LOW baseline confirmed` (60 seconds of warm-up followed by 2 seconds of continuous LOW).

## Serial Commands

| Command | Description |
| --- | --- |
| `HELP` | List available commands |
| `STATUS` | Display system status |
| `SET_SPACES 3` | Set total parking capacity |
| `SET_ENTRY 5 10` | Configure entry range |
| `SET_EXIT 11 15` | Configure exit range |
| `TEST_ENTRY` | Manually open entry gate |
| `TEST_EXIT` | Manually open exit gate |
| `TEST_CLOSE` | Close gates in test mode and resume automatic operation |
| `SPOT_OCCUPIED` | Manually mark the demonstration spot occupied |
| `SPOT_FREE` | Manually mark the demonstration spot free |
| `DEBUG ON` / `DEBUG OFF` | Enable or disable periodic logs |
| `RECOVER 0` | Reconcile the occupied vehicle count to zero |
| `RESET` | Reset count and spot state when permitted |

Some commands require a confirmed clear passage or an idle system. Manual spot commands do not change the overall vehicle count.

## Embedded Systems Concepts

- Modular C++ source and header files, declarations, definitions, and linkage
- Hardware Abstraction Layer (HAL)
- Finite State Machines (FSMs)
- GPIO and direct AVR port manipulation
- Interrupt Service Routines (ISRs) and atomic access to shared data
- UART serial communication and I2C communication
- Servo pulse control and ultrasonic echo timing
- Cooperative scheduling and bounded sensor polling
- Watchdog timer and error recovery
- Fixed-size buffers and memory-conscious programming

## Integration Testing

Use the Serial Monitor to verify the following after compiling and uploading the modular sketch:

| Test | Expected behavior |
| --- | --- |
| Clear passage | `ZONE=CLEAR`, then `ARMED=1` |
| Entry | Stable entry distance opens the entry gate; clearing the passage closes it and increments the count. |
| Exit | Stable exit distance opens the exit gate; clearing the passage closes it and decrements a nonzero count. |
| Manual gate test | `TEST_ENTRY`, `TEST_CLOSE`, `TEST_EXIT`, `TEST_CLOSE` operate the respective gates without counting vehicles. Requires a confirmed clear passage. |
| PIR readiness | `READY=1` after warm-up and a continuous LOW baseline. |
| Spot indication | First confirmed motion turns the red LED on; after a quiet interval, another confirmed motion turns the green LED on. |
| LCD | Remaining capacity and gate status are readable. |
| Fault recovery | Timeout or invalid measurements during a passage mark the count uncertain; verify the count and reconcile using `RECOVER N` when clear. |

These are expected results, not a record of successful tests of the refactored version. The modular version still requires compilation and hardware regression testing.

## Limitations

This is an educational prototype, not a production parking controller. A single ultrasonic sensor distinguishes entry and exit using calibrated distance ranges rather than independently measuring vehicle direction. A PIR sensor detects changes in thermal infrared radiation, not stationary vehicle presence, and may not reliably detect a room-temperature toy car. Unrelated motion may change the demonstration spot state. Standard hobby servos do not provide physical position feedback to the sketch. The final model requires hardware calibration and integration testing. Although the main loop avoids `delay()`, `pulseIn()` can block for up to 30 ms and I2C and serial operations can also take time; this is not a hard real-time guarantee. The count and runtime settings are volatile and are lost on reset.

## Project Context

Final project – Embedded Systems course.
