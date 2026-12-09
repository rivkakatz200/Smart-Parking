# Smart Parking System

An Arduino-based smart parking prototype developed as a final project in Embedded Systems. The system automates entry and exit gates, tracks available parking spaces, and demonstrates motion-based parking spot indication.

## Features

- Automatic entry and exit gates controlled by two servo motors.
- Ultrasonic distance measurement and configurable entry/exit detection ranges.
- Parking capacity tracking with a default capacity of three vehicles.
- PIR motion-based parking spot indication using red and green LEDs.
- Real-time parking information on a 16×2 I2C LCD.
- Serial commands for configuration, diagnostics, and manual gate testing.
- Finite state machines (FSMs), non-blocking scheduling with `millis()`, interrupt-based PIR event capture, atomic operations, hardware abstraction, and watchdog recovery.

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

The following are reference V6 settings. Adjust them to match the final physical layout and sketch.

| Parameter | Reference value |
| --- | --- |
| Entry detection | 5–10 cm |
| Exit detection | 11–15 cm |
| Clear passage | 18 cm or more |
| Entry servo closed / open | 90° / 0° |
| Exit servo closed / open | 0° / 90° |
| Default capacity | 3 vehicles |
| PIR warm-up | 60 seconds |
| Required LOW interval | 2 seconds |
| PIR HIGH confirmation | 150 ms |
| LCD I2C address | `0x27` |
| Serial baud rate | 115200 |

Keep entry and exit ranges non-overlapping and below `CLEAR_CM`. Calibrate the clear distance and servo angles for the physical model. Configuration commands modify runtime values and are not retained after reset.

## Getting Started

1. Install Arduino IDE and the Arduino AVR Boards package.
2. Install the `Servo` and compatible `LiquidCrystal_I2C` libraries through Library Manager. `Wire` is included with the Arduino AVR core.
3. Open the project's `.ino` sketch in Arduino IDE.
4. Select **Tools → Board → Arduino AVR Boards → Arduino Uno** and the correct serial port.
5. Upload the sketch.
6. Open Serial Monitor at **115200 baud** with **Newline** selected.
7. Keep the passage clear and wait for the PIR readiness message before testing spot detection.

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

- Hardware Abstraction Layer (HAL)
- Finite State Machines (FSMs)
- GPIO and direct AVR port manipulation
- Interrupt Service Routines (ISRs) and atomic access to shared data
- UART serial communication and I2C communication
- Servo pulse control and ultrasonic echo timing
- Cooperative scheduling and bounded sensor polling
- Watchdog timer and error recovery
- Fixed-size buffers and memory-conscious programming

## Limitations

This is an educational prototype, not a production parking controller. A single ultrasonic sensor distinguishes entry and exit using calibrated distance ranges rather than independently measuring vehicle direction. A PIR sensor detects changes in thermal infrared radiation, not stationary vehicle presence, and may not reliably detect a room-temperature toy car. Unrelated motion may change the demonstration spot state. Standard hobby servos do not provide physical position feedback to the sketch. The final model requires hardware calibration and integration testing.

## Project Context

Final project – Embedded Systems course.
