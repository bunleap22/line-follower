# Line Follower Robot

An Arduino Uno line follower that learns in real time.

- Follows a line with PID control.
- Turns at curves and sharp corners.
- Stops at a marker.
- Calibrates sensors at startup and keeps updating min/max while running.
- Detects line color (black-on-white or white-on-black) and line width automatically.
- Remembers the last side where the line was seen, to recover when the line is lost.
- Tunes PID gains online, raises speed when error stays low, cuts speed when error grows, and saves the best gains to EEPROM.
- Debug data over Serial at 115200 baud.

## Status

Project phase: **Step 1 - hardware plan** (see Build Log). Work happens on the `main-dev` branch.

## Parts list (current robot)

| Part | Notes |
|------|-------|
| Arduino Uno | Kept. Enough pins with a mux. 1 KB EEPROM for PID gains. |
| L298N motor driver | To be replaced by TB6612FNG. |
| 4x yellow TT gear motors | Wired as two sides. To be replaced by N20 motors. |
| 3x digital IR sensor modules | Pins A3 (left), A4 (center), A5 (right). To be replaced by QTR-8A array. |
| 3x 18650 cells + holder | To be replaced by 2x 18650 (2S, 7.4 V). |
| Mini breadboard + acrylic chassis | Chassis kept; breadboard replaced by protoboard. |

## Recommended upgrade parts (prices checked 2026-12-01)

| # | Part | Qty | Price USD | Source |
|---|------|-----|-----------|--------|
| 1 | QTR-8A 8-channel analog reflectance array (clone) | 1 | ~$6.00 | AliExpress |
| - | Premium option: Pololu QTR-MD-08A | 1 | $9.90 | pololu.com |
| 2 | TB6612FNG dual motor driver breakout | 1 | ~$4.20 | AliExpress / JSumo |
| 3 | N20 metal gear motor, 6 V, 600 RPM, 3 mm shaft | 4 | ~$3.50 each | AliExpress |
| 4 | N20 motor mounting brackets (4-pack) | 1 | ~$3.00 | AliExpress |
| 5 | 34 mm wheels for N20, 3 mm bore (4-pack) | 1 | ~$6.00 | AliExpress |
| 6 | CD74HC4051 8-channel analog multiplexer | 1 | ~$1.00 | AliExpress |
| 7 | 2x18650 battery holder with switch | 1 | ~$2.00 | AliExpress |
| 8 | MP1584EN mini buck converter (set to 5 V) | 1 | ~$1.50 | AliExpress |
| 9 | Jumper wires + small protoboard | 1 | ~$2.50 | AliExpress |

Total (AliExpress route): ~$40.20. Premium route (Pololu sensor): ~$44.
All listed sellers ship to Cambodia (AliExpress 2-4 weeks, Pololu worldwide).

## Why each change

1. QTR-8A array: 8 analog readings instead of 3 digital. Smooth proportional position for PID. Line width and color detection.
2. CD74HC4051 mux: reads all 8 sensors through one analog pin (A0). A1-A5 stay free.
3. TB6612FNG: MOSFET outputs, ~0.5 ohm vs ~2 V lost in the L298N. More battery voltage reaches the motors.
4. N20 600 RPM motors: ~3x faster than loaded TT motors, metal gears, ~10 g each vs ~30 g.
5. 2S battery (7.4 V) instead of 3S (11.1 V): correct match for 6 V motors and the TB6612.
6. MP1584EN buck: clean 5 V to the Uno 5V pin so the board never browns out.

## Pin map (new hardware)

### TB6612FNG -> Arduino Uno

| TB6612 pin | Connect to |
|-----------|------------|
| VM | Battery + (2x 18650, 7.4 V) |
| VCC | Uno 5V (from buck) |
| GND | Common ground |
| STBY | Uno D4 |
| PWMA | Uno D5 |
| AIN1 | Uno D6 |
| AIN2 | Uno D7 |
| BIN1 | Uno D8 |
| BIN2 | Uno D9 |
| PWMB | Uno D10 |
| AO1/AO2 | Left motors (parallel) |
| BO1/BO2 | Right motors (parallel) |

### QTR-8A -> CD74HC4051 -> Arduino Uno

| QTR-8A pin | Connect to |
|-----------|------------|
| VCC | Uno 5V |
| GND | GND |
| LEDON | Uno D2 |
| Sensor 1-8 | Mux channels Y0-Y7 |

| Mux pin | Connect to |
|----------|------------|
| SIG (Z) | Uno A0 |
| S0 | Uno D11 |
| S1 | Uno D12 |
| S2 | Uno D13 |
| E (enable) | GND |
| VCC | 5V |
| GND | GND |

### Power

| From | To |
|------|----|
| Battery + | TB6612 VM, MP1584EN IN+ |
| Battery - | GND, MP1584EN IN- |
| MP1584EN OUT (set to 5.0 V) | Uno 5V pin and TB6612 VCC |

### Old pin map (current robot, for reference)

| Function | Pin |
|-----------|-----|
| L298N IN1 / IN2 / IN3 / IN4 | D6 / D7 / D8 / D9 |
| L298N ENA / ENB | D5 / D10 |
| IR left / center / right | A3 / A4 / A5 |

## Goals

1. Same functions: follow line, turn at curves, stop at a marker.
2. At least 2.5x faster. Lap time measured on the same track, result recorded in the Build Log.
3. Learns in real time: live calibration, color/width detection, line-loss recovery with last-seen side, online PID tuning with best gains saved to EEPROM, handles new curves, gaps, sharp turns without reprogramming.

## Software plan

- Clean Arduino C++, one function per task.
- Analog reads, PID controller, PWM. No delay() calls.
- Serial debug at 115200 baud.
- Modes: calibration, run, tuning (selected by a button or Serial command).

## Workflow

All work is committed to `main-dev`. Each finished step is merged to `main` with a pull request.

## Build Log

| Date | Step | Result |
|------|------|--------|
| 2026-12-01 | Hardware review from written spec. Prices and Cambodia shipping checked. Upgrade plan written. | Plan complete. Parts to be ordered. |
| 2026-12-01 | Repo initialized. Working branch `main-dev` created. Full README committed. | Repo ready for firmware. |
