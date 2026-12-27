# Firmware

Firmware for the Teensy 4.0 that runs the STM: Z feedback loop, coarse approach, decay and I-V tests, raster scan.

## Contents

| Path | What it is |
|---|---|
| `stm_controller/` | The controller sketch. Open `stm_controller.ino`; the `.h` files next to it belong to the same sketch. |
| `commands_and_parameters.md` | Every command and parameter of the controller. |

## Setup

1. Install the Arduino IDE 2 with the Teensyduino board package.
2. Install the **TMCStepper** library (by teemuatlut, tested with 0.7.3) from the Library Manager.
3. Open `stm_controller/stm_controller.ino`, select *Teensy 4.0* and *USB Type: Serial*, and upload.

With `arduino-cli`:

```
arduino-cli compile --fqbn teensy:avr:teensy40 Firmware/stm_controller
arduino-cli upload  --fqbn teensy:avr:teensy40 -p <port> Firmware/stm_controller
```

## Usage

USB serial, 115200 baud, newline line ending. The PC software in `Software/` is the normal way to drive it and checks
the protocol version on connect. The commands also work from the Arduino serial monitor (`h` lists them). Settings
are not stored on the Teensy: a reset restores the defaults in `stm_controller/params.h`.

## Code layout

`stm_controller.ino` includes every header once (single translation unit).

| File | Content |
|---|---|
| `config.h` | Pins, constants, voltage limits, system state |
| `params.h` | Parameter table (name, default, min, max), mirrored in `Software/stm/protocol.py` |
| `output.h` | Time base and the protocol line writers |
| `hw_adc.h` | LTC2440 read on every BUSY edge |
| `hw_dac.h` | DAC8814 writes |
| `safety.h` | DAC range and summer headroom checks |
| `motion.h` | 20 kHz control interrupt: slew, Z feedback, ramps, raster, DAC output |
| `stepper.h` | TMC2208 coarse stepper as a non-blocking state machine |
| `sequences.h` | Approach, decay, unload, step tests, scan supervision, telemetry |
| `commands.h` | Serial command parser |

## Pins (Teensy 4.0)

| Pin | Use |
|---|---|
| 1 | SPI1 MISO (DAC8814, not used: the DAC is only written) |
| 7 | Power enable for the analog boards (optoisolator) |
| 8 | DAC8814 /CS (SPI1) |
| 9 | LTC2440 BUSY |
| 10 | LTC2440 /CS (SPI) |
| 11 | SPI MOSI to LTC2440 SDI (OSR bits) |
| 12 | SPI MISO from LTC2440 SDO |
| 13 | SPI SCK to LTC2440 |
| 26 | SPI1 MOSI to DAC8814 (pad on the underside) |
| 27 | SPI1 SCK to DAC8814 (pad on the underside) |
| 14, 15 | TMC2208 UART (Serial3; TX through 1 kΩ) |
| 16, 17, 18 | TMC2208 DIR, STEP, EN (EN high = motor off) |
