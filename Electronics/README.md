# Electronics

The three custom boards of the STM: schematics, PCB layouts (Altium), parts lists and the Gerber files the boards
were made from. The Altium files are a reference, not a complete Altium project.

## Contents

| Path | What it is |
|---|---|
| `mainboard/` | Power supply (±15 V, ±5 V from a 6S battery), DAC (X, Y, Z, bias), ADC (LTC2440) and the digital isolators to the Teensy. Sits outside the isolation in a metal box. |
| `headconnect/` | Sums X, Y and Z into the four piezo electrode voltages and low-pass filters the bias. Sits inside the isolation, close to the tunneling gap. |
| `preamp/` | Transimpedance amplifier (20 MΩ) for the tunneling current and the differential driver for the twinax cable. Sits inside the isolation, close to the tunneling gap. |
| `slow_start/` | Slow-start circuit in the battery input (`slow_start.svg`), built on a separate perfboard. |
| `microcontroller_and_stepper_driver/` | Teensy 4.0 and TMC2208 stepper driver on a perfboard, connected to the Mainboard through two 6-pin JST SH cables (P4, P5). The motor runs from a separate 12 V supply. |

Each board folder holds:

| File | What it is |
|---|---|
| `*.SchDoc` | Schematic sheets (Altium) |
| `*.PcbDoc` | PCB layout (Altium) |
| `bom.csv` | Parts list: designators, quantity, manufacturer and part number, DigiKey part number |
| `gerbers/` | Manufacturing files |

Gerber layers:

| Extension | Layer |
|---|---|
| `GTL`, `GBL` | Top and bottom copper |
| `G1`, `G2` | Inner copper layers (4-layer boards: Mainboard, Headconnect) |
| `GTS`, `GBS` | Top and bottom solder mask |
| `GTO` | Top silkscreen |
| `GPT`, `GPB` | Top and bottom paste (stencil) |
| `GM` | Board outline |
| `-Plated.TXT`, `-NonPlated.TXT` | Drill files, plated and non-plated holes |

## Setup

1. Zip the `gerbers/` folder of a board and upload it to a PCB maker. The boards were made by JLCPCB from exactly
   these files. The PreAmp is a 2-layer board, Mainboard and Headconnect have 4 layers.
2. Order the parts from `bom.csv`.
3. Solder the boards by hand, using the `.PcbDoc` (or the silkscreen) for placement.

`slow_start/` and `microcontroller_and_stepper_driver/` are simple perfboard circuits; they have a schematic only (SVG).

## As built

The instrument we built differs from these design files in a few places, most importantly:

- **Slow start added.** A small circuit on a separate perfboard sits in series with the battery input: an
  N-channel MOSFET in the negative lead that lets the current rise slowly (`slow_start/`). The MOSFET
  is an IRF520PBF. Without it the 500 mA fast fuse on the Mainboard blew on plugging in the battery, because the input capacitors charged
  through nothing but the internal resistance of the battery.
- **TVS diode at the Mainboard battery input not fitted.**
- **PreAmp:** a 10 pF capacitor in parallel with the 20 MΩ feedback resistor of the transimpedance amplifier.

## Recommendations

- The TPS7A39 regulators come in a small QFN-type package that is very hard to solder by hand. Consider a regulator
  in a leaded package if you redesign the boards.
- The layouts are tight in general. A larger board would make hand assembly and rework much easier.
