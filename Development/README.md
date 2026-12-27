# Development

How the instrument was designed and tested: calculations, test sketches, and the characterisation of the electronics
and the coarse approach. Not needed to build or run the STM; useful to understand the design choices or to check
your own boards.

## Contents

| Path | What it is |
|---|---|
| `theoretical_calculations/tunneling_current/` | Tunneling current: Simmons formulas (`simmons_formula.py`) and a full WKB model (`full_model.py`). |
| `theoretical_calculations/piezo_actuator/` | Deflection of the unimorph piezo disc (`bending_and_displacement_model.py`). |
| `theoretical_calculations/control_loop/` | Plots of the control model in `Software/stm/model.py` (`loop_model.py`). |
| `firmware/electrical/` | Bring-up sketches: `power_enable_test`, `DAC_test`, `ADC_test_simple`, `ADC_test_full`, and `ADC_DAC` (ADC and DAC together). |
| `firmware/stepper/` | Stepper sketches: `stepper_movement` (open-loop coarse approach), `stepper_with_encoder` (encoder readout and live angle plot), `stepper_with_optical_lever` (laser and mirror readout). |
| `characterisation/electrical/` | Noise and crosstalk of the electronics: guided measurement (`scripts/`), report with figures (`report/`). |
| `characterisation/stepper/` | Step size, heat and backlash of the coarse approach: measurement and analysis (`scripts/`), report with figures (`report/`). |

## Setup

Python packages from `requirements.txt` in the repository root. Sketches as in `Firmware/README.md`.

## Usage

Run the scripts from the repository root, for example:

```
python Development/theoretical_calculations/tunneling_current/simmons_formula.py
python Development/theoretical_calculations/piezo_actuator/bending_and_displacement_model.py
python Development/characterisation/electrical/scripts/noise_xtalk_host.py --port SIM run --quick --noplot
```

The last line is a dry run of the electronics test against a simulated Teensy; with the real board use `--port COM5`.
The raw recordings behind the two reports are not included.
