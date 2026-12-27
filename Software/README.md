# Software

PC software for the STM: control window, live plots, automatic tests, scan files and Gwyddion export. Includes a
simulated Teensy, so it runs without hardware.

## Contents

| Path | What it is |
|---|---|
| `stm/` | The application (Python package). |
| `tests/` | Tests against the simulator, no hardware needed. |
| `data/` | Created on first run: scans, test results and `settings.json`, one folder per day. |

## Setup

Python 3.10 or newer. From the repository root:

```
pip install -r requirements.txt
```

## Usage

Run from the `Software` folder:

```
python -m stm                              # control window, connect from the window
python -m stm --port COM5                  # connect on start (Linux: /dev/ttyACM0)
python -m stm --port SIM --speedup 10      # simulated Teensy, 10x faster than real time
```

`python -m stm --help` lists all options. The commands and parameters are explained in
`Firmware/commands_and_parameters.md`; the control window's command line also takes `help`.

Every scan is saved without a click in `data/<date>/scan_NNNN/`: raw arrays, `pixels.csv`, the settings, figures,
and `.gsf` files for Gwyddion. Every plot window has an Export button that saves its data the same way.

Tests:

```
python Software/tests/run_all.py           # all tests (about 1 min, opens Tk windows)
python Software/tests/run_all.py sim       # only files whose name contains "sim"
```

## Code layout

| File | Content |
|---|---|
| `main.py` | Entry point and command-line options |
| `gui.py` | Control window (Tkinter) |
| `plots.py` | Plot windows (matplotlib in Tk) |
| `widgets.py` | Small Tk helpers |
| `link.py` | Serial link: reader thread, commands with reply matching |
| `state.py` | Shared, thread-safe instrument state |
| `protocol.py` | Serial protocol: line formats, parameters, limits (mirrors `Firmware/stm_controller/params.h`) |
| `analysis.py` | Fits and image processing (no GUI, no serial) |
| `model.py` | Physics and control model: loop margins, approach overshoot, coverage, resolution |
| `calib.py` | Tests run from the PC: setpoint-step calibration, approach speed test, loop tuning |
| `export.py` | Scan files and Gwyddion export |
| `alarm.py` | Alarm at the end of a long approach |
| `sim.py` | Simulated Teensy (`--port SIM`) |
