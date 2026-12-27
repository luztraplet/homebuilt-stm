"""
Entry point of the STM control software.

    python -m stm                              control window, connect from the window
    python -m stm --port COM5                  connect on start
    python -m stm --port SIM --speedup 10      simulated Teensy, 10x faster than real time
    python -m stm --port SIM --gap 900 --kz 28 --drift 0.05    simulator start gap, Z constant and drift (CLI only)
    python -m stm --port SIM --mode general,scan    start with the general and scan plots (piezo, current, scan ...)

Run from the Software folder (or put it on PYTHONPATH).
"""

import argparse

from .gui import App
from .plots import MODES, PLOT_ALIASES, PLOTS


def main(argv=None):
    ap = argparse.ArgumentParser(description="STM control software",
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("--port", default="", help="serial port, e.g. COM5 or /dev/ttyACM0, or SIM")
    ap.add_argument("--speedup", type=float, default=1.0, help="SIM only: run faster than real time")
    ap.add_argument("--gap", type=float, default=600.0, help="SIM only: starting gap in nm")
    ap.add_argument("--kz", type=float, default=None, help="SIM only: Z piezo constant in nm/V (default: the simulator's 28)")
    ap.add_argument("--drift", type=float, default=0.0, help="SIM only: thermal drift of the gap in nm/s (+ = away)")
    ap.add_argument("--plots", default="", help="comma list of plot windows to open: " + ", ".join(PLOTS))
    ap.add_argument("--mode", default="", help="plot modes to start with, comma separated: " + ", ".join(MODES))
    ap.add_argument("--data", default=None, help="data folder (default Software/data)")
    args = ap.parse_args(argv)
    plots = [p.strip() for p in args.plots.split(",") if p.strip()]
    plots = [PLOT_ALIASES.get(p, p) for p in plots]
    bad = [m for m in args.mode.split(",") if m and m not in MODES]
    if bad:
        ap.error(f"unknown mode {bad}; choose from {list(MODES)}")
    unknown = [p for p in plots if p not in PLOTS]
    if unknown:
        ap.error(f"unknown plots {unknown}; choose from {list(PLOTS)}")
    App(port=args.port, speedup=args.speedup, gap_nm=args.gap, data_root=args.data,
        open_plots=plots, connect=bool(args.port), mode=args.mode or None, sim_kz=args.kz, sim_drift=args.drift).run()


if __name__ == "__main__":
    main()
