#!/usr/bin/env python3
"""
Live angle plot for the TMC2208 + AS5047U bench setup, with
stepper_movement_angle_stream.ino on the Teensy. Plots the "D <micros> <counts>" stream in a
rolling window and marks the ENERGIZE / MOVE_START / MOVE_END / RELEASE events.

    pip install pyserial matplotlib numpy
    python angle_streaming.py --port COM5 --window 5 --units ustep

Text typed in the terminal goes to the Teensy, except these local commands:
    /f          freeze the plot (toolbar pan and zoom work while frozen), /f again for live
    /z          zero the plot (also sends Z to the Teensy)
    /w 3        window of 3 seconds
    /p          pause or resume autoscaling
    /s          save the visible window to a CSV
    /q          quit
"""

import argparse
import csv
import sys
import threading
import time
from collections import deque

import numpy as np
import serial
import matplotlib
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

# 16384 counts/rev, 400 full steps x 256 microsteps = 102400 microsteps/rev
UNITS = {
    "counts": (1.0, "encoder counts"),
    "ustep": (6.25, "microsteps"),
    "deg": (360.0 / 16384.0, "degrees"),
    "nm": (2.4414, "nm at the tip"),
    "fullstep": (1.0 / 40.96, "full steps"),
}

EVENT_STYLE = {
    "ENERGIZE": ("tab:green", "-"),
    "ENERGIZED": ("tab:green", ":"),
    "MOVE_START": ("tab:blue", "-"),
    "MOVE_END": ("tab:blue", "--"),
    "RELEASE": ("tab:red", "-"),
    "RELEASED": ("tab:red", ":"),
}


class Reader(threading.Thread):
    """Pulls lines off the serial port and files them by type."""

    def __init__(self, port, baud, maxlen):
        super().__init__(daemon=True)
        self.ser = serial.Serial(port, baud, timeout=0.2)
        self.t = deque(maxlen=maxlen)
        self.y = deque(maxlen=maxlen)
        self.events = deque(maxlen=200)
        self.lock = threading.Lock()
        self.running = True
        self.t0 = None
        self.nsamples = 0

    def run(self):
        while self.running:
            try:
                raw = self.ser.readline()
            except serial.SerialException as exc:
                print(f"serial error: {exc}", file=sys.stderr)
                self.running = False
                return
            if not raw:
                continue
            try:
                line = raw.decode("ascii", "ignore").strip()
            except Exception:
                continue
            if not line:
                continue

            if line[0] == "D":
                parts = line.split()
                if len(parts) != 3:
                    continue
                try:
                    tus = int(parts[1])
                    val = int(parts[2])
                except ValueError:
                    continue
                # Teensy micros() wraps every ~71 minutes; anchor on the first
                # sample and let numpy handle the arithmetic in float seconds.
                if self.t0 is None:
                    self.t0 = tus
                dt = (tus - self.t0) % (1 << 32) / 1e6
                with self.lock:
                    self.t.append(dt)
                    self.y.append(val)
                    self.nsamples += 1
            elif line[0] == "E":
                name = line[2:].strip()
                with self.lock:
                    now = self.t[-1] if self.t else 0.0
                    self.events.append((now, name))
                print(f"  [{name}]")
            else:
                print(line)

    def send(self, text):
        self.ser.write((text + "\n").encode("ascii"))

    def snapshot(self):
        with self.lock:
            return np.fromiter(self.t, float), np.fromiter(self.y, float), list(self.events)

    def close(self):
        self.running = False
        time.sleep(0.25)
        try:
            self.ser.close()
        except Exception:
            pass


def minmax_decimate(t, y, buckets):
    """Downsample for drawing while preserving every transient's extent."""
    n = len(t)
    if n <= buckets * 2:
        return t, y
    edges = np.linspace(0, n, buckets + 1).astype(int)
    ts = np.empty(buckets * 2)
    ys = np.empty(buckets * 2)
    k = 0
    for i in range(buckets):
        a, b = edges[i], edges[i + 1]
        if b <= a:
            continue
        seg = y[a:b]
        lo = int(seg.argmin())
        hi = int(seg.argmax())
        first, second = (lo, hi) if lo < hi else (hi, lo)
        ts[k] = t[a + first]; ys[k] = seg[first]; k += 1
        ts[k] = t[a + second]; ys[k] = seg[second]; k += 1
    return ts[:k], ys[:k]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True, help="e.g. /dev/ttyACM0 or COM5")
    ap.add_argument("--baud", type=int, default=115200, help="ignored by USB CDC")
    ap.add_argument("--window", type=float, default=4.0, help="seconds shown")
    ap.add_argument("--rate", type=int, default=2000, help="sample rate to request")
    ap.add_argument("--units", choices=list(UNITS), default="ustep")
    ap.add_argument("--fps", type=float, default=30.0)
    ap.add_argument("--buckets", type=int, default=1200, help="drawing resolution")
    args = ap.parse_args()

    scale, ylabel = UNITS[args.units]

    rdr = Reader(args.port, args.baud, maxlen=int(args.rate * 30))
    rdr.start()
    time.sleep(2.0)                      # let the Teensy finish booting
    rdr.send(f"f {args.rate}")
    rdr.send("V 1")

    state = {
        "window": args.window,
        "autoscale": True,
        "offset": 0.0,
        "frozen": False,
        "frozen_drawn": False,
        "freeze_at": 0.0,
        "view_tmin": 0.0,
        "view_tmax": 0.0,
    }

    fig, ax = plt.subplots(figsize=(11, 5))
    (line,) = ax.plot([], [], lw=1.0, color="tab:blue")
    ax.set_xlabel("time (s)")
    ax.set_ylabel(ylabel)
    ax.grid(alpha=0.3)
    readout = ax.text(0.01, 0.98, "", transform=ax.transAxes,
                      va="top", ha="left", family="monospace", fontsize=9)
    marks = []

    def draw_marks(events, tmin, tmax):
        nonlocal marks
        for artist in marks:
            artist.remove()
        marks = []
        for et, name in events:
            if et < tmin or et > tmax:
                continue
            colour, style = EVENT_STYLE.get(name, ("grey", "-"))
            marks.append(ax.axvline(et, color=colour, ls=style, lw=1.0, alpha=0.7))

    def fit_y(values):
        lo, hi = float(values.min()), float(values.max())
        span = hi - lo
        floor = 6.25 * scale              # never zoom tighter than one count
        if span < floor:
            mid = 0.5 * (lo + hi)
            lo, hi = mid - floor / 2, mid + floor / 2
            span = floor
        ax.set_ylim(lo - 0.12 * span, hi + 0.12 * span)

    def draw_frozen():
        """One-shot render of the whole buffer, then hands the axes over."""
        t, y, events = rdr.snapshot()
        if len(t) < 2:
            return
        tmax = state["freeze_at"]
        tmin = tmax - state["window"]
        yv = (y - state["offset"]) * scale
        line.set_data(t, yv)              # undecimated, so zooming stays honest
        ax.set_xlim(tmin, tmax + 0.02 * state["window"])
        sel = (t >= tmin) & (t <= tmax)
        if sel.any():
            fit_y(yv[sel])
            state["view_tmin"], state["view_tmax"] = tmin, tmax
        draw_marks(events, t[0], t[-1])
        readout.set_text(
            f"FROZEN at {tmax:8.3f} s\n"
            f"buffer {t[0]:7.1f} to {t[-1]:7.1f} s\n"
            f"/f resumes, toolbar pans and zooms"
        )

    def update(_frame):
        if state["frozen"]:
            if not state["frozen_drawn"]:
                draw_frozen()
                state["frozen_drawn"] = True
            return

        t, y, events = rdr.snapshot()
        if len(t) < 2:
            return
        tmax = t[-1]
        tmin = tmax - state["window"]
        sel = t >= tmin
        tv, yv = t[sel], (y[sel] - state["offset"]) * scale
        if len(tv) < 2:
            return
        state["view_tmin"], state["view_tmax"] = tmin, tmax

        td, yd = minmax_decimate(tv, yv, args.buckets)
        line.set_data(td, yd)
        ax.set_xlim(tmin, tmax + 0.02 * state["window"])

        if state["autoscale"]:
            fit_y(yv)

        draw_marks(events, tmin, tmax)

        ptp = float(yv.max() - yv.min())
        readout.set_text(
            f"now  {yv[-1]:9.2f} {args.units}\n"
            f"p-p  {ptp:9.2f} {args.units}\n"
            f"rate {rdr.nsamples / max(tmax, 1e-6):7.0f} Hz"
        )

    anim = FuncAnimation(fig, update, interval=1000.0 / args.fps,
                         cache_frame_data=False)
    fig.canvas.manager.set_window_title("rotor angle")

    def console():
        while rdr.running:
            try:
                cmd = input()
            except (EOFError, KeyboardInterrupt):
                break
            if not cmd:
                continue
            if cmd.startswith("/"):
                parts = cmd[1:].split()
                key = parts[0] if parts else ""
                if key == "q":
                    rdr.running = False
                    plt.close("all")
                    break
                if key == "f":
                    if state["frozen"]:
                        state["frozen"] = False
                        state["frozen_drawn"] = False
                        print("  live")
                    else:
                        t, _, _ = rdr.snapshot()
                        if len(t) < 2:
                            print("  no data yet")
                        else:
                            state["freeze_at"] = float(t[-1])
                            state["frozen"] = True
                            state["frozen_drawn"] = False
                            print(f"  frozen at {state['freeze_at']:.3f} s"
                                  "  (pan and zoom with the toolbar, /f to resume)")
                elif key == "z":
                    t, y, _ = rdr.snapshot()
                    if len(y):
                        state["offset"] = float(y[-1])
                    rdr.send("Z")
                    state["frozen_drawn"] = False
                elif key == "w" and len(parts) > 1:
                    state["window"] = max(0.2, float(parts[1]))
                    state["frozen_drawn"] = False      # redraw the frozen view
                elif key == "p":
                    state["autoscale"] = not state["autoscale"]
                    print(f"  autoscale {'on' if state['autoscale'] else 'off'}")
                elif key == "s":
                    t, y, _ = rdr.snapshot()
                    if state["frozen"]:
                        lo, hi = ax.get_xlim()         # exactly what you see
                    else:
                        lo, hi = state["view_tmin"], state["view_tmax"]
                    sel = (t >= lo) & (t <= hi)
                    name = time.strftime("angle_%Y%m%d_%H%M%S.csv")
                    with open(name, "w", newline="") as fh:
                        w = csv.writer(fh)
                        w.writerow(["t_s", "counts", args.units])
                        for a, b in zip(t[sel], y[sel]):
                            w.writerow([f"{a:.6f}", int(b), f"{b * scale:.4f}"])
                    print(f"  wrote {name}, {int(sel.sum())} samples")
                else:
                    print("  /f /z /w <s> /p /s /q")
            else:
                rdr.send(cmd)

    threading.Thread(target=console, daemon=True).start()

    try:
        plt.show()
    finally:
        rdr.send("V 0")
        rdr.close()


if __name__ == "__main__":
    main()