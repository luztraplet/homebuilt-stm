#!/usr/bin/env python3
"""
Characterisation run for the Z coarse approach. Drives
Development/firmware/stepper/stepper_movement/stepper_movement.ino, runs unattended and writes
everything to CSV.

    pip install pyserial
    python movement_host.py --port COM5 --out ../data

Every measurement runs forward, after a 10-unit backlash take-up and followed by a rewind (both
discarded), so the screw travel stays bounded.

Programme:
  1. Encoder noise floor and averaging study, released and energized.
  2. X 200 in QUAD and in DOUBLE.
  3. Current sweep in DOUBLE, 50 mA steps, with a raw trace at each point.
  4. Move-time sweep in DOUBLE, with a raw trace at each point.
  5. Q 20 (coil on/off jumps) in both modes.
  6. Y 20 (backlash) in both modes.

Outputs, under --out:
    averaging.csv    sd of the block mean versus block length
    noise.csv        single-sample noise summary
    steps.csv        every step advance, all conditions
    summary.csv      one row per condition, including energy per step
    transitions.csv  Q results
    backlash.csv     Y results
    traces/          raw 2 kHz traces
    transcript.txt   everything the firmware printed
"""

import argparse
import csv
import math
import os
import re
import statistics
import time

import serial

# --------------------------------------------------------------- programme
NOMINAL_mA = 350
CURRENTS   = [50, 75, 100, 150, 200, 250, 300, 350, 450]
MOVE_TIMES = [15, 25, 40, 60, 100, 160]          # ms per full step

# Settings applied to every condition. Current is applied separately, after
# the backlash take-up, so the take-up always runs at nominal.
NOMINAL = ["t 60", "W 20", "h 20", "d 20", "n 20", "m 1", "N 1"]

# --------------------------------------------------------------- constants
USTEP_PER_COUNT = 6.25
NM_PER_USTEP    = 0.390625
NM_PER_COUNT    = USTEP_PER_COUNT * NM_PER_USTEP
PHASE_R         = 17.0          # ohm per phase, for the energy estimate

STEP_ROW  = re.compile(r"^#\s+(\d+)\s+(\d+)\s+(-?[\d.]+)\s+(-?[\d.]+)\s+(-?[\d.]+)\s*$")
TRANS_ROW = re.compile(r"^#\s+(\d+)\s+(\d+)\s+(-?[\d.]+)\s+(-?[\d.]+)\s+(-?[\d.]+)\s+(-?[\d.]+)\s*$")
X_DONE = re.compile(r"worst case uses")
Q_DONE = re.compile(r"on-jump and off-jump")
Y_DONE = re.compile(r"closure")
POS_LINE = re.compile(r"^# MSCNT ")


class Link:
    def __init__(self, port, baud, transcript):
        self.ser = serial.Serial(port, baud, timeout=0.5)
        self.log = open(transcript, "a", encoding="utf-8")
        time.sleep(2.0)
        self.flush_input(1.0)

    def readline(self):
        raw = self.ser.readline()
        if not raw:
            return None
        s = raw.decode("ascii", "ignore").rstrip()
        if s and not s.startswith("D "):        # samples would swamp the log
            self.log.write(s + "\n")
        return s

    def flush_input(self, seconds=0.4):
        t0 = time.time()
        while time.time() - t0 < seconds:
            if self.readline() is None:
                break
        self.log.flush()

    def send(self, cmd, settle=0.25):
        self.log.write(f">>> {cmd}\n")
        self.ser.write((cmd + "\n").encode("ascii"))
        self.ser.flush()
        time.sleep(settle)
        out = []
        while True:
            line = self.readline()
            if line is None:
                break
            out.append(line)
        self.log.flush()
        return out

    def start(self, cmd):
        """Send without waiting; the caller consumes the output."""
        self.log.write(f">>> {cmd}\n")
        self.ser.write((cmd + "\n").encode("ascii"))
        self.ser.flush()

    def collect_stream(self, seconds, trigger=None, trigger_delay=0.2):
        """Turn streaming on, gather samples, turn it off.

        Never routed through send(): with streaming on, send()'s drain loop
        would never see an idle port and would hang. Reads in bulk because
        2 kHz of line-by-line readline() does not keep up in testing.
        """
        self.log.write(">>> V 1\n")
        self.ser.write(b"V 1\n")
        self.ser.flush()

        vals, events, buf = [], [], b""
        fired = trigger is None
        t0 = time.time()
        while time.time() - t0 < seconds:
            if not fired and time.time() - t0 >= trigger_delay:
                self.log.write(f">>> {trigger}\n")
                self.ser.write((trigger + "\n").encode("ascii"))
                self.ser.flush()
                fired = True
            n = self.ser.in_waiting
            chunk = self.ser.read(n if n else 1)
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                s = raw.decode("ascii", "ignore").strip()
                if not s:
                    continue
                if s[0] == "D":
                    p = s.split()
                    if len(p) == 3:
                        try:
                            vals.append((int(p[1]), int(p[2])))
                        except ValueError:
                            pass
                elif s[0] == "E":
                    events.append((len(vals), s[2:].strip()))
                    self.log.write(s + "\n")
                else:
                    self.log.write(s + "\n")

        self.log.write(">>> V 0\n")
        self.ser.write(b"V 0\n")
        self.ser.flush()
        time.sleep(0.4)
        self.flush_input(0.8)
        self.log.flush()
        return vals, events

    def close(self):
        try:
            self.send("V 0")
            self.send("w 0")
            self.ser.close()
        finally:
            self.log.close()


# ------------------------------------------------------------------ helpers
def read_settings(link):
    lines = link.send("s", settle=1.2)
    d = {"mode": "", "unit_ustep": 0, "current_mA": 0, "move_ms": 0,
         "prewait_ms": 0, "hold_ms": 0, "settle_ms": 0, "ramp_ms": 0,
         "soft": "", "nPerMove": 0, "avgN": 0}
    for ln in lines:
        if "mode QUAD" in ln:
            d["mode"], d["unit_ustep"] = "QUAD", 1024
        if "mode DOUBLE" in ln:
            d["mode"], d["unit_ustep"] = "DOUBLE", 512
        for key, pat in (("current_mA", r"current (\d+) mA"),
                         ("move_ms",    r"move (\d+)/fullstep"),
                         ("prewait_ms", r"pre-wait (\d+)"),
                         ("hold_ms",    r"hold (\d+)"),
                         ("settle_ms",  r"settle (\d+)"),
                         ("ramp_ms",    r"ramp (\d+)"),
                         ("avgN",       r"avg (\d+)"),
                         ("nPerMove",   r"# (\d+) unit\(s\) per move")):
            m = re.search(pat, ln)
            if m:
                d[key] = int(m.group(1))
        if ln.rstrip().endswith("soft"):
            d["soft"] = 1
        elif ln.rstrip().endswith("hard"):
            d["soft"] = 0
    return d


def energy_per_step_J(s):
    """2 I^2 R over the energized window. The ramps count about a third,
    since dissipation goes as the square of a linearly ramped current."""
    i = s["current_mA"] / 1000.0
    p = 2.0 * i * i * PHASE_R
    flat = (s["prewait_ms"] + s["move_ms"] * (s["unit_ustep"] / 256.0)
            + s["hold_ms"]) / 1000.0
    ramp = (2.0 * s["ramp_ms"] / 1000.0) / 3.0 if s["soft"] else 0.0
    return p * (flat + ramp)


def apply(link, cmds):
    for c in cmds:
        link.send(c)


def consume(link, done_re, row_re, nrows_expected=None, timeout=3600):
    rows, t0, last = [], time.time(), time.time()
    while time.time() - t0 < timeout:
        line = link.readline()
        if line is None:
            if time.time() - last > 180:
                print("    stalled, giving up on this run")
                break
            continue
        last = time.time()
        m = row_re.match(line) if row_re else None
        if m:
            rows.append([float(x) for x in m.groups()])
            if nrows_expected and len(rows) % 25 == 0:
                print(f"    {len(rows)}/{nrows_expected}", end="\r", flush=True)
            continue
        if "WARNING" in line or "GSTAT" in line:
            print("    " + line)
        if done_re.search(line):
            break
    link.flush_input(0.3)
    return rows


def backlash_takeup(link, units=10):
    """Forward steps at nominal current, discarded. Returns the measured
    advance in microsteps so the rewind can undo it."""
    print(f"    backlash take-up, {units} steps forward")
    link.send(f"c {NOMINAL_mA}")
    link.send("N 1")
    link.start(f"X {units}")
    rows = consume(link, X_DONE, STEP_ROW, timeout=900)
    return sum(r[2] for r in rows)


def rewind(link, ustep_total, unit_ustep):
    """One continuous reverse move undoing everything just advanced.

    Uses the measured advance rather than the commanded one, so a condition
    that stalled is not over-rewound. Runs at nominal current and a short
    move time so it cannot itself stall and does not take all afternoon.
    """
    units = int(round(ustep_total / max(1, unit_ustep)))
    if units <= 0:
        print("    nothing to rewind")
        return
    print(f"    rewinding {units} units")
    link.send(f"c {NOMINAL_mA}")
    link.send("t 20")
    link.send(f"N {units}")
    link.start("-")
    t0 = time.time()
    while time.time() - t0 < 900:
        line = link.readline()
        if line is None:
            continue
        if POS_LINE.match(line):
            break
    link.send("N 1")
    link.send("t 60")
    link.flush_input(0.3)


# ----------------------------------------------------------------- phase 1
def noise_and_averaging(link, seconds, energized_seconds, cooldown, outdir):
    """How quiet is the sensor, and how long must we average?

    Collects a long stationary record, then computes the standard deviation
    of the mean of consecutive blocks of N samples. For white noise that
    falls as 1/sqrt(N); where it stops falling is where drift takes over,
    and that sets the longest useful averaging length.

    The energized record is deliberately shorter: holding 350 mA dissipates
    about 4 W in the motor, and a long hold would heat the screw and mount
    enough to contaminate everything measured afterwards.
    """
    blocks = [1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, 2000]
    avg_rows, noise_rows = [], []

    for state, label, dur in ((0, "released", seconds),
                              (1, "energized", energized_seconds)):
        print(f"\n=== noise floor, {label}, {dur:.0f} s ===")
        link.send(f"w {state}")
        time.sleep(1.5)
        samples, _ = link.collect_stream(dur)
        vals = [v for _, v in samples]
        if len(vals) < 100:
            print("  not enough samples")
            continue

        rate = len(vals) / dur
        sd1 = statistics.stdev(vals)
        tenth = max(1, len(vals) // 10)
        drift = statistics.fmean(vals[-tenth:]) - statistics.fmean(vals[:tenth])
        print(f"  {len(vals)} samples at {rate:.0f} Hz")
        print(f"  single sample sd {sd1:.3f} counts = {sd1*USTEP_PER_COUNT:.2f} ustep "
              f"= {sd1*NM_PER_COUNT:.2f} nm")
        print(f"  drift across the record {drift*USTEP_PER_COUNT:.1f} ustep")
        noise_rows.append([label, len(vals), f"{rate:.1f}", f"{sd1:.4f}",
                           f"{sd1*USTEP_PER_COUNT:.3f}", f"{sd1*NM_PER_COUNT:.3f}",
                           max(vals) - min(vals), f"{drift*USTEP_PER_COUNT:.2f}"])

        print("      N   sd(mean) ustep      nm     white-noise ideal")
        for nb in blocks:
            if len(vals) < nb * 8:
                break
            means = [statistics.fmean(vals[i:i+nb])
                     for i in range(0, len(vals) - nb + 1, nb)]
            sdn = statistics.stdev(means)
            ideal = sd1 / math.sqrt(nb)
            avg_rows.append([label, nb, f"{sdn:.5f}",
                             f"{sdn*USTEP_PER_COUNT:.4f}", f"{sdn*NM_PER_COUNT:.4f}",
                             f"{ideal*USTEP_PER_COUNT:.4f}", f"{nb/rate*1000:.1f}"])
            print(f"  {nb:5d}   {sdn*USTEP_PER_COUNT:11.3f}  {sdn*NM_PER_COUNT:8.3f}"
                  f"   {ideal*USTEP_PER_COUNT:11.3f}")
    link.send("w 0")
    if cooldown > 0:
        print(f"\n  cooling down {cooldown:.0f} s before the step measurements")
        t0 = time.time()
        while time.time() - t0 < cooldown:
            link.flush_input(1.0)

    with open(os.path.join(outdir, "noise.csv"), "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["state", "n_samples", "rate_Hz", "sd_counts", "sd_ustep",
                    "sd_nm", "ptp_counts", "drift_ustep"])
        w.writerows(noise_rows)
    with open(os.path.join(outdir, "averaging.csv"), "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["state", "block_N", "sd_mean_counts", "sd_mean_ustep",
                    "sd_mean_nm", "white_noise_prediction_ustep", "block_ms"])
        w.writerows(avg_rows)


# ------------------------------------------------------------------ traces
def capture_trace(link, seconds, path):
    """One forward move with the raw stream running, saved and analysed.

    The stream is started first and the move triggered a moment later, so
    the trace carries a baseline before the motor is touched.
    """
    rows, events = link.collect_stream(seconds, trigger="+")

    with open(path, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["micros", "counts"])
        w.writerows(rows)
        w.writerow([])
        w.writerow(["sample_index", "event"])
        w.writerows(events)

    end_idx = None
    for idx, name in events:
        if name == "MOVE_END":
            end_idx = idx
    res_pp = settle_ms = float("nan")
    advance = 0.0
    if rows:
        advance = abs(rows[-1][1] - rows[0][1]) * USTEP_PER_COUNT
    if end_idx is not None and len(rows) > end_idx + 20:
        tail = [v for _, v in rows[end_idx:]]
        final = statistics.fmean(tail[-20:])
        res_pp = (max(tail) - min(tail)) * USTEP_PER_COUNT
        band = 2.0                                   # counts, about 5 nm
        t_end = rows[end_idx][0]
        settle_ms = 0.0
        for (t, v) in rows[end_idx:]:
            if abs(v - final) > band:
                settle_ms = (t - t_end) / 1000.0
    return res_pp, settle_ms, advance


# ---------------------------------------------------------------- runners
def run_x(link, label, setup, current_mA, n, sw, mw, outdir, traces=0):
    print(f"\n=== {label}  n={n}  {current_mA} mA ===")
    link.send("V 0")
    apply(link, setup)

    spent = backlash_takeup(link)

    link.send(f"c {current_mA}")
    s = read_settings(link)

    link.start(f"X {n}")
    rows = consume(link, X_DONE, STEP_ROW, nrows_expected=n)
    print(f"    captured {len(rows)} steps")
    spent += sum(r[2] for r in rows)

    base = [label, s["mode"], s["unit_ustep"], s["current_mA"], s["move_ms"],
            s["prewait_ms"], s["hold_ms"], s["ramp_ms"], s["soft"],
            s["nPerMove"], s["avgN"]]
    for r in rows:
        sw.writerow(base + [int(r[0]), int(r[1]), r[2], r[3], r[4]])

    res_pp = settle = float("nan")
    for k in range(traces):
        p = os.path.join(outdir, "traces", f"{label}_{k}.csv")
        rp, st, adv = capture_trace(link, 1.6, p)
        spent += adv
        if k == 0:
            res_pp, settle = rp, st
        print(f"    trace {k}: residual {rp:.1f} ustep, settle {st:.0f} ms")

    adv = [r[2] for r in rows]
    if len(adv) >= 2:
        mean, sd = statistics.fmean(adv), statistics.stdev(adv)
        mn, mx = min(adv), max(adv)
    else:
        mean = sd = mn = mx = 0.0
    mw.writerow(base + [len(adv), f"{mean:.2f}", f"{sd:.2f}",
                        f"{mn:.2f}", f"{mx:.2f}",
                        f"{mean*NM_PER_USTEP:.2f}", f"{sd*NM_PER_USTEP:.2f}",
                        f"{mn*NM_PER_USTEP:.2f}", f"{mx*NM_PER_USTEP:.2f}",
                        f"{energy_per_step_J(s):.3f}",
                        f"{res_pp:.1f}", f"{settle:.0f}"])
    print(f"    mean {mean:.1f}  sd {sd:.1f}  min {mn:.1f}  max {mx:.1f} ustep"
          f"   E {energy_per_step_J(s)*1000:.0f} mJ/step")

    rewind(link, spent, s["unit_ustep"])
    return mean, sd, mn


def run_q(link, label, setup, n, qw):
    print(f"\n=== {label} Q {n} ===")
    link.send("V 0")
    apply(link, setup)
    spent = backlash_takeup(link)
    link.send(f"c {NOMINAL_mA}")
    s = read_settings(link)

    link.start(f"Q {n}")
    rows = consume(link, Q_DONE, TRANS_ROW, nrows_expected=n)
    for r in rows:
        qw.writerow([label, s["mode"], s["unit_ustep"], s["current_mA"],
                     int(r[0]), int(r[1]), r[2], r[3], r[4], r[5]])
    if rows:
        print(f"    on-jump {statistics.fmean([r[2] for r in rows]):+.1f}  "
              f"off-jump {statistics.fmean([r[4] for r in rows]):+.1f} ustep")
    spent += n * s["unit_ustep"]
    rewind(link, spent, s["unit_ustep"])


def run_y(link, label, setup, n, yw):
    """Y goes out and back by itself, so it needs no rewind."""
    print(f"\n=== {label} Y {n} ===")
    link.send("V 0")
    apply(link, setup)
    backlash_takeup(link)
    link.send(f"c {NOMINAL_mA}")
    s = read_settings(link)

    link.start(f"Y {n}")
    vals, t0 = {}, time.time()
    while time.time() - t0 < 3600:
        line = link.readline()
        if line is None:
            continue
        for key, pat in (("nominal", r"nominal ([\d.]+)"),
                         ("outward", r"outward (-?[\d.]+)"),
                         ("return",  r"return\s+(-?[\d.]+)"),
                         ("closure", r"closure (-?[\d.]+)")):
            m = re.search(pat, line)
            if m:
                vals[key] = float(m.group(1))
        if Y_DONE.search(line):
            break
    link.flush_input(0.3)
    nominal = vals.get("nominal", 0.0)
    ret = vals.get("return", 0.0)
    closure = vals.get("closure", 0.0)
    lost_units = (abs(nominal) - abs(ret)) / max(1, s["unit_ustep"])
    yw.writerow([label, s["mode"], s["unit_ustep"], n, f"{nominal:.0f}",
                 f"{vals.get('outward', 0):.1f}", f"{ret:.1f}", f"{closure:.1f}",
                 f"{closure*NM_PER_USTEP:.1f}", f"{lost_units:.2f}"])
    print(f"    closure {closure:.1f} ustep = {closure*NM_PER_USTEP:.1f} nm, "
          f"lost on reversal {lost_units:.2f} units")


# -------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True)
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--out", default="characterisation")
    ap.add_argument("--noise-seconds", type=float, default=180.0,
                    help="released record length")
    ap.add_argument("--noise-energized-seconds", type=float, default=60.0,
                    help="energized record length, kept short to limit heating")
    ap.add_argument("--cooldown", type=float, default=120.0,
                    help="pause after the energized record")
    ap.add_argument("--headline-n", type=int, default=200)
    ap.add_argument("--sweep-n", type=int, default=50)
    ap.add_argument("--traces", type=int, default=3)
    ap.add_argument("--skip-noise", action="store_true")
    args = ap.parse_args()

    os.makedirs(args.out, exist_ok=True)
    os.makedirs(os.path.join(args.out, "traces"), exist_ok=True)
    link = Link(args.port, args.baud, os.path.join(args.out, "transcript.txt"))

    meta = ["condition", "mode", "unit_ustep", "current_mA", "move_ms",
            "prewait_ms", "hold_ms", "ramp_ms", "soft", "nPerMove", "avgN"]
    t_start = time.time()
    files = []

    try:
        link.send("s", settle=1.2)
        if not args.skip_noise:
            noise_and_averaging(link, args.noise_seconds,
                                args.noise_energized_seconds,
                                args.cooldown, args.out)

        sf = open(os.path.join(args.out, "steps.csv"), "w", newline="")
        mf = open(os.path.join(args.out, "summary.csv"), "w", newline="")
        qf = open(os.path.join(args.out, "transitions.csv"), "w", newline="")
        yf = open(os.path.join(args.out, "backlash.csv"), "w", newline="")
        files = [sf, mf, qf, yf]
        sw, mw, qw, yw = csv.writer(sf), csv.writer(mf), csv.writer(qf), csv.writer(yf)
        sw.writerow(meta + ["i", "slot", "advance_ustep", "advance_nm", "error_ustep"])
        mw.writerow(meta + ["n", "mean_ustep", "sd_ustep", "min_ustep", "max_ustep",
                            "mean_nm", "sd_nm", "min_nm", "max_nm",
                            "energy_J_per_step", "residual_ustep", "settle_ms"])
        qw.writerow(["condition", "mode", "unit_ustep", "current_mA",
                     "i", "slot", "on_jump_ustep", "on_ring_ustep",
                     "off_jump_ustep", "off_ring_ustep"])
        yw.writerow(["condition", "mode", "unit_ustep", "n", "nominal_ustep",
                     "outward_ustep", "return_ustep", "closure_ustep",
                     "closure_nm", "lost_units_on_reversal"])

        run_x(link, "quad_nominal", ["U 1024"] + NOMINAL, NOMINAL_mA,
              args.headline_n, sw, mw, args.out, args.traces)
        run_x(link, "double_nominal", ["U 512"] + NOMINAL, NOMINAL_mA,
              args.headline_n, sw, mw, args.out, args.traces)

        for mA in CURRENTS:
            _, _, mn = run_x(link, f"cur_{mA}", ["U 512"] + NOMINAL, mA,
                             args.sweep_n, sw, mw, args.out, 1)
            if mn <= 0:
                print(f"    *** {mA} mA failed to advance reliably ***")

        for t in MOVE_TIMES:
            run_x(link, f"move_{t}", ["U 512"] + NOMINAL + [f"t {t}"],
                  NOMINAL_mA, args.sweep_n, sw, mw, args.out, 1)

        run_q(link, "quad_transitions", ["U 1024"] + NOMINAL, 20, qw)
        run_q(link, "double_transitions", ["U 512"] + NOMINAL, 20, qw)

        run_y(link, "quad_backlash", ["U 1024"] + NOMINAL, 20, yw)
        run_y(link, "double_backlash", ["U 512"] + NOMINAL, 20, yw)

        print(f"\nDone in {(time.time()-t_start)/60:.0f} min. Results in {args.out}/")
    except KeyboardInterrupt:
        print("\ninterrupted")
    finally:
        for fh in files:
            try:
                fh.close()
            except Exception:
                pass
        link.close()


if __name__ == "__main__":
    main()
