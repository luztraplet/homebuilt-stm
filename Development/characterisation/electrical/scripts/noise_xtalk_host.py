#!/usr/bin/env python3
"""
Live view and guided procedure for the noise / crosstalk characterisation, with
Development/firmware/electrical/ADC_DAC/ADC_DAC.ino on the Teensy. analysis.py must sit in the same folder.

    pip install pyserial matplotlib numpy

    python noise_xtalk_host.py --port COM5 live           # just look, type commands
    python noise_xtalk_host.py --port COM5 run            # full guided procedure
    python noise_xtalk_host.py --port COM5 run --quick    # same, ~4x shorter records
    python noise_xtalk_host.py --port COM5 run --steps B2,E2-sine --session session_...
    python noise_xtalk_host.py --list                     # show the steps
    python noise_xtalk_host.py --port SIM run --quick     # dry run against teensy_simulation.py

    python analysis.py session_...                        # afterwards

The guided run says what to connect before every step and waits for Enter ("s" skips, "q" quits).
Every step saves its raw data (CSV) and parameters into session.json, so steps can be repeated or run
on another day into the same session folder (--session).

-------------------------------------------------------------------------
Step      Wiring                                         What it measures
-------------------------------------------------------------------------
S0        anything                                       power on, ADC streams
B0        twinax unplugged, receiver input shorted       LT1994 receiver + RC + LTC2440
          at the ADC board
B1        twinax plugged in at the ADC board, far end    + cable + ground loop; the
          shorted (both conductors) to board-2 GND       reference for every E1 test;
                                                         plus SPI-activity test
E1-ZPX    twinax + to the Z+X output of board 2,         DC check (sign and gain),
E1-ZMX    twinax - to board-2 GND at that output.        DAC noise at 3-4 operating
E1-ZPY    One output per step.                           points, H(f) of the path,
E1-ZMY                                                   channel-to-channel crosstalk
E1-BIAS   same, bias output (behind the 3k series R)
B2        normal ADC chain again (TIA board -> twinax),  TIA floor (expect 571 nV/rtHz),
          head assembled, TIP RETRACTED, cage closed     SPI test with the real chain
E2-sine   same as B2                                     coupling C and G from each of
                                                         Z, X, Y, B into the tip input
E2-tri    same as B2                                     scan-like ramps, artifact size
-------------------------------------------------------------------------
"+" is the twinax conductor that goes to the receiver LT1994 +IN; the DC check of every E1 step
measures the sign and says when to swap.

Live-mode console (only in "live"; during "run" the console belongs to the
procedure's prompts):
    any text            sent to the Teensy (e.g. "osr 1024", "sin X 0.5 37.7")
    /f                  freeze or unfreeze the plot (toolbar zoom works while frozen)
    /z                  zero the plot offset
    /w 3                window 3 s
    /p                  autoscale on/off
    /r name             start recording to <session>/live_<name>.csv; /r again stops
    /q                  quit
"""

import argparse
import csv
import json
import math
import os
import sys
import threading
import time
from collections import deque

import numpy as np

try:
    import serial
except ImportError:                       # allows --list without pyserial
    serial = None

import analysis as ana

VLSB = ana.VLSB
NODE_K = ana.NODE_K
LATERAL = ana.LATERAL
PIEZO_NODES = ana.PIEZO_NODES
FREQS = ana.FREQS
FREQS_BIAS = ana.FREQS_BIAS

# Channel-to-channel crosstalk drives while a node is wired: (channel, f).
# Amplitude 2.0 V on a channel that does not feed the node (firmware allows 2.4 V).
XTALK = {
    "ZPX": [("Y", 37.7), ("Y", 113.3), ("B", 37.7)],
    "ZMX": [("Y", 37.7)],
    "ZPY": [("X", 37.7), ("X", 113.3), ("B", 37.7)],
    "ZMY": [("X", 37.7)],
    "BIAS": [("X", 37.7), ("Y", 37.7), ("Z", 37.7)],
}
XTALK_AMP = 2.0

# Exp 2 drive limits (board-1 volts) and the probe used to size the amplitude.
E2_LIMIT = {"Z": 1.5, "X": 5.0, "Y": 5.0, "B": 2.0}
E2_PROBE = {"Z": 0.2, "X": 0.5, "Y": 0.5, "B": 0.5}
E2_TARGET_V = 0.3      # aim for <= 0.3 V at the TIA output at the highest frequency
TRIANGLES = [("X", 5.0, [0.2, 0.5, 2.0]), ("Y", 5.0, [0.2, 0.5, 2.0]), ("Z", 1.0, [1.0])]


class FirmwareError(RuntimeError):
    pass


class Abort(Exception):
    pass


class SafetyError(Abort):
    """A command was refused by the host's receiver/ADC limit check (not sent)."""


# ======================================================================= safety limits
# Receiver (second LT1994) and LTC2440 limits, mirror of the firmware.
# Do not loosen these. A DAC output V wired as "+" = V, "-" = GND gives
#   receiver input CM = V/2, receiver input diff = V,
#   ADC diff = RX_GAIN * V,  ADC IN+/IN- = RX_VOCM +- RX_GAIN * V / 2.
# These are explicit checks (raise SafetyError), not testing asserts, so they
# also run under "python -O".
ADC_PIN_MIN, ADC_PIN_MAX = -0.3, 5.3     # LTC2440 IN+/IN- absolute
ADC_DIFF_MAX = 2.5                       # LTC2440 differential range (VREF/2)
RX_CM_MIN, RX_CM_MAX = -2.5, 5.0         # LT1994 input common mode
RX_DIFF_MAX = 5.0                        # LT1994 input differential
RX_VOCM, RX_GAIN = 2.5, 1.0
SAFETY_MARGIN = 0.1
PIEZO_LIMIT = 13.0
TIA_Z_LIMIT, TIA_B_LIMIT = 2.0, 2.4
DAC_FS = {"X": 10.0, "Y": 10.0, "Z": 10.0, "B": 2.5}
ALL_NODES = ("ZPX", "ZMX", "ZPY", "ZMY", "BIAS")


def rx_eval(v, gain=RX_GAIN, offset=0.0):
    """Receiver/ADC voltages for a DAC output v wired into the twinax.
    gain/offset: measured DC gain to the ADC differential (DC check)."""
    d = gain * v + offset
    return {"receiver input common mode": 0.5 * v,
            "receiver input differential": v,
            "ADC differential": d,
            "ADC IN+ pin": RX_VOCM + 0.5 * d,
            "ADC IN- pin": RX_VOCM - 0.5 * d}


RX_LIMITS = {"receiver input common mode": (RX_CM_MIN, RX_CM_MAX),
             "receiver input differential": (-RX_DIFF_MAX, RX_DIFF_MAX),
             "ADC differential": (-ADC_DIFF_MAX, ADC_DIFF_MAX),
             "ADC IN+ pin": (ADC_PIN_MIN, ADC_PIN_MAX),
             "ADC IN- pin": (ADC_PIN_MIN, ADC_PIN_MAX)}


def rx_violation(v, margin=SAFETY_MARGIN, gain=RX_GAIN, offset=0.0):
    for name, x in rx_eval(v, gain, offset).items():
        lo, hi = RX_LIMITS[name]
        if x < lo + margin - 1e-9 or x > hi - margin + 1e-9:
            return f"{name} = {x:+.3f} V (limit {lo:+.1f}..{hi:+.1f} V, margin {margin} V)"
    return None


def rx_margins(v, gain=RX_GAIN, offset=0.0):
    """Distance to every limit (V); negative = violated."""
    out = {}
    for name, x in rx_eval(v, gain, offset).items():
        lo, hi = RX_LIMITS[name]
        out[name] = min(x - lo, hi - x)
    return out


def check_config(node, verified, dc, amp, gains=None):
    """Same rules as checkConfig() in the firmware, plus (if gains are known)
    the measured DC gains. Returns a list of violations (empty = allowed)."""
    gains = gains or {}
    bad = []
    for c in "XYZB":
        if abs(dc[c]) + amp[c] > DAC_FS[c] + 1e-4:
            bad.append(f"channel {c} beyond the DAC range")
    for n in PIEZO_NODES:
        k = NODE_K[n]
        v = abs(sum(kk * dc[c] for c, kk in k.items())) + sum(abs(kk) * amp[c] for c, kk in k.items())
        if v > PIEZO_LIMIT:
            bad.append(f"piezo line {n} would reach {v:.2f} V (> {PIEZO_LIMIT} V)")
    if node == "TIA":
        if abs(dc["Z"]) + amp["Z"] > TIA_Z_LIMIT + 1e-4:
            bad.append("Z limited to 2.0 V while the head is wired")
        if abs(dc["B"]) + amp["B"] > TIA_B_LIMIT + 1e-4:
            bad.append("B limited to 2.4 V in TIA mode")
        return bad

    def rng(lo, hi, what, gain=RX_GAIN, offset=0.0):
        for v in (lo, hi):
            why = rx_violation(v, gain=gain, offset=offset)
            if why:
                bad.append(f"{what}: {v:+.3f} V at the receiver -> {why}")
                return

    measured = node in NODE_K
    for c in "XYZB":
        own = measured and c in NODE_K[node]
        if own and verified:
            continue
        a = abs(dc[c]) + amp[c]
        rng(-a, a, f"channel {c} on its own")
    for n in ALL_NODES:
        if measured and n != node:
            continue
        k = NODE_K[n]
        s_ = sum(abs(kk) * (abs(dc[c]) + amp[c]) for c, kk in k.items())
        vdc = sum(kk * dc[c] for c, kk in k.items())
        vac = sum(abs(kk) * amp[c] for c, kk in k.items())
        if n == node and verified:
            rng(vdc - vac, vdc + vac, f"node {n}")
            # Measured gains: predicted ADC differential with the real gain
            # and offset of every channel feeding this node.
            g = gains.get(n, {})
            if all(c in g for c in k):
                dmeas = sum(g[c]["gain"] * kk * dc[c] for c, kk in k.items())
                ameas = sum(abs(g[c]["gain"]) * abs(kk) * amp[c] for c, kk in k.items())
                off = float(np.mean([g[c]["offset"] for c in k]))
                for v in (dmeas - ameas + off, dmeas + ameas + off):
                    why = rx_violation(v, gain=1.0, offset=0.0)
                    if why and "ADC" in why:
                        bad.append(f"node {n} with measured gain: ADC {why}")
                        break
        else:
            rng(-s_, s_, f"node {n} (sign-agnostic)")
    return bad


def proposed_from_command(text, st):
    """Channel targets and waveform amplitudes after the command, from status."""
    dc = {c: float(st.get(c, 0.0)) for c in "XYZB"}
    amp = {c: float(st.get("a" + c, 0.0)) for c in "XYZB"}
    p = text.split()
    verb = p[0].lower()
    try:
        if verb == "dc" and len(p) >= 3:
            dc[p[1].upper()] = float(p[2])
        elif verb == "set":
            for tok in p[1:]:
                c, v = tok.split("=", 1)
                dc[c.upper()] = float(v)
        elif verb in ("sin", "tri") and len(p) >= 4:
            amp[p[1].upper()] = abs(float(p[2]))
    except (ValueError, KeyError):
        return None, None
    if any(c not in "XYZB" for c in list(dc) + list(amp)):
        return None, None
    return dc, amp


VOLT_VERBS = ("dc", "set", "sin", "tri")


# ======================================================================= serial link
class _Gated:
    """Collectors are gated by the firmware's own mark lines in the data stream:
    they start at "E <t> rec_start <tag>" and stop at "E <t> rec_stop <tag>".
    Because the Teensy emits samples and marks in order, the recording contains
    exactly the samples converted between the two commands, no matter how far
    the host lags behind the stream. tag=None: active immediately (live /r)."""

    def __init__(self, tag=None):
        self.tag = tag
        self.active = tag is None
        self.done = threading.Event()
        self.events = []

    def on_event(self, line):
        p = line.split()
        if self.tag is not None and len(p) >= 4 and p[3] == self.tag:
            if p[2] == "rec_start":
                self.active = True
            elif p[2] == "rec_stop":
                self.active = False
                self.done.set()
        if self.active or self.done.is_set():
            self.events.append(line)

    def meta(self, line):
        if self.active:
            self.events.append(line)


class FileCollector(_Gated):
    def __init__(self, path, tag=None):
        super().__init__(tag)
        self.path = path
        self.fh = open(path, "w", newline="")
        self.w = csv.writer(self.fh)
        self.w.writerow(["t_us", "code", "flags"])
        self.n = 0
        self.nbad = 0
        self.vmax = 0.0

    def add_rows(self, rows):
        if not self.active:
            return
        self.w.writerows(rows)
        self.n += len(rows)
        for _, code, flags in rows:
            if flags & ana.BAD_FLAGS:
                self.nbad += 1
            else:
                a = abs(code * VLSB)
                if a > self.vmax:
                    self.vmax = a

    def close(self):
        self.fh.close()


class ListCollector(_Gated):
    def __init__(self, tag=None):
        super().__init__(tag)
        self.t, self.v = [], []

    def add_rows(self, rows):
        if not self.active:
            return
        for t_us, code, flags in rows:
            if not flags & ana.BAD_FLAGS:
                self.t.append(t_us * 1e-6)
                self.v.append(code * VLSB)

    def arrays(self):
        return np.array(self.t), np.array(self.v)


class Ring:
    """Fixed-size sample buffer for the plot; copying the visible window is cheap."""

    def __init__(self, cap=1 << 18):
        self.cap = cap
        self.t = np.zeros(cap)
        self.v = np.zeros(cap)
        self.n = 0

    def extend(self, t, v):
        k = len(t)
        if k == 0:
            return
        if k > self.cap:
            t, v, k = t[-self.cap:], v[-self.cap:], self.cap
        i = self.n % self.cap
        first = min(k, self.cap - i)
        self.t[i:i + first] = t[:first]
        self.v[i:i + first] = v[:first]
        if k > first:
            self.t[:k - first] = t[first:]
            self.v[:k - first] = v[first:]
        self.n += k

    def last(self, m=None):
        cnt = min(self.n, self.cap) if m is None else min(m, self.n, self.cap)
        idx = np.arange(self.n - cnt, self.n) % self.cap
        return self.t[idx], self.v[idx]


class Link(threading.Thread):
    """Reads the Teensy in large chunks, files lines by type, sends commands
    and waits for replies."""

    def __init__(self, port):
        super().__init__(daemon=True)
        self.ser = serial.Serial(port, 115200, timeout=0.2)
        self.lock = threading.Lock()
        self.cmd_lock = threading.Lock()
        self.ring = Ring()
        self.collectors = []
        self.status = {}
        self.waves = {}
        self.reply = None
        self.reply_evt = threading.Event()
        self.running = True
        self.t_first = None
        self.nsamples = 0
        self.backlog = 0            # bytes waiting in the OS buffer after the last read
        self.max_backlog = 0
        self.verbose_events = True
        self.gains = {}             # measured DC gains, filled by the procedure
        self.fault = None           # firmware runtime-assert message, if any

    def run(self):
        buf = b""
        while self.running:
            try:
                n = self.ser.in_waiting
                chunk = self.ser.read(min(max(n, 1), 1 << 16))
                self.backlog = self.ser.in_waiting
                self.max_backlog = max(self.max_backlog, self.backlog)
            except Exception as exc:
                print(f"serial error: {exc}", file=sys.stderr)
                self.running = False
                return
            if not chunk:
                continue
            buf += chunk
            if b"\n" not in chunk:
                continue
            lines = buf.split(b"\n")
            buf = lines.pop()
            self._handle_lines(lines)

    def _handle_lines(self, lines):
        batch = []
        for raw in lines:
            if raw[:1] == b"D":
                p = raw.split()
                if len(p) == 4:
                    try:
                        batch.append((int(p[1]), int(p[2]), int(p[3])))
                    except ValueError:
                        pass
                continue
            if batch:                      # keep samples and marks in stream order
                self._flush(batch)
                batch = []
            line = raw.decode("ascii", "ignore").strip()
            if line:
                self._line(line)
        if batch:
            self._flush(batch)

    def _flush(self, rows):
        with self.lock:
            for col in self.collectors:
                col.add_rows(rows)
            if self.t_first is None:
                self.t_first = rows[0][0]
            good = [(t, c) for t, c, f in rows if not f & (2 | 8)]
            if good:
                arr = np.array(good, dtype=np.float64)
                self.ring.extend((arr[:, 0] - self.t_first) * 1e-6, arr[:, 1] * VLSB)
            self.nsamples += len(rows)

    def _line(self, line):
        c = line[0]
        if c == "S":
            self._status(line)
        elif c == "M":
            self._meta(line)
        elif c == "E":
            with self.lock:
                for col in self.collectors:
                    col.on_event(line)
            if self.verbose_events and "rec_" not in line:
                print(f"  [{line[2:]}]")
        elif line.startswith("# FAULT"):
            self.fault = line
            print(f"\n  !!!!! {line}\n", file=sys.stderr)
        elif line.startswith("# ok"):
            self.reply = (True, line)
            self.reply_evt.set()
        elif c == "!":
            print(f"  TEENSY: {line}", file=sys.stderr)
            self.reply = (False, line)
            self.reply_evt.set()
        else:
            print(f"  {line}")

    def _status(self, line):
        d = {}
        p = line.split()
        if len(p) > 1:
            d["t_us"] = p[1]
        for tok in p[2:]:
            if "=" in tok:
                k, v = tok.split("=", 1)
                d[k] = v
        self.status = d

    def _meta(self, line):
        p = line.split()
        with self.lock:
            for col in self.collectors:
                col.meta(line)
        if len(p) > 2 and p[2] == "wave":
            d = {}
            for tok in p[3:]:
                if "=" in tok:
                    k, v = tok.split("=", 1)
                    d[k] = v
            w = {"ch": d.get("ch"), "type": d.get("type"), "amp": float(d.get("amp", "nan")),
                 "f": float(d.get("f", "nan")), "t0_us": float(d.get("t0_us", "nan")),
                 "dc": float(d.get("dc", "0"))}
            self.waves[w["ch"]] = w

    def _send_wait(self, text, timeout):
        """Replies arrive in order behind any samples still queued, so keep
        waiting as long as a backlog is being drained (hard cap 120 s)."""
        with self.cmd_lock:
            self.reply_evt.clear()
            self.reply = None
            self.ser.write((text + "\n").encode("ascii"))
            t0 = time.time()
            while not self.reply_evt.wait(0.25):
                el = time.time() - t0
                if (el > timeout and self.backlog < 4096) or el > 120:
                    raise FirmwareError(f"no reply to '{text}' after {el:.0f} s "
                                        f"(host backlog {self.backlog} bytes)")
            el = time.time() - t0
            if el > 2.0:
                print(f"  note: reply to '{text}' took {el:.1f} s (host was behind the stream)")
            return self.reply

    def cmd(self, text, timeout=5.0, check=True):
        """Send a command. Voltage-setting commands are first checked against
        the receiver/ADC limits with the firmware's current state; a violation
        raises SafetyError and the command is NOT sent."""
        p = text.split()
        if p and p[0].lower() in VOLT_VERBS:
            self._send_wait("?", timeout)
            st = dict(self.status)
            dc, amp = proposed_from_command(text, st)
            if dc is None:
                raise SafetyError(f"host refused '{text}': could not parse")
            bad = check_config(st.get("node", "NONE"), st.get("ver") == "1", dc, amp, self.gains)
            if bad:
                raise SafetyError(f"host refused '{text}': " + "; ".join(bad))
        okk, line = self._send_wait(text, timeout)
        if not okk and check:
            raise FirmwareError(f"'{text}' refused: {line[2:]}")
        return okk, line

    def get_status(self):
        self.cmd("?")
        return dict(self.status)

    def add_collector(self, col):
        with self.lock:
            self.collectors.append(col)

    def remove_collector(self, col):
        with self.lock:
            if col in self.collectors:
                self.collectors.remove(col)

    def snapshot(self, max_n=None):
        with self.lock:
            t, v = self.ring.last(max_n)
        return t.copy(), v.copy()

    def close(self):
        self.running = False
        time.sleep(0.3)
        try:
            self.ser.close()
        except Exception:
            pass


# ======================================================================= procedure
def full(chans):
    d = {"X": 0.0, "Y": 0.0, "Z": 0.0, "B": 0.0}
    d.update(chans)
    return d


def node_voltage(node, ch):
    return sum(k * ch.get(c, 0.0) for c, k in NODE_K[node].items())


def opposing_point(node, target=2.0):
    """+2 V at the node from Z and the lateral channel both far from midscale,
    while all four piezo lines stay below 12.5 V."""
    k = NODE_K[node]
    lat = LATERAL[node]
    for z in (5.0, 4.0, 3.0, 2.0):
        l = (target - k["Z"] * z) / k[lat]
        if abs(l) > 9.5:
            continue
        ch = full({"Z": z, lat: l})
        if all(abs(node_voltage(n, ch)) <= 12.5 for n in PIEZO_NODES):
            return ch
    return None


class Procedure:
    def __init__(self, link, session_dir, quick=False):
        self.link = link
        self.dir = session_dir
        self.quick = 0.25 if quick else 1.0
        self.step = None
        os.makedirs(self.dir, exist_ok=True)
        path = os.path.join(self.dir, "session.json")
        if os.path.exists(path):
            with open(path) as fh:
                self.index = json.load(fh)
            print(f"appending to existing session {self.dir} "
                  f"({len(self.index.get('recordings', []))} recordings)")
        else:
            self.index = {"created": time.strftime("%Y-%m-%d %H:%M:%S"),
                          "constants": {"VLSB": VLSB, "RF": ana.RF, "CF": ana.CF},
                          "node_k": NODE_K, "gains": {}, "recordings": [], "log": []}
            self.save()
        self.link.gains = self.index.get("gains", {})

    # ---- bookkeeping
    def save(self):
        tmp = os.path.join(self.dir, "session.json.tmp")
        with open(tmp, "w") as fh:
            json.dump(self.index, fh, indent=1)
        os.replace(tmp, os.path.join(self.dir, "session.json"))

    def log(self, text):
        print(text)
        self.index["log"].append(f"{time.strftime('%H:%M:%S')} [{self.step}] {text}")
        self.save()

    def dur(self, seconds, min_s=3.0):
        return max(min_s, seconds * self.quick)

    # ---- firmware helpers
    def fw(self, text, timeout=5.0):
        if self.link.fault:
            raise Abort(f"firmware runtime assert tripped: {self.link.fault}")
        return self.link.cmd(text, timeout=timeout)

    def status(self):
        return self.link.get_status()

    def wait_idle(self, timeout=120.0):
        t_end = time.time() + timeout
        while time.time() < t_end:
            if self.status().get("idle") == "1":
                return
            time.sleep(0.2)
        raise FirmwareError("timeout waiting for the DAC to become idle")

    def zero(self):
        self.fw("zero")
        self.wait_idle()

    def set_node(self, node):
        self.zero()
        self.fw(f"node {node}")

    def set_osr(self, osr):
        self.fw(f"osr {osr}")
        time.sleep(0.3 + 4.0 / ana.OSR_RATE[osr])     # flagged transition samples pass

    def set_ch(self, ch):
        self.fw("set " + " ".join(f"{c}={v:.6f}" for c, v in ch.items()))
        self.wait_idle()

    @staticmethod
    def settle_time(node, ch=None):
        if node == "BIAS" or ch == "B":
            return 1.5            # 1.8 MOhm x 100 nF: tau = 0.18 s
        return 0.3

    def _tag(self):
        self._ntag = getattr(self, "_ntag", 0) + 1
        return f"c{self._ntag}"

    def _gated(self, col, seconds):
        """Run a collector between two firmware marks, `seconds` apart."""
        self.link.add_collector(col)
        try:
            self.fw(f"mark rec_start {col.tag}")
            time.sleep(seconds)
            self.fw(f"mark rec_stop {col.tag}")
            if not col.done.wait(120):
                raise FirmwareError(f"stop mark for {col.tag} never arrived in the stream")
        finally:
            self.link.remove_collector(col)

    def collect(self, seconds):
        col = ListCollector(self._tag())
        self._gated(col, seconds)
        return col.arrays()

    def record(self, name, seconds, kind, **meta):
        seconds = self.dur(seconds, meta.pop("min_s", 3.0))
        i = len(self.index["recordings"])
        fname = f"{i:03d}_{name}.csv"
        col = FileCollector(os.path.join(self.dir, fname), tag=f"r{i:03d}_{name}")
        st0 = self.status()
        print(f"    recording {name}: {seconds:.0f} s ...", end="", flush=True)
        try:
            self._gated(col, seconds)
        finally:
            col.close()
        st1 = self.status()
        drops = int(st1.get("drops", 0)) - int(st0.get("drops", 0))
        expected = float(st0.get("rate", 0)) * seconds
        entry = {"file": fname, "name": name, "kind": kind, "step": self.step,
                 "node": st0.get("node"), "osr": int(st0.get("osr", 0)),
                 "dc": {c: float(st0.get(c, 0)) for c in "XYZB"},
                 "spi": int(st0.get("spi", 0)), "upd": float(st0.get("upd", 0)),
                 "seconds": seconds, "n": col.n, "n_bad": col.nbad, "vmax": col.vmax,
                 "time": time.strftime("%H:%M:%S"), "events": col.events}
        entry.update(meta)
        self.index["recordings"].append(entry)
        self.save()
        warn = ""
        if expected > 0 and col.n < 0.9 * expected:
            warn = f"  WARNING: only {col.n} of ~{expected:.0f} samples"
        if col.vmax > 2.3:
            warn += "  WARNING: signal near the ADC limit (2.5 V)"
        if drops > 0:
            warn += f"  WARNING: Teensy dropped {drops} samples (host not reading fast enough)"
        entry["drops"] = drops
        print(f" {col.n} samples{warn}")
        return entry

    def prompt(self, text):
        print("\n" + text.strip("\n"))
        while True:
            ans = input("  [Enter] go   s = skip this step   q = quit  > ").strip().lower()
            if ans == "q":
                raise Abort("quit by user")
            if ans in ("", "s"):
                return ans == ""

    def confirm(self, text):
        ans = input(f"  {text} [y/N] > ").strip().lower()
        return ans == "y"

    # ---- waveforms
    def start_wave(self, typ, c, amp, f):
        self.link.waves.pop(c, None)
        self.fw(f"{typ} {c} {amp:.6f} {f:.6f}")
        w = self.link.waves.get(c)
        if w is None:
            raise FirmwareError("no waveform metadata received")
        return w

    def stop_wave(self, c):
        self.fw(f"stop {c}")
        self.wait_idle()

    def sine_record(self, c, amp, f, kind, name, seconds=None, **meta):
        w = self.start_wave("sin", c, amp, f)
        settle = max(0.5, 3.0 / f) + (1.0 if c == "B" else 0.0)
        time.sleep(settle)
        T = seconds if seconds else max(8.0, 20.0 / f)
        e = self.record(name, T, kind, drive=w, min_s=max(3.0, 5.0 / f), **meta)
        self.stop_wave(c)
        return e

    # ---- building blocks
    def baseline(self, level, node):
        self.set_node(node)
        self.set_osr(128)
        self.record(f"{level}_osr128", 60, "noise", level=level)
        self.set_osr(1024)
        self.record(f"{level}_osr1024", 120, "noise", level=level)
        self.set_osr(128)

    def spi_test(self, level):
        self.set_osr(128)
        self.fw("spi 0")
        self.record(f"{level}_spi0", 60, "noise", level=f"{level}_spi0")
        self.fw("spi 1")
        self.record(f"{level}_spi1", 60, "noise", level=f"{level}_spi1")
        self.fw("spi 0")

    def dc_check(self, node):
        """Measure sign and gain from each channel feeding the node, before any
        larger voltages are allowed (the firmware is still sign-agnostic)."""
        chans = [LATERAL[node]] + (["Z"] if node in PIEZO_NODES else [])
        res = {}
        print(f"  DC check at {node}:")
        for c in chans:
            k = NODE_K[node][c]
            pts = []
            for vn in (0.0, 0.5, -0.5, 1.0, -1.0, 0.0):
                self.set_ch(full({c: vn / k}))
                time.sleep(self.settle_time(node))
                t, v = self.collect(1.0)
                if len(v) < 10:
                    raise FirmwareError("no ADC data during the DC check")
                pts.append((vn, float(np.mean(v)), float(np.std(v)), int(len(v))))
            x = np.array([p[0] for p in pts])
            y = np.array([p[1] for p in pts])
            g, off = np.polyfit(x, y, 1)
            mr = float(np.max(np.abs(y - (g * x + off))))
            res[c] = {"gain": float(g), "offset": float(off), "max_resid": mr, "points": pts}
            print(f"    via {c}: gain {g:+.5f}, offset {off * 1e6:+.1f} uV, max residual {mr * 1e6:.1f} uV")
        self.zero()
        self.index["gains"][node] = res
        self.link.gains = self.index["gains"]
        self.save()

        gains = [res[c]["gain"] for c in chans]
        if all(g < 0 for g in gains):
            raise Abort(f"{node}: negative gain on every channel. The twinax + and - are swapped "
                        "at the node. Swap them and rerun this step.")
        if any(g < 0 for g in gains):
            gtxt = ", ".join("%s %+.3f" % (c, res[c]["gain"]) for c in chans)
            raise Abort(f"{node}: the channels disagree in sign ({gtxt}). The K table row for this "
                        "node is wrong. Fix K in the firmware and NODE_K in analysis.py, "
                        "reflash, and rerun this step.")
        lo, hi = (0.35, 0.85) if node == "BIAS" else (0.8, 1.2)
        bad = [c for c in chans if not lo <= res[c]["gain"] <= hi]
        if bad:
            print(f"  NOTE: gain outside the expected {lo}-{hi} for {', '.join(bad)} "
                  f"(expected ~{'0.57' if node == 'BIAS' else '1.0'}).")
            if not self.confirm("continue anyway?"):
                raise Abort("stopped after the DC check")
        if len(chans) == 2 and abs(gains[0] / gains[1] - 1) > 0.03:
            print(f"  NOTE: lateral and Z gains differ by {abs(gains[0] / gains[1] - 1) * 100:.1f} % "
                  "(summer resistor mismatch or a board-1 scaling difference).")
        self.fw("verify")
        return res

    def sweep(self, node, c, amp_node, freqs, kind, prefix):
        k = abs(NODE_K[node][c]) if node in NODE_K and c in NODE_K[node] else 1.0
        amp = amp_node / k
        for f in freqs:
            self.sine_record(c, amp, f, kind, f"{prefix}_{c}_{f:g}Hz")

    # ---- steps
    def step_S0(self):
        self.prompt("""
S0  POWER ON
    Make sure NO DAC output is wired into the twinax receiver during power-up
    (the DAC8814 may sit at its reset code for ~2 ms). Twinax to the TIA
    board, shorted, or unplugged are all fine. The ADC must then stream at
    ~1758 samples/s (OSR 128).""")
        self.fw("stream 1")
        self.fw("p 1", timeout=8.0)
        self.zero()
        self.set_osr(128)
        t, v = self.collect(2.0)
        st = self.status()
        print(f"  {len(v)} samples in 2 s (firmware rate {st.get('rate')} /s), "
              f"mean {np.mean(v) * 1e3:.3f} mV, std {np.std(v) * 1e6:.2f} uV")
        if len(v) < 1000:
            raise Abort("the ADC is not streaming at the expected rate; check BUSY/CS wiring and power")

    def step_B0(self):
        if not self.prompt("""
B0  RECEIVER + ADC BASELINE                                  (optional, ~4 min)
    1. Unplug the twinax at the ADC board.
    2. Short the two receiver inputs (the twinax connector pins on the ADC
       board, i.e. both LT1994 inputs) to each other and to ADC-board GND.
    This is the floor of LT1994 + 50 Ohm/100 nF + LTC2440 alone. Expect
    ~70-90 nV/rtHz, about 3.5 uVrms per sample at OSR 128."""):
            return
        self.baseline("B0", "SHORT")

    def step_B1(self):
        if not self.prompt("""
B1  BASELINE AT THE INJECTION POINT                          (~6 min)
    1. Plug the twinax into the ADC board as in normal operation.
    2. Disconnect its far end from the TIA board.
    3. Short BOTH twinax conductors together and to board-2 (scan board)
       GND, at the same connector/GND point you will use for the DAC outputs.
       Shield connected as in normal operation.
    4. Board 2 powered (it is on the same power enable). DACs stay at 0 V.
    This is the reference for every E1 measurement. It also runs the digital
    crosstalk test: DAC SPI rewriting all channels at 20 kHz vs idle."""):
            return
        self.baseline("B1", "SHORT")
        self.spi_test("B1")

    def step_E1(self, node):
        lat = LATERAL[node]
        name = {"ZPX": "Z+X", "ZMX": "Z-X", "ZPY": "Z+Y", "ZMY": "Z-Y", "BIAS": "BIAS"}[node]
        self.zero()
        if not self.prompt(f"""
E1-{node}  DAC OUTPUT {name}                                   (~10 min)
    All DAC channels are at 0 V now.
    1. Twinax "+" conductor  -> the {name} output on board 2
       {"(the bias output behind the 3k series resistor)" if node == "BIAS" else "(summer output)"}.
    2. Twinax "-" conductor  -> board-2 GND right at that output.
    3. Leave everything else as it is. The scan head may stay connected if
       that is how you normally run, but the TIP MUST BE RETRACTED (X and Z
       move during this step). Keep it the same for all five outputs.
    The step runs: DC check -> noise at 0 V, +2 V, +2 V from large opposing
    codes{" (n/a for bias)" if node == "BIAS" else ""}, -2 V -> sine sweep -> crosstalk drives."""):
            return
        self.set_node(node)
        self.set_osr(128)
        self.dc_check(node)

        # ---- Exp 1a: noise at several operating points
        levels = [("L0", full({})), ("L1", full({lat: 2.0 / NODE_K[node][lat]}))]
        if node in PIEZO_NODES:
            op = opposing_point(node)
            if op:
                levels.append(("L2", op))
        levels.append(("L3", full({lat: -2.0 / NODE_K[node][lat]})))
        for lvl, chv in levels:
            self.set_ch(chv)
            time.sleep(self.settle_time(node))
            desc = " ".join(f"{c}={v:+.2f}" for c, v in chv.items() if v)
            print(f"  {lvl}: {desc or 'all 0 V'}  (node {node_voltage(node, chv) if node != 'BIAS' else chv['B']:+.2f} V)")
            self.record(f"E1a_{node}_{lvl}_osr128", 60 if lvl == "L0" else 45, "noise",
                        level=lvl, setpoint=chv)
            if lvl == "L0":
                self.set_osr(1024)
                self.record(f"E1a_{node}_{lvl}_osr1024", 120, "noise", level=lvl, setpoint=chv)
                self.set_osr(128)
        self.zero()

        # ---- Exp 1b: transfer functions (1 V peak at the node)
        freqs = FREQS_BIAS if node == "BIAS" else FREQS
        self.sweep(node, lat, 1.0, freqs, "sine", f"E1b_{node}")
        if node == "ZPX":
            self.sweep(node, "Z", 1.0, FREQS, "sine", f"E1b_{node}")

        # ---- Exp 1x: crosstalk from channels that should not appear here
        for c, f in XTALK[node]:
            self.sine_record(c, XTALK_AMP, f, "xtalk", f"E1x_{node}_from{c}_{f:g}Hz", seconds=10)
        self.zero()

    def step_B2(self):
        self.zero()
        if not self.prompt("""
B2  FULL ADC CHAIN WITH THE TIA                              (~6 min)
    1. Reconnect the twinax far end to the TIA board (first LT1994), i.e.
       the normal ADC chain.
    2. Scan head assembled, all four piezo lines on board 2 connected, bias
       connected to the sample, tip wire to the TIA.
    3. RETRACT THE TIP with the coarse approach well out of tunneling range
       (hundreds of um). Z will move by up to 2 V in E2.
    4. Close the Faraday cage.
    Expect ~571 nV/rtHz (28.7 fA/rtHz, 20 MOhm Johnson noise), ~20 uVrms."""):
            return
        self.set_node("TIA")
        self.set_osr(128)
        self.check_tia_dc()
        self.baseline("B2", "TIA")
        self.spi_test("B2")

    def check_tia_dc(self):
        t, v = self.collect(3.0)
        m, s = float(np.mean(v)), float(np.std(v))
        print(f"  TIA output: mean {m * 1e3:+.3f} mV (= {m / ana.RF * 1e12:+.2f} pA), std {s * 1e6:.1f} uV")
        if abs(m) > 0.25:
            print("  The TIA output is large: tunneling, a leak, or a big offset.")
            if not self.confirm("continue anyway?"):
                raise Abort("TIA DC level too high")

    def step_E2_sine(self):
        self.zero()
        if not self.prompt("""
E2-sine  COUPLING INTO THE TIP INPUT                         (~12 min)
    Same wiring as B2, tip retracted, cage closed. For each of Z, X, Y and B
    a short probe sizes the amplitude, then a frequency sweep follows."""):
            return
        if self.status().get("node") != "TIA":
            self.set_node("TIA")
        self.set_osr(128)
        self.check_tia_dc()
        for c in ("Z", "X", "Y", "B"):
            freqs = FREQS_BIAS if c == "B" else FREQS
            amp = self.size_amplitude(c, freqs)
            self.log(f"E2 {c}: amplitude {amp:.3f} V")
            for f in freqs:
                e = self.sine_record(c, amp, f, "e2sine", f"E2_{c}_{f:g}Hz")
                if e["vmax"] > 2.2:
                    print("  near saturation; skipping the rest of this channel")
                    break
        self.zero()

    def size_amplitude(self, c, freqs):
        fp = 1.73 if c == "B" else 113.3
        ap = E2_PROBE[c]
        w = self.start_wave("sin", c, ap, fp)
        time.sleep(max(1.0, 3.0 / fp) + (1.0 if c == "B" else 0.0))
        t, v = self.collect(max(4.0, 8.0 / fp))
        self.stop_wave(c)
        fit = ana.lockin_fit(t, v, fp, w["t0_us"] * 1e-6)
        if fit is None:
            return E2_LIMIT[c]
        resp = fit["amp"] / ap

        def shape(f):   # capacitive coupling: grows with f, through drive filter and TIA
            node = "BIAS" if c == "B" else "ZPX"
            return f * abs(ana.h_model(node, f)) * abs(ana.z_tia(f))
        fmax = max(freqs)
        pred = resp * shape(fmax) / shape(fp)
        if fit["snr"] < 5 or pred <= 0:
            amp = E2_LIMIT[c]
        else:
            amp = min(E2_LIMIT[c], E2_TARGET_V / pred)
        # Predicted peak at the TIA output (= ADC differential) over the sweep,
        # including the probe's measured offset.
        peak = abs(fit["offset"]) + amp * max(resp * shape(f) / shape(fp) for f in freqs)
        why = rx_violation(peak, gain=1.0) or rx_violation(-peak, gain=1.0)
        if why:
            raise SafetyError(f"E2 {c}: predicted TIA output {peak:.3f} V -> {why}")
        print(f"  probe {c}: {resp * 1e6:.2f} uV per V at {fp} Hz (SNR {fit['snr']:.0f}) "
              f"-> drive amplitude {amp:.3f} V")
        return amp

    def step_E2_tri(self):
        self.zero()
        if not self.prompt("""
E2-tri  SCAN-LIKE TRIANGLE RAMPS                             (~5 min)
    Same wiring as B2. X and Y: 5 V triangles at 4, 10 and 40 V/s;
    Z: 1 V at 4 V/s. The TIA plateau step gives the scan artifact directly."""):
            return
        if self.status().get("node") != "TIA":
            self.set_node("TIA")
        self.set_osr(128)
        for c, A, fl in TRIANGLES:
            for f in fl:
                w = self.start_wave("tri", c, A, f)
                time.sleep(1.0)
                self.record(f"E2tri_{c}_{A:g}V_{f:g}Hz", max(30.0, 6.0 / f), "e2tri",
                            drive=w, min_s=max(3.0, 4.0 / f))
                self.stop_wave(c)
        self.zero()


STEPS = [
    ("S0", "power on, check the ADC stream", Procedure.step_S0),
    ("B0", "baseline: receiver input shorted at the ADC board", Procedure.step_B0),
    ("B1", "baseline: twinax shorted to board-2 GND, plus SPI test", Procedure.step_B1),
    ("E1-ZPX", "DAC output Z+X", lambda p: p.step_E1("ZPX")),
    ("E1-ZMX", "DAC output Z-X", lambda p: p.step_E1("ZMX")),
    ("E1-ZPY", "DAC output Z+Y", lambda p: p.step_E1("ZPY")),
    ("E1-ZMY", "DAC output Z-Y", lambda p: p.step_E1("ZMY")),
    ("E1-BIAS", "DAC output bias", lambda p: p.step_E1("BIAS")),
    ("B2", "baseline: full chain with TIA, tip retracted, plus SPI test", Procedure.step_B2),
    ("E2-sine", "sine sweeps on Z, X, Y, B into the TIA", Procedure.step_E2_sine),
    ("E2-tri", "triangle ramps on X, Y, Z into the TIA", Procedure.step_E2_tri),
]


def run_procedure(proc, steps, done_flag):
    try:
        names = [s[0] for s in STEPS]
        for sid, title, fn in STEPS:
            if sid not in steps and sid != "S0":
                continue
            if sid == "S0" and "S0" not in steps:
                # power-on is always needed
                proc.step = "S0"
                if proc.status().get("pwr") != "1":
                    proc.prompt("""
POWER-UP: the analog boards are about to be powered. The DAC8814 may sit at
its reset code for ~2 ms. Make sure no DAC output is wired into the twinax
receiver right now (TIA chain, a short, or nothing is fine).""")
                proc.fw("stream 1")
                proc.fw("p 1", timeout=8.0)
                proc.zero()
                proc.set_osr(128)
                continue
            proc.step = sid
            print(f"\n=========== {sid}: {title}  ({names.index(sid) + 1}/{len(names)})")
            fn(proc)
            proc.log(f"{sid} done")
        print("\nAll selected steps done. Analyse with:")
        print(f"    python analysis.py {proc.dir}")
    except Abort as exc:
        print(f"\nSTOPPED: {exc}")
        proc.log(f"stopped: {exc}")
    except FirmwareError as exc:
        print(f"\nFIRMWARE: {exc}")
        proc.log(f"firmware error: {exc}")
    finally:
        try:
            proc.link.cmd("zero", check=False)
        except Exception:
            pass
        done_flag.set()


# ======================================================================= live plot
def minmax_decimate(t, y, buckets):
    n = len(t)
    if n <= buckets * 2:
        return t, y
    edges = np.linspace(0, n, buckets + 1).astype(int)
    ts, ys = [], []
    for i in range(buckets):
        a, b = edges[i], edges[i + 1]
        if b <= a:
            continue
        seg = y[a:b]
        lo, hi = int(seg.argmin()), int(seg.argmax())
        for j in sorted((lo, hi)):
            ts.append(t[a + j])
            ys.append(seg[j])
    return np.array(ts), np.array(ys)


def make_plot(link, window, done_flag=None, buckets=1500):
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    state = {"window": window, "autoscale": True, "offset": 0.0, "frozen": False, "drawn": False}
    fig, ax = plt.subplots(figsize=(11, 5))
    (line,) = ax.plot([], [], lw=0.8)
    ax.set_xlabel("time (s)")
    ax.set_ylabel("ADC input (uV, relative)")
    ax.grid(alpha=0.3)
    txt = ax.text(0.01, 0.98, "", transform=ax.transAxes, va="top", family="monospace", fontsize=9)

    def update(_):
        if done_flag is not None and done_flag.is_set():
            plt.close(fig)
            return
        if state["frozen"]:
            if not state["drawn"]:
                t, v = link.snapshot()                  # whole buffer once
                if len(t) > 1:
                    line.set_data(t, (v - state["offset"]) * 1e6)
                state["drawn"] = True
            return
        t, v = link.snapshot(int(state["window"] * 4000) + 10)   # visible window only
        if len(t) < 2:
            return
        sel = t >= t[-1] - state["window"]
        tv, vv = t[sel], (v[sel] - state["offset"]) * 1e6
        if len(tv) < 2:
            return
        td, vd = minmax_decimate(tv, vv, buckets)
        line.set_data(td, vd)
        ax.set_xlim(tv[0], tv[-1] + 0.02 * state["window"])
        if state["autoscale"]:
            lo, hi = float(vv.min()), float(vv.max())
            span = max(hi - lo, 1.0)
            ax.set_ylim(lo - 0.1 * span, hi + 0.1 * span)
        st = link.status
        rate = (len(tv) - 1) / max(tv[-1] - tv[0], 1e-9)
        txt.set_text(f"now {vv[-1]:12.2f} uV   mean {vv.mean():12.2f} uV\n"
                     f"std {vv.std():12.3f} uV   p-p  {np.ptp(vv):10.2f} uV\n"
                     f"rate {rate:6.0f} /s   node {st.get('node', '?')}  osr {st.get('osr', '?')}"
                     f"   host backlog {link.backlog / 1024:5.1f} kB")

    anim = FuncAnimation(fig, update, interval=50, cache_frame_data=False)
    fig.canvas.manager.set_window_title("STM ADC")
    return fig, state, anim


def live_console(link, state, session_dir):
    rec = None
    while link.running:
        try:
            cmd = input()
        except (EOFError, KeyboardInterrupt):
            break
        if not cmd:
            continue
        if cmd.startswith("/"):
            p = cmd[1:].split()
            key = p[0] if p else ""
            if key == "q":
                link.running = False
                import matplotlib.pyplot as plt
                plt.close("all")
                break
            elif key == "f":
                state["frozen"] = not state["frozen"]
                state["drawn"] = False
                print("  frozen" if state["frozen"] else "  live")
            elif key == "z":
                t, v = link.snapshot(1000)
                if len(v):
                    state["offset"] = float(v.mean())
                state["drawn"] = False
            elif key == "w" and len(p) > 1:
                state["window"] = max(0.2, float(p[1]))
            elif key == "p":
                state["autoscale"] = not state["autoscale"]
            elif key == "r":
                if rec is None:
                    os.makedirs(session_dir, exist_ok=True)
                    name = p[1] if len(p) > 1 else time.strftime("%H%M%S")
                    rec = FileCollector(os.path.join(session_dir, f"live_{name}.csv"))
                    link.add_collector(rec)
                    print(f"  recording to {rec.path}")
                else:
                    link.remove_collector(rec)
                    rec.close()
                    print(f"  wrote {rec.path} ({rec.n} samples)")
                    rec = None
            else:
                print("  /f /z /w <s> /p /r [name] /q")
        else:
            try:
                okk, line = link.cmd(cmd, check=False)
            except (FirmwareError, SafetyError) as exc:
                print(f"  {exc}")


# ======================================================================= main
def main():
    ap = argparse.ArgumentParser(description="STM noise / crosstalk host",
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("mode", nargs="?", choices=["live", "run"], default="live")
    ap.add_argument("--port", help="e.g. COM5 or /dev/ttyACM0")
    ap.add_argument("--session", help="session folder (default: new session_<date>_<time>)")
    ap.add_argument("--steps", help="comma list of steps to run (default: all), e.g. B1,E1-ZPX")
    ap.add_argument("--quick", action="store_true", help="~4x shorter records for a dry run")
    ap.add_argument("--window", type=float, default=4.0, help="plot window in seconds")
    ap.add_argument("--noplot", action="store_true", help="no live plot during 'run'")
    ap.add_argument("--list", action="store_true", help="list the steps and exit")
    args = ap.parse_args()

    if args.list:
        for sid, title, _ in STEPS:
            print(f"  {sid:9s} {title}")
        return
    if not args.port:
        ap.error("--port is required")
    global serial
    if args.port.upper() == "SIM":                    # dry run without hardware
        import teensy_simulation
        serial = type("serial", (), {"Serial": teensy_simulation.SimTeensy})
    elif serial is None:
        sys.exit("pip install pyserial")

    session = args.session or time.strftime("session_%Y%m%d_%H%M%S")
    link = Link(args.port)
    link.start()
    time.sleep(1.5)

    try:
        if args.mode == "live":
            import matplotlib.pyplot as plt
            link.cmd("stream 1", check=False)
            fig, state, anim = make_plot(link, args.window)
            threading.Thread(target=live_console, args=(link, state, session), daemon=True).start()
            print("live mode: type Teensy commands ('p 1' to power on, 'h' for help), /q to quit")
            plt.show()
        else:
            steps = [s[0] for s in STEPS] if not args.steps else [s.strip() for s in args.steps.split(",")]
            unknown = [s for s in steps if s not in [x[0] for x in STEPS]]
            if unknown:
                sys.exit(f"unknown steps: {unknown}; use --list")
            proc = Procedure(link, session, quick=args.quick)
            done = threading.Event()
            if args.noplot:
                run_procedure(proc, steps, done)
            else:
                import matplotlib.pyplot as plt
                th = threading.Thread(target=run_procedure, args=(proc, steps, done), daemon=True)
                th.start()
                fig, state, anim = make_plot(link, args.window, done)
                plt.show()
                done.wait()
    finally:
        try:
            link.cmd("zero", check=False)
        except Exception:
            pass
        link.close()


if __name__ == "__main__":
    main()
