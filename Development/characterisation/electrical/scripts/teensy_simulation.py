"""
Simulated Teensy running ADC_DAC.ino (Development/firmware/electrical/), for dry runs without hardware:

    python noise_xtalk_host.py --port SIM run --quick --noplot

It speaks the same serial protocol, enforces the same safety rules as the
firmware (ported checkConfig, so a command the real firmware would refuse is
refused here too and listed in REFUSED), and generates data from a simple
model: node gains, the 530 Hz / 0.88 Hz drive filters, the TIA pole, 3.5 uV
white ADC noise and the "true" couplings in C_TRUE. Running the analysis on a
simulated session should return those couplings.
"""
import math, os, threading, time, queue, random, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import analysis as ana

CH = "XYZB"
FS = {"X": 10, "Y": 10, "Z": 10, "B": 2.5}
NODES = ["NONE", "SHORT", "ZPX", "ZMX", "ZPY", "ZMY", "BIAS", "TIA"]
K = {n: {c: 0.0 for c in CH} for n in NODES}
for n, d in ana.NODE_K.items():
    K[n].update(d)
OSRS = [64, 128, 256, 512, 1024, 2048, 4096, 8192, 16384, 32768]

# "true" hardware used to generate data
GAIN = {"ZPX": 0.998, "ZMX": 0.997, "ZPY": 0.999, "ZMY": 0.996, "BIAS": 0.571}
C_TRUE = {"Z": -0.80e-12, "X": 0.05e-12, "Y": -0.03e-12, "B": 0.30e-12}
SIGN = -1
REFUSED = []
COMMANDS = []            # every line the host sent, for replay into the firmware test

# ---------------------------------------------------------------- physics monitor
# Independent of the host's check_config: raw limits as given for the boards.
RAW = {"rx_cm": (-2.5, 5.0), "rx_diff": (-5.0, 5.0), "adc_diff": (-2.5, 2.5),
       "adc_pin": (-0.3, 5.3)}
MARGIN = {k: float("inf") for k in RAW}     # smallest distance to a limit seen
WORST = {k: None for k in RAW}
VIOLATIONS = []


def monitor(rx_p, rx_n, adc_diff, where):
    """rx_p / rx_n: receiver input pin voltages; adc_diff: LT1994 output diff."""
    vals = {"rx_cm": [0.5 * (rx_p + rx_n)], "rx_diff": [rx_p - rx_n],
            "adc_diff": [adc_diff], "adc_pin": [2.5 + 0.5 * adc_diff, 2.5 - 0.5 * adc_diff]}
    for k, xs in vals.items():
        lo, hi = RAW[k]
        for x in xs:
            m = min(x - lo, hi - x)
            if m < MARGIN[k]:
                MARGIN[k] = m
                WORST[k] = (x, where)
            if m < 0:
                VIOLATIONS.append((k, x, where))


class SimTeensy:
    def __init__(self, *a, **k):
        self.out = queue.Queue()
        self.buf = b""
        self.pwr = False
        self.node = "NONE"
        self.ver = False
        self.osr = 128
        self.spi = 0
        self.dc = {c: 0.0 for c in CH}
        self.dcnow = {c: 0.0 for c in CH}
        self.waves = {}
        self.t0 = time.time()
        self.lock = threading.Lock()
        self.running = True
        threading.Thread(target=self._gen, daemon=True).start()

    def now_us(self):
        return int((time.time() - self.t0) * 1e6)

    def p(self, s):
        self._put((s + "\n").encode())

    THROTTLE = None        # bytes/s; emulates a host that reads slower than the stream

    def _put(self, data):
        self.out.put(data)

    # ---- serial API (same calls as pyserial: in_waiting, read, write)
    @property
    def in_waiting(self):
        return len(getattr(self, "_pend", b"")) + 27 * self.out.qsize()

    def read(self, n=1):
        if self.THROTTLE:
            now = time.time()
            last = getattr(self, "_tlast", now)
            self._tok = min(getattr(self, "_tok", 0.0) + (now - last) * self.THROTTLE, 65536.0)
            self._tlast = now
            if self._tok < 64:
                time.sleep(0.005)
                return b""
            n = min(n, int(self._tok))
        data = bytearray(getattr(self, "_pend", b""))
        if not data:
            try:
                data += self.out.get(timeout=0.2)
            except queue.Empty:
                return b""
        while len(data) < n:
            try:
                data += self.out.get_nowait()
            except queue.Empty:
                break
        self._pend = bytes(data[n:])
        out = bytes(data[:n])
        if self.THROTTLE:
            self._tok -= len(out)
        return out

    def write(self, data):
        self.buf += data
        while b"\n" in self.buf:
            line, self.buf = self.buf.split(b"\n", 1)
            self.handle(line.decode().strip())

    def close(self):
        self.running = False

    # ---- signal generation
    def vch(self, c, t):
        v = self.dcnow[c]
        dv = 0.0
        w = self.waves.get(c)
        if w and t >= w["t0"]:
            fr = ((t - w["t0"]) * w["f"]) % 1.0
            if w["type"] == "sin":
                v += w["amp"] * math.sin(2 * math.pi * fr)
                dv += w["amp"] * 2 * math.pi * w["f"] * math.cos(2 * math.pi * fr)
            else:
                v += w["amp"] * (4 * fr if fr < .25 else (2 - 4 * fr if fr < .75 else 4 * fr - 4))
                dv += w["amp"] * 4 * w["f"] * (1 if (fr < .25 or fr >= .75) else -1)
        return v, dv

    def _gen(self):
        last = time.time()
        while self.running:
            time.sleep(0.01)
            if not self.pwr:
                last = time.time(); continue
            now = time.time()
            rate = ana.OSR_RATE[self.osr]
            n = int((now - last) * rate)
            if n <= 0:
                continue
            with self.lock:
                for c in CH:                       # instant DC moves
                    self.dcnow[c] = self.dc[c]
                for i in range(n):
                    t = last + (i + 1) / rate
                    tr = t - self.t0
                    v_pin = None
                    if self.node in GAIN:
                        v = 0.0
                        for c in CH:
                            if K[self.node][c] == 0:
                                continue
                            v += K[self.node][c] * self.dcnow[c]
                            w = self.waves.get(c)
                            if w and tr >= w["t0"]:
                                x = 2 * math.pi * w["f"] * (tr - w["t0"])
                                h = ana.h_model("BIAS" if c == "B" else "ZPX", w["f"])
                                v += K[self.node][c] * (w["amp"] * h * complex(math.sin(x), -math.cos(x))).real
                        lam = 0.571 if self.node == "BIAS" else 1.0     # 3k series into the LT1994
                        v_pin = v * lam
                        v *= GAIN[self.node]
                        monitor(v_pin, 0.0, v, f"sample node={self.node}")
                    elif self.node == "TIA":
                        v = 0.0
                        for c in CH:
                            w = self.waves.get(c)
                            if not w or tr < w["t0"]:
                                continue
                            x = 2 * math.pi * w["f"] * (tr - w["t0"])
                            if w["type"] == "sin":   # exact steady state incl. the TIA pole
                                ph = SIGN * (-ana.z_tia(w["f"])) * C_TRUE[c] * 2 * math.pi * w["f"] * w["amp"]
                                if c == "B":
                                    ph *= ana.h_model("BIAS", w["f"])
                                elif c in "XYZ":
                                    ph *= ana.h_model("ZPX", w["f"])
                                v += (ph * complex(math.cos(x), math.sin(x))).real
                            else:
                                v += SIGN * (-ana.RF) * C_TRUE[c] * self.vch(c, tr)[1]
                    else:
                        v = 0.0
                    if self.node == "TIA":            # first LT1994: VOCM 0, diff = TIA output
                        monitor(0.5 * v, -0.5 * v, v, "sample node=TIA")
                    v += random.gauss(0, 3.5e-6)
                    code = int(round(v / ana.VLSB))
                    self._put(f"D {int(tr * 1e6)} {code} 0\n".encode())
            last += n / rate

    # ---- safety: same rules as the firmware's checkConfig
    def check(self, dc, amp):
        import noise_xtalk_host as host
        bad = host.check_config(self.node, self.ver, dc, amp)
        if bad:
            return bad[0]
        self.envelope(dc, amp)
        return None

    def envelope(self, dc, amp):
        """Worst case of an accepted state at the wired node (true K table)."""
        if self.node in GAIN:
            k = K[self.node]
            vdc = sum(k[c] * dc[c] for c in CH)
            vac = sum(abs(k[c]) * amp[c] for c in CH)
            lam = 0.571 if self.node == "BIAS" else 1.0
            for v in (vdc - vac, vdc + vac):
                monitor(v * lam, 0.0, v * GAIN[self.node], f"envelope node={self.node} dc={dc} amp={amp}")
        elif self.node in ("NONE", "SHORT"):
            # wiring unknown: any of the five outputs could be on the receiver
            for n in GAIN:
                k = K[n]
                vdc = sum(k[c] * dc[c] for c in CH)
                vac = sum(abs(k[c]) * amp[c] for c in CH)
                for v in (vdc - vac, vdc + vac):
                    monitor(v, 0.0, v, f"envelope node={self.node} (as {n})")

    def _old_check(self, dc, amp):
        for c in CH:
            if abs(dc[c]) + amp[c] > FS[c] + 1e-4:
                return "DAC range"
        for n in ("ZPX", "ZMX", "ZPY", "ZMY"):
            vdc = sum(K[n][c] * dc[c] for c in CH); vac = sum(abs(K[n][c]) * amp[c] for c in CH)
            if abs(vdc) + vac > 13.0:
                return f"piezo {n}"
        if self.node in ("ZPX", "ZMX", "ZPY", "ZMY", "BIAS"):
            for c in CH:
                if K[self.node][c] == 0 and abs(dc[c]) + amp[c] > 2.4 + 1e-4:
                    return f"channel {c} not in node"
            s = sum(abs(K[self.node][c]) * (abs(dc[c]) + amp[c]) for c in CH)
            vdc = sum(K[self.node][c] * dc[c] for c in CH); vac = sum(abs(K[self.node][c]) * amp[c] for c in CH)
            worst = abs(vdc) + vac if self.ver else s
            if worst > 2.4 + 1e-4:
                return f"node {self.node} {worst:.3f}"
        if self.node == "TIA":
            if abs(dc["Z"]) + amp["Z"] > 2.0 + 1e-4: return "TIA Z"
            if abs(dc["B"]) + amp["B"] > 2.4 + 1e-4: return "TIA B"
        return None

    def amps(self):
        return {c: (self.waves[c]["amp"] if c in self.waves else 0.0) for c in CH}

    def refuse(self, line, why):
        REFUSED.append((line, why))
        self.p(f"! {why}")

    def handle(self, line):
        COMMANDS.append(line)
        tok = line.split()
        if not tok: return
        v = tok[0].lower()
        with self.lock:
            if v == "?":
                st = (f"S {self.now_us()} pwr={int(self.pwr)} node={self.node} ver={int(self.ver)} osr={self.osr} "
                      f"idle={int(not self.waves)} spi={self.spi} upd=20000.0 slew=10.000 "
                      + " ".join(f"{c}={self.dc[c]:.5f}" for c in CH) + " "
                      + " ".join(f"a{c}={self.amps()[c]:.5f}" for c in CH)
                      + f" rate={ana.OSR_RATE[self.osr]:.1f} drops=0 pd=0 fault=0")
                self.p(st); self.p("# ok ?"); return
            if v in ("stream", "h"): self.p(f"# ok {v}"); return
            if v == "mark": self.p(f"E {self.now_us()} " + " ".join(tok[1:])); self.p("# ok mark"); return
            if v == "osr": self.osr = int(tok[1]); self.p("# ok osr"); return
            if v == "p":
                self.pwr = tok[1] == "1"
                if not self.pwr: self.node = "NONE"; self.waves = {}; self.dc = {c: 0.0 for c in CH}
                self.p("# ok p"); return
            if not self.pwr: self.refuse(line, "power off"); return
            if v == "node":
                if self.waves or any(self.dc.values()): self.refuse(line, "not zero"); return
                self.node = tok[1].upper(); self.ver = False; self.p("# ok node"); return
            if v == "verify": self.ver = True; self.p("# ok verify"); return
            if v in ("dc", "set"):
                new = dict(self.dc)
                if v == "dc": new[tok[1].upper()] = float(tok[2])
                else:
                    for t in tok[1:]:
                        a, b = t.split("="); new[a.upper()] = float(b)
                why = self.check(new, self.amps()) or self.check(self.dc, self.amps())
                if why: self.refuse(line, why); return
                self.dc = new; self.p(f"# ok {v}"); return
            if v in ("sin", "tri"):
                c = tok[1].upper(); A = float(tok[2]); f = float(tok[3])
                if c in self.waves: self.refuse(line, "running"); return
                a = self.amps(); a[c] = A
                why = self.check(self.dc, a)
                if why: self.refuse(line, why); return
                t0 = time.time() - self.t0 + 0.002
                self.waves[c] = {"type": v, "amp": A, "f": f, "t0": t0}
                self.p(f"M {self.now_us()} wave ch={c} type={v} amp={A:.6f} f={f:.9f} t0_us={t0 * 1e6:.3f} dc={self.dc[c]:.5f}")
                self.p(f"# ok {v}"); return
            if v == "stop":
                if tok[1].lower() == "all": self.waves = {}
                else: self.waves.pop(tok[1].upper(), None)
                self.p("# ok stop"); return
            if v == "zero":
                self.waves = {}; self.dc = {c: 0.0 for c in CH}; self.p("# ok zero"); return
            if v == "spi": self.spi = int(tok[1]); self.p("# ok spi"); return
            self.refuse(line, "unknown")
