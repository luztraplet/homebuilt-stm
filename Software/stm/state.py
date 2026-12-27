"""
Shared, thread-safe instrument state. The reader thread (link.py) writes, the GUI
and the plot windows read.
"""

import threading
import time
from collections import deque

import numpy as np

from . import protocol as P


class Ring:
    """Fixed-size multi-column sample buffer; copying the visible window is cheap."""

    def __init__(self, cap=1 << 18, ncols=2):
        self.cap = cap
        self.data = np.zeros((cap, ncols))
        self.n = 0

    def append(self, row):
        self.data[self.n % self.cap] = row
        self.n += 1

    def last(self, m=None):
        cnt = min(self.n, self.cap) if m is None else min(m, self.n, self.cap)
        idx = np.arange(self.n - cnt, self.n) % self.cap
        return self.data[idx]


class ScanData:
    """One image being assembled from P lines: forward (z, i) and backward (z_b, i_b) pass, both indexed in
    forward pixel order, so z[n] and z_b[n] are the same line scanned both ways. Serpentine (raster 2) puts every
    line in z, i whatever its direction; serpentine and flyback (raster 3) leave z_b, i_b empty."""

    def __init__(self, params):
        self.params = dict(params)
        self.nx = int(params["nx"])
        self.ny = int(params["ny"])
        self.size_V = float(params.get("size", 1.0))
        self.mode = int(params.get("mode", 0))
        self.repeat = bool(int(params.get("repeat", 0)))
        # scan_raster (P.SCAN_RASTERS); scans from before protocol 3 only have 'repeat'
        self.raster = int(params.get("raster", 1 if self.repeat else 0))
        self.z = np.full((self.ny, self.nx), np.nan)
        self.i = np.full((self.ny, self.nx), np.nan)
        self.z_b = np.full((self.ny, self.nx), np.nan)
        self.i_b = np.full((self.ny, self.nx), np.nan)
        self.lines_done = 0
        self.last_line = -1
        self.t_start = time.time()
        self.t_end = None
        self.finished = False
        self.partial = False
        self.end_reason = ""               # done, stopped, trip, lost, guard (scan_done)
        self.end_info = {}                 # where it ended, the fault current
        self.holds = 0                     # edge-guard holds so far
        self.gaps = 0                      # pixels that arrived out of order

    def add(self, pix):
        if not (0 <= pix.line < self.ny and 0 <= pix.px < self.nx):
            return False
        if getattr(pix, "dir", 0) and self.raster != 2:   # serpentine: every line once, all in the main image
            self.z_b[pix.line, pix.px] = pix.z
            self.i_b[pix.line, pix.px] = pix.i_pA
        else:
            self.z[pix.line, pix.px] = pix.z
            self.i[pix.line, pix.px] = pix.i_pA
        self.last_line = max(self.last_line, pix.line)
        return True

    def eta_s(self):
        if self.lines_done <= 0 or self.finished:
            return 0.0
        el = time.time() - self.t_start
        return el / self.lines_done * (self.ny - self.lines_done)


class State:
    def __init__(self, autosave=False, data_root=None, gsf_on_finish=True, nm_per_V=P.NM_PER_V, nm_per_V_lat=None,
                 imax=None, snapshot_fn=None, lowpass_sigma=1.0):
        self.lock = threading.RLock()
        self.ring = Ring(1 << 18, 6)               # t_s, I, err, X, Y, Z
        self.t0_us = None
        self.last_T = None
        self.sys_state = "OFF"
        self.flags = 0
        self.status = {}
        self.status_time = None
        self.fault = None
        self.log = deque(maxlen=5000)
        self.log_n = 0                             # total lines ever logged (readers track what they saw)
        self.events = deque(maxlen=5000)           # (t_s, name, data)
        self.param_events = deque(maxlen=500)      # (t_s, name, value): every parameter change the firmware accepted
        self.n_T = 0
        # largest |I| seen since the program started (kept across reconnects): i_pA, sat, wall time, context
        self.imax = imax if imax is not None else {"i_pA": 0.0, "sat": False, "time": None, "context": ""}
        self.snapshot_fn = snapshot_fn             # () -> dict of every setting (the GUI's settings_snapshot); scans store it
        self.lowpass_sigma = lowpass_sigma         # Gaussian sigma (px) of the low-pass figure written with every scan
        self.nm_per_V = nm_per_V                   # Z constant (provisional until calibrated)
        self.nm_per_V_lat = P.NM_PER_V_LAT if nm_per_V_lat is None else nm_per_V_lat     # X and Y constant
        # approach bookkeeping
        self.steps = []                            # (t_s, n, total): forward moves only
        self.unit_hist = []                        # (t_s, units since home) after every change: step, stepback, home, unload
        self.ramps = []                            # (step_no, i_pA, z_V)
        self.units_since_home = 0                  # PC-side copy of the firmware counter
        self.detected = None
        self.tunneling = False
        self.approach_end = None
        self.approach_n = 0                        # approaches ended so far (the alarm watches this)
        self.approach_info = None                  # the last approach: reason, fail, steps, start/end time and settings
        self._steps_at_start = 0
        self.det_peaks = []                        # (t, what, i_pA, z_V, sat): overshoot after each detection
        self.speedtests = []                       # approach speed test trials: dict(v, zd, i_det, z0, sat, ipk, pk_sat, end)
        self.speedtest_end = None
        # decay
        self._decay_rows = None
        self.decays = []                           # completed: dict(t, z, i, flags, start, end)
        self._decay_start = None
        # I-V sweeps and raw streams: every sample between *_start and *_end (see _capture_*)
        self._caps = {}                            # name -> dict(rows, start, legs)
        self.ivs = []                              # completed: dict(t, z, i, flags, start, legs, end)
        self.spectra = []                          # completed raw streams: dict(t, z, i, flags, start, end)
        # scan
        self.scan = None
        self.autosave = autosave
        self.gsf_on_finish = gsf_on_finish
        self.data_root = data_root
        self.writer = None
        self.last_scan_dir = None
        self.calib = None                          # last setpoint-step calibration result (dict)
        self.speedtest_result = None               # last approach speed test (calib.run_speed_test)
        self.calib_live = None                     # setpoint-step test running: start time and switch times
        self.loop_tune_live = None                 # loop tuning test: the gain settings done so far
        self.loop_tune_meta = None
        self.loop_tune_result = None               # last loop tuning test (calib.run_loop_tune)
        self.iv_pre = None                         # Z drift (V/s) and decay constant measured just before the next I-V sweep
        self.stepcal_nm = 200.0                    # nominal nm per unit of the running step test
        self.stepcal_drift = None                  # closed-loop Z drift (V/s) just before the step test (GUI)
        self.stepcal = []                          # contacts of the last stepcal run: dict(k, zc or None, t, i)
        self.stepcal_end = None
        self.stepcal_max = 0
        self.poll_now = False                      # ask the GUI for an immediate status poll (home counter changed)
        self.calib_busy = False
        self.listeners = []                        # callables(name, data, t_s)

    def reset(self):
        """Forget everything from the previous connection (called before a new link starts)."""
        keep = dict(autosave=self.autosave, data_root=self.data_root, gsf_on_finish=self.gsf_on_finish,
                    nm_per_V=self.nm_per_V, nm_per_V_lat=self.nm_per_V_lat, imax=self.imax,
                    snapshot_fn=self.snapshot_fn, lowpass_sigma=self.lowpass_sigma)
        listeners = list(self.listeners)
        self.__init__(**keep)
        self.listeners = listeners

    # ------------------------------------------------------------ helpers
    def t_rel(self, t_us):
        if self.t0_us is None:
            self.t0_us = t_us
        return (t_us - self.t0_us) * 1e-6

    def add_log(self, text):
        with self.lock:
            self.log.append(f"{time.strftime('%H:%M:%S')} {text}")
            self.log_n += 1

    def note_current(self, i_pA, sat=False, context=None):
        """Tip protection bookkeeping: remember the largest |I| of the session (saturation counts as the full scale)."""
        a = P.ADC_FS_PA if sat else abs(float(i_pA))
        m = self.imax
        if a > m["i_pA"] or (sat and not m["sat"]):
            m.update({"i_pA": max(a, m["i_pA"]), "sat": bool(sat or m["sat"]), "time": time.strftime("%H:%M:%S"),
                      "context": context or self.sys_state})

    def approach_steps(self):
        """Forward coarse moves of the running (or last) approach."""
        return max(0, len(self.steps) - self._steps_at_start)

    # ------------------------------------------------------------ telemetry
    def add_telemetry(self, tel):
        with self.lock:
            t = self.t_rel(tel.t_us)
            self.ring.append((t, tel.i_pA, tel.err_pA, tel.x, tel.y, tel.z))
            self.last_T = tel
            self.sys_state = tel.state
            self.flags = tel.flags
            self.n_T += 1
            self.note_current(tel.i_pA, bool(tel.flags & P.FLAG_OVERRANGE))
            if self._decay_rows is not None:
                self._decay_rows.append((t, tel.z, tel.i_pA, tel.flags))
            for cap in self._caps.values():
                cap["rows"].append((t, tel.z, tel.i_pA, tel.flags))

    def snapshot(self, m=None):
        """Copy of the last m telemetry rows: columns t, I, err, X, Y, Z."""
        with self.lock:
            return self.ring.last(m).copy()

    # ------------------------------------------------------------ status
    def set_status(self, st):
        with self.lock:
            self.status = dict(st.data)
            self.status_time = time.time()       # wall clock of the last status line (settings snapshots)
            if "state" in st.data:
                self.sys_state = st.data["state"]
            if "home" in st.data:
                try:
                    self.units_since_home = int(st.data["home"])
                except ValueError:
                    pass
            if "ipk" in st.data:                   # per-sample peak since the last status line (protocol 2)
                try:
                    self.note_current(float(st.data["ipk"]), st.data.get("ipksat") == "1")
                except ValueError:
                    pass

    def set_fault(self, text):
        with self.lock:
            self.fault = text
            self.add_log(f"FAULT {text}")

    # ------------------------------------------------------------ pixels
    def add_pixel(self, pix):
        with self.lock:
            if self.scan is None:
                return
            if self.scan.add(pix) and self.writer is not None:
                self.writer.add_pixel(pix.line, pix.px, pix.z, pix.i_pA, getattr(pix, "dir", 0))

    # ------------------------------------------------------------ events
    def add_event(self, ev):
        with self.lock:
            t = self.t_rel(ev.t_us)
            self.events.append((t, ev.name, ev.data))
            handler = getattr(self, "_ev_" + ev.name, None)
            if handler:
                handler(t, ev.data)
            listeners = list(self.listeners)
        for fn in listeners:
            try:
                fn(ev.name, ev.data, t)
            except Exception as exc:                  # a listener must not kill the reader thread
                print(f"listener error: {exc}")

    @staticmethod
    def _f(d, k, default=0.0):
        try:
            return float(d.get(k, default))
        except ValueError:
            return default

    def _ev_stepcal_start(self, t, d):
        self.stepcal = []
        self.stepcal_end = None
        self.stepcal_max = int(self._f(d, "max"))

    def _ev_stepcal(self, t, d):
        zc = None if d.get("zc") == "none" else self._f(d, "zc")
        self.stepcal.append({"k": int(self._f(d, "k")), "zc": zc, "t": t, "i": self._f(d, "i"),
                             "dir": d.get("dir", "r"), "sat": int(self._f(d, "sat"))})
        if zc is not None:
            self.note_current(self._f(d, "i"), d.get("sat") == "1", "step test")

    def _ev_stepcal_end(self, t, d):
        self.stepcal_end = d.get("reason", "")
        self.poll_now = True

    def _ev_param(self, t, d):
        self.param_events.append((t, d.get("name", ""), self._f(d, "value")))
        if d.get("name") and "value" in d:          # the status copy follows every accepted change at once
            self.status[d["name"]] = d["value"]

    def _ev_power_off(self, t, d):
        self.tunneling = False

    def _ev_step(self, t, d):
        n = int(self._f(d, "n"))
        total = int(self._f(d, "total"))
        self.steps.append((t, n, total))
        self.units_since_home = total
        self._hist(t, total)

    def _hist(self, t, total):
        self.unit_hist.append((t, total))
        del self.unit_hist[:-5000]

    def _ev_stepback(self, t, d):
        self.units_since_home = int(self._f(d, "total"))
        self._hist(t, self.units_since_home)

    def _ev_home(self, t, d):
        self.units_since_home = 0
        self._hist(t, 0)

    def _ev_approach_start(self, t, d):
        self.ramps = []
        self.detected = None
        self.tunneling = False
        self.approach_end = None
        self._steps_at_start = len(self.steps)
        self.approach_info = {"start_t": t, "start_wall": time.strftime("%Y-%m-%d %H:%M:%S"), "start": dict(d),
                              "start_steps": len(self.steps)}

    def _ev_ramp_peak(self, t, d):
        self.ramps.append((self.approach_steps(), self._f(d, "i"), self._f(d, "z")))
        self.note_current(self._f(d, "i"), False, "approach ramp")

    def _ev_detected(self, t, d):
        self.detected = {"t": t, "z": self._f(d, "z"), "i": self._f(d, "i"),
                         "sat": int(self._f(d, "sat"))}
        self.note_current(self._f(d, "i"), self.detected["sat"] == 1, "detection")

    def _ev_det_peak(self, t, d):
        what = d.get("what", "")
        i, sat = self._f(d, "i"), int(self._f(d, "sat"))
        self.det_peaks.append((t, what, i, self._f(d, "z"), sat))
        del self.det_peaks[:-2000]
        self.note_current(i, sat == 1, f"overshoot ({what})")
        if what == "speedtest" and self.speedtests and self.speedtests[-1].get("ipk") is None:
            self.speedtests[-1].update({"ipk": i, "pk_sat": sat})
        if what == "approach" and self.detected is not None:
            self.detected["ipk"] = i

    def _ev_tunneling(self, t, d):
        self.tunneling = True

    def _approach_done(self, t, d, fail):
        self.approach_end = d.get("reason", "fail" if fail else "")
        info = self.approach_info or {}
        steps = int(self._f(d, "steps", self.approach_steps()))
        info.update({"end_t": t, "end_wall": time.strftime("%Y-%m-%d %H:%M:%S"), "reason": self.approach_end,
                     "fail": fail, "steps": steps, "detected": self.detected})
        self.approach_info = info
        self.approach_n += 1

    def _ev_approach_end(self, t, d):
        self._approach_done(t, d, False)

    def _ev_approach_fail(self, t, d):
        self._approach_done(t, d, True)

    # ---- approach speed test (one trial per firmware command)
    def _ev_speedtest_start(self, t, d):
        self.speedtest_end = None

    def _ev_speedtest(self, t, d):
        self.speedtests.append({"t": t, "v": self._f(d, "v"), "zd": self._f(d, "zd"), "i_det": self._f(d, "i"),
                                "z0": self._f(d, "z0"), "sat": int(self._f(d, "sat")), "ipk": None, "pk_sat": 0,
                                "end": None})

    def _ev_speedtest_end(self, t, d):
        self.speedtest_end = d.get("reason", "")
        if self.speedtests and self.speedtests[-1]["end"] is None:
            self.speedtests[-1]["end"] = self.speedtest_end

    def _ev_unload_done(self, t, d):
        self.units_since_home = 0
        self._hist(t, 0)
        self.tunneling = False
        self.poll_now = True

    def _ev_fault(self, t, d):
        self.fault = " ".join(f"{k}={v}" for k, v in d.items()) or "fault"
        self.tunneling = False

    def _ev_decay_start(self, t, d):
        self._decay_rows = []
        self._decay_start = {"z0": self._f(d, "z0"), "i0": self._f(d, "i0"), "t": t}

    def _ev_decay_end(self, t, d):
        rows = np.array(self._decay_rows or []).reshape(-1, 4)
        self._decay_rows = None
        self.decays.append({"t": rows[:, 0], "z": rows[:, 1], "i": rows[:, 2],
                            "flags": rows[:, 3].astype(int), "start": self._decay_start,
                            "end": dict(d)})

    # ---- I-V sweep and raw stream: the same capture as the decay
    def _capture_start(self, name, t, d):
        start = {k: (self._num(v) if k != "state" else v) for k, v in d.items()}
        start["t"] = t
        self._caps[name] = {"rows": [], "start": start, "legs": []}

    def _capture_end(self, name, t, d):
        cap = self._caps.pop(name, None)
        if cap is None:
            return None
        rows = np.array(cap["rows"] or []).reshape(-1, 4)
        return {"t": rows[:, 0], "z": rows[:, 1], "i": rows[:, 2], "flags": rows[:, 3].astype(int),
                "start": cap["start"], "legs": cap["legs"], "end": dict(d), "t_end": t}

    def _ev_iv_start(self, t, d):
        self._capture_start("iv", t, d)

    def _ev_iv_leg(self, t, d):
        if "iv" in self._caps:
            self._caps["iv"]["legs"].append({"t": t, "dir": d.get("dir", ""), "b": self._f(d, "b"), "rate": self._f(d, "rate")})

    def _ev_iv_ref(self, t, d):
        if "iv" in self._caps:
            self._caps["iv"].setdefault("refs", []).append({"t": t, "b": self._f(d, "b"), "i": self._f(d, "i"),
                                                            "ratio": self._f(d, "ratio")})

    def _ev_iv_end(self, t, d):
        refs = self._caps.get("iv", {}).get("refs", [])
        res = self._capture_end("iv", t, d)
        if res is not None:
            res["pre"] = self.iv_pre               # Z drift and decay constant measured just before (GUI)
            res["refs"] = refs                     # current each time the bias passed the old bias
            self.ivs.append(res)

    def _ev_stream_start(self, t, d):
        self._capture_start("stream", t, d)

    def _ev_stream_end(self, t, d):
        res = self._capture_end("stream", t, d)
        if res is not None:
            self.spectra.append(res)

    # ---- scan
    def _ev_scan_start(self, t, d):
        params = {k: self._num(v) for k, v in d.items()}
        params.setdefault("nx", 0)
        if not params["nx"] or not params.get("ny"):
            return
        self.scan = ScanData(params)
        self.writer = None
        if self.autosave:
            from .export import ScanWriter
            snap = None
            if self.snapshot_fn is not None:
                try:
                    snap = self.snapshot_fn()
                except Exception as exc:                  # a settings dump must never stop the scan
                    snap = {"error": f"settings snapshot failed: {exc}"}
            self.writer = ScanWriter(params, root=self.data_root, nm_per_V=self.nm_per_V, nm_per_V_lat=self.nm_per_V_lat,
                                     settings=snap, lowpass_sigma=self.lowpass_sigma)

    def _ev_line_done(self, t, d):
        if self.scan is not None:
            self.scan.lines_done = max(self.scan.lines_done, int(self._f(d, "n")))
            if "holds" in d:
                self.scan.holds = int(self._f(d, "holds"))
        if self.writer is not None:
            self.writer.end_line()

    def _ev_scan_done(self, t, d):
        sc = self.scan
        if sc is None:
            return
        sc.finished = True
        sc.t_end = time.time()
        sc.partial = d.get("reason", "done") != "done"
        sc.end_reason = d.get("reason", "done")
        sc.end_info = {k: self._num(v) for k, v in d.items() if k != "reason"}
        if "holds" in d:
            sc.holds = int(self._f(d, "holds"))
        if self.writer is not None:
            try:
                self.last_scan_dir = self.writer.finalize(sc.z, sc.i, partial=sc.partial, gsf=self.gsf_on_finish,
                                                          z_b=sc.z_b, i_b=sc.i_b,
                                                          end={"end_reason": sc.end_reason, **sc.end_info})
            finally:
                self.writer = None

    @staticmethod
    def _num(v):
        try:
            f = float(v)
            return int(f) if f == int(f) and "." not in v and "e" not in v.lower() else f
        except ValueError:
            return v
