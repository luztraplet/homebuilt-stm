"""
Plot windows. Each plot is a matplotlib figure embedded in its own Tk Toplevel, so every
window can be resized and rearranged freely. Nothing opens by default; PlotManager.open(name)
creates a window (or raises it if it is already open). A single Tk after() timer, owned by
the control window, calls update() on every open plot.

Keys (click into a plot window first; its toolbar has a Keys button that lists the keys of that window, KEY_HELP):
f freeze/unfreeze, a autoscale, w cycle the time window, z zero the offset (time plots), l plane levelling,
m line levelling, b backward pass, g log colouring of the current (scan images).
"""

import time
import tkinter as tk

import numpy as np
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
from matplotlib.figure import Figure

from . import analysis as A
from . import model as M
from . import protocol as P
from .widgets import Tooltip

WINDOWS_S = [2, 5, 10, 30, 60, 120]

# What each key does; every window class lists the keys that work in it (PlotWindow.keys).
KEY_HELP = {
    "f": "freeze / unfreeze: the plot stops updating (data keep coming in), so you can look at or zoom into a moment",
    "a": "autoscale on / off: off keeps the axes where they are (e.g. after zooming with the toolbar)",
    "w": "time window: 2, 5, 10, 30, 60, 120 s, then back to 2 s (the 'window (s)' field sets all plots at once)",
    "z": "zero the offset: subtract the present mean, so small changes around it become visible (display only; "
         "press again for a new zero)",
    "l": "plane levelling on / off: subtract a least-squares plane (sample tilt). Display only, the files stay raw",
    "m": "line levelling on / off: subtract the median of every line (drift between lines). Display only",
    "b": "show the backward pass of the same lines instead of the forward pass (and back)",
    "g": "log colouring on / off: the current image shows log10 |I|, so spikes at edges do not take up the colour "
         "range (current window only; display only)",
}


def minmax_decimate(t, y, buckets):
    """Keep the min and max of every bucket so spikes survive (from noise_xtalk_host.py)."""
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


def _f(x, nd=2):
    return f"{x:.{nd}f}"


class PlotWindow:
    name = "plot"
    title = "STM plot"
    figsize = (8.5, 4.2)

    keys = ("f", "a")             # keys that do something in this window (KEY_HELP)
    constrained = False           # False = tight layout (cheap and compact); the image plots use constrained for the colorbar
    geometry = "640x320"          # default window size, small so several plots fit on the screen

    def __init__(self, app):
        self.app = app
        self.state = app.state
        self.frozen = False
        self.autoscale = True
        self.window_s = app.window_s
        self.closed = False
        self.top = tk.Toplevel(app.root)
        self.top.title(f"STM: {self.title}")
        self.top.geometry(self.geometry)
        self.top.protocol("WM_DELETE_WINDOW", self.close)
        self.fig = Figure(figsize=self.figsize)
        if self.constrained:
            self.fig.set_layout_engine("constrained", w_pad=0.03, h_pad=0.03, hspace=0.02, wspace=0.02)
        else:
            self.fig.set_layout_engine("tight", pad=0.3, h_pad=0.2, w_pad=0.2)
        self._sig = None
        self.canvas = FigureCanvasTkAgg(self.fig, master=self.top)
        self.toolbar = NavigationToolbar2Tk(self.canvas, self.top, pack_toolbar=False)
        self.toolbar.pack(side=tk.BOTTOM, fill=tk.X)
        if type(self).export_data is not PlotWindow.export_data:     # windows with data to save get a button
            self.b_export = tk.Button(self.toolbar, text="Export", command=self.export)
            self.b_export.pack(side=tk.LEFT, padx=6)
        self.b_keys = tk.Button(self.toolbar, text="Keys", command=self.show_keys)
        self.b_keys.pack(side=tk.LEFT, padx=2)
        Tooltip(self.b_keys, self.keys_text())
        self._frozen_txt = self.fig.text(0.01, 0.99, "", color="#d62728", fontsize=10, fontweight="bold",
                                         va="top", ha="left")
        self.canvas.get_tk_widget().pack(side=tk.TOP, fill=tk.BOTH, expand=True)
        self.canvas.get_tk_widget().focus_set()
        self.top.bind("<Key>", self.on_key)
        self.build()
        self.canvas.draw_idle()

    # ---- to override
    def build(self):
        pass

    def refresh(self):
        pass

    def extra_key(self, k):
        pass

    def export_data(self):
        """(kind, tables, result) for the Export button, or None if there is nothing to save yet.
        tables: {name: {column: values}} (column names carry the unit) or {name: 2-D array}; result: the analysis."""
        return None

    export_folder = None        # None = a new <kind>_NNNN folder; the scan windows write into the scan folder

    def export(self):
        """Export button: the data behind the graph, the analysis, the settings of this moment and the figure."""
        try:
            self.canvas.draw()
        except tk.TclError:
            pass
        return self.app.export_plot(self.name)

    def trace_table(self):
        """The visible time window of the telemetry ring (what the time plots show)."""
        arr = self.state.snapshot(60000)
        if len(arr) < 2:
            return None, None
        w = arr[arr[:, 0] >= arr[-1, 0] - self.window_s]
        table = {"t_s": w[:, 0], "I_pA": w[:, 1], "err_pA": w[:, 2], "X_V": w[:, 3], "Y_V": w[:, 4], "Z_V": w[:, 5]}
        return table, w

    # ---- common
    def signature(self):
        s = self.state
        sc = s.scan
        return (s.n_T, len(s.steps), len(s.ramps), len(s.decays), len(s.ivs), len(s.spectra), s.units_since_home,
                (sc.last_line, sc.lines_done, sc.finished) if sc else None,
                self.window_s, self.autoscale, s.sys_state)

    def update(self):
        """Called by the control window's timer. Redraws only if the data changed and the window
        is visible; the draw is synchronous so the timer can adapt to the real drawing cost."""
        if self.closed or self.frozen:
            return
        try:
            if not self.top.winfo_viewable():
                return
        except tk.TclError:
            return
        sig = self.signature()
        if sig == self._sig:
            return
        self._sig = sig
        self.refresh()
        self.canvas.draw()

    def on_key(self, ev):
        self._sig = None
        k = ev.keysym
        if k == "f":
            self.frozen = not self.frozen
            self.set_suffix()
        elif k == "a":
            self.autoscale = not self.autoscale
        elif k == "w":
            i = WINDOWS_S.index(self.window_s) if self.window_s in WINDOWS_S else 2
            self.window_s = WINDOWS_S[(i + 1) % len(WINDOWS_S)]
        else:
            self.extra_key(k)

    def keys_text(self):
        return ("Keys in this window (click into the plot first):\n" +
                "\n".join(f"  {k}   {KEY_HELP[k]}" for k in self.keys))

    def show_keys(self):
        """The Keys button: the same list as its tooltip, in a small window that stays open."""
        w = tk.Toplevel(self.top)
        w.title(f"STM: keys of '{self.title}'")
        tk.Label(w, text=self.keys_text(), justify="left", padx=10, pady=8, wraplength=560).pack()
        tk.Button(w, text="Close", command=w.destroy).pack(pady=(0, 8))
        self.canvas.get_tk_widget().focus_set()
        return w

    def set_suffix(self):
        self.top.title(f"STM: {self.title}" + ("  [FROZEN - press f to unfreeze]" if self.frozen else ""))
        self._frozen_txt.set_text("FROZEN (press f)" if self.frozen else "")
        try:
            self.canvas.draw_idle()
        except tk.TclError:
            pass

    def set_window(self, seconds):
        self.window_s = max(0.2, float(seconds))

    def close(self):
        self.closed = True
        self.app.plots.pop(self.name, None)
        try:
            self.top.destroy()
        except tk.TclError:
            pass
        cb = getattr(self.app, "window_closed", None)          # a mode whose windows are all closed switches off
        if cb is not None:
            cb(self.name)


# ======================================================================= time series
class TimeSeriesPlot(PlotWindow):
    """Telemetry column vs live time. col: 1 I, 3 X, 4 Y, 5 Z (column 0 is time)."""
    keys = ("f", "a", "w", "z")
    geometry = "700x280"
    col = 1
    ylabel = ""
    unit = ""
    nm_axis = False
    scale = 1.0                 # plotted value = telemetry value * scale (the current plot shows nA)
    nm_const = "z"              # which calibration constant the nm axis uses: "z" or "lat"

    def build(self):
        self.ax = self.fig.add_subplot(111)
        (self.line,) = self.ax.plot([], [], lw=0.9)
        self.ax.set_xlabel("time (s)")
        self.ax.set_ylabel(self.ylabel)
        self.ax.grid(alpha=0.3)
        self.hlines = []
        self.offset = 0.0
        if self.nm_axis:
            def k():                    # read at draw time: a changed calibration applies at once
                return self.state.nm_per_V_lat if self.nm_const == "lat" else self.state.nm_per_V
            sec = self.ax.secondary_yaxis("right", functions=(lambda v: v * k(), lambda n: n / k()))
            sec.set_ylabel("nm (provisional)")

    def window_data(self):
        arr = self.state.snapshot(60000)
        if len(arr) < 2:
            return None
        t = arr[:, 0]
        sel = t >= t[-1] - self.window_s
        return arr[sel]

    def set_hlines(self, ys, **kw):
        for ln in self.hlines:
            ln.remove()
        self.hlines = [self.ax.axhline(y, **kw) for y in ys]

    def extra_key(self, k):
        if k == "z":
            arr = self.state.snapshot(200)
            self.offset = float(arr[:, self.col].mean() * self.scale) if len(arr) else 0.0

    def refresh(self):
        arr = self.window_data()
        if arr is None:
            return
        t, y = arr[:, 0], arr[:, self.col] * self.scale - self.offset
        td, yd = minmax_decimate(t, y, 1500)
        self.line.set_data(td, yd)
        self.ax.set_xlim(t[0], t[-1] + 0.02 * self.window_s)
        self.decorate(arr, y)
        if self.autoscale:
            lo, hi = float(y.min()), float(y.max())
            for v in self.include:                  # reference lines that must stay in view
                lo, hi = min(lo, v - self.offset), max(hi, v - self.offset)
            span = max(hi - lo, self.min_span)
            self.ax.set_ylim(lo - 0.1 * span, hi + 0.1 * span)

    include = ()
    min_span = 1e-3

    def export_data(self):
        table, w = self.trace_table()
        if table is None:
            return None
        res = {"window_s": self.window_s, "noise": A.noise_stats(w[:, 0], w[:, 1], w[:, 5], self.window_s),
               "drift_V_per_s": A.drift_rate(w[:, 0], w[:, 5], self.window_s)}
        return "trace", {"trace": table}, res

    def decorate(self, arr, y):
        pass


class CurrentPlot(TimeSeriesPlot):
    name = "current"
    title = "Tunneling current"
    col = 1
    ylabel = "current (nA)"
    scale = 1e-3
    min_span = 0.005

    def decorate(self, arr, y):
        sp = float(self.app.param("setpoint_pA")) * 1e-3
        trip = float(self.app.param("trip_factor")) * sp
        for ln in self.hlines:
            ln.remove()
        self.hlines = [self.ax.axhline(sp, color="tab:green", ls="--", lw=1.0),
                       self.ax.axhline(-sp, color="tab:green", ls="--", lw=1.0)]
        if trip > 0:
            self.hlines += [self.ax.axhline(trip, color="tab:red", ls=":", lw=1.0),
                            self.ax.axhline(-trip, color="tab:red", ls=":", lw=1.0)]
        # keep the setpoint line of the current's own sign in view (the trip lines may be far away)
        self.include = (sp if y.mean() >= 0 else -sp,)
        mean_abs = float(np.abs(y + self.offset).mean())
        self.ax.set_title(f"setpoint {_f(sp, 3)} nA   mean {_f(y.mean(), 3)}   std {_f(y.std(), 4)}   "
                          f"mean error {_f(mean_abs - sp, 3)} nA   ({self.state.sys_state})",
                          fontsize=9)


class PiezoPlot(PlotWindow):
    """Z, X and Y against live time, stacked on one shared time axis (one window instead of three)."""
    name = "piezo"
    title = "Piezo Z, X, Y"
    keys = ("f", "a", "w", "z")
    figsize = (7.0, 4.8)
    geometry = "700x480"

    COLS = {"z": 5, "x": 3, "y": 4}
    MIN_SPAN = {"z": 0.05, "x": 0.01, "y": 0.01}

    def build(self):
        self.axz = self.fig.add_subplot(311)
        self.axx = self.fig.add_subplot(312, sharex=self.axz)
        self.axy = self.fig.add_subplot(313, sharex=self.axz)
        self.axes_by = {"z": self.axz, "x": self.axx, "y": self.axy}
        colors = {"z": "tab:blue", "x": "tab:orange", "y": "tab:green"}
        self.lines = {}
        self.texts = {}
        for key, ax in self.axes_by.items():
            (self.lines[key],) = ax.plot([], [], lw=0.9, color=colors[key])
            ax.set_ylabel(f"{key.upper()} (V)")
            ax.tick_params(labelsize=9, pad=1)
            ax.grid(alpha=0.3)
            self.texts[key] = ax.text(0.01, 0.94, "", transform=ax.transAxes, va="top", fontsize=9,
                                      bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none", alpha=0.7))
        self.axz.tick_params(labelbottom=False)
        self.axx.tick_params(labelbottom=False)
        self.axy.set_xlabel("time (s)", labelpad=1)
        self.l_z, self.l_x, self.l_y = self.lines["z"], self.lines["x"], self.lines["y"]
        self.hlines = []
        self.offsets = {"z": 0.0, "x": 0.0, "y": 0.0}

    def export_data(self):
        return TimeSeriesPlot.export_data(self)

    def extra_key(self, k):
        if k == "z":                                      # zero the offsets of all three traces
            arr = self.state.snapshot(200)
            if len(arr):
                for key, col in self.COLS.items():
                    self.offsets[key] = float(arr[:, col].mean())

    def refresh(self):
        arr = self.state.snapshot(60000)
        if len(arr) < 2:
            return
        t_all = arr[:, 0]
        w = arr[t_all >= t_all[-1] - self.window_s]
        t = w[:, 0]
        self.axz.set_xlim(t[0], t[-1] + 0.02 * self.window_s)
        for key, col in self.COLS.items():
            y = w[:, col] - self.offsets[key]
            td, yd = minmax_decimate(t, y, 1200)
            self.lines[key].set_data(td, yd)
            if self.autoscale:
                lo, hi = float(y.min()), float(y.max())
                span = max(hi - lo, self.MIN_SPAN[key])
                self.axes_by[key].set_ylim(lo - 0.1 * span, hi + 0.1 * span)
        # Z: limits of the summer headroom, live numbers, drift and warning in the title
        x, yv, z = float(w[-1, 3]), float(w[-1, 4]), float(w[-1, 5])
        zm = P.zmax(x, yv)
        for ln in self.hlines:
            ln.remove()
        self.hlines = [self.axz.axhline(zm, color="gray", ls=":", lw=1.0), self.axz.axhline(-zm, color="gray", ls=":", lw=1.0)]
        kz, kl = self.state.nm_per_V, self.state.nm_per_V_lat
        self.texts["z"].set_text(f"Z {_f(z, 4)} V ({_f(z * kz, 1)} nm)   limit +-{_f(zm, 1)} V, {_f(zm - abs(z), 2)} V left")
        self.texts["x"].set_text(f"X {_f(x, 4)} V ({_f(x * kl, 1)} nm)")
        self.texts["y"].set_text(f"Y {_f(yv, 4)} V ({_f(yv * kl, 1)} nm)")
        sc = self.state.scan
        title = ""
        warn = abs(z) > 8.0
        st = self.state
        if st.status.get("fb") == "1" and st.sys_state in ("TUNNELING", "SCANNING"):
            full = st.snapshot(4000)
            rate = A.drift_rate(full[:, 0], full[:, 5], 30.0) if len(full) > 40 else None
            if rate is not None:
                title = f"Z drift {rate * 60:+.2f} V/min ({rate * kz:+.2f} nm/s provisional)"
                warn = warn or abs(rate) * 60 > 0.1
        if sc and not sc.finished:
            title += ("   " if title else "") + f"scan line {sc.lines_done}/{sc.ny}"
        self.axz.set_title(title, fontsize=9, color="#d62728" if warn else "black", pad=2)


# ======================================================================= decay
class DecayPlot(PlotWindow):
    name = "decay"
    title = "Decay test (I vs Z)"
    figsize = (6.4, 4.6)
    geometry = "640x450"

    def build(self):
        gs = self.fig.add_gridspec(2, 1, height_ratios=[3, 1])
        self.ax = self.fig.add_subplot(gs[0])
        self.axr = self.fig.add_subplot(gs[1], sharex=self.ax)
        self.l_out, = self.ax.semilogy([], [], ".", ms=2.5, color="tab:blue", label="retract")
        self.l_back, = self.ax.semilogy([], [], ".", ms=2.5, color="tab:orange", label="return")
        self.l_sat, = self.ax.semilogy([], [], "x", ms=5, color="tab:red", label="saturated")
        self.l_fit_out, = self.ax.semilogy([], [], "-", lw=1.6, color="k", label="fit")
        self.l_fit_back, = self.ax.semilogy([], [], "-", lw=1.6, color="k")
        self.span_hyst = None
        self.ax.set_ylabel("|I| (nA)")
        self.ax.grid(alpha=0.3, which="both")
        self.ax.legend(loc="upper right", fontsize=9)
        self.l_res, = self.axr.plot([], [], ".", ms=2.5, color="tab:blue")
        self.axr.axhline(0, color="gray", lw=0.8)
        self.axr.set_xlabel("retraction from the start (nm, provisional Z constant)")
        self.axr.set_ylabel("residual (ln)")
        self.axr.grid(alpha=0.3)
        self._last = None

    def current_curve(self):
        with self.state.lock:
            if self.state._decay_rows is not None and len(self.state._decay_rows) > 5:
                rows = np.array(self.state._decay_rows)
                return rows[:, 0], rows[:, 1], rows[:, 2], rows[:, 3].astype(int), True
            if self.state.decays:
                d = self.state.decays[-1]
                return d["t"], d["z"], d["i"], d["flags"], False
        return None

    def export_data(self):
        cur = self.current_curve()
        if cur is None:
            return None
        t, z, i, flags, live = cur
        j = A.split_decay(z)
        leg = (np.arange(len(z)) > j).astype(int)
        fit = A.fit_decay_two_legs(t, z, i, flags=flags)
        one = A.fit_decay(z[:j + 1], i[:j + 1], flags=flags[:j + 1], nm_per_V=self.state.nm_per_V)
        table = {"t_s": t, "z_V": z, "i_pA": i, "flags": flags, "leg_0out_1back": leg,
                 "retraction_V": z - z[0], "model_lnI_two_legs": fit.get("model", np.full(len(z), np.nan))}
        d = self.state.decays[-1] if (self.state.decays and not live) else None
        res = {"two_leg_fit": {k: v for k, v in fit.items() if k not in ("mask", "model")},
               "retract_leg_fit": {k: v for k, v in one.items() if k != "mask"},
               "nm_per_V_z": self.state.nm_per_V, "live": live,
               "start": d["start"] if d else None, "end": d["end"] if d else None}
        return "decay", {"samples": table}, res

    def refresh(self):
        cur = self.current_curve()
        if cur is None:
            self.ax.set_title("run the decay test: tunneling with the loop closed, then 'Decay test'", fontsize=9)
            return
        t, z, i, flags, live = cur
        key = (len(z), live, self.state.nm_per_V)
        if key == self._last:
            return
        self._last = key
        k = self.state.nm_per_V
        x = (z - z[0]) * k
        a = np.maximum(np.abs(i), 0.05)
        j = A.split_decay(z)
        sat = (flags & P.FLAG_OVERRANGE) > 0
        an = a * 1e-3                                           # plotted in nA, fitted in pA
        self.l_out.set_data(x[:j + 1], an[:j + 1])
        self.l_back.set_data(x[j + 1:], an[j + 1:])
        self.l_sat.set_data(x[sat], an[sat])
        fit = A.fit_decay_two_legs(t, z, i, flags=flags)
        leg_out = np.arange(len(z)) <= j
        onset_x = None
        if fit["ok"]:
            m = fit["mask"]
            mo, mb = m & leg_out, m & ~leg_out
            self.l_fit_out.set_data(x[mo], np.exp(fit["model"][mo]) * 1e-3)
            self.l_fit_back.set_data(x[mb], np.exp(fit["model"][mb]) * 1e-3)
            res = np.log(a[m]) - fit["model"][m]
            self.l_res.set_data(x[m], res)
            lim = max(0.5, 1.2 * float(np.abs(res).max()))
            self.axr.set_ylim(-lim, lim)
            s_per_V = fit["s_per_V"]
            lo, hi = A.kz_from_decay_constant(s_per_V)
            per_nm = fit["decades_per_V"] / k
            phi = A.PHI_COEFF * (s_per_V / (10.0 * k)) ** 2        # eV, from s per angstrom (provisional Z constant)
            warn = "   DRIFT CONFOUNDS THIS TEST: use a faster ramp" if fit["drift_confounds"] else ""
            if "out" in fit["onset_z"]:
                onset_x = (fit["onset_z"]["out"] - z[0]) * k
            self.ax.set_title(
                f"{fit['verdict']}   {_f(fit['decades_per_V'], 1)} decades/V   kz {_f(lo, 1)} to {_f(hi, 1)} nm/V   "
                f"drift {_f(fit['drift_V_per_s'] * 60, 2)} V/min   R2 {_f(fit['r2'], 3)}\n"
                f"with the Z constant {_f(k, 1)} nm/V: {_f(per_nm, 2)} decades/nm, phi_app {_f(phi, 2)} eV (provisional){warn}",
                fontsize=9, color="#d62728" if fit["drift_confounds"] else "black")
        else:
            one = A.fit_decay(z[:j + 1], i[:j + 1], flags=flags[:j + 1], nm_per_V=k)
            if one["ok"]:                                   # the return leg has no signal: the retract leg alone, no drift correction
                m = np.zeros(len(z), dtype=bool)
                m[:j + 1] = one["mask"]
                model = one["intercept"] + one["slope_per_V"] * z[m]
                self.l_fit_out.set_data(x[m], np.exp(model) * 1e-3)
                self.l_fit_back.set_data([], [])
                res = np.log(a[m]) - model
                self.l_res.set_data(x[m], res)
                lim = max(0.5, 1.2 * float(np.abs(res).max()))
                self.axr.set_ylim(-lim, lim)
                s_per_V = -one["slope_per_V"]
                lo, hi = A.kz_from_decay_constant(s_per_V)
                if one["onset_z"] is not None:
                    onset_x = (one["onset_z"] - z[0]) * k
                self.ax.set_title(
                    f"retract leg only: {one['verdict']}   {_f(s_per_V / np.log(10.0), 1)} decades/V   "
                    f"kz {_f(lo, 1)} to {_f(hi, 1)} nm/V   R2 {_f(one['r2'], 3)}\n"
                    f"no drift correction; at {_f(k, 1)} nm/V: {_f(one['decades_per_nm'], 2)} decades/nm, "
                    f"phi_app {_f(one['phi_eV'], 2)} eV",
                    fontsize=9, color="#b36b00")
            else:
                for ln in (self.l_fit_out, self.l_fit_back, self.l_res):
                    ln.set_data([], [])
                self.ax.set_title(("recording ... " if live else "") + fit["verdict"], fontsize=9)
        if self.span_hyst is not None:
            self.span_hyst.remove()
            self.span_hyst = None
        if onset_x is not None:                             # grey band: the flat start (piezo lag), left out of the fit
            self.span_hyst = self.ax.axvspan(x[0], onset_x, color="0.88", zorder=0)
        self.ax.set_ylim(max(0.1, a.min() * 0.7) * 1e-3, max(a.max() * 1.5, 10.0) * 1e-3)
        self.ax.set_xlim(x.min() - 0.02 * np.ptp(x), x.max() + 0.02 * np.ptp(x) + 1e-9)


class StepcalPlot(PlotWindow):
    """Step size and backlash test: the Z at which the surface is found after every coarse unit. Reverse units
    (blue): a plateau while the backlash is taken up, then one step in volts per unit. Forward units (orange) on the
    way back, plotted at the net position k_rev - k_fwd. The black line is the fit, the grey band what the Z constant
    and its uncertainty predict."""
    name = "stepcal"
    title = "Step size and backlash test"
    figsize = (6.4, 3.8)
    geometry = "640x380"

    def build(self):
        self.ax = self.fig.add_subplot(111)
        self.l_zc, = self.ax.plot([], [], "o", color="tab:blue", ms=5, label="reverse")
        self.l_fwd, = self.ax.plot([], [], "s", color="tab:orange", ms=5, label="forward (net position)")
        self.l_none, = self.ax.plot([], [], "x", color="tab:red", ms=9, mew=2, label="no contact (out of range)")
        self.l_fit, = self.ax.plot([], [], "-", color="tab:blue", lw=1.2, label="reverse fit (linear part)")
        self.l_ffit, = self.ax.plot([], [], "-", color="tab:orange", lw=1.2, label="forward fit (linear part)")
        self.band = None
        self.ax.axhline(10, color="gray", ls=":", lw=1)
        self.ax.axhline(-10, color="gray", ls=":", lw=1)
        self.ax.set_xlabel("net units moved back")
        self.ax.set_ylabel("Z at the surface (V)")
        self.ax.set_ylim(-11, 11)
        self.ax.grid(alpha=0.3)
        self.ax.legend(loc="upper right", fontsize=8)
        self.ax.set_title("run the step size and backlash test (start in tunneling)", fontsize=9)

    def signature(self):
        return (len(self.state.stepcal), self.state.stepcal_end, self.app.consts.kz_nm_per_V, self.app.consts.kz_uncert)

    def _arrays(self):
        pts = list(self.state.stepcal)
        rev = [p for p in pts if p.get("dir", "r") == "r"]
        k_last = max((p["k"] for p in rev), default=0)
        x = np.array([p["k"] if p.get("dir", "r") == "r" else k_last - p["k"] for p in pts], dtype=float)
        zc = np.array([np.nan if p["zc"] is None else p["zc"] for p in pts])
        fwd = np.array([p.get("dir") == "f" for p in pts])
        return pts, x, zc, fwd

    def export_data(self):
        pts, x, zc, fwd = self._arrays()
        if not pts:
            return None
        t = np.array([p["t"] for p in pts])
        i = np.array([p.get("i", np.nan) if p.get("i") is not None else np.nan for p in pts], dtype=float)
        step_nm = self.state.stepcal_nm
        res = A.analyze_step_test(pts, step_nm=step_nm, drift_V_per_s=self.state.stepcal_drift)
        return "stepcal", {"contacts": {"k_units": [p["k"] for p in pts], "dir": [p.get("dir", "r") for p in pts],
                                        "net_units_back": x, "zc_V": zc, "t_s": t, "i_pA": i}}, \
            {"analysis": res, "text": A.step_test_text(res), "step_nm_assumed": step_nm, "end": self.state.stepcal_end}

    def refresh(self):
        pts, x, zc, fwd = self._arrays()
        if not pts:
            return
        ok = np.isfinite(zc)
        self.l_zc.set_data(x[ok & ~fwd], zc[ok & ~fwd])
        self.l_fwd.set_data(x[ok & fwd], zc[ok & fwd])
        self.l_none.set_data(x[~ok], np.full((~ok).sum(), -10.0))
        self.ax.set_xlim(-0.5, max(self.state.stepcal_max, x.max()) + 0.5)
        res = A.analyze_step_test(pts, step_nm=self.state.stepcal_nm, drift_V_per_s=self.state.stepcal_drift)
        if self.band is not None:
            self.band.remove()
            self.band = None
        # fitted lines over their linear parts (drift-corrected fit, shown at the time of the first contact)
        rv, fw = res.get("rev"), res.get("fwd")
        if rv is not None:
            xr = np.array([rv["k_first"], rv["k_last"]])
            self.l_fit.set_data(xr, rv["a"] - rv["step_V"] * xr)
        else:
            self.l_fit.set_data([], [])
        if fw is not None and res.get("k_rev_end") is not None:
            kf = np.array([fw["k_first"], fw["k_last"]])
            self.l_ffit.set_data(res["k_rev_end"] - kf, fw["a"] + fw["step_V"] * kf)
        else:
            self.l_ffit.set_data([], [])
        if res.get("step_rev_V") is not None:
            b, c0 = res["backlash_rev_units"], res["zc_start_V"]
            xs = np.linspace(0, x.max(), 100)
            c = self.app.consts                                   # what the Z constant predicts from the same start
            s_lo = self.state.stepcal_nm / (c.kz_nm_per_V * (1 + c.kz_uncert))
            s_hi = self.state.stepcal_nm / (c.kz_nm_per_V * (1 - c.kz_uncert))
            d = np.maximum(0.0, xs - b)
            self.band = self.ax.fill_between(xs, c0 - s_lo * d, c0 - s_hi * d, color="0.85", zorder=0,
                                             label="_expected")
        txt = A.step_test_text(res)
        if not res.get("ok"):
            txt += "   (running ...)" if self.state.stepcal_end is None else f"   ({self.state.stepcal_end})"
        self.ax.set_title(txt.replace("   backlash", "\nbacklash"), fontsize=8)


class CalibPlot(PlotWindow):
    name = "calib"
    title = "Z calibration (setpoint steps)"
    figsize = (6.4, 4.6)
    geometry = "640x450"

    def build(self):
        self._last = None
        self.fig.text(0.5, 0.5, "run the setpoint-step test (tunneling, loop closed)", ha="center", va="center", fontsize=10)

    def signature(self):
        live = self.state.calib_live
        return (id(self.state.calib), self.state.calib_busy,
                (self.state.n_T // 10, len(live["switch_times"])) if live else None)

    def export_data(self):
        res = self.state.calib
        if res is None:
            return None
        tables = {}
        if "t" in res:
            tables["samples"] = {"t_s": res["t"], "z_V": res["z"], "i_pA": res["i"]}
        if "points" in res:
            tm, zm, lm = res["points"]
            tables["half_periods"] = {"t_s": tm, "z_V": zm, "ln_I": lm}
        if "switch_times" in res:
            tables["switches"] = {"t_s": res["switch_times"]}
        keep = {k: v for k, v in res.items() if k not in ("t", "z", "i", "points", "switch_times")}
        return "calib", tables, keep

    def refresh(self):
        live = self.state.calib_live
        if self.state.calib_busy and live and live.get("t_start") is not None:
            self.draw_live(live)
            return
        res = self.state.calib
        if res is None:
            return
        from . import calib as C
        C.draw_result(self.fig, res)

    def draw_live(self, live):
        """While the test runs: Z against time since the start, the low-setpoint halves shaded."""
        arr = self.state.snapshot(60000)
        sel = arr[:, 0] >= live["t_start"] - 0.2
        t, z = arr[sel, 0], arr[sel, 5]
        self.fig.clear()
        ax = self.fig.add_subplot(111)
        if len(t):
            ax.plot(t - live["t_start"], (z - z[0]) * 1e3, lw=0.8, color="tab:blue")
        sw = list(live["switch_times"])
        for k in range(1, len(sw), 2):                       # the halves at setpoint / factor
            t1 = sw[k + 1] if k + 1 < len(sw) else (t[-1] if len(t) else sw[k])
            ax.axvspan(sw[k] - live["t_start"], t1 - live["t_start"], color="tab:orange", alpha=0.2)
        ax.set_xlabel("time since the start (s)")
        ax.set_ylabel("Z - Z(start) (mV)")
        ax.grid(alpha=0.3)
        ax.set_title(f"running: {len(sw)} setpoint switches so far (shaded: setpoint / {live['factor']:g}); "
                     "the fit follows at the end", fontsize=9)


# ======================================================================= approach
class ApproachPlot(PlotWindow):
    """Live view of the approach: |I| and the Z ramp as they happen (top), the staircase of coarse
    steps on the same time axis (middle), and the peak current of every finished ramp (bottom)."""
    name = "approach"
    title = "Approach"
    keys = ("f", "a", "w")
    figsize = (7.0, 5.8)
    geometry = "700x580"

    def build(self):
        self.window_s = max(self.window_s, 60.0)          # a full-range ramp takes ~20 s: show a few cycles
        gs = self.fig.add_gridspec(3, 1, height_ratios=[3, 2, 2])
        # ---- live |I| and Z
        self.ax_i = self.fig.add_subplot(gs[0])
        self.l_i, = self.ax_i.semilogy([], [], lw=0.9, color="tab:blue", label="|I|")
        self.ax_i.set_ylabel("|I| (nA)", color="tab:blue")
        self.ax_i.grid(alpha=0.3, which="both")
        self.h_sp = self.ax_i.axhline(1, color="tab:green", ls="--", lw=1.0, label="setpoint")
        self.h_thr = self.ax_i.axhline(1, color="tab:orange", ls=":", lw=1.2, label="detection threshold")
        self.v_det = self.ax_i.axvline(0, color="tab:red", lw=1.0, visible=False)
        self.ax_z = self.ax_i.twinx()
        self.l_z, = self.ax_z.plot([], [], lw=1.0, color="tab:gray", label="Z")
        self.ax_z.set_ylabel("Z (V)", color="tab:gray")
        self.ax_i.legend(loc="upper left", fontsize=9, ncol=3)
        # ---- staircase, same time axis
        self.ax_s = self.fig.add_subplot(gs[1], sharex=self.ax_i)
        self.l_steps, = self.ax_s.plot([], [], drawstyle="steps-post", marker=".", color="tab:blue")
        self.ax_s.set_xlabel("time (s)")
        self.ax_s.set_ylabel("coarse units\nsince home")
        self.ax_s.grid(alpha=0.3)
        # ---- peak current of each finished ramp
        self.ax_p = self.fig.add_subplot(gs[2])
        self.l_peak, = self.ax_p.semilogy([], [], "o-", ms=4, color="tab:blue", label="ramp peak |I|")
        self.ax_p.set_xlabel("coarse step")
        self.ax_p.set_ylabel("peak |I| of each\nramp (nA)")
        self.ax_p.grid(alpha=0.3, which="both")
        self.hp_sp = self.ax_p.axhline(1, color="tab:green", ls="--", lw=1.0)
        self.hp_thr = self.ax_p.axhline(1, color="tab:orange", ls=":", lw=1.0)

    def refresh(self):
        s = self.state
        sp = float(self.app.param("setpoint_pA")) * 1e-3                  # nA
        thr = sp * float(self.app.param("detect_frac"))
        with s.lock:
            steps = list(s.steps)
            hist = list(s.unit_hist)
            ramps = list(s.ramps)
            det = s.detected
            since = s.units_since_home
        arr = s.snapshot(60000)
        t_now = None
        if len(arr) >= 2:
            t_now = float(arr[-1, 0])
            sel = arr[:, 0] >= t_now - self.window_s
            w = arr[sel]
            td, ad = minmax_decimate(w[:, 0], np.maximum(np.abs(w[:, 1]), 0.3) * 1e-3, 1500)
            self.l_i.set_data(td, ad)
            self.l_z.set_data(w[:, 0], w[:, 5])
            x0, x1 = w[0, 0], t_now + 0.02 * self.window_s
            self.ax_i.set_xlim(x0, x1)
            hi = max(sp * 5.0, float(ad.max()) * 1.5)
            self.ax_i.set_ylim(0.5e-3, min(hi, 2e2))
            zlo, zhi = float(w[:, 5].min()), float(w[:, 5].max())
            span = max(zhi - zlo, 0.5)
            self.ax_z.set_ylim(zlo - 0.1 * span, zhi + 0.1 * span)
        self.h_sp.set_ydata([sp, sp])
        self.h_thr.set_ydata([thr, thr])
        self.hp_sp.set_ydata([sp, sp])
        self.hp_thr.set_ydata([thr, thr])
        # staircase: extended to "now" so it moves with the live traces
        if hist:                                              # forward steps, reverse steps, set home and unload
            ts = [x[0] for x in hist]
            tot = [x[1] for x in hist]
            if t_now is not None and t_now > ts[-1]:
                ts.append(t_now)
                tot.append(tot[-1])
            self.l_steps.set_data(ts, tot)
            lo, hi = min(0, min(tot)), max(1, max(tot))
            pad = 0.1 * (hi - lo) + 0.5
            self.ax_s.set_ylim(lo - pad, hi + pad)
        if det:
            self.v_det.set_xdata([det["t"], det["t"]])
            self.v_det.set_visible(True)
        else:
            self.v_det.set_visible(False)
        if ramps:
            xs = [r[0] for r in ramps]
            ys = [max(abs(r[1]), 0.5) * 1e-3 for r in ramps]
            self.l_peak.set_data(xs, ys)
            self.ax_p.set_xlim(min(xs) - 1, max(xs) + 2)
            self.ax_p.set_ylim(min(ys) * 0.5, max(max(ys), sp) * 3)
        # live numbers in the title
        tel = s.last_T
        live = ""
        if tel is not None:
            live = f"   |I| {_f(abs(tel.i_pA) * 1e-3, 3)} nA   Z {_f(tel.z, 3)} V ({_f(tel.z * s.nm_per_V, 1)} nm)"
        extra = ""
        if det:
            extra = f"   detected at Z {_f(det['z'], 3)} V, {_f(det['i'] * 1e-3, 3)} nA" + ("  (saturated)" if det["sat"] else "")
            if det.get("ipk") is not None:
                extra += f", overshoot peak {_f(det['ipk'] * 1e-3, 3)} nA"
        self.ax_i.set_title(f"{s.sys_state}   steps {s.approach_steps()}   units since home {since}"
                            f"{('   end: ' + s.approach_end) if s.approach_end else ''}\n{live.strip()}{extra}", fontsize=9)

    def signature(self):
        s = self.state
        return (s.n_T, len(s.steps), len(s.unit_hist), len(s.ramps), s.sys_state, self.window_s, self.autoscale)

    def export_data(self):
        s = self.state
        with s.lock:
            steps, hist, ramps = list(s.steps), list(s.unit_hist), list(s.ramps)
            res = {"detected": s.detected, "approach_end": s.approach_end, "approach": s.approach_info,
                   "units_since_home": s.units_since_home}
        tables = {}
        table, _ = self.trace_table()
        if table is not None:
            tables["trace"] = table
        if steps:
            tables["steps"] = {"t_s": [x[0] for x in steps], "n": [x[1] for x in steps], "total": [x[2] for x in steps]}
        if hist:
            tables["units_since_home"] = {"t_s": [x[0] for x in hist], "units": [x[1] for x in hist]}
        if ramps:
            tables["ramp_peaks"] = {"step": [x[0] for x in ramps], "i_pA": [x[1] for x in ramps], "z_V": [x[2] for x in ramps]}
        return ("approach", tables, res) if tables else None


# ======================================================================= scan images
class ScanImagePlot(PlotWindow):
    name = "scan"
    title = "Scan image (Z)"
    keys = ("f", "a", "l", "m", "b", "g")
    figsize = (4.8, 4.4)
    geometry = "470x430"
    constrained = True
    channel = "z"
    unit_scale = None            # set in build

    def build(self):
        self.ax = self.fig.add_subplot(111)
        self.im = None
        self.cb = None
        self.plane = False
        self.lines = False
        self.backward = False
        self.log = False                 # g: log10 |I| colouring (current window only)
        self._key = None
        self._seen_scan = None
        self.ax.set_xlabel(self.xlabel())
        self.ax.set_ylabel("y (V)")
        self.ax.set_title("waiting for a scan ...", fontsize=9)

    def xlabel(self):
        return f"x (V)   [x {self.state.nm_per_V_lat:g} nm/V = nm, provisional]"

    def extra_key(self, k):
        if k == "l":
            self.plane = not self.plane
        elif k == "m":
            self.lines = not self.lines
        elif k == "b":
            self.backward = not self.backward
        elif k == "g":
            self.log = not self.log
            self._seen_scan = None       # new colour bar label
        self._key = None

    def export_data(self):
        sc = self.state.scan
        if sc is None:
            return None
        # next to z.npy, i.npy and scan.json: the running scan's folder, or the finished one
        w = self.state.writer
        self.export_folder = w.dir if w is not None else self.state.last_scan_dir
        name = ("image_z_V" if self.channel == "z" else "image_i_pA") + ("_bwd" if self.backward else "")
        img = self.raw(sc)
        res = {"channel": self.channel, "levelled_plane": self.plane, "levelled_lines": self.lines,
               "lines_done": sc.lines_done, "ny": sc.ny, "nx": sc.nx, "size_V": sc.size_V, "params": sc.params,
               "finished": sc.finished, "stats_shown": A.image_stats(self.data(sc))}
        return "scan", {name: np.asarray(img, dtype=float)}, res

    def raw(self, sc):
        if self.backward:
            return sc.z_b if self.channel == "z" else sc.i_b
        return sc.z if self.channel == "z" else sc.i

    def data(self, sc):
        img = self.raw(sc)
        if self.plane:
            img = A.level_plane(img)
        if self.lines:
            img = A.level_lines(img)
        return img

    def refresh(self):
        sc = self.state.scan
        if sc is None:
            return
        key = (id(sc), sc.last_line, sc.lines_done, sc.finished, self.plane, self.lines, self.backward, self.log,
               int(time.time() * 2))
        if key == self._key and not self.autoscale:
            return
        self._key = key
        img = self.data(sc)
        half = sc.size_V / 2
        x0, y0 = float(sc.params.get("x0", 0)), float(sc.params.get("y0", 0))
        extent = [x0 - half, x0 + half, y0 - half, y0 + half]
        k = self.state.nm_per_V
        scale = k if self.channel == "z" else 1e-3         # Z in nm, current in nA
        show = img * scale
        use_log = self.log and self.channel == "i"
        if use_log:                                    # |I|: negative bias gives negative currents
            a = np.abs(show)
            show = np.where(a > 0, np.log10(np.where(a > 0, a, 1.0)), np.nan)
        if self.im is None or self._seen_scan != id(sc):
            if self.cb is not None:                     # a new scan gets a new colorbar: the old one stays bound
                try:                                    # to the previous image and would not follow the new limits
                    self.cb.remove()
                except Exception:
                    try:
                        self.fig.delaxes(self.cb.ax)    # never leave an orphan colorbar behind
                    except Exception:
                        pass
                self.cb = None
            self.ax.clear()
            self.im = self.ax.imshow(np.ma.masked_invalid(show), origin="lower", extent=extent,
                                     cmap="viridis", aspect="equal", interpolation="nearest")
            self.cb = self.fig.colorbar(self.im, ax=self.ax)
            self.cb.set_label("Z (nm, provisional)" if self.channel == "z" else
                              ("log10 |I| (nA)" if use_log else "current (nA)"))
            self.ax.set_xlabel(self.xlabel())
            self.ax.set_ylabel("y (V)")
            self._seen_scan = id(sc)
        else:
            self.im.set_data(np.ma.masked_invalid(show))
        fin = np.isfinite(show)
        if fin.any() and self.autoscale:
            lo, hi = np.percentile(show[fin], [1, 99]) if fin.sum() > 20 else (show[fin].min(), show[fin].max())
            if hi <= lo:
                hi = lo + 1e-6
            self.im.set_clim(lo, hi)
            if self.cb is not None:
                self.cb.update_normal(self.im)
        st = A.image_stats(show)
        elapsed = (sc.t_end or time.time()) - sc.t_start
        txt = f"line {sc.lines_done}/{sc.ny}"
        if st:
            unit = "nm" if self.channel == "z" else ("log10 nA" if use_log else "nA")
            txt += f"   min {_f(st['min'], 3)}  max {_f(st['max'], 3)}  rms {_f(st['rms'], 3)} {unit}"
        txt += f"   {int(elapsed)} s" + ("" if sc.finished else f"  ETA {int(sc.eta_s())} s")
        if sc.finished:
            txt += f"  ({sc.end_reason or 'stopped'})" if sc.partial else "  (done)"
        if sc.holds:
            txt += f"   edge guard held {sc.holds}x"
        if self.plane or self.lines:
            txt += "   [levelled]"
        if self.log:
            txt += "   [log]" if use_log else "   [log: current only]"
        txt += "   BACKWARD (b)" if self.backward else "   fwd (b: backward)"
        ang = float(sc.params.get("angle", 0) or 0)
        if ang or int(sc.params.get("swap", 0) or 0):
            txt += f"\nscan frame rotated {ang:g} deg" + (", fast axis Y" if int(sc.params.get("swap", 0) or 0) else "") + \
                   " (axes are the scan axes)"
        self.ax.set_title(txt, fontsize=9)


class CurrentImagePlot(ScanImagePlot):
    name = "current_image"
    title = "Scan image (current)"
    channel = "i"


class LineProfilePlot(PlotWindow):
    """The latest line: Z forward, backward (same line, recorded on the retrace) and the previous forward line (top),
    the current forward and backward (middle), and per line the agreement: R^2 forward/backward and against the
    previous line, after removing each line's slope (bottom). Real topography is the same both ways and from line to
    line; noise is not; loop lag and piezo creep shift the backward pass (the shift in pixels is in the title)."""
    name = "profile"
    title = "Line profile (forward / backward)"
    figsize = (5.4, 5.6)
    geometry = "520x560"

    def build(self):
        gs = self.fig.add_gridspec(3, 1, height_ratios=[3, 2, 2])
        self.ax = self.fig.add_subplot(gs[0])
        self.axi = self.fig.add_subplot(gs[1], sharex=self.ax)
        self.axm = self.fig.add_subplot(gs[2])
        self.l_last, = self.ax.plot([], [], lw=1.2, color="tab:blue", label="forward")
        self.l_bwd, = self.ax.plot([], [], lw=1.0, color="tab:orange", label="backward")
        self.l_prev, = self.ax.plot([], [], lw=0.8, color="gray", label="previous line")
        self.ax.set_ylabel("Z (mV, slope removed)")
        self.ax.grid(alpha=0.3)
        self.ax.legend(loc="upper right", fontsize=8, ncol=3)
        self.ax.tick_params(labelbottom=False)
        self.li_f, = self.axi.plot([], [], lw=1.0, color="tab:blue")
        self.li_b, = self.axi.plot([], [], lw=1.0, color="tab:orange")
        self.axi.set_xlabel("x (mV of drive)")
        self.axi.set_ylabel("I (nA)")
        self.axi.grid(alpha=0.3)
        self.lm_fb, = self.axm.plot([], [], ".-", color="tab:purple", label="R2 fwd/bwd")
        self.lm_prev, = self.axm.plot([], [], ".-", color="gray", label="R2 line/previous")
        self.axm.set_ylim(-0.05, 1.05)
        self.axm.set_xlabel("line")
        self.axm.set_ylabel("R2")
        self.axm.grid(alpha=0.3)
        self.axm.legend(loc="lower left", fontsize=8, ncol=2)

    def current_line(self, sc):
        n = sc.last_line if sc.lines_done <= sc.last_line else sc.lines_done - 1
        return max(0, min(n, sc.ny - 1))

    def export_data(self):
        sc = self.state.scan
        if sc is None or sc.last_line < 0:
            return None
        w = self.state.writer
        self.export_folder = w.dir if w is not None else self.state.last_scan_dir
        n = self.current_line(sc)
        xs = (np.arange(sc.nx) + 0.5) / sc.nx * sc.size_V - sc.size_V / 2
        m = A.line_metrics(sc.z, sc.z_b)
        table = {"x_V": xs, "z_V_fwd": sc.z[n], "z_V_bwd": sc.z_b[n], "i_pA_fwd": sc.i[n], "i_pA_bwd": sc.i_b[n],
                 "z_V_previous": sc.z[n - 1] if n > 0 else np.full(sc.nx, np.nan)}
        per_line = {"line": np.arange(sc.ny) + 1, "r2_fwd_bwd": m["r2_fb"], "r2_previous": m["r2_prev"],
                    "shift_px": m["lag_px"], "rms_fwd_minus_bwd_V": m["rms_fb_V"], "rms_line_V": m["rms_line_V"]}
        res = {"line": n + 1, "median_r2_fwd_bwd": m["median_r2_fb"], "median_r2_previous": m["median_r2_prev"],
               "median_shift_px": m["median_lag_px"], "nm_per_V_z": self.state.nm_per_V}
        return "scan", {f"profile_line_{n + 1}": table, "line_agreement": per_line}, res

    def refresh(self):
        sc = self.state.scan
        if sc is None or sc.last_line < 0:
            return
        n = self.current_line(sc)
        xs = ((np.arange(sc.nx) + 0.5) / sc.nx - 0.5) * sc.size_V * 1e3

        def mv(row):
            d = A._detrend(row)
            return d * 1e3 if d is not None else np.full(sc.nx, np.nan)
        f, b = mv(sc.z[n]), mv(sc.z_b[n])
        self.l_last.set_data(xs, f)
        self.l_bwd.set_data(xs, b)
        self.l_prev.set_data(xs, mv(sc.z[n - 1]) if n > 0 else np.full(sc.nx, np.nan))
        self.li_f.set_data(xs, sc.i[n] * 1e-3)
        self.li_b.set_data(xs, sc.i_b[n] * 1e-3)
        m = A.line_metrics(sc.z[:n + 1], sc.z_b[:n + 1])
        rows = np.arange(1, n + 2)
        self.lm_fb.set_data(rows, m["r2_fb"])
        self.lm_prev.set_data(rows, m["r2_prev"])
        self.axm.set_xlim(0.5, max(n + 1.5, 2))
        for ax in (self.ax, self.axi):
            ax.relim()
            ax.autoscale_view()
        r2 = m["r2_fb"][-1]
        lag = m["lag_px"][-1]
        rp = m["r2_prev"][-1]
        fin = np.isfinite(f)
        ptp = float(np.ptp(f[fin])) if fin.sum() > 1 else float("nan")
        self.ax.set_title(f"line {n + 1}: p-p {_f(ptp, 2)} mV   R2 fwd/bwd {_f(r2, 2)} (median {_f(m['median_r2_fb'], 2)})   "
                          f"shift {lag:+.0f} px   R2 prev {_f(rp, 2)}", fontsize=8)


# ======================================================================= I-V sweep
class IvPlot(PlotWindow):
    """I against the bias at frozen Z (command iv): a curved I(V) means a tunnel barrier, a straight line an
    ohmic contact. The bias is the commanded ramp through the 0.88 Hz low pass of the bias path."""
    name = "iv"
    title = "I-V sweep"
    figsize = (6.4, 4.6)
    geometry = "640x450"

    def build(self):
        gs = self.fig.add_gridspec(2, 1, height_ratios=[3, 2])
        self.ax = self.fig.add_subplot(gs[0])
        self.axg = self.fig.add_subplot(gs[1], sharex=self.ax)
        self.l_up, = self.ax.plot([], [], ".", ms=2, color="tab:blue", label="up")
        self.l_dn, = self.ax.plot([], [], ".", ms=2, color="tab:orange", label="down")
        self.l_fit, = self.ax.plot([], [], "-", lw=1.4, color="k", label="cubic fit")
        self.ax.axhline(0, color="gray", lw=0.6)
        self.ax.axvline(0, color="gray", lw=0.6)
        self.ax.set_ylabel("I (nA)")
        self.ax.grid(alpha=0.3)
        self.ax.legend(loc="upper left", fontsize=9)
        self.l_g, = self.axg.plot([], [], "o-", ms=3, color="tab:green", label="binned")
        self.l_gfit, = self.axg.plot([], [], "-", lw=1.2, color="k", label="from the fit")
        self.axg.axhline(1, color="gray", ls=":", lw=1)
        self.axg.set_xlabel("bias at the junction (V, through the fitted bias low pass)")
        self.axg.set_ylabel("G / G(0)  (G = dI/dV)")
        self._R0 = 1.0                                        # MOhm at 0 V: the right axis shows the differential resistance

        def g2r(g):
            return self._R0 / np.clip(np.asarray(g, dtype=float), 1e-3, None)
        sec = self.axg.secondary_yaxis("right", functions=(g2r, g2r))
        sec.set_ylabel("dV/dI (MOhm)")
        self.cyc_lines = []
        self.axg.grid(alpha=0.3)
        self.ax.set_title("run 'I-V sweep' (tunneling, loop closed)", fontsize=9)

    def signature(self):
        s = self.state
        cap = s._caps.get("iv")
        return (len(s.ivs), len(cap["rows"]) // 200 if cap else -1)

    def current(self):
        s = self.state
        with s.lock:
            cap = s._caps.get("iv")
            if cap is not None and len(cap["rows"]) > 40 and len(cap["legs"]) >= 1:
                rows = np.array(cap["rows"])
                return rows[:, 0], rows[:, 1], rows[:, 2], list(cap["legs"]), cap["start"], None, True
            if s.ivs:
                d = s.ivs[-1]
                return d["t"], d["z"], d["i"], d["legs"], d["start"], d["end"], False
        return None

    def analysis(self, t, i, legs, pre):
        """Z drift from just before the sweep and the decay constant correct the current, the bias
        filter time constant is fitted to make the legs agree (analysis.analyze_iv_v2)."""
        pre = pre or {}
        # what Z did not follow: the measured drift minus the feed-forward the firmware applied
        drift = (pre.get("drift_V_per_s") or 0.0) - (pre.get("zff_V_per_s") or 0.0)
        s = pre.get("s_per_V")
        return A.analyze_iv_v2(t, i, legs, drift_V_per_s=drift, s_per_V=s)

    def refresh(self):
        cur = self.current()
        if cur is None:
            return
        t, z, i, legs, start, end, live = cur
        pre = None if live else (self.state.ivs[-1].get("pre") if self.state.ivs else None)
        if live:
            pre = self.state.iv_pre
        res = self.analysis(t, i, legs, pre)
        if "v_eff" not in res:
            self.ax.set_title(("recording ... " if live else "") + res["verdict"], fontsize=9)
            return
        m, leg, v = res["mask"], res["leg"], res["v_eff"]
        i = res.get("i_corr", i)
        up, dn = m & (leg == 0), m & (leg != 0)
        # every up/down cycle in its own colour (cycle k starts at the k-th 'up' leg event)
        ups = sorted(e["t"] for e in legs if e["dir"] == "up")
        cyc = np.searchsorted(np.asarray(ups), t, side="right") - 1
        ncyc = max(len(ups), 1)
        for ln in self.cyc_lines:
            ln.remove()
        self.cyc_lines = []
        self.l_up.set_data([], [])
        self.l_dn.set_data([], [])
        cmap = __import__("matplotlib").colormaps["viridis"]
        g_cyc = []
        for k in range(ncyc):
            sel = m & (cyc == k)
            if not sel.any():
                continue
            col = cmap(k / max(ncyc - 1, 1)) if ncyc > 1 else "tab:blue"
            (ln,) = self.ax.plot(v[sel], i[sel] * 1e-3, ".", ms=2, color=col, label=f"cycle {k + 1}" if ncyc > 1 else "up and down")
            self.cyc_lines.append(ln)
            near = sel & (np.abs(v) < 0.3 * max(np.abs(v[m]).max(), 1e-6))
            if near.sum() > 10 and np.ptp(v[near]) > 0:
                g_cyc.append(np.polyfit(v[near], i[near], 1)[0])
        if self.cyc_lines:
            self.ax.legend(loc="upper left", fontsize=7, ncol=min(4, len(self.cyc_lines) + 1))
        spread = (float(np.std(g_cyc) / abs(np.mean(g_cyc))) if len(g_cyc) > 1 and np.mean(g_cyc) != 0 else None)
        if res.get("coef") is not None and m.any():
            vv = np.linspace(v[m].min(), v[m].max(), 200)
            self.l_fit.set_data(vv, np.polyval(res["coef"], vv) * 1e-3)
            c3, c2, g0, _ = res["coef"]
            if g0 > 0:
                self.l_gfit.set_data(vv, (g0 + 2 * c2 * vv + 3 * c3 * vv ** 2) / g0)
            b = res.get("bins")
            if b is not None and len(b["V"]):
                self.l_g.set_data(b["V"], b["G_rel"])
                g = np.asarray(b["G_rel"])
                g = g[np.isfinite(g)]
                if len(g):
                    self.axg.set_ylim(min(0.0, float(np.percentile(g, 2))), max(2.0, float(np.percentile(g, 98)) * 1.1))
        if m.any():
            self.ax.set_xlim(v[m].min() - 0.05, v[m].max() + 0.05)
            self.ax.set_ylim(i[m].min() * 1.1e-3 - 0.01, i[m].max() * 1.1e-3 + 0.01)
        drift = ""
        warn = False
        if end is not None and start is not None:
            i0, i1 = float(start.get("i0", 0) or 0), float(end.get("i_end", 0) or 0)
            if i0 > 0:
                ratio = i1 / i0
                warn = abs(ratio - 1.0) > 0.3
                drift = f"   I after / before {_f(ratio, 2)}" + ("  DRIFT: the gap changed during the sweep" if warn else "")
        mis = res.get("leg_mismatch")
        zff = (pre or {}).get("zff_V_per_s") or 0.0
        ffs = f"   Z followed {zff * 60:+.2f} V/min" if zff else ""
        corr = ffs + (f"   residual drift corrected ({(pre or {}).get('drift_V_per_s', 0) * 60 - zff * 60:+.2f} V/min)"
                      if res.get("drift_corrected") else "   no drift correction")
        if str((end or {}).get("reason", "")) == "ref":
            corr += "   STOPPED: the current at the old bias moved past iv_ref_factor"
        g0 = res.get("G0_pA_per_V", float("nan"))
        r0 = 1e6 / g0 if g0 and g0 > 0 else float("nan")              # MOhm: 1 / (G0 in pA/V x 1e-12)
        self._R0 = r0 if np.isfinite(r0) else 1.0
        try:
            b0 = float((start or {}).get("bias0", float("nan")))
            r_sp = abs(b0) / float(self.app.param("setpoint_pA")) * 1e6     # bias / setpoint, MOhm
        except (TypeError, ValueError, ZeroDivisionError):
            r_sp = float("nan")
        txt = (("recording ... " if live else "") + f"{res['verdict']}   G(Vmax)/G(0) {_f(res.get('g_ratio', float('nan')), 2)}"
               f"   G(0) {_f(g0 * 1e-3, 3)} nA/V = R(0) {_f(r0, 0)} MOhm   at the setpoint {_f(r_sp, 0)} MOhm\n"
               f"up/down mismatch {_f(100 * mis, 1) if mis is not None else '-'} % (legs should coincide)"
               + (f"   G(0) spread between cycles {_f(100 * spread, 1)} %" if spread is not None else "")
               + f"   bias filter {_f(res.get('tau_s', float('nan')) * 1e3, 0)} ms{corr}{drift}")
        self.ax.set_title(txt, fontsize=9, color="#d62728" if warn else "black")

    def export_data(self):
        cur = self.current()
        if cur is None:
            return None
        t, z, i, legs, start, end, live = cur
        pre = self.state.iv_pre if live else (self.state.ivs[-1].get("pre") if self.state.ivs else None)
        res = self.analysis(t, i, legs, pre)
        tables = {}
        if "v_eff" in res:
            tables["samples"] = {"t_s": t, "z_V": z, "i_pA": i, "i_pA_drift_corrected": res.get("i_corr", i),
                                 "V_cmd": res["v_cmd"], "V_eff": res["v_eff"],
                                 "leg_0up_1down_2tail": res["leg"], "used": res["mask"].astype(int)}
            taus, mm = res.get("mismatch_by_tau", (np.array([]), np.array([])))
            tables["bias_filter_fit"] = {"tau_s": taus, "leg_mismatch": mm}
            b = res.get("bins")
            if b is not None:
                tables["binned"] = {"V": b["V"], "I_pA": b["I_pA"], "G_rel": b["G_rel"]}
        keep = {k: v for k, v in res.items() if k not in ("v_cmd", "v_eff", "leg", "i", "mask", "bins", "i_corr",
                                                          "mismatch_by_tau")}
        keep.update({"start": start, "legs": legs, "end": end, "live": live, "pre_sweep": pre})
        refs = [] if live else (self.state.ivs[-1].get("refs") or [] if self.state.ivs else [])
        if refs:
            tables["ref_bias_passes"] = {k: [r[k] for r in refs] for k in ("t", "b", "i", "ratio")}
        return "iv", tables, keep


# ======================================================================= approach speed test
class SpeedTestPlot(PlotWindow):
    """Overshoot zeta = ln(peak |I| / detection threshold) against the ramp speed: the measured trials, the line fitted
    through them, and what the model predicts (s x speed x latency). Horizontal lines: the trip margin and half of it
    (the recommended speed sits where the fit crosses the half line)."""
    name = "speedtest"
    title = "Approach speed test"
    figsize = (6.4, 4.2)
    geometry = "640x420"

    def build(self):
        self.ax = self.fig.add_subplot(111)
        self.l_pts, = self.ax.plot([], [], "o", color="tab:blue", label="measured")
        self.l_bad, = self.ax.plot([], [], "x", color="tab:red", ms=9, mew=2, label="saturated / over-range")
        self.l_fit, = self.ax.plot([], [], "-", color="k", lw=1.2, label="fit")
        self.l_model, = self.ax.plot([], [], "--", color="tab:green", lw=1.2, label="model")
        self.h_trip = self.ax.axhline(np.nan, color="tab:red", ls=":", lw=1.2, label="trip")
        self.h_half = self.ax.axhline(np.nan, color="tab:orange", ls=":", lw=1.2, label="half the trip margin")
        self.v_rec = self.ax.axvline(np.nan, color="tab:green", lw=1.0)
        self.ax.set_xlabel("ramp speed (V/s)")
        self.ax.set_ylabel("overshoot ln(peak / threshold)")
        self.ax.grid(alpha=0.3)
        self.ax.legend(loc="upper left", fontsize=8)
        self.ax.set_title("run the approach speed test (tunneling, loop closed)", fontsize=9)

    def signature(self):
        s = self.state
        return (len(s.speedtests), id(s.speedtest_result), self.app.consts.t_lat_s, self.app.consts.s())

    def export_data(self):
        res = self.state.speedtest_result
        tr = list(self.state.speedtests)
        if not tr:
            return None
        table = {k: [t.get(k) if t.get(k) is not None else np.nan for t in tr] for k in ("v", "zd", "i_det", "ipk", "z0")}
        keep = {k: v for k, v in (res or {}).items() if k not in ("trials", "v", "zeta")}
        return "speedtest", {"trials": table}, keep

    def refresh(self):
        s = self.state
        tr = list(s.speedtests)
        if not tr:
            return
        sp, df, tf = self.app.param("setpoint_pA"), self.app.param("detect_frac"), self.app.param("trip_factor")
        res = s.speedtest_result if s.speedtest_result is not None else \
            A.analyze_speedtest(tr, sp, df, tf, s_per_V=self.app.consts.s())
        thr = res.get("threshold_pA", df * sp)
        good = [t for t in tr if t.get("ipk") is not None and not t.get("sat") and not t.get("pk_sat")]
        bad = [t for t in tr if t.get("sat") or t.get("pk_sat")]
        v = np.array([t["v"] for t in good])
        z = np.array([np.log(max(t["ipk"], thr) / thr) for t in good])
        self.l_pts.set_data(v, z)
        self.l_bad.set_data([t["v"] for t in bad], [res.get("trip_margin_ln", 3.0)] * len(bad))
        vmax = max([t["v"] for t in tr] + [1.0]) * 1.3
        vv = np.linspace(0, vmax, 50)
        if res.get("ok"):
            self.l_fit.set_data(vv, res["offset_ln"] + res["slope_ln_per_Vps"] * vv)
            self.v_rec.set_xdata([res["v_recommended_Vps"]] * 2)
        c = self.app.consts
        t_lat = c.t_lat_s or M.detection_latency_s(int(self.app.param("detect_n")), adc_rate=P.rate_of(self.app.params_now()))
        self.l_model.set_data(vv, [M.overshoot_ln(x, c.s(), t_lat, self.app.param("detect_backoff_V")) for x in vv])
        tm = res.get("trip_margin_ln", float("nan"))
        self.h_trip.set_ydata([tm, tm])
        self.h_half.set_ydata([0.5 * tm, 0.5 * tm])
        self.ax.set_xlim(0, vmax)
        top = max([tm] + list(z) + [0.5]) * 1.15 if np.isfinite(tm) else max(list(z) + [1.0]) * 1.2
        self.ax.set_ylim(min(0.0, (z.min() if len(z) else 0) - 0.1), top)
        if res.get("ok"):
            lat = f"   latency {res['t_lat_s'] * 1e3:.2f} ms (model {M.detection_latency_s(int(self.app.param('detect_n')), adc_rate=P.rate_of(self.app.params_now())) * 1e3:.2f})" \
                if res.get("t_lat_s") else ""
            cond = res.get("conditions") or self.app.test_conditions()
            self.ax.set_title(f"setpoint {cond['setpoint_pA'] / 1000:g} nA, bias {cond['bias_V']:g} V, detect "
                              f"{cond['detect_frac']:g}, trip {cond['trip_factor']:g}:   "
                              f"recommended {res['v_recommended_Vps']:.3g} V/s ({res['v_recommended_Vps'] * c.kz_nm_per_V:.0f} nm/s)"
                              f"   trip at {res['v_trip_Vps']:.3g} V/s{lat}\n{len(tr)} trials, threshold {thr / 1000:.3g} nA"
                              + (f", stop: {res.get('stop_reason')}" if res.get("stop_reason") else ""), fontsize=9)
        else:
            self.ax.set_title(f"{len(tr)} trials ... {res.get('verdict', '')}", fontsize=9)


# ======================================================================= loop tuning test
def step_response_tables(runs):
    """The averaged step responses of every gain (up and down) as one table each, for the saved result."""
    out = {}
    for r in runs:
        if r.get("resp_t") is None:
            continue
        tab = {"t_ms": np.asarray(r["resp_t"]) * 1e3}
        if r.get("resp_up") is not None:
            tab["ln_up"] = np.asarray(r["resp_up"])
        if r.get("resp_down") is not None:
            tab["ln_down"] = np.asarray(r["resp_down"])
        out[f"step_x{r['mult']:g}"] = tab
    return out


class LoopTunePlot(PlotWindow):
    """Loop tuning test: for every gain multiplier the rms of ln(I/setpoint), the overshoot of the setpoint steps and
    the spectral peak (top); the step responses (bottom). The dashed line is where the model expects the loop to start
    ringing (its gain margin at the start gains)."""
    name = "looptune"
    title = "Loop tuning test"
    figsize = (6.4, 5.0)
    geometry = "640x500"

    def build(self):
        self.ax = self.fig.add_subplot(211)
        self.ax2 = self.ax.twinx()
        self.axs = self.fig.add_subplot(212)
        self.l_rms, = self.ax.semilogx([], [], "o-", color="tab:blue", label="rms ln(I/sp)")
        self.l_over, = self.ax2.semilogx([], [], "s-", color="tab:red", label="overshoot")
        self.v_model = self.ax.axvline(np.nan, color="tab:green", ls="--", lw=1.2, label="model: ringing")
        self.v_best = self.ax.axvline(np.nan, color="k", lw=1.0, label="recommended")
        self.ax.set_xlabel("gain multiplier (x the start kp_log, ki_log)")
        self.ax.set_ylabel("noise: rms of ln(I / setpoint)", color="tab:blue")
        self.ax2.set_ylabel("overshoot of the setpoint step", color="tab:red")
        self.ax.grid(alpha=0.3, which="both")
        self.ax.legend(loc="upper left", fontsize=8)
        self.axs.set_xlabel("time after the step up (ms), mean of the steps of each gain")
        self.axs.set_ylabel("ln(I / setpoint)")
        self.axs.grid(alpha=0.3)
        self.ax.set_title("run the loop tuning test (tunneling, loop closed)", fontsize=9)
        self.step_lines = []

    def signature(self):
        r = self.state.loop_tune_result
        live = self.state.loop_tune_live
        return (id(r), self.state.calib_busy, len(live) if live else 0)

    def current(self):
        """The final result, or while the test runs the gain settings done so far."""
        res = self.state.loop_tune_result
        if res is not None:
            return res
        live, meta = self.state.loop_tune_live, self.state.loop_tune_meta
        if live and meta:
            from . import analysis as A_
            out = dict(A_.analyze_loop_tune(list(live)))
            out.update(meta)
            out["runs"] = list(live)
            out["verdict"] = f"running ... {len(live)} gain setting(s) done"
            out.pop("mult", None)
            return out
        return None

    def export_data(self):
        res = self.state.loop_tune_result
        if not res:
            return None
        runs = res.get("runs", [])
        table = {k: [r.get(k) if r.get(k) is not None else np.nan for r in runs]
                 for k in ("mult", "kp_log", "ki_log", "rms", "overshoot", "overshoot_raw", "rise_s", "peak_ratio",
                           "ms_model")}
        keep = {k: v for k, v in res.items() if k not in ("runs", "best")}
        return "looptune", {"runs": table, **step_response_tables(runs)}, keep

    def refresh(self):
        res = self.current()
        if not res:
            return
        runs = [r for r in res.get("runs", []) if r.get("rms") is not None]
        if not runs:
            self.ax.set_title(res.get("verdict", ""), fontsize=9)
            return
        m = np.array([r["mult"] for r in runs])
        self.l_rms.set_data(m, [r["rms"] for r in runs])
        self.l_over.set_data(m, [r.get("overshoot") or 0 for r in runs])
        for ax in (self.ax, self.ax2):
            ax.relim()
            ax.autoscale_view()
        self.ax.set_xlim(m.min() / 1.3, m.max() * 1.3)
        p = self.app.params_now()
        p.update({"loop_log": 1, "kp_log": res["kp_log0"], "ki_log": res["ki_log0"]})
        gm = M.loop_prediction(self.app.consts, p)["gm"]
        self.v_model.set_xdata([gm, gm] if np.isfinite(gm) else [np.nan, np.nan])
        self.v_best.set_xdata([res.get("mult", np.nan)] * 2)
        for ln in self.step_lines:
            ln.remove()
        self.step_lines = []
        colors = __import__("matplotlib").colormaps["tab10"].colors     # clearly different base colours
        for k, r in enumerate(runs):
            if r.get("resp_t") is None or r.get("resp_up") is None:
                continue
            n = r.get("n_steps") or 1
            ms = f" Ms {r['ms_model']:.2f}" if r.get("ms_model") is not None else ""
            (ln,) = self.axs.plot(np.asarray(r["resp_t"]) * 1e3, r["resp_up"], lw=1.4, color=colors[k % len(colors)],
                                  label=f"x{r['mult']:g}{ms}" + (f" ({n} steps)" if k == 0 and n > 1 else ""))
            self.step_lines.append(ln)
        self.axs.relim()
        self.axs.autoscale_view()
        self.axs.legend(loc="lower right", fontsize=7, ncol=3)
        onset = res.get("onset_mult")
        self.ax.set_title(f"{res.get('verdict', '')}\nmodel expects ringing at x{gm:.2g}" +
                          (f", measured x{onset:g}" if onset else ""), fontsize=9)


# ======================================================================= noise spectrum
class NoisePlot(PlotWindow):
    """Spectra of a raw stream (command stream <s>): current in pA/sqrt(Hz), Z in pm/sqrt(Hz) with the Z constant.
    Lines at 50 Hz and its harmonics come from mains pickup; other sharp lines are mechanical or electrical
    resonances."""
    name = "noise"
    title = "Noise spectrum"
    figsize = (6.4, 4.6)
    geometry = "640x450"

    def build(self):
        self.axi = self.fig.add_subplot(211)
        self.axz = self.fig.add_subplot(212, sharex=self.axi)
        self.l_i, = self.axi.loglog([], [], lw=0.9, color="tab:blue")
        self.l_z, = self.axz.loglog([], [], lw=0.9, color="tab:gray")
        for ax in (self.axi, self.axz):
            for f in (50, 100, 150):
                ax.axvline(f, color="tab:red", ls=":", lw=0.8)
            ax.grid(alpha=0.3, which="both")
        self.axi.set_ylabel("current (pA/rtHz)")
        self.axz.set_ylabel("Z (pm/rtHz)")
        self.axz.set_xlabel("frequency (Hz)")
        self.note = self.axz.text(0.02, 0.9, "", transform=self.axz.transAxes, fontsize=9, va="top")
        self.axi.set_title("run 'Noise spectrum' (any state; loop closed for the Z spectrum)", fontsize=9)

    def signature(self):
        return (len(self.state.spectra), self.state.nm_per_V)

    def analysis(self):
        if not self.state.spectra:
            return None, None
        d = self.state.spectra[-1]
        return d, A.noise_spectrum(d["t"], d["i"], d["z"])

    def refresh(self):
        d, ns = self.analysis()
        if d is None:
            return
        if not ns.get("ok"):
            self.axi.set_title(ns.get("verdict", ""), fontsize=9)
            return
        f, k = ns["f"][1:], self.state.nm_per_V * 1000.0          # pm per V
        ai, az = ns["asd_i"][1:], ns["asd_z"][1:] * k
        self.l_i.set_data(f, np.maximum(ai, 1e-6))
        self.l_z.set_data(f, np.maximum(az, 1e-6))
        self.axi.set_xlim(f[0], f[-1])
        self.axi.set_ylim(max(ai.min(), 1e-4) * 0.5, ai.max() * 2)
        self.axz.set_ylim(max(az.min(), 1e-4) * 0.5, max(az.max(), 1e-3) * 2)
        loop = int(d["start"].get("fb", 0) or 0) == 1
        self.note.set_text("" if loop else "Z held (loop open): only the current spectrum is meaningful")
        pk = ", ".join(f"{p['f']:.1f} Hz{' (mains)' if p['mains'] else ''}" for p in ns["peaks"]) or "none"
        self.axi.set_title(f"{d['start'].get('state', '')}, loop {'closed' if loop else 'open'}, {len(d['t'])} samples   "
                           f"I {_f(ns['rms_i_pA'], 2)} pA rms   Z {_f(ns['rms_z_V'] * k, 1)} pm rms\nlines: {pk}", fontsize=9)

    def export_data(self):
        d, ns = self.analysis()
        if d is None:
            return None
        tables = {"samples": {"t_s": d["t"], "i_pA": d["i"], "z_V": d["z"], "flags": d["flags"]}}
        if ns.get("ok"):
            tables["spectrum"] = {"f_Hz": ns["f"], "asd_i_pA_rtHz": ns["asd_i"], "asd_z_V_rtHz": ns["asd_z"],
                                  "asd_z_pm_rtHz": ns["asd_z"] * self.state.nm_per_V * 1000.0}
        keep = {k: v for k, v in ns.items() if k not in ("f", "asd_i", "asd_z")}
        keep.update({"start": d["start"], "end": d["end"], "nm_per_V_z": self.state.nm_per_V})
        return "noise", tables, keep


PLOTS = {c.name: c for c in (CurrentPlot, PiezoPlot, DecayPlot, ApproachPlot,
                             ScanImagePlot, CurrentImagePlot, LineProfilePlot, CalibPlot, StepcalPlot,
                             IvPlot, NoisePlot, SpeedTestPlot, LoopTunePlot)}
PLOT_LABELS = {"current": "Current", "piezo": "Piezo Z X Y", "decay": "Decay", "approach": "Approach",
               "scan": "Scan image", "current_image": "Current image", "profile": "Line profile",
               "calib": "Setpoint steps", "stepcal": "Step size test", "iv": "I-V sweep", "noise": "Noise spectrum",
               "speedtest": "Approach speed test", "looptune": "Loop tuning test"}

# Mode selectors: toggle buttons in the control window. Exactly one mode is active; it opens its plots and
# closes all the others. Every experiment shows the piezo and current plots plus its own.
MODES = {
    "approach": ("approach", "piezo", "current"),
    "general": ("piezo", "current"),
    "scan": ("piezo", "current", "scan", "current_image", "profile"),
    "decay": ("piezo", "current", "decay"),
    "calib": ("piezo", "current", "calib"),
    "stepcal": ("piezo", "current", "stepcal"),
    "iv": ("piezo", "current", "iv"),
    "noise": ("piezo", "current", "noise"),
    "speedtest": ("piezo", "current", "speedtest"),
    "looptune": ("piezo", "current", "looptune"),
}
MODE_LABELS = {"approach": "Approach", "general": "General", "scan": "Scan", "decay": "Decay test",
               "calib": "Setpoint steps", "stepcal": "Step size test", "iv": "I-V sweep", "noise": "Noise spectrum",
               "speedtest": "Speed test", "looptune": "Loop tuning"}
PLOT_ALIASES = {"z": "piezo", "x": "piezo", "y": "piezo"}      # X, Y and Z share the piezo window
