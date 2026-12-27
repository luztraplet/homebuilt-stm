"""
Control window (Tkinter): one column of collapsible sections, every field maps to a firmware command or parameter.
Next to the fields the model (model.py) shows what the settings should do: loop margins, approach overshoot and
coverage, scan resolution. Plot windows are opened on demand (plots.py).

Sections: Connection, Readout, Bias and feedback, Coarse motion and approach (manual / automatic), Scan,
Calibration and tests, Plot modes, Command line.
"""

import json
import math
import subprocess
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import messagebox, scrolledtext, ttk

from . import alarm as AL
from . import analysis as A
from . import calib as C
from . import export as X
from . import model as M
from . import plots as PL
from . import protocol as P
from .link import FirmwareError, Link, SafetyError
from .state import State
from .widgets import Tooltip

FB_FIELDS = ["setpoint_pA", "kp", "ki", "kp_log", "ki_log", "trip_factor"]
APPROACH_FIELDS = ["approach_speed_Vps", "approach_span_V", "detect_frac", "units_per_move", "approach_mid_V",
                   "detect_n", "detect_backoff_V"]
SCAN_FIELDS = ["scan_size_V", "line_time_s", "scan_nx", "scan_ny", "scan_x0_V", "scan_y0_V", "scan_loop_scale",
               "scan_tilt_x", "scan_tilt_y", "scan_angle_deg", "scan_guard_factor", "scan_flyback_factor"]
SD_CHOICES = ["1  (off)", "2", "4", "8", "16"]
ADC_CHOICES = ["128  (1.7 kS/s)", "64  (3.3 kS/s)"]
SECTION_COLORS = {"connection": "#37474f", "readout": "#455a64", "feedback": "#1565c0", "coarse": "#ef6c00",
                  "scan": "#6a1b9a", "calibration": "#00838f", "plots": "#546e7a"}
SCAN_MODES = ["0  constant current", "1  slow loop / constant height", "2  Z held (no loop, also retracted)"]

STATE_COLORS = {"OFF": "#888888", "IDLE": "#1f77b4", "APPROACH": "#ff7f0e", "TUNNELING": "#2ca02c",
                "SCANNING": "#9467bd", "UNLOAD": "#ff7f0e", "CALIB": "#17becf", "FAULT": "#d62728"}
RED = "#d62728"
# Information lines are folded at one common width: the window width minus this margin (section padding, scrollbar)
TEXT_MARGIN_PX = 70
WRAP_LABELS = ("l_status", "l_fault", "l_read", "l_drift", "l_noise", "l_imax", "l_bias", "l_loop", "l_home", "l_cov",
               "l_appr", "l_res", "l_scan", "l_const", "l_kzcomb", "l_cal", "l_step", "l_speed", "l_tune", "l_cmdhead")

HELP = """Everything typed here goes to the firmware, except these GUI commands:
  help                         this text;  'h' asks the firmware for its own command list
  plot <name>, plots           open a plot window / list them;  close <name>
  mode <m> [<m> ...], mode off plot modes (approach, general, scan, decay, ...)
  export <plot>                like the Export button of that window
  window <s>                   time window of the live plots
  quit
Keys in a plot window (click into it first; its Keys button lists those of that window):
  f freeze/unfreeze   a autoscale on/off   w time window 2..120 s   z zero the offset (time plots)
  l plane levelling   m line levelling     b backward pass (scan images); levelling is display only
Parameters (the firmware answers in this log):
  param <name> <value>         set one, e.g.  param setpoint_pA 1000   (units are those of the table: pA, V, V/s ...)
  param <name>                 read one, e.g. param kp_log     ->  # param kp_log=0.0025
  param                        list all parameters
  ?                            status line: state, X/Y/Z, bias, peak current, and every parameter
Other firmware commands: p 1, zeroi, bias <V>, step <n>, approach, fb 0|1, scan, retract, ... ('h' lists them).
Names, units and ranges of every parameter: Firmware/commands_and_parameters.md"""


class Section:
    """A group with a full-width coloured header bar (one colour per section) and a body that fills the window
    width. Clicking the bar collapses the group, unless collapsible is False (the Connection group)."""

    def __init__(self, app, parent, key, title, collapsible=True):
        self.app, self.key, self.title, self.collapsible = app, key, title, collapsible
        color = SECTION_COLORS.get(key, "#455a64")
        self.outer = tk.Frame(parent, bd=1, relief="solid", highlightthickness=0)
        self.outer.pack(fill=tk.X, padx=4, pady=(6, 0))
        self.lbl = tk.Label(self.outer, text="", font=("TkDefaultFont", 10, "bold"), fg="white", bg=color,
                            cursor="hand2" if collapsible else "", anchor="w", padx=6, pady=2)
        self.lbl.pack(fill=tk.X)
        if collapsible:
            self.lbl.bind("<Button-1>", lambda e: self.toggle())
        self.body = ttk.Frame(self.outer, padding=(8, 3, 4, 4))
        self.collapsed = collapsible and bool(app.settings.get("collapsed", {}).get(key, False))
        self._show()

    def _show(self):
        mark = ("\u25b8 " if self.collapsed else "\u25be ") if self.collapsible else ""
        self.lbl.config(text=mark + self.title)
        if self.collapsed:
            self.body.pack_forget()
        else:
            self.body.pack(fill=tk.X)

    def toggle(self):
        self.collapsed = not self.collapsed
        self.app.settings.setdefault("collapsed", {})[self.key] = self.collapsed
        self.app.save_settings()
        self._show()


def grid_fill(frame, ncols):
    """Spread a grid over the whole width: every column may grow."""
    for c in range(ncols):
        frame.columnconfigure(c, weight=1)


class App:
    def __init__(self, port="", speedup=1.0, gap_nm=600.0, data_root=None, open_plots=(), connect=False, mode=None,
                 sim_kz=None, sim_drift=0.0):
        self.root = tk.Tk()
        self.root.title("STM control")
        self.root.geometry("780x940")
        self.data_root = data_root
        self.settings_path = X.DATA_ROOT / "settings.json" if data_root is None else Path(data_root) / "settings.json"
        self.settings = self.load_settings()
        self.migrate_settings()
        self.consts = self.load_constants()
        self.state = State(autosave=True, data_root=data_root,
                           nm_per_V=self.consts.kz_nm_per_V,
                           nm_per_V_lat=float(self.settings.get("nm_per_V_lat", P.NM_PER_V_LAT)),
                           snapshot_fn=lambda: self.settings_snapshot(fresh=False),
                           lowpass_sigma=float(self.settings.get("lowpass_sigma", 1.0)))
        # simulator options: command line only (python -m stm --port SIM --speedup 10 --gap 600 --kz 28 --drift 0)
        self.sim_opts = {"speedup": speedup, "gap_nm": gap_nm, "drift_nm_per_s": sim_drift, "kz_nm_per_V": sim_kz}
        self.link = None
        self.plots = {}
        self.window_s = float(self.settings.get("window", 10.0))
        self.vars = {}
        self.scales = {}                  # GUI value = parameter value * scale (nA fields)
        self.status_msg = ""
        self._log_seen = 0
        self._last_poll = 0.0
        self._asked_power = False
        self._t = {}                      # time of the last click on a toggle (the status poll does not undo it)
        self._approach_seen = 0
        self._alarm_win = None
        self.alarm = AL.Alarm(bell=self.root.bell)
        self.alarm_log = []               # (time, pattern) of every alarm (tests, and the log)
        self._restore_step_mode = None
        self._step_test_nm = 200.0
        self._git = None
        threading.Thread(target=self._git_info, daemon=True).start()
        self.abort_evt = threading.Event()
        self.build(port or self.settings.get("port", "SIM"))
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self._after = {}                                   # timer ids, cancelled on close
        self._after["plot"] = self.root.after(100, self.plot_tick)
        self._after["tick"] = self.root.after(200, self.tick)
        self.modes = []                                  # enabled plot modes, in the order they were switched on
        if mode:
            self.root.after(300, lambda: self.set_modes(mode.split(",")))
        for name in open_plots:
            self.open_plot(name)
        if connect:
            self.root.after(300, self.connect)

    # ================================================================== settings
    def load_settings(self):
        try:
            return json.loads(self.settings_path.read_text())
        except Exception:
            return {}

    def migrate_settings(self):
        """Drop settings that must not survive: dir_invert (a wiring parameter, not a GUI setting), parameters that
        are not in the table (crashtest, hold_current, stepcal_speed_Vps, trip_pA). scan_repeat_line 1 from an
        older settings file becomes scan_raster 1."""
        params = self.settings.setdefault("params", {})
        if "scan_raster" not in params and int(params.get("scan_repeat_line", 0) or 0):
            params["scan_raster"] = 1
        for k in list(params):
            if k not in P.PARAMS or k == "dir_invert":
                params.pop(k)
        self.settings.pop("stepper_normal", None)

    def save_settings(self):
        try:
            self.settings_path.parent.mkdir(parents=True, exist_ok=True)
            self.settings["window"] = self.window_s
            self.settings_path.write_text(json.dumps(self.settings, indent=1))
        except Exception as exc:
            if hasattr(self, "state"):
                self.state.add_log(f"could not save settings: {exc}")

    def load_constants(self):
        """The model constants. The Z constant sets the approach safety margins, so a display-only
        nm_per_V_z from a settings file without a "model" entry is not trusted: the working value (protocol.NM_PER_V
        with its uncertainty) is used until a step test or a typed value replaces it."""
        m = self.settings.get("model")
        if m is None:
            c = M.Constants(kz_nm_per_V=P.NM_PER_V, kz_uncert=P.KZ_UNCERT)
            self.settings["nm_per_V_z"] = P.NM_PER_V
            return c
        c = M.Constants(kz_nm_per_V=float(m.get("kz_nm_per_V", P.NM_PER_V)), kz_uncert=float(m.get("kz_uncert", P.KZ_UNCERT)))
        for k in ("s_per_V", "s_source", "phi_eV", "step_uncert", "t_lat_s", "loop_gain_corr"):
            if m.get(k) is not None:
                setattr(c, k, m[k])
        return c

    def save_constants(self):
        c = self.consts
        self.settings["model"] = {"kz_nm_per_V": c.kz_nm_per_V, "kz_uncert": c.kz_uncert, "s_per_V": c.s_per_V,
                                  "s_source": c.s_source, "phi_eV": c.phi_eV, "step_uncert": c.step_uncert,
                                  "t_lat_s": c.t_lat_s, "loop_gain_corr": c.loop_gain_corr}
        self.settings["nm_per_V_z"] = c.kz_nm_per_V
        self.save_settings()

    def param(self, name):
        """Current value of a firmware parameter: the firmware's own report, else what was typed, else the default."""
        try:
            return float(self.state.status[name])
        except (KeyError, ValueError):
            return float(self.settings.get("params", {}).get(name, P.PARAMS[name][0]))

    def params_now(self):
        """Every parameter, with the typed (not yet sent) entries taking precedence: what the model should predict."""
        out = {k: self.param(k) for k in P.PARAMS}
        for n in self.vars:
            try:
                out[n] = float(self.vars[n].get()) / self.scales.get(n, 1.0)
            except ValueError:
                pass
        if hasattr(self, "v_raster"):                   # the raster dropdown, as picked (sent with the next scan)
            out["scan_raster"] = float(self.scan_raster())
        return out

    def _git_info(self):
        try:
            cwd = str(X.DATA_ROOT.parent)
            rev = subprocess.run(["git", "rev-parse", "--short", "HEAD"], capture_output=True, text=True, timeout=3,
                                 cwd=cwd).stdout.strip() or None
            dirty = bool(subprocess.run(["git", "status", "--porcelain", "--untracked-files=no"], capture_output=True,
                                        text=True, timeout=3, cwd=cwd).stdout.strip())
            self._git = {"git_rev": rev, "uncommitted_changes": dirty}
        except Exception:
            self._git = {"git_rev": None, "uncommitted_changes": None}

    # ================================================================== layout
    def build(self, port):
        r = self.root
        r.bind("<Escape>", lambda e: self.retract())
        # command line and status at the bottom (always visible), the sections scroll above
        self.build_connection(r, port)                     # pinned at the top, never scrolls away, never collapses
        self.l_status = ttk.Label(r, text="", anchor="w")
        self.l_status.pack(side=tk.BOTTOM, fill=tk.X, padx=6)
        cmdf = ttk.Frame(r)
        cmdf.pack(side=tk.BOTTOM, fill=tk.BOTH, padx=4)
        canvas = tk.Canvas(r, highlightthickness=0)
        sb = ttk.Scrollbar(r, orient="vertical", command=canvas.yview)
        canvas.configure(yscrollcommand=sb.set)
        sb.pack(side=tk.RIGHT, fill=tk.Y)
        canvas.pack(side=tk.TOP, fill=tk.BOTH, expand=True)
        top = ttk.Frame(canvas)
        win = canvas.create_window((0, 0), window=top, anchor="nw")
        top.bind("<Configure>", lambda e: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.bind("<Configure>", lambda e: canvas.itemconfigure(win, width=e.width))

        def wheel(e):
            try:
                if e.widget.winfo_toplevel() is r:
                    canvas.yview_scroll(int(-e.delta / 120) or (-1 if e.delta > 0 else 1), "units")
            except (tk.TclError, AttributeError):
                pass
        r.bind_all("<MouseWheel>", wheel, add="+")
        self.canvas = canvas

        self.build_readout(top)
        self.build_feedback(top)
        self.build_coarse(top)
        self.build_scan(top)
        self.build_calibration(top)
        self.build_plot_modes(top)
        self.build_command_line(cmdf)
        # one text width for every information line: the window width minus the margins, folded onto more lines
        self._wrap_labels = [getattr(self, n) for n in WRAP_LABELS]
        self._wrap_w = None
        self.apply_wrap(780)
        r.bind("<Configure>", lambda e: self.apply_wrap(e.width) if e.widget is r else None, add="+")

    def apply_wrap(self, width):
        w = max(320, int(width) - TEXT_MARGIN_PX)
        if w == self._wrap_w:
            return
        self._wrap_w = w
        for lbl in self._wrap_labels:
            try:
                lbl.configure(wraplength=w, justify="left")
            except tk.TclError:
                pass

    def build_connection(self, top, port):
        f = Section(self, top, "connection", "Connection", collapsible=False).body
        self.v_port = tk.StringVar(value=port)
        ttk.Label(f, text="port").grid(row=0, column=0, sticky="e")
        ttk.Entry(f, textvariable=self.v_port, width=10).grid(row=0, column=1, sticky="w")
        ttk.Button(f, text="Connect", command=self.connect).grid(row=0, column=2, padx=4, sticky="ew")
        ttk.Button(f, text="Disconnect", command=self.disconnect).grid(row=0, column=3, sticky="ew")
        self.btn_retract = tk.Button(f, text="RETRACT (Esc)", bg=RED, fg="white", width=14, command=self.retract)
        self.btn_retract.grid(row=0, column=4, padx=8, sticky="e")
        ttk.Button(f, text="Power on", command=self.power_on).grid(row=1, column=0, pady=3, sticky="ew")
        ttk.Button(f, text="Power off", command=lambda: self.cmd("p 0")).grid(row=1, column=1, sticky="ew")
        self.l_state = tk.Label(f, text="NOT CONNECTED", width=16, fg="white", bg="#888888",
                                font=("TkDefaultFont", 10, "bold"))
        self.l_state.grid(row=1, column=2, columnspan=2, padx=6, sticky="ew")
        self.l_fault = ttk.Label(f, text="", foreground=RED)
        self.l_fault.grid(row=2, column=0, columnspan=5, sticky="w")
        grid_fill(f, 5)

    def build_readout(self, top):
        f = Section(self, top, "readout", "Readout").body
        self.l_read = ttk.Label(f, text="", font=("Courier", 10))
        self.l_read.pack(anchor="w")
        self.l_drift = ttk.Label(f, text="", font=("Courier", 10))
        self.l_drift.pack(anchor="w")
        self.l_noise = ttk.Label(f, text="", font=("Courier", 10))
        self.l_noise.pack(anchor="w")
        self.l_imax = tk.Label(f, text="session max |I|: -", font=("Courier", 10), anchor="w")
        self.l_imax.pack(anchor="w")
        g = ttk.Frame(f)
        g.pack(anchor="w", pady=2)
        self.v_stream = tk.StringVar(value=str(self.settings.get("stream_s", 5)))
        ttk.Button(g, text="Noise spectrum", command=self.run_stream).pack(side=tk.LEFT)
        ttk.Label(g, text="seconds").pack(side=tk.LEFT, padx=(6, 2))
        ttk.Entry(g, textvariable=self.v_stream, width=5).pack(side=tk.LEFT)

    def build_feedback(self, top):
        body = Section(self, top, "feedback", "Bias and feedback").body
        # bias
        f = ttk.LabelFrame(body, text="Bias")
        f.pack(fill=tk.X, pady=2)
        self.v_bias = tk.StringVar(value=str(self.settings.get("bias", 0.2)))
        ttk.Label(f, text="bias (V)").grid(row=0, column=0, sticky="e")
        e = ttk.Entry(f, textvariable=self.v_bias, width=9)
        e.grid(row=0, column=1, sticky="ew")
        e.bind("<Return>", lambda ev: self.set_bias())
        ttk.Button(f, text="Set bias", command=self.set_bias).grid(row=0, column=2, padx=3, sticky="ew")
        ttk.Button(f, text="Zero current (zeroi)", command=lambda: self.cmd("zeroi")).grid(row=0, column=3, sticky="ew")
        self.l_bias = ttk.Label(f, text="")
        self.l_bias.grid(row=1, column=0, columnspan=4, sticky="w")
        grid_fill(f, 4)
        # setpoint and protection
        f = ttk.LabelFrame(body, text="Setpoint and tip protection")
        f.pack(fill=tk.X, pady=2)
        self.pentry(f, 0, 0, "setpoint_pA", "setpoint (nA)", scale=1e-3)
        self.pentry(f, 0, 2, "trip_factor", "trip factor (0 = off)")
        self.l_trip_abs = ttk.Label(f, text="")
        self.l_trip_abs.grid(row=0, column=4, sticky="w")
        Tooltip(self.l_trip_abs, "With the loop closed the tip is retracted (FAULT) when |I| goes above trip factor x "
                                 "setpoint. A factor, so the protection scales with the setpoint.")
        grid_fill(f, 5)
        # loop on / off
        f = ttk.LabelFrame(body, text="Loop")
        f.pack(fill=tk.X, pady=2)
        ttk.Button(f, text="Loop on", command=lambda: self.cmd_seq(self.param_cmds(FB_FIELDS) + ["fb 1"])).grid(
            row=0, column=0, sticky="ew")
        ttk.Button(f, text="Loop off", command=lambda: self.cmd("fb 0")).grid(row=0, column=1, sticky="ew", padx=3)
        self.v_loglp = tk.IntVar(value=0)                     # never remembered: follows the firmware status
        ttk.Checkbutton(f, text="logarithmic loop (gain independent of the current)", variable=self.v_loglp,
                        command=lambda: self.set_toggle("loop_log", self.v_loglp)).grid(row=0, column=2, sticky="w")
        g = ttk.Frame(f)
        g.grid(row=0, column=3, sticky="e")
        ttk.Label(g, text="DAC sigma-delta 1/").pack(side=tk.LEFT)
        self.v_sd = tk.StringVar(value=SD_CHOICES[0])
        cb = ttk.Combobox(g, textvariable=self.v_sd, values=SD_CHOICES, state="readonly", width=7)
        cb.pack(side=tk.LEFT)
        cb.bind("<<ComboboxSelected>>", lambda ev: self.set_sd())
        Tooltip(g, "First-order sigma-delta modulation (error-feedback noise shaping) of the X, Y and Z DAC codes, never "
                   "the bias: the 20 kHz DAC carries the fraction of a step from update to update, so on average the drive "
                   "resolves 1/div of a step (305 uV). About 12 DAC updates fall into one ADC sample, so more than 8-16 "
                   "gains nothing. 1 = off. Check the noise spectrum with it on and off first.")
        self.l_loop = tk.Label(f, text="", anchor="w", justify="left")
        self.l_loop.grid(row=1, column=0, columnspan=4, sticky="w")
        grid_fill(f, 4)
        # gains
        f = ttk.LabelFrame(body, text="Loop gains")
        f.pack(fill=tk.X, pady=2)
        self.pentry(f, 0, 0, "kp", "Kp (V/pA)")
        self.pentry(f, 0, 2, "ki", "Ki (V/pA/s)")
        self.pentry(f, 1, 0, "kp_log", "Kp log (V/ln)")
        self.pentry(f, 1, 2, "ki_log", "Ki log (V/ln/s)")
        ttk.Button(f, text="Auto loop gain", command=self.auto_gain).grid(row=0, column=4, rowspan=2, sticky="nsew", padx=3)
        b = ttk.Button(f, text="Suggest log gains (Ms <= 1.5)", command=self.suggest_ms_gains)
        b.grid(row=2, column=0, columnspan=2, sticky="ew", pady=2)
        Tooltip(b, "Fills Kp log and Ki log (does not send them) with the gains the loop model finds for GM >= 3, "
                   "PM >= 60 deg and peak sensitivity Ms <= 1.5 at the measured decay constant and the chosen ADC rate: "
                   "the largest integral gain within those limits. Press Enter in a field to send it.")
        ttk.Label(f, text="ADC rate").grid(row=2, column=2, sticky="e")
        self.v_adc = tk.StringVar(value=ADC_CHOICES[0])
        self.cb_adc = ttk.Combobox(f, textvariable=self.v_adc, values=ADC_CHOICES, state="readonly", width=20)
        self.cb_adc.grid(row=2, column=3, columnspan=2, sticky="ew")
        self.cb_adc.bind("<<ComboboxSelected>>", lambda ev: self.set_adc())
        Tooltip(self.cb_adc, "LTC2440 oversampling: OSR 128 (1.7 kS/s, 3.5 uV ADC noise) or OSR 64 (about 3.3 kS/s, "
                             "23 uV). OSR 64 halves the one-sample dead time of the loop. Only with the loop open.")
        self.l_adc = ttk.Label(f, text="")
        self.l_adc.grid(row=3, column=0, columnspan=5, sticky="w")
        grid_fill(f, 5)

    def build_coarse(self, top):
        body = Section(self, top, "coarse", "Coarse motion and approach").body
        f = ttk.LabelFrame(body, text="Manual")
        f.pack(fill=tk.X, pady=2)
        self.v_step = tk.StringVar(value="10")
        ttk.Label(f, text="units").grid(row=0, column=0, sticky="e")
        ttk.Entry(f, textvariable=self.v_step, width=6).grid(row=0, column=1, sticky="ew")
        self.b_step = ttk.Button(f, text="Step forward", command=lambda: self.step_clicked(back=False))
        self.b_step.grid(row=0, column=2, padx=3, sticky="ew")
        self.b_back = ttk.Button(f, text="Step back", command=lambda: self.step_clicked(back=True))
        self.b_back.grid(row=0, column=3, sticky="ew")
        ttk.Button(f, text="Set home", command=lambda: self.cmd("home")).grid(row=0, column=4, padx=3, sticky="ew")
        ttk.Button(f, text="UNLOAD (to home)", command=self.unload).grid(row=0, column=5, sticky="ew")
        self.l_home = ttk.Label(f, text="units since home: 0")
        self.l_home.grid(row=1, column=0, columnspan=6, sticky="w")
        grid_fill(f, 6)

        f = ttk.LabelFrame(body, text="Automatic approach")
        f.pack(fill=tk.X, pady=2)
        self.pentry(f, 0, 0, "approach_speed_Vps", "ramp speed (V/s)")
        self.pentry(f, 0, 2, "approach_span_V", "ramp span (V)")
        self.pentry(f, 0, 4, "detect_frac", "detect factor")
        self.l_det_abs = ttk.Label(f, text="")
        self.l_det_abs.grid(row=0, column=6, sticky="w")
        Tooltip(self.l_det_abs, "The approach stops ramping when |I| reaches detect factor x setpoint (and closes the loop).")
        self.pentry(f, 1, 0, "units_per_move", "units per ramp")
        self.v_autounits = tk.IntVar(value=int(self.settings.get("auto_units", 1)))
        ttk.Checkbutton(f, text="auto (largest safe)", variable=self.v_autounits,
                        command=self._remember_toggles).grid(row=1, column=2, columnspan=2, sticky="w")
        self.pentry(f, 1, 4, "detect_n", "detect samples")
        self.v_center = tk.IntVar(value=int(self.settings.get("params", {}).get("approach_center", 0)))
        ttk.Checkbutton(f, text="centred window", variable=self.v_center,
                        command=lambda: self.set_toggle("approach_center", self.v_center, remember=True)).grid(
            row=2, column=0, columnspan=2, sticky="w")
        self.pentry(f, 2, 2, "approach_mid_V", "mid (V)")
        self.pentry(f, 2, 4, "detect_backoff_V", "back-off (V)")
        ttk.Button(f, text="Approach", command=self.run_approach).grid(row=3, column=0, sticky="ew", pady=3)
        self.v_alarm = tk.IntVar(value=int(self.settings.get("alarm", 1)))
        ttk.Checkbutton(f, text="alarm (> 10 steps)", variable=self.v_alarm,
                        command=self._remember_toggles).grid(row=3, column=1, columnspan=2, sticky="w")
        ttk.Button(f, text="Test sound", command=lambda: self.sound_alarm("tunneling", test=True)).grid(
            row=3, column=3, sticky="ew")
        self.l_cov = tk.Label(f, text="", anchor="w", justify="left")
        self.l_cov.grid(row=4, column=0, columnspan=6, sticky="w")
        self.l_appr = tk.Label(f, text="", anchor="w", justify="left")
        self.l_appr.grid(row=5, column=0, columnspan=7, sticky="w")
        grid_fill(f, 7)

    def build_scan(self, top):
        f = Section(self, top, "scan", "Scan").body
        self.pentry(f, 0, 0, "scan_size_V", "size (V)")
        self.pentry(f, 0, 2, "line_time_s", "line time (s)")
        self.l_nm = ttk.Label(f, text="")
        self.l_nm.grid(row=0, column=4, columnspan=2, sticky="w")
        self.pentry(f, 1, 0, "scan_nx", "pixels x")
        self.pentry(f, 1, 2, "scan_ny", "lines")
        self.v_sigma = tk.StringVar(value=f"{self.state.lowpass_sigma:g}")
        lbl = ttk.Label(f, text="low-pass sigma (px)")
        lbl.grid(row=1, column=4, sticky="e")
        Tooltip(lbl, "Width (in pixels) of the Gaussian blur of the extra low-pass figure saved with every scan; the raw "
                     "data are never changed. A period of P pixels survives if sigma < 0.13 P (the -3 dB point is at a "
                     "period of 7.5 sigma). HOPG at 64 px over about 3 nm has a period of about 5 px: sigma 0.7-1.")
        e = ttk.Entry(f, textvariable=self.v_sigma, width=6)
        e.grid(row=1, column=5, sticky="ew")
        e.bind("<FocusOut>", lambda ev: self.set_sigma())
        e.bind("<Return>", lambda ev: self.set_sigma())
        self.pentry(f, 2, 0, "scan_x0_V", "offset X (V)")
        self.pentry(f, 2, 2, "scan_y0_V", "offset Y (V)")
        ttk.Label(f, text="raster").grid(row=3, column=0, sticky="e")
        r0 = int(self.settings.get("params", {}).get("scan_raster", 0))
        self.v_raster = tk.StringVar(value=P.SCAN_RASTERS[r0 if 0 <= r0 < len(P.SCAN_RASTERS) else 0])
        cbr = ttk.Combobox(f, textvariable=self.v_raster, values=P.SCAN_RASTERS, state="readonly", width=30)
        cbr.grid(row=3, column=1, columnspan=3, sticky="ew")
        cbr.bind("<<ComboboxSelected>>", lambda ev: self.set_scan_raster())
        Tooltip(cbr, "How the lines are scanned. The moves that are not recorded (to the first corner, to the next "
                     "line, the flyback) follow a raised cosine, so the piezo is not kicked at their start and end.\n"
                     "0 forward/backward: every line forward and backward at the same Y (two images to compare).\n"
                     "1 same line: the slow axis does not advance, the same line again and again. Real features form "
                     "vertical stripes, drift slants them, noise does not repeat.\n"
                     "2 serpentine: every line once, the direction alternates; all lines in one image, half the time "
                     "of 0 (the loop lag shifts odd and even lines against each other).\n"
                     "3 fast flyback: forward recorded, then back to the line start in line time / flyback speed, "
                     "not recorded, together with the move to the next line.")
        self._t_raster = 0.0
        self.pentry(f, 3, 4, "scan_flyback_factor", "flyback speed (x)")
        ttk.Label(f, text="mode").grid(row=4, column=0, sticky="e")
        self.v_mode = tk.StringVar(value=SCAN_MODES[int(self.settings.get("params", {}).get("scan_mode", 0))])
        cb = ttk.Combobox(f, textvariable=self.v_mode, values=SCAN_MODES, state="readonly", width=30)
        cb.grid(row=4, column=1, columnspan=3, sticky="ew")
        cb.bind("<<ComboboxSelected>>", lambda ev: self.set_scan_mode())
        self.pentry(f, 4, 4, "scan_loop_scale", "slow-loop factor")
        self.pentry(f, 5, 0, "scan_tilt_x", "tilt X (V/V)")
        self.pentry(f, 5, 2, "scan_tilt_y", "tilt Y (V/V)")
        ttk.Button(f, text="Tilt from last scan", command=self.tilt_from_scan).grid(row=5, column=4, sticky="ew")
        ttk.Button(f, text="No tilt", command=lambda: self.set_tilt(0.0, 0.0)).grid(row=5, column=5, sticky="ew")
        self.pentry(f, 6, 0, "scan_angle_deg", "rotation (deg)")
        self.v_swap = tk.IntVar(value=int(self.settings.get("params", {}).get("scan_swap_xy", 0)))
        cbs = ttk.Checkbutton(f, text="swap X/Y (fast axis Y)", variable=self.v_swap,
                              command=lambda: self.set_toggle("scan_swap_xy", self.v_swap, remember=True))
        cbs.grid(row=6, column=2, columnspan=2, sticky="w")
        Tooltip(cbs, "The fast axis runs along Y (before the rotation). The image keeps the fast axis to the right.")
        self.pentry(f, 6, 4, "scan_guard_factor", "edge guard (x sp, 0 = off)")
        ttk.Button(f, text="Start scan", command=self.run_scan).grid(row=7, column=0, pady=3, sticky="ew")
        ttk.Button(f, text="Stop scan", command=lambda: self.cmd("scan stop")).grid(row=7, column=1, sticky="ew")
        ttk.Button(f, text="Resolution ...", command=self.show_resolution).grid(row=7, column=5, sticky="ew")
        self.l_res = tk.Label(f, text="", anchor="w", justify="left")
        self.l_res.grid(row=8, column=0, columnspan=6, sticky="w")
        self.l_scan = ttk.Label(f, text="no scan")
        self.l_scan.grid(row=9, column=0, columnspan=6, sticky="w")
        grid_fill(f, 6)

    def build_calibration(self, top):
        body = Section(self, top, "calibration", "Calibration and tests").body
        # constants of the model
        f = ttk.LabelFrame(body, text="Constants (provisional until measured)")
        f.pack(fill=tk.X, pady=2)
        self.v_kz = tk.StringVar(value=f"{self.consts.kz_nm_per_V:g}")
        self.v_kzu = tk.StringVar(value=f"{self.consts.kz_uncert * 100:g}")
        self.v_klat = tk.StringVar(value=f"{self.state.nm_per_V_lat:g}")
        for col, (lbl, var) in enumerate((("Z (nm/V)", self.v_kz), ("+- (%)", self.v_kzu), ("lateral (nm/V)", self.v_klat))):
            ttk.Label(f, text=lbl).grid(row=0, column=2 * col, sticky="e")
            e = ttk.Entry(f, textvariable=var, width=8)
            e.grid(row=0, column=2 * col + 1, sticky="ew")
            e.bind("<Return>", lambda ev: self.apply_constants())
            e.bind("<FocusOut>", lambda ev: self.apply_constants())
        ttk.Button(f, text="Piezo constant ...", command=self.show_kz_window).grid(row=1, column=4, columnspan=2,
                                                                                  sticky="ew", pady=2)
        self.l_const = tk.Label(f, text="", anchor="w", justify="left")
        self.l_const.grid(row=2, column=0, columnspan=6, sticky="w")
        self.l_kzcomb = tk.Label(f, text="", anchor="w", justify="left")
        self.l_kzcomb.grid(row=1, column=0, columnspan=4, sticky="w")
        grid_fill(f, 6)
        # decay test
        f = ttk.LabelFrame(body, text="Decay test (I against Z, loop open for a moment)")
        f.pack(fill=tk.X, pady=2)
        self.pentry(f, 0, 0, "decay_span_V", "span (V)")
        self.pentry(f, 0, 2, "decay_speed_Vps", "speed (V/s)")
        ttk.Button(f, text="Decay test", command=self.run_decay).grid(row=0, column=4, columnspan=2, sticky="ew")
        grid_fill(f, 6)
        # setpoint steps
        f = ttk.LabelFrame(body, text="Setpoint-step test: decay constant (decades/V) with the loop closed")
        f.pack(fill=tk.X, pady=2)
        self.v_cfac = tk.StringVar(value=str(self.settings.get("calib_factor", 10.0)))
        self.v_cper = tk.StringVar(value=str(self.settings.get("calib_period", 0.6)))
        self.v_ccyc = tk.StringVar(value=str(self.settings.get("calib_cycles", 8)))
        for col, (lbl, var) in enumerate((("factor", self.v_cfac), ("period (s)", self.v_cper), ("cycles", self.v_ccyc))):
            ttk.Label(f, text=lbl).grid(row=0, column=2 * col, sticky="e")
            ttk.Entry(f, textvariable=var, width=6).grid(row=0, column=2 * col + 1, sticky="ew")
        ttk.Button(f, text="Run", command=self.run_calibration).grid(row=1, column=0, sticky="ew")
        ttk.Button(f, text="Abort", command=lambda: self.abort_evt.set()).grid(row=1, column=1, sticky="ew", padx=3)
        self.l_cal = tk.Label(f, text="loop closed, tunneling, drift below about 0.1 V/min; about 10 s", anchor="w",
                              justify="left")
        self.l_cal.grid(row=2, column=0, columnspan=6, sticky="w")
        grid_fill(f, 6)
        # step size and backlash
        f = ttk.LabelFrame(body, text="Step size and backlash test: Z constant from the coarse step (start in tunneling)")
        f.pack(fill=tk.X, pady=2)
        self.v_scn = tk.StringVar(value=str(self.settings.get("step_test_max", 25)))
        ttk.Label(f, text="max reverse units (200 nm)").grid(row=0, column=0, sticky="e")
        ttk.Entry(f, textvariable=self.v_scn, width=6).grid(row=0, column=1, sticky="ew")
        ttk.Button(f, text="Run", command=self.run_stepcal).grid(row=0, column=2, sticky="ew", padx=3)
        self.l_step = tk.Label(f, text=("reverse one unit per probe until the surface leaves the Z range (or the maximum); "
                                        "forward until the surface is back within 1 V of the start, or until one more unit "
                                        "could reach the retracted tip; then a normal approach"),
                               anchor="w", justify="left")
        self.l_step.grid(row=1, column=0, columnspan=6, sticky="w")
        grid_fill(f, 6)
        # I-V
        f = ttk.LabelFrame(body, text="I-V sweep (loop open; drift and bias filter corrected in the analysis)")
        f.pack(fill=tk.X, pady=2)
        self.pentry(f, 0, 0, "iv_min_V", "from (V)")
        self.pentry(f, 0, 2, "iv_max_V", "to (V)")
        self.pentry(f, 0, 4, "iv_time_s", "time per leg (s)")
        self.pentry(f, 1, 0, "iv_cycles", "cycles")
        self.pentry(f, 1, 2, "iv_ref_factor", "stop if I at old bias x")
        self.v_iv_ff = tk.IntVar(value=int(self.settings.get("iv_drift_ff", 1)))
        ttk.Checkbutton(f, text="Z follows the drift (rate of the last 30 s, loop closed)", variable=self.v_iv_ff,
                        command=self._remember_toggles).grid(row=2, column=0, columnspan=4, sticky="w")
        ttk.Button(f, text="I-V sweep", command=self.run_iv).grid(row=1, column=4, columnspan=2, sticky="ew")
        grid_fill(f, 6)
        # approach speed
        f = ttk.LabelFrame(body, text="Approach speed test: overshoot against ramp speed (start in tunneling)")
        f.pack(fill=tk.X, pady=2)
        self.v_spt_dz = tk.StringVar(value=str(self.settings.get("speedtest_dz", 1.5)))
        self.v_spt_vmax = tk.StringVar(value=str(self.settings.get("speedtest_vmax", 10.0)))
        ttk.Label(f, text="retract dz (V)").grid(row=0, column=0, sticky="e")
        ttk.Entry(f, textvariable=self.v_spt_dz, width=6).grid(row=0, column=1, sticky="ew")
        ttk.Label(f, text="max speed (V/s)").grid(row=0, column=2, sticky="e")
        ttk.Entry(f, textvariable=self.v_spt_vmax, width=6).grid(row=0, column=3, sticky="ew")
        ttk.Button(f, text="Run", command=self.run_speed_test).grid(row=1, column=0, sticky="ew")
        ttk.Button(f, text="Abort", command=lambda: self.abort_evt.set()).grid(row=1, column=1, sticky="ew", padx=3)
        ttk.Button(f, text="Use result", command=self.use_speed_test).grid(row=1, column=2, columnspan=2, sticky="ew")
        self.l_speed = tk.Label(f, text="starts at the approach ramp speed, x1.4 per step, stops at half the trip margin",
                                anchor="w", justify="left")
        self.l_speed.grid(row=2, column=0, columnspan=6, sticky="w")
        grid_fill(f, 6)
        # loop tuning
        f = ttk.LabelFrame(body, text="Loop tuning test: log-loop gains from setpoint steps (start in tunneling)")
        f.pack(fill=tk.X, pady=2)
        self.v_tune_ratio = tk.StringVar(value=str(self.settings.get("tune_ratio", 2.0)))
        ttk.Label(f, text="setpoint step (x)").grid(row=0, column=0, sticky="e")
        ttk.Entry(f, textvariable=self.v_tune_ratio, width=6).grid(row=0, column=1, sticky="ew")
        ttk.Button(f, text="Run", command=self.run_loop_tune).grid(row=0, column=2, sticky="ew", padx=3)
        ttk.Button(f, text="Abort", command=lambda: self.abort_evt.set()).grid(row=0, column=3, sticky="ew")
        ttk.Button(f, text="Use result", command=self.use_loop_tune).grid(row=0, column=4, columnspan=2, sticky="ew")
        self.v_tune_all = tk.IntVar(value=int(self.settings.get("tune_run_all", 0)))
        ttk.Checkbutton(f, text="run all gains (stop on a trip only)", variable=self.v_tune_all).grid(
            row=1, column=0, columnspan=3, sticky="w")
        self.v_tune_pick = tk.StringVar(value="")
        ttk.Label(f, text="use gain").grid(row=1, column=3, sticky="e")
        self.cb_tune_pick = ttk.Combobox(f, textvariable=self.v_tune_pick, width=6, state="readonly", values=())
        self.cb_tune_pick.grid(row=1, column=4, sticky="ew")
        ttk.Button(f, text="Use", command=self.use_loop_tune_pick).grid(row=1, column=5, sticky="ew")
        self.l_tune = tk.Label(f, text=("log loop, gains x0.25 ... x4 of the present kp_log, ki_log; at each 3 setpoint "
                                        "steps up and back, averaged; keeps the quietest gain at most half of the one "
                                        "that rings; or pick a gain by eye"), anchor="w", justify="left")
        self.l_tune.grid(row=2, column=0, columnspan=6, sticky="w")
        grid_fill(f, 6)

    def build_plot_modes(self, top):
        f = Section(self, top, "plots", "Plot modes (toggles, any combination)").body
        self.v_modes = {}
        self.mode_buttons = {}
        rows = (("approach", "general", "scan", "noise"), ("decay", "iv", "calib", "stepcal"), ("speedtest", "looptune"))
        for r_, names in enumerate(rows):
            for col, name in enumerate(names):
                self.mode_buttons[name] = self._mode_button(f, name, r_, col)
        self.v_win = tk.StringVar(value=str(self.window_s))
        ttk.Label(f, text="window (s)").grid(row=2, column=2, sticky="e")
        e = ttk.Entry(f, textvariable=self.v_win, width=6)
        e.grid(row=2, column=3, sticky="w")
        e.bind("<Return>", lambda ev: self.set_window(self.v_win.get()))
        ttk.Label(f, text="keys in the plot windows (f freeze, a autoscale, ...): click into a window, see its Keys button").grid(
            row=3, column=0, columnspan=4, sticky="w")
        grid_fill(f, 4)

    def build_command_line(self, f):
        self.l_cmdhead = tk.Label(f, text=("Command line:  set  param <name> <value>   read  param <name>   "
                                           "all  param  or  ?   (help: type help)"),
                                  font=("TkDefaultFont", 9, "bold"), anchor="w", justify="left")
        self.l_cmdhead.pack(anchor="w")
        self.v_cmd = tk.StringVar()
        e = ttk.Entry(f, textvariable=self.v_cmd)
        e.pack(fill=tk.X)
        e.bind("<Return>", self.on_command)
        self.log = scrolledtext.ScrolledText(f, height=8, font=("Courier", 9))
        self.log.pack(fill=tk.BOTH, expand=True)

    def _mode_button(self, parent, name, row, col):
        self.v_modes[name] = tk.IntVar(value=0)
        b = tk.Checkbutton(parent, text=PL.MODE_LABELS[name], indicatoron=False, width=16, variable=self.v_modes[name],
                           selectcolor="#9ecae1", command=lambda n=name: self.toggle_mode(n))
        b.grid(row=row, column=col, padx=2, pady=2, sticky="ew")
        return b

    def pentry(self, parent, row, col, name, label, scale=1.0):
        lo = P.PARAMS[name]
        default = self.settings.get("params", {}).get(name, lo[0])
        v = tk.StringVar(value=f"{default * scale:g}")
        self.vars[name] = v
        self.scales[name] = scale
        ttk.Label(parent, text=label).grid(row=row, column=col, sticky="e", padx=2)
        e = ttk.Entry(parent, textvariable=v, width=9)
        e.grid(row=row, column=col + 1, sticky="ew", padx=(0, 4))
        e.bind("<Return>", lambda ev, n=name: self.send_param(n))
        e.bind("<FocusOut>", lambda ev, n=name: self.send_param(n, only_if_changed=True))

    # ================================================================== commands
    def cmd(self, text, quiet=False):
        """Send a command from a worker thread so the window never blocks."""
        if self.link is None:
            self.status_msg = "not connected"
            return

        def work():
            try:
                rep = self.link.cmd(text, check=False)
                if rep and not rep.ok:
                    self.status_msg = f"'{text}': {rep.text}"
                elif not quiet:
                    self.status_msg = f"ok: {text}"
            except (FirmwareError, SafetyError) as exc:
                self.status_msg = str(exc)
        threading.Thread(target=work, daemon=True).start()

    def cmd_seq(self, cmds, then=None):
        """Send several commands strictly in order from ONE worker thread (the first refusal stops the
        sequence). Buttons that depend on typed fields use this so the values are in place first."""
        cmds = [c for c in cmds if c]
        if self.link is None:
            self.status_msg = "not connected"
            return
        if not cmds:
            return

        def work():
            for text in cmds:
                try:
                    rep = self.link.cmd(text, check=False)
                except (FirmwareError, SafetyError) as exc:
                    self.status_msg = str(exc)
                    return
                if rep and not rep.ok:
                    self.status_msg = f"'{text}': {rep.text}"
                    return
            self.status_msg = f"ok: {cmds[-1]}"
            if then is not None:
                then()
        threading.Thread(target=work, daemon=True).start()

    def entry_value(self, name):
        """Parameter value (firmware units) typed into the entry, or None (and a status message)."""
        try:
            v = float(self.vars[name].get()) / self.scales.get(name, 1.0)
        except ValueError:
            self.status_msg = f"{name}: not a number"
            return None
        ok, msg = P.check_param(name, v)
        if not ok:
            self.status_msg = msg
            return None
        return v

    def param_cmds(self, names, force=False):
        """'param ...' commands for the entries in names that changed since they were last sent
        (all of them if force). Updates the remembered values."""
        saved = self.settings.setdefault("params", {})
        out = []
        for n in names:
            v = self.entry_value(n)
            if v is None:
                continue
            known = saved.get(n, P.PARAMS[n][0])
            if force or abs(known - v) > 1e-12 * max(1.0, abs(v)):
                out.append(P.cmd_param(n, v))
                saved[n] = v
        if out:
            self.save_settings()
        return out

    def send_param(self, name, only_if_changed=False):
        v = self.entry_value(name)
        if v is None:
            return
        saved = self.settings.setdefault("params", {})
        if only_if_changed and saved.get(name) == v:
            return
        if only_if_changed and name not in saved and v == P.PARAMS[name][0]:
            return
        saved[name] = v
        self.save_settings()
        self.cmd(P.cmd_param(name, v), quiet=True)

    def set_field(self, name, value, send=True):
        """Put a value into an entry (firmware units) and send it."""
        self.vars[name].set(f"{value * self.scales.get(name, 1.0):.6g}")
        if send:
            self.send_param(name)

    def set_toggle(self, name, var, remember=False):
        """A checkbox that is a firmware parameter. remember: also re-sent after a reconnect."""
        self._t[name] = time.time()
        v = int(var.get())
        if remember:
            self.settings.setdefault("params", {})[name] = v
            self.save_settings()
        self.cmd(f"param {name} {v}", quiet=True)

    def set_adc(self):
        osr = int(self.v_adc.get().split()[0])
        if self.state.status.get("fb") == "1":
            self.status_msg = "ADC rate: open the loop first (Loop off), then change it"
            self.sync_adc(force=True)
            return
        self._t["adc_osr"] = time.time()
        self.cmd(f"param adc_osr {osr}")

    def sync_adc(self, force=False):
        """The selector follows the firmware (unless just changed by hand), and is disabled with the loop closed."""
        st = self.state.status
        if force or time.time() - self._t.get("adc_osr", 0) > 2.0:
            try:
                osr = int(float(st.get("adc_osr", 128)))
            except ValueError:
                osr = 128
            want = next((c for c in ADC_CHOICES if int(c.split()[0]) == osr), ADC_CHOICES[0])
            if self.v_adc.get() != want:
                self.v_adc.set(want)
        self.cb_adc.config(state="disabled" if st.get("fb") == "1" else "readonly")
        rate = st.get("rate")
        p = self.params_now()
        self.l_adc.config(text=f"ADC: nominal {P.rate_of(p):.0f} S/s" + (f", measured {float(rate):.0f} S/s" if rate else ""))

    def suggest_ms_gains(self):
        """Fill kp_log, ki_log from the loop model: GM >= 3, PM >= 60 deg, Ms <= 1.5 at the chosen ADC rate."""
        s, src = self.known_decay_constant()
        if s is None:
            self.status_msg = "suggest gains: " + src
            return
        s_eff = s * self.consts.loop_gain_corr
        rate = P.rate_of(self.params_now())
        res = M.suggest_gains(s_eff, rate)
        if res is None:
            self.status_msg = f"suggest gains: no gains meet GM >= 3, PM >= 60, Ms <= 1.5 at s {s_eff:.0f}/V"
            return
        kp, ki, m = res
        self.vars["kp_log"].set(f"{kp:.3g}")
        self.vars["ki_log"].set(f"{ki:.3g}")
        self.status_msg = (f"suggested (not sent): kp_log {kp:.3g}, ki_log {ki:.3g} at s {s_eff:.0f}/V ({src}), ADC "
                           f"{rate:.0f} S/s: crossover {m['f_c_Hz']:.0f} Hz, GM {m['gm']:.1f}, PM {m['pm_deg']:.0f} deg, "
                           f"Ms {m['ms']:.2f}. Press Enter in the fields to send.")

    def set_sd(self):
        self._t["dac_sd_div"] = time.time()
        div = int(self.v_sd.get().split()[0])
        self.cmd(f"param dac_sd_div {div}", quiet=True)

    def _remember_toggles(self):
        self.settings["auto_units"] = int(self.v_autounits.get())
        self.settings["alarm"] = int(self.v_alarm.get())
        if hasattr(self, "v_iv_ff"):
            self.settings["iv_drift_ff"] = int(self.v_iv_ff.get())
        self.save_settings()

    def retract(self):
        if self.link is not None:
            self.link.send_now("retract")
            self.status_msg = "RETRACT sent"

    def power_on(self):
        if str(self.v_port.get()).upper() != "SIM" and not self._asked_power:
            if not messagebox.askokcancel(
                    "Power on", "The analog boards are about to be powered.\n\nMake sure no DAC output is "
                                "wired into the ADC receiver (the DAC may sit at its reset code for ~2 ms)."):
                return
            self._asked_power = True
        self.cmd("p 1")

    def set_bias(self):
        try:
            v = float(self.v_bias.get())
        except ValueError:
            self.status_msg = "bias must be a number"
            return
        self.settings["bias"] = v
        self.save_settings()
        self.cmd(P.cmd_bias(v))

    def set_loop_log(self):
        self.set_toggle("loop_log", self.v_loglp)

    def step_clicked(self, back=False):
        try:
            n = int(float(self.v_step.get()))
        except ValueError:
            self.status_msg = "units must be a whole number"
            return
        if n == 0:
            self.status_msg = "units must not be 0"
            return
        self.cmd(P.cmd_step(n, back=back))

    def unload(self):
        self.cmd(P.cmd_unload(self.state.units_since_home))

    # ================================================================== constants and model
    def apply_constants(self):
        """Z constant (with its uncertainty) and lateral constant from the entries: used by the model, the nm axes,
        titles and the Gwyddion export."""
        try:
            kz, ku, kl = float(self.v_kz.get()), float(self.v_kzu.get()) / 100.0, float(self.v_klat.get())
        except ValueError:
            self.status_msg = "calibration constants must be numbers"
            return
        if not (0.1 <= kz <= 2000 and 0.1 <= kl <= 2000 and 0.0 <= ku < 0.9):
            self.status_msg = "constants: 0.1 .. 2000 nm/V, uncertainty 0 .. 90 %"
            return
        c = self.consts
        if (kz, ku, kl) != (c.kz_nm_per_V, c.kz_uncert, self.state.nm_per_V_lat):
            c.kz_nm_per_V, c.kz_uncert = kz, ku
            self.state.nm_per_V, self.state.nm_per_V_lat = kz, kl
            self.settings["nm_per_V_lat"] = kl
            self.save_constants()
            for p in self.plots.values():
                p._sig = None

    def set_constant_kz(self, kz, unc=None):
        self.v_kz.set(f"{kz:.4g}")
        if unc is not None:
            self.v_kzu.set(f"{100 * unc:.3g}")
        self.apply_constants()

    def model_prediction(self):
        """Loop, approach and coverage predictions for the typed settings (cached until something changes)."""
        p = self.params_now()
        try:
            bias = float(self.v_bias.get())
        except ValueError:
            bias = 0.2
        c = self.consts
        key = (tuple(sorted(p.items())), bias, c.kz_nm_per_V, c.kz_uncert, c.s_per_V, c.t_lat_s, c.loop_gain_corr, c.phi_eV)
        if getattr(self, "_pred_key", None) == key:
            return self._pred
        loop = M.loop_prediction(c, p)
        appr = M.approach_prediction(c, p["approach_speed_Vps"], p["setpoint_pA"], p["detect_frac"], p["trip_factor"],
                                     bias, int(p["detect_n"]), p["detect_backoff_V"], adc_rate=P.rate_of(p))
        span = p["approach_span_V"]
        cov = M.coverage_plan(c, span, p["step_mode"], int(p["units_per_move"]))
        res = M.resolution(c, p)
        self._pred_key, self._pred = key, {"loop": loop, "approach": appr, "coverage": cov, "res": res, "params": p}
        return self._pred

    def refresh_model(self):
        pr = self.model_prediction()
        lp, ap, cov, res, p = pr["loop"], pr["approach"], pr["coverage"], pr["res"], pr["params"]
        c = self.consts
        bad = lp["verdict"] in ("unstable", "ringing")
        gm = "inf" if not math.isfinite(lp["gm"]) else f"{lp['gm']:.2g}"
        self.l_loop.config(
            text=(f"model ({'log' if p['loop_log'] > 0.5 else 'linear'} loop at {p['setpoint_pA'] / 1000:g} nA, "
                  f"s {lp['s_per_V']:.0f}/V): gain per sample P {lp['gp']:.2f} (keep P below 0.5), I {lp['gi']:.3f}, "
                  f"crossover {lp['f_c_Hz']:.0f} Hz, gain margin {gm}, phase margin {lp['pm_deg']:.0f} deg, "
                  f"Ms {lp['ms']:.2f} at {lp['f_ms_Hz']:.0f} Hz (ADC {lp['adc_rate']:.0f} S/s): "
                  f"{lp['verdict'].upper()}  [ok: GM >= 3, PM >= 60, Ms <= 1.5]"),
            fg=RED if bad else "black")
        sp_nA = p["setpoint_pA"] / 1000.0
        self.l_trip_abs.config(text=(f"-> trip at {p['trip_factor'] * sp_nA:.3g} nA" if p["trip_factor"] > 0
                                     else "-> trip OFF"))
        self.l_det_abs.config(text=f"-> {p['detect_frac'] * sp_nA:.3g} nA")
        units = int(p["units_per_move"])
        auto = bool(self.v_autounits.get())
        win = (f"window {p['approach_mid_V'] - span_half(p):+.1f} .. {p['approach_mid_V'] + span_half(p):+.1f} V"
               if p["approach_center"] > 0.5 else f"span {p['approach_span_V']:g} V")
        self.l_cov.config(
            text=(f"coverage ({win}): ramp sees >= {cov['covered_nm']:.0f} nm (kz {c.kz_nm_per_V:g} nm/V -{100 * c.kz_uncert:.0f} %), "
                  f"{units} unit(s) move <= {cov['move_nm']:.0f} nm: {'OK' if cov['ok'] else 'NOT COVERED'}; "
                  f"largest safe: {cov['max_units']} unit(s)" + ("  [auto]" if auto else "") +
                  f"   ~{M.approach_time_per_step_s(p) * 100 / 60 / max(units if not auto else max(cov['max_units'], 1), 1) * (200.0 / cov['step_nm']):.0f} min per 20 um"),
            fg=RED if (not cov["ok"] and not auto) else "black")
        warn = ap["peak_pA"] > 0.5 * ap["trip_pA"]
        try:
            bias = float(self.v_bias.get())
        except ValueError:
            bias = float("nan")
        trip_txt = (f"trip {p['trip_factor']:g} x {sp_nA:g} nA = {ap['trip_pA'] / 1000:.3g} nA" if p["trip_factor"] > 0
                    else "trip off")
        self.l_appr.config(
            text=(f"model inputs: threshold {p['detect_frac']:g} x {sp_nA:g} nA = {ap['threshold_pA'] / 1000:.3g} nA, "
                  f"{trip_txt}, point contact G0 x bias {bias:g} V = {ap['contact_pA'] / 1e6:.3g} uA, "
                  f"latency {ap['t_lat_s'] * 1e3:.1f} ms{' (measured)' if c.t_lat_s else ''}, s {ap['s_per_V']:.0f}/V\n"
                  f"at {p['approach_speed_Vps']:g} V/s the overshoot peaks near {ap['peak_pA'] / 1000:.3g} nA; trip "
                  f"reached at {ap['v_trip_Vps']:.2g} V/s, recommended <= {ap['v_recommended_Vps']:.2g} V/s"),
            fg=RED if warn else "black")
        self.l_res.config(text=M.resolution_text(res), fg=RED if res["warnings"] else "black")
        src = (f"measured: {c.s_source}" if c.s_per_V else f"model: 2 kappa x kz with an assumed barrier {c.phi_eV:g} eV")
        self.l_const.config(text=(f"s = {c.s():.0f}/V ({src});  decades/V = s / ln 10 = {M.decades_per_V(c.s()):.0f} "
                                  f"(calculated);  barrier phi = (s / (2 x 5.123 x kz))^2 = "
                                  f"{M.phi_from(c.s(), c.kz_nm_per_V):.2f} eV (calculated from s and kz {c.kz_nm_per_V:g} nm/V)"
                                  + (f";  loop gain correction x{c.loop_gain_corr:.2g} (loop tuning)" if c.loop_gain_corr != 1.0 else "")))
        est = self.kz_combined()
        if est.get("ok"):
            self.l_kzcomb.config(text=(f"tests combined: {est['kz_nm_per_V']:.1f} nm/V +-{100 * est['kz_rel']:.0f} %"
                                       + (f"  ({len(est['warnings'])} warning(s))" if est["warnings"] else "")
                                       + ("  - not applied" if abs(est["kz_nm_per_V"] - c.kz_nm_per_V) > 0.05 else "")),
                                 fg=RED if est["warnings"] else "black")
        else:
            self.l_kzcomb.config(text="no test recorded yet", fg="black")

    def show_resolution(self):
        res = self.model_prediction()["res"]
        c = self.consts
        rows = [
            ("pixel step", f"{res['px_V'] * 1e3:.4g} mV = {res['px_lsb']:.3g} DAC LSB (X LSB {P.DAC_LSB_V['X'] * 1e6:.0f} uV, "
                           f"electrode x{P.ELECTRODE_GAIN['X']:g}) = {res['px_nm'] * 1e3:.3g} pm at the provisional lateral constant"),
            ("samples per pixel", f"{res['samples_per_px']:.3g} (ADC {res['adc_rate']:.0f} S/s)   pixel rate {res['px_rate_Hz']:.4g} px/s"),
            ("Z DAC step", f"{res['z_lsb_V'] * 1e6:.0f} uV = {res['z_lsb_pm']:.3g} pm at {c.kz_nm_per_V:g} nm/V = "
                           f"{res['z_lsb_current_pct']:.3g} % of the current per step (s {c.s():.0f}/V)"),
            ("Z resolution", f"{res['z_res_V'] * 1e6:.3g} uV = {res['z_res_pm']:.3g} pm "
                             f"({'sigma-delta 1/' + format(res['sd_div'], 'g') + ' of a step, averaged over ' + format(res['dither_ticks'], '.1f') + ' DAC updates per ADC sample' if res['dither'] else 'sigma-delta off: one DAC step'})"),
            ("bias DAC step", f"{res['bias_lsb_uV']:.0f} uV"),
            ("ADC", f"one count {res['adc_lsb_fA']:.2f} fA, but the electronic noise is {res['noise_sample_pA']:.1f} pA rms "
                    f"per sample; a pixel averages {res['samples_per_px']:.3g} samples, so its noise is 1.9 pA / sqrt(N) = "
                    f"{res['noise_px_pA']:.2g} pA ({100 * res['noise_px_rel']:.2g} % of the setpoint): the current "
                    "resolution of one pixel"),
            ("loop", f"bandwidth {res['loop_bw_Hz']:.3g} Hz: Z follows features longer than {res['loop_follows_px']:.3g} px "
                     f"= {res['loop_follows_pm']:.0f} pm (provisional lateral constant); shorter ones show in the current"),
            ("image time", f"{res['image_s']:.0f} s ({P.SCAN_RASTERS[self.scan_raster()].split(None, 1)[1]} raster)"),
        ]
        win = tk.Toplevel(self.root)
        win.title("STM: resolution of the present settings")
        for r_, (a, b) in enumerate(rows):
            ttk.Label(win, text=a, font=("TkDefaultFont", 9, "bold")).grid(row=r_, column=0, sticky="nw", padx=6, pady=2)
            ttk.Label(win, text=b, wraplength=620, justify="left").grid(row=r_, column=1, sticky="w", padx=6, pady=2)
        if res["warnings"]:
            ttk.Label(win, text="; ".join(res["warnings"]), foreground=RED).grid(row=len(rows), column=0, columnspan=2,
                                                                                  sticky="w", padx=6)
        return win

    # ================================================================== actions
    def run_approach(self):
        """Approach with the typed settings. The coverage planner decides the units per ramp (auto) or refuses a
        setting that could step past distance the ramp has not looked at."""
        self.enable_mode("approach")
        names = list(APPROACH_FIELDS)
        p = self.params_now()
        c = self.consts
        if self.v_autounits.get():
            cov = M.coverage_plan(c, p["approach_span_V"], p["step_mode"], 1)
            if cov["max_units"] < 1:
                self.status_msg = (f"approach refused: the ramp ({p['approach_span_V']:g} V) does not cover one unit at "
                                   f"kz {c.kz_nm_per_V:g} nm/V -{100 * c.kz_uncert:.0f} % (needs {cov['min_span_V']:.1f} V)")
                return
            self.set_field("units_per_move", cov["max_units"], send=False)
        else:
            cov = M.coverage_plan(c, p["approach_span_V"], p["step_mode"], int(p["units_per_move"]))
            if not cov["ok"]:
                self.status_msg = (f"approach refused: {int(p['units_per_move'])} unit(s) can move {cov['move_nm']:.0f} nm, "
                                   f"the ramp only shows {cov['covered_nm']:.0f} nm (use 'auto' or a larger span)")
                return
        self.cmd_seq(self.param_cmds(names) + [f"param approach_center {int(self.v_center.get())}", "approach"])

    def run_scan(self):
        self.enable_mode("scan")
        self.set_sigma()
        self.cmd_seq(self.param_cmds(SCAN_FIELDS) + [f"param scan_mode {self.scan_mode()}",
                                                     f"param scan_raster {self.scan_raster()}",
                                                     f"param scan_swap_xy {int(self.v_swap.get())}", "scan"])

    def scan_mode(self):
        try:
            return int(self.v_mode.get().split()[0])
        except (ValueError, IndexError):
            return 0

    def scan_raster(self):
        try:
            return int(self.v_raster.get().split()[0])
        except (ValueError, IndexError):
            return 0

    def set_scan_raster(self):
        r = self.scan_raster()
        self._t_raster = time.time()
        self.settings.setdefault("params", {})["scan_raster"] = r
        self.save_settings()
        self.cmd(f"param scan_raster {r}", quiet=True)

    def set_scan_mode(self):
        m = self.scan_mode()
        self.settings.setdefault("params", {})["scan_mode"] = m
        self.save_settings()
        self.cmd(f"param scan_mode {m}", quiet=True)

    def set_sigma(self):
        try:
            s = max(0.0, min(10.0, float(self.v_sigma.get())))
        except ValueError:
            return
        self.state.lowpass_sigma = s
        self.settings["lowpass_sigma"] = s
        self.save_settings()

    def set_tilt(self, tx, ty):
        self.set_field("scan_tilt_x", max(-1.0, min(1.0, tx)))
        self.set_field("scan_tilt_y", max(-1.0, min(1.0, ty)))

    def tilt_from_scan(self):
        sc = self.state.scan
        if sc is None or sc.mode != 0 or not (sc.lines_done >= 3):
            self.status_msg = "tilt: needs a constant-current scan with at least 3 lines"
            return
        fit = A.fit_tilt(sc.z, sc.size_V)
        if fit is None:
            self.status_msg = "tilt: not enough pixels"
            return
        # the fit is along the scan axes (u fast, v slow): back into X and Y (rotation, swap)
        tx, ty = A.tilt_to_xy(fit["tilt_x"], fit["tilt_y"], float(sc.params.get("angle", 0.0)),
                              bool(int(sc.params.get("swap", 0))))
        # The pixels hold the total Z (loop + feed-forward), and in constant current the loop makes that total follow
        # the surface whatever feed-forward was on. The plane of the image is therefore the surface tilt itself and
        # replaces the previous value (adding to it would count the tilt twice).
        self.set_tilt(tx, ty)
        self.status_msg = f"tilt feed-forward X {tx:+.4f} V/V, Y {ty:+.4f} V/V (plane residual {fit['residual_V'] * 1e3:.2f} mV)"

    def run_decay(self):
        # the typed values go first, in order, from one thread; the decay command carries no arguments
        self.cmd_seq(self.param_cmds(["decay_span_V", "decay_speed_Vps"], force=True) + ["decay"])
        self.enable_mode("decay")

    def closed_loop_drift(self):
        """Z drift (V/s) of the last 30 s, only while tunneling with the loop closed (else None)."""
        st = self.state
        if st.sys_state != "TUNNELING" or st.status.get("fb") != "1":
            return None
        arr = st.snapshot(4000)
        return A.drift_rate(arr[:, 0], arr[:, 5], 30.0) if len(arr) > 40 else None

    def run_iv(self):
        # the Z drift of the last 30 s (loop closed): Z follows it during the sweep (feed-forward in the firmware),
        # and with the decay constant the analysis removes what is left
        drift = self.closed_loop_drift()
        zff = 0.0
        if self.v_iv_ff.get() and drift is not None:
            if abs(drift) <= 0.1:
                zff = float(drift)
            else:
                self.status_msg = f"I-V: drift {drift * 60:+.1f} V/min is too large to follow; Z is held"
        self.state.iv_pre = {"drift_V_per_s": drift, "zff_V_per_s": zff, "s_per_V": self.consts.s(),
                             "s_source": self.consts.s_source}
        names = ["iv_min_V", "iv_max_V", "iv_time_s", "iv_cycles", "iv_ref_factor"]
        cmds = self.param_cmds(names, force=True)
        if zff:
            vals = []
            for n in names[:3]:
                v = self.entry_value(n)
                vals.append(self.param(n) if v is None else v)
            cmds.append(f"iv {vals[0]:g} {vals[1]:g} {vals[2]:g} {zff:.6f}")
        else:
            cmds.append("iv")
        self.cmd_seq(cmds)
        self.enable_mode("iv")

    def run_stream(self):
        try:
            sec = float(self.v_stream.get())
        except ValueError:
            self.status_msg = "noise spectrum: seconds must be a number"
            return
        if not 0.5 <= sec <= 30.0:
            self.status_msg = "noise spectrum: 0.5 to 30 s"
            return
        self.settings["stream_s"] = sec
        self.save_settings()
        self.cmd_seq([f"stream {sec:g}"])
        self.enable_mode("noise")

    def _start_test(self, busy_text, label, mode):
        if self.link is None:
            self.status_msg = "not connected"
            return False
        if self.state.calib_busy:
            self.status_msg = "a test is already running"
            return False
        self.abort_evt = threading.Event()
        self.state.calib_busy = True
        self.enable_mode(mode)
        label.config(text=busy_text, fg="black")
        return True

    def run_calibration(self):
        """Setpoint-step test (calib.py): loop closed, drift immune, about 10 s."""
        try:
            fac, per, cyc = float(self.v_cfac.get()), float(self.v_cper.get()), int(float(self.v_ccyc.get()))
        except ValueError:
            self.status_msg = "setpoint-step settings must be numbers"
            return
        self.settings.update({"calib_factor": fac, "calib_period": per, "calib_cycles": cyc})
        self.save_settings()
        if not self._start_test("running the setpoint steps ...", self.l_cal, "calib"):
            return

        def done(res, exc):
            self.state.calib_busy = False
            if exc is not None:
                self.status_msg = f"setpoint-step test failed: {exc}"
            elif res.get("ok"):
                self.status_msg = f"setpoint-step test: {res['decades_per_V']:.0f} decades/V (saved {res.get('saved')})"
            else:
                self.status_msg = f"setpoint-step test: {res.get('verdict')}"
        threading.Thread(target=C.run_threaded, args=(self.state, self.link, fac, per, cyc, self.abort_evt, done, self.data_root),
                         daemon=True).start()

    def run_stepcal(self):
        try:
            n = int(float(self.v_scn.get()))
        except ValueError:
            self.status_msg = "max reverse units must be a number"
            return
        self.settings.update({"step_test_max": n})
        self.save_settings()
        self.enable_mode("stepcal")
        cmds = [f"param approach_speed_Vps {self.entry_value('approach_speed_Vps') or self.param('approach_speed_Vps'):g}"]
        if int(self.param("step_mode")) != 512:                 # DOUBLE only: the characterised unit (200 nm)
            cmds.append("param step_mode 512")
        self._step_test_nm = 512 * P.STEP_NM_PER_USTEP
        self.state.stepcal_nm = self._step_test_nm
        # the drift the closed loop shows before the test is subtracted from the contacts (no free drift in the fit)
        self.state.stepcal_drift = self.closed_loop_drift()
        self.cmd_seq(cmds + [f"stepcal {n}"])

    def run_speed_test(self):
        try:
            dz, vmax = float(self.v_spt_dz.get()), float(self.v_spt_vmax.get())
        except ValueError:
            self.status_msg = "speed test settings must be numbers"
            return
        v0 = self.entry_value("approach_speed_Vps") or self.param("approach_speed_Vps")
        self.settings.update({"speedtest_dz": dz, "speedtest_vmax": vmax})
        self.save_settings()
        if not self._start_test(f"running from {v0:g} V/s ...", self.l_speed, "speedtest"):
            return
        cond = self.test_conditions()                     # read the Tk fields here, never in the worker thread

        def done(res, exc):
            self.state.calib_busy = False
            if exc is not None:
                self.status_msg = f"speed test: {exc}"
            else:
                res["conditions"] = cond
                self.status_msg = f"speed test: {res.get('verdict')} ({res.get('stop_reason')})"
                self.save_test_result("speedtest", res)
        threading.Thread(target=C.threaded, args=(C.run_speed_test, self.state, self.link, self.abort_evt, done, v0),
                         kwargs={"dz": dz, "v_max": vmax, "s_per_V": self.consts.s()}, daemon=True).start()

    def run_loop_tune(self):
        try:
            ratio = float(self.v_tune_ratio.get())
        except ValueError:
            self.status_msg = "loop tuning: the setpoint step must be a number"
            return
        if not 1.1 <= ratio <= 3.0:
            self.status_msg = "loop tuning: setpoint step 1.1 .. 3"
            return
        self.settings["tune_ratio"] = ratio
        self.settings["tune_run_all"] = int(self.v_tune_all.get())
        self.save_settings()
        if not self._start_test("stepping through the gains ...", self.l_tune, "looptune"):
            return

        def done(res, exc):
            self.state.calib_busy = False
            if exc is not None:
                self.status_msg = f"loop tuning: {exc}"
            else:
                self.status_msg = f"loop tuning: {res.get('verdict')}"
                self.save_test_result("looptune", res)
        threading.Thread(target=C.threaded, args=(C.run_loop_tune, self.state, self.link, self.abort_evt, done),
                         kwargs={"ratio": ratio, "run_all": bool(self.v_tune_all.get()), "ms_of": self.model_ms_of()},
                         daemon=True).start()

    def model_ms_of(self):
        """A function (kp_log, ki_log) -> the loop model's Ms at the present decay constant and ADC rate."""
        c = M.Constants(**self.consts.__dict__)
        p = dict(self.params_now(), loop_log=1)

        def ms(kp, ki):
            return M.loop_prediction(c, dict(p, kp_log=kp, ki_log=ki))["ms"]
        return ms

    def save_test_result(self, kind, res):
        """Every test result is saved with the full settings dump (same as an Export button)."""
        tables = {}
        if kind == "speedtest":
            tr = res.get("trials", [])
            tables["trials"] = {k: [t.get(k) if t.get(k) is not None else float("nan") for t in tr]
                                for k in ("v", "zd", "i_det", "ipk", "z0")}
            tables["trials"]["end"] = [t.get("end") or "" for t in tr]
        elif kind == "looptune":
            runs = res.get("runs", [])
            tables["runs"] = {k: [r.get(k) if r.get(k) is not None else float("nan") for r in runs]
                              for k in ("mult", "kp_log", "ki_log", "rms", "overshoot", "overshoot_raw", "rise_s",
                                        "peak_ratio", "ms_model")}
            tables.update(PL.step_response_tables(runs))
        keep = {k: v for k, v in res.items() if k not in ("trials", "runs", "v", "zeta")}
        try:
            folder = X.save_experiment(kind, tables, keep, self.settings_snapshot(fresh=False),
                                       root=self.data_root or X.DATA_ROOT)
            self.state.add_log(f"{kind} saved to {folder}")
        except OSError as exc:
            self.state.add_log(f"{kind}: could not save: {exc}")

    # ---- the piezo constant from all tests (decay, setpoint steps, step size), combined in one window
    def test_conditions(self):
        p = self.params_now()
        try:
            bias = float(self.state.status.get("bias", self.v_bias.get()))
        except ValueError:
            bias = float("nan")
        return {"setpoint_pA": p["setpoint_pA"], "bias_V": bias, "detect_frac": p["detect_frac"],
                "trip_factor": p["trip_factor"]}

    def kz_records(self):
        """The recorded measurements (settings['kz_measurements']); entries in the older format are converted."""
        recs = self.settings.setdefault("kz_measurements", [])
        for r in recs:
            if "kind" not in r and "kz" in r:                    # older format: step tests only
                r.update({"kind": "step", "value": r.pop("kz"), "good": True, "included": True, "t": 0.0,
                          "detail": "earlier step test"})
        return recs

    def record_measurement(self, kind, value, rel, good, detail, when=None):
        recs = self.kz_records()
        recs.append({"kind": kind, "value": float(value), "rel": float(rel), "good": bool(good), "included": True,
                     "t": time.time(), "when": when or time.strftime("%Y-%m-%d %H:%M"), "detail": detail,
                     "conditions": self.test_conditions()})
        del recs[:-200]
        self.save_settings()
        self.state.add_log(f"recorded {M.KINDS[kind]}: {value:.4g} +-{100 * rel:.0f} % ({detail})")

    def check_new_results(self):
        """Every finished decay, setpoint-step test and step test goes into the measurement record by itself."""
        st = self.state
        n = len(st.decays)
        if n > getattr(self, "_n_decays", 0):
            self._n_decays = n
            d = st.decays[-1]
            fit = A.fit_decay_two_legs(d["t"], d["z"], d["i"], flags=d["flags"])
            if fit.get("ok") and fit["s_per_V"] > 0:
                se = fit.get("s_se", float("nan"))
                rel = max(se / fit["s_per_V"] if math.isfinite(se) else 0.2, 0.05)
                if fit["verdict"] != "exponential":
                    rel = max(rel, 0.2)
                self.record_measurement("decay", fit["s_per_V"], rel, fit["verdict"] in A.DECAY_GOOD,
                                        f"{fit['verdict']}, R2 {fit['r2']:.3f}, {fit['decades_covered']:.1f} decades")
        cal = st.calib
        if cal is not None and cal is not getattr(self, "_calib_seen", None) and not st.calib_busy:
            self._calib_seen = cal
            if cal.get("ok"):
                rel = cal.get("rel_err", float("nan"))
                rel = max(rel if math.isfinite(rel) else 0.2, 0.05)
                self.record_measurement("setpoint", cal["s_per_V"], rel, rel < 0.3,
                                        f"factor {cal.get('factor')}, {cal.get('cycles')} cycles")
        end = st.stepcal_end
        if end is not None and end != getattr(self, "_stepcal_seen", None):
            self._stepcal_seen = end
            res = A.analyze_step_test(st.stepcal, step_nm=self._step_test_nm, drift_V_per_s=st.stepcal_drift)
            if res.get("ok") and res.get("kz_source") == "forward":     # the forward step only (as the stepper report)
                unc = res["kz_rel_uncert"] if math.isfinite(res["kz_rel_uncert"]) else 0.2
                bl = [f"{res[k]:.1f}" for k in ("backlash_rev_units", "backlash_fwd_units") if res.get(k) is not None]
                rev = f", reverse {res['step_rev_V']:.2f} V" if res.get("step_rev_V") is not None else ""
                self.record_measurement("step", res["kz_nm_per_V"], max(unc, 0.02), end == "done",
                                        f"forward {res['step_V']:.2f} V per unit{rev}, backlash {'/'.join(bl)} units, "
                                        f"drift {'subtracted' if res['drift_corrected'] else 'not corrected'}, end {end}")
            elif res.get("ok"):
                self.status_msg = "step test: no forward fit, the reverse step is not recorded for the piezo constant"
        elif end is None:
            self._stepcal_seen = None

    KZ_LAST_N = 3                                          # tests of each kind that are shown and combined

    def kz_recent(self):
        """The last KZ_LAST_N records of each test kind (older ones stay in the settings file but are not used:
        they may come from another tip or another spot)."""
        recs = self.kz_records()
        out = []
        for kind in M.KINDS:
            mine = [r for r in recs if r.get("kind") == kind]
            out += sorted(mine, key=lambda r: r.get("t", 0.0))[-self.KZ_LAST_N:]
        return out

    def kz_combined(self):
        return M.kz_estimate(self.kz_recent(), phi_eV=self.consts.phi_eV)

    def apply_kz_estimate(self):
        """The only way a measured piezo constant gets into the model (and the approach planner)."""
        est = self.kz_combined()
        if not est.get("ok"):
            self.status_msg = "piezo constant: nothing to apply"
            return False
        rel = max(est["kz_rel"], 0.05)
        if est.get("s_per_V"):
            self.consts.s_per_V = float(est["s_per_V"])
            n_s = sum(1 for r in est["rows"] if r["used"] and r["kind"] != "step")
            self.consts.s_source = f"{n_s} decay / setpoint-step test(s) combined"
        self.set_constant_kz(est["kz_nm_per_V"], rel)
        self.save_constants()
        self.status_msg = (f"applied: kz {est['kz_nm_per_V']:.1f} nm/V +-{100 * rel:.0f} %"
                           + (f", s {est['s_per_V']:.0f}/V" if est.get("s_per_V") else ""))
        return True

    def show_kz_window(self):
        """Every recorded test, how it is weighted, the combined result, the warnings and the Apply button."""
        win = getattr(self, "_kz_win", None)
        try:
            alive = win is not None and win.winfo_exists()
        except tk.TclError:
            alive = False
        if alive:                                            # refill in place: the window stays where it is
            for child in win.winfo_children():
                child.destroy()
        else:
            win = tk.Toplevel(self.root)
            win.title("STM: piezo constant from all tests")
            self._kz_win = win
        est = self.kz_combined()
        txt = (f"How it is combined (inverse-variance weighting of logarithms, i.e. of relative errors):\n"
               f"  1. decay constant s: weighted mean of the decay and setpoint-step tests (each weighted 1 / error^2).\n"
               f"  2. kz from s = s / (2 x 5.123 x sqrt(phi)) with the barrier phi = {est['phi_assumed_eV']:g} eV known to a "
               f"factor {est['phi_factor']:g}: this adds about +-{50 * math.log(est['phi_factor']):.0f} % "
               f"once (all of them share the same assumption).\n"
               f"  3. kz from the step tests: weighted mean, plus {100 * est['step_sys']:.0f} % once for the length of a "
               f"unit (200 nm nominal; the stepper report found 175 to 218 nm).\n"
               f"  4. the two kz values are combined by their errors; a difference above 3 sigma is flagged.\n"
               f"Shown and used: the last {self.KZ_LAST_N} tests of each kind (older ones stay in the settings file).")
        ttk.Label(win, text=txt, justify="left", wraplength=760).grid(row=0, column=0, columnspan=8, sticky="w", padx=6, pady=4)
        hdr = ("use", "test", "when", "value", "error", "quality", "weight", "detail")
        for c_, h in enumerate(hdr):
            ttk.Label(win, text=h, font=("TkDefaultFont", 9, "bold")).grid(row=1, column=c_, sticky="w", padx=4)
        self._kz_vars = []
        for r_, row in enumerate(est["rows"]):
            v = tk.IntVar(value=1 if row.get("included", True) else 0)
            self._kz_vars.append(v)

            def toggle(rec=row, var=v):
                for x in self.kz_records():
                    if x.get("t") == rec.get("t") and x.get("value") == rec.get("value"):
                        x["included"] = bool(var.get())
                self.save_settings()
                self.show_kz_window()                        # refilled in the same window
            ttk.Checkbutton(win, variable=v, command=toggle).grid(row=r_ + 2, column=0)
            unit = "nm/V" if row["kind"] == "step" else "/V (s)"
            cells = (M.KINDS.get(row["kind"], row["kind"]), row.get("when", ""), f"{row['value']:.4g} {unit}",
                     f"+-{100 * row['rel']:.0f} %", "good" if row.get("good", True) else "poor",
                     f"{100 * row['weight']:.0f} %" if row["used"] else "-", row.get("detail", ""))
            for c_, val in enumerate(cells):
                ttk.Label(win, text=val).grid(row=r_ + 2, column=c_ + 1, sticky="w", padx=4)
        base = len(est["rows"]) + 3
        if est.get("ok"):
            res = (f"combined: kz = {est['kz_nm_per_V']:.2f} nm/V +-{100 * est['kz_rel']:.1f} %"
                   + (f"   (from the step tests {est['kz_from_steps']:.2f} +-{100 * est['kz_from_steps_rel']:.0f} %)"
                      if "kz_from_steps" in est else "")
                   + (f"   (from s {est['kz_from_s']:.2f} +-{100 * est['kz_from_s_rel']:.0f} %)" if "kz_from_s" in est else ""))
            if est.get("s_per_V"):
                res += (f"\ns = {est['s_per_V']:.0f}/V +-{100 * est['s_rel']:.0f} % ({M.decades_per_V(est['s_per_V']):.0f} "
                        f"decades/V);  implied barrier phi = {est['phi_eV']:.2f} eV")
            ttk.Label(win, text=res, font=("TkDefaultFont", 10, "bold"), justify="left").grid(
                row=base, column=0, columnspan=8, sticky="w", padx=6, pady=4)
        for k, w in enumerate(est["warnings"]):
            ttk.Label(win, text="WARNING: " + w, foreground=RED, wraplength=760, justify="left").grid(
                row=base + 1 + k, column=0, columnspan=8, sticky="w", padx=6)
        bar = ttk.Frame(win)
        bar.grid(row=base + 2 + len(est["warnings"]), column=0, columnspan=8, sticky="ew", padx=6, pady=6)
        ttk.Button(bar, text=f"Apply (kz, its error with a 5 % floor{', and s' if est.get('s_per_V') else ''})",
                   command=lambda: (self.apply_kz_estimate(), self.show_kz_window())).pack(side=tk.LEFT)
        ttk.Button(bar, text="Close", command=win.destroy).pack(side=tk.RIGHT)
        c = self.consts
        ttk.Label(bar, text=f"   in use now: {c.kz_nm_per_V:g} nm/V +-{100 * c.kz_uncert:.0f} %").pack(side=tk.LEFT)
        return win

    def use_speed_test(self):
        res = self.state.speedtest_result
        if not res or not res.get("ok"):
            self.status_msg = "no usable speed test yet"
            return
        cond, now = res.get("conditions"), self.test_conditions()
        if cond and any(abs(cond[k] - now[k]) > 1e-6 * max(1.0, abs(cond[k])) for k in cond
                        if isinstance(cond[k], float) and math.isfinite(cond[k])):
            if not messagebox.askokcancel("Approach speed", "The speed test was measured with other settings:\n" +
                                          ", ".join(f"{k} {cond[k]:g} (now {now[k]:g})" for k in cond) +
                                          "\n\nThe safe speed depends on them (trip/detect ratio, setpoint, bias). Use it anyway?"):
                return
        v = float(res["v_recommended_Vps"])
        self.set_field("approach_speed_Vps", v)
        if res.get("t_lat_s") and res["t_lat_s"] > 0:
            self.consts.t_lat_s = float(res["t_lat_s"])
            self.save_constants()
        self.status_msg = f"approach speed set to {v:.3g} V/s" + (
            f"; measured detection latency {res['t_lat_s'] * 1e3:.2f} ms used by the model" if res.get("t_lat_s") else "")

    def use_loop_tune(self):
        res = self.state.loop_tune_result
        if not res or not res.get("ok"):
            self.status_msg = "no usable loop tuning result yet"
            return
        self.set_field("kp_log", res["kp_log"])
        self.set_field("ki_log", res["ki_log"])
        self.v_loglp.set(1)
        self.set_loop_log()
        # the model's gain margin at the start gains against the measured onset: corrects the loop model
        onset = res.get("onset_mult")
        if onset:
            p = self.params_now()
            p.update({"loop_log": 1, "kp_log": res["kp_log0"], "ki_log": res["ki_log0"]})
            c0 = M.Constants(**{**self.consts.__dict__, "loop_gain_corr": 1.0})
            gm = M.loop_prediction(c0, p)["gm"]
            if math.isfinite(gm) and gm > 0:
                self.consts.loop_gain_corr = gm / onset
                self.save_constants()
        self.status_msg = f"log loop on with kp_log {res['kp_log']:.3g}, ki_log {res['ki_log']:.3g}"

    def use_loop_tune_pick(self):
        """Apply the gains of the multiplier picked by eye from the step responses (no model correction)."""
        res = self.state.loop_tune_result
        if not res or not res.get("runs"):
            self.status_msg = "no loop tuning result yet"
            return
        try:
            m = float(self.v_tune_pick.get().lstrip("x"))
        except ValueError:
            self.status_msg = "pick a gain multiplier first"
            return
        if not any(abs(r.get("mult", -1) - m) < 1e-9 for r in res["runs"]):
            self.status_msg = f"x{m:g} was not run in the last loop tuning test"
            return
        self.set_field("kp_log", res["kp_log0"] * m)
        self.set_field("ki_log", res["ki_log0"] * m)
        self.v_loglp.set(1)
        self.set_loop_log()
        self.status_msg = f"log loop on with x{m:g}: kp_log {res['kp_log0'] * m:.3g}, ki_log {res['ki_log0'] * m:.3g}"

    def known_decay_constant(self, measured_only=False):
        """s = -d ln|I| / dZ in 1/V from the newest measurement: the setpoint-step test, else the last decay test,
        else the model constant (from kz and the barrier). Returns (s, source) or (None, why)."""
        st = self.state
        cal = st.calib
        if cal and cal.get("ok"):
            return float(cal["s_per_V"]), "setpoint steps"
        if st.decays:
            d = st.decays[-1]
            fit = A.fit_decay_two_legs(d["t"], d["z"], d["i"], flags=d["flags"])
            if fit["ok"] and fit["verdict"] in A.DECAY_GOOD:
                return float(fit["s_per_V"]), "decay test, two legs"
            j = A.split_decay(d["z"])
            one = A.fit_decay(d["z"][:j + 1], d["i"][:j + 1], flags=d["flags"][:j + 1])
            if one["ok"] and one["verdict"] in A.DECAY_GOOD:
                return -float(one["slope_per_V"]), "decay test, retract leg"
        if measured_only:
            return None, "no measurement"
        kz = self.consts.kz_nm_per_V
        if kz >= 3.0:
            return self.consts.s(), f"model: {self.consts.s_source}, Z constant {kz:g} nm/V"
        return None, ("no measured decay constant yet, and the Z constant ({:g} nm/V) looks like a placeholder: "
                      "run the setpoint-step test or a decay test first".format(kz))

    def auto_gain(self):
        """Gains from the decay constant: linear loop P 0.3 and I 0.1 per sample at this setpoint; log loop with a
        crossover near 60 Hz (model.suggest_log_gains)."""
        sp = self.entry_value("setpoint_pA")
        if sp is None:
            return
        s, src = self.known_decay_constant()
        if s is None:
            self.status_msg = "auto gain: " + src
            return
        if self.v_loglp.get():
            names = ["kp_log", "ki_log"]
            kp, ki = A.suggest_gains_log(s, adc_rate=P.rate_of(self.params_now()))
            what = f"kp_log {kp:.3g}, ki_log {ki:.3g} (log loop: valid at every current)"
        else:
            names = ["kp", "ki"]
            kp, ki = A.suggest_gains(sp, s, adc_rate=P.rate_of(self.params_now()))
            what = f"kp {kp:.3g}, ki {ki:.3g}"
        self.vars[names[0]].set(f"{kp:.3g}")
        self.vars[names[1]].set(f"{ki:.3g}")
        self.status_msg = (f"auto gain: s {s:.0f}/V ({src}), setpoint {sp / 1000:g} nA -> {what}; "
                           f"loop gain per sample P {A.P_LOOP:g}, I {A.I_LOOP:g}")
        self.cmd_seq(self.param_cmds(["setpoint_pA"]) + self.param_cmds(names, force=True))   # the typed setpoint goes first

    # ================================================================== alarm
    def check_approach_end(self):
        st = self.state
        if st.approach_n == self._approach_seen:
            return
        self._approach_seen = st.approach_n
        info = st.approach_info or {}
        steps = int(info.get("steps", 0))
        reason = info.get("reason", "")
        st.add_log(f"approach ended: {reason} after {steps} step(s)")
        self.save_approach_log(info)
        if not self.v_alarm.get() or not AL.should_alarm(steps):
            return
        if reason == "tunneling":
            self.sound_alarm("tunneling")
        elif info.get("fail") or reason in ("fault", "lost"):
            self.sound_alarm("failed")

    def sound_alarm(self, name, test=False):
        self.alarm_log.append((time.time(), name))
        self.alarm.start(name)
        if self._alarm_win is not None:
            try:
                self._alarm_win.destroy()
            except tk.TclError:
                pass
        w = tk.Toplevel(self.root)
        w.title("STM: approach finished" if not test else "STM: sound test")
        msg = {"tunneling": "Tunneling reached.", "failed": "The approach stopped without tunneling."}[name]
        info = self.state.approach_info or {}
        if not test:
            msg += f"\n{info.get('reason', '')} after {info.get('steps', 0)} steps ({info.get('end_wall', '')})"
        tk.Label(w, text=msg, font=("TkDefaultFont", 14, "bold"), padx=20, pady=10).pack()
        tk.Button(w, text="Silence", font=("TkDefaultFont", 14), bg="#2ca02c" if name == "tunneling" else RED, fg="white",
                  command=self.silence_alarm).pack(padx=20, pady=10, fill=tk.X)
        w.protocol("WM_DELETE_WINDOW", self.silence_alarm)
        w.lift()
        w.attributes("-topmost", True)
        self._alarm_win = w

    def silence_alarm(self):
        self.alarm.stop()
        if self._alarm_win is not None:
            try:
                self._alarm_win.destroy()
            except tk.TclError:
                pass
            self._alarm_win = None

    def save_approach_log(self, info):
        """Every approach is saved (steps, ramp peaks, detection, overshoot and the settings) without an Export click."""
        st = self.state
        with st.lock:
            n0 = info.get("start_steps", 0)
            steps = list(st.steps[n0:])
            ramps = list(st.ramps)
            hist = list(st.unit_hist)
        tables = {}
        if steps:
            tables["steps"] = {"t_s": [x[0] for x in steps], "n": [x[1] for x in steps], "total": [x[2] for x in steps]}
        if ramps:
            tables["ramp_peaks"] = {"step": [x[0] for x in ramps], "i_pA": [x[1] for x in ramps], "z_V": [x[2] for x in ramps]}
        if hist:
            tables["units_since_home"] = {"t_s": [x[0] for x in hist], "units": [x[1] for x in hist]}
        # the telemetry (100 Hz means) from 1 s before the detection to the end: shows why a settle failed
        det = info.get("detected") or {}
        t_det, t_end = det.get("t"), info.get("end_t")
        if t_det is not None and t_end is not None:
            arr = st.snapshot(20000)
            if len(arr):
                sel = (arr[:, 0] >= float(t_det) - 1.0) & (arr[:, 0] <= float(t_end) + 0.5)
                if sel.any():
                    w = arr[sel]
                    tables["trace"] = {"t_s": w[:, 0], "i_pA": w[:, 1], "z_V": w[:, 5]}
        try:
            folder = X.save_experiment("approach", tables, {"approach": info}, self.settings_snapshot(fresh=False),
                                       root=self.data_root or X.DATA_ROOT)
            st.add_log(f"approach log saved to {folder}")
        except OSError as exc:
            st.add_log(f"approach log not saved: {exc}")

    # ================================================================== export
    def settings_snapshot(self, fresh=True):
        """Everything that was set at this moment: every firmware parameter (fresh=True first asks the firmware for
        its status, at most 0.5 s), state and outputs, the model constants and the last test results, the session
        maximum current, the PC constants, GUI settings and the code version."""
        st = self.state
        if fresh and self.link is not None and threading.current_thread() is threading.main_thread():
            t_before = st.status_time
            try:
                self.link.send_now("?")
                t0 = time.time()
                while time.time() - t0 < 0.5 and st.status_time == t_before:
                    time.sleep(0.02)
            except Exception:
                pass
        with st.lock:
            status = dict(st.status)
            age = (time.time() - st.status_time) if st.status_time else None
        params = {k: self.param(k) for k in P.PARAMS}
        c = self.consts

        def brief(res, keys):
            return {k: res.get(k) for k in keys} if res else None
        return {
            "time": time.strftime("%Y-%m-%d %H:%M:%S"),
            "params": params,
            "params_source": "firmware status" if status else "PC defaults (not connected)",
            "firmware_status": status,
            "status_age_s": age,
            "firmware_proto": status.get("proto"),
            "software_proto": P.FW_PROTO,
            # (no Tk variables here: scans and tests call this from worker threads)
            "session": {"max_current": dict(st.imax), "simulator": str(self.settings.get("port", "")).upper() == "SIM"},
            "model": {"kz_nm_per_V": c.kz_nm_per_V, "kz_uncert": c.kz_uncert, "s_per_V": c.s(), "s_source": c.s_source,
                      "phi_eV_assumed": c.phi_eV, "t_lat_s": c.t_lat_s, "loop_gain_corr": c.loop_gain_corr,
                      "step_uncert": c.step_uncert},
            "last_results": {
                "setpoint_steps": brief(st.calib, ("s_per_V", "decades_per_V", "kz_lo", "kz_hi", "when")),
                "speed_test": brief(st.speedtest_result, ("v_recommended_Vps", "t_lat_s", "v_trip_Vps", "when")),
                "loop_tune": brief(st.loop_tune_result, ("kp_log", "ki_log", "onset_mult", "when")),
                "kz_measurements": self.settings.get("kz_measurements", []),
            },
            "pc": {"nm_per_V_z": st.nm_per_V, "nm_per_V_lat": st.nm_per_V_lat,
                   "port": self.settings.get("port"),
                   "plot_window_s": self.window_s, "modes": list(getattr(self, "modes", [])),
                   "lowpass_sigma_px": st.lowpass_sigma},
            "gui_settings": self.settings,
            "software": dict(self._git) if self._git else {"git_rev": None, "uncommitted_changes": None},
        }

    def export_plot(self, name):
        """Export button of a plot window (also 'export <plot>' on the command line). Returns the folder or None."""
        win = self.plots.get(name)
        if win is None or win.closed:
            self.status_msg = f"export: the '{name}' window is not open"
            return None
        data = win.export_data()
        if data is None:
            self.status_msg = f"export {name}: nothing to export yet"
            return None
        kind, tables, result = data
        try:
            folder = X.save_experiment(kind, tables, {"plot": name, **(result or {})}, self.settings_snapshot(),
                                       fig=win.fig, root=self.data_root or X.DATA_ROOT, folder=win.export_folder)
        except OSError as exc:
            self.status_msg = f"export failed: {exc}"
            return None
        self.status_msg = f"exported {name} to {folder}"
        self.state.add_log(f"exported {name} to {folder}")
        return folder

    def on_command(self, _):
        text = self.v_cmd.get().strip()
        self.v_cmd.set("")
        if not text:
            return
        p = text.split()
        if p[0] in ("help", "?help"):
            for ln in HELP.splitlines():
                self.state.add_log(ln)
        elif p[0] == "plot" and len(p) > 1:
            self.open_plot(p[1])
        elif p[0] == "plots":
            self.state.add_log("plots: " + ", ".join(PL.PLOTS) + "   modes: " + ", ".join(PL.MODES) + " (mode <name> [<name> ...], mode off)")
        elif p[0] == "mode" and len(p) > 1:
            names = [] if p[1] in ("off", "none") else p[1:]
            bad = [n for n in names if n not in PL.MODES]
            if bad:
                self.status_msg = f"unknown mode '{bad[0]}' (" + ", ".join(PL.MODES) + ")"
            else:
                self.set_modes(names)
        elif p[0] == "close" and len(p) > 1 and p[1] in self.plots:
            self.plots[p[1]].close()
        elif p[0] == "export" and len(p) > 1:
            self.export_plot(PL.PLOT_ALIASES.get(p[1], p[1]))
        elif p[0] == "window" and len(p) > 1:
            self.set_window(p[1])
        elif p[0] == "quit":
            self.on_close()
        else:
            self.cmd(text)

    # ================================================================== plots
    def toggle_mode(self, name):
        """A mode button was clicked: switch that mode on or off, the other modes stay as they are."""
        if name in self.modes:
            self.modes.remove(name)
        else:
            self.modes.append(name)
        self.apply_modes()

    def enable_mode(self, name):
        """An action (approach, scan, ...) needs the plots of its mode: switch it on, leave the others."""
        if name not in self.modes:
            self.modes.append(name)
        self.apply_modes()

    def set_modes(self, names):
        """Exactly these modes (an empty list closes everything)."""
        self.modes = [n for n in names if n in PL.MODES]
        self.apply_modes()

    def window_closed(self, name):
        """A plot window was closed by hand: a mode is switched off when none of its windows is open any more, or
        when every one still open also belongs to another enabled mode (so the closed windows do not come back when
        another mode is switched on)."""
        if getattr(self, "_applying", False):
            return
        changed = False
        for m in list(self.modes):                       # only the modes that showed the closed window are checked
            if name not in PL.MODES[m]:
                continue
            mine = [w for w in PL.MODES[m] if w in self.plots and not self.plots[w].closed]
            others = {w for o in self.modes if o != m for w in PL.MODES[o]}
            if all(w in others for w in mine):
                self.modes.remove(m)
                changed = True
        if changed:
            for m, v in self.v_modes.items():
                v.set(1 if m in self.modes else 0)

    def apply_modes(self):
        """Show the union of the plots of all enabled modes and close the rest."""
        self._applying = True
        try:
            self._apply_modes()
        finally:
            self._applying = False

    def _apply_modes(self):
        wanted = []
        for m in self.modes:
            for pname in PL.MODES[m]:
                if pname not in wanted:
                    wanted.append(pname)
        for m, v in self.v_modes.items():
            v.set(1 if m in self.modes else 0)
        for pname in list(self.plots):
            if pname not in wanted:
                self.plots[pname].close()
        for pname in wanted:
            if pname not in self.plots or self.plots[pname].closed:
                self.plots[pname] = PL.PLOTS[pname](self)
        self.tile_plots(wanted)

    def tile_plots(self, order):
        """Place the plot windows of a mode on the screen to the right of the control window, in as few
        columns as needed. They can be moved and resized afterwards; this only runs when the mode changes."""
        try:
            self.root.update_idletasks()
            sw, sh = self.root.winfo_screenwidth(), self.root.winfo_screenheight()
            x0 = self.root.winfo_rootx() + self.root.winfo_width() + 8
            avail_w, avail_h = sw - x0 - 8, sh - 90
            wins = [self.plots[n] for n in order if n in self.plots]
            if not wins or avail_w < 380:
                return
            ncols = 1 if len(wins) <= 3 else 2
            if avail_w < 760:
                ncols = 1
            rows = -(-len(wins) // ncols)
            w, h = min(avail_w // ncols, 900), max(avail_h // rows, 200)
            for k, win in enumerate(wins):
                col, row = k // rows, k % rows
                win.top.geometry(f"{w}x{h}+{x0 + col * w}+{4 + row * h}")
        except tk.TclError:
            pass

    def open_plot(self, name):
        name = PL.PLOT_ALIASES.get(name, name)
        if name not in PL.PLOTS:
            self.status_msg = f"unknown plot '{name}' (" + ", ".join(PL.PLOTS) + ")"
            return
        if name in self.plots and not self.plots[name].closed:
            self.plots[name].top.lift()
            return
        self.plots[name] = PL.PLOTS[name](self)

    def set_window(self, text):
        try:
            self.window_s = max(0.2, float(text))
        except ValueError:
            return
        self.v_win.set(f"{self.window_s:g}")
        for p in self.plots.values():
            p.set_window(self.window_s)

    def plot_tick(self):
        t0 = time.time()
        for p in list(self.plots.values()):
            try:
                p.update()
            except Exception as exc:                 # one bad plot must not stop the others
                self.state.add_log(f"plot {p.name} error: {exc}")
        # adapt to the real drawing cost so the window stays responsive (at most ~50 % busy)
        spent = time.time() - t0
        self._after["plot"] = self.root.after(int(min(1000, max(100, 1000 * spent))), self.plot_tick)

    # ================================================================== connection
    def connect(self):
        if self.link is not None:
            self.status_msg = "already connected"
            return
        port = self.v_port.get().strip()
        if not port:
            self.status_msg = "enter a port (COM5, /dev/ttyACM0, SIM)"
            return
        self.state.reset()
        self._log_seen = 0
        self._approach_seen = 0
        try:
            self.link = Link(port, self.state, sim_kwargs=dict(self.sim_opts))
        except Exception as exc:
            self.status_msg = f"connect failed: {exc}"
            return
        self.link.start()
        self.settings["port"] = port
        self.save_settings()
        self.status_msg = f"connected to {port}"

        def init():
            time.sleep(0.5)
            for name, val in self.settings.get("params", {}).items():
                if name in P.PARAMS and name != "dir_invert":
                    try:
                        self.link.cmd(P.cmd_param(name, val), check=False)
                    except Exception:
                        pass
            try:
                self.link.cmd("?", check=False)
            except Exception:
                pass
        threading.Thread(target=init, daemon=True).start()

    def disconnect(self):
        if self.link is None:
            return
        try:
            self.link.send_now("retract")
        except Exception:
            pass
        self.link.close()
        self.link = None
        self.status_msg = "disconnected"

    def on_close(self):
        self.silence_alarm()
        self.disconnect()
        self.save_settings()
        for aid in self._after.values():
            try:
                self.root.after_cancel(aid)
            except Exception:
                pass
        self.root.destroy()

    # ================================================================== periodic refresh
    def tick(self):
        st = self.state
        try:
            self.refresh_labels()
            self.check_approach_end()
            self.check_new_results()
            if self.link is not None and not self.link.running:
                self.status_msg = "serial link lost"
                self.link = None
            if self.link is not None and (time.time() - self._last_poll > 2.0 or st.poll_now):
                st.poll_now = False
                self._last_poll = time.time()
                self.link.send_now("?")
        except Exception as exc:
            st.add_log(f"gui error: {exc}")
        self._after["tick"] = self.root.after(200, self.tick)

    def sync_toggle(self, name, var):
        """A checkbox follows the firmware status, except right after it was clicked."""
        v = self.state.status.get(name)
        if v is not None and time.time() - self._t.get(name, 0.0) > 2.5:
            var.set(1 if v == "1" else 0)

    def refresh_labels(self):
        st = self.state
        s = st.sys_state if self.link is not None else "NOT CONNECTED"
        self.l_state.config(text=s, bg=STATE_COLORS.get(s, "#888888"))
        fault = (st.fault or "") if s == "FAULT" else ""
        proto = st.status.get("proto")
        if self.link is not None and proto is not None and proto != str(P.FW_PROTO):
            fault = (f"firmware protocol {proto}, this software speaks {P.FW_PROTO}: flash Firmware/stm_controller "
                     f"first.  " + fault)
        self.l_fault.config(text=fault)
        tel = st.last_T
        if tel is not None and self.link is not None:
            k = st.nm_per_V
            self.l_read.config(text=(
                f"I {tel.i_pA / 1000:9.3f} nA   |I|-sp {tel.err_pA / 1000:8.3f} nA   sat {'YES' if tel.flags & 1 else 'no '}\n"
                f"X {tel.x:8.4f} V   Y {tel.y:8.4f} V   Z {tel.z:8.4f} V ({tel.z * k:7.1f} nm prov.)"))
        self.refresh_drift()
        self.refresh_noise()
        self.refresh_imax()
        try:
            self.refresh_model()
        except Exception as exc:                       # the model must never break the window
            self.l_loop.config(text=f"model: {exc}")
        self.refresh_results()
        self.sync_toggle("loop_log", self.v_loglp)
        self.sync_toggle("scan_swap_xy", self.v_swap)
        sd = self.state.status.get("dac_sd_div")
        if sd is not None and time.time() - self._t.get("dac_sd_div", 0.0) > 2.5:
            want = next((c for c in SD_CHOICES if c.split()[0] == str(int(float(sd)))), SD_CHOICES[0])
            if self.v_sd.get() != want:
                self.v_sd.set(want)
        self.sync_adc()
        self.sync_toggle("approach_center", self.v_center)
        r = st.status.get("scan_raster")                 # the raster dropdown follows the firmware, except right after a pick
        if r is not None and time.time() - self._t_raster > 2.5:
            try:
                self.v_raster.set(P.SCAN_RASTERS[int(float(r))])
            except (ValueError, IndexError):
                pass
        sset = st.status.get("bsettled")
        self.l_bias.config(text=f"bias set {st.status.get('bias', '?')} V" +
                           ("" if sset in (None, "1") else "   (settling ...)") +
                           f"   loop {'on' if st.status.get('fb') == '1' else 'off'}")
        self.l_home.config(text=f"units since home: {st.units_since_home}   steps this approach: {st.approach_steps()}")
        try:
            size = float(self.vars["scan_size_V"].get())
            self.l_nm.config(text=f"= {size * st.nm_per_V_lat:.1f} nm (provisional)")
        except ValueError:
            pass
        sc = st.scan
        if sc is None:
            self.l_scan.config(text="no scan")
        else:
            el = (sc.t_end or time.time()) - sc.t_start
            self.l_scan.config(text=f"line {sc.lines_done}/{sc.ny}   {int(el)} s" +
                               ("" if sc.finished else f"   ETA {int(sc.eta_s())} s") +
                               (("   stopped" if sc.partial else "   done") if sc.finished else "") +
                               (f"   saved: {st.last_scan_dir}" if sc.finished and st.last_scan_dir else ""))
        self.l_status.config(text=self.status_msg)
        # log text
        new = st.log_n - self._log_seen
        if new > 0:
            with st.lock:
                lines = list(st.log)[-min(new, len(st.log)):]
            self._log_seen = st.log_n
            self.log.insert(tk.END, "\n".join(lines) + "\n")
            self.log.see(tk.END)
            if int(self.log.index("end-1c").split(".")[0]) > 1500:
                self.log.delete("1.0", "500.0")

    def refresh_imax(self):
        m = self.state.imax
        if not m.get("time"):
            self.l_imax.config(text="session max |I|: -", fg="black")
            return
        trip = self.param("trip_factor") * self.param("setpoint_pA")
        txt = ">= 125 nA (ADC SATURATED)" if m["sat"] else f"{m['i_pA'] / 1000:.3f} nA"
        self.l_imax.config(text=f"session max |I|: {txt}   at {m['time']} ({m['context']})",
                           fg=RED if (m["sat"] or (trip > 0 and m["i_pA"] > trip)) else "black")

    def refresh_results(self):
        st = self.state
        pts = st.stepcal
        if pts:
            res = A.analyze_step_test(pts, step_nm=getattr(st, "stepcal_nm", self._step_test_nm),
                                      drift_V_per_s=st.stepcal_drift)
            self.l_step.config(text=A.step_test_text(res) or f"{len(pts)} contacts so far ...",
                               fg="black")
        cal = st.calib
        if st.calib_busy:
            pass
        elif cal is not None:
            if cal.get("ok"):
                self.l_cal.config(text=(f"{cal['decades_per_V']:.1f} decades/V (s {cal['s_per_V']:.0f}/V "
                                        f"+-{100 * cal.get('rel_err', 0):.0f} %), drift {cal['drift_V_per_s'] * 60:+.2f} V/min; "
                                        "recorded for the piezo constant"), fg="black")
            else:
                self.l_cal.config(text=cal.get("verdict", ""), fg="black")
        sr = st.speedtest_result
        if sr is not None and not st.calib_busy:
            if sr.get("ok"):
                lat = f", latency {sr['t_lat_s'] * 1e3:.2f} ms" if sr.get("t_lat_s") else ""
                self.l_speed.config(text=(f"recommended {sr['v_recommended_Vps']:.3g} V/s; trip extrapolated at "
                                          f"{sr['v_trip_Vps']:.3g} V/s{lat}; {sr['n']} trials ({sr['stop_reason']})"))
            else:
                self.l_speed.config(text=f"{sr.get('verdict')} ({sr.get('stop_reason')})")
        elif st.calib_busy and st.speedtests and "speedtest" in self.modes:
            tr = st.speedtests[-1]
            self.l_speed.config(text=f"trial {len(st.speedtests)}: {tr['v']:.3g} V/s, peak "
                                     f"{(tr['ipk'] or 0) / 1000:.3g} nA ...")
        live = getattr(st, "loop_tune_live", None)
        if st.calib_busy and live:
            r = live[-1]
            self.l_tune.config(text=(f"x{r['mult']:g}: noise {r['rms'] if r.get('rms') is not None else float('nan'):.3f} ln, "
                                     f"overshoot {100 * (r.get('overshoot') or 0):.0f} % ... ({len(live)} gain(s) done)"))
        lt = st.loop_tune_result
        if lt is not None and not st.calib_busy:
            picks = tuple(f"x{r['mult']:g}" for r in lt.get("runs", []) if r.get("rms") is not None)
            if tuple(self.cb_tune_pick.cget("values") or ()) != picks:
                self.cb_tune_pick.config(values=picks)
            txt = lt.get("verdict", "")
            if lt.get("ok"):
                txt += f": kp_log {lt['kp_log']:.3g}, ki_log {lt['ki_log']:.3g}"
            self.l_tune.config(text=txt)

    def refresh_drift(self):
        """Z drift of the closed loop (thermal drift) and warnings, shown in the readout."""
        st = self.state
        closed = st.status.get("fb") == "1" and st.sys_state in ("TUNNELING", "SCANNING")
        if self.link is None or not closed:
            self.l_drift.config(text="", foreground="")
            return
        arr = st.snapshot(4000)
        rate = A.drift_rate(arr[:, 0], arr[:, 5], 30.0) if len(arr) > 40 else None
        if rate is None:
            return
        z = float(arr[-1, 5])
        text = f"Z drift {rate * 60:+.2f} V/min ({rate * st.nm_per_V:+.2f} nm/s provisional)"
        warn = []
        if abs(z) > 8.0:
            warn.append("Z near its limit, tunneling may be lost soon")
        if abs(rate) * 60 > 0.1:
            warn.append("thermal drift: wait before scanning or calibrating")
        self.l_drift.config(text=text + ("   " + "; ".join(warn) if warn else ""),
                            foreground=RED if warn else "")

    def refresh_noise(self):
        """Noise of the closed loop over the last 10 s: current, and Z in volts and in pm (with the Z constant)."""
        st = self.state
        if self.link is None or st.sys_state != "TUNNELING" or st.status.get("fb") != "1":
            self.l_noise.config(text="")
            return
        arr = st.snapshot(4000)
        ns = A.noise_stats(arr[:, 0], arr[:, 1], arr[:, 5], 10.0) if len(arr) > 40 else None
        if ns is None:
            return
        pm = ns["z_rms_V"] * st.nm_per_V * 1000.0
        rel = f"{ns['i_rel'] * 100:.0f} %" if ns["i_rel"] != float("inf") else "-"
        self.l_noise.config(text=(f"noise, last {ns['span_s']:.0f} s (100 Hz telemetry): I {ns['i_rms_pA']:.1f} pA rms "
                                  f"({rel} of the mean)   Z {ns['z_rms_V'] * 1e3:.2f} mV rms = {pm:.1f} pm"))

    def run(self):
        self.root.mainloop()


def span_half(p):
    return 0.5 * p["approach_span_V"]
