"""
Scan files and Gwyddion export.

Per scan a folder  <data root>/<date>/scan_NNNN/  holds (always written, no export step needed)
    scan.json            scan parameters, calibration constants used (provisional), start/end time, and under
                         "settings" the full dump of every setting at the start (also in settings.json)
    settings.json        every firmware parameter, the PC constants, GUI settings and software version
    pixels.csv           every pixel as it arrives (appended line by line, crash safe), dir 0 forward, 1 backward
    z.npy, i.npy         forward pass: Z in volts and current in pA, shape (ny, nx), NaN = missing pixel
    z_bwd.npy, i_bwd.npy backward pass of the same lines, in forward pixel order
    scan_NNNN_z.gsf, _i.gsf, _z_bwd.gsf, _i_bwd.gsf    for Gwyddion (metres, amperes; meta data in the header)
    preview.png
    scan_NNNN_lowpass.png, scan_NNNN_lowpass_bwd.png   levelled and Gaussian low-pass filtered Z and current with FFTs
    scan_NNNN_fwd_bwd.png                              forward against backward pass, per-line agreement

Raw data is stored in volts and never modified.

Every plot window also has an Export button (save_experiment): <data root>/<date>/<kind>_NNNN/ with one CSV per
data table (the numbers behind the graph), result.json (the analysis shown in the title), settings.json (every
firmware parameter and the PC constants at that moment) and plot.png.
"""

import csv
import json
import time
from pathlib import Path

import numpy as np

from . import protocol as P

DATA_ROOT = Path(__file__).resolve().parents[1] / "data"

NOTE_CAL = ("Z uses nm_per_V and X, Y use nm_per_V_lat; both are PROVISIONAL unless a calibration was accepted, "
            "they are not validated piezo calibrations.")


# ----------------------------------------------------------------- Gwyddion Simple Field
def write_gsf(path, data, xreal_m, yreal_m, zunit, title, xyunit="m", meta=None):
    """Write a Gwyddion Simple Field file.

    data[row, col] with row 0 = first scanned line (lowest Y). GSF stores the top row
    first, so the array is flipped vertically: Y increases upward in Gwyddion.
    NaN pixels are replaced by the mean of the finite pixels. meta: extra 'key = value' lines (Gwyddion shows them
    as meta data); keys may not contain '=' or newlines.
    """
    a = np.asarray(data, dtype=np.float64)
    if a.ndim != 2:
        raise ValueError("data must be 2-D")
    ok = np.isfinite(a)
    fill = float(a[ok].mean()) if ok.any() else 0.0
    a = np.where(ok, a, fill)
    a = np.flipud(a).astype("<f4")
    ny, nx = a.shape
    header = (
        "Gwyddion Simple Field 1.0\n"
        f"XRes = {nx}\n"
        f"YRes = {ny}\n"
        f"XReal = {xreal_m:.9g}\n"
        f"YReal = {yreal_m:.9g}\n"
        f"XYUnits = {xyunit}\n"
        f"ZUnits = {zunit}\n"
        f"Title = {title}\n"
        + "".join(f"{_gsf_key(k)} = {_gsf_val(v)}\n" for k, v in (meta or {}).items())
    ).encode("ascii", "replace")
    pad = (-(len(header) + 1)) % 4 + 1          # at least one NUL, total multiple of 4
    with open(path, "wb") as fh:
        fh.write(header + b"\x00" * pad)
        fh.write(a.tobytes())


def _gsf_key(k):
    return "".join(c if (c.isalnum() or c in "_.-") else "_" for c in str(k))


def _gsf_val(v):
    return str(v).replace("\n", " ").replace("\r", " ")


def read_gsf(path):
    """Read back a GSF file written by write_gsf (used by the tests). Returns (header dict, array)."""
    raw = Path(path).read_bytes()
    end = raw.index(b"\x00")
    text = raw[:end].decode("ascii")
    lines = text.split("\n")
    if lines[0] != "Gwyddion Simple Field 1.0":
        raise ValueError("not a GSF file")
    hdr = {}
    for ln in lines[1:]:
        if "=" in ln:
            k, v = ln.split("=", 1)
            hdr[k.strip()] = v.strip()
    off = (end + 1 + 3) // 4 * 4              # header is NUL padded to a multiple of 4 bytes
    nx, ny = int(hdr["XRes"]), int(hdr["YRes"])
    arr = np.frombuffer(raw, dtype="<f4", count=nx * ny, offset=off).reshape(ny, nx)
    return hdr, np.flipud(arr).astype(np.float64)


# ----------------------------------------------------------------- scan folders
def next_scan_dir(root=None):
    root = Path(root) if root else DATA_ROOT
    day = root / time.strftime("%Y-%m-%d")
    day.mkdir(parents=True, exist_ok=True)
    n = 1
    while (day / f"scan_{n:04d}").exists():
        n += 1
    d = day / f"scan_{n:04d}"
    d.mkdir()
    return d


class ScanWriter:
    """Writes one scan folder. Create at scan start, call add_pixel for every P line,
    end_line at the end of each line, finalize when the scan ends or is stopped."""

    def __init__(self, params, root=None, nm_per_V=P.NM_PER_V, nm_per_V_lat=None, settings=None, lowpass_sigma=1.0):
        self.dir = next_scan_dir(root)
        self.name = self.dir.name
        self.params = dict(params)
        self.nm_per_V = nm_per_V
        self.nm_per_V_lat = nm_per_V if nm_per_V_lat is None else nm_per_V_lat
        self.settings = settings
        self.lowpass_sigma = float(lowpass_sigma)
        self.figure_thread = None
        self.t_start = time.strftime("%Y-%m-%d %H:%M:%S")
        self._fh = open(self.dir / "pixels.csv", "w", newline="")
        self._w = csv.writer(self._fh)
        self._w.writerow(["line", "px", "dir", "z_V", "i_pA"])
        if settings is not None:
            (self.dir / "settings.json").write_text(json.dumps(jsonable(settings, max_list=10000), indent=1))
        self._write_json({"started": self.t_start, "nm_per_V": nm_per_V, "nm_per_V_lat": self.nm_per_V_lat, "note": NOTE_CAL,
                          "params": self.params, "finished": None, "settings": settings})

    def _write_json(self, d):
        with open(self.dir / "scan.json", "w") as fh:
            json.dump(jsonable(d, max_list=10000), fh, indent=1)

    def add_pixel(self, line, px, z, i_pA, direction=0):
        self._w.writerow([line, px, direction, f"{z:.6f}", f"{i_pA:.3f}"])

    def end_line(self):
        self._fh.flush()

    def gsf_meta(self):
        """The scan parameters and the main settings as Gwyddion meta data."""
        meta = {f"scan_{k}": v for k, v in self.params.items()}
        meta.update({"nm_per_V_z": self.nm_per_V, "nm_per_V_lat": self.nm_per_V_lat, "calibration": "provisional",
                     "started": self.t_start})
        params = (self.settings or {}).get("params", {})
        for k in ("setpoint_pA", "kp", "ki", "loop_log", "kp_log", "ki_log", "trip_factor", "scan_mode", "scan_raster", "scan_loop_scale",
                  "scan_tilt_x", "scan_tilt_y", "dac_dither", "z_invert", "isign"):
            if k in params:
                meta[k] = params[k]
        sw = (self.settings or {}).get("software", {})
        if sw.get("git_rev"):
            meta["git_rev"] = sw["git_rev"]
        return meta

    def finalize(self, z, i, partial=False, make_preview=True, gsf=True, z_b=None, i_b=None, figures=True,
                 wait_figures=False, end=None):
        """Write arrays, GSF files (if gsf), preview, the low-pass and forward/backward figures (in a background
        thread) and the final scan.json. Returns the folder."""
        self._fh.flush()
        self._fh.close()
        z = np.asarray(z, dtype=float)
        i = np.asarray(i, dtype=float)
        np.save(self.dir / "z.npy", z)
        np.save(self.dir / "i.npy", i)
        has_b = z_b is not None and np.isfinite(np.asarray(z_b, dtype=float)).any()
        if has_b:
            z_b, i_b = np.asarray(z_b, dtype=float), np.asarray(i_b, dtype=float)
            np.save(self.dir / "z_bwd.npy", z_b)
            np.save(self.dir / "i_bwd.npy", i_b)
        size_V = float(self.params.get("size", self.params.get("scan_size_V", 1.0)))
        real_m = size_V * self.nm_per_V_lat * 1e-9
        if gsf:
            meta = self.gsf_meta()
            write_gsf(self.dir / f"{self.name}_z.gsf", z * self.nm_per_V * 1e-9, real_m, real_m,
                      "m", "Topography fwd", meta=meta)
            write_gsf(self.dir / f"{self.name}_i.gsf", i * 1e-12, real_m, real_m, "A", "Current fwd", meta=meta)
            if has_b:
                write_gsf(self.dir / f"{self.name}_z_bwd.gsf", z_b * self.nm_per_V * 1e-9, real_m, real_m,
                          "m", "Topography bwd", meta=meta)
                write_gsf(self.dir / f"{self.name}_i_bwd.gsf", i_b * 1e-12, real_m, real_m, "A", "Current bwd", meta=meta)
        if make_preview:
            try:
                save_preview(self.dir / "preview.png", z, size_V, self.nm_per_V, self.name, self.nm_per_V_lat)
            except Exception as exc:                      # a preview must never lose the data
                print(f"preview failed: {exc}")
        n_ok = int(np.isfinite(z).sum())
        self._write_json({"started": self.t_start, "finished": time.strftime("%Y-%m-%d %H:%M:%S"),
                          "partial": bool(partial), **(end or {}), "pixels_valid": n_ok, "pixels_total": int(z.size),
                          "backward_valid": int(np.isfinite(z_b).sum()) if has_b else 0,
                          "nm_per_V": self.nm_per_V, "nm_per_V_lat": self.nm_per_V_lat, "note": NOTE_CAL,
                          "params": self.params, "lowpass_sigma_px": self.lowpass_sigma, "settings": self.settings})
        if figures and n_ok >= 16:
            import threading
            args = (self.dir, self.name, z, i, z_b if has_b else None, i_b if has_b else None, size_V, self.params,
                    self.lowpass_sigma, self.nm_per_V, self.nm_per_V_lat)
            self.figure_thread = threading.Thread(target=_scan_figures_safe, args=args, daemon=True)
            self.figure_thread.start()
            if wait_figures:
                self.figure_thread.join()
        return self.dir


def _scan_figures_safe(*args):
    try:
        save_scan_figures(*args)
    except Exception as exc:                                  # figures must never lose the data
        print(f"scan figures failed: {exc}")


def _raster_note(params):
    """The line pattern for the figure title; nothing for the default forward/backward raster."""
    raster = int(params.get("raster", 1 if int(params.get("repeat", 0) or 0) else 0))
    return {1: "   REPEATED LINE", 2: "   SERPENTINE",
            3: f"   FAST FLYBACK (x{float(params.get('ff', 0) or 0):g})"}.get(raster, "")


def _scan_title(name, params, nm_per_V, nm_per_V_lat):
    mode = {0: "constant current", 1: "slow loop", 2: "Z held"}.get(int(params.get("mode", 0)), "?")
    return (f"{name}   {mode}   bias {params.get('bias', '?')} V   setpoint {float(params.get('sp', 0)):.0f} pA   "
            f"{params.get('nx')}x{params.get('ny')} px   {float(params.get('size', 0)) * 1e3:.0f} mV "
            f"(= {float(params.get('size', 0)) * nm_per_V_lat:.1f} nm at the provisional {nm_per_V_lat:g} nm/V)   "
            f"line time {params.get('line_time')} s" + _raster_note(params)
            + (f"   rotated {float(params.get('angle', 0)):g} deg" if float(params.get("angle", 0) or 0) else "")
            + ("   fast axis Y" if int(params.get("swap", 0) or 0) else ""))


def save_scan_figures(folder, name, z, i, z_b, i_b, size_V, params, sigma, nm_per_V, nm_per_V_lat):
    """The figures written with every scan: the low-pass view of the forward pass (and of the backward pass), and the
    forward/backward comparison. Lateral axes in mV of drive, Z in mV (the nm/V constants are not measured yet)."""
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from . import analysis as A
    folder = Path(folder)
    title = _scan_title(name, params, nm_per_V, nm_per_V_lat)
    passes = [("", z, i)]
    if z_b is not None:
        passes.append(("_bwd", z_b, i_b))
    ext = [-size_V * 500.0, size_V * 500.0, -size_V * 500.0, size_V * 500.0]      # mV, about the scan centre
    for suffix, zz, ii in passes:
        if not np.isfinite(zz).sum() >= 16:
            continue
        lp = A.lowpass_views(zz, ii, sigma)
        fig = Figure(figsize=(14, 8.5))
        FigureCanvasAgg(fig)
        ax = fig.subplots(2, 3)
        kmax = zz.shape[1] / (2.0 * size_V * 1e3)              # cycles per mV
        fc = A.gaussian_cutoff(sigma) * zz.shape[1] / (size_V * 1e3)

        def show(a, img, ttl, label, cmap):
            fin = np.isfinite(img)
            lo, hi = np.percentile(img[fin], (1, 99)) if fin.sum() > 20 else (np.nanmin(img), np.nanmax(img))
            if not hi > lo:
                hi = lo + 1e-9
            im = a.imshow(img, origin="lower", extent=ext, cmap=cmap, vmin=lo, vmax=hi)
            a.set_title(ttl, fontsize=9)
            a.set_xlabel("x (mV of drive)")
            a.set_ylabel("y (mV of drive)")
            fig.colorbar(im, ax=a, label=label, fraction=0.046)

        show(ax[0, 0], lp["z_level"] * 1e3, "Z, plane + line levelled (raw)", "Z (mV)", "afmhot")
        show(ax[0, 1], lp["z_lp"] * 1e3, f"Z, levelled + Gaussian low-pass (sigma {sigma:g} px)", "Z (mV)", "afmhot")
        show(ax[1, 0], lp["i"] * 1e-3, "current (raw)", "I (nA)", "viridis")
        show(ax[1, 1], lp["i_lp"] * 1e-3, f"current, Gaussian low-pass (sigma {sigma:g} px)", "I (nA)", "viridis")
        for a, key, ttl in ((ax[0, 2], "fft_z", "FFT of levelled Z"), (ax[1, 2], "fft_i", "FFT of current")):
            F = lp[key]
            lo, hi = np.percentile(F, (5, 99.8))
            im = a.imshow(F, origin="lower", extent=[-kmax, kmax, -kmax, kmax], cmap="magma", vmin=lo, vmax=hi)
            from matplotlib.patches import Circle
            a.add_patch(Circle((0, 0), fc, fill=False, color="c", ls="--", lw=1))
            a.set_title(ttl + " (dashed: -3 dB of the filter)", fontsize=9)
            a.set_xlabel("kx (1/mV)")
            a.set_ylabel("ky (1/mV)")
            fig.colorbar(im, ax=a, label="log10 |F|", fraction=0.046)
        fig.suptitle(title + ("   BACKWARD PASS" if suffix else "   forward pass"), fontsize=10)
        fig.tight_layout()
        fig.savefig(folder / f"{name}_lowpass{suffix}.png", dpi=120)
    if z_b is not None and np.isfinite(z_b).sum() >= 16 and np.isfinite(z).sum() >= 16:
        save_fwd_bwd_figure(folder / f"{name}_fwd_bwd.png", z, z_b, i, i_b, size_V, title)


def save_fwd_bwd_figure(path, z, z_b, i, i_b, size_V, title=""):
    """Forward and backward pass side by side (levelled), their difference, and per line: R^2 of forward against
    backward, the shift between them (px) and R^2 against the previous line."""
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from . import analysis as A
    fig = Figure(figsize=(14, 8.5))
    FigureCanvasAgg(fig)
    ax = fig.subplots(2, 3)
    ext = [-size_V * 500.0, size_V * 500.0, -size_V * 500.0, size_V * 500.0]
    zf, zb = A.level_plane_lines(z) * 1e3, A.level_plane_lines(z_b) * 1e3
    both = np.concatenate([zf[np.isfinite(zf)], zb[np.isfinite(zb)]])
    lo, hi = np.percentile(both, (1, 99)) if both.size > 20 else (-1, 1)
    for a, img, ttl in ((ax[0, 0], zf, "Z forward (levelled)"), (ax[0, 1], zb, "Z backward (levelled)")):
        im = a.imshow(img, origin="lower", extent=ext, cmap="afmhot", vmin=lo, vmax=hi if hi > lo else lo + 1e-9)
        a.set_title(ttl, fontsize=9)
        a.set_xlabel("x (mV of drive)")
        a.set_ylabel("y (mV of drive)")
        fig.colorbar(im, ax=a, label="Z (mV)", fraction=0.046)
    d = zf - zb
    fin = np.isfinite(d)
    dl = np.percentile(np.abs(d[fin]), 99) if fin.sum() > 20 else 1.0
    im = ax[0, 2].imshow(d, origin="lower", extent=ext, cmap="RdBu_r", vmin=-dl, vmax=dl)
    ax[0, 2].set_title("forward - backward", fontsize=9)
    fig.colorbar(im, ax=ax[0, 2], label="Z (mV)", fraction=0.046)
    m = A.line_metrics(z, z_b)
    rows = np.arange(len(m["r2_fb"]))
    ax[1, 0].plot(rows, m["r2_fb"], ".-", label="forward vs backward")
    ax[1, 0].plot(rows, m["r2_prev"], ".-", color="gray", label="vs previous line")
    ax[1, 0].set_ylim(-0.05, 1.05)
    ax[1, 0].set_xlabel("line")
    ax[1, 0].set_ylabel("R^2 (lines detrended)")
    ax[1, 0].legend(fontsize=8)
    ax[1, 0].grid(alpha=0.3)
    ax[1, 1].plot(rows, m["lag_px"], ".-", color="tab:purple")
    ax[1, 1].set_xlabel("line")
    ax[1, 1].set_ylabel("shift backward vs forward (px)")
    ax[1, 1].grid(alpha=0.3)
    ax[1, 2].plot(rows, m["rms_fb_V"] * 1e3, ".-", color="tab:red", label="rms(fwd - bwd)")
    ax[1, 2].plot(rows, m["rms_line_V"] * 1e3, ".-", color="tab:blue", label="rms of the line")
    ax[1, 2].set_xlabel("line")
    ax[1, 2].set_ylabel("mV (detrended)")
    ax[1, 2].legend(fontsize=8)
    ax[1, 2].grid(alpha=0.3)
    fig.suptitle(f"{title}\nmedian R^2 fwd/bwd {m['median_r2_fb']:.2f}   median R^2 line/previous {m['median_r2_prev']:.2f}   "
                 f"median shift {m['median_lag_px']:+.1f} px", fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=120)


def export_scan_folder(folder, nm_per_V=P.NM_PER_V, nm_per_V_lat=None):
    """Re-write the .gsf files of a saved scan folder from z.npy / i.npy (Export button)."""
    folder = Path(folder)
    z = np.load(folder / "z.npy")
    i = np.load(folder / "i.npy")
    meta = json.loads((folder / "scan.json").read_text())
    size_V = float(meta["params"].get("size", meta["params"].get("scan_size_V", 1.0)))
    lat = nm_per_V if nm_per_V_lat is None else nm_per_V_lat
    real_m = size_V * lat * 1e-9
    write_gsf(folder / f"{folder.name}_z.gsf", z * nm_per_V * 1e-9, real_m, real_m, "m", "Topography fwd")
    write_gsf(folder / f"{folder.name}_i.gsf", i * 1e-12, real_m, real_m, "A", "Current fwd")
    return folder


def save_preview(path, z, size_V, nm_per_V, title, nm_per_V_lat=None):
    """PNG preview with the Agg backend (no window)."""
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    fig = Figure(figsize=(5, 4.5))
    FigureCanvasAgg(fig)
    ax = fig.add_subplot(111)
    ext = size_V * (nm_per_V if nm_per_V_lat is None else nm_per_V_lat)
    im = ax.imshow(z * nm_per_V, origin="lower", extent=[0, ext, 0, ext], cmap="viridis")
    ax.set_xlabel("x (nm, provisional)")
    ax.set_ylabel("y (nm, provisional)")
    ax.set_title(title)
    fig.colorbar(im, ax=ax, label="Z (nm, provisional)")
    fig.tight_layout()
    fig.savefig(path, dpi=110)


def write_approach_log(path, steps, ramps):
    """steps: [(t_s, n, total)], ramps: [(step_n, i_pA, z_V)] -> CSV."""
    with open(path, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["kind", "t_s_or_step", "n_or_i_pA", "total_or_z_V"])
        for t, n, total in steps:
            w.writerow(["step", f"{t:.3f}", n, total])
        for n, i, z in ramps:
            w.writerow(["ramp_peak", n, f"{i:.2f}", f"{z:.5f}"])


# ----------------------------------------------------------------- experiment export (Export buttons)
def jsonable(obj, max_list=200):
    """Numbers, strings, lists and dicts that json can write. numpy scalars become floats, short arrays lists;
    long arrays are left out (they are in the CSV tables) and only their length is noted."""
    if isinstance(obj, dict):
        return {str(k): jsonable(v, max_list) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        if len(obj) > max_list:
            return f"<{len(obj)} values, see the CSV>"
        return [jsonable(v, max_list) for v in obj]
    if isinstance(obj, np.ndarray):
        if obj.size > max_list:
            return f"<array {obj.shape}, see the CSV>"
        return jsonable(obj.tolist(), max_list)
    if isinstance(obj, (np.bool_, bool)):
        return bool(obj)
    if isinstance(obj, (np.integer,)):
        return int(obj)
    if isinstance(obj, (np.floating, float)):
        v = float(obj)
        return v if np.isfinite(v) else None
    if isinstance(obj, (int, str)) or obj is None:
        return obj
    if isinstance(obj, Path):
        return str(obj)
    return repr(obj)


def next_experiment_dir(kind, root=None):
    """<root>/<date>/<kind>_NNNN, created."""
    root = Path(root) if root else DATA_ROOT
    day = root / time.strftime("%Y-%m-%d")
    day.mkdir(parents=True, exist_ok=True)
    n = 1
    while (day / f"{kind}_{n:04d}").exists():
        n += 1
    d = day / f"{kind}_{n:04d}"
    d.mkdir()
    return d


def write_table(path, table):
    """table: {column: 1-D values} (columns may differ in length: shorter ones are left empty) or a 2-D array
    (an image, written as a plain matrix)."""
    if isinstance(table, np.ndarray) and table.ndim == 2:
        np.savetxt(path, table, delimiter=",", fmt="%.7g")
        return
    cols = list(table)
    data = [np.asarray(table[c]).ravel() for c in cols]
    n = max((len(d) for d in data), default=0)
    with open(path, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(cols)
        for r in range(n):
            row = []
            for d in data:
                if r >= len(d):
                    row.append("")
                    continue
                v = d[r]
                if isinstance(v, (float, np.floating)):
                    row.append("" if not np.isfinite(v) else f"{float(v):.7g}")
                else:
                    row.append(v)
            w.writerow(row)


def save_experiment(kind, tables, result, snapshot, fig=None, root=None, folder=None):
    """Write one experiment: <kind>_NNNN/ (or the given folder) with <table>.csv, result.json, settings.json and
    plot.png. Returns the folder."""
    folder = Path(folder) if folder else next_experiment_dir(kind, root)
    folder.mkdir(parents=True, exist_ok=True)
    for name, table in (tables or {}).items():
        write_table(folder / f"{name}.csv", table)
    (folder / "result.json").write_text(json.dumps(jsonable({"kind": kind, **(result or {})}), indent=1))
    (folder / "settings.json").write_text(json.dumps(jsonable(snapshot or {}, max_list=10000), indent=1))
    if fig is not None:
        fig.savefig(folder / "plot.png", dpi=120)
    return folder
