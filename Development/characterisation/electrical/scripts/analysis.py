#!/usr/bin/env python3
"""
Offline analysis of a noise / crosstalk session recorded by noise_xtalk_host.py.

    python analysis.py ../data/session_merged
    python analysis.py session_... --piezo-nm-per-v 25 --fit-cf

Writes report.md, results.json and PNG figures into the session folder:
    noise records   amplitude spectral density (Welch), band rms, strongest tones; the DAC chain
                    noise as the excess over the B1 baseline; B2 as TIA input current noise
    Exp 1b, 1x      transfer function of each DAC path and the channel-to-channel crosstalk
                    (least-squares lock-in at the known drive frequency and phase)
    Exp 2           capacitance and conductance from each DAC channel to the tip input; the sign
                    of the TIA chain is fixed by C_Z < 0 (--chain-sign overrides it)
"""

import argparse
import json
import math
import os
import sys

import numpy as np

# ---------------------------------------------------------------- constants
VLSB = 2.5 / 2 ** 28                     # volts per firmware code29 count
RF = 20e6                                # TIA feedback resistor
CF = 10e-12                              # TIA feedback capacitor
FC_PIEZO = 1.0 / (2 * math.pi * 3e3 * 100e-9)    # 530.5 Hz
FC_BIAS = 1.0 / (2 * math.pi * 1.8e6 * 100e-9)   # 0.884 Hz
FC_TIA = 1.0 / (2 * math.pi * RF * CF)           # 795.8 Hz
BIAS_LOAD_GAIN = 0.571   # 3k series into the LT1994 input (3k/3k): expected DC gain

# LTC2440 datasheet table 6 (internal oscillator)
OSR_RATE = {64: 3515.6, 128: 1757.8, 256: 878.9, 512: 439.5, 1024: 219.7,
            2048: 109.9, 4096: 54.9, 8192: 27.5, 16384: 13.7, 32768: 6.9}
ADC_NOISE_V = {64: 23e-6, 128: 3.5e-6, 256: 2e-6, 512: 1.4e-6, 1024: 1e-6,
               2048: 0.75e-6, 4096: 0.51e-6, 8192: 0.375e-6, 16384: 0.25e-6,
               32768: 0.2e-6}
ADC_ENBW = {64: 3148, 128: 1574, 256: 787, 512: 394, 1024: 197, 2048: 98.4,
            4096: 49.2, 8192: 24.6, 16384: 12.4, 32768: 6.2}

# Test frequencies: log-spaced, away from 50 Hz harmonics and your 8 Hz tone.
FREQS = [3.7, 11.3, 23.1, 37.7, 71.3, 113.3, 177.7, 277.3, 397.1]
FREQS_BIAS = [0.37, 0.77, 1.73, 3.7, 11.3]

# Node model, mirror of the K table in the firmware. Keep the two in sync.
NODE_K = {
    "ZPX": {"X": -1.0, "Z": -1.0},
    "ZMX": {"X": +1.0, "Z": -1.0},
    "ZPY": {"Y": -1.0, "Z": -1.0},
    "ZMY": {"Y": +1.0, "Z": -1.0},
    "BIAS": {"B": +1.0},
}
PIEZO_NODES = ("ZPX", "ZMX", "ZPY", "ZMY")
LATERAL = {"ZPX": "X", "ZMX": "X", "ZPY": "Y", "ZMY": "Y", "BIAS": "B"}
REF_NODE = {"X": "ZPX", "Y": "ZPY", "Z": "ZPX", "B": "BIAS"}   # Exp-1b reference for Exp 2

BAD_FLAGS = 1 | 2 | 8      # overrange, invalid frame, previous-OSR sample


# ---------------------------------------------------------------- basics
def load_record(session_dir, entry):
    """Return t (s), v (V at ADC input) with bad samples removed, plus counts."""
    path = os.path.join(session_dir, entry["file"])
    arr = np.loadtxt(path, delimiter=",", skiprows=1, dtype=np.int64, ndmin=2)
    if arr.size == 0:
        return np.zeros(0), np.zeros(0), 0, 0
    t_us, code, flags = arr[:, 0], arr[:, 1], arr[:, 2]
    good = (flags & BAD_FLAGS) == 0
    return (t_us[good] * 1e-6, code[good] * VLSB,
            int(np.sum(~good)), int(np.sum((flags & 4) > 0)))


def welch_asd(v, fs, nperseg=None, return_nseg=False):
    """One-sided amplitude spectral density in V/sqrt(Hz)."""
    v = np.asarray(v, float)
    n = len(v)
    if n < 64:
        return (np.zeros(1), np.zeros(1), 0) if return_nseg else (np.zeros(1), np.zeros(1))
    if nperseg is None:
        nperseg = int(2 ** max(8, math.floor(math.log2(max(n / 6, 256)))))
    nperseg = min(nperseg, n)
    idx = np.arange(n)
    v = v - np.polyval(np.polyfit(idx, v, 1), idx)
    win = np.hanning(nperseg)
    scale = 1.0 / (fs * np.sum(win ** 2))
    step = nperseg // 2
    acc = None
    count = 0
    for s in range(0, n - nperseg + 1, step):
        seg = v[s:s + nperseg]
        X = np.fft.rfft((seg - seg.mean()) * win)
        p = (np.abs(X) ** 2) * scale
        p[1:-1] *= 2.0
        acc = p if acc is None else acc + p
        count += 1
    f = np.fft.rfftfreq(nperseg, 1.0 / fs)
    if return_nseg:
        return f, np.sqrt(acc / count), count
    return f, np.sqrt(acc / count)


def band_rms(f, asd, lo, hi):
    sel = (f >= lo) & (f < hi)
    if sel.sum() < 2:
        return float("nan")
    df = f[1] - f[0]
    return float(np.sqrt(np.sum(asd[sel] ** 2) * df))


def band_excess(f, asd, nseg, fb, ab, nsegb, lo, hi):
    """Excess rms of a record over a baseline in [lo, hi).

    Powers are integrated over the band first and then subtracted, so equal
    spectra give zero on average (subtracting bin by bin and clipping at zero
    would bias the result upward). Each integrated band power scatters by
    about P / sqrt(bins * segments). Returns (excess_rms, sigma_rms, significant);
    if not significant, excess_rms is a 2-sigma upper bound.
    """
    sel = (f >= lo) & (f < hi)
    if sel.sum() < 2 or nseg < 1:
        return float("nan"), float("nan"), False
    df = f[1] - f[0]
    abi = np.interp(f[sel], fb, ab)
    pm = float(np.sum(asd[sel] ** 2) * df)
    pb = float(np.sum(abi ** 2) * df)
    nb = int(sel.sum())
    sp = math.sqrt(pm ** 2 / (nb * nseg) + pb ** 2 / (nb * max(nsegb, 1)))
    d = pm - pb
    if d > 2 * sp:
        return math.sqrt(d), sp / (2 * math.sqrt(d)), True
    return math.sqrt(max(d, 0) + 2 * sp), float("nan"), False


def find_tones(f, asd, nmax=6, factor=8.0, fmin=0.5):
    """Lines that stand out by `factor` above a running median."""
    if len(f) < 50:
        return []
    p = asd ** 2
    w = 25
    pad = np.pad(p, w, mode="edge")
    med = np.array([np.median(pad[i:i + 2 * w + 1]) for i in range(len(p))])
    df = f[1] - f[0]
    out = []
    for i in range(2, len(p) - 2):
        if f[i] < fmin:
            continue
        if p[i] > factor * med[i] and p[i] == p[i - 2:i + 3].max():
            pw = np.sum(p[i - 2:i + 3] - med[i - 2:i + 3]) * df
            out.append((float(f[i]), float(math.sqrt(max(pw, 0.0)))))
    out.sort(key=lambda x: -x[1])
    return out[:nmax]


def lockin_fit(t, v, f, t0, center=True):
    """Software lock-in at a known frequency and phase reference.

    Model: v = Im(P exp(j 2 pi f (t - t0))) + c + d (t - tm)
    The drive is sin(2 pi f (t - t0)) (firmware), so a unit sine through a
    system H gives P = H: phase(P) is the phase lag/lead of the response.
    Returns the complex phasor P (V peak), its 1-sigma per component, SNR.
    Each ADC sample integrates over (roughly) the preceding conversion, so its
    effective time is shifted back by half a sample period when center=True.
    """
    t = np.asarray(t, float)
    v = np.asarray(v, float)
    if len(t) < 16:
        return None
    dt = float(np.median(np.diff(t)))
    tc = t - 0.5 * dt if center else t
    x = 2 * math.pi * f * (tc - t0)
    tm = tc.mean()
    A = np.column_stack([np.cos(x), np.sin(x), np.ones_like(x), tc - tm])
    coef, *_ = np.linalg.lstsq(A, v, rcond=None)
    P = complex(coef[1], coef[0])
    resid = v - A @ coef
    T = float(tc[-1] - tc[0])
    n = len(v)
    sig_w = math.sqrt(np.sum(resid ** 2) / max(n - 4, 1) * 2.0 / n)
    sig_c = 0.0
    if n >= 512 and T > 0:
        fr, asd = welch_asd(resid, 1.0 / dt)
        band = (fr > 0.7 * f) & (fr < 1.3 * f)
        if band.sum() >= 3:
            sig_c = float(np.median(asd[band])) / math.sqrt(T)
    sigma = max(sig_w, sig_c)
    return {"P": P, "amp": abs(P), "phase": math.atan2(P.imag, P.real),
            "sigma": sigma, "snr": abs(P) / sigma if sigma > 0 else float("inf"),
            "T": T, "n": n, "offset": float(coef[2]), "dt": dt}


def z_tia(f, cf=CF):
    return RF / (1 + 2j * math.pi * f * RF * cf)


def h_model(node, f):
    fc = FC_BIAS if node == "BIAS" else FC_PIEZO
    return 1.0 / (1 + 1j * f / fc)


# ---------------------------------------------------------------- analysis
class Analysis:
    def __init__(self, session_dir, nm_per_v=25.0, fit_cf=False, chain_sign="auto"):
        self.dir = session_dir
        with open(os.path.join(session_dir, "session.json")) as fh:
            self.idx = json.load(fh)
        self.recs = self.idx.get("recordings", [])
        self.gains = self.idx.get("gains", {})
        self.nm_per_v = nm_per_v
        self.fit_cf = fit_cf
        self.chain_sign = chain_sign
        self.lines = []
        self.results = {"noise": [], "transfer": [], "xtalk": [], "exp2": {}, "tri": []}
        self._lock = {}

    # ---- helpers
    def out(self, s=""):
        print(s)
        self.lines.append(s)

    def gain(self, node, ch):
        g = self.gains.get(node, {}).get(ch, {}).get("gain")
        return float(g) if g is not None else None

    def g_ref(self):
        gs = [self.gain(n, LATERAL[n]) for n in PIEZO_NODES]
        gs = [g for g in gs if g is not None]
        return float(np.mean(gs)) if gs else None

    def lock(self, r):
        key = r["file"]
        if key not in self._lock:
            t, v, nbad, ndrop = load_record(self.dir, r)
            d = r["drive"]
            self._lock[key] = lockin_fit(t, v, float(d["f"]), float(d["t0_us"]) * 1e-6)
        return self._lock[key]

    def savefig(self, fig, name):
        path = os.path.join(self.dir, name)
        fig.savefig(path, dpi=130, bbox_inches="tight")
        self.out(f"  figure: {name}")

    # ---- noise
    def noise(self):
        import matplotlib.pyplot as plt
        recs = [r for r in self.recs if r["kind"] == "noise"]
        if not recs:
            return
        self.out("## Noise records\n")
        self.out("rms values in uV at the ADC input unless noted; bands in Hz\n")
        self.out("| record | node | OSR | rms | 0.1-1 | 1-10 | 10-100 | 100-Nyq | strongest tones (Hz: uVrms) |")
        self.out("|---|---|---|---|---|---|---|---|---|")
        spec = {}
        nsegs = {}
        for r in recs:
            t, v, nbad, ndrop = load_record(self.dir, r)
            if len(v) < 256:
                continue
            fs = 1.0 / float(np.median(np.diff(t)))
            f, asd, nseg = welch_asd(v, fs, return_nseg=True)
            spec[r["name"]] = (f, asd, r)
            nsegs[r["name"]] = nseg
            nyq = fs / 2
            rms = float(np.std(v - np.polyval(np.polyfit(t, v, 1), t)))
            bands = [band_rms(f, asd, a, b) for a, b in ((0.1, 1), (1, 10), (10, 100), (100, nyq))]
            tones = find_tones(f, asd)
            ts = ", ".join(f"{a:.2f}: {b * 1e6:.2f}" for a, b in tones[:4])
            bs = " | ".join("-" if math.isnan(b) else f"{b * 1e6:.3f}" for b in bands)
            self.out(f"| {r['name']} | {r['node']} | {r['osr']} | {rms * 1e6:.3f} | {bs} | {ts} |")
            self.results["noise"].append({"name": r["name"], "node": r["node"], "osr": r["osr"],
                                          "rms_V": rms, "bands_V": bands, "tones": tones,
                                          "bad": nbad, "dropped": ndrop, "fs": fs})
        self.out("")

        def floor_line(ax, osr):
            fl = ADC_NOISE_V[osr] / math.sqrt(ADC_ENBW[osr])
            ax.axhline(fl * 1e9, color="grey", ls=":", lw=1)
            ax.annotate(f"LTC2440 datasheet floor, OSR {osr}: {fl * 1e9:.0f} nV/rtHz",
                        (0.01, fl * 1e9), xycoords=("axes fraction", "data"),
                        color="grey", fontsize=7, va="bottom")

        # baselines
        fig, ax = plt.subplots(figsize=(10, 5.5))
        any_b = False
        for name, (f, asd, r) in spec.items():
            lvl = r.get("level", "")
            if lvl in ("B0", "B1", "B2"):
                ax.loglog(f[1:], asd[1:] * 1e9, lw=0.8, label=f"{name}")
                any_b = True
        if any_b:
            ff = np.logspace(-1, math.log10(1800), 200)
            ax.loglog(ff, 571 / np.abs(1 + 1j * ff / FC_TIA), "k--", lw=1,
                      label="20 MOhm Johnson, 571 nV/rtHz, 796 Hz pole")
            for osr in sorted({spec[n][2]["osr"] for n in spec if spec[n][2].get("level") in ("B0", "B1", "B2")}):
                floor_line(ax, osr)
            ax.set_xlabel("frequency (Hz)")
            ax.set_ylabel("ASD at ADC input (nV/rtHz)")
            ax.set_title("Baselines: B0 receiver+ADC, B1 + twinax to scan-board GND, B2 full chain with TIA")
            ax.grid(which="both", alpha=0.3)
            ax.legend(fontsize=7)
            self.savefig(fig, "fig_noise_baselines.png")
        plt.close(fig)

        # B2 as current noise
        b2 = [(n, s) for n, s in spec.items() if s[2].get("level") == "B2"]
        if b2:
            fig, ax = plt.subplots(figsize=(10, 5))
            for name, (f, asd, r) in b2:
                ia = asd / RF * np.abs(1 + 2j * np.pi * f * RF * CF)
                ax.loglog(f[1:], ia[1:] * 1e15, lw=0.8, label=name)
                sel = (f > 10) & (f < 300)
                if sel.any():
                    self.out(f"- {name}: median current noise 10-300 Hz = "
                             f"{np.median(ia[sel]) * 1e15:.1f} fA/rtHz "
                             f"(20 MOhm Johnson alone: 28.7 fA/rtHz)")
            ax.axhline(28.7, color="k", ls="--", lw=1, label="20 MOhm Johnson 28.7 fA/rtHz")
            ax.set_xlabel("frequency (Hz)")
            ax.set_ylabel("input current noise (fA/rtHz)")
            ax.grid(which="both", alpha=0.3)
            ax.legend(fontsize=7)
            self.savefig(fig, "fig_noise_B2_current.png")
            plt.close(fig)

        # per node, referred to the node
        base = {r.get("osr"): (f, asd, nsegs[n]) for n, (f, asd, r) in spec.items() if r.get("level") == "B1"}
        for node in list(PIEZO_NODES) + ["BIAS"]:
            items = [(n, s) for n, s in spec.items() if s[2].get("step") == f"E1-{node}"]
            if not items:
                continue
            g = self.gain(node, LATERAL[node]) or (BIAS_LOAD_GAIN if node == "BIAS" else 1.0)
            fig, ax = plt.subplots(figsize=(10, 5.5))
            self.out(f"\n### Node {node} (DC gain to ADC {g:.4f}); noise referred to the node\n")
            for name, (f, asd, r) in items:
                ax.loglog(f[1:], asd[1:] / g * 1e9, lw=0.8, label=f"{r.get('level')} OSR {r['osr']}")
                if r["osr"] in base:
                    fb, ab, nsb = base[r["osr"]]
                    nyq = f[-1]
                    parts = []
                    for lo, hi in ((0.1, 1), (1, 10), (10, min(530, nyq)), (0.1, nyq)):
                        ex, sx, sig = band_excess(f, asd, nsegs[name], fb, ab, nsb, lo, hi)
                        if math.isnan(ex):
                            continue
                        ex, sx = ex / g, sx / g
                        lbl = "total" if (lo, hi) == (0.1, nyq) else f"{lo:g}-{hi:g} Hz"
                        if sig:
                            txt = f"{ex * 1e6:.3f} +- {sx * 1e6:.3f} uV"
                        else:
                            txt = f"< {ex * 1e6:.3f} uV"
                        if node != "BIAS" and lbl == "total":
                            txt += f" (= {'<' if not sig else ''}{ex * self.nm_per_v * 1e3:.3f} pm at {self.nm_per_v:g} nm/V)"
                        parts.append(f"{lbl} {txt}")
                    self.out(f"- {r.get('level')} OSR {r['osr']}: DAC chain excess over B1: " + "; ".join(parts))
            for osr, (fb, ab, _) in base.items():
                ax.loglog(fb[1:], ab[1:] / g * 1e9, "k", lw=0.6, alpha=0.6, label=f"B1 baseline OSR {osr}")
            ax.set_xlabel("frequency (Hz)")
            ax.set_ylabel(f"ASD at {node} (nV/rtHz)")
            ax.set_title(f"DAC chain noise at {node}: L0 all 0 V, L1 +2 V, L2 +2 V from large opposing codes, L3 -2 V")
            ax.grid(which="both", alpha=0.3)
            ax.legend(fontsize=7)
            self.savefig(fig, f"fig_noise_{node}.png")
            plt.close(fig)

        # SPI test
        sp = [(n, s) for n, s in spec.items() if "spi" in s[2].get("level", "")]
        if sp:
            fig, ax = plt.subplots(figsize=(10, 5))
            self.out("\n### Digital crosstalk (DAC SPI rewriting every tick vs idle)\n")
            for name, (f, asd, r) in sp:
                ax.loglog(f[1:], asd[1:] * 1e9, lw=0.8, label=name)
                self.out(f"- {name}: rms 1-Nyq {band_rms(f, asd, 1, f[-1]) * 1e6:.3f} uV, tones "
                         + ", ".join(f"{a:.1f} Hz {b * 1e6:.2f} uV" for a, b in find_tones(f, asd)[:4]))
            ax.set_xlabel("frequency (Hz)")
            ax.set_ylabel("ASD at ADC input (nV/rtHz)")
            ax.grid(which="both", alpha=0.3)
            ax.legend(fontsize=7)
            self.savefig(fig, "fig_noise_spi.png")
            plt.close(fig)
        self.out("")

    # ---- Exp 1b transfer functions
    def transfer(self):
        import matplotlib.pyplot as plt
        recs = [r for r in self.recs if r["kind"] == "sine"]
        if not recs:
            return
        self.out("## Exp 1b: DAC path transfer functions (normalised to the DC gain)\n")
        groups = {}
        for r in recs:
            groups.setdefault((r["node"], r["drive"]["ch"]), []).append(r)
        fig, (a1, a2) = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
        for (node, c), rs in sorted(groups.items()):
            k = NODE_K[node][c]
            g = self.gain(node, c) or 1.0
            fs, H = [], []
            for r in sorted(rs, key=lambda r: r["drive"]["f"]):
                L = self.lock(r)
                if L is None:
                    continue
                f = float(r["drive"]["f"])
                h = L["P"] / (k * float(r["drive"]["amp"]) * g)
                fs.append(f)
                H.append(h)
                self.results["transfer"].append({"node": node, "ch": c, "f": f, "H": [h.real, h.imag],
                                                 "snr": L["snr"]})
            if not fs:
                continue
            fs = np.array(fs)
            H = np.array(H)
            a1.semilogx(fs, 20 * np.log10(np.abs(H)), "o-", ms=3, label=f"{node} via {c}")
            a2.semilogx(fs, np.degrees(np.angle(H)), "o-", ms=3)
            self.out(f"- {node} via {c}: |H| = " + ", ".join(f"{f:g} Hz {abs(h):.4f}" for f, h in zip(fs, H)))
        ff = np.logspace(-1.5, 2.8, 200)
        a1.semilogx(ff, 20 * np.log10(np.abs(h_model("ZPX", ff))), "k--", lw=1, label="530 Hz single pole")
        a1.semilogx(ff, 20 * np.log10(np.abs(h_model("BIAS", ff))), "k:", lw=1, label="0.88 Hz single pole")
        a2.semilogx(ff, np.degrees(np.angle(h_model("ZPX", ff))), "k--", lw=1)
        a2.semilogx(ff, np.degrees(np.angle(h_model("BIAS", ff))), "k:", lw=1)
        a1.set_ylabel("|H| (dB)")
        a2.set_ylabel("phase (deg)")
        a2.set_xlabel("frequency (Hz)")
        a1.set_title("Measured = board-2 filter x receiver x LTC2440 response (the last two cancel in Exp 2)")
        for a in (a1, a2):
            a.grid(which="both", alpha=0.3)
        a1.legend(fontsize=7)
        self.savefig(fig, "fig_transfer.png")
        plt.close(fig)
        self.out("")

    # ---- Exp 1x crosstalk
    def xtalk(self):
        recs = [r for r in self.recs if r["kind"] == "xtalk"]
        if not recs:
            return
        self.out("## Exp 1x: channel-to-channel crosstalk\n")
        self.out("Response at the wired node per volt on the driven channel (node-referred).\n")
        self.out("| node | driven | f (Hz) | response (uV) | 1 sigma (uV) | V/V | dB | significant |")
        self.out("|---|---|---|---|---|---|---|---|")
        for r in recs:
            L = self.lock(r)
            if L is None:
                continue
            g = self.gain(r["node"], LATERAL[r["node"]]) or 1.0
            amp = float(r["drive"]["amp"])
            ratio = L["amp"] / g / amp
            db = 20 * math.log10(ratio) if ratio > 0 else -999
            sig = L["amp"] > 3 * L["sigma"]
            self.out(f"| {r['node']} | {r['drive']['ch']} | {r['drive']['f']:g} | {L['amp'] * 1e6:.4f} | "
                     f"{L['sigma'] * 1e6:.4f} | {ratio:.2e} | {db:.1f} | {'yes' if sig else 'no (upper bound)'} |")
            self.results["xtalk"].append({"node": r["node"], "ch": r["drive"]["ch"], "f": r["drive"]["f"],
                                          "ratio": ratio, "sigma_ratio": L["sigma"] / g / amp,
                                          "significant": bool(sig)})
        self.out("")

    # ---- Exp 2 sine -> admittance
    def _ref_response(self, c, f):
        """Exp-1b response per volt of channel c at f: (complex, rel_sigma, source)."""
        node = REF_NODE[c]
        best = None
        for r in self.recs:
            if r["kind"] != "sine" or r["node"] != node or r["drive"]["ch"] != c:
                continue
            fr = float(r["drive"]["f"])
            if abs(fr - f) / f < 0.01:
                best = r
                break
        if best is not None:
            L = self.lock(best)
            if L is not None:
                return L["P"] / float(best["drive"]["amp"]), L["sigma"] / L["amp"], node, "measured"
        k = NODE_K[node][c]
        g = self.gain(node, c)
        if g is None:
            g = BIAS_LOAD_GAIN if node == "BIAS" else 1.0
        return k * g * h_model(node, f), 0.0, node, "model (no Exp-1b record)"

    def _lambda(self, node):
        if node != "BIAS":
            return 1.0
        gb, gr = self.gain("BIAS", "B"), self.g_ref()
        if gb is not None and gr is not None:
            return gb / gr
        return BIAS_LOAD_GAIN

    def _admittances(self, sign, cf):
        data = {}
        for r in self.recs:
            if r["kind"] != "e2sine":
                continue
            L = self.lock(r)
            if L is None:
                continue
            c = r["drive"]["ch"]
            f = float(r["drive"]["f"])
            R1, rel1, node, src = self._ref_response(c, f)
            k = NODE_K[node][c]
            lam = self._lambda(node)
            R2 = L["P"] / float(r["drive"]["amp"])
            Y = -(R2 / R1) * k * lam / (sign * z_tia(f, cf))
            relY = math.hypot(L["sigma"] / L["amp"], rel1) if L["amp"] > 0 else float("inf")
            sY = abs(Y) * relY
            data.setdefault(c, []).append((f, Y, sY, src, L["snr"]))
        for c in data:
            data[c].sort()
        return data

    @staticmethod
    def _fit_gc(rows):
        f = np.array([r[0] for r in rows])
        Y = np.array([r[1] for r in rows])
        s = np.array([max(r[2], 1e-30) for r in rows])
        w = 1 / s ** 2
        om = 2 * np.pi * f
        G = float(np.sum(w * Y.real) / np.sum(w))
        C = float(np.sum(w * om * Y.imag) / np.sum(w * om ** 2))
        sG = float(1 / math.sqrt(np.sum(w)))
        sC = float(1 / math.sqrt(np.sum(w * om ** 2)))
        chi2 = float(np.sum(w * (Y.real - G) ** 2) + np.sum(w * (Y.imag - om * C) ** 2))
        return G, sG, C, sC, chi2

    def exp2(self):
        import matplotlib.pyplot as plt
        if not any(r["kind"] == "e2sine" for r in self.recs):
            return None
        self.out("## Exp 2: coupling from each DAC channel into the tip input\n")
        cf = CF
        if self.chain_sign == "auto":
            d = self._admittances(+1, cf)
            if "Z" in d:
                cz = np.mean([r[1].imag / (2 * np.pi * r[0]) for r in d["Z"]])
                sign = +1 if cz < 0 else -1
                self.out(f"- chain sign fixed from Z (C_Z must be < 0): sign = {sign:+d}")
            else:
                sign = +1
                self.out("- no Z sweep, chain sign assumed +1 (absolute signs of C uncertain)")
        else:
            sign = int(self.chain_sign)
            self.out(f"- chain sign given: {sign:+d}")

        if self.fit_cf:
            best = None
            for cft in np.arange(3e-12, 30e-12, 0.05e-12):
                d = self._admittances(sign, cft)
                chi = sum(self._fit_gc(rows)[4] for rows in d.values() if len(rows) >= 3)
                if best is None or chi < best[0]:
                    best = (chi, cft)
            cf = best[1]
            self.out(f"- fitted TIA feedback capacitance Cf = {cf * 1e12:.2f} pF (nominal 10 pF)")
        d = self._admittances(sign, cf)

        meaning = {"Z": "-(sum of all four electrode-to-tip capacitances)",
                   "X": "C(Z-X electrode) - C(Z+X electrode)",
                   "Y": "C(Z-Y electrode) - C(Z+Y electrode)",
                   "B": "bias line to tip input"}
        self.out("\n| channel | C (pF) | 1 sigma | G (nS) | 1 sigma | meaning | reference |")
        self.out("|---|---|---|---|---|---|---|")
        fig, (a1, a2) = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
        res = {}
        for c, rows in d.items():
            G, sG, C, sC, chi2 = self._fit_gc(rows)
            srcs = {r[3] for r in rows}
            res[c] = {"C_F": C, "sC_F": sC, "G_S": G, "sG_S": sG,
                      "per_f": [{"f": r[0], "Y": [r[1].real, r[1].imag], "sY": r[2], "snr": r[4]} for r in rows]}
            self.out(f"| {c} | {C * 1e12:.4f} | {sC * 1e12:.2g} | {G * 1e9:.4f} | {sG * 1e9:.2g} | "
                     f"{meaning.get(c, '')} | {', '.join(sorted(srcs))} |")
            f = np.array([r[0] for r in rows])
            Cf_ = np.array([r[1].imag / (2 * np.pi * r[0]) for r in rows])
            sCf = np.array([r[2] / (2 * np.pi * r[0]) for r in rows])
            Gf = np.array([r[1].real for r in rows])
            a1.errorbar(f, Cf_ * 1e12, yerr=sCf * 1e12, fmt="o-", ms=3, label=c)
            a2.errorbar(f, Gf * 1e9, yerr=np.array([r[2] for r in rows]) * 1e9, fmt="o-", ms=3, label=c)
        if "Z" in res and "B" in res and res["B"]["C_F"] < 0:
            self.out("\n- WARNING: C_B came out negative with the sign fixed from Z. Either the K table sign "
                     "for Z is wrong or the bias coupling is not capacitive; check --chain-sign.")
        a1.set_ylabel("C per channel volt (pF)")
        a2.set_ylabel("G (nS)")
        a2.set_xlabel("frequency (Hz)")
        a1.set_title("Exp 2: Y = G + j w C per volt of the board-1 channel; flat C(f) means a clean capacitive path")
        for a in (a1, a2):
            a.set_xscale("log")
            a.grid(which="both", alpha=0.3)
            a.legend(fontsize=7)
        self.savefig(fig, "fig_exp2_admittance.png")
        plt.close(fig)
        self.results["exp2"] = {"sign": sign, "cf_F": cf, "channels": res}
        self.out("")
        return sign

    # ---- Exp 2 triangles
    def triangles(self, sign):
        import matplotlib.pyplot as plt
        recs = [r for r in self.recs if r["kind"] == "e2tri"]
        if not recs:
            return
        if sign is None:
            sign = +1 if self.chain_sign == "auto" else int(self.chain_sign)
        self.out("## Exp 2 triangles: scan-like ramps\n")
        self.out("| channel | A (V) | f (Hz) | slope (V/s) | plateau step (uV) | C from plateau (pF) | artifact (pA) |")
        self.out("|---|---|---|---|---|---|---|")
        fig, axes = plt.subplots(len(recs), 1, figsize=(9, 2.2 * len(recs)), squeeze=False)
        for ax, r in zip(axes[:, 0], recs):
            t, v, _, _ = load_record(self.dir, r)
            d = r["drive"]
            A, f, t0 = float(d["amp"]), float(d["f"]), float(d["t0_us"]) * 1e-6
            dt = float(np.median(np.diff(t)))
            ph = ((t - 0.5 * dt - t0) * f) % 1.0
            nb = 200
            b = np.minimum((ph * nb).astype(int), nb - 1)
            prof = np.array([v[b == i].mean() if np.any(b == i) else np.nan for i in range(nb)])
            centers = (np.arange(nb) + 0.5) / nb
            rising = ((ph > 0.03) & (ph < 0.22)) | ((ph > 0.78) & (ph < 0.97))
            falling = (ph > 0.28) & (ph < 0.72)
            dV = float(v[rising].mean() - v[falling].mean())
            slope = 4 * A * f
            C = -dV / (sign * RF * 2 * slope)
            I = C * slope
            self.out(f"| {d['ch']} | {A:g} | {f:g} | {slope:g} | {dV * 1e6:.2f} | {C * 1e12:.4f} | {abs(I) * 1e12:.3f} |")
            self.results["tri"].append({"ch": d["ch"], "A": A, "f": f, "slope": slope, "dV": dV, "C_F": C})
            ax.plot(centers, (prof - np.nanmean(prof)) * 1e6, lw=1)
            ax.set_ylabel("uV")
            ax.set_title(f"{d['ch']} triangle {A:g} V, {f:g} Hz ({slope:g} V/s): folded TIA output", fontsize=8)
            ax.grid(alpha=0.3)
        axes[-1, 0].set_xlabel("drive phase (0-0.25 and 0.75-1 rising, 0.25-0.75 falling)")
        fig.tight_layout()
        self.savefig(fig, "fig_exp2_triangles.png")
        plt.close(fig)
        self.out("")

    def implications(self):
        ex = self.results.get("exp2", {}).get("channels", {})
        if not ex:
            return
        self.out("## What this means for scanning\n")
        self.out("Artifact current I = C_c * dV_c/dt. Compare with your setpoint (e.g. 100 pA).\n")
        self.out("| channel | |C| (pF) | 1 V/s | 10 V/s | 40 V/s |")
        self.out("|---|---|---|---|---|")
        for c, v in ex.items():
            C = abs(v["C_F"])
            self.out(f"| {c} | {C * 1e12:.4f} | {C * 1e12:.3f} pA | {C * 10e12:.2f} pA | {C * 40e12:.1f} pA |")
        self.out("")

    def run(self):
        import matplotlib
        if not os.environ.get("STM_SHOW"):
            matplotlib.use("Agg")
        self.out(f"# STM noise / crosstalk report: {os.path.basename(os.path.abspath(self.dir))}\n")
        if self.gains:
            self.out("## DC checks\n")
            for node, d in self.gains.items():
                for c, v in d.items():
                    self.out(f"- {node} via {c}: gain {v['gain']:.5f}, offset {v['offset'] * 1e6:.1f} uV, "
                             f"max residual {v.get('max_resid', 0) * 1e6:.1f} uV")
            self.out("")
        self.noise()
        self.transfer()
        self.xtalk()
        sign = self.exp2()
        self.triangles(sign)
        self.implications()
        with open(os.path.join(self.dir, "report.md"), "w") as fh:
            fh.write("\n".join(self.lines) + "\n")

        def conv(o):
            if isinstance(o, complex):
                return [o.real, o.imag]
            if isinstance(o, (np.floating, np.integer)):
                return o.item()
            raise TypeError(type(o))
        with open(os.path.join(self.dir, "results.json"), "w") as fh:
            json.dump(self.results, fh, indent=1, default=conv)
        print(f"\nwrote report.md and results.json in {self.dir}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("session", help="session folder written by noise_xtalk_host.py")
    ap.add_argument("--piezo-nm-per-v", type=float, default=25.0,
                    help="piezo sensitivity used to express node noise in pm (default 25 = 500 nm / 20 V)")
    ap.add_argument("--fit-cf", action="store_true", help="also fit the TIA feedback capacitance in Exp 2")
    ap.add_argument("--chain-sign", default="auto", choices=["auto", "+1", "-1"],
                    help="overall sign of the TIA -> ADC chain (auto: from the Z sweep)")
    ap.add_argument("--show", action="store_true", help="interactive figures instead of PNG only")
    args = ap.parse_args()
    if args.show:
        os.environ["STM_SHOW"] = "1"
    Analysis(args.session, args.piezo_nm_per_v, args.fit_cf, args.chain_sign).run()


if __name__ == "__main__":
    main()
