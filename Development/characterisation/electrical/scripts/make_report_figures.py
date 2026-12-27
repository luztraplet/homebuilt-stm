#!/usr/bin/env python3
"""
Figures for report/STM_noise_crosstalk_report.md, from a session folder that holds every step (B0 to E2).

    python make_report_figures.py ../data/session_merged
    python make_report_figures.py ../data/session_merged --nm-per-v 25 --chain-sign auto

Writes the PNGs into ../report/figures/ and prints the numbers the report quotes. The signal
processing is in analysis.py.
"""

import argparse
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import analysis as ana

HERE = Path(__file__).parent

# categorical slots in fixed order (light surface)
BLUE, ORANGE, AQUA, VIOLET, RED = "#2a78d6", "#eb6834", "#1baf7a", "#6250d6", "#e34948"
GREY, INK = "#8a8985", "#2b2b2a"
NODE_COLOR = {"ZPX": BLUE, "ZMX": ORANGE, "ZPY": AQUA, "ZMY": VIOLET, "BIAS": RED}
CH_COLOR = {"X": BLUE, "Y": ORANGE, "Z": AQUA, "B": RED}
LEVEL_COLOR = {"L0": BLUE, "L1": ORANGE, "L2": AQUA, "L3": VIOLET}

plt.rcParams.update({
    "figure.dpi": 150, "savefig.dpi": 150, "savefig.bbox": "tight",
    "font.size": 9, "axes.titlesize": 10, "axes.labelsize": 9, "legend.fontsize": 8,
    "axes.spines.top": False, "axes.spines.right": False,
    "axes.edgecolor": GREY, "axes.labelcolor": INK, "text.color": INK,
    "xtick.color": INK, "ytick.color": INK,
    "axes.grid": True, "grid.color": "#e4e3df", "grid.linewidth": 0.6,
    "axes.axisbelow": True, "lines.linewidth": 1.1,
})

JOHNSON_FA = 28.7          # fA/rtHz of the 20 MOhm feedback resistor at 300 K
JOHNSON_NV = 571.0         # nV/rtHz at the TIA output


class Figures:
    def __init__(self, session, out, nm_per_v, chain_sign):
        self.a = ana.Analysis(str(session), nm_per_v)
        self.out = Path(out)
        self.out.mkdir(parents=True, exist_ok=True)
        self.nm_per_v = nm_per_v
        self.chain_sign = chain_sign
        self.spec = {}
        for r in self.a.recs:
            if r["kind"] != "noise":
                continue
            t, v, nbad, ndrop = ana.load_record(self.a.dir, r)
            if len(v) < 256:
                continue
            fs = 1.0 / float(np.median(np.diff(t)))
            f, asd, nseg = ana.welch_asd(v, fs, return_nseg=True)
            rms = float(np.std(v - np.polyval(np.polyfit(t, v, 1), t)))
            self.spec[r["name"]] = dict(f=f, asd=asd, nseg=nseg, r=r, fs=fs, rms=rms, nbad=nbad, ndrop=ndrop)

    # ------------------------------------------------------------ helpers
    def save(self, fig, name):
        fig.savefig(self.out / name)
        plt.close(fig)
        print(f"  wrote {name}")

    def gain(self, node):
        g = self.a.gain(node, ana.LATERAL[node])
        return g if g is not None else (ana.BIAS_LOAD_GAIN if node == "BIAS" else 1.0)

    def by_level(self, level, osr=None):
        return [s for s in self.spec.values()
                if s["r"].get("level") == level and (osr is None or s["r"]["osr"] == osr)]

    @staticmethod
    def floor(ax, osr, label=True):
        fl = ana.ADC_NOISE_V[osr] / math.sqrt(ana.ADC_ENBW[osr]) * 1e9
        ax.axhline(fl, color=GREY, ls=":", lw=1)
        if label:
            ax.annotate(f"LTC2440 datasheet, OSR {osr}: {fl:.0f} nV/√Hz", (0.01, fl),
                        xycoords=("axes fraction", "data"), color=GREY, fontsize=7, va="bottom")

    # ------------------------------------------------------------ noise
    def baselines(self):
        fig, ax = plt.subplots(figsize=(8, 4.6))
        style = {("B0", 128): (BLUE, "-"), ("B0", 1024): (BLUE, "--"),
                 ("B1", 128): (ORANGE, "-"), ("B1", 1024): (ORANGE, "--"),
                 ("B2", 128): (AQUA, "-"), ("B2", 1024): (AQUA, "--")}
        names = {"B0": "B0 receiver + ADC (input shorted)", "B1": "B1 + twinax to scan-board GND",
                 "B2": "B2 full chain with TIA"}
        for (lvl, osr), (c, ls) in style.items():
            for s in self.by_level(lvl, osr):
                ax.loglog(s["f"][1:], s["asd"][1:] * 1e9, color=c, ls=ls, lw=0.9,
                          label=f"{names[lvl]}, OSR {osr}")
        ff = np.logspace(-1, math.log10(1800), 200)
        ax.loglog(ff, JOHNSON_NV / np.abs(1 + 1j * ff / ana.FC_TIA), color=INK, ls="-.", lw=0.9,
                  label="20 MΩ Johnson, 571 nV/√Hz, 796 Hz pole")
        self.floor(ax, 128)
        ax.set_xlabel("frequency (Hz)")
        ax.set_ylabel("ASD at ADC input (nV/√Hz)")
        ax.set_title("Baseline spectra")
        ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.14), ncol=2, fontsize=7)
        self.save(fig, "baselines.png")

    def tia_current(self):
        fig, ax = plt.subplots(figsize=(8, 4.6))
        for osr, c in ((128, AQUA), (1024, VIOLET)):
            for s in self.by_level("B2", osr):
                f = s["f"]
                ia = s["asd"] / ana.RF * np.abs(1 + 2j * np.pi * f * ana.RF * ana.CF)
                ax.loglog(f[1:], ia[1:] * 1e15, color=c, lw=0.9, label=f"B2, OSR {osr}")
        ax.axhline(JOHNSON_FA, color=INK, ls="-.", lw=0.9, label="20 MΩ Johnson, 28.7 fA/√Hz")
        ax.axvspan(10, 300, color=GREY, alpha=0.12, lw=0)
        ax.annotate("10–300 Hz", (17, 0.97), xycoords=("data", "axes fraction"), va="top", fontsize=7, color=GREY)
        ax.set_xlabel("frequency (Hz)")
        ax.set_ylabel("input current noise (fA/√Hz)")
        ax.set_title("TIA input-current noise (ADC noise divided by Z_TIA)")
        ax.legend(loc="lower left")
        self.save(fig, "tia_current_noise.png")

    def spi_test(self):
        fig, axes = plt.subplots(1, 2, figsize=(10, 4), sharey=False)
        for ax, lvl, title in ((axes[0], "B1", "B1 (input shorted)"), (axes[1], "B2", "B2 (TIA connected)")):
            idle = [s for s in self.spec.values() if s["r"].get("level") == f"{lvl}_spi0"]
            busy = [s for s in self.spec.values() if s["r"].get("level") == f"{lvl}_spi1"]
            for ss, c, lab in ((idle, BLUE, "SPI idle"), (busy, ORANGE, "SPI rewriting at 20 kHz")):
                for s in ss:
                    ax.loglog(s["f"][1:], s["asd"][1:] * 1e9, color=c, lw=0.9, label=lab)
            ax.set_title(title)
            ax.set_xlabel("frequency (Hz)")
            ax.legend()
        axes[0].set_ylabel("ASD at ADC input (nV/√Hz)")
        self.save(fig, "spi_test.png")

    def node_noise(self):
        base = {s["r"]["osr"]: s for s in self.by_level("B1")}
        for node in list(ana.PIEZO_NODES) + ["BIAS"]:
            items = [s for s in self.spec.values() if s["r"].get("step") == f"E1-{node}"]
            if not items:
                continue
            g = self.gain(node)
            fig, ax = plt.subplots(figsize=(8, 4.6))
            for s in sorted(items, key=lambda s: (s["r"]["osr"], s["r"]["level"])):
                r = s["r"]
                c = LEVEL_COLOR[r["level"]]
                ls = "-" if r["osr"] == 128 else "--"
                ax.loglog(s["f"][1:], s["asd"][1:] / g * 1e9, color=c, ls=ls, lw=0.9,
                          label=f"{r['level']}, OSR {r['osr']}")
            for osr, s in base.items():
                ax.loglog(s["f"][1:], s["asd"][1:] / g * 1e9, color=INK, ls="-" if osr == 128 else "--",
                          lw=0.6, alpha=0.6, label=f"B1 baseline, OSR {osr}")
            ax.set_xlabel("frequency (Hz)")
            ax.set_ylabel(f"ASD referred to {node} (nV/√Hz)")
            ax.set_title(f"DAC-chain noise at {node} (ADC noise divided by the DC gain {g:.3f})")
            ax.legend(ncol=2, fontsize=7, loc="upper right")
            self.save(fig, f"noise_{node}.png")

    # ------------------------------------------------------------ transfer
    def transfer(self):
        groups = {}
        for r in self.a.recs:
            if r["kind"] == "sine":
                groups.setdefault((r["node"], r["drive"]["ch"]), []).append(r)
        H = {}
        for (node, c), rs in groups.items():
            k = ana.NODE_K[node][c]
            g = self.a.gain(node, c) or 1.0
            for r in sorted(rs, key=lambda r: r["drive"]["f"]):
                L = self.a.lock(r)
                if L is not None:
                    H.setdefault((node, c), []).append((float(r["drive"]["f"]),
                                                        L["P"] / (k * float(r["drive"]["amp"]) * g)))
        self.H = H
        piezo = {key: v for key, v in H.items() if key[0] != "BIAS"}
        bias = H.get(("BIAS", "B"), [])

        fig, ax = plt.subplots(2, 2, figsize=(10, 6.5), sharex="col")
        for (node, c), v in sorted(piezo.items()):
            f = np.array([x[0] for x in v])
            h = np.array([x[1] for x in v])
            ax[0, 0].semilogx(f, 20 * np.log10(abs(h)), "o-", ms=3, lw=0.9, color=NODE_COLOR[node], alpha=0.8,
                              label=f"{node} via {c}")
            ax[1, 0].semilogx(f, np.degrees(np.angle(h)), "o-", ms=3, lw=0.9, color=NODE_COLOR[node], alpha=0.8)
        ff = np.logspace(0.4, 2.8, 200)
        ax[0, 0].semilogx(ff, 20 * np.log10(abs(ana.h_model("ZPX", ff))), color=INK, ls="--", lw=0.9,
                          label="530 Hz single pole (design)")
        ax[1, 0].semilogx(ff, np.degrees(np.angle(ana.h_model("ZPX", ff))), color=INK, ls="--", lw=0.9)
        fit = self.fit_pole(piezo)
        if fit:
            fc = fit["fc"]
            ax[0, 0].semilogx(ff, 20 * np.log10(abs(1 / (1 + 1j * ff / fc))), color=RED, ls=":", lw=1.1,
                              label=f"single-pole fit to |H|, {fc:.0f} Hz")
        ax[0, 0].set_ylabel("|H| (dB)")
        ax[1, 0].set_ylabel("phase (deg)")
        ax[1, 0].set_xlabel("frequency (Hz)")
        ax[0, 0].set_title("Piezo paths (X, Y, Z via the four summers)")
        ax[0, 0].legend(fontsize=7, loc="lower left")

        if bias:
            f = np.array([x[0] for x in bias])
            h = np.array([x[1] for x in bias])
            ax[0, 1].semilogx(f, 20 * np.log10(abs(h)), "o-", ms=3, color=NODE_COLOR["BIAS"], label="BIAS via B")
            ax[1, 0 + 1].semilogx(f, np.degrees(np.angle(h)), "o-", ms=3, color=NODE_COLOR["BIAS"])
            fb = np.logspace(-1.5, 1.3, 200)
            ax[0, 1].semilogx(fb, 20 * np.log10(abs(ana.h_model("BIAS", fb))), color=INK, ls="--", lw=0.9,
                              label="0.88 Hz single pole (design)")
            ax[1, 1].semilogx(fb, np.degrees(np.angle(ana.h_model("BIAS", fb))), color=INK, ls="--", lw=0.9)
        ax[0, 1].set_title("Bias path")
        ax[1, 1].set_xlabel("frequency (Hz)")
        ax[0, 1].legend(fontsize=7, loc="lower left")
        fig.suptitle("Measured = board-2 filter × receiver × LTC2440 response, normalised to the DC gain",
                     fontsize=10)
        fig.tight_layout()
        self.save(fig, "dac_transfer_corrected.png")
        self.pole_fit = fit

    @staticmethod
    def fit_pole(piezo):
        if not piezo:
            return None
        fs = sorted({x[0] for v in piezo.values() for x in v})
        mag = [np.mean([abs(h) for v in piezo.values() for f, h in v if f == f0]) for f0 in fs]
        ph = [np.mean([np.degrees(np.angle(h)) for v in piezo.values() for f, h in v if f == f0]) for f0 in fs]
        fs, mag = np.array(fs), np.array(mag)
        best = min(np.arange(100, 1000, 1.0), key=lambda fc: np.sum((mag - 1 / np.sqrt(1 + (fs / fc) ** 2)) ** 2))
        return {"fc": float(best), "f": fs, "mag": mag, "phase": np.array(ph)}

    # ------------------------------------------------------------ crosstalk
    def crosstalk(self):
        rows = []
        for r in self.a.recs:
            if r["kind"] != "xtalk":
                continue
            L = self.a.lock(r)
            if L is None:
                continue
            g = self.gain(r["node"])
            amp = float(r["drive"]["amp"])
            ratio = L["amp"] / g / amp
            rows.append({"node": r["node"], "ch": r["drive"]["ch"], "f": float(r["drive"]["f"]),
                         "ratio": ratio, "sigma": L["sigma"] / g / amp, "snr": L["snr"],
                         "phase": math.degrees(math.atan2(L["P"].imag, L["P"].real))})
        self.xt = rows
        fig, ax = plt.subplots(figsize=(8, 4.8))
        rows_s = sorted(rows, key=lambda x: -x["ratio"])
        y = np.arange(len(rows_s))
        for i, x in enumerate(rows_s):
            sig = x["snr"] > 3
            col = {"X": BLUE, "Y": ORANGE, "Z": AQUA, "B": RED}[x["ch"]]
            val = max(x["ratio"], 3 * x["sigma"]) if not sig else x["ratio"]
            ax.barh(i, val, height=0.55, color=col if sig else "none", edgecolor=col, lw=1.2)
            ax.text(val * 1.15, i, f"{20 * math.log10(max(x['ratio'], 1e-12)):.1f} dB" + ("" if sig else "  (upper bound)"),
                    va="center", fontsize=7)
        ax.set_yticks(y)
        ax.set_yticklabels([f"{x['ch']} → {x['node']}  {x['f']:g} Hz" for x in rows_s])
        ax.invert_yaxis()
        ax.set_xscale("log")
        ax.set_xlim(1e-8, 0.05)
        ax.set_xlabel("crosstalk, victim node per volt of driven channel (V/V)")
        ax.set_title("Channel-to-channel crosstalk (colour: driven channel; open bars: not significant, 3σ upper bound)")
        ax.grid(axis="y", visible=False)
        self.save(fig, "channel_crosstalk.png")

    # ------------------------------------------------------------ exp 2
    def pick_sign(self):
        if self.chain_sign != "auto":
            return int(self.chain_sign)
        d = self.a._admittances(+1, ana.CF)
        if "B" in d:
            cb = np.mean([r[1].imag / (2 * np.pi * r[0]) for r in d["B"]])
            return +1 if cb > 0 else -1
        return +1

    def admittance(self):
        sign = self.pick_sign()
        self.sign = sign
        d = self.a._admittances(sign, ana.CF)
        self.adm = {}
        fig, ax = plt.subplots(2, 2, figsize=(10, 6.5), sharex="col")
        for c, rows in d.items():
            G, sG, C, sC, chi2 = self.a._fit_gc(rows)
            self.adm[c] = {"C": C, "sC": sC, "G": G, "sG": sG, "rows": rows}
            f = np.array([r[0] for r in rows])
            Cf = np.array([r[1].imag / (2 * np.pi * r[0]) for r in rows])
            sCf = np.array([r[2] / (2 * np.pi * r[0]) for r in rows])
            Gf = np.array([r[1].real for r in rows])
            sGf = np.array([r[2] for r in rows])
            col = 1 if c == "B" else 0
            unit_c = 1e12 if c == "B" else 1e15
            unit_g = 1e9
            ax[0, col].errorbar(f, Cf * unit_c, yerr=sCf * unit_c, fmt="o-", ms=3, lw=0.9, color=CH_COLOR[c],
                                label=f"{c}  (fit {C * unit_c:.3g})", capsize=2)
            ax[1, col].errorbar(f, Gf * unit_g, yerr=sGf * unit_g, fmt="o-", ms=3, lw=0.9, color=CH_COLOR[c],
                                label=c, capsize=2)
        for col, title, cu in ((0, "X, Y, Z channels", "fF"), (1, "Bias channel", "pF")):
            ax[0, col].set_title(title)
            ax[0, col].set_ylabel(f"C per channel volt ({cu})")
            ax[1, col].set_ylabel("G (nS)")
            ax[1, col].set_xlabel("frequency (Hz)")
            ax[0, col].legend(fontsize=7)
            for r in (0, 1):
                ax[r, col].set_xscale("log")
        fig.suptitle("Tip-input admittance Y = G + jωC per volt of each board-1 channel (flat C(f) = clean capacitive path)",
                     fontsize=10)
        fig.tight_layout()
        self.save(fig, "tip_admittance.png")

    def triangles(self):
        recs = [r for r in self.a.recs if r["kind"] == "e2tri"]
        self.tri = []
        if not recs:
            return
        sign = self.sign
        n = len(recs)
        ncol = 3
        nrow = math.ceil(n / ncol)
        fig, axes = plt.subplots(nrow, ncol, figsize=(10, 2.6 * nrow), squeeze=False)
        for ax, r in zip(axes.flat, recs):
            t, v, _, _ = ana.load_record(self.a.dir, r)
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
            C = -dV / (sign * ana.RF * 2 * slope)
            self.tri.append({"ch": d["ch"], "A": A, "f": f, "slope": slope, "dV": dV, "C": C,
                             "I": abs(C * slope), "noise_uv": float(np.nanstd(v[rising]) * 1e6)})
            ax.plot(centers, (prof - np.nanmean(prof)) * 1e6, color=CH_COLOR[d["ch"]], lw=0.9)
            ax.axvspan(0.28, 0.72, color=GREY, alpha=0.10, lw=0)
            ax.set_title(f"{d['ch']}: {A:g} V, {f:g} Hz ({slope:g} V/s)", fontsize=8)
            ax.set_ylabel("µV at ADC")
        for ax in list(axes.flat)[n:]:
            ax.axis("off")
        for ax in axes[-1]:
            ax.set_xlabel("drive phase (grey: falling slope)")
        fig.tight_layout()
        self.save(fig, "tip_triangles.png")

    def artifact_vs_slew(self):
        s = np.logspace(-1, 2.3, 100)
        fig, ax = plt.subplots(figsize=(8, 4.6))
        for c, v in self.adm.items():
            ax.loglog(s, abs(v["C"]) * s * 1e12, color=CH_COLOR[c], label=f"{c}: |C| = {abs(v['C']) * 1e15:.3g} fF")
        for t in self.tri:
            ax.plot(t["slope"], t["I"] * 1e12, "o", ms=5, color=CH_COLOR[t["ch"]], mec="white", mew=0.8)
        for ipa, lab in ((1, "1 pA"), (10, "10 pA"), (100, "100 pA (typical setpoint)")):
            ax.axhline(ipa, color=GREY, ls=":", lw=0.9)
            ax.annotate(lab, (0.12, ipa), color=GREY, fontsize=7, va="bottom")
        ax.axvline(40, color=GREY, ls="--", lw=0.7)
        ax.annotate("tested max slew 40 V/s", (40, 2e-5), rotation=90, fontsize=7, color=GREY, ha="right")
        ax.set_xlabel("slew rate of the channel (V/s)")
        ax.set_ylabel("tip artifact current |C · dV/dt| (pA)")
        ax.set_title("Scan artifact in the tip current (lines: Exp 2 sine fit, dots: triangle plateau test)")
        ax.legend(loc="lower right")
        self.save(fig, "tip_artifact_vs_slew.png")

    # ------------------------------------------------------------ budgets
    def rates(self):
        r = {}
        for osr in (128, 1024):
            fs = [s["fs"] for s in self.spec.values() if s["r"]["osr"] == osr]
            r[osr] = float(np.median(fs))
        self.fs = r
        self.upd = float(self.spec[next(iter(self.spec))]["r"].get("upd", 20000.0))

    def budgets(self):
        lines = np.linspace(0.5, 12, 200)
        fig, ax = plt.subplots(figsize=(8, 4.6))
        for npx, c in ((128, BLUE), (256, ORANGE), (512, AQUA)):
            ax.plot(lines, self.fs[128] / (npx * lines), color=c, label=f"{npx} px/line")
        ax.axhline(1, color=GREY, ls=":", lw=0.9)
        ax.annotate("1 sample/pixel", (11.9, 1), ha="right", va="bottom", color=GREY, fontsize=7)
        ax.set_ylim(0, 10)
        ax.set_xlabel("line rate (forward sweeps per second)")
        ax.set_ylabel("ADC samples per pixel")
        ax.set_title(f"ADC sample budget at OSR 128 ({self.fs[128]:.0f} S/s measured)")
        ax.legend()
        self.save(fig, "scan_rate_budget.png")

        fig, ax = plt.subplots(figsize=(8, 4.6))
        for npx, c in ((128, BLUE), (256, ORANGE), (512, AQUA)):
            ax.plot(lines, self.upd / (npx * lines), color=c, label=f"{npx} px/line")
        ax.axhline(8, color=GREY, ls=":", lw=0.9)
        ax.annotate("8 updates/pixel", (11.9, 8), ha="right", va="bottom", color=GREY, fontsize=7)
        ax.set_ylim(0, 80)
        ax.set_xlabel("line rate (forward sweeps per second)")
        ax.set_ylabel("DAC updates per pixel")
        ax.set_title(f"DAC update budget at {self.upd / 1e3:g} kHz")
        ax.legend()
        self.save(fig, "dac_update_budget.png")

    def osr_choice(self):
        fig, (a1, a2) = plt.subplots(1, 2, figsize=(10, 4.2))
        for osr, c in ((128, AQUA), (1024, VIOLET)):
            for s in self.by_level("B2", osr):
                f = s["f"]
                ia = s["asd"] / ana.RF * np.abs(1 + 2j * np.pi * f * ana.RF * ana.CF)
                a1.loglog(f[1:], ia[1:] * 1e15, color=c, lw=0.9, label=f"OSR {osr} ({self.fs[osr]:.0f} S/s)")
        a1.axhline(JOHNSON_FA, color=INK, ls="-.", lw=0.9, label="Johnson 28.7 fA/√Hz")
        a1.set_xlabel("frequency (Hz)")
        a1.set_ylabel("input current noise (fA/√Hz)")
        a1.set_title("B2 current noise")
        a1.legend(loc="lower left")
        npx = np.array([64, 128, 256, 512, 1024])
        for osr, c in ((128, AQUA), (1024, VIOLET)):
            a2.loglog(npx, self.fs[osr] / npx, "o-", ms=4, color=c, label=f"OSR {osr}")
        a2.set_xlabel("pixels per line")
        a2.set_ylabel("max line rate at 1 sample/pixel (Hz)")
        a2.set_title("What the ADC rate allows")
        a2.legend()
        self.save(fig, "osr_choice.png")

    # ------------------------------------------------------------ compensation
    def compensation(self):
        """What the four independent channels (X, Y, Z, B) can cancel.

        Electrode e at the ADC, per volt of the commanded lateral channel c, is
            -a_P c (P electrode), +a_M c (M electrode)          own pair
            crosstalk x_e                                       other pair
        and per volt of Z it is -b. A common part shared by all four electrodes
        is exactly what Z produces, so it can be cancelled by Z_cmd -= eps * c.
        eps is estimated three ways (own-pair gain mismatch at DC, crosstalk into
        the other pair at 37.7 and 113.3 Hz, divided by the measured Z response).
        """
        a = self.a
        g = lambda n, c: a.gain(n, c)
        bz = float(np.mean([g(n, "Z") for n in ana.PIEZO_NODES]))
        zref = {}
        for r in a.recs:
            if r["kind"] == "sine" and r["node"] == "ZPX" and r["drive"]["ch"] == "Z":
                zref[round(float(r["drive"]["f"]), 1)] = a.lock(r)["P"] / float(r["drive"]["amp"])
        est = {"X": {"dc": None, "ac": []}, "Y": {"dc": None, "ac": []}}
        for c, (p, m) in (("X", ("ZPX", "ZMX")), ("Y", ("ZPY", "ZMY"))):
            ap, am = g(p, c), g(m, c)
            est[c]["dc"] = (am - ap) / (2 * bz)           # eps from the own-pair mismatch (>0: -c_ff)
            est[c]["anti"] = (ap + am) / 2
            est[c]["ap"], est[c]["am"] = ap, am
        other = {"X": ("ZPY", "ZMY"), "Y": ("ZPX", "ZMX")}
        for r in a.recs:
            if r["kind"] != "xtalk" or r["drive"]["ch"] not in ("X", "Y"):
                continue
            c = r["drive"]["ch"]
            if r["node"] not in other[c]:
                continue
            f = round(float(r["drive"]["f"]), 1)
            L = a.lock(r)
            eps = (L["P"] / float(r["drive"]["amp"])) / zref[f]
            est[c]["ac"].append((r["node"], f, eps))
        self.comp = {"bz": bz, "est": est}
        allx = [-est[c]["dc"] for c in est] + [e.real for c in est for _, f, e in est[c]["ac"] if f < 50]
        eps_ff = float(np.mean(allx))
        self.comp["eps"] = eps_ff
        self.comp["eps_all"] = allx

        # offsets at 0 V command, solved for DC trims of X, Y, Z (least squares)
        off = {n: float(np.mean([v["offset"] for v in a.gains[n].values()])) for n in ana.PIEZO_NODES}
        # electrode voltages: P_X = -aXp X - bz Z + o ; M_X = +aXm X - bz Z + o ; same for Y
        rows = [[-est["X"]["ap"], 0, -bz], [est["X"]["am"], 0, -bz],
                [0, -est["Y"]["ap"], -bz], [0, est["Y"]["am"], -bz]]
        o = np.array([off["ZPX"], off["ZMX"], off["ZPY"], off["ZMY"]])
        trim, *_ = np.linalg.lstsq(np.array(rows), -o, rcond=None)
        resid = np.array(rows) @ trim + o
        self.comp.update({"off": off, "trim": trim, "off_resid": resid})

        # figure: the unwanted common part per electrode, before and after the Z feed-forward
        fig, axes = plt.subplots(1, 2, figsize=(10, 3.8), sharey=True)
        names = ["ZPX", "ZMX", "ZPY", "ZMY"]
        for ax, c in zip(axes, ("X", "Y")):
            e = est[c]
            own = ("ZPX", "ZMX") if c == "X" else ("ZPY", "ZMY")
            before = {}
            before[own[0]] = (-e["ap"] + e["anti"]) * 1e3          # unwanted part of the own P electrode
            before[own[1]] = (e["am"] - e["anti"]) * 1e3
            for n, f, eps in e["ac"]:
                if f < 50:
                    before[n] = -eps.real * bz * 1e3
            order = [n for n in names]
            b = [before[n] for n in order if n in before]
            lab = [n for n in order if n in before]
            after = [v + eps_ff * bz * 1e3 for v in b]
            x = np.arange(len(lab))
            ax.bar(x - 0.19, b, 0.36, color=ORANGE, label="no compensation")
            ax.bar(x + 0.19, after, 0.36, color=BLUE, label=f"with Z feed-forward: Z −= {eps_ff * 100:.2f} % × (X + Y)")
            ax.set_xticks(x)
            ax.set_xticklabels(lab)
            ax.axhline(0, color=INK, lw=0.6)
            ax.set_title(f"{c} commanded (pair {own[0]}/{own[1]} carries the intended signal)")
            ax.grid(axis="x", visible=False)
        axes[0].set_ylabel("unwanted voltage at the electrode\n(mV at the ADC per commanded volt)")
        h, l = axes[0].get_legend_handles_labels()
        fig.legend(h, l, loc="lower center", ncol=2, fontsize=8, frameon=False, bbox_to_anchor=(0.5, -0.02))
        fig.suptitle("Predicted effect of a Z feed-forward on the lateral-to-common-mode leak (from the measured numbers)",
                     fontsize=10)
        fig.tight_layout(rect=(0, 0.06, 1, 1))
        self.save(fig, "compensation_prediction.png")
        self.comp["after"] = after

    # ------------------------------------------------------------ numbers
    def summary(self):
        P = print
        P("\n=== numbers for the report text ===")
        P(f"recordings: {len(self.a.recs)}; bad samples {sum(s['nbad'] for s in self.spec.values())}, "
          f"dropped {sum(s['ndrop'] for s in self.spec.values())}")
        P(f"sample rate: OSR128 {self.fs[128]:.1f} S/s, OSR1024 {self.fs[1024]:.1f} S/s; DAC update {self.upd:g} Hz")
        P(f"chain sign used: {self.sign:+d}")
        P("\n-- baselines: ADC rms (uV), 0.1-1 / 1-10 / 10-100 / 100-Nyq band rms")
        for name, s in self.spec.items():
            lvl = s["r"].get("level", "")
            if lvl.startswith("B"):
                nyq = s["fs"] / 2
                b = [ana.band_rms(s["f"], s["asd"], lo, hi) * 1e6 for lo, hi in ((0.1, 1), (1, 10), (10, 100), (100, nyq))]
                tones = ", ".join(f"{a:.1f} Hz {b_ * 1e6:.2f}" for a, b_ in ana.find_tones(s["f"], s["asd"])[:3])
                P(f"{name:14s} rms {s['rms'] * 1e6:7.3f}  bands {b[0]:.3f} {b[1]:.3f} {b[2]:.3f} {b[3]:.3f}  tones: {tones}")
        P("\n-- B2 median input-current ASD 10-300 Hz (fA/rtHz)")
        for lvl in ("B2",):
            for s in self.by_level(lvl):
                f = s["f"]
                ia = s["asd"] / ana.RF * np.abs(1 + 2j * np.pi * f * ana.RF * ana.CF)
                sel = (f > 10) & (f < 300)
                P(f"  {s['r']['name']}: {np.median(ia[sel]) * 1e15:.1f}")
        P("\n-- node noise: raw ADC rms, node-referred rms, excess over B1 (total, 0.1-1, 1-10, 10-530) in uV at the node")
        base = {s["r"]["osr"]: s for s in self.by_level("B1")}
        for node in list(ana.PIEZO_NODES) + ["BIAS"]:
            g = self.gain(node)
            for s in sorted([s for s in self.spec.values() if s["r"].get("step") == f"E1-{node}"],
                            key=lambda s: (s["r"]["osr"], s["r"]["level"])):
                r = s["r"]
                b = base.get(r["osr"])
                parts = []
                if b:
                    nyq = s["f"][-1]
                    for lo, hi in ((0.1, nyq), (0.1, 1), (1, 10), (10, min(530, nyq))):
                        ex, sx, sig = ana.band_excess(s["f"], s["asd"], s["nseg"], b["f"], b["asd"], b["nseg"], lo, hi)
                        parts.append(f"{ex / g * 1e6:.3f}{'' if sig else '(ub)'}")
                P(f"{node:5s} {r['level']} osr{r['osr']:5d} g={g:.4f} adc_rms {s['rms'] * 1e6:7.3f} "
                  f"node_rms {s['rms'] / g * 1e6:7.3f} excess {' / '.join(parts)}")
        P("\n-- DC gains")
        for node, d in self.a.gains.items():
            for c, v in d.items():
                P(f"  {node} via {c}: gain {v['gain']:.5f} offset {v['offset'] * 1e3:.1f} mV resid {v.get('max_resid', 0) * 1e6:.0f} uV")
        P("\n-- transfer |H| and phase (mean of the piezo paths)")
        if self.pole_fit:
            pf = self.pole_fit
            P(f"  single-pole fit of |H|: fc = {pf['fc']:.0f} Hz")
            for f, m, p in zip(pf["f"], pf["mag"], pf["phase"]):
                P(f"  {f:7.1f} Hz |H| {m:.4f} ({20 * math.log10(m):.2f} dB)  phase {p:.1f} deg")
        for (node, c), v in self.H.items():
            if node == "BIAS":
                for f, h in v:
                    P(f"  BIAS {f:5.2f} Hz |H| {abs(h):.4f} phase {math.degrees(math.atan2(h.imag, h.real)):.1f}")
        spread = []
        for f0 in (self.pole_fit or {}).get("f", []):
            vals = [abs(h) for (n, c), v in self.H.items() if n != "BIAS" for f, h in v if f == f0]
            spread.append((f0, min(vals), max(vals)))
        P("  spread between the paths (min, max |H|): " + "; ".join(f"{f:g}: {a:.4f}-{b:.4f}" for f, a, b in spread))
        P("\n-- crosstalk")
        for x in self.xt:
            P(f"  {x['ch']} -> {x['node']} {x['f']:g} Hz: {x['ratio']:.3e} ({20 * math.log10(max(x['ratio'], 1e-12)):.1f} dB) "
              f"sigma {x['sigma']:.1e} snr {x['snr']:.1f} phase {x['phase']:.1f} deg")
        P("\n-- tip admittance fits (C in fF, G in nS)")
        for c, v in self.adm.items():
            P(f"  {c}: C = {v['C'] * 1e15:.3f} +- {v['sC'] * 1e15:.3f} fF, G = {v['G'] * 1e9:.5f} +- {v['sG'] * 1e9:.5f} nS; "
              f"C(f) per freq (fF): " + ", ".join(f"{r[1].imag / (2 * np.pi * r[0]) * 1e15:.2f}" for r in v["rows"]))
        P("\n-- triangles")
        for t in self.tri:
            P(f"  {t['ch']} A={t['A']:g} f={t['f']:g} slope={t['slope']:g} V/s dV={t['dV'] * 1e6:.2f} uV "
              f"C={t['C'] * 1e15:.2f} fF I={t['I'] * 1e12:.4f} pA")
        P("\n-- bias artifact (C_B = %.1f fF)" % (abs(self.adm['B']['C']) * 1e15 if 'B' in self.adm else float('nan')))
        if "B" in self.adm:
            cb = abs(self.adm["B"]["C"])
            for sl in (1, 10, 40):
                P(f"  {sl} V/s -> {cb * sl * 1e12:.2f} pA")
            P(f"  1 pA at {1e-12 / cb:.2f} V/s, 10 pA at {1e-11 / cb:.1f} V/s")
        P("\n-- compensation")
        cp = self.comp
        P(f"  Z gain b = {cp['bz']:.5f}")
        for c, e in cp["est"].items():
            P(f"  {c}: P/M gains {e['ap']:.5f}/{e['am']:.5f}, antisymmetric {e['anti']:.5f}, lateral/Z = {e['anti'] / cp['bz']:.4f}, "
              f"common part from mismatch (Z-equiv) {-e['dc'] * 100:.3f} %")
            for n, f, eps in e["ac"]:
                P(f"     leak into {n} at {f:g} Hz, as Z-equivalent: {eps.real * 100:.3f} % real, {eps.imag * 100:+.3f} % imag")
        P(f"  eps used for the Z feed-forward: {cp['eps'] * 100:.3f} %  (estimates: "
          + ", ".join(f"{x * 100:.3f}" for x in cp["eps_all"]) + ")")
        P("  unwanted voltage after the feed-forward (mV/V), last panel (Y driven): "
          + ", ".join(f"{x:.2f}" for x in cp["after"]))
        P("  electrode offsets at 0 V (mV at ADC): " + ", ".join(f"{n} {v * 1e3:.2f}" for n, v in cp["off"].items()))
        P("  DC trims that null them: X " + f"{cp['trim'][0] * 1e3:.2f} mV, Y {cp['trim'][1] * 1e3:.2f} mV, Z {cp['trim'][2] * 1e3:.1f} mV;"
          " left over at the electrodes (mV): " + ", ".join(f"{x * 1e3:.3f}" for x in cp["off_resid"]))
        P("\n-- scan arithmetic")
        for osr in (128, 1024):
            P(f"  OSR{osr}: max line rate at 1 sample/px: " + ", ".join(f"{n} px: {self.fs[osr] / n:.2f} Hz" for n in (128, 256, 512)))
        for npx, rates in ((256, (2, 3, 4, 5, 6)), (128, (5, 8, 10))):
            for lr in rates:
                P(f"  {npx} px @ {lr} Hz: {npx * lr} px/s, {self.fs[128] / (npx * lr):.2f} ADC/px, {self.upd / (npx * lr):.1f} DAC/px")
        lsb = 20 / 65535
        P(f"  DAC LSB {lsb * 1e6:.0f} uV = {lsb * self.nm_per_v * 1e3:.2f} pm at {self.nm_per_v:g} nm/V")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("session", help="session folder with every step (B0 to E2)")
    ap.add_argument("--out", default=str(HERE.parent / "report" / "figures"))
    ap.add_argument("--nm-per-v", type=float, default=25.0)
    ap.add_argument("--chain-sign", default="auto", choices=["auto", "+1", "-1"],
                    help="sign of the TIA -> ADC chain; auto takes the one that makes C_B positive")
    args = ap.parse_args()
    F = Figures(args.session, args.out, args.nm_per_v, args.chain_sign)
    F.rates()
    F.baselines()
    F.tia_current()
    F.spi_test()
    F.node_noise()
    F.transfer()
    F.crosstalk()
    F.admittance()
    F.triangles()
    F.artifact_vs_slew()
    F.budgets()
    F.osr_choice()
    F.compensation()
    F.summary()


if __name__ == "__main__":
    main()
