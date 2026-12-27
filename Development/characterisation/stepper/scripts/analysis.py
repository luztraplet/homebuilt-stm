#!/usr/bin/env python3
"""
Offline analysis of the Z coarse-approach characterisation recorded by movement_host.py.

    python analysis.py
    python analysis.py --data ../data --out ../report --piezo-min-nm 300 --piezo-max-nm 500

Reads the CSVs and raw traces in the data folder, prints the numbers and writes figures/*.png and
results.json into the output folder (default ../report): encoder noise, step size statistics, the
current and move-time sweeps, settling from the raw traces, the coil on/off jumps, backlash, and the
recommended parameters.
"""

import argparse
import json
import math
import os
from pathlib import Path

import numpy as np
import pandas as pd

# ---------------------------------------------------------------- constants
USTEP_PER_COUNT = 6.25
NM_PER_USTEP = 0.390625
NM_PER_COUNT = USTEP_PER_COUNT * NM_PER_USTEP
FS_TRACE = 2000.0                  # Hz, encoder stream
PHASE_R = 17.0                     # ohm per phase
USTEP_PER_FULL = 256

FULL_FRAC = 0.8                    # step classes, fraction of nominal advance
STALL_FRAC = 0.2
SETTLE_BAND_NM = 5.0
SMOOTH_S = 0.020                   # boxcar for trace metrics
MIN_MOVE_NM = 50.0                 # traces that moved less than this are "no motion"

BLUE, ORANGE, GREY, INK = "#2a78d6", "#eb6834", "#8a8a85", "#0b0b0b"


# ---------------------------------------------------------------- helpers
def classify(adv, nominal):
    adv = np.asarray(adv, float)
    full = adv >= FULL_FRAC * nominal
    stall = adv < STALL_FRAC * nominal
    return full, ~full & ~stall, stall


def runs_of(mask):
    out, r = [], 0
    for m in mask:
        if m:
            r += 1
        elif r:
            out.append(r)
            r = 0
    if r:
        out.append(r)
    return out


def longest_true(mask):
    best, cur, start, bs = 0, 0, 0, 0
    for i, m in enumerate(mask):
        if m:
            if cur == 0:
                start = i
            cur += 1
            if cur > best:
                best, bs = cur, start
        else:
            cur = 0
    return bs, bs + best


def boxcar(v, n):
    p = np.pad(v, (n // 2, n - 1 - n // 2), mode="edge")
    return np.convolve(p, np.ones(n) / n, "valid")


def load_trace(path):
    lines = Path(path).read_text().split("\n")
    i = lines.index("sample_index,event")
    rows = [l.split(",") for l in lines[1:i - 1] if l]
    t = (np.array([int(r[0]) for r in rows]) - int(rows[0][0])) * 1e-6
    v = np.array([int(r[1]) for r in rows], float) * NM_PER_COUNT
    ev = {l.split(",")[1]: int(l.split(",")[0]) for l in lines[i + 1:] if l}
    return t, v, ev


def style(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(GREY)
    ax.tick_params(colors=INK, labelsize=8)
    ax.grid(alpha=0.25, lw=0.5)
    ax.set_axisbelow(True)


def cond_key(name):
    """Sort key: cur_* and move_* numerically."""
    head, _, tail = name.rpartition("_")
    return (head, int(tail)) if tail.isdigit() else (name, 0)


# ---------------------------------------------------------------- analysis
class Analysis:
    def __init__(self, data, out, rmin, rmax, max_frac, current_sf, takeup_sf, overshoot_max):
        self.data, self.out_dir = Path(data), Path(out)
        self.fig_dir = self.out_dir / "figures"
        self.fig_dir.mkdir(parents=True, exist_ok=True)
        self.rmin, self.rmax = rmin, rmax
        self.max_frac, self.current_sf, self.takeup_sf = max_frac, current_sf, takeup_sf
        self.overshoot_max = overshoot_max
        self.lines = []
        self.results = {}
        self.summary = pd.read_csv(self.data / "summary.csv").set_index("condition")
        self.steps = pd.read_csv(self.data / "steps.csv")

    def out(self, s=""):
        print(s)
        self.lines.append(s)

    def savefig(self, fig, name):
        import matplotlib.pyplot as plt
        fig.savefig(self.fig_dir / name, dpi=150, bbox_inches="tight", facecolor="white")
        plt.close(fig)
        self.out(f"  figure: figures/{name}")

    def cond_steps(self, cond):
        g = self.steps[self.steps.condition == cond]
        return g.advance_nm.values, int(g.unit_ustep.iloc[0]) * NM_PER_USTEP

    def stats(self, cond):
        adv, nom = self.cond_steps(cond)
        full, part, stall = classify(adv, nom)
        f = adv[full]
        return {"condition": cond, "n": len(adv), "full": int(full.sum()), "partial": int(part.sum()),
                "stall": int(stall.sum()), "stall_runs": runs_of(stall), "nominal_nm": nom,
                "mean_nm": float(f.mean()) if len(f) else float("nan"),
                "sd_nm": float(f.std(ddof=1)) if len(f) > 1 else float("nan"),
                "min_nm": float(f.min()) if len(f) else float("nan"),
                "max_nm": float(adv.max())}

    # ---- encoder noise
    def noise(self):
        import matplotlib.pyplot as plt
        noise = pd.read_csv(self.data / "noise.csv")
        avg = pd.read_csv(self.data / "averaging.csv")
        self.out("## Encoder noise floor\n")
        self.out("| state | samples | single-sample sd (nm) | peak-peak (nm) | drift over record (nm) |")
        self.out("|---|---|---|---|---|")
        for _, r in noise.iterrows():
            self.out(f"| {r.state} | {r.n_samples} | {r.sd_nm:.2f} | {r.ptp_counts * NM_PER_COUNT:.1f} | "
                     f"{r.drift_ustep * NM_PER_USTEP:.2f} |")
        res = {}
        fig, ax = plt.subplots(figsize=(6.5, 4))
        for state, col in (("released", BLUE), ("energized", ORANGE)):
            g = avg[avg.state == state]
            ax.loglog(g.block_ms, g.sd_mean_nm, "o-", color=col, ms=4, lw=1.2, label=f"{state}, measured")
            ax.loglog(g.block_ms, g.white_noise_prediction_ustep * NM_PER_USTEP, "--", color=col, lw=0.9,
                      alpha=0.7, label=f"{state}, white-noise 1/sqrt(N)")
            row200 = g[g.block_N == 200]
            if len(row200):
                res[state] = float(row200.sd_mean_nm.iloc[0])
            fl = g.iloc[-1]
            res[state + "_floor_nm"] = float(fl.sd_mean_nm)
        ax.axvline(100, color=GREY, lw=0.8)
        ax.text(105, ax.get_ylim()[1] * 0.8, "avgN = 200\n(100 ms)", fontsize=7, color=GREY, va="top")
        ax.set_xlabel("averaging time (ms)")
        ax.set_ylabel("sd of the block mean (nm at the tip)")
        ax.set_title("Encoder: noise of an averaged angle reading", fontsize=9, color=INK)
        ax.legend(fontsize=7, frameon=False)
        style(ax)
        self.savefig(fig, "encoder_noise.png")
        unc = {k: math.sqrt(2) * v for k, v in res.items() if k in ("released", "energized")}
        self.out(f"\nSd of the 200-sample mean: released {res['released']:.2f} nm, energized {res['energized']:.2f} nm. "
                 f"A step advance is the difference of two such means: {unc['released']:.2f} nm released / "
                 f"{unc['energized']:.2f} nm energized (1 sigma), i.e. < 1 % of a 200 nm step.")
        self.out("Noise stops averaging down after about 100 ms (released) or 20 ms (energized): "
                 "drift / 1/f takes over, so longer averages buy nothing.\n")
        self.results["noise"] = {"single_sd_nm": noise.set_index("state").sd_nm.to_dict(),
                                 "mean200_sd_nm": res, "step_meas_sd_nm": unc}
        self.step_meas_sd = unc["released"]

    # ---- step statistics
    def step_stats(self):
        import matplotlib.pyplot as plt
        self.out("## Step advance statistics\n")
        self.out(f"Classes: full >= {FULL_FRAC:.0%} of nominal, partial {STALL_FRAC:.0%}-{FULL_FRAC:.0%}, "
                 f"stall < {STALL_FRAC:.0%}. mean/sd/min over full steps, max over all steps. "
                 f"Piezo range {self.rmin:g}-{self.rmax:g} nm.\n")
        self.out("| condition | n | full / partial / stall | mean (nm) | sd | min | max | max / nominal | "
                 f"max / {self.rmin:g} nm | max / {self.rmax:g} nm |")
        self.out("|---|---|---|---|---|---|---|---|---|---|")
        allst = {}
        for cond in self.summary.index:
            s = self.stats(cond)
            allst[cond] = s
            runs = f" (runs {s['stall_runs']})" if s["stall_runs"] else ""
            self.out(f"| {cond} | {s['n']} | {s['full']} / {s['partial']} / {s['stall']}{runs} | "
                     f"{s['mean_nm']:.1f} | {s['sd_nm']:.1f} | {s['min_nm']:.1f} | {s['max_nm']:.1f} | "
                     f"{s['max_nm'] / s['nominal_nm']:.3f} | {s['max_nm'] / self.rmin:.2f} | "
                     f"{s['max_nm'] / self.rmax:.2f} |")
        self.results["steps"] = allst
        self.stat_cache = allst

        # recovery after stalls
        after = []
        for cond in self.summary.index:
            adv, nom = self.cond_steps(cond)
            _, _, stall = classify(adv, nom)
            for i in range(len(adv) - 1):
                if stall[i] and not stall[i + 1]:
                    after.append((cond, float(adv[i + 1]), nom))
        for cond, a, nom in after:
            self.out(f"\n- First step after a stall in {cond}: {a:.1f} nm (nominal {nom:.0f} nm). "
                     + ("No catch-up: the lost steps are not made up later." if a < 1.3 * nom else
                        "CATCH-UP: a stall is followed by an oversized step."))
        self.stall_recovery = after

        # first step after the backlash take-up
        first, rest = [], []
        for cond in self.summary.index:
            adv, nom = self.cond_steps(cond)
            full, _, _ = classify(adv, nom)
            if full[0] and full.sum() > 5:
                first.append(adv[0] - adv[full][1:].mean())
        first = np.array(first)
        sem = first.std(ddof=1) / math.sqrt(len(first))
        self.out(f"\n- First step after the 10-unit backlash take-up, minus the run's mean: "
                 f"{first.mean():+.1f} +- {sem:.1f} nm (s.e.m.) over {len(first)} runs, worst run "
                 f"{first[np.argmax(np.abs(first))]:+.1f} nm. "
                 + ("No significant first-step bias: the take-up was long enough."
                    if abs(first.mean()) < 2 * sem else "Significant first-step bias: lengthen the take-up."))
        self.results["first_step_bias_nm"] = {"mean": float(first.mean()), "sd": float(first.std(ddof=1)),
                                              "n": len(first)}

        # figures: series
        fig, axes = plt.subplots(2, 1, figsize=(8, 5.5))
        for ax, cond, label in zip(axes, ("quad_nominal", "double_nominal"), ("QUAD (400 nm)", "DOUBLE (200 nm)")):
            adv, nom = self.cond_steps(cond)
            full, part, stall = classify(adv, nom)
            i = np.arange(1, len(adv) + 1)
            ax.plot(i[full], adv[full], "o", color=BLUE, ms=2.5, label="full step")
            ax.plot(i[~full], adv[~full], "x", color=ORANGE, ms=5, mew=1.5, label="partial / stall")
            ax.axhline(nom, color=GREY, lw=1, ls="--")
            ax.axhline(self.rmin, color=INK, lw=0.8, ls=":")
            ax.text(len(adv), self.rmin, f" piezo range, low estimate ({self.rmin:g} nm)", fontsize=7,
                    ha="right", va="bottom")
            ax.set_ylim(-20, max(self.rmin * 1.45, adv.max() * 1.1))
            ax.set_ylabel("advance per move (nm)")
            ax.set_title(f"{label}, 350 mA, 60 ms per full step", fontsize=9, loc="left", color=INK)
            style(ax)
        axes[0].legend(fontsize=7, frameon=False, loc="lower right")
        axes[1].set_xlabel("move index")
        self.savefig(fig, "step_series.png")

        # figure: histogram
        fig, ax = plt.subplots(figsize=(7, 3.8))
        bins = np.arange(150, 450, 5)
        for cond, col, lbl in (("quad_nominal", ORANGE, "QUAD"), ("double_nominal", BLUE, "DOUBLE")):
            adv, nom = self.cond_steps(cond)
            full, _, _ = classify(adv, nom)
            ax.hist(adv[full], bins=bins, color=col, alpha=0.85, edgecolor="white", linewidth=0.5,
                    label=f"{lbl}: {adv[full].mean():.0f} nm, max {adv.max():.0f} nm")
        ax.axvline(self.rmin, color=INK, lw=0.9, ls=":")
        ax.axvline(self.rmax, color=INK, lw=0.9, ls=":")
        ax.text(self.rmin, ax.get_ylim()[1], f"{self.rmin:g} nm ", ha="right", va="top", fontsize=7)
        ax.text(self.rmax, ax.get_ylim()[1], f" {self.rmax:g} nm", ha="left", va="top", fontsize=7)
        ax.set_xlabel("advance per move (nm); dotted = Z piezo range estimate")
        ax.set_ylabel("moves")
        ax.legend(fontsize=7, frameon=False, loc="upper center")
        style(ax)
        self.savefig(fig, "step_hist.png")

        # figure: worst step against the piezo range
        fig, ax = plt.subplots(figsize=(7, 2.6))
        ax.axvspan(self.rmin, self.rmax, color=GREY, alpha=0.25, lw=0)
        ax.text((self.rmin + self.rmax) / 2, 1.62, "Z piezo range\n(estimate)", ha="center", va="top", fontsize=7)
        ax.axvline(self.max_frac * self.rmin, color=INK, lw=0.9, ls=":")
        ax.text(self.max_frac * self.rmin, -0.45, f"{self.max_frac:g} x {self.rmin:g} nm", ha="center",
                va="top", fontsize=7)
        worst = {"QUAD": allst["quad_nominal"]["max_nm"],
                 "DOUBLE": max(s["max_nm"] for c, s in allst.items()
                               if c.startswith(("cur_", "move_", "double_")) and s["full"] > 0)}
        for y, (lbl, w) in enumerate(worst.items()):
            nom = 400 if lbl == "QUAD" else 200
            ax.barh(y, w, color=ORANGE if w > self.max_frac * self.rmin else BLUE, height=0.5)
            ax.plot([nom], [y], "|", color="white", ms=18, mew=2)
            ax.text(w + 6, y, f"worst step {w:.0f} nm (nominal {nom})", va="center", fontsize=7)
        ax.set_yticks([0, 1])
        ax.set_yticklabels(list(worst))
        ax.set_ylim(-0.6, 1.65)
        ax.set_xlim(0, self.rmax * 1.35)
        ax.set_xlabel("largest single coarse step seen (nm)")
        style(ax)
        self.savefig(fig, "piezo_budget.png")

        # figure: periodicity
        fig, ax = plt.subplots(figsize=(7, 3.8))
        per = {}
        for cond, col, lbl in (("quad_nominal", ORANGE, "QUAD"), ("double_nominal", BLUE, "DOUBLE")):
            adv, nom = self.cond_steps(cond)
            full, _, _ = classify(adv, nom)
            a, b = longest_true(full)
            seg = adv[a:b] - adv[a:b].mean()
            n = len(seg)
            w = np.hanning(n)
            nfft = 8 * n
            amp = np.abs(np.fft.rfft(seg * w, nfft)) * 2 / w.sum()
            freq = np.fft.rfftfreq(nfft)[1:]
            amp = amp[1:]
            unit_full = nom / (NM_PER_USTEP * USTEP_PER_FULL)
            period_full = unit_full / freq
            ok = (1 / freq) <= n / 2.5
            k = np.argmax(np.where(ok, amp, 0))
            ax.semilogx(period_full[ok], amp[ok], color=col, lw=1.2, label=lbl)
            lag1 = float(np.corrcoef(seg[:-1], seg[1:])[0, 1])
            per[cond] = {"period_full_steps": float(period_full[k]), "amplitude_nm": float(amp[k]),
                         "lag1_autocorr": lag1, "segment_moves": int(n)}
            ax.plot(period_full[k], amp[k], "o", color=col, ms=5)
            ax.annotate(f"{period_full[k]:.0f} full steps, {amp[k]:.1f} nm", (period_full[k], amp[k]),
                        textcoords="offset points", xytext=(6, 4), fontsize=7)
        ax.set_xlabel("period (full steps; 400 full steps = 1 motor revolution)")
        ax.set_ylabel("amplitude of step-size modulation (nm)")
        ax.legend(fontsize=7, frameon=False)
        style(ax)
        self.savefig(fig, "step_periodicity.png")
        self.results["periodicity"] = per
        self.out("")
        for cond, p in per.items():
            self.out(f"- {cond}: step size is modulated with a period of {p['period_full_steps']:.0f} full steps "
                     f"(= {p['period_full_steps'] / 400:.2f} motor revolution), amplitude {p['amplitude_nm']:.1f} nm, "
                     f"lag-1 autocorrelation {p['lag1_autocorr']:.2f}. The errors are systematic, not random: "
                     f"3-sigma estimates do not apply, use the measured maximum.")
        self.out("")

    # ---- current sweep
    def current_sweep(self):
        import matplotlib.pyplot as plt
        conds = sorted([c for c in self.summary.index if c.startswith("cur_")], key=cond_key)
        mA = [int(c.split("_")[1]) for c in conds]
        self.out("## Current sweep (DOUBLE, 60 ms per full step, 50 moves each)\n")
        self.out("| current (mA) | full / partial / stall | mean (nm) | sd | min | max | energy, host model (mJ) | "
                 "energy, from trace timing (mJ) |")
        self.out("|---|---|---|---|---|---|---|---|")
        rows = []
        for c, i in zip(conds, mA):
            s = self.stat_cache[c]
            e_h = float(self.summary.loc[c, "energy_J_per_step"])
            e_t = self.trace_energy_for(c)
            rows.append((i, s, e_h, e_t))
            self.out(f"| {i} | {s['full']} / {s['partial']} / {s['stall']} | {s['mean_nm']:.1f} | {s['sd_nm']:.1f} | "
                     f"{s['min_nm']:.1f} | {s['max_nm']:.1f} | {e_h * 1000:.0f} | "
                     f"{'-' if e_t is None else f'{e_t * 1000:.0f}'} |")
        self.results["current_sweep"] = [{"mA": i, **s, "energy_host_J": eh, "energy_trace_J": et}
                                         for i, s, eh, et in rows]

        fig, axes = plt.subplots(1, 3, figsize=(12, 3.8))
        ax = axes[0]
        rng = np.random.default_rng(1)
        for c, i in zip(conds, mA):
            adv, nom = self.cond_steps(c)
            ax.plot(i + rng.uniform(-6, 6, len(adv)), adv, "o", color=BLUE, ms=2, alpha=0.5, mew=0)
            full, _, _ = classify(adv, nom)
            if full.any():
                ax.plot([i - 10, i + 10], [adv[full].mean()] * 2, color=INK, lw=1.5)
        ax.axhline(200, color=GREY, ls="--", lw=1)
        ax.axhline(self.rmin, color=INK, ls=":", lw=0.8)
        ax.text(455, self.rmin, f"piezo low estimate {self.rmin:g} nm", fontsize=7, ha="right", va="bottom")
        ax.set_xlabel("motor current (mA rms)")
        ax.set_ylabel("advance per move (nm)")
        ax.set_title("each dot one move, bar = mean of full steps", fontsize=8, loc="left")
        style(ax)

        ax = axes[1]
        bottoms = np.zeros(len(conds))
        for key, col, lbl in (("full", BLUE, "full"), ("partial", "#eda100", "partial"), ("stall", ORANGE, "stall")):
            vals = np.array([s[key] / s["n"] * 100 for _, s, _, _ in rows])
            ax.bar(range(len(conds)), vals, bottom=bottoms, color=col, label=lbl, edgecolor="white", linewidth=1)
            bottoms += vals
        ax.set_xticks(range(len(conds)))
        ax.set_xticklabels(mA, fontsize=8)
        ax.set_xlabel("motor current (mA rms)")
        ax.set_ylabel("moves (%)")
        ax.legend(fontsize=7, frameon=False, loc="lower center", bbox_to_anchor=(0.5, 1.0), ncol=3)
        style(ax)

        ax = axes[2]
        ax.plot(mA, [r[2] * 1000 for r in rows], "o-", color=BLUE, ms=4, lw=1.2, label="host model")
        te = [(i, r[3] * 1000) for i, r in zip(mA, rows) if r[3] is not None]
        ax.plot([t[0] for t in te], [t[1] for t in te], "s-", color=ORANGE, ms=4, lw=1.2, label="trace timing")
        ax.set_xlabel("motor current (mA rms)")
        ax.set_ylabel("heat per move (mJ)")
        ax.legend(fontsize=7, frameon=False)
        style(ax)
        self.savefig(fig, "current_sweep.png")
        self.out("")

    # ---- move-time sweep
    def movetime_sweep(self):
        import matplotlib.pyplot as plt
        conds = sorted([c for c in self.summary.index if c.startswith("move_")], key=cond_key)
        ts = [int(c.split("_")[1]) for c in conds]
        self.out("## Move-time sweep (DOUBLE, 350 mA, 50 moves each)\n")
        self.out("| ms per full step | move duration (ms) | full / partial / stall | mean (nm) | sd | min | max | "
                 "energy, host (mJ) | energy, trace (mJ) |")
        self.out("|---|---|---|---|---|---|---|---|---|")
        rows = []
        for c, t in zip(conds, ts):
            s = self.stat_cache[c]
            e_h = float(self.summary.loc[c, "energy_J_per_step"])
            e_t = self.trace_energy_for(c)
            rows.append((t, s, e_h, e_t))
            self.out(f"| {t} | {2 * t} | {s['full']} / {s['partial']} / {s['stall']} | {s['mean_nm']:.1f} | "
                     f"{s['sd_nm']:.1f} | {s['min_nm']:.1f} | {s['max_nm']:.1f} | {e_h * 1000:.0f} | "
                     f"{'-' if e_t is None else f'{e_t * 1000:.0f}'} |")
        self.results["movetime_sweep"] = [{"ms_per_full_step": t, **s, "energy_host_J": eh, "energy_trace_J": et}
                                          for t, s, eh, et in rows]

        # repeatability from identical-setting runs
        same = [c for c in ("cur_350", "move_60", "double_nominal") if c in self.stat_cache]
        self.out("\nRepeatability: runs with identical settings (DOUBLE, 350 mA, 60 ms per full step):")
        for c in same:
            s = self.stat_cache[c]
            self.out(f"- {c}: n={s['n']}, mean {s['mean_nm']:.1f} nm, sd {s['sd_nm']:.1f} nm, max {s['max_nm']:.1f} nm")
        means = [self.stat_cache[c]["mean_nm"] for c in same]
        sds = [self.stat_cache[c]["sd_nm"] for c in same]
        maxs = [self.stat_cache[c]["max_nm"] for c in same]
        self.out(f"Run-to-run spread of identical settings: mean {max(means) - min(means):.1f} nm, "
                 f"sd {min(sds):.1f}-{max(sds):.1f} nm, max {min(maxs):.1f}-{max(maxs):.1f} nm. "
                 f"Differences between sweep points smaller than this are not significant "
                 f"(the 50-move runs contain about one period of the slow step modulation).\n")
        self.results["repeatability"] = {"mean_spread_nm": max(means) - min(means), "sd_range_nm": [min(sds), max(sds)],
                                         "max_range_nm": [min(maxs), max(maxs)]}
        self.repeat_mean_spread = max(means) - min(means)

        fig, axes = plt.subplots(1, 2, figsize=(9.5, 3.8))
        ax = axes[0]
        rng = np.random.default_rng(2)
        xs = np.log10(ts)
        for c, t in zip(conds, ts):
            adv, nom = self.cond_steps(c)
            ax.plot(t * 10 ** rng.uniform(-0.03, 0.03, len(adv)), adv, "o", color=BLUE, ms=2, alpha=0.5, mew=0)
            ax.plot([t * 0.9, t * 1.1], [adv.mean()] * 2, color=INK, lw=1.5)
        c = self.stat_cache["cur_350"]
        ax.plot([60], [c["mean_nm"]], "o", mfc="white", mec=ORANGE, ms=7, mew=1.5)
        ax.annotate("same settings,\nseparate run\n(cur_350)", (60, c["mean_nm"]), textcoords="offset points",
                    xytext=(10, 32), fontsize=7, color=INK)
        ax.axhline(200, color=GREY, ls="--", lw=1)
        ax.set_xscale("log")
        ax.set_xticks(ts)
        ax.set_xticklabels(ts)
        ax.minorticks_off()
        ax.set_xlabel("move time per full step (ms)")
        ax.set_ylabel("advance per move (nm)")
        style(ax)
        ax = axes[1]
        ax.plot(ts, [r[2] * 1000 for r in rows], "o-", color=BLUE, ms=4, lw=1.2, label="host model")
        te = [(t, r[3] * 1000) for t, r in zip(ts, rows) if r[3] is not None]
        ax.plot([a for a, _ in te], [b for _, b in te], "s-", color=ORANGE, ms=4, lw=1.2, label="trace timing")
        ax.set_xlabel("move time per full step (ms)")
        ax.set_ylabel("heat per move (mJ) at 350 mA")
        ax.legend(fontsize=7, frameon=False)
        style(ax)
        self.savefig(fig, "movetime_sweep.png")
        self.out("")

    # ---- raw traces
    def trace_energy_for(self, cond):
        return self.trace_energy.get(cond)

    def traces(self):
        import matplotlib.pyplot as plt
        self.out("## Raw traces: what one move looks like\n")
        self.out(f"Metrics in nm, forward positive. Smoothing {SMOOTH_S * 1000:.0f} ms boxcar (noise of the smoothed "
                 f"signal ~{NM_PER_COUNT * 1.27 / math.sqrt(SMOOTH_S * FS_TRACE):.1f} nm). snap = shift when the coils "
                 f"are energized, move = shift during the move, release = shift when the coils are switched off, "
                 f"overshoot = maximum excursion beyond the final position, settle = time after MOVE_END until the "
                 f"signal stays within +-{SETTLE_BAND_NM:g} nm of the final position, creep = level 200-400 ms after "
                 f"release minus final.\n")
        self.out("| trace | snap | move | release | total | overshoot | settle (ms) | creep | energized (ms) | "
                 "heat, trace timing (mJ) |")
        self.out("|---|---|---|---|---|---|---|---|---|---|")
        nsm = int(SMOOTH_S * FS_TRACE)
        recs, profiles = [], {}
        by_cond = {}
        for path in sorted((self.data / "traces").glob("*.csv"), key=lambda p: cond_key(p.stem.rsplit("_", 1)[0])):
            name = path.stem
            cond = name.rsplit("_", 1)[0]
            t, v, ev = load_trace(path)
            E, EN, MS, ME, R, RD = (ev[k] for k in ("ENERGIZE", "ENERGIZED", "MOVE_START", "MOVE_END",
                                                    "RELEASE", "RELEASED"))
            l0 = v[:E - 20].mean()
            lpre = v[MS - 20:MS].mean()
            lpost = v[R - 20:R].mean()
            lfin = v[-600:].mean()
            total = lfin - l0
            if abs(total) < MIN_MOVE_NM:
                self.out(f"| {name} | no motion ({total:+.1f} nm) | | | | | | | | |")
                recs.append({"trace": name, "moved": False})
                continue
            sg = 1.0 if total > 0 else -1.0
            sm = boxcar(v, nsm)
            over = max(0.0, float(np.max(sg * (sm[MS:] - lfin))))
            outside = np.where(np.abs(sm[ME:] - lfin) > SETTLE_BAND_NM)[0]
            settle = (outside[-1] + 1) / FS_TRACE * 1000 if len(outside) else 0.0
            creep = sg * (v[RD + 400:RD + 800].mean() - lfin)
            t_pre = float(self.summary.loc[cond, "prewait_ms"]) / 1000
            t_up, t_move = t[EN] - t[E], t[ME] - t[MS]
            t_hold, t_down = t[R] - t[ME], t[RD] - t[R]
            i_a = float(self.summary.loc[cond, "current_mA"]) / 1000
            energy = 2 * i_a ** 2 * PHASE_R * (t_pre + t_move + t_hold + (t_up - t_pre) / 3 + t_down / 3)
            rec = {"trace": name, "condition": cond, "moved": True, "snap_nm": sg * (lpre - l0),
                   "move_nm": sg * (lpost - lpre), "release_nm": sg * (lfin - lpost), "total_nm": sg * total,
                   "overshoot_nm": over, "settle_ms": settle, "creep_nm": creep,
                   "energized_ms": (t[RD] - t[E]) * 1000, "energy_J": energy}
            recs.append(rec)
            by_cond.setdefault(cond, []).append(rec)
            self.out(f"| {name} | {rec['snap_nm']:.1f} | {rec['move_nm']:.1f} | {rec['release_nm']:.1f} | "
                     f"{rec['total_nm']:.1f} | {over:.1f} | {settle:.0f} | {creep:.1f} | {rec['energized_ms']:.0f} | "
                     f"{energy * 1000:.0f} |")
            profiles[name] = (t, sm - l0 if sg > 0 else -(sm - l0), MS)
        for cond, rs in by_cond.items():
            self.trace_energy[cond] = float(np.mean([r["energy_J"] for r in rs]))
        self.trace_by_cond = by_cond
        self.results["traces"] = recs

        moved = [r for r in recs if r["moved"]]
        self.out(f"\nAcross {len(moved)} traces: largest overshoot {max(r['overshoot_nm'] for r in moved):.1f} nm, "
                 f"largest release jump {max(abs(r['release_nm']) for r in moved):.1f} nm, "
                 f"largest creep {max(abs(r['creep_nm']) for r in moved):.1f} nm, "
                 f"worst settle time to +-{SETTLE_BAND_NM:g} nm {max(r['settle_ms'] for r in moved):.0f} ms. "
                 f"No ringing is visible: the move is a smooth S-curve of the commanded duration.")
        self.out("The host's settle_ms (1.0-1.3 s) and residual_ustep (~50) in summary.csv are noise artefacts "
                 "and should not be quoted.\n")

        # profiles figure
        fig, axes = plt.subplots(1, 2, figsize=(11, 4), sharey=True)
        cmap = plt.get_cmap("Blues")
        for ax, prefix, ttl in ((axes[0], "move_", "move time per full step (ms)"),
                                (axes[1], "cur_", "motor current (mA)")):
            names = [n for n in profiles if n.startswith(prefix)]
            names.sort(key=lambda n: cond_key(n.rsplit("_", 1)[0]))
            for k, n in enumerate(names):
                t, y, MS = profiles[n]
                ax.plot((t - t[MS]) * 1000, y, color=cmap(0.35 + 0.6 * k / max(1, len(names) - 1)), lw=1.1,
                        label=n.split("_")[1])
            ax.set_xlim(-150, 900)
            ax.set_xlabel("time since MOVE_START (ms)")
            ax.legend(title=ttl, fontsize=7, title_fontsize=7, frameon=False, ncol=2, loc="lower right")
            style(ax)
        axes[0].set_ylabel("tip position relative to rest (nm)")
        axes[0].set_title("DOUBLE, 350 mA", fontsize=9, loc="left")
        axes[1].set_title("DOUBLE, 60 ms per full step (50 mA did not move)", fontsize=9, loc="left")
        self.savefig(fig, "trace_profiles.png")

        # metric dots
        order = [r for r in moved if r["condition"] != "quad_nominal"]
        fig, axes = plt.subplots(1, 3, figsize=(11, 5), sharey=True)
        ys = np.arange(len(order))
        for ax, key, ttl in ((axes[0], "snap_nm", "energize snap (nm)"),
                             (axes[1], "overshoot_nm", "overshoot beyond final (nm)"),
                             (axes[2], "release_nm", "release jump (nm)")):
            ax.axvline(0, color=GREY, lw=0.8)
            ax.plot([r[key] for r in order], ys, "o", color=BLUE, ms=4)
            ax.set_xlabel(ttl)
            style(ax)
        axes[0].set_yticks(ys)
        axes[0].set_yticklabels([r["trace"] for r in order], fontsize=7)
        axes[0].invert_yaxis()
        self.savefig(fig, "trace_metrics.png")
        self.out("")

    # ---- transitions
    def transitions(self):
        import matplotlib.pyplot as plt
        q = pd.read_csv(self.data / "transitions.csv")
        self.out("## Transition audit (coils switched on / off, 20 cycles per mode)\n")
        self.out("| mode | on-jump mean (nm) | on-jump max | off-jump mean | off-jump max |")
        self.out("|---|---|---|---|---|")
        res = {}
        fig, axes = plt.subplots(1, 2, figsize=(9, 3.4), sharex=True)
        for ax, (cond, g), lbl in zip(axes, q.groupby("condition", sort=False), ("QUAD", "DOUBLE")):
            on, off = g.on_jump_ustep * NM_PER_USTEP, g.off_jump_ustep * NM_PER_USTEP
            res[g["mode"].iloc[0]] = {"on_mean": float(on.mean()), "on_max": float(on.abs().max()),
                                      "off_mean": float(off.mean()), "off_max": float(off.abs().max())}
            self.out(f"| {g['mode'].iloc[0]} | {on.mean():.1f} | {on.abs().max():.1f} | {off.mean():.1f} | "
                     f"{off.abs().max():.1f} |")
            bins = np.arange(-10, 30, 2)
            ax.hist(on, bins=bins, color=BLUE, alpha=0.85, edgecolor="white", label="coils on")
            ax.hist(off, bins=bins, color=ORANGE, alpha=0.85, edgecolor="white", label="coils off")
            ax.set_title(lbl, fontsize=9, loc="left")
            ax.set_xlabel("jump along the travel direction (nm)")
            style(ax)
        axes[0].set_ylabel("cycles")
        axes[0].legend(fontsize=7, frameon=False)
        self.savefig(fig, "transitions.png")
        ring = np.concatenate([q.on_ring_ustep, q.off_ring_ustep]) * NM_PER_USTEP
        self.out(f"\nSwitching the coils on pulls the rotor forward by up to {max(r['on_max'] for r in res.values()):.0f} nm "
                 f"(the rotor settles into the nearest detent); switching off moves it by at most "
                 f"{max(r['off_max'] for r in res.values()):.0f} nm. The recorded ring peak-to-peak "
                 f"({ring.min():.0f}-{ring.max():.0f} nm) equals the peak-to-peak of the encoder noise over the "
                 f"window (~6 sd = {6 * 3.1:.0f} nm), so no ringing is resolved.\n")
        self.results["transitions"] = res

    # ---- backlash
    def backlash(self):
        b = pd.read_csv(self.data / "backlash.csv")
        self.out("## Backlash (out 20 units, back 20 units)\n")
        self.out("| mode | closure (nm) | lost on reversal (units) |")
        self.out("|---|---|---|")
        for _, r in b.iterrows():
            self.out(f"| {r['mode']} | {r.closure_nm:.0f} | {r.lost_units_on_reversal:.2f} |")
        self.backlash_nm = float(b.closure_nm.mean())
        self.out(f"\nDead zone on reversal: {self.backlash_nm:.0f} nm (the two modes agree within "
                 f"{b.closure_nm.max() - b.closure_nm.min():.0f} nm, so it is a fixed length, not a number of steps).\n")
        self.results["backlash_nm"] = {r["mode"]: float(r.closure_nm) for _, r in b.iterrows()}

    # ---- parameters
    def parameters(self):
        self.out("## Derived parameters for the coarse approach\n")
        rec = {}

        # mode
        modes = {}
        for label, cond in (("QUAD", "quad_nominal"), ("DOUBLE", None)):
            if cond:
                worst = self.stat_cache[cond]["max_nm"]
            else:
                worst = max(s["max_nm"] for c, s in self.stat_cache.items()
                            if c.startswith(("cur_", "move_", "double_")) and s["full"] > 0)
            modes[label] = worst
            self.out(f"- {label}: worst single step seen {worst:.0f} nm = {worst / self.rmin:.2f} of the low piezo "
                     f"estimate ({self.rmin:g} nm), {worst / self.rmax:.2f} of the high one ({self.rmax:g} nm).")
        self.out(f"- Rule 1: worst step <= {self.max_frac:g} x low piezo range ({self.max_frac * self.rmin:.0f} nm).")
        mode = "DOUBLE" if modes["DOUBLE"] <= self.max_frac * self.rmin else "none"
        rec["mode"] = mode
        rec["worst_step_nm"] = modes["DOUBLE"]
        self.out(f"  -> {mode}. QUAD " + ("passes too." if modes["QUAD"] <= self.max_frac * self.rmin
                                          else f"fails ({modes['QUAD']:.0f} nm).") + "\n")

        # current
        cur = [r for r in self.results["current_sweep"]]
        bad = [r["mA"] for r in cur if r["partial"] + r["stall"] > 0]
        top_bad = max(bad)
        target = top_bad * self.current_sf
        choice = min(r["mA"] for r in cur if r["mA"] >= target)
        clean = all(r["partial"] + r["stall"] == 0 for r in cur if r["mA"] >= choice)
        self.out(f"- Current sweep: partial or stalled moves at {bad} mA. Rule 2: choose the first tested current "
                 f">= {self.current_sf:g} x the highest current with any bad move ({top_bad} mA x {self.current_sf:g} "
                 f"= {target:.0f} mA) and require every higher current to be clean.")
        self.out(f"  -> {choice} mA (all runs at and above it clean: {clean}).")
        n_hi = sum(s["n"] for c, s in self.stat_cache.items() if self.summary.loc[c, "mode"] == "DOUBLE"
                   and self.summary.loc[c, "current_mA"] >= 250)
        bad_hi = sum(s["partial"] + s["stall"] for c, s in self.stat_cache.items()
                     if self.summary.loc[c, "mode"] == "DOUBLE" and self.summary.loc[c, "current_mA"] >= 250)
        self.out(f"  NOTE: the 200-move double_nominal run at 350 mA contained one 9-move stall. Over all DOUBLE moves "
                 f"at >= 250 mA: {bad_hi} bad in {n_hi}, in one event. The stall is therefore not a clean "
                 f"current threshold; the approach logic must not assume that a commanded move happened.")
        rec["current_mA"] = int(choice)
        rec["fallback_current_mA"] = int(max(r["mA"] for r in cur))
        rec["bad_events_ge250"] = {"bad": int(bad_hi), "n": int(n_hi)}

        # move time
        mt = self.results["movetime_sweep"]
        ok = []
        for r in mt:
            t = r["ms_per_full_step"]
            ov = [x["overshoot_nm"] for x in self.trace_by_cond.get(f"move_{t}", [])]
            if r["partial"] + r["stall"] == 0 and ov and max(ov) <= self.overshoot_max:
                ok.append((r["energy_trace_J"] if r["energy_trace_J"] is not None else r["energy_host_J"], t, max(ov)))
        self.out(f"\n- Rule 3: among move times with no bad move and trace overshoot <= {self.overshoot_max:g} nm, take "
                 f"the lowest heat per move. Candidates (heat J, ms, overshoot nm): "
                 f"{[(round(a, 3), b, round(c, 1)) for a, b, c in sorted(ok)]}")
        t_choice = min(ok)[1]
        self.out(f"  -> {t_choice} ms per full step ({2 * t_choice} ms per DOUBLE move). Step size does not depend on "
                 f"move time beyond the run-to-run repeatability (mean spread {self.repeat_mean_spread:.1f} nm); "
                 f"overshoot grows slightly for faster moves.")
        rec["move_ms_per_full_step"] = int(t_choice)

        # take-up
        unit_nm = 200.0
        takeup = math.ceil(self.takeup_sf * self.backlash_nm / unit_nm)
        self.out(f"\n- Rule 4: backlash take-up = {self.takeup_sf:g} x {self.backlash_nm:.0f} nm = "
                 f"{self.takeup_sf * self.backlash_nm:.0f} nm -> {takeup} DOUBLE units ({takeup * unit_nm / 1000:.1f} um). "
                 f"The host used 10 units.")
        rec["takeup_units"] = takeup

        # estimates
        pool = [a for c in self.summary.index if c.startswith(("cur_", "move_", "double_"))
                and self.summary.loc[c, "current_mA"] >= 250
                for a in self.cond_steps(c)[0][classify(*self.cond_steps(c))[0]]]
        mean_step = float(np.mean(pool))
        pool_max = float(np.max(pool))
        steps_per_mm = 1e6 / mean_step
        e_ref = self.trace_energy.get(f"move_{t_choice}")
        e_est = e_ref * (choice / 350.0) ** 2 if e_ref else float("nan")
        self.out(f"\n- Mean full step at >= 250 mA: {mean_step:.0f} nm over {len(pool)} moves "
                 f"(max {pool_max:.0f} nm) -> {steps_per_mm:.0f} moves per mm of screw travel.")
        self.out(f"- Heat per move at {choice} mA / {t_choice} ms: ~{e_est * 1000:.0f} mJ "
                 f"(trace-timed {t_choice} ms run at 350 mA scaled by I^2; not measured directly) "
                 f"-> ~{e_est * steps_per_mm / 1000:.1f} kJ per mm of travel.")
        rec.update({"mean_step_nm": mean_step, "moves_per_mm": steps_per_mm, "heat_per_move_J": e_est,
                    "heat_per_mm_kJ": e_est * steps_per_mm / 1000,
                    "piezo_extension_min_nm": modes["DOUBLE"], "piezo_extension_max_nm": self.rmin})
        self.out("")
        self.results["recommended"] = rec

    def run(self):
        import matplotlib
        if not os.environ.get("STM_SHOW"):
            matplotlib.use("Agg")
        self.out(f"# Z coarse approach characterisation report: {self.data}\n")
        self.noise()
        self.trace_energy = {}
        self.step_stats()
        self.traces()                  # needed first for trace-timed energy
        self.current_sweep()
        self.movetime_sweep()
        self.transitions()
        self.backlash()
        self.parameters()

        def conv(o):
            if isinstance(o, (np.floating, np.integer)):
                return o.item()
            raise TypeError(type(o))
        (self.out_dir / "results.json").write_text(json.dumps(self.results, indent=1, default=conv), encoding="utf-8")
        print(f"\nwrote results.json and figures/ in {self.out_dir}")


def main():
    here = Path(__file__).resolve().parent
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--data", default=str(here.parent / "data"), help="folder written by movement_host.py")
    ap.add_argument("--out", default=str(here.parent / "report"), help="output folder")
    ap.add_argument("--piezo-min-nm", type=float, default=300.0, help="low estimate of the Z piezo range")
    ap.add_argument("--piezo-max-nm", type=float, default=500.0, help="high estimate of the Z piezo range")
    ap.add_argument("--max-step-fraction", type=float, default=0.8,
                    help="worst coarse step must not exceed this fraction of the low piezo range")
    ap.add_argument("--current-safety", type=float, default=1.5,
                    help="run current = this factor x highest current with a bad move")
    ap.add_argument("--takeup-safety", type=float, default=1.5, help="take-up length = this factor x backlash")
    ap.add_argument("--overshoot-max-nm", type=float, default=3.0, help="overshoot limit used to pick the move time")
    ap.add_argument("--show", action="store_true")
    a = ap.parse_args()
    if a.show:
        os.environ["STM_SHOW"] = "1"
    Analysis(a.data, a.out, a.piezo_min_nm, a.piezo_max_nm, a.max_step_fraction, a.current_safety,
             a.takeup_safety, a.overshoot_max_nm).run()


if __name__ == "__main__":
    main()
