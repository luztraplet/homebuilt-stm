# Report

The source of the project report, its figures and the measurements behind them.

**[Read the report (PDF)](../homebuilt_stm_report.pdf)**

## Contents

| Path | What it is |
|---|---|
| `latex/` | LaTeX source (`main.tex`, `refs.bib`). The finished PDF is `homebuilt_stm_report.pdf` at the top level. |
| `figures/` | All images used in the report; `photos/` holds the photos (instrument: © Leo Burkart). |
| `data/` | The measurements shown in the figures, one folder per day and run, as saved by the PC software (without its preview images). |

## Measurements per figure

| Figure in `figures/` | Runs in `data/` |
|---|---|
| `tunneling_vs_contact_…` | `2026-10-26/decay_26_10_1nA.png` (only the plot was saved), `2026-11-18/decay_0001` |
| `story_…` | `2026-11-18/scan_0011`, `scan_0030` |
| `topography_…` | `2026-11-18/scan_0022`, `2026-11-25/scan_0082` |
| `atomic_modes_…` | `2026-11-18/scan_0087`, `scan_0088`, `scan_0090` |
| `lattice_scales_…` | `2026-11-18/scan_0044`, `scan_0051`, `scan_0075` |
| `rotation_series_…` | `2026-11-18/scan_0057` to `scan_0061` |
| `piezo_constants_…` | `2026-11-15/stepcal_0002`, `2026-11-18/scan_0011`, `scan_0016`, `calib_0002` |
| `noise_and_loop_…` | `2026-11-14/noise_0001`, `2026-11-15/noise_0002`, `noise_0003`, `noise_0006`, `2026-11-25/looptune_0006` |

The scans are saved as `.gsf` (opens in [Gwyddion](http://gwyddion.net)), `.npy` and `.csv`; `settings.json` holds the
settings of the run.

## Build the PDF

With [MiKTeX](https://miktex.org) installed, run in `latex/`:

```powershell
texify --pdf main.tex
```

Then copy `main.pdf` to the top level as `homebuilt_stm_report.pdf`.
