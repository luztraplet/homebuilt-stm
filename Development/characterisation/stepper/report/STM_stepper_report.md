# DIY STM Z coarse approach characterization — report

> **Note on this report**
>
> This report was written largely with the help of an AI assistant, working from our measurements and analysis
> scripts. We have not reviewed it in full, so some sections are still rough and some conclusions may be wrong.
> Please treat it as working notes from the development, not as a checked result, and verify anything you rely on.

**Recordings:** one automated run: 1150 moves, 21 raw 2 kHz traces, 40 coil on/off cycles, 2 backlash runs, 4 min of encoder noise  
**Firmware and recording:** `Development/firmware/stepper/stepper_movement/stepper_movement.ino`, `movement_host.py`  
**Analysis and figures:** `analysis.py`

## Bottom line

The coarse approach works and is predictable enough to approach safely with a 300–500 nm Z piezo, provided the right step mode and a few rules are followed:

1. **Use DOUBLE mode (200 nm per move).** The largest single step seen in DOUBLE is **218 nm**, which is 73 % of the low piezo estimate (300 nm). In QUAD the nominal step is 400 nm and the largest seen is **418 nm**, more than the whole range of the piezo if it is only 300 nm, and 84 % of it if it reaches 500 nm. QUAD cannot be used safely.
2. **Run at 300 mA.** Below 250 mA the motor becomes unreliable (50 mA does not move at all; 150 and 200 mA show partial and stalled moves). From 250 mA to 450 mA the sweep is clean and the step size and spread are the same, so more current only adds heat (0.53 J vs 1.19 J per move at 300 vs 450 mA, 60 ms per full step, host model).
3. **Use 40 ms per full step (80 ms per move).** Step size does not depend on the move time within the run-to-run scatter. Energy per move grows with move time. 40 ms is a compromise; 25–60 ms would all be defensible.
4. **The step size is not random.** It is modulated with a period of exactly 100 full steps (a quarter of a motor revolution): amplitude about 5 nm in DOUBLE, 11 nm in QUAD. Because of this, a mean + 3σ estimate is meaningless. The approach logic must use the measured maximum.
5. **Stalls happen, but they are harmless for safety.** One 9-move stall occurred at 350 mA (about once in 700 moves at ≥ 250 mA). The motor then continued with normal 200 nm steps and made up nothing. The firmware's step counter then overstates travel, so the approach must be decided by the tunnelling current only, never by counted steps.
6. **The encoder is good enough by a large factor.** A step advance is measured to **0.5 nm (1σ)** when released, 1.0 nm when energized, against a 200 nm step.
7. **Reversing costs 1.56 µm of dead zone**, the same in both modes. Approach in one direction only. After any retract by reversing, drive at least 12 DOUBLE units (2.4 µm) forward before trusting step sizes again.
8. **The motor heats the head.** About 0.5 J per move at the recommended settings, about 5000 moves and about 2.6 kJ per millimetre of screw travel. The motor is thermally connected to a well-insulated mount of about 250 g aluminium (225 J/K), so the heat stays: an upper-bound estimate is about 12 K per millimetre of travel. Thermal drift after the approach was **not** measured and is the main open item.
9. **Two columns in the host's `summary.csv` are artefacts of encoder noise** (`settle_ms` of 1.0–1.3 s and `residual_ustep` of about 50). They must not be quoted; section 6 gives numbers recomputed from the raw traces.

> **Important:** the combination recommended here (300 mA, 40 ms per full step) was **never run**. The sweeps changed one parameter at a time around 350 mA / 60 ms. Section 9 gives a validation run (`X 200`) with acceptance criteria. Do the approach on the recommended settings only after it passes.

---

## 1. What was measured

Hardware as built: Teensy 4.0, TMC2208 (UART-configured, spreadCycle), motor 14HR05-0504S (0.9°, 17 Ω), 0.2 mm screw, 5:1 reduction, AS5047U magnetic encoder on the motor shaft.

| Scale | Value |
|---|---|
| 1 full step | 256 µsteps = 100 nm at the tip |
| 1 µstep | 0.39 nm |
| 1 encoder count | 6.25 µsteps = 2.44 nm |
| DOUBLE move (nominal) | 512 µsteps = 200 nm, two park slots |
| QUAD move (nominal) | 1024 µsteps = 400 nm, one park slot |

Every measured move starts and ends with the coils **released**. The encoder is read as the mean of 200 samples (about 100 ms) before and after, so a step advance includes everything the motor does between two rest states: energize snap, the move itself and the release jump.

All measurements are **forward**. For every condition the host first drives 10 units forward at 350 mA and discards them (backlash take-up), runs the measurement, then rewinds by the advanced distance in one continuous reverse move. This keeps screw travel bounded without ever measuring in the reverse direction.

| Experiment | Condition | Moves / records |
|---|---|---|
| Encoder noise | released 180 s, energized 60 s, 2 kHz | 360 001 + 120 000 samples |
| Headline step statistics | QUAD and DOUBLE, 350 mA, 60 ms per full step | 200 moves each |
| Current sweep | DOUBLE, 50 … 450 mA (9 values), 60 ms | 50 moves each, 1 trace each |
| Move-time sweep | DOUBLE, 350 mA, 15 … 160 ms per full step (6 values) | 50 moves each, 1 trace each |
| Transition audit | QUAD and DOUBLE, coils on/off | 20 cycles each |
| Backlash | out 20 units, back 20 units, both modes | 1 run each |

The sweeps are short (50 moves) and each trace is a single move, so differences between neighbouring sweep points are only meaningful if they exceed the run-to-run repeatability measured in section 5.

---

## 2. The encoder is not the limit

| State | Single-sample sd | Peak–peak over the record | Drift over the record |
|---|---:|---:|---:|
| Released | 3.10 nm | 26.9 nm (360 001 samples) | 0.88 nm |
| Energized (350 mA) | 3.11 nm | 29.3 nm (120 000 samples) | −0.89 nm |

The noise is white up to about 10 ms of averaging, then flattens. The sd of the mean of 200 samples (the averaging length used for every step measurement) is **0.34 nm released** and **0.74 nm energized**.

![Encoder noise versus averaging time](figures/encoder_noise.png)

A step advance is the difference of two such means, so its measurement uncertainty is √2 × that: **0.48 nm (released) and 1.04 nm (energized)**, below 1 % of a 200 nm step. Averaging longer than about 100 ms (released) or 20–50 ms (energized) does not help; drift or 1/f noise takes over. The energized noise floor is about twice the released one at long averaging times, even though the single-sample noise is identical.

This justifies the 200-sample average in the firmware and means that every scatter in the step data below is real motion, not encoder noise.

---

## 3. Step size against the piezo range

### Headline numbers (350 mA, 60 ms per full step, 200 moves each)

| Mode | Mean (full steps) | sd | Min | Max | Max / 300 nm | Max / 500 nm |
|---|---:|---:|---:|---:|---:|---:|
| QUAD (400 nm) | 399.1 nm | 8.9 nm | 382.3 nm | **418.5 nm** | **1.40** | 0.84 |
| DOUBLE (200 nm) | 199.6 nm | 4.6 nm | 174.6 nm | **212.2 nm** | 0.71 | 0.42 |

(DOUBLE: 191 full moves, 1 partial, 8 stalled. Mean, sd and min are over full moves; the max is over all moves.)

![Advance per move](figures/step_series.png)

![Histogram of the advance per move](figures/step_hist.png)

The rule for choosing the mode: the largest coarse step must be smaller than what the piezo can reach with margin, otherwise a gap opens between what the piezo scanned and where the tip is after the next coarse step. I used **worst step ≤ 0.8 × the low piezo estimate = 240 nm** (my own margin, not measured). DOUBLE passes with 218 nm (the worst over all conditions, at 75 mA; 214 nm in the recommended current region). QUAD fails, whichever end of the piezo range is correct.

![Worst step against the piezo range](figures/piezo_budget.png)

If the piezo turns out to reach only 300 nm, the 218 nm worst case leaves 82 nm. A third mode with one full step (100 nm) would give more margin but needs four park slots (the firmware has two). Not needed unless the piezo is shorter than expected.

### The step size is systematically modulated

The step-to-step variation is not scattered around the mean. It is a smooth wave: successive QUAD moves have a lag-1 autocorrelation of 0.92 (DOUBLE: 0.70). The periodogram shows one clear peak in both modes at **100 full steps**, which is a quarter of a motor revolution (400 full steps per revolution).

![Periodogram of the step size](figures/step_periodicity.png)

| Mode | Period | Amplitude | Lag-1 autocorrelation |
|---|---:|---:|---:|
| QUAD | 100 full steps | 11.1 nm | 0.92 |
| DOUBLE | 100 full steps | 5.0 nm | 0.70 |

The data cannot say whether this is a real variation in screw advance (e.g. from the thread or coupling) or an encoder non-linearity. Treating it as real is the conservative choice. Either way the step size follows a deterministic wave and **extremes are hit regularly**, so design with the measured maximum, not with a Gaussian tail.

---

## 4. Motor current, stalls and reliability

### Classification

A move is **full** if it advances at least 80 % of nominal, **stalled** if it advances less than 20 %, **partial** in between.

### Current sweep (DOUBLE, 60 ms per full step, 50 moves each)

| Current | Full / partial / stall | Mean | sd | Min | Max | Heat per move (host model) |
|---:|---:|---:|---:|---:|---:|---:|
| 50 mA | 0 / 0 / **50** | — | — | — | 1.7 nm | 15 mJ |
| 75 mA | 50 / 0 / 0 | 198.0 nm | 12.2 | 169.6 | 217.6 | 33 mJ |
| 100 mA | 50 / 0 / 0 | 198.8 nm | 10.1 | 184.0 | 214.6 | 59 mJ |
| 150 mA | 49 / **1** / 0 | 199.9 nm | 7.2 | 187.4 | 211.6 | 133 mJ |
| 200 mA | 47 / **1** / **2** | 200.6 nm | 3.9 | 192.4 | 208.1 | 236 mJ |
| 250 mA | 50 / 0 / 0 | 201.1 nm | 3.7 | 192.1 | 209.9 | 368 mJ |
| 300 mA | 50 / 0 / 0 | 201.9 nm | 3.3 | 195.5 | 208.4 | 530 mJ |
| 350 mA | 50 / 0 / 0 | 202.2 nm | 3.2 | 196.1 | 210.2 | 722 mJ |
| 450 mA | 50 / 0 / 0 | 202.4 nm | 3.3 | 196.2 | 209.2 | 1193 mJ |

![Current sweep](figures/current_sweep.png)

Three regimes show up:

- **≤ 50 mA:** the motor does not move the load at all.
- **75–200 mA:** it moves, but with a wider spread (sd 4–12 nm instead of 3 nm), and at 150 and 200 mA individual moves fail.
- **≥ 250 mA:** every one of the 250 moves in the sweep is full, with the same mean and the same narrow spread.

The step maximum is nearly independent of current (208–218 nm), so current does not change the crash margin. It changes how often moves fail, how wide the scatter is and how much heat goes into the head.

**Choice: 300 mA**, which is 1.5 × the highest current with any bad move (200 mA).

### The 350 mA stall

In the 200-move DOUBLE run at 350 mA, move 4 advanced only 125 nm and moves 5–12 advanced nothing (0 to 19 nm each). Move 13 then advanced a normal 199 nm. Over all DOUBLE moves at ≥ 250 mA, this one event is the only failure: 9 bad moves out of 700.

Two things follow:

1. The stall is **not a clean current threshold**. 350 mA is above the point where the sweep was clean, yet it stalled once. Whatever caused it (a tight spot in the screw, or the start of the run after the take-up) was not reproduced in the 50-move 350 mA run. 450 mA, the only higher current tested, did not stall in 50 moves, but 50 moves cannot exclude a stall rate of a few percent.
2. **A stall costs time, not safety.** After the 8 stalled moves, the next move was a normal 199 nm step. The motor does not store the lost steps and release them. The same happened after the stalls at 200 mA (next move 146 nm, still below nominal).

---

## 5. Move time

### Move-time sweep (DOUBLE, 350 mA, 50 moves each)

| ms per full step | Move duration | Full / partial / stall | Mean | sd | Min | Max |
|---:|---:|---:|---:|---:|---:|---:|
| 15 | 30 ms | 50 / 0 / 0 | 201.9 nm | 4.0 | 189.3 | 207.4 |
| 25 | 50 ms | 50 / 0 / 0 | 201.2 nm | 5.7 | 181.6 | 208.0 |
| 40 | 80 ms | 50 / 0 / 0 | 200.3 nm | 7.0 | 178.4 | 211.5 |
| 60 | 120 ms | 50 / 0 / 0 | 199.2 nm | 7.2 | 177.9 | 211.7 |
| 100 | 200 ms | 50 / 0 / 0 | 198.0 nm | 6.5 | 177.7 | 213.7 |
| 160 | 320 ms | 50 / 0 / 0 | 197.1 nm | 6.6 | 164.9 | 204.1 |

![Move-time sweep](figures/movetime_sweep.png)

The mean advance drifts down by 5 nm from 15 ms to 160 ms. Is that a real effect? The repeatability says no:

| Run (identical settings: DOUBLE, 350 mA, 60 ms) | Mean | sd | Max |
|---|---:|---:|---:|
| `cur_350` | 202.2 nm | 3.2 nm | 210.2 nm |
| `move_60` | 199.2 nm | 7.2 nm | 211.7 nm |
| `double_nominal` (200 moves) | 199.6 nm | 4.6 nm | 212.2 nm |

Three runs of the same condition differ by 3 nm in the mean and by a factor 2 in the sd, as large as any trend in the sweep. The 50-move runs contain only about one period of the slow modulation from section 3, which makes their sd and mean depend on where in the period the run happens to lie. **Conclusion: within what these data can resolve, the move time does not change the step size.** No move time stalled, even 15 ms (30 ms per move) at 350 mA.

What does change is the heat per move, which grows roughly linearly with the move time (section 8). That is the only reason to prefer a short move time. Faster moves also need more torque for the acceleration, and the 40 ms / 300 mA combination has less margin than either test.

---

## 6. What one move looks like

For every sweep condition one complete move was recorded at 2 kHz, from 200 ms before the coils are energized to about 1 s after they are released. Each trace is plotted relative to its rest position, with a 20 ms moving average (about 0.5 nm noise).

![Raw move profiles](figures/trace_profiles.png)

All moves are a smooth S-curve of the commanded duration. **No ringing is visible**, neither after the move nor after release. Switching the coils on pulls the rotor forward by a few nm to about 20 nm before the move begins (visible as the small step before t = 0 on the right).

Derived from the traces (nm, forward positive):

| Trace | Energize snap | Overshoot beyond final | Release jump | Creep after release | Time to stay within ±5 nm after move end |
|---|---:|---:|---:|---:|---:|
| move 15 ms | 6.8 | 5.1 | −2.9 | 1.9 | 96 ms |
| move 25 ms | −0.9 | 4.0 | −3.7 | 2.2 | 0 ms |
| move 40 ms | −2.0 | 2.8 | −1.8 | 1.4 | 0 ms |
| move 60 ms | 0.4 | 2.6 | −1.1 | 0.9 | 0 ms |
| move 100 ms | −0.2 | 2.4 | −0.8 | −0.1 | 0 ms |
| move 160 ms | 2.1 | 0.9 | 0.2 | −0.1 | 0 ms |
| 100 mA | 20.8 | 1.0 | 1.0 | −1.1 | 0 ms |
| 200 mA | 18.8 | 1.4 | −1.3 | −0.5 | 0 ms |
| 250 mA | 14.5 | 3.8 | −3.3 | 0.1 | 0 ms |
| 300 mA | 19.1 | 5.7 | −2.9 | 0.3 | 41 ms |
| 350 mA | 4.0 | 6.0 | −5.3 | 0.8 | 31 ms |
| 450 mA | 6.5 | 6.9 | −0.6 | 1.8 | 104 ms |

![Trace metrics](figures/trace_metrics.png)

Reading this table honestly:

- **Everything is small.** Overshoot ≤ 6.9 nm, release jump ≤ 5.3 nm, creep ≤ 2.2 nm, and the position is within 5 nm of its final value within about 100 ms in every trace.
- **Each condition has one trace, so the trends are weak.** The 350 mA / 60 ms move appears twice (`cur_350`, `move_60`) with overshoot 6.0 and 2.6 nm, and the three `double_nominal` traces give 1.0–3.1 nm. A metric that varies by 3 nm for identical settings cannot show an effect of the same size. The overshoot trend with move time (5.1 nm at 15 ms to 0.9 nm at 160 ms) and with current (1 nm at 100 mA to 7 nm at 450 mA) are consistent with physical expectation (faster and stronger moves ring more), but are only suggestive.
- **The settle time is small but not reliable to better than "about 100 ms".** The 0 ms entries mean the signal never left the ±5 nm band after the move ended.

### Why the host's `settle_ms` must not be used

`summary.csv` reports settle times of 970–1270 ms and a residual of about 50 µsteps for every condition. Both are noise artefacts: the host uses a ±2-count (±4.9 nm) band on the raw signal, which is only 1.6 σ of the single-sample noise (1.27 counts), and it takes the peak–peak of about 1000 samples (6 σ = 19 nm = 50 µsteps). The numbers above use a 20 ms average and a ±5 nm band.

### Switching the coils on and off (transition audit)

![Coil on/off jump](figures/transitions.png)

| Mode | On-jump mean | On-jump max | Off-jump mean | Off-jump max |
|---|---:|---:|---:|---:|
| QUAD | 5.5 nm | 9.5 nm | 1.9 nm | 13.4 nm |
| DOUBLE | 12.7 nm | 23.3 nm | 0.1 nm | 1.1 nm |

Energizing the coils pulls the rotor forward into the nearest detent, by 13 nm on average in DOUBLE and up to 23 nm. De-energizing causes almost no movement in DOUBLE. This jump is already part of the step statistics in sections 3–5, which are measured from one released state to the next.

The "ring" columns of `transitions.csv` (12–20 nm) are equal to the peak–peak of the encoder noise over the observation window (about 19 nm). No ringing was resolved.

---

## 7. Backlash

| Mode | Out | Back | Net after out and back | Lost on reversal |
|---|---:|---:|---:|---:|
| QUAD, 20 units | 20 303 µsteps | −16 289 µsteps | 1568 nm | 4.1 units |
| DOUBLE, 20 units | 10 181 µsteps | −6 198 µsteps | 1556 nm | 7.9 units |

Both modes lose the same **length** (1.56 µm), not the same number of units, so it behaves like a fixed mechanical dead zone. One oddity: the loss is measured by the encoder itself, so the encoder angle also fails to return, which slack behind the encoder alone would not cause (the host script assumes the encoder cannot see the coupler). The origin is unclear from these data; the dead zone itself is clearly measured.

Consequences for the approach:

- Approach in **one direction only**.
- If the tip has been retracted by reversing, the screw must be driven **2.4 µm (12 DOUBLE units) forward** before the first step can be trusted to have the nominal length. The host's 10-unit take-up (2.0 µm) was long enough: the first step after it differed from the rest of its run by −1.5 ± 2.9 nm (s.e.m., 14 runs; the worst single run was −29 nm).
- A short reversal (below about 1.6 µm) may therefore not retract the tip at all.

---

## 8. Heat and the cost of an approach

The motor dissipates heat inside the scan head. The energy per move was estimated in two ways: the host's formula (2 I²R over the nominal pre-wait, move and hold time, plus one third of the nominal ramp time), and the same formula using the energized time **measured from the events in the raw traces**.

| Move time (350 mA) | Heat per move, host model | Heat per move, trace timing | Energized time (trace) |
|---:|---:|---:|---:|
| 15 ms | 347 mJ | 495 mJ | 209 ms |
| 25 ms | 430 mJ | 579 mJ | 229 ms |
| 40 ms | 555 mJ | 704 mJ | 259 ms |
| 60 ms | 722 mJ | 869 mJ | 298 ms |
| 100 ms | 1055 mJ | 1203 mJ | 379 ms |
| 160 ms | 1555 mJ | 1702 mJ | 498 ms |

The trace-timed values are 20–40 % higher. The reason is that the current ramps are far longer than the nominal 20 ms. Every current step of the ramp costs a UART write to the driver, so the ramp up takes about 60–80 ms at 350 mA and longer at higher currents (the energize time in the traces grows from 38 ms at 50 mA to 103 ms at 450 mA).

The heat grows with the square of the current (current sweep table above) and linearly with the move time. About 200 ms per move is fixed overhead (ramps, pre-wait, hold) that does not depend on the move time.

**Cost of an approach at the recommended settings** (not measured at exactly these settings, estimated from the 350 mA / 40 ms trace-timed value, 0.70 J, scaled by (300/350)²):

- about **0.5 J per move**,
- mean step 200 nm over 691 full moves at ≥ 250 mA → about **5000 moves per mm** of screw travel,
- about **2.6 kJ per mm**,
- at one move per second about 83 minutes per mm (the piezo scan after each move will probably dominate the cycle time, not the motor).

### Where the heat goes

The motor is thermally connected to a mount of about **250 g aluminium**. The mount is well insulated from everything else: it touches the rest of the instrument only through air and a small contact area of neoprene.

With a specific heat of about 0.9 J/(g·K), the mount has a heat capacity of about **225 J/K**. If all the heat of a move went into the mount and none left it (an upper bound; the motor body, which is not counted here, takes part of the heat and some leaves through the neoprene and the air), the temperature would rise by:

| Heat input | Temperature rise of the mount |
|---|---:|
| one move (about 0.5 J) | about 2 mK |
| 1000 moves (200 µm of travel, about 0.5 kJ) | about 2 K |
| one millimetre of travel (about 2.6 kJ) | about 12 K |

Two consequences follow from the good insulation:

- **The heat stays.** Good insulation also means slow cooling, so the temperature rise stays in the mount for a long time (the time constant is not measured). A long approach therefore leaves the mount warm and still cooling when tunnelling starts, which appears as slow thermal drift of the tip–sample distance.
- **Heat per move matters more than the speed of the approach.** The 300 mA choice (about 2.3 times less heat per move than 450 mA) is directly a thermal choice, and so is a short pre-approach by hand or in bulk moves where possible, rather than 5000 coarse steps.

The thermal drift after an approach was **not** measured here, and neither were the temperature of the mount or its cooling time constant. A thermometer on the mount during a long approach (and during the cooling afterwards) is the most useful next measurement: it would give the real heat split between motor and mount, and the waiting time needed before the first image.

---

## 9. Recommended parameters

### Settings

| Parameter | Value | Serial command | Basis |
|---|---|---|---|
| Mode | DOUBLE | `U 512` | worst step 218 nm ≤ 240 nm (0.8 × 300 nm) |
| Units per move | 1 | `N 1` | |
| Current | 300 mA | `c 300` | 1.5 × the highest current with a bad move (200 mA) |
| Move time | 40 ms per full step | `t 40` | lowest heat among move times with no bad move and overshoot ≤ 3 nm |
| Pre-wait / hold / settle / ramp | 20 / 20 / 20 / 20 ms | `W 20`, `h 20`, `d 20`, `n 20` | unchanged, validated |
| Soft ramps | on | `m 1` | unchanged |
| Take-up after reversal | 12 units (2.4 µm) | | 1.5 × 1.56 µm |
| Fallback current | 450 mA | `c 450` | the only other current tested clean |

Store with `S` afterwards.

### What the approach logic must respect

- **Z ramp after each coarse step: at least 220 nm** (the worst step) **and at most the low piezo estimate, 300 nm**. 250 nm is a reasonable first value.
- **Do not count steps to estimate distance.** Stalls of up to 9 moves occurred; the step counter then overshoots. Decide only from the tunnelling current.
- **Abort and warn** after about 30 consecutive moves with no sign of the sample (3 × the longest stall; a judgement, not measured).
- **Wait about 100 ms** after the move before ramping the piezo (the position is then within 5 nm of its final value in all traces).
- **Never reverse during the approach.**

### Validation run (needed before the first real approach)

Store the settings, then run `X 200` in a serial terminal (about 2 minutes). Accept if:

- there is no stalled or partial move, or at most one isolated event,
- `MAX` is below about 230 nm,
- the mean is about 200 nm.

If it fails: first `c 450`, then `t 60`. Then rerun `movement_host.py` with the new settings as the nominal condition to get a clean record.

---

## 10. Figure gallery

### Encoder and step size

![Encoder noise](figures/encoder_noise.png)

![Advance per move](figures/step_series.png)

![Histogram of the advance per move](figures/step_hist.png)

![Worst step against the piezo range](figures/piezo_budget.png)

![Periodogram of the step size](figures/step_periodicity.png)

### Sweeps

![Current sweep](figures/current_sweep.png)

![Move-time sweep](figures/movetime_sweep.png)

### Single moves

![Raw move profiles](figures/trace_profiles.png)

![Trace metrics](figures/trace_metrics.png)

![Coil on/off jump](figures/transitions.png)

---

## Appendix — caveats

1. **The recommended combination was not measured.** The sweeps varied one parameter at a time around 350 mA / 60 ms. The validation run of section 9 is required.
2. **Short runs.** Sweep points have 50 moves, so a stall rate of up to about 6 % cannot be excluded for any single current. The only stall at ≥ 250 mA occurred in the 200-move run.
3. **Run-to-run repeatability is about 3 nm in the mean, a factor 2 in the sd, and about 3 nm in the trace overshoot.** Smaller differences in the sweeps are not significant.
4. **The encoder is on the motor shaft.** All advances are motor angle × 0.2 mm / (5 × 360°). Slack behind the encoder would not show up, except through the reversal test (see the oddity noted in section 7).
5. **Encoder gain (AGC) varied between status prints:** 241 (flagged "railed – air gap is wrong" by the firmware) in the first print and 62 and 118 in later ones (valid window 30–225). The magnet gap should be checked and fixed; a non-ideal gap can add angle errors that would also look like a slow modulation of the step size.
6. **The piezo range is an estimate (300–500 nm).** The 0.8 margin factor, the 1.5 factors on current and take-up, the 3 nm overshoot limit and the 30-move abort limit are my own choices, stated so that they can be changed (`analysis.py --help`).
7. **Heat figures are electrical estimates.** No temperature was measured. The temperature rise in section 8 assumes that all heat enters the 250 g aluminium mount and none leaves it, and it ignores the motor's own heat capacity, so it is only an upper bound. The mass of 250 g and the specific heat of 0.9 J/(g·K) are nominal values. The drift this causes in the scan head is unknown.
8. **`PIEZO_RANGE_NM` in the sketch is 700.** It only affects the "worst case uses X %" printout; set it to 300 for a meaningful value.
9. **Not characterised:** bulk moves with many units per move (as used in the host's rewind), the first energize after a power loss (the firmware warns that it can move the rotor by up to half a lattice period), and the trims in DOUBLE mode (all left at 0).
