# Commands and parameters

A short reference for the commands you type and the parameters you can change on the STM controller.

## Where to type commands

- **Control window:** the *Command line* box at the bottom (`python -m stm`, see `Software/`). Type a command and press Enter. Replies appear in the log below it.
- **Arduino serial monitor:** 115200 baud, line ending *Newline*. The same commands work there.
- Every command is answered with `# ok <command>` (accepted) or `! <reason>` (refused, with the reason). Long actions (approach, scan, unload, stepcal) answer at once and report progress as events.
- Settings are **not stored** in the firmware. A reset restores the defaults in `Firmware/stm_controller/params.h`. The control window re-sends the values you typed into its own fields after every connect (never `dir_invert`).
- The control window's command line also takes `help` (its own commands and examples).

## Conventions you need to know

- **Z is the raw DAC value: positive Z = tip away from the surface, negative Z = toward the surface.** Fully retracted is `+10 V`.
- Voltages are board-1 DAC voltages: X, Y, Z within ±10 V, bias within ±2.5 V.
- **Summer limit:** `|Z| + |X| <= 13 V` and `|Z| + |Y| <= 13 V` (the ±15 V summers saturate). A command that would break it is refused. Example: Z = 10 V together with X = 5 V is refused.
- **Units:** the wire protocol and `param` use **pA**; the control window shows and takes **nA** for the current and the setpoint. The trip level is `trip_factor x setpoint`.
- Current is positive for positive bias. The loop and the detection use `|I|`; `isign` only flips the displayed sign.
- The Z constant (nm/V) and its uncertainty are the model's working values (`stm/protocol.py`) until a step test refines them. They set the **approach coverage planner** (how many coarse units one ramp may cover) besides the axes, titles and the Gwyddion export; the firmware itself never uses them.
- The loop gain grows with the current in the linear loop (`dI/dZ = |I| x s`, s = 2 kappa kz): `kp` and `ki` that are right at 100 pA are far too aggressive at 3 nA. The control window shows the model's verdict (bandwidth, gain and phase margin) for the typed settings; the logarithmic loop does not have this problem.

## Setting voltages by hand (Z, X, Y, bias)

`dc <X|Y|Z|B> <volts>` moves one channel to a voltage, slowly (`slew_Vps`, 10 V/s by default). It only works when the state is **IDLE** and the feedback loop is **open**.

```
fb 0              # if the loop is closed (state TUNNELING): open it, Z stays where it is
dc Z -3           # move Z to -3 V  (toward the surface)
dc Z 10           # move Z to +10 V (fully retracted)
dc X 1.5          # move X to +1.5 V
dc Y -1.5
bias 0.2          # bias 0.2 V (this one works in any powered state)
zero              # all channels (including bias) back to 0 V
retract           # emergency: stop everything, open the loop, pull Z to full retract
```

Notes:
- `dc` is refused while the stepper is moving, during an approach/scan/unload, and while a fault is active (send `retract`, then `clear`).
- After `bias` the bias path needs about 3 s to settle (0.88 Hz low pass). `approach`, `fb 1` and `scan` are refused until it has.
- To go back from a manual Z position to tunneling: `approach` (it first extends Z from where it is, see below), or if you are already near tunneling `fb 1`.
- Z is retracted automatically before every coarse `step`.

## Common commands

| Command | What it does |
|---|---|
| `p 1` / `p 0` | Power the analog boards on / ramp to 0 V and off |
| `?` | Print the status line (state, voltages, all parameters) |
| `h` | Help |
| `zeroi` | Measure the TIA/ADC offset (state IDLE, tip retracted, about 0.6 s). Needed once per session before `approach` |
| `bias <V>` | Set the bias, within ±2.5 V |
| `dc <X\|Y\|Z\|B> <V>` | Manual voltage, see above |
| `zero` | All channels to 0 V, cancels running sequences |
| `retract` (or `abort`) | **Always accepted.** Stops everything, opens the loop, retracts Z. The stepper is not moved |
| `clear` | Clear a latched fault (after the tip has retracted) |
| `step <n>` | Move the stepper by n units (Z is retracted first), `step_chunk` units per energize. **Positive = forward (toward the sample), negative = backwards (away, the home counter counts down, it can go below 0)**. 200 units = one motor revolution = 40 µm of tip travel in DOUBLE mode. The GUI toggle "Step backwards" simply puts the minus in front of n |
| `unload [n]` | Retract Z, then step back to home: n units plus `backlash_units`. Without n it uses the firmware's own counter |
| `home` | Declare the current stepper position as home (counter = 0) |
| `approach` | Automatic approach (needs `zeroi`, a non-zero bias, settled bias). **It looks first:** Z is extended from its current value all the way down, and only if nothing is found does it retract and take the first coarse step. If the current is already above the detection threshold it retracts and ramps again without stepping. This also regains a lost loop |
| `fb 1` / `fb 0` | Close / open the Z feedback loop. `fb 1` is accepted whenever the current is between `detect_frac x setpoint` and the trip level, so it can be done by hand while the gap drifts |
| `decay [span_V] [speed_V/s]` | Tunneling check: slowly retract Z with the loop open, stream the current, return. Only while tunneling. Without arguments it uses the parameters |
| `iv [min_V] [max_V] [time_s]` | I-V sweep at frozen Z: the loop opens, the bias goes to min, waits 1 s (bias low pass 0.88 Hz), ramps min -> max -> min with every sample streamed, returns to the old bias and closes the loop again. A curved I(V) means tunneling, a straight line an ohmic contact. Only while tunneling. Aborts and retracts on saturation or above the trip level (scaled with the bias). Without arguments it uses the parameters |
| `stream <s>` | Every ADC sample (about 1.7 kS/s) goes out as a T line for s seconds (0.5 to 30), in any powered state. For the noise spectrum. Not during a decay or I-V sweep |
| `stepcal [n]` | Step size and backlash test (at most n reverse units, then forward until the surface is back, then a normal approach), see below |
| `speedtest <v> [dz]` | One trial of the approach speed test (from TUNNELING): retract by dz (default 0.3 V), ramp back at v V/s with the approach detection, close the loop, report the overshoot (`det_peak`). The control window runs the series |
| `scan` / `scan stop` | Start / stop the raster scan. `scan_mode` 0 and 1 need the loop closed, 2 (Z held) also works without tunneling. Every line is recorded forward and backward |
| `param` | List all parameters with their current values |
| `param <name> <value>` | Change one parameter. The firmware answers with an `E param name=... value=...` event |
| `param <name>` | Read one parameter: `# param <name>=<value>` |
| `dirinfo` | Print which DIR level and MSCNT direction "forward" currently means |
| `jog <microsteps>` | Diagnostic raw stepper move, sign = direction. Piezo must be retracted, tip far away |

Control window buttons map to these: Power on = `p 1`, Set bias = `bias`, Zero current = `zeroi`, Loop on/off = `fb 1/0`, Step forward / Step back = `step n` / `step -n`, Approach = `approach`, UNLOAD = `unload <n>`, Decay test = `decay`, I-V sweep = `iv`, Noise spectrum = `stream <s>`, Start/Stop scan = `scan`, RETRACT (or the Esc key) = `retract`. Buttons that depend on typed fields first send those fields, in order, from one thread (so a value you just typed is really used).

Plot windows are chosen with the **mode selector** toggle buttons (Approach, General, Scan, Noise spectrum, Decay test, I-V sweep, Setpoint steps, Step size test, Speed test, Loop tuning). The toggles are cumulative: any combination can be on (for example General and Scan, or General and Z calibration); the windows shown are the union of the enabled modes' windows, and a plot is closed when no enabled mode needs it. The action buttons switch their own mode on, and a mode switches off again when you close its windows. Command line: `mode <name> [<name> ...]` (exactly these), `mode off`; start option `--mode general,scan`.

**Keys in the plot windows.** Click into a plot window first. Its toolbar has a **Keys** button: hover over it, or click it, to see the keys of that window.

| Key | Windows | What it does |
|---|---|---|
| `f` | all | freeze / unfreeze: the plot stops updating (data keep coming in); the title shows FROZEN |
| `a` | all | autoscale on / off: off keeps the axes where they are, e.g. after zooming with the toolbar |
| `w` | current, piezo, approach | time window 2, 5, 10, 30, 60, 120 s (the "window (s)" field sets all plots) |
| `z` | current, piezo | zero the offset: subtract the present mean (display only; press again for a new zero) |
| `l` | scan images | plane levelling on / off (sample tilt), display only |
| `m` | scan images | line levelling on / off (drift between lines), display only |
| `b` | scan images | backward pass instead of the forward pass |

The matplotlib toolbar (zoom, pan, home, save) works as usual. Saved files are always raw; an Export notes the levelling that was shown.

## Changing parameters

```
param setpoint_pA 4000         # current setpoint 4 nA (the control window takes nA)
param kp 5e-7                  # loop gains; lower them when the setpoint is raised
param trip_factor 10           # tip protection at 10 x setpoint (0 = off)
param approach_speed_Vps 0.5   # slower, softer approach ramp
param loop_log 1               # logarithmic loop: the gain does not depend on the current
param dac_sd_div 8             # sigma-delta modulation of X, Y, Z to 1/8 of a DAC step (check the noise spectrum first)
param kp_log                   # read one value: the firmware answers  # param kp_log=0.0025
param scan_mode 1              # slow loop / constant height for atomic contrast in the current
param dir_invert 1             # DIR level of forward: 1 = forward moves the tip toward the sample on this hardware
param step_chunk 5             # manual steps and unload: 5 units per energize (less heat per unit)
param scan_size_V 0.5          # scan width 0.5 V
```

A value outside its range is refused with the allowed range. `step_mode`, `current_mA` and `dir_invert` cannot be changed while the stepper is busy.

Most things you change often have a field in the control window. Anything else goes through `param`.

## Calibration and tests (control window, section "Calibration and tests")

All of them are fast on purpose: thermal drift can reach 0.05 V/s, so nothing here freezes Z for long. Every result is saved with the full settings dump, and nothing is applied silently. The decay, setpoint-step and step size tests are recorded by themselves and combined in the **Piezo constant** window (button in the Constants frame): inverse-variance weighting of their relative errors, the decay-based values converted with an assumed barrier (2.2 eV, known to a factor of 2, about +-35 %, added once), the step tests with a 5 % systematic for the length of a unit. The window lists every test with its weight, warns when a test type has no good result in the last 24 h, when the types disagree by more than 3 sigma, or when kz rests only on the assumed barrier, and its **Apply** button is the only way the combined kz (error floor 5 %) and s get into the model. The speed test and the loop tuning test keep their own **Use result** buttons.

- **Constants:** the Z constant with its uncertainty (+- %) and the lateral constant. The line below shows the decay constant s the model uses (and where it comes from) and the apparent barrier it implies.
- **Setpoint-step test:** with the loop closed the setpoint alternates between `sp` and `sp/10` for a few cycles; the Z shift per decade of current gives the decay constant (decades/V) with linear drift cancelled. It is recorded for the piezo constant. The setpoint and the trip factor are restored afterwards, also on an error.
- **Step size and backlash test** (`stepcal`): start in tunneling. The surface is found with a probe ramp at the approach speed (stop at the detection threshold, retract at once) before and after every coarse unit: reverse units until the surface leaves the Z range (a plateau first: the backlash), then forward units until it is back (the forward backlash), then a normal approach closes the loop. The fit gives the step in volts, kz = step / volts per step with its statistical error, and both backlashes. It is recorded for the piezo constant; after Apply the approach coverage planner allows as many units per ramp as the measured constant supports. Only the DOUBLE unit (200 nm) is used: single full steps were not evenly spaced in testing, and QUAD (worst step 418 nm) would give at most one point per Z range. Stop rules: reverse until a probe finds nothing (out of range) or the maximum; forward until the surface is back within 1 V of its start, or as soon as one more unit (1.3 x the step measured on the way back, plus 0.5 V) could reach the retracted tip; then the approach.
- **Approach speed test** (`speedtest`): start in tunneling. Starts at the approach speed, x1.4 per step, two trials each. The overshoot `ln(peak |I| / threshold)` grows linearly with the speed; the slope divided by s is the detection latency. Stops at half the trip margin `ln(trip_factor / detect_frac)` or at any saturation. **Use result** sets the approach speed to the recommended value and the measured latency in the model. A higher `trip_factor`, a lower `detect_frac`, fewer `detect_n` samples or a `detect_backoff_V` allow faster ramps; a higher bias raises the contact current and so the margin to a real touch.
- **Loop tuning test:** start in tunneling. In the logarithmic loop, x0.25 ... x4 of the present `kp_log`, `ki_log`, each with a setpoint step up and down (x1.5); stops when the step overshoots by more than 30 %, a spectral line grows, or the trip fires. Recommends the gain with the lowest noise at no more than half the gain that rang. **Use result** sets the gains, turns the log loop on and corrects the model's loop gain by the ratio of predicted to measured onset.
- **I-V sweep:** the junction sees the bias through the low pass of the bias path (about 0.88 Hz) and the gap drifts while the loop is open. The GUI sends the Z drift of the last 30 s (loop closed) with the command, and the firmware moves Z at that rate during the sweep (checkbox "Z follows the drift"); each pass through the old bias compares the current with the start and stops the sweep beyond `iv_ref_factor`. The analysis fits the filter time constant (the one that makes the up and down legs agree) and divides out what is left of the drift (measured drift minus the feed-forward, times the decay constant). Use several short cycles (`iv_cycles`). The plot shows the ratio of the conductance at the ends to the conductance at 0 V: about 1 = ohmic (metal contact), clearly above 1.5 = tunneling.
- **Noise spectrum:** with the loop closed it shows where the Z noise comes from (50 Hz lines = mains pickup, other sharp lines = mechanical or electrical resonances); with the tip retracted it shows the electronics floor of the current.
- **Export button** (every plot window, or `export <plot>` on the command line): `<data>/<date>/<kind>_NNNN/` with the data behind the graph as CSV, the analysis as `result.json`, the full settings dump of that moment as `settings.json` (every parameter, freshly read from the firmware, the model constants, the last test results, the session maximum current, the software version), and `plot.png`. Scans and approaches are saved without any click: every scan folder holds `settings.json`, the forward and backward images, Gwyddion files with meta data, and the low-pass and forward/backward figures.
- **Decay test:** retract and return with the loop open; the two-leg fit gives the decay constant and the drift together and warns when the drift is as fast as the ramp. At about 200 decades/V one decade is only 5 mV of Z: keep the span small (0.02 V) and the speed low (0.05 V/s) so each decade gets enough of the 1.7 kS/s. Verdicts: `exponential` (R2 >= 0.95 over at least one decade), `short range` (a good fit over less than a decade: the slope is less certain), `noisy` (R2 0.85 to 0.95), `not exponential`. Exponential and short-range results are recorded for the piezo constant.

## Z polarity and loop gain

- `z_invert` (default 1) is the polarity of the Z drive at the DAC. This hardware needs 1: raw Z positive = electrodes positive = tip away (the electrode lines are inverting summers of the DAC channels, so with the DAC Z positive the electrodes would read negative, and the DAC output is inverted once more). `dc Z 10` then gives about +10 V on all four electrodes. With 0 the approach, retract and feedback act the wrong way round (the approach ends with `overrange`). `z0_V` and `z_eps` are in DAC space and keep their sign. Changing it needs Z within 0.5 V of 0 and the loop open.
- The Z constant: the working value is 50 nm/V, between the HOPG step edges (43 nm/V) and the step test (56 nm/V). With a decay of 250 decades/V this is an apparent barrier of about 1.3 eV.
- The loop gain per sample is `kp x |I| x s` (linear loop) with `s = -d ln|I| / dZ` (about 460 per V at 200 decades/V) and has to stay well below 1. With kp 1.59e-6 (the gain-table value for 100 pA) at 3 nA it is about 2.2: unstable, which the averaged telemetry and pixels hide. Use the logarithmic loop for imaging, or scale kp, ki down in proportion to the setpoint. The control window shows the model's verdict for the typed settings.
- **Logarithmic loop** (`param loop_log 1`): the controller works on `ln(|I| / setpoint)` with `kp_log` (V per ln unit) and `ki_log` (V per ln unit and second). The loop gain per sample is then `kp_log x s` and `ki_log x s / 1689`: **it does not depend on the current**, so one setting works from 10 pA to 10 nA, and the setpoint can be changed without retuning. Start from the **Auto loop gain** button, then run the **loop tuning test**. The ratio |I| / setpoint is limited to 1/20 and the error to +3, so a lost current cannot cause a huge drive. Switching while the loop runs does not step Z. The telemetry error column and the settle checks stay linear (`|I| - setpoint`).
- **DAC sigma-delta modulation** (`dac_sd_div` 1, 2, 4, 8 or 16; first-order sigma-delta, i.e. error-feedback noise shaping, on X, Y and Z; the bias is never modulated): one Z DAC step is 305 uV, about 15 pm at 50 nm/V and 15 % of the current at s = 460/V, comparable to the HOPG corrugation. The target is resolved to 1/div of a step and the 20 kHz DAC carries the remainder from update to update; the piezo and the ADC average it. About 12 DAC updates fall into one ADC sample, so more than 8 to 16 gains nothing. 1 = off. Compare the noise spectrum with it on and off (tip retracted, then tunneling) before relying on it.
- **Scan geometry:** `scan_angle_deg` rotates the scan frame about its centre, `scan_swap_xy 1` makes Y the fast axis. Images are stored in scan coordinates (fast axis right, slow axis up); the corner checks use the rotated frame, the tilt feed-forward stays in X and Y.

## Scanning for atomic resolution

- `scan_mode 0` (constant current): Z follows the surface; the loop bandwidth decides which features Z shows and which end up in the current (error) channel. The scan section shows the resolution of the settings: pixel step in mV and DAC steps, samples per pixel, and from what feature size on the loop follows.
- `scan_mode 1` (slow loop / constant height): the loop gains are multiplied by `scan_loop_scale` (0 = frozen) during the scan, so drift and tilt are still followed but atoms show in the current. Feed the tilt forward first (**Tilt from last scan** after a constant-current image), otherwise a tilted sample drives the current into the trip.
- `scan_mode 2` (Z held, no loop): also from IDLE, e.g. fully retracted: anything in the current image is an artefact of the X/Y drive or pickup, not the surface.
- `scan_raster` (the raster dropdown) sets the line pattern. 0 (default): every line forward and backward at the same Y, then a short move to the next line. Real topography is the same in both passes and from line to line; the line window shows R2 forward/backward, R2 against the previous line and the shift between the passes. 1: the same line again and again (repeatability over time). 2: serpentine, each line once with alternating direction, all in one image, half the time. 3: fast flyback, forward recorded, then back to the line start in `line_time_s / scan_flyback_factor` (not recorded) together with the move to the next line. The unrecorded moves (to the first corner, to the next line, the flyback) follow a raised cosine, so X and Y start and stop without a velocity jump.

## All parameters

Defaults come from `Firmware/stm_controller/params.h` and `Software/stm/protocol.py` (a test keeps the two in sync).

### Feedback and tip protection

| Parameter | Default | Range | Unit | Meaning |
|---|---|---|---|---|
| `setpoint_pA` | 100 | 1 to 50000 | pA | current setpoint |
| `kp` | 2e-06 | 0 to 1 | V/pA | proportional gain |
| `ki` | 0.002 | 0 to 10 | V/pA/s | integral gain |
| `loop_log` | 0 | 0 to 1 |  | feedback type. 0 = linear (default): PI on \|I\| - setpoint in pA with kp, ki; the loop gain per sample grows with the current (kp x \|I\| x s). 1 = logarithmic: PI on ln(\|I\| / setpoint) with kp_log, ki_log; the loop gain per sample is kp_log x s at every current, so one setting works from 10 pA to 10 nA. The ratio is limited to 1/20 and the error to +3, so the drive stays bounded. Can be switched while the loop runs (Z does not step) |
| `kp_log` | 0.0025 | 0 to 1 | V/ln | proportional gain of the logarithmic loop (loop_log 1): P = kp_log x s per sample, with s = -d ln\|I\| / dZ in 1/V |
| `ki_log` | 1 | 0 to 100 | V/ln/s | integral gain of the logarithmic loop: I = ki_log x s / ADC rate per sample |
| `isign` | 1 | -1 to 1 |  | flips the reported current sign (loop uses \|I\|) |
| `trip_factor` | 10 | 0 to 1000 | x setpoint | \|I\| above trip_factor x setpoint with the loop closed retracts the tip (0 = off) |
| `fb_tol` | 0.3 | 0.05 to 1 |  | settle band: \|I\| within setpoint +- tol*setpoint. The approach and the speed test count as settled when a low pass (settle_tau_ms) of ln(\|I\| / setpoint) stays within ln(1 + tol) for settle_req_ms |
| `settle_tau_ms` | 20 | 1 to 500 | ms | time constant of the low pass of ln(\|I\| / setpoint) the settle check uses (single raw samples are too noisy: one sample outside the band would reset the count) |
| `settle_req_ms` | 200 | 20 to 2000 | ms | settle check: the low-passed error must stay inside the fb_tol band this long |
| `settle_timeout_ms` | 10000 | 1000 to 60000 | ms | settle check gives up after this long: an approach still goes to tunneling when the loop is closed and the 0.5 s mean of the error is inside the band (event settled_mean), else it retracts (nosettle); also the speed test's settle time |
| `z_pin_ms` | 500 | 10 to 60000 | ms | Z pinned at a limit this long = lost tunneling |

### Approach

| Parameter | Default | Range | Unit | Meaning |
|---|---|---|---|---|
| `approach_span_V` | 20 | 0.1 to 20 | V | Z ramp span per coarse step (20 V = the full +-10 V range, clamped to +-Zmax) |
| `approach_speed_Vps` | 1 | 0.01 to 20 | V/s | Z ramp speed during approach |
| `approach_wait_ms` | 100 | 0 to 5000 | ms | wait after a coarse step before ramping |
| `detect_frac` | 0.5 | 0.05 to 5 |  | detection threshold as a fraction of the setpoint |
| `detect_n` | 3 | 1 to 5 | samples | detection needs this many ADC samples in a row above the threshold (each costs 0.59 ms of latency: the overshoot grows with it; fewer = more false detections from noise) |
| `detect_backoff_V` | 0 | 0 to 0.5 | V | at a detection (approach, speed test) Z first steps back by this much before the loop closes: about speed x detection latency cancels the overshoot. 0 = off (default) |
| `approach_center` | 0 | 0 to 1 |  | 1 = the approach ramps only cover approach_mid_V +- approach_span_V / 2 (retract to the top of that window, not to the full range). 0 (default) = retract fully, ramp approach_span_V down from the top |
| `approach_mid_V` | 0 | -10 to 10 | V | centre of the approach window with approach_center 1 (Z where tunneling should start, e.g. 0 V leaves room for drift both ways) |
| `max_steps` | 2000 | 1 to 100000 |  | abort the approach after this many coarse steps |

### Scan

| Parameter | Default | Range | Unit | Meaning |
|---|---|---|---|---|
| `scan_size_V` | 1 | 0.001 to 20 | V | scan width (X and Y, square), board-1 volts; up to the full +-10 V when Z leaves the headroom |
| `scan_nx` | 256 | 4 to 1024 |  | pixels per line |
| `scan_ny` | 256 | 4 to 1024 |  | number of lines |
| `line_time_s` | 0.5 | 0.01 to 60 | s | duration of one recorded sweep (a backward pass takes the same; see scan_raster) |
| `scan_x0_V` | 0 | -10 to 10 | V | scan centre X |
| `scan_y0_V` | 0 | -10 to 10 | V | scan centre Y |
| `scan_mode` | 0 | 0 to 2 |  | 0 = constant current (loop closed, default); 1 = slow loop / constant height: the loop gains are multiplied by scan_loop_scale while the scan runs (0 = Z frozen), so atoms show in the current while drift and tilt are still followed; 2 = Z held, no loop: also without tunneling (e.g. retracted, to see artefacts of the X/Y drive). Modes 1 and 2 keep the trip protection |
| `scan_loop_scale` | 0.05 | 0 to 1 |  | scan_mode 1: factor on kp, ki (or kp_log, ki_log) during the scan |
| `scan_tilt_x` | 0 | -1 to 1 | V/V | tilt feed-forward: Z += scan_tilt_x x (X - scan centre) during a scan (plane fit of a previous image) |
| `scan_tilt_y` | 0 | -1 to 1 | V/V | tilt feed-forward: Z += scan_tilt_y x (Y - scan centre) |
| `scan_raster` | 0 | 0 to 3 |  | line pattern: 0 = forward/backward (each line forward and backward at the same Y, both recorded, then a short move to the next line; default); 1 = same line (the slow axis does not advance: the same line forward and backward again and again; real features stay vertical, drift slants them, noise does not repeat); 2 = serpentine (each line once, the direction alternates, all lines in one image); 3 = fast flyback (forward recorded, then back to the line start in line_time_s / scan_flyback_factor, not recorded, together with the move to the next line). The unrecorded moves follow a raised cosine |
| `scan_flyback_factor` | 4 | 1 to 20 |  | scan_raster 3: the flyback takes line_time_s / this (its peak speed is pi/2 x this x the scan speed) |
| `scan_angle_deg` | 0 | -180 to 180 | deg | rotation of the scan frame about its centre (counter-clockwise from +X): x = x0 + a cos - b sin, y = y0 + a sin + b cos with a the fast and b the slow axis |
| `scan_swap_xy` | 0 | 0 to 1 |  | 1 = the fast axis is Y and the slow axis X (before the rotation); the image keeps fast axis right, slow axis up |
| `scan_guard_factor` | 10 | 0 to 1000 | x setpoint | edge guard (loop closed): \|I\| above this x setpoint stops the raster (X, Y wait, no pixels are recorded) until the current is back within 2x of the setpoint for 5 ms, so an uphill step edge does not trip the scan at once. 0 = off. Keep it below trip_factor |
| `scan_guard_ms` | 300 | 10 to 5000 | ms | edge guard: a hold longer than this is a fault (as a trip: loop opened, tip retracted, scan ends with reason guard) |

### Decay test

| Parameter | Default | Range | Unit | Meaning |
|---|---|---|---|---|
| `decay_span_V` | 0.02 | 0.001 to 5 | V | retract span of the decay test (at 220 to 300 decades/V one decade of current is only about 3.3-4.5 mV: 0.02 V covers 4-6 decades) |
| `decay_speed_Vps` | 0.05 | 0.001 to 5 | V/s | retract speed of the decay test (the ADC gives about 1.7 kS/s: this keeps 100 or more samples per decade at 220 to 300 decades/V, and is still several times faster than the thermal drift) |

### I-V sweep

| Parameter | Default | Range | Unit | Meaning |
|---|---|---|---|---|
| `iv_min_V` | -0.5 | -2.5 to 2.5 | V | I-V sweep (command iv [min] [max] [time] [zff_V/s]): lowest bias. The loop opens and Z is held where the loop had it, or moved at zff (the Z drift the closed loop showed just before, sent by the PC) so the gap stays put; the bias goes min -> max -> min and back to the old bias, then the loop closes again |
| `iv_max_V` | 0.5 | -2.5 to 2.5 | V | I-V sweep: highest bias (must be above iv_min_V) |
| `iv_time_s` | 2 | 0.2 to 60 | s | I-V sweep: time per leg. The bias path has a 0.88 Hz low pass (time constant 0.18 s), so legs much shorter than 1 s mostly show the filter; the drift at the frozen Z argues for short legs |
| `iv_cycles` | 1 | 1 to 10 |  | I-V sweep: number of up/down cycles (several short cycles let the analysis fit the bias filter and cancel linear drift) |
| `iv_ref_factor` | 3 | 0 to 100 |  | I-V sweep: each time the bias (through the 0.88 Hz filter) passes the old bias, the current is compared with the current at the start; more than this factor up or down stops the sweep (reason ref: the gap drifted), back to the old bias and the loop closes. 0 = off. The trip level guards as well |

### Stepper (coarse approach)

| Parameter | Default | Range | Unit | Meaning |
|---|---|---|---|---|
| `dir_invert` | 1 | 0 to 1 |  | wiring: DIR pin level of forward. 1 (default) = forward moves the tip toward the sample on this hardware. Not in the GUI; use step -n for a manual move backwards |
| `step_hold_z0` | 0 | 0 to 1 |  | TEMPORARY: 1 = a manual forward step goes to Z = 0 V instead of retracting to the Z limit (blunt tip). Not for a reverse step or the first forward step after one (a reversal first moves the tip about 300 nm toward the sample), not approach or unload. The tip can touch |
| `z_invert` | 1 | 0 to 1 |  | polarity of the Z drive at the DAC. 1 (default) is what this hardware needs: raw Z positive = electrodes positive = tip away (with 0 the tip moves the opposite way). 0 reverses the polarity, then retract, approach and feedback act the wrong way round. z0_V and z_eps keep their sign. Only changeable with Z within 0.5 V of 0, loop open |
| `step_mode` | 512 | 32 to 1024 | ustep | microsteps per unit (256 = one full step = 100 nm): 32 = 1/8 step (12.5 nm), 64 = 1/4 (25 nm), 128 = 1/2 (50 nm), 256 = FULL (100 nm), 512 = DOUBLE (200 nm), 1024 = QUAD (400 nm); only 512 and 1024 have characterised park slots |
| `units_per_move` | 1 | 1 to 500 |  | units per coarse move |
| `step_chunk` | 1 | 1 to 500 | units | units per move for manual step and unload: one move = one energize and one raised-cosine profile without a pause (1 = most characterised; more = less heat; 100 units at the default move_ms take about 8 s) |
| `current_mA` | 300 | 50 to 550 | mA | motor current, rms |
| `move_ms` | 40 | 1 to 1000 | ms | move time per full step |
| `prewait_ms` | 20 | 0 to 5000 | ms | wait after energising the coils |
| `hold_ms` | 20 | 0 to 5000 | ms | hold after a move |
| `settle_ms` | 20 | 0 to 5000 | ms | settle time |
| `cur_ramp_ms` | 20 | 1 to 1000 | ms | soft current ramp time |
| `soft` | 1 | 0 to 1 |  | soft current ramps on/off |
| `backlash_units` | 12 | 0 to 100 | units | extra units added to unload for the reversal dead zone |

### Motion, DAC, telemetry and offset trims

| Parameter | Default | Range | Unit | Meaning |
|---|---|---|---|---|
| `slew_Vps` | 10 | 0.1 to 100 | V/s | DC ramp rate |
| `retract_slew_Vps` | 100 | 1 to 100 | V/s | Z rate of retract |
| `dac_sd_div` | 1 | 1 to 16 |  | first-order sigma-delta modulation (error-feedback noise shaping) of the X, Y, Z DAC codes at 20 kHz, never the bias: the drive resolves 1/dac_sd_div of a DAC step (305 uV) on average, because the piezo (316 Hz) and the ADC average the toggling. 1 = off, plain rounding (default); 2, 4, 8 or 16. About 12 DAC updates fall into one ADC sample, so more than 8 to 16 gains nothing. Check the noise spectrum with it on and off before using it |
| `adc_osr` | 128 | 64 to 128 |  | LTC2440 oversampling ratio: 128 (default, 1.7 kS/s, 3.5 uV ADC noise) or 64 (about 3.3 kS/s, 23 uV; the fastest setting of the part, datasheet Table 3). OSR 64 halves the one-sample dead time of the Z loop, so the loop keeps more margin (or can take more gain). The loop gains are per second, so they carry over; detect_n stays in samples, so the detection latency halves. Only with the loop open and nothing running |
| `tel_hz` | 100 | 1 to 1000 | Hz | telemetry rate |
| `x0_V` | 0.0023 | -0.5 to 0.5 | V | X offset trim |
| `y0_V` | 0.0021 | -0.5 to 0.5 | V | Y offset trim |
| `z0_V` | 0.1035 | -0.5 to 0.5 | V | Z offset trim |
| `z_eps` | 0.0081 | -0.1 to 0.1 |  | Z feed-forward: Z_dac = Z + z0 - eps*(X+Y) |

## If something is refused

| Message | Usual reason |
|---|---|
| `power is off (send 'p 1')` | Analog boards are off |
| `dc needs state IDLE (loop open)` | The loop is closed or a sequence is running: `fb 0` or `retract` first |
| `refused: \|Z\|+\|X\| = ... exceeds 13 V` | Summer limit, use smaller voltages |
| `bias settling` | Wait about 3 s after changing the bias |
| `run zeroi first` / `set a bias first` | Approach and stepcal preconditions |
| `approach refused: ... does not cover` (control window) | The coverage planner: the ramp span does not cover the coarse move with the Z constant's uncertainty. Use 'auto', a larger span, or measure kz with the step test |
| `centred approach window ... leaves the Z range` | `approach_mid_V` +- `approach_span_V` / 2 must lie within +-10 V |
| `speedtest needs TUNNELING ...` | Start the speed test with the loop closed and nothing else running |
| `fb 1 refused: \|I\| ... outside ...` | The current is below the detection threshold or above the trip level |
| `FAULT active; send 'retract' then 'clear'` | Tip protection or the runtime check tripped |
| `clear refused: the tip is still retracting` | Wait a moment, then `clear` again |
| `stepper busy` | A step, jog, approach, unload or stepcal is still running |
