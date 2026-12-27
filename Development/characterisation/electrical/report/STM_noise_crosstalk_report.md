# DIY STM noise / crosstalk characterisation

> **Note on this report**
>
> This report was written largely with the help of an AI assistant, working from our measurements and analysis
> scripts. We have not reviewed it in full, so some sections are still rough and some conclusions may be wrong.
> Please treat it as working notes from the development, not as a checked result, and verify anything you rely on.

**Recordings:** 134, made with `noise_xtalk_host.py` and `ADC_DAC.ino`  
**Analysis and figures:** `analysis.py`, `make_report_figures.py` (it also prints the numbers quoted here)

## Bottom line

The electronics are usable for STM scanning. The receiver and DAC are quiet; the noise floor is set by the TIA, and one electrical effect (lateral crosstalk) deserves a fix before atomic-resolution work.

1. **Use OSR 128 for imaging.** It gives 1689 S/s, OSR 1024 only 222 S/s. OSR 1024 lowers the total rms (19.6 µV vs 38.3 µV with the TIA connected) only because its bandwidth is eight times smaller; the input-current noise density in the 10–300 Hz band is *higher* (90.6 vs 72.8 fA/√Hz).
2. **Keep the DAC waveform engine at 20 kHz.** Rewriting all four DAC channels every tick changes the noise by less than 3 % at the ADC (3.83 vs 3.93 µV rms, B1; 36.3 vs 36.4 µV, B2).
3. **A good first scan is 256 × 256 at about 2 lines/s** (OSR 128, 20 kHz DAC update, about 3 ADC samples per pixel). 256 px at 4 lines/s or 128 px at 8 lines/s are sensible targets once the Z loop is known to be stable.
4. **The piezo drive path is flat at normal line rates.** The four paths agree within 1 % up to 400 Hz. |H| is 0.994 at 38 Hz, 0.952 at 113 Hz and 0.60 at 397 Hz; a single-pole fit puts the corner at about 316 Hz, below the 530 Hz of one filter stage, because two such stages are in series (Mainboard and Headconnect, together about 340 Hz). Line rates up to 10 Hz are far from the roll-off.
5. **Lateral crosstalk is the main thing to fix.** Driving X shows up on the Y electrode nodes (and Y on the X nodes) at **0.73–0.79 % (−42 dB)**. The coupling is *in phase with the signal and flat in frequency* (0.764 % at 37.7 Hz, 0.728 % at 113.3 Hz, the same 4–5 % drop as the path itself), so it behaves like a resistive/gain error, not a capacitive one. It is the same on all four electrodes, so it is a Z component of the lateral commands and **one coefficient cancels it: Z −= 0.81 % × (X + Y)** (section 8).
6. **Capacitive pickup into the tip input is negligible for X, Y and Z.** The fits give 0.35 fF (X), 0.63 fF (Y) and 0.36 fF (Z) in magnitude, which is below 0.1 pA at 40 V/s. The bias line is the exception at **211 fF**: 1 pA at 4.7 V/s and 8.5 pA at 40 V/s.
7. **The bias output at +2 V showed large excess noise, but this is a measurement artefact** (section 8, Bias). The +2 V record has 94 µV rms at the ADC (165 µV referred to the bias node) with excess noise across the whole band; 0 V and −2 V are normal in the 1–530 Hz band. All bias records were taken with the receiver (3 kΩ input) loading the bias output through its 3 kΩ series resistor, and at +2 V the bias op-amp railed.
8. **Analogue noise is far below the DAC step.** One 16-bit DAC step on ±10 V is 305 µV, which is 7.6 pm at the assumed 25 nm/V. The DAC chain adds about 3.5–5 µV rms at the node (0.09–0.13 pm). Open-loop scan windows below about 100 pm will be limited by the DAC code, not by analogue noise.

Three things in the data are *not* explained and should be followed up (details in section 14): the TIA noise is 2.5–3× the Johnson noise of its feedback resistor, there is a narrow tone at 100 Hz that only appears once the TIA is connected, and every DAC node reads about 0.1 V (bias: 0.7 V at the ADC) with 0 V commanded. The bias part of the offset is explained by the measurement setup (section 8, Bias).

---

## 1. What was measured

The 134 recordings cover every step of the procedure (B0, B1, E1, B2, E2; naming below). E1-ZPX records taken with the
twinax + and − swapped (negative gain) are not used.

Naming used below: **B0** receiver + ADC with the input shorted, **B1** the same with the twinax connected to scan-board ground, **B2** the full chain with the TIA. **E1** measures a DAC output node (ZPX, ZMX, ZPY, ZMY are the four piezo electrode lines, BIAS the bias line) wired into the receiver. **E2** measures the coupling from each DAC channel into the TIA input with the tip retracted.

---

## 2. Receiver and ADC baseline

At OSR 128 the receiver and ADC alone give about 4 µV rms. Connecting the twinax changes nothing measurable.

| OSR 128                           | rms at ADC |
| --------------------------------- | ----------:|
| B0, receiver + ADC                | 3.98 µV    |
| B1, + twinax to scan-board GND    | 3.95 µV    |
| B1, DAC SPI idle                  | 3.83 µV    |
| B1, DAC SPI rewriting at 20 kHz   | 3.93 µV    |

Above 10 Hz the noise is white at about 100–130 nV/√Hz, close to the 88 nV/√Hz that the LTC2440 datasheet gives for OSR 128. At OSR 1024 the rms is 1.85 µV (B0) and 2.39 µV (B1); the band powers above 0.1 Hz of the two records are the same (0.73–0.74 µV in 0.1–1 Hz), so the difference sits below the analysed bands and is most likely slow drift.

![Baseline spectra](figures/baselines.png)

The SPI test shows no digital pick-up: both with the input shorted (B1) and with the TIA connected (B2), the spectra with and without the 20 kHz rewrite lie on top of each other. The 100 Hz line in the B2 plot is present in both records (section 3).

![SPI test](figures/spi_test.png)

---

## 3. TIA input-current noise is the analogue floor

With the full head assembled, the tip retracted and the Faraday cage closed (B2):

| Mode                    | rms at ADC | Median input-current ASD, 10–300 Hz |
| ----------------------- | ----------:| -----------------------------------:|
| B2, OSR 128             | 38.3 µV    | 72.8 fA/√Hz                         |
| B2, OSR 1024            | 19.6 µV    | 90.6 fA/√Hz                         |
| 20 MΩ Johnson noise     | —          | 28.7 fA/√Hz                         |

The ADC noise is divided by the TIA impedance (20 MΩ ∥ 10 pF) to get the current density. The measured floor is **2.5× (OSR 128) to 3.2× (OSR 1024)** the Johnson noise of the feedback resistor, so something other than the resistor is setting the floor. These tests do not separate the candidates (amplifier voltage noise acting on the input capacitance, pick-up on the TIA board, the line driver); that is open item 1 in section 14. The OSR 1024 density is higher than OSR 128 although its filter is narrower. A plausible explanation is that white noise above the narrower passband aliases into it; this was not tested.

![TIA input-current noise](figures/tia_current_noise.png)

### A 100 Hz tone

All four B2 records show a line at **100 Hz**, standing 2–5.5× above the neighbouring noise (OSR 128: 5.5×, OSR 1024: 3×, SPI idle: 2.1×, SPI rewriting: 2.5×); none of the B0/B1 records does (about 1.4×, the level of the noise scatter). So the tone enters at or after the TIA, and it is not caused by the DAC SPI (it is also present with the SPI idle). Its height varies from record to record. In the OSR 1024 record it is 1.7 µV rms at the ADC input, about 85 fA rms at the tip input. 100 Hz is the second harmonic of the mains. A raster whose pixel or line clock is a simple fraction of 100 Hz would turn it into banding, so avoid those rates and look for the source (supply or ground loop) before the first image.

---

## 4. Noise on the DAC output nodes

Each node was measured at four DC operating points: **L0** all channels 0 V, **L1** +2 V at the node, **L2** +2 V at the node made from large opposing codes (+5 V Z and +7 V lateral), **L3** −2 V. The ADC noise is divided by the measured DC gain of the node (section 5) to refer it to the node. The *excess* is what the DAC chain adds on top of the B1 baseline of the same OSR: the band powers are subtracted (not the spectra bin by bin) and the result is the rms of the difference over 0.1 Hz to the Nyquist frequency.

OSR 128, rms in µV at the node:

| Node | L0 raw | L1 raw | L2 raw   | L3 raw   | L0 excess | L1 excess | L2 excess | L3 excess |
| ---- | ------:| ------:| --------:| --------:| ---------:| ---------:| ---------:| ---------:|
| ZPX  | 5.87   | 6.36   | 7.03     | 7.03     | 3.71      | 4.66      | 4.89      | 5.11      |
| ZMX  | 5.75   | 6.67   | 7.20     | 7.09     | 3.41      | 4.81      | 5.26      | 5.10      |
| ZPY  | 5.57   | 6.55   | 7.12     | 7.20     | 3.52      | 4.66      | 4.97      | 4.78      |
| ZMY  | 5.60   | 6.92   | 13.64 \* | 7.12     | 3.51      | 4.91      | 5.36      | 4.41      |
| BIAS | 9.00   | 165.4 \*\* | —      | 24.8 \*  | 5.79      | 155.0 \*\* | —        | 5.08      |

\* The raw rms is dominated by slow drift below 0.1 Hz, which the excess (0.1 Hz and up) does not contain: ZMY L2 has 13.6 µV raw and 5.4 µV excess, BIAS L3 has 24.8 µV raw and 5.1 µV excess.  
\*\* Broadband excess in every band (65 µV in 0.1–1 Hz, 70 µV in 1–10 Hz, 111 µV in 10–530 Hz), not drift.

At OSR 1024 the all-zero excess is 2.4–2.7 µV for the piezo nodes and 2.2 µV for the bias node.

![ZPX noise](figures/noise_ZPX.png)

![ZMX noise](figures/noise_ZMX.png)

![ZPY noise](figures/noise_ZPY.png)

![ZMY noise](figures/noise_ZMY.png)

![BIAS noise](figures/noise_BIAS.png)

### Piezo nodes

All four behave the same. With everything at 0 V the DAC chain adds 3.4–3.7 µV rms; at ±2 V it adds 4.4–5.4 µV. In the 10–530 Hz band the excess is 2.4–2.55 µV at 0 V and 2.9–3.5 µV at ±2 V. At the assumed 25 nm/V, 5 µV is 0.13 pm. There is no noise blow-up near ±2 V.

The L2 case, which builds +2 V from +5 V and +7 V, is not worse in the scan band than L1; its raw total in ZMY comes from slow drift. It exercises a much more unusual code region than a scan would.

### Bias node

The bias path behaves differently. At 0 V and −2 V it is as quiet as the piezo nodes in the 1–530 Hz band (excess 0.9–1.2 µV in 1–10 Hz), but the **+2 V record has a very large excess in every band** (155 µV in total). The −2 V record shows a large slow component (3.6 µV excess in 0.1–1 Hz). The +2 V excess is a measurement artefact. The bias op-amp railed at +2 V while driving the receiver (3 kΩ input) through the 3 kΩ series resistor of the bias line. It does not describe the bias in operation, where the line only sees the tip junction. One open point: the receiver model in section 8 puts the follower's load at about 50 µA sourcing at +2 V but about 0.5 mA sinking at −2 V, so the load alone would have stressed −2 V more. The output may instead have run out of headroom near the +2.5 V rail of the Headconnect. Check this before using biases above about +1.5 V.

---

## 5. DC calibration

The DC fits (six points, ±1 V) are linear to about 0.1 mV at the ADC (0.016 mV for the bias node).

| Node | Input | Gain to ADC | Offset at 0 V command |
| ---- | ----- | -----------:| ---------------------:|
| ZPX  | X     | +0.9301     | +93.9 mV              |
| ZPX  | Z     | +0.8865     | +93.9 mV              |
| ZMX  | X     | +0.9155     | +89.5 mV              |
| ZMX  | Z     | +0.8865     | +89.7 mV              |
| ZPY  | Y     | +0.9298     | +93.8 mV              |
| ZPY  | Z     | +0.8864     | +93.8 mV              |
| ZMY  | Y     | +0.9154     | +89.8 mV              |
| ZMY  | Z     | +0.8865     | +90.0 mV              |
| BIAS | B     | +0.5703     | +725 mV               |

Two things stand out.

**The lateral and Z contributions to an electrode do not have the same gain.** The ratios are 1.049 (ZPX, ZPY) and 1.033 (ZMX, ZMY). The common part of this mismatch is a leak of X and Y into Z; together with the crosstalk it is cancelled by one Z feed-forward term (section 8). What remains is a lateral-to-Z scale factor of 1.041, which is a calibration constant.

**The offsets are large.** With 0 V commanded, every piezo node reads about 90–94 mV at the ADC (about 0.1 V at the node) and the bias node 0.725 V (1.27 V at the node, using the DC gain). The shorted input reads below 1 mV (B0), so the offset comes from the DAC chain or the receiver common-mode, not from the ADC. (For the bias node it is the receiver common mode; see section 8, Bias.) Nothing in these data explains it. It does not affect the noise or crosstalk results (they are AC), but it should be understood before bias spectroscopy. It is open item 3 in section 14.

The gains and offsets are specific to the current wiring; the first ZPX attempt, with the twinax swapped, had the opposite sign. Repeat the DC check after any rewiring.

---

## 6. Piezo frequency response

Measured transfer function of the four piezo paths (ZPX via X and Z, ZMX via X, ZPY via Y, ZMY via Y), normalised to the DC gain. It includes the board-2 filter, the receiver and the LTC2440 filter. Phase is relative to the drive; the lock-in uses the sine drive as its phase reference (a 90° offset in an earlier version of `analysis.py` has been fixed).

![Transfer functions](figures/dac_transfer_corrected.png)

| Frequency | \|H\|   | dB     | Phase   |
| ---------:| -------:| ------:| -------:|
| 3.7 Hz    | 1.0000  | −0.00  | −0.9°   |
| 11.3 Hz   | 0.9995  | −0.00  | −2.6°   |
| 23.1 Hz   | 0.9979  | −0.02  | −5.3°   |
| 37.7 Hz   | 0.9944  | −0.05  | −8.7°   |
| 71.3 Hz   | 0.9803  | −0.17  | −16.4°  |
| 113.3 Hz  | 0.9516  | −0.43  | −25.8°  |
| 177.7 Hz  | 0.8879  | −1.03  | −39.7°  |
| 277.3 Hz  | 0.7615  | −2.37  | −59.4°  |
| 397.1 Hz  | 0.6007  | −4.43  | −79.8°  |

The paths agree with each other to better than 1 % at every frequency (0.599–0.604 at 397 Hz).

The magnitude falls faster than the 530 Hz single pole of the board-2 filter: a single-pole fit gives **316 Hz**. The bipolar stage on the Mainboard has the same 530 Hz filter (3 kΩ, 100 nF); the two in series have their corner at about 340 Hz. The phase is also more lagged than that pole alone (at 397 Hz −80° measured, −52° for 316 Hz). The extra lag corresponds to a nearly constant delay of 0.14–0.20 ms, which fits the delay of the LTC2440 filter at OSR 128 (it is part of the measured path, and cancels in Exp 2). For planning fast scans use the measured numbers, not the nominal 530 Hz.

Normal line rates (1–10 Hz) are nowhere near this roll-off. For a triangle scan the harmonics matter, not just the fundamental: a 10 Hz triangle has significant content up to a few hundred Hz.

### Bias path

| Frequency | \|H\| | Phase  |
| ---------:| -----:| ------:|
| 0.37 Hz   | 0.923 | −22.6° |
| 0.77 Hz   | 0.757 | −40.9° |
| 1.73 Hz   | 0.458 | −63.0° |
| 3.7 Hz    | 0.234 | −76.9° |
| 11.3 Hz   | 0.079 | −86.9° |

Magnitude and phase follow the 0.88 Hz RC low-pass of the bias path (1.8 MΩ × 100 nF). Use the bias as a slowly varying DC quantity, not as a scan coordinate.

---

## 7. Channel-to-channel crosstalk

One channel was driven with a sine of known amplitude while a different node was wired into the receiver. The response is the victim-node voltage per volt on the driven channel, divided by the victim's DC gain.

| Driven | Victim | Frequency | Ratio     | dB       | Phase   |
| ------ | ------ | ---------:| ---------:| --------:| -------:|
| Y      | ZPX    | 37.7 Hz   | 0.764 %   | −42.3    | 169°    |
| Y      | ZMX    | 37.7 Hz   | 0.786 %   | −42.1    | 169°    |
| X      | ZPY    | 37.7 Hz   | 0.765 %   | −42.3    | 169°    |
| X      | ZMY    | 37.7 Hz   | 0.785 %   | −42.1    | 169°    |
| Y      | ZPX    | 113.3 Hz  | 0.728 %   | −42.8    | 148°    |
| X      | ZPY    | 113.3 Hz  | 0.728 %   | −42.8    | 148°    |
| B      | ZPX    | 37.7 Hz   | 7.9 × 10⁻⁷  | −122.0 | —       |
| B      | ZPY    | 37.7 Hz   | 8.6 × 10⁻⁷  | −121.3 | —       |
| X, Y, Z | BIAS  | 37.7 Hz   | < 9 × 10⁻⁷ | < −121 | not significant |

![Channel-to-channel crosstalk](figures/channel_crosstalk.png)

### The coupling is resistive, not capacitive

Subtracting the lag of the measured path (−8.7° at 37.7 Hz, −25.8° at 113.3 Hz from section 6) leaves 178° and 174°: the crosstalk is **in phase (up to a sign) with the drive**. A capacitive coupling would sit near ±90° and its ratio would triple between 37.7 and 113.3 Hz. Instead the ratio falls by 4.8 % (0.764 % to 0.728 %), which is what the path itself does (|H| falls by 4.3 %). So at its source the coupling is frequency independent over this range, like a gain error or a shared impedance between the lateral channels on board 1 or 2.

Because the coupling is static it can be cancelled with a constant coefficient, no frequency-dependent compensation needed. Section 8 shows that it is the same common-mode voltage on all four electrodes, so a single Z feed-forward does it. The bias line leaks into the piezo nodes at about 10⁻⁶ or below.

### Why 0.8 % matters

At the assumed 25 nm/V, a 100 nm scan is 4 Vpp, and 0.78 % of that is 31 mVpp on the other axis's electrode lines (an equivalent 0.78 nm). The real sample motion depends on how the piezo electrodes combine these lines and could be smaller or larger, so this is a scale, not a measured displacement. It is large enough that for atomic-scale scans the coupling matrix should be measured and cancelled.

---

## 8. What can be compensated with X, Y, Z and Bias only

Only four things can be set independently: the DAC channels X, Y, Z and B. The four electrode lines are formed from them by summing amplifiers (ZPX = −(X + Z), ZMX = +X − Z, ZPY = −(Y + Z), ZMY = +Y − Z, see the K table in `analysis.py`). So a compensation can only be a linear combination of the commands: three numbers (X, Y, Z) act on four electrodes, and bias is separate. An error that needs a trim of one single electrode cannot be corrected; an error that lies in the span of X, Y and Z can. The measurements show that all the electrode errors lie in that span.

Measured at the ADC, per volt of the commanded channel (sections 5 and 7):

| Electrode | Lateral channel gain | Z gain  | Offset at 0 V |
| --------- | --------------------:| -------:| -------------:|
| ZPX       | X: 0.9301            | 0.8865  | +93.9 mV      |
| ZMX       | X: 0.9155            | 0.8865  | +89.6 mV      |
| ZPY       | Y: 0.9298            | 0.8864  | +93.8 mV      |
| ZMY       | Y: 0.9154            | 0.8865  | +89.9 mV      |

These are products of the electrode gain and the measurement chain, and the chain is the same for all electrodes. Ratios between them are therefore reliable; absolute values less so (see the offset caveat below).

### Gain

* **Z gain: nothing to do.** It is the same on all four electrodes (0.8864–0.8865), so Z moves the four electrodes together and is a pure common mode.
* **Lateral gain against Z: a scale factor.** The two electrodes of a pair have different lateral gains (0.9301 and 0.9155 for X). This splits into an intended antisymmetric part, 0.9228 (X) and 0.9226 (Y), and a common part, −0.0073 and −0.0072. The antisymmetric part is **1.041 × the Z gain** on both axes. That is a calibration constant (nm/V per axis) which has to be measured with a scan calibration anyway; to get the same nm per DAC volt on all three axes, divide X and Y by 1.041.
* **The common part is not a gain error but a leak**, see the next point.

### Crosstalk and the common part of the gain mismatch are the same thing

The crosstalk of section 7 can be written as a Z-equivalent: the response of an electrode to X or Y, divided by the measured response of the electrode to Z at the same frequency. The common part of the lateral gain mismatch within a pair can be written in the same unit. All the estimates agree:

| Source                                         | Leak as Z-equivalent        |
| ---------------------------------------------- | ---------------------------:|
| X pair, gain mismatch (DC), X driven           | 0.823 %                     |
| Y pair, gain mismatch (DC), Y driven           | 0.811 %                     |
| X → ZPY, ZMY at 37.7 Hz                        | 0.806 %, 0.815 %            |
| Y → ZPX, ZMX at 37.7 Hz                        | 0.806 %, 0.815 %            |
| X → ZPY, Y → ZPX at 113.3 Hz                   | 0.798 %                     |

So **a lateral command puts the same common-mode voltage on all four electrodes**: 0.81 % of the command, in Z units, with the same sign for X and Y. The part on the other pair is what section 7 measured as crosstalk; the part on its own pair is the gain mismatch. The imaginary part of the leak is small (−0.03 % at 37.7 Hz, −0.09 % at 113.3 Hz), so the leak follows nearly the same filter as Z and is static.

Because a Z command is also common to all four electrodes, **one feed-forward term cancels both effects:**

$$
Z_{\mathrm{DAC}} = Z - \varepsilon\,(X + Y), \qquad \varepsilon = 0.0081
$$

(mean of the six estimates, range 0.798–0.823 %). X and Y are left alone.

![Predicted effect of the Z feed-forward](figures/compensation_prediction.png)

The unwanted common part is −7.2 mV per commanded volt on all four electrodes. After the feed-forward the prediction is below 0.1 mV per volt (0.01 %) at DC. At 37.7 and 113.3 Hz the imaginary part sets the limit: the leak lags slightly behind the Z path, which leaves at most 0.03 % and 0.09 % of the lateral signal. The four paths have the same transfer function to better than 1 % (section 6), so a static coefficient should hold up to the rates scans use. All of this is a prediction from the measured numbers and has to be checked with the feed-forward switched on (see below).

What no combination of X, Y and Z can fix is a difference between the common mode of the X pair and that of the Y pair (a "twist" of the four electrodes). The measured common modes of the two pairs agree to 0.02 % of the lateral signal, so there is nothing to fix.

### Offset

With 0 V commanded the electrodes read 89.6–93.9 mV at the ADC. This splits into a common part (91.8 mV), which Z can cancel, and a difference within each pair (4.3 mV for X, 4.0 mV for Y), which X and Y can cancel. A least-squares solution for the three DC trims gives

| Trim  | Value     | Equivalent    |
| ----- | ---------:| ------------- |
| X     | +2.3 mV   | 8 DAC steps   |
| Y     | +2.1 mV   | 7 DAC steps   |
| Z     | +103.5 mV | 340 DAC steps |

and leaves less than 0.06 mV at each electrode with continuous trims. The DAC step (0.3 mV) then sets the limit, so the offsets can be removed to the resolution of the DAC. The Z trim is irrelevant for imaging (the Z loop absorbs it) and costs 1 % of the ±10 V range. The X and Y trims shift the scan centre by about 0.1 nm at 25 nm/V.

**Caveat:** the offsets were measured at the ADC with the electrode line wired to the receiver. The shorted input reads below 1 mV (B0), so the offset is not in the ADC, but whether it is on the electrode or created by the measurement was not tested. Before building the trims into the firmware, measure the electrode lines of the Headconnect board with a meter. A hardware fix (zero code or reference of the DAC) would be better than a trim.

### Bias

Bias is a separate DAC channel, so offset and gain can be trimmed in software. Two points before doing it:

* The measured bias gain of 0.5703 is the value expected from the load of the receiver (0.571, the 3 kΩ divider assumed in `analysis.py`), so the gain of the bias line itself is about 1 and there is nothing to correct.

**The bias offset is a measurement artefact; do not trim it.** The offset reads 0.725 V at the ADC (1.27 V at the node):
* A follower sits after the 0.88 Hz RC, so the receiver sees the follower through the 3 kΩ series resistor.
* The receiver has a 3 kΩ input impedance and an output common mode of 2.5 V. The bias line enters one input through 3 kΩ; the other input is on ground with no series resistor. The unbalanced inputs turn part of the common mode into a differential DC voltage. An ideal fully differential amplifier model with 2.99 kΩ input and feedback resistors reproduces the measured gain (0.5703) and predicts **+0.716 V at the ADC** for 0 V commanded; **0.725 V** was measured. The balanced shorted-input baseline (B0, below 1 mV) fits the same picture.
* A tunneling I-V sweep (PtIr on HOPG) crosses zero current at +0.002 V (up leg) and −0.003 V (down leg) commanded bias, so the real offset of bias and TIA together is **0 ± 3 mV**.
* The same mechanism probably contributes to the 90 mV piezo-node offsets. The model does not reproduce them on its own: it gives 117–141 mV if all of their gain loss were series resistance, which is unlikely to be the whole story.

### Summary

| Error                                  | Size                    | Compensable with X, Y, Z, B? | How                       | Predicted residual                    |
| -------------------------------------- | -----------------------:| ---------------------------- | ------------------------- | ------------------------------------- |
| Z gain differs between electrodes      | 0.01 %                  | not needed                   | —                         | —                                     |
| Lateral gain vs Z gain                 | 4.1 %                   | yes                          | scale constant per axis   | —                                     |
| Gain mismatch inside a pair            | 0.81–0.82 % common part | yes                          | Z feed-forward            | < 0.01 % (DC)                         |
| X ↔ Y crosstalk                        | 0.81 %                  | yes, same term               | Z feed-forward            | ≤ 0.03 % (38 Hz), ≤ 0.09 % (113 Hz)   |
| Twist (X-pair vs Y-pair common mode)   | ≤ 0.02 %                | no, but not needed           | —                         | ≤ 0.02 %                              |
| Piezo electrode offsets                | 90–94 mV                | yes                          | DC trims of X, Y, Z       | one DAC step                          |
| Bias offset                            | 0 ± 3 mV (I-V sweep); the 1.27 V was the receiver common mode | not needed | — | — |

### Implementation and check

In the scan firmware, apply these three lines at every DAC update (the 20 kHz waveform tick), with X and Y being the values about to be written:

```text
X_dac = X + X0                  X0 = +2.3 mV
Y_dac = Y + Y0                  Y0 = +2.1 mV
Z_dac = Z + Z0 - 0.0081*(X+Y)   Z0 = +103.5 mV
```

The correction is at most 0.16 V at ±10 V commands, so it fits in the line limits. To check it, repeat the E1x crosstalk records (X → ZPY/ZMY, Y → ZPX/ZMX at 37.7 and 113.3 Hz) and the DC checks with the correction active. Expected: crosstalk below 10⁻³ V/V (about 3 × 10⁻⁴ at 37.7 Hz and 9 × 10⁻⁴ at 113.3 Hz, a factor 9 to 26 below the 7.6 × 10⁻³ of section 7), electrode offsets within a DAC step. If ε comes out different at 5–20 Hz, the model above (a static leak into Z) is incomplete and the feed-forward needs a frequency dependence. The check covers the electrodes only; the mechanical effect on the sample is not tested by it.

---

## 9. Coupling into the tip input

### Sine fits

For each channel the TIA response is divided by the node response from Exp 1b (same channel, same frequency, same OSR), so the receiver, ADC filter and board-2 filter cancel. What is left is Y = G + jωC per volt at the node. The overall sign of the TIA → ADC chain is not known a priori; it is fixed by requiring a *positive bias-line capacitance* (it is a coupling to an ordinary line; the sign from the Z sweep is not usable because the Z coupling is itself tiny). The TIA feedback capacitance is taken as its nominal 10 pF.

| Channel | Fitted C     | 1σ (fit) | G (conductance) |
| ------- | ------------:| --------:| ---------------:|
| Z       | +0.358 fF    | 0.008 fF | < 0.1 pS        |
| X       | +0.351 fF    | 0.002 fF | < 0.1 pS        |
| Y       | −0.630 fF    | 0.002 fF | < 0.1 pS        |
| B       | +211 fF      | 0.9 fF   | 0.03 pS (avg.)  |

![Tip-input admittance](figures/tip_admittance.png)

C(f) of X, Y and Z is flat from 10 to 400 Hz (the Z value at 3.7 Hz has a large error bar). The values are a few tenths of a femtofarad; at that level the signs are not reliable (they follow the chain-sign convention), so read them as "below about 1 fF". The conductance G stays below 0.1 pS at all frequencies: no DC leakage. The bias capacitance is not perfectly flat, falling from 219 fF at 0.37 Hz to 201 fF at 11.3 Hz, so treat it as 200–220 fF.

### Triangle ramps

| Channel | Amplitude | Frequency | Slew     | Plateau step | Artifact (as current) |
| ------- | ---------:| ---------:| --------:| ------------:| ---------------------:|
| X       | 5 V       | 0.2 Hz    | 4 V/s    | +0.93 µV     | 0.023 pA              |
| X       | 5 V       | 0.5 Hz    | 10 V/s   | −0.65 µV     | 0.016 pA              |
| X       | 5 V       | 2 Hz      | 40 V/s   | +0.65 µV     | 0.016 pA              |
| Y       | 5 V       | 0.2 Hz    | 4 V/s    | −0.29 µV     | 0.007 pA              |
| Y       | 5 V       | 0.5 Hz    | 10 V/s   | +0.15 µV     | 0.004 pA              |
| Y       | 5 V       | 2 Hz      | 40 V/s   | −0.69 µV     | 0.017 pA              |
| Z       | 1 V       | 1 Hz      | 4 V/s    | +0.32 µV     | 0.008 pA              |

![Tip-input triangle tests](figures/tip_triangles.png)

The plateau steps have both signs and do not grow with the slew (X: +0.93, −0.65, +0.65 µV at 4, 10, 40 V/s), so they are noise: the folded traces show only noise at the 3 µV level. Read the last column as an **upper bound of about 0.02 pA** at 40 V/s, not as a measurement. This is consistent with the sub-fF capacitance from the sine fits.

### Bias is the exception

For the fitted C_B = 211 fF the artifact current is

$$
I_{\mathrm{artifact}} = C_B \frac{dV_B}{dt}
$$

| Slew of the bias node | Artifact |
| ---------------------:| --------:|
| 1 V/s                 | 0.21 pA  |
| 10 V/s                | 2.1 pA   |
| 40 V/s                | 8.5 pA   |

![Tip artifact versus slew rate](figures/tip_artifact_vs_slew.png)

Slew limits: below **4.7 V/s** for less than 1 pA, below **47 V/s** for less than 10 pA. C is defined per volt at the node (after the bias low-pass), and that low-pass limits the slew: a bias step of ΔV starts at about 2π · 0.88 Hz · ΔV ≈ 5.6 V/s per volt of step, which is about 1.2 pA per volt of step at its peak and decays with the 0.18 s time constant. For imaging the bias is DC and none of this matters; it matters for spectroscopy at low setpoints.

---

## 10. Recommended scan parameters

A "line" below is one forward sweep. The firmware's `tri f` is the full triangle cycle frequency, so line rate = 2 × `f` if one sweep per half-cycle is counted as a line.

### Baseline imaging mode

| Parameter                     | Recommendation                                   |
| ----------------------------- | ------------------------------------------------ |
| ADC OSR                       | **128**                                          |
| ADC sample rate               | **1689 S/s** (measured)                          |
| DAC waveform update           | **20 kHz**                                       |
| Pixels / line                 | **256**                                          |
| Line rate                     | **2 Hz** to start                                |
| Samples / pixel               | **3.3**                                          |
| DAC updates / pixel           | **39**                                           |
| Lateral slew for a 100 nm field | **8 V/s**                                      |
| Bias                          | DC during the raster                             |
| Retrace                       | slew-limited, no hard voltage step               |

A 256 × 256 image at this rate takes about two minutes if only the forward sweeps are imaged (about four if the retrace is imaged too), which leaves the Z loop time to settle.

### Faster modes

| Pixels | Line rate | Pixel rate | ADC samples/pixel | DAC updates/pixel |
| ------:| ---------:| ----------:| -----------------:| -----------------:|
| 256    | 2 Hz      | 512 px/s   | 3.30              | 39.1              |
| 256    | 3 Hz      | 768 px/s   | 2.20              | 26.0              |
| 256    | 4 Hz      | 1024 px/s  | 1.65              | 19.5              |
| 256    | 6 Hz      | 1536 px/s  | 1.10              | 13.0              |
| 128    | 5 Hz      | 640 px/s   | 2.64              | 31.2              |
| 128    | 8 Hz      | 1024 px/s  | 1.65              | 19.5              |
| 128    | 10 Hz     | 1280 px/s  | 1.32              | 15.6              |

256 px at 4 Hz and 128 px at 8 Hz are good targets once the 2 Hz baseline works. Going beyond about 5–10 lines/s should wait for the Z-loop tests.

![ADC scan-rate budget](figures/scan_rate_budget.png)

![DAC update budget](figures/dac_update_budget.png)

### Why not OSR 1024 for imaging

At 222 S/s even one sample per pixel limits the line rate to 1.7 Hz (128 px), 0.87 Hz (256 px) or 0.43 Hz (512 px), and the input-current density in the scan band is not better (section 3). Use OSR 1024 only for slow special measurements.

![OSR comparison](figures/osr_choice.png)

---

## 11. Choosing the scan amplitude

With the assumed 25 nm/V (replace it with the measured scanner calibration):

$$
\Delta V_{\mathrm{scan}} = \frac{W_{\mathrm{scan}}}{25\ \mathrm{nm/V}}, \qquad A = \frac{\Delta V_{\mathrm{scan}}}{2}
$$

where A is the peak amplitude of the symmetric DAC waveform.

| Scan width | DAC span | Amplitude |
| ----------:| --------:| ---------:|
| 1 nm       | 40 mVpp  | ±20 mV    |
| 10 nm      | 0.4 Vpp  | ±0.2 V    |
| 100 nm     | 4 Vpp    | ±2 V      |
| 250 nm     | 10 Vpp   | ±5 V      |

The triangle test used ±5 V, equivalent to a 250 nm span. The lateral slew for a forward sweep is

$$
\left|\frac{dV}{dt}\right| = \Delta V_{\mathrm{scan}}\, f_{\mathrm{line}}
$$

| Field  | Line rate | Lateral slew |
| ------:| ---------:| ------------:|
| 100 nm | 2 Hz      | 8 V/s        |
| 100 nm | 5 Hz      | 20 V/s       |
| 100 nm | 10 Hz     | 40 V/s       |
| 250 nm | 4 Hz      | 40 V/s       |

40 V/s is the highest slew that was tested, and the X/Y/Z tip artifact stayed below the noise there (< 0.02 pA).

---

## 12. DAC update rate and pixel timing

At 20 kHz the number of DAC updates per pixel is

$$
N_{\mathrm{updates/pixel}} = \frac{20000}{N_{\mathrm{px/line}}\, f_{\mathrm{line}}}
$$

(39 for 256 px at 2 Hz, 19.5 for 256 px at 4 Hz or 128 px at 8 Hz, 15.6 for 128 px at 10 Hz). This is more than the ADC can use, and the SPI test shows no noise cost, so leave the waveform engine at 20 kHz. If position is ever updated once per pixel instead, aim for at least 8–16 updates per pixel in the underlying trajectory.

---

## 13. The 16-bit DAC step

$$
\mathrm{LSB} = \frac{20\ \mathrm V}{65535} = 305\ \mu\mathrm V \;\Rightarrow\; 305\ \mu\mathrm V \times 25\ \mathrm{nm/V} = 7.6\ \mathrm{pm}
$$

The analogue noise added by the DAC chain (about 5 µV, 0.13 pm) is much smaller than one step. A 1 nm span has about 131 levels, 100 pm about 13, 10 pm only about 1.3. For scans up to a few hundred nm this is fine. For open-loop windows below about 100 pm the DAC code limits the resolution; options are a finer DAC or gain stage, dithering where the mechanics allow it, or a position sensor. A higher update rate does not help, since it does not create new static codes.

---

## 14. Open items, in order

1. **TIA noise is 2.5–3× its Johnson floor** (73–91 vs 28.7 fA/√Hz). Find out what sets it before trying to lower it: a B2 record with the input shorted at the TIA, one with the cage open, one with the supply on a battery are the obvious splits.
2. **The 100 Hz tone** (about 85 fA rms, present in every B2 record, absent without the TIA): find the source and avoid raster rates that line up with it.
3. **Offsets at 0 V command** (about 0.1 V on every piezo node, referred to the node). Check how much of it is the receiver common mode (as for the bias). The 1.3 V on the bias node is explained (section 8): the real bias offset is 0 ± 3 mV.
4. **Bias at +2 V**: the excess noise came from the op-amp railing under the receiver load. To measure bias noise, use a high-impedance buffer instead of the 3 kΩ receiver input, around the real operating values (for example ±0.1, ±0.2, ±0.5 V) with several records per level. Check whether the bias output has enough headroom near +2 V.
5. **Compensation (section 8)**: put the Z feed-forward (−0.81 % × (X + Y)) and the DC trims into the scan firmware, then repeat the crosstalk and DC records to check the predicted residuals, including at 5–20 Hz where the coupling was not measured. Measure the electrode and bias lines with a meter first, to see whether the offsets are real.
6. **Z loop and mechanics**: none of this data covers Z-loop bandwidth, approach dynamics, scanner resonances or the real sample motion caused by the electrical crosstalk.

---

## 15. Compact starting recipe

```text
ADC OSR                 128
ADC sample rate         1689 S/s
DAC waveform update     20 kHz
Image size              256 x 256
Line rate               2 Hz
Pixel rate              512 px/s
ADC samples/pixel       ~3.3
DAC updates/pixel       ~39
Bias                    fixed DC
100 nm span             4 Vpp (+-2 V)
100 nm @ 2 Hz slew      8 V/s
```

Then increase in this order:

```text
2 Hz -> 3 Hz -> 4 Hz
256 px -> 128 px for faster previews
OSR 128 and 20 kHz DAC update throughout
```

---

## 16. Figure gallery

### Baselines and TIA

![Baseline spectra](figures/baselines.png)

![TIA current noise](figures/tia_current_noise.png)

![SPI test](figures/spi_test.png)

### DAC-output noise

![ZPX noise](figures/noise_ZPX.png)

![ZMX noise](figures/noise_ZMX.png)

![ZPY noise](figures/noise_ZPY.png)

![ZMY noise](figures/noise_ZMY.png)

![BIAS noise](figures/noise_BIAS.png)

### Frequency response, crosstalk and tip coupling

![Transfer functions](figures/dac_transfer_corrected.png)

![Channel crosstalk](figures/channel_crosstalk.png)

![Tip admittance](figures/tip_admittance.png)

![Triangle coupling tests](figures/tip_triangles.png)

![Tip artifact versus slew](figures/tip_artifact_vs_slew.png)

![Predicted effect of the Z feed-forward](figures/compensation_prediction.png)

### Scan budgets

![ADC sample budget](figures/scan_rate_budget.png)

![DAC update budget](figures/dac_update_budget.png)

![OSR comparison](figures/osr_choice.png)

---

## Appendix — caveats

1. The sign of the TIA → ADC chain is fixed by requiring a positive bias-line capacitance. The signs of the fitted X/Y/Z capacitances are therefore not independent results; their magnitudes (sub-fF) are.
2. Exp 2 uses the nominal 10 pF TIA feedback capacitance. Absolute capacitances are conditional on it (`--fit-cf` in `analysis.py` fits it).
3. The 25 nm/V conversion is a default analysis value, not a calibration. All pm figures scale with it.
4. Each noise level (L0–L3, per node) is one 60 s record. The +2 V bias result and the ZMY L2 drift are single records.
5. Crosstalk was measured at 37.7 and 113.3 Hz. That it is flat and resistive down to a few Hz follows from the two points and the phase, but was not measured there.
6. These tests characterise the electrical and TIA path, not the closed-loop STM.
   The compensation in section 8 is a prediction from the measured gains, crosstalk and offsets (`make_report_figures.py`, `compensation()`); it has not been tested with the correction switched on.
