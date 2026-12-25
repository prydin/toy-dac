# toy-dac

![The current toy-dac hardware: the carrier board connected to a Digilent Cmod S7](docs/pcb.jpeg)

**toy-dac** started as a challenge: make a DAC that could at least produce
sound. It has grown well beyond that proof of concept into a working DAC that
reproduces music very nicely. The name is a nod to those humble beginnings,
not a measure of what the project can do today.

![toy-dac signal-chain block diagram](docs/block_diagram.png)

A 1-bit ΔΣ stereo audio DAC implemented on a Xilinx 7-series FPGA
(Digilent Cmod S7), driven from an I²S input.

The signal chain is entirely made-from-scratch RTL:

- **I²S receiver** with double-flopped synchronizers and AXI-Stream output
- **External audio-family clocks** — selects 22.5792 MHz or 24.576 MHz
  clocks for the 44.1 kHz and 48 kHz families
- **Clock-domain crossing control** — isolates housekeeping and sample
  processing in separate clock domains, synchronizing family changes and
  coordinating mute, pipeline reset, and clock settling
- **Automatic input rate detection** (32 / 44.1 / 48 kHz)
- **Fractional-phase polyphase ASRC** — 256 phases × 80 taps × 24-bit
  coefficients with 16-bit alpha lerp, two time-shared MAC lanes, PI servo
  on the input ring-buffer fill — resampling onto an output grid at
  Fs<sub>out</sub> = sclk / 64 (8× the nominal input rate)
- **4th-order CIFB ΔΣ modulator** (per channel) with TPDF dither,
  driving a single-bit differential output pin pair on each channel
- A small reconstruction filter and analog output stage on the carrier PCB

Internal test sources (silent, DC, 1 kHz DDS sine) and a bypass mode
(raw I²S → modulator) are included for bring-up and characterisation.
The DDS uses the selected audio oscillator family to produce 1 kHz at both
22.5792 MHz and 24.576 MHz sample-pipeline clocks.

CTRL register `0x03` bit 2 selects I²S ASRC bypass: `0` (default) uses
the ASRC and halfband filters; `1` sends I²S samples directly through the
volume control to the modulator, which holds each sample until the next.
The Arduino `i` serial command toggles the bit. Use read-modify-write when
changing CTRL, because writes replace all control bits. Bypass applies only
to I²S mode; the DDS modes are unchanged. The ASRC continues running while
its output is bypassed. Switching paths can click and bypass may introduce
sample-timing artifacts and images; it is intended for comparison testing.

The display's `Input` line estimates occupied input bit depth by OR-ing
accepted, left-aligned I²S samples from both channels for one selected-clock
second and finding the lowest bit that was ever set. It reports `-- bits`
for silence, no input, a failed read, or until a complete window is available.
This is an estimate of observed sample precision, not the I²S slot width or
declared format: a signal may not exercise all bits in a window, while
processing or dither can activate low bits. The current I²S receiver forces
its output bit 0 to zero, so activity at bit 1 is displayed as 32 bits but
31-bit and 32-bit input cannot be distinguished; activity only at bit 0
cannot be detected. The measurement uses samples before input mute and
attenuation and is independent of the selected output mode.
I²C register `0x11` exposes the estimate (0 = unknown, 1–30 or 32 = bits).

The incoming LRCLK frequency remains available through I²C in whole Hz,
measured against the selected clock-board oscillator. The FPGA counts rising
edges over 22,579,200 selected-clock cycles for the 44.1 kHz family or
24,576,000 cycles for the 48 kHz family. The result has 1 Hz counting
resolution (including boundary quantization) and inherits the oscillator's
frequency error. It updates once per measurement window, is zero until the
first complete window after a clock switch, and becomes zero after a full
window without LRCLK edges. It measures the input even in DDS or bypass modes.

I²C registers `0x0D`–`0x10` expose the unsigned count, least significant
byte first. Read `0x0D` first to capture a snapshot, then read `0x0E`,
`0x0F`, and `0x10`; the single-byte interface does not auto-increment.
This keeps a multi-byte read coherent even when a new measurement arrives.

The current build is surpassing 90 dB SNR. The remaining distortion is
mainly the second and third harmonics (H2 and H3), which we believe are
related to the DAC's switching output. Extensive listening tests have found
it almost on par with commercial DACs, though there is still work to do on
the finer details.

## Status

**First viable version.** toy-dac has grown from a proof of concept into a
working DAC capable of reproducing music very nicely. It has been exercised
on hardware and through extensive listening tests, but is still evolving:
the analog board is a hand-routed prototype, the design has not had formal
verification, and there is more work to do on measured performance and
subjective refinement. Module ports, parameter names, and pinouts may change
without notice; treat it as an evolving project rather than drop-in IP.

## Repository layout

```
fpga/toy-dac/   Vivado project (RTL under src/rtl, constraints under
                toy-dac.srcs/constrs_1, simulation under toy-dac.srcs/sim_1)
kicad/dac/      KiCad schematic + PCB for the analog carrier board
scripts/        Coefficient generation, simulation helpers, sanity checks
docs/           Block diagrams (top-level + ASRC internals)
```

## Building

Open `fpga/toy-dac/toy-dac.xpr` in Vivado 2024.2, run synthesis +
implementation + bitstream generation, and program the Cmod S7. The
target part and pin assignments live in
`fpga/toy-dac/toy-dac.srcs/constrs_1/new/root.xdc`.

## Standalone switching test

The independent [switching-test design](fpga/switching-test/switching_test.v)
uses only the 24.576 MHz external oscillator and a divide-by-eight counter.
It drives both DAC output pairs continuously at **3.072 MHz, 50% duty**,
with complementary positive/negative pins. It has no DAC modules, I2S,
MMCM, reset sequencer, mute logic, control registers, or clock switching.
The 48 kHz-family oscillator is always enabled; the 44.1 kHz oscillator
is disabled. Buttons and I2S input do not affect this design.

Build from a Vivado command prompt:

```bat
cd fpga\switching-test
vivado -mode batch -source build.tcl
```

Program `fpga\switching-test\build\switching_test.bit` through Hardware
Manager, not the normal DAC bitstream. This does not change the DAC project.
If you previously set `DAC_OUTPUT_PATTERN` or `MODULATOR_DITHER_SHIFT` in
the DAC project's generic overrides, remove those entries before rebuilding
the normal DAC: those experimental parameters have been removed.

Clock input: JA3 / FPGA H4. Oscillator enables: J2 low, H2 high.
Left outputs: A4/A3. Right outputs: K14/L14. Both channels are in phase.
The period should be **325.52 ns**, with **162.76 ns** high and low.
Use a short timebase and sufficient sample rate to resolve those intervals.
The oscillator and analog hardware remain part of the test; ideal zero
differential average does not guarantee zero DC with analog mismatch.

For comparison, the previous divide-by-four (6.144 MHz) measurement had
marked peaks at 2.594 kHz (-107.02 dBV), 707.5 Hz (-116.70 dBV),
4.480 kHz (-118.78 dBV), and 4.009 kHz (-119.97 dBV).
Keep analyzer settings and connections unchanged when comparing the new
divide-by-eight measurement.

Standalone waveform simulation (from a separate working directory, with
`REPO` set to the absolute repository path):

```bat
xvlog -sv "%REPO%\fpga\switching-test\switching_test.v" "%REPO%\fpga\switching-test\switching_test_tb.sv"
xelab switching_test_tb -s switching_test_sim
xsim switching_test_sim -R
```

## FIR saturation simulation

`fir_saturation_tb.sv` exercises the stereo fractional ASRC and its three
halfband interpolators with their production coefficients. It uses a fixed
1:8 input-to-ASRC-output ratio at nominal 48 kHz, with the servo disabled.
Every case resets the pipeline and measures after FIFO priming, from input
sample 300 through 749. It covers opposite full-scale DC rails, a rail-to-rail
step, 1, 10 and 19 kHz sines at two phases, and a 12 kHz `+,+,-,-` pattern.
The pattern's samples correspond to a sine whose continuous peak is
sqrt(2) times its sampled peak (3.01 dB higher). Except for the DC case,
each stimulus is repeated with 0, 1 and 2 dB of input attenuation.

Run in a Vivado command prompt, starting from the repository root:

```bat
set "REPO=%CD%"
mkdir "%TEMP%\toy-dac-fir"
cd /d "%TEMP%\toy-dac-fir"
copy "%REPO%\fpga\toy-dac\src\rtl\frac_asrc.mem" .
xvlog -sv "%REPO%\fpga\toy-dac\src\rtl\frac_servo.v" "%REPO%\fpga\toy-dac\src\rtl\fractional_asrc.v" "%REPO%\fpga\toy-dac\src\rtl\halfband_up2.v" "%REPO%\fpga\toy-dac\src\rtl\asrc.v" "%REPO%\fpga\toy-dac\src\sim\fir_saturation_tb.sv"
xelab fir_saturation_tb -s fir_saturation
xsim fir_saturation -R
```

Inspect the transcript for `PASS` or `Fatal`; XSim can return zero after
`$fatal`. `PASS` means the measurement and assertions completed, not that
there was no clipping. `fir_saturation.csv` records one row per case and
stage/channel (`fl`/`fr` for fractional, `h1l`/`h1r` through `h3l`/`h3r`
for halfbands). `kind` is 0 for DC, 1 for step, 2 for sine and 3 for the
12 kHz pattern. `gain` is the linear input gain; `phase_rad` is the left
channel's starting phase and the right sine is shifted by pi/2. For each
row, `samples`, `positive_clips`, `negative_clips`, `wraps`, `min_pre` and
`max_pre` describe the measured rounded values before the 32-bit clamp.
Halfband rows cover the filtered even branch; its odd branch passes through
an already-clamped input. The bench checks the corresponding registered and
emitted samples, output cadence, FIFO depth, fractional accumulator adds and
rounding, and halfband product sums and rounding. It does not independently
check coefficient interpolation or every intermediate multiply.

These are finite, synchronized test cases, not a worst-case headroom proof.
The servo, other ASRC phase trajectories and the 44.1 kHz family are not
covered, nor is analog hardware behavior.

### Halfband interpolation regression

The 15-tap prototype is defined at the **output** sample rate. Its even
coefficients operate on eight consecutive **input** samples, and the odd
output is the input delayed by three samples. Earlier RTL and clipping-model
versions incorrectly used every other input sample and a seven-sample
delay. Rebuild the FPGA bitstream to use the corrected indexing; earlier
halfband clipping results must be remeasured.

`halfband_up2_tb.sv` independently inserts zeros and convolves with the full
prototype. It checks every emitted sample and output spacing at input
periods of 64, 32 and 16 clocks, including impulse, rail-to-rail steps,
the quarter-rate pattern, random samples, rounding and saturation.
From a Vivado command prompt, run in a scratch directory:

```bat
xvlog -sv "%REPO%\fpga\toy-dac\src\rtl\halfband_up2.v" "%REPO%\fpga\toy-dac\src\sim\halfband_up2_tb.sv"
xelab halfband_up2_tb -s halfband_up2_sim
xsim halfband_up2_sim -R
```

### Analyze an audio file

For a simple vector-in/vector-out model of the three halfband interpolation
stages, use `interpolate` from `scripts/interpolation_filter.py`:

```python
import numpy as np
from interpolation_filter import interpolate

samples = np.array([0.0, 0.5, -0.5, 0.0])
output = interpolate(samples)  # 32 samples, 8 times the input rate
single = interpolate(samples, stages=1)  # 8 samples, 2 times the input rate
unclipped = interpolate(samples, clip=False, stages=3)
```

Running `python scripts\interpolation_filter.py` displays the rail-pattern
example when Matplotlib is installed. Change `stages` in the example to
select the cascade length. Importing the function does not plot.

Run this example with `scripts` on Python's import path, for example from
the `scripts` directory. Input is a one-dimensional vector of finite,
normalized samples in `[-1, 1]`; `+1` is quantized to the positive 32-bit
rail. Each call starts with zero filter history and returns exactly
`2**stages` output samples per input sample. `stages` must be a positive
integer and defaults to three, matching the RTL cascade. Append input zeros
to include the filter tail. The model rounds at each stage; `clip=False`
disables saturation throughout the cascade. It uses floating-point
arithmetic and is not guaranteed bit-exact. It models the halfbands only,
not the preceding fractional ASRC, servo, or DAC.
The three stages add 49 output-sample periods of FIR group delay, without
compensation. Full-scale `-,-,+,+` input can still produce clipped
intersample peaks; use half amplitude to inspect the unclipped waveform.

The Python analyzer runs mono or stereo WAV, FLAC, and other files supported
by libsndfile through a floating-point model of the fractional filter and
three halfbands. Install its dependencies once, then run it from the
repository root:

```bat
python -m pip install -r scripts\requirements-fir-analysis.txt
python scripts\analyze_fir_clipping.py "C:\path\to\music.flac"
python scripts\analyze_fir_clipping.py "C:\path\to\music.flac" --attenuation-db 2
python scripts\analyze_fir_clipping.py "C:\path\to\music.flac" --phase 16
```

Only 44.1 and 48 kHz input files are supported; convert other sample rates
before analysis. Input is decoded without normalization, so the file's
original levels are preserved. Non-finite or out-of-range floating-point
samples are rejected. The model reads the deployed coefficient ROM, uses
the nominal 1:8 ASRC ratio, clamps after each stage, and processes in
blocks; the default block size can be changed with `--block-frames`.

The report lists each channel and stage's output sample count, number and
percentage of samples newly clipped at that stage, and longest consecutive
clipped-output streak. Counts include 84 zero-valued input frames appended
to capture the filter tail, and the zero-history startup transient. The
halfband counts and streaks include both the filtered even samples and the
passthrough odd samples; odd samples cannot be newly clipped at that stage.
A sample previously clipped upstream is not counted again merely for being
at a rail, and counts from different stages must not be added as unique
events. Streaks are measured at each stage's displayed output rate.

This is not bit-exact RTL simulation: arithmetic is floating-point, FIFO
startup/muting and servo drift are not simulated, and the ASRC phase offset
is fixed. `--phase` selects an offset from 0 to 31 in units of 1/256 input
sample; each run then uses the corresponding eight phases, so comparing
offsets can show sensitivity to asynchronous clock phase. Actual servo
operation can move through phases during a track. The model does not cover
the volume control, modulator, or analog output. Very small excursions near
the rails may differ by a few 32-bit LSBs from hardware.

Regression tests (including comparisons with the RTL saturation bench):

```bat
python -m unittest discover -s scripts -p test_analyze_fir_clipping.py -v
python -m unittest discover -s scripts -p test_interpolation_filter.py -v
```

### Input headroom attenuation

CTRL register `0x03` bits 6:5 attenuate the signal before the fractional
ASRC and halfband interpolators: `0` = 0 dB (power-on default and exact
pass-through), `1` = -1 dB, `2` = -2 dB, `3` = -3.2 dB. It applies to I2S
input and to the DDS-through-ASRC diagnostic; ASRC bypass and the
direct DDS path do not pass through the filters and are not attenuated. The
gain is not restored later, so maximum output level drops by the selected
amount. A change takes effect immediately, without a ramp, and may click.
Writing CTRL rewrites every field, so use read-modify-write. The setting is
kept across clock-family switches.

`input_attenuator_tb.v` checks the four gains against a reference model,
rail values, rounding, the clock-domain crossing, and retention across a
pipeline reset. Run it in a Vivado command prompt from the repository root:

```bat
set "REPO=%CD%"
mkdir "%TEMP%\toy-dac-atten"
cd /d "%TEMP%\toy-dac-atten"
xvlog "%REPO%\fpga\toy-dac\src\rtl\input_attenuator.v" "%REPO%\fpga\toy-dac\src\sim\input_attenuator_tb.v"
xelab input_attenuator_tb -s input_attenuator_sim
xsim input_attenuator_sim -R
```

### Return-to-zero output test mode

CTRL register `0x03` bit 7 switches the output pins from normal NRZ coding
to a diagnostic return-to-zero (RZ) coding. The default is `0` (NRZ). In RZ
mode each modulator bit (two sclk periods) drives `P = bit, N = ~bit` for the
first sclk, then holds both legs low for the second. Every bit then has
exactly one pulse on one leg, so each channel has a constant two edges per bit
and the common mode follows a fixed pattern that does not depend on the data.
The differential output is 6 dB lower. Use it to separate edge-timing jitter
(which RZ makes worse, because there are more edges) from data-dependent
edge/ISI errors (which RZ removes). It needs `MODULATOR_RATE_DIV >= 2`.
Mute and reset still force all pins low. Use read-modify-write when changing
it.

`rz_output_tb.sv` simulates the full `top` in DDS mode and checks the pins.
It checks that NRZ is unchanged, that RZ alternates active and all-low
cycles, that the active cycle shows the current modulator bit, and that mute
still works. Run it from a directory that contains copies of the `.mem` files
from `fpga\toy-dac\src` (for example `frac_asrc.mem` and
`volume_gain_q23.mem`), after compiling every RTL file with
`xvlog -sv -i <rtl>` and Vivado's `glbl.v`:

```bat
xvlog -sv -i "%REPO%\fpga\toy-dac\src\rtl" "%REPO%\fpga\toy-dac\src\sim\rz_output_tb.sv"
xelab rz_output_tb glbl -L unisims_ver -L unimacro_ver -s rz_snap
xsim rz_snap -R
```

## Idle-tone investigation

The current coefficient header selects a **fourth-order** CIFB modulator.
`dac_idle_tone_tb.v` uses that header, the two hardware PRNG instances and
seeds, and the hardware divider (`RATE_DIV=2`). Its default clock is
24.576 MHz. It captures one byte per **modulator update**, so analyze its
dumps at 12.288 MHz, not at the fabric-clock frequency.

The parallel variants are:

| Variant | Dither amplitude relative to current hardware |
|---|---|
| 0 | Off |
| 1 | Half |
| 2 | Baseline |

These settings are applied only in the simulation bench. Production
`dac.v` retains its original fixed dither arithmetic and no experimental
parameters. Stronger-dither results below are historical experiments.

### Running

From the repository root in a **Vivado command prompt** (commands below use
Windows Command Prompt syntax), create a separate simulation working directory:

```bat
set "REPO=%CD%"
mkdir "%TEMP%\toy-dac-idle"
cd /d "%TEMP%\toy-dac-idle"
xvlog -sv "%REPO%\fpga\toy-dac\src\rtl\dac.v" "%REPO%\fpga\toy-dac\src\rtl\random.v" "%REPO%\fpga\toy-dac\src\sim\dac_idle_tone_tb.v" -i "%REPO%\fpga\toy-dac\src\rtl"
xelab dac_idle_tone_tb -s idle_sweep
xsim idle_sweep -R
python "%REPO%\scripts\analyze_idle_tones.py" --sample-rate 12288000 --decim 128
```

The Python analysis requires NumPy and SciPy; Matplotlib is needed only for
`--plot`. Existing legacy dumps still default to 108 MHz / 1024, so always
specify the actual dump rate for this bench. Analysis discards FIR startup
and end transients, uses multistage Kaiser FIR decimation with 170 dB design
rejection, and reports integrated 20 Hz-20 kHz power and bin powers
separately. Local spectral peaks are candidates, not proof of tonal behavior.
Noncoherent sine THD/SNR is suppressed to avoid reporting window leakage.

Other runs, in separate working directories or with distinct labels:

```bat
xelab dac_idle_tone_tb -s idle_441 -generic_top "SCLK_HZ=22579200" -generic_top "SAMPLES_PER_RUN=2097152"
xsim idle_441 -R -testplusarg "label=441"
python "%REPO%\scripts\analyze_idle_tones.py" idle_441_v0.bin idle_441_v1.bin idle_441_v2.bin --sample-rate 11289600 --decim 128

xsim idle_sweep -R -testplusarg "dc=1" -testplusarg "label=plus1"
xsim idle_sweep -R -testplusarg "dc=-1" -testplusarg "label=minus1"
xsim idle_sweep -R -testplusarg "sine=1" -testplusarg "label=sine90"
```

The sine stimulus is 1 kHz at 90% digital full scale; this is a stability
check, not a coherent high-dynamic-range distortion measurement.
The bench checks widened state updates for overflow and verifies that the
baseline dither arithmetic is unchanged. A failing
variant's capture is truncated to an empty file, which analysis rejects.
Check the simulator transcript for `PASS` or `Fatal`: XSim can return exit
code zero even after `$fatal`.

Analysis regression tests, from the repository root:

```bat
python -m unittest discover -s scripts -p test_analyze_idle_tones.py -v
```

### Initial simulation results

At 24.576 MHz / 2, after 100,000 settling updates and 4,194,304 captured
updates (341 ms), integrated 20 Hz-20 kHz power was:

| Dither | Integrated power |
|---|---|
| Off | -147.68 dBFS |
| Half | -143.22 dBFS |
| Baseline | -139.51 dBFS |
| Double | -134.40 dBFS |

Quadruple dither overflowed the last integrator at update 3,055.
The other settings remained bounded, including a separate 90%-full-scale
sine test. A 22.5792 MHz / 2 silence run also passed the bounded-state checks.
Neither clock-family test reproduced the measured 1-3 kHz analog cluster.
These are finite captures with one deterministic PRNG/reset sequence, not
a proof that limit cycles cannot occur with other histories or inputs.

Here 0 dBFS means a sine with unit peak at the normalized one-bit output.
The coefficient header's signal gain is approximately 0.5, so these levels
are not directly referenced to the DAC's full-scale analog sine, nor are
they dBV. No production dither default was changed. The next hardware tests
should distinguish switching/reference coupling and ultrasonic
aliasing/demodulation from digital bitstream tones before changing the loop.
