# dsp56800ex core library

The shared building blocks of the motor control library (mclib) and the power control library (pclib): Clarke / Park transforms, math (sine and cosine, arctangent, division, square root, vector limit), space-vector and three-level modulation, filters (IIR, FIR, notch, moving and exponential averages, sinc3, Goertzel, look-up tables), controllers (PI, PID, PR, repetitive, ADRC, deadbeat, model-predictive, hysteresis), ramps and reference generators, grid PLLs and frequency meters.

Every function exists as portable C and as hand-written 56800EX assembly
(the `_asm` variant), and the two give the same bits. 
The set follows what the vendor libraries offer (NXP RTCESL, TI C2000
DCL / MotorControl SDK / DigitalPower SDK, ST MC SDK; see
[../docs/survey.md](../docs/survey.md)), written from the published
mathematics.

## Functions

| Function | What it does |
|---|---|
| `dsp_clarke`, `dsp_clarke_inv` | Clarke transform (amplitude invariant) and inverse |
| `dsp_park`, `dsp_park_inv` | Park transform and inverse |
| `dsp_sincos` | sin and cos of a Q15 angle (1.0 = pi), polynomial, error <= 3.5 LSB |
| `dsp_svm` | space-vector modulation, min-max (third-harmonic) injection |
| `dsp_npbal` | three-level NPC neutral-point balancing (TI / Infineon 3-level notes): zero-sequence offset from the capacitor voltage difference and the direction of sum sgn(d) i, limited so every phase stays within the duty range |
| `dsp_minpulse` | minimum pulse elimination (ST / NXP / TI PWM drivers): duties below dmin dropped to 0 or widened to dmin (and the same at the top), with the volt-second error carried to the next period so the average duty is kept |
| `dsp_dither` | PWM frequency dithering (spread spectrum): triangular plus pseudo-random (LFSR) period modulation, compare value that keeps the duty cycle |
| `dsp_svm_dpwm` | discontinuous PWM (DPWMMIN, DPWMMAX, 60-degree clamp) and sine PWM |
| `dsp_svm_ovm` | space-vector modulation with overmodulation (minimum phase error): alpha-beta in units of Udc, the vector is shortened to the hexagon, its angle kept; returns the gain applied |
| `dsp_svm3l` | three-level NPC / T-type modulation equal to nearest-three-vector SVM: two zero-sequence offsets for phase-disposition carriers, neutral-point balancing offset within the levels |
| `dsp_pi` | parallel PI controller with anti-windup (clamped Q31 integrator) |
| `dsp_pr` | proportional-resonant controller, frequency adaptive (zero error on a sinusoid; grid inverters) |
| `dsp_rc` | plug-in repetitive controller: internal model of every harmonic of an N-sample period, zero-phase Q filter, phase lead, caller-supplied delay buffer |
| `dsp_iir1` | first-order IIR filter (Q14 coefficients) |
| `dsp_ramp` | rate limiter with separate up and down steps |
| `dsp_framp` | flex ramp (GFLIB_FlexRamp): reaches each new target in n calls, step computed once per target change, steepest step limited |
| `dsp_scurve` | jerk-limited S-curve ramp (ST MC SDK S-curve profiles): acceleration changes by at most j per call and is limited, braking planned from the closed-form stopping distance so the target is reached without overshoot; a target that cannot be met is passed and approached again |
| `dsp_refgen` | reference generator (TI DCL REFGEN): static, sine, square, saw, triangle, pulse and three-phase sine, amplitude ramp, offset |
| `dsp_foldback` | foldback: a limit derated linearly above a threshold (temperature, speed, bus voltage), with a floor |
| `dsp_ema` | exponential moving average, Q31 accumulator |
| `dsp_mavg` | moving average over a 2^n-sample ring buffer |
| `dsp_atan2` | four-quadrant arctangent, CORDIC (16 rotations) |
| `dsp_asin` | arcsine as a Q15 angle, atan2 of x and sqrt(1 - x^2) (acos = 0.5 - asin) |
| `dsp_div` | fractional division x / y, truncated, saturated (hardware DIV) |
| `dsp_lut1d` | 1-D lookup table with linear interpolation (2^n + 1 points) |
| `dsp_lut2d` | 2-D lookup table with bilinear interpolation ((2^ny + 1) x (2^nx + 1) grid; flux, inductance, efficiency maps) |
| `dsp_integ` | trapezoidal integrator, Q31, wrapping (also speed to angle) |
| `dsp_df22`, `dsp_df23` | 2-pole/2-zero and 3-pole/3-zero compensators (direct form I) with output clamp |
| `dsp_pid` | PID with filtered derivative and clamped integrator |
| `dsp_fal` | NLPID nonlinear gain sign(e) abs(e)^alpha with a linear region (TI DCL NLPID), log2 / exp2 tables |
| `dsp_adrc` | linear ADRC for a first-order plant: extended state observer for the total disturbance, bandwidth-parameterised control law, no windup |
| `dsp_sqrt` | square root of a Q31 value |
| `dsp_dqlimit` | dq voltage limit to a circle, d axis first |
| `dsp_dbeat` | deadbeat (predictive) current control of one axis, PWM delay compensated |
| `dsp_mpc` | finite-set model-predictive current control of a two-level inverter: RL + back-EMF model, one sample of delay compensation, the vector of the seven whose predicted current lands closest to the reference |
| `dsp_capmon` | DC-link capacitor health monitor: LMS fit of Ts / C and ESR from the bus voltage step and the capacitor current (trapezoidal charge plus ESR drop) |
| `dsp_ripple` | DC-bus ripple compensation (divides by the bus voltage) |
| `dsp_spll3` | three-phase grid PLL, synchronous reference frame |
| `dsp_spll1` | single-phase grid PLL: SOGI quadrature generator tuned to the PLL's frequency, then SRF PLL |
| `dsp_dsogi` | positive / negative sequence calculation with a dual SOGI (DSOGI-PNSC): balanced input for a PLL on unbalanced grids, unbalance measurement |
| `dsp_fll` | single-phase SOGI-FLL: grid frequency and a filtered in-phase / quadrature pair without a PLL, loop gain normalised by the amplitude |
| `dsp_zcd` | zero-crossing frequency meter: grid frequency and RoCoF per cycle without a PLL, crossing interpolated to 1/16 sample, noise hysteresis |
| `dsp_hcc` | hysteresis (bang-bang) current control with a band that adapts to a target switching frequency: turn-ons counted per window, band moved by the surplus, clamped |
| `dsp_pi2` | two-degree-of-freedom PI (setpoint weighting): proportional on b r - y, integral on r - y, clamped integrator and output as dsp_pi |
| `dsp_pibc` | PI with back-calculation anti-windup: the integrator pulled back by kb times what the output limit cut off |
| `dsp_speedpr` | speed from the capture period (Hall, tachometer): k / period at edges, falls as soon as an edge is late, stall detection |
| `dsp_tj` | power-switch junction temperature: conduction and switching losses from the current through a four-stage Foster network (datasheet Zth) above the heatsink temperature |
| `dsp_notch` | notch-filter coefficients for `dsp_df22` |
| `dsp_anf` | adaptive notch filter (servo resonance suppression, frequency tracking; Nehorai constrained-pole form): a = -2 cos w0 adapted by a gradient step on the notch output |
| `dsp_fir` | FIR filter (GDFLIB_FilterFIR): doubled delay line so the taps never wrap, one MAC per tap with two parallel reads, rounded output |
| `dsp_median` | running median of the last n samples (spike rejection for ADC inputs): the oldest value leaves a sorted copy of the window and the new one is inserted in its place |
| `dsp_goertzel`, `dsp_goertzel_get` | Goertzel single-bin DFT (harmonics, grid impedance, frequency response), Q31 states and coefficients |
| `dsp_sinc` | sinc3 decimation filter for a sigma-delta modulator's bit stream (isolated current and voltage sensing without a hardware filter), 16 bits per call, OSR 16..128 |

Formats are in [../core/include/dsp.h](../core/include/dsp.h): frac16 is
Q15, frac32 Q31; products are exact and sums saturate like the 56800EX's
MAC followed by a saturating move, which is how C and assembly stay
bit-exact.

## Cycles per call

MC56F83789 at 100 MHz, code in flash, measured on the board by
`make board-test` (cycles per call including the call and return, the
empty loop subtracted; 256 calls on pseudo-random inputs):

| Function | C (clang -O2) | asm |
|---|---:|---:|
| clarke | 42 | 34 |
| clarke_inv | 59 | 39 |
| park | 67 | 54 |
| park_inv | 74 | 54 |
| sincos | 184 | 147 |
| svm | 415 | 108 |
| svm_ovm (outside, inside the hexagon) | 542, 535 | 154, 144 |
| svm3l | 443 | 288 |
| npbal | 434 | 191 |
| minpulse | 375 | 194 |
| dither | 145 | 80 |
| svm_dpwm (min, max, 60, sine) | 511, 499, 505, 503 | 184, 184, 194, 176 |
| pi | 495 | 88 |
| pr | 655 | 82 |
| rc | 468 | 169 |
| iir1 | 89 | 41 |
| ramp | 49 | 39 |
| framp | 659 | 600 |
| scurve | 674 | 187 |
| refgen (sine) | 391 | 214 |
| foldback | 39 | 39 |
| ema (sh 4) | 111 | 61 |
| mavg (16 samples) | 60 | 57 |
| atan2 | 792 | 501 |
| asin | 1167 | 808 |
| div | 368 | 96 |
| lut1d (65 points) | 76 | 55 |
| lut2d (33 x 17) | 264 | 125 |
| integ | 46 | 36 |
| df22 | 415 | 65 |
| df23 | 487 | 79 |
| pid | 587 | 93 |
| fal | 228 | 113 |
| adrc | 1488 | 151 |
| sqrt | 149 | 145 |
| dqlimit | 297 | 222 |
| dbeat | 556 | 69 |
| mpc | 831 | 562 |
| capmon | 707 | 115 |
| ripple | 783 | 186 |
| spll3 | 895 | 413 |
| spll1 | 1319 | 467 |
| dsogi | 1104 | 153 |
| fll | 1308 | 349 |
| speedpr | 434 | 125 |
| zcd | 260 | 98 |
| hcc | 463 | 110 |
| pi2 | 563 | 86 |
| pibc | 487 | 88 |
| tj | 1151 | 187 |
| notch (design) | 324 | 218 |
| anf | 683 | 83 |
| fir (16 taps) | 967 | 84 |
| median (5 samples) | 257 | 144 |
| median (15 samples) | 439 | 249 |
| goertzel (per sample) | 252 | 41 |
| sinc (16 bits, new output every call) | 892 | 252 |

All functions measured: 0 mismatches between C and assembly, and the
board's checksum of the C outputs equals the host build's.

## Accuracy

`make host-test` checks every function against double precision (gcc on
the host):

| Function | worst error |
|---|---|
| clarke | 1.67 LSB |
| clarke_inv | 1.08 LSB |
| park, park_inv | 1.00 LSB |
| sincos | 3.48 LSB |
| svm | 1.87 LSB |
| svm_ovm | within 1.44 LSB of the definition inside the hexagon, 2.24 LSB outside; outside, the duties span the full bus and the produced vector keeps the angle within 0.004 degrees |
| svm3l | exact against the definition (300k random inputs); balanced references 0.05 .. 1.15 every 0.5 degree: line voltages unchanged, redundant small vector equal at both ends of the period within 1 LSB (15742 LSB apart without the second offset); a neutral-point offset leaves the line voltages alone |
| capmon | exact against the definition (300 x 1000 random); DC link Ts / C 0.002, ESR 0.05, +-2 LSB noise: estimates 0.00200 and 0.0500 after 20000 samples, ESR doubled: 0.00199 and 0.1000 |
| npbal | exact against the definition (300k random inputs, duty limits 0..32767); averaged NPC inverter (m 0.8, current 0.5 at 0.3 rad lag) with the capacitor difference starting at 0.2 and a 0.02 neutral-point leakage: \|dv\| after 2 s 0.40 without balancing, 0.0055 with gain 4, phases always within the duty range |
| minpulse | exact against the definition (300k random duties and carries, dmin 0..16383); 3-phase sine 0.5 +- 0.49 with dmin 1000: no pulse narrower than dmin, running volt-second error per phase within 500 LSB periods (dmin / 2) where plain snapping drifts by 23176 |
| dither | period, compare, triangle and LFSR exact against the definition (200k calls, random settings); LFSR runs through all 65535 states; +-4 % triangle plus +-2 % random lowers the highest spectral line near the carrier of a 50 % PWM by 9.6 dB |
| svm_dpwm | 1.96 LSB; the clamped phase sits at exactly 0 or 100 % |
| pi | settles on the setpoint in closed loop with a first-order plant; output and integrator stay within the limits (anti-windup) |
| pr | resonance at 200.10 samples per period for 200.08 expected (50 Hz at 10 kHz), amplitude x 1.0001 after 20 periods; closed loop with a first-order plant: steady error 0.0006 at 50 Hz and 0.0004 after a change to 60 Hz (P alone: 0.34); output and states stay within lim |
| rc | exact against the definition (100k random buffers, lengths, leads and states); voltage loop with a first-order plant and a 5th + 7th + 11th harmonic disturbance (200 samples per period): RMS error 0.0035 after 100 periods against 0.22 with P only (63x lower) |
| iir1, ema | within the expected truncation of the fixed-point recursion |
| mavg | exact (floor of the window mean) |
| atan2 | 0.82 LSB |
| asin | 1.07 LSB against asin over every input (acos = 16384 - asin) |
| div | exact against trunc(x 2^15 / y) with saturation: every x for 600 divisors (all small ones, the edges) and 10^7 random pairs; under 1 LSB from x / y |
| lut1d | exact against the definition (n 0..8, random tables); a 257-point sine table within 3.44 LSB of sin() |
| lut2d | within 1.996 LSB of exact bilinear interpolation of the table (random full-range tables, 4 grid sizes; below 2 by construction: three floors); a 33 x 17 map of sin x cos y within 157.9 LSB, its grid's own interpolation error |
| integ | within 0.98 LSB of the trapezoid in double; wraps as an angle integrator |
| df22, df23 | 1 LSB against the same recursion in double |
| sqrt, ripple | exact (floor), every input tried |
| fal | within 2.80 LSB of abs(e)^alpha for every e (alpha 0.25 .. 1); linear region exact; a 3 LSB step at delta |
| adrc | exact against the definition (100k random states); simulated plant with 20 % gain error and u clamped to +-0.15: reference steps without overshoot, final error below 3 LSB; a load disturbance is rejected back within 0.002 in 224 samples |
| dbeat | simulated RL load with back EMF and a one-sample PWM delay: on the reference exactly 2 samples after each step (within 1.5 LSB); with the inductance overestimated 1.3x it overshoots and settles in 12 samples, with 2.2x it oscillates, as predicted |
| mpc | exact against the definition (300k random inputs and states); RL load with a rotating back EMF and the vector applied one sample late: rms current error 0.0207 against a reference of 0.5 (vector step 0.033), prediction within 3.2 LSB of the plant, 1.13 switchings per sample |
| speedpr | exact (trunc(k / period)) at every edge; between edges never above k / elapsed time; a train slowing to a stop: each of the 11 periods over 32767 ticks flags a stall and the next edge restarts from 0 |
| zcd | 50.3 Hz at 10 kHz: f within 4.7 LSB (bound 5.1 from the 1/16-sample interpolation); one crossing per cycle with noise 0.02 and hysteresis 0.03; mean RoCoF 12.87 LSB per cycle on a 2 Hz/s ramp (13.11 expected); f falls to 0 2047 samples after the signal stops |
| hcc | exact against the definition (300k random); half bridge into R-L with back EMF at 200 kHz, target 10 kHz: 10050 / 10000 / 10050 Hz for the base plant, twice the inductance and 1.5 times the bus voltage (bands 0.040 / 0.020 / 0.060), where a fixed band of 0.02 gives 17750 / 9900 / 24400 Hz |
| pi2 | exact against the definition (300k random); first-order plant, setpoint step: overshoot 19.0 / 13.7 / 5.5 % for b = 1 / 0.6 / 0.3, the same load-step IAE 3.46 for all three |
| pibc | exact against the definition (300k random); first-order plant with output limits: a step that saturates on the way up overshoots 11.1 % without anti-windup, 3.0 % with back-calculation (dsp_pi clamping 3.2 %); after an unreachable set point it recovers in 123 calls against 130, but undershoots more than clamping (0.119 against 0.039) when kp e alone exceeds the limit |
| tj | exact against the definition (300k random inputs and states); 4-stage network (tau 5 ms .. 3 s at 1 kHz), 20 random current steps: within 5.6 LSB of the network in double; steady state 21148 for 21152.2 (one floor per stage) |
| framp | exact against the definition (300k random inputs and states); a step reached in exactly n = 1000 calls, in 1844 = ceil(d / imax) with the step limited, and n calls after a target change half way. Cycles: target changing on every call, so each call divides (32 bits by 16) |
| scurve | exact against the definition (300k random consistent states, braking distance from its closed form); a step 0 to 0.9 from rest with nmax 100, j 20000 lands after 1066 calls, the ideal dv / amax + nmax, with no overshoot, every acceleration change within j (the landing within 2 j) and max acceleration nmax j; a target reversed half way settles after 1022 calls and one moved just ahead of the fast state after 209, with the same jerk bound |
| refgen | exact against the definition (300k random, every mode); sine ramping to 0.8 at 40 LSB per call reaches it after 656 calls, frequency and peak (26213 for 26214) as set; three-phase outputs sum to within 8 LSB |
| foldback | 0 mismatches against the definition for every x (4 slopes, including the full-range ones); a 32767 to 0 derating over 20000 .. 26000 gives 6 at 25999, 0 at 26000 |
| notch | coefficients within 3.21 LSB (the cosine's error); w0 0.1, r 0.95: gain 0.0011 at w0, 1.05 at 0.5 |
| anf | exact against the definition (300k random inputs and states); tone 0.5 at 0.05 cycles per sample with +-0.03 noise, rho 0.95, mu 2000, from a = 0: a within 0.087 % of -2 cos w0 after 20000 samples, within 0.003 % 4000 samples after a step to 0.08, tone left in the output 0.07 % |
| fir | exact against a plain ring buffer (400 random filters of 1..16 taps, 500 samples each); 31-tap windowed-sinc lowpass: -0.013 dB at 0.02 fs, -64.3 dB at 0.3 fs |
| median | exact against a sort of the window every sample (400 random windows of 1..31 samples, 800 samples each, runs of equal values and the extremes); a 0.5 sine with full-scale single spikes and spike pairs, 5 samples: no spike passes (error 0.031, the sine's slope over the two ranks a pair shifts the pick) |
| goertzel | within 0.48 LSB of the exact DFT (N = 200, bin 3, with a harmonic, offset and noise); amplitude 0.69993 for 0.7, phase within 0.0006 rad. A Q15 coefficient was 0.017 rad off (the resonance moves with the rounding of cos w), hence Q31 |
| sinc | exact against the direct convolution with the sinc^3 impulse response (10324 outputs, ndec 1..8, random streams of three densities and all ones through the integrators' wrap); sine of 0.7 through a second-order sigma-delta modulator at OSR 64: error 3.5 LSB rms, 19.3 LSB max (includes the 2.8 LSB droop of sinc^3 at fs / 200) |
| spll1 | static phase error 0.02-0.03 degrees; locks to a 52 Hz input from 50 Hz nominal within 0.20 degrees, w within 0.8 LSB, also after a 60 degree phase jump; 0.24 degrees with 5 % third harmonic |
| dsogi | exact against the definition (100k random states); unbalanced grid (0.6 positive, 0.2 negative sequence): both sequences within 13 LSB after 3 cycles; 10 % negative-sequence 5th harmonic leaks through by about 12 % of its amplitude (the SOGI's band-pass with k = sqrt 2) |
| fll | exact against the definition (300k random inputs and states); 10 kHz, g 1024, sh 8: 50 -> 52 Hz within 2 LSB of w (0.3 Hz) after 0.8 cycles, then within 0.8 LSB; 52 -> 48 Hz after 1.1 cycles; amplitude 0.1 at 52 Hz after 2.4 cycles, within 1.2 LSB |
| spll3 | locks to 0.008 degrees; frequency within 2.2 LSB, also after a 60 degree phase jump |

## Building and testing

This directory is meant to live at `libs/core` inside
[dsp56800ex-open-toolchain](https://github.com/wrouwet/dsp56800ex-open-toolchain);
elsewhere, pass `TOOLCHAIN=` (the toolchain checkout).

    make host-test                  # every function against double precision
    make                            # build/board_test.bin
    make board-test                 # on an MC56F83000-EVK: C vs asm, checksum, cycles
    make sim-test                   # the same on the instruction-set simulator (cycles estimated)

`make board-test` flashes `build/board_test.bin` with the toolchain's
`dsc-probe`, runs it, reads the console log over the probe and compares the
checksum with the host build.

## Layout

    include/dsp.h         API
    src/c/                 portable C
    src/asm/dsp_dsc.asm    56800EX assembly
    test/host_test.c       accuracy against double precision
    test/board_test.c      C vs asm on the board, cycle counts

## License

MIT, see [../LICENSE](../LICENSE).
