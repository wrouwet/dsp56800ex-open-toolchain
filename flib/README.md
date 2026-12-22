# flib: single-precision kernels for the DSP56800EF

Floating-point versions of the building blocks in core, mclib and pclib,
for the DSP56800EF core (MC56F80xxx), whose floating-point unit (EFPU)
does single-precision arithmetic in hardware. Portable C, plus EFPU
assembly (the `_asm` functions) for the kernels where hand-scheduling
pays. API in [include/flib.h](include/flib.h).

The C compiles for any core. With `-mcpu=56800ef` the toolchain's clang
puts float arithmetic on the EFPU; on the DSP56800EX it runs in soft
float (correct, but some 250 times slower: see below).

## Contents

[include/flib.h](include/flib.h) holds the original kernels (the table
below) and includes the rest; the function sets follow what the other
DSC and MCU vendors ship (TI C2000 DCL / FPU / DigitalPower, Arm
CMSIS-DSP, NXP RTCESL, ST MC SDK, Microchip: see
[../docs/flib-roadmap.md](../docs/flib-roadmap.md)), written from the
algorithms, not from their code.

| Header | Contents |
|---|---|
| [flib_vector.h](include/flib_vector.h) | vector arithmetic, statistics (sum, mean, power, RMS, variance, min / max with index), complex vectors |
| [flib_filter.h](include/flib_filter.h) | FIR decimate / interpolate, biquad DF1, RBJ biquad design, NLMS, convolution, correlation, moving average, median 3 / 5, IIR1, DC blocker, sliding DFT |
| [flib_transform.h](include/flib_transform.h) | complex and real FFT (radix 4, up to 4096), bit reversal, windows, power spectrum |
| [flib_matrix.h](include/flib_matrix.h) | matrix arithmetic, small and Gauss-Jordan inverses, Cholesky, LDL^T, triangular and SPD solves, quaternions |
| [flib_util.h](include/flib_util.h) | lookup tables (1D, periodic, piecewise linear, 2D), cubic spline, Horner, limits, hysteresis, deadband, integrator, ramps (dynamic, flex, jerk-limited) |
| [flib_ctrl.h](include/flib_ctrl.h) | PI and PID variants (series, back-calculation, PI2, 2-DOF, NLPID, beta-I-P), DF11, lead-lag, PR, ADRC, reference generator, state space |
| [flib_motor.h](include/flib_motor.h) | inverse Clarke, decoupling, DC-bus ripple elimination, circle limitation, SVM variants, dead time, current reconstruction, observers (angle tracking, BEMF, flux, ACIM rotor flux, MRAS, Luenberger), V/f, encoder speed, torque, MTPV |
| [flib_power.h](include/flib_power.h) | SOGI and PLLs (SOGI, SRF, notch), DSOGI, power meter, THD, droop, virtual synchronous generator, MPPT, anti-islanding |
| [flib_fastmath.h](include/flib_fastmath.h) | fast exp / log / pow / tanh / sigmoid / tan / atan / asin / acos / hypot, reciprocal, inverse square root, vector exp / log / sin / cos (errors measured and stated per function) |
| [flib_misc.h](include/flib_misc.h) | MSE, entropy, KL, logsumexp, weighted mean, sort, median, distances, autocorrelation, Levinson-Durbin, FIR / IIR lattices, sparse FIR, Kalman filters, Q15 / Q31 conversions |
| [flib_design.h](include/flib_design.h) | Kaiser / Tukey / Gaussian windows, windowed-sinc FIR design, DCT-II and inverse, least squares, Smith predictor, frequency meter |

## Bit-exactness

Every result is the same bit pattern from:

- the C on the host (gcc, x86-64 SSE),
- the C on the 56800EX (soft float, measured on the MC56F83000-EVK),
- the C and the assembly on the 56800EF (instruction-set simulator).

That holds because all three round like IEEE single precision (round to
nearest even) and the C fixes the order of operations (a `*` followed by
`+` is two roundings everywhere; the EFPU's FSMADD rounds the product
first too). The EFPU differs from IEEE only where IEEE would produce
infinities, NaNs or denormals (it gives +-FLT_MAX or 0 instead): keep
values in the normal range. Minimum and maximum (and so the clamps) use
FSMAX / FSMIN on the EF and compares elsewhere, which differ only in the
sign of a zero result when +0 and -0 meet.

The test (`test/board_test.c`) checks all of this with one checksum of
every output's bits: the host build prints it, the board and simulator
runs must print the same, and on the EF every `_asm` function is compared
with its C bit for bit.

## Functions

Cycles per call (call and return included). EF numbers come from the
simulator's timing model, which is an estimate: costs per instruction,
multi-word instruction, taken branch and memory operand fitted to the EX
board running from flash (docs/simulator.md of the toolchain), plus the
EFPU latencies from the core manual. There is no DSP56800EF hardware
here to measure on; on the EX, the model is within -20 % / +18 % of the
measured cycles for 8 in 10 of the integer kernels (median 0.97). The EX
column is measured on the board (soft float, C only), with the toolchain's
soft-float routines (runtime/build/crt_*.s) compiled by the current
compiler: built by an early one they made it 2 to 4.6 times slower.

| Function | What | EF C | EF asm | EX C (soft float) |
|---|---|---:|---:|---:|
| `dsp_dot_f32` | dot product (16 elements) | 183 | 183 | 13304 |
| `dsp_fir_f32` | FIR, 9 taps (per sample) | 216 | 134 | 7092 |
| `dsp_biquad_f32` | biquad cascade, TDF-II, 2 sections (per sample) | 203 | 120 | 7341 |
| `dsp_lpf1_f32` | first-order low-pass | 44 | 44 | 1462 |
| `dsp_goertzel_f32` | Goertzel, power of one bin (per sample) | 16 | 16 | 1422 |
| `dsp_lms_f32` | LMS adaptive FIR, 8 taps | 381 | 329 | 14268 |
| `dsp_pid_f32` | PID, filtered derivative, clamped integrator | 105 | 106 | 4377 |
| `dsp_sincos_f32` | sin and cos, error < 3e-7 | 192 | 193 | 10470 |
| `dsp_atan2_f32` | atan2, error < 3e-7 | 280 | 241 | 10061 |
| `dsp_sincos_crd_f32` | sin and cos on the CORDIC engine, error < 5e-7 | 1153 | 130 | 3111 |
| `dsp_atan2_crd_f32` | atan2 and magnitude on the CORDIC engine, error < 5e-7 | 1370 | 206 | 4133 |
| `dsp_sqrt_f32` | square root (FSSQRT) | 47 |  | 5776 |
| `mc_clarke_f32` | Clarke | 49 | 50 | 1369 |
| `mc_park_f32` | Park | 76 | 80 | 2301 |
| `mc_park_inv_f32` | inverse Park | 76 | 80 | 2292 |
| `mc_svm_f32` | SVM, min-max injection | 137 | 138 | 5974 |
| `mc_pi_f32` | PI with clamped integrator | 68 | 68 | 2187 |
| `mc_ramp_f32` | rate limiter | 58 |  | 926 |
| `mc_pll_f32` | angle-tracking PLL | 349 | 307 | 14860 |
| `mc_foc_f32` | FOC current step (Clarke, Park, 2 PI, circle limit, inverse Park, SVM) | 645 |  | 31226 |
| `mc_bemf_f32` | back-EMF observer in the estimated dq frame, angle error | 520 | 455 | 21458 |
| `mc_smo_f32` | sliding-mode observer, rotor angle | 546 | 527 | 20854 |
| `mc_fid_f32` | friction identification, LMS fit of Coulomb plus viscous | 95 |  | 3511 |
| `mc_therm_f32` | two-node motor thermal model (winding and frame), over-temperature trip | 180 |  | 9167 |
| `mc_mtpa_f32` | MTPA for an interior PMSM | 95 | 50 | 7424 |
| `mc_fw_f32` | field weakening by the voltage loop | 151 | 123 | 9272 |
| `pc_2p2z_f32` | 2-pole 2-zero compensator | 112 | 113 | 3945 |
| `pc_3p3z_f32` | 3-pole 3-zero compensator | 158 | 148 | 5631 |
| `pc_rms_f32` | running RMS | 91 | 64 | 7520 |
| `pc_pfc_iref_f32` | PFC current reference | 78 |  | 1183 |
| `pc_mppt_po_f32` | MPPT, perturb and observe | 146 | 124 | 2108 |
| `pc_avp_f32` | adaptive voltage positioning (load line), slew-limited | 102 |  | 3905 |
| `pc_sfra_f32` | frequency response analyzer, per sample (rotating phasor, no sine evaluation) | 185 |  | 8312 |

The later batches (the headers above), with the same columns. A label
"x / y" times two functions, both C; "per call" rows are a whole
transform, sort or matrix operation, the rest per call of a single-sample
or 16-element function as stated. Every row's outputs are in the
checksum, so the C (EF), the asm (EF) and the soft-float C (EX) give the
same bits.

| Function | What | EF C | EF asm | EX C (soft float) |
|---|---|---:|---:|---:|
| vadd (16) | vector add, 16 elements | 269 | 241 | 8744 |
| vsub (16) | vector subtract, 16 | 269 | 241 | 9281 |
| vmul (16) | vector multiply, 16 | 269 | 241 | 4669 |
| vscale (16) | scale by a constant, 16 | 193 | 193 | 4616 |
| voffset (16) | add a constant, 16 | 193 |  | 9108 |
| vaxpy (16) | a x + y, 16 | 242 | 242 | 13808 |
| vabs / vneg (16) | absolute value / negate, 16 | 187 / 187 | | 106 / 0 |
| vclip (16) | clip to a range, 16 | 246 | 246 | 2937 |
| vfill / vcopy | fill / copy, 16 | 94 / 140 | | 72 / 0 |
| vsum (16) | sum, 16 | 131 | 132 | 8285 |
| vpower (16) | sum of squares, 16 | 131 | 132 | 13296 |
| vmean (16) | mean, 16 | 155 |  | 8744 |
| vrms (16) | RMS, 16 | 199 |  | 19584 |
| vvar (16) | variance, 16 | 337 |  | 31656 |
| vstd (16) | standard deviation, 16 | 380 |  | 37556 |
| vmax (16) | maximum with index, 16 | 401 | 227 | 2961 |
| vmin / vabsmax | minimum / largest magnitude with index, 16 | 387 / 453 | | 3368 / 0 |
| cmagsq (16) | complex squared magnitude, 16 | 298 | 282 | 17160 |
| cmag (16) | complex magnitude, 16 | 1270 |  | 109724 |
| cmul (16) | complex multiply, 16 | 587 | 572 | 35692 |
| cmulconj / cdot | complex conjugate multiply / dot product, 16 | 586 / 527 | | 35228 / 0 |
| firdec 12/4 | FIR decimator, 12 taps, by 4 (per output) | 744 |  | 10195 |
| firint 12/3 | FIR interpolator, 12 taps, by 3 (per output) | 155 |  | 2982 |
| biquad1 2 (/smp) | biquad DF1, 2 sections (per sample) | 219 | 147 | 7399 |
| bq design | RBJ biquad design (peaking) | 663 |  | 25094 |
| conv 32x16 | convolution 32 x 16 (47 outputs, per call) | 17472 | 6272 | 427840 |
| corr 32x16 | correlation 32 x 16 (per call) | 14400 | | 422080 |
| nlms (8 taps) | NLMS, 8 taps (per sample) | 422 |  | 21262 |
| mavg 12 | moving average, 12 (per sample) | 125 |  | 1931 |
| median3 / 5 | median of 3 / of 5 | 51 / 103 | | 400 / 0 |
| iir1 / dcblock | first-order IIR / DC blocker | 69 / 50 | | 2001 / 0 |
| sdft | sliding DFT bin (per sample) | 108 |  | 3381 |
| exp | fast exp | 220 |  | 8890 |
| exp2 | fast exp2 | 188 |  | 6786 |
| log | fast log | 151 |  | 5965 |
| log2 | fast log2 | 152 |  | 6284 |
| log10 | fast log10 | 164 |  | 6970 |
| tanh | fast tanh | 236 |  | 9456 |
| sigmoid | sigmoid | 263 |  | 10030 |
| inv | reciprocal | 37 | 37 | 476 |
| isqrt | inverse square root | 81 |  | 3467 |
| tan | fast tan | 243 |  | 9995 |
| atan | fast atan | 155 |  | 5876 |
| asin | fast asin | 216 |  | 6860 |
| acos | fast acos | 236 |  | 7810 |
| pow / hypot | fast pow / hypot | 430 / 73 | | 19415 / 0 |
| vexp / vsin (16) | vector exp / sin, 16 | 3163 / 3440 | | 144640 / 0 |
| cfft 256 | complex FFT, 256 points (per call) | 96704 | 42816 | 1900608 |
| bitrev 256 | bit reversal, 256 points (per call) | 16128 | 7104 | 12544 |
| rfft 256 | real FFT, 256 points (per call) | 53952 | 26304 | 1272384 |
| window hann 64 | Hann window, 64 points (per call) | 21376 | | 867904 |
| mat mult 6x6 | matrix multiply 6 x 6 (per call) | 3968 | 2816 | 173824 |
| mat inv 6x6 | Gauss-Jordan inverse 6 x 6 (per call) | 11008 | | 292800 |
| chol / spd 6x6 | Cholesky / SPD solve 6 x 6 (per call) | 2880 / 5312 | | 75712 / 0 |
| mat inv3 | 3 x 3 inverse | 389 | 389 | 14699 |
| quat mul / rot | quaternion multiply / rotate a vector | 174 / 272 | | 10168 / 0 |
| lut1 / lut2 | 1D / bilinear 2D table | 121 / 272 | | 3505 / 0 |
| pwl / spline 10 | piecewise linear / cubic spline, 10 points | 331 / 464 | | 3844 / 0 |
| integ / sramp | integrator / jerk-limited ramp | 73 / 143 | | 1931 / 0 |
| pis / pid2 | PI series / 2-DOF PID | 93 / 159 | | 2640 / 0 |
| nlpid / adrc | nonlinear PID / ADRC | 1581 / 179 | | 62972 / 0 |
| pr / ss2 | PR controller / state space n = 2 | 97 / 260 | | 3710 / 0 |
| bemfab / fluxobs | BEMF observer alpha-beta / flux observer | 599 / 569 | | 20874 / 0 |
| mras / ato | ACIM MRAS / angle tracking observer | 384 / 332 | | 17196 / 0 |
| dpwm / circlim | DPWM / circle limitation | 132 / 185 | | 4943 / 0 |
| spll1 / spll3 | SOGI-PLL / SRF-PLL | 630 / 445 | | 28653 / 0 |
| spllnotch / dsogi | notch SPLL / DSOGI | 459 / 297 | | 18508 / 0 |
| thd / pmeter 64 | THD (5 harmonics) / power meter, 64 samples (per call) | 9280 / 1344 | | 735872 / 0 |
| sort 64 | sort, 64 (per call) | 61568 | | 234944 |
| kf1 / kfcv | Kalman scalar / constant velocity | 89 / 196 | | 3857 / 0 |
| firlat / iirlat 3 | FIR / IIR lattice, order 3 | 107 / 300 | | 5190 / 0 |
| smith / freqm | Smith predictor / frequency meter | 208 / 82 | | 5856 / 0 |
| dct2 16 | DCT-II, 16 points (per call) | 9664 | | 223936 |

The `_crd` kernels use the EF's CORDIC engine (one 24-iteration run in
Q5.27). Their C is the engine's algorithm in integer arithmetic, as the
toolchain's simulator models it, so the C and the assembly agree bit for
bit on the simulator; the engine's internal rounding isn't documented,
so on EF silicon the asm's last bits may differ from the C. The C has a
use of its own on the EX: integer only, it is 4.6 times faster than the
soft-float polynomial sin/cos. atan2 also returns the magnitude
sqrt(x^2 + y^2), which an observer would otherwise get from FSSQRT.

Without an asm entry: sqrt is one FSSQRT already; the ramp, the PFC
reference, the frequency response analyzer, friction identification,
the thermal model, the load line and the FOC step compile to EFPU
code that hand-writing doesn't beat (the FOC step is built from the
other kernels).

## Building and testing

    make host-test              # every function against double precision (gcc)
    make sim-test               # 56800EF build on the simulator: C vs asm, checksum, cycles
    make CPU=56800ex board-test # the C in soft float on the MC56F83000-EVK: checksum

The target builds need the toolchain (`TOOLCHAIN=`, default `../..` when
this is `libs/flib` inside dsp56800ex-open-toolchain) and its clang
(`LLVM=`). The assembly is assembled with `dsc-as --cpu=56800ef`.
