# flib: single-precision kernels for the DSP56800EF

Floating-point versions of the building blocks in core, mclib and pclib,
for the DSP56800EF core (MC56F80xxx), whose floating-point unit (EFPU)
does single-precision arithmetic in hardware. Portable C, plus EFPU
assembly (the `_asm` functions) for the kernels where hand-scheduling
pays. API in [include/flib.h](include/flib.h).

The C compiles for any core. With `-mcpu=56800ef` the toolchain's clang
puts float arithmetic on the EFPU; on the DSP56800EX it runs in soft
float (correct, but some 250 times slower: see below).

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
column is measured on the board (soft float, C only).

| Function | What | EF C | EF asm | EX C (soft float) |
|---|---|---:|---:|---:|
| `dsp_dot_f32` | dot product (16 elements) | 183 | 183 | 60588 |
| `dsp_fir_f32` | FIR, 9 taps (per sample) | 324 | 134 | 34091 |
| `dsp_biquad_f32` | biquad cascade, TDF-II, 2 sections (per sample) | 218 | 120 | 37552 |
| `dsp_lpf1_f32` | first-order low-pass | 44 | 44 | 4471 |
| `dsp_goertzel_f32` | Goertzel, power of one bin (per sample) | 16 | 16 | 4600 |
| `dsp_lms_f32` | LMS adaptive FIR, 8 taps | 512 | 329 | 65235 |
| `dsp_pid_f32` | PID, filtered derivative, clamped integrator | 105 | 106 | 16333 |
| `dsp_sincos_f32` | sin and cos, error < 3e-7 | 192 | 193 | 52640 |
| `dsp_atan2_f32` | atan2, error < 3e-7 | 323 | 241 | 70539 |
| `dsp_sincos_crd_f32` | sin and cos on the CORDIC engine, error < 5e-7 | 1153 | 130 | 11485 |
| `dsp_atan2_crd_f32` | atan2 and magnitude on the CORDIC engine, error < 5e-7 | 1370 | 206 | 22911 |
| `dsp_sqrt_f32` | square root (FSSQRT) | 44 |  | 5880 |
| `mc_clarke_f32` | Clarke | 49 | 50 | 4340 |
| `mc_park_f32` | Park | 76 | 80 | 14352 |
| `mc_park_inv_f32` | inverse Park | 76 | 80 | 14336 |
| `mc_svm_f32` | SVM, min-max injection | 137 | 138 | 13856 |
| `mc_pi_f32` | PI with clamped integrator | 68 | 68 | 8158 |
| `mc_ramp_f32` | rate limiter | 58 |  | 926 |
| `mc_pll_f32` | angle-tracking PLL | 349 | 307 | 69170 |
| `mc_foc_f32` | FOC current step (Clarke, Park, 2 PI, circle limit, inverse Park, SVM) | 645 |  | 125636 |
| `mc_bemf_f32` | back-EMF observer in the estimated dq frame, angle error | 566 | 455 | 120877 |
| `mc_smo_f32` | sliding-mode observer, rotor angle | 590 | 527 | 149091 |
| `mc_fid_f32` | friction identification, LMS fit of Coulomb plus viscous | 95 |  | 14858 |
| `mc_therm_f32` | two-node motor thermal model (winding and frame), over-temperature trip | 180 |  | 44951 |
| `mc_mtpa_f32` | MTPA for an interior PMSM | 92 | 50 | 13596 |
| `mc_fw_f32` | field weakening by the voltage loop | 148 | 123 | 18265 |
| `pc_2p2z_f32` | 2-pole 2-zero compensator | 112 | 113 | 18921 |
| `pc_3p3z_f32` | 3-pole 3-zero compensator | 158 | 148 | 26575 |
| `pc_rms_f32` | running RMS | 88 | 64 | 13581 |
| `pc_pfc_iref_f32` | PFC current reference | 78 |  | 28957 |
| `pc_mppt_po_f32` | MPPT, perturb and observe | 149 | 124 | 5109 |
| `pc_avp_f32` | adaptive voltage positioning (load line), slew-limited | 102 |  | 9987 |
| `pc_sfra_f32` | frequency response analyzer, per sample (rotating phasor, no sine evaluation) | 185 |  | 48166 |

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
