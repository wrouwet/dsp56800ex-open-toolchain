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
simulator's timing model, which is an estimate: one cycle per instruction
word, the EFPU latencies from the core manual, approximate costs for
branches and calls. There is no DSP56800EF hardware here to measure on;
on the EX, the same model gives about 0.8 of the measured cycles for the
core library's assembly, so read the EF columns as low by about a fifth.
The EX column is measured on the board (soft float, C only).

| Function | What | EF C | EF asm | EX C (soft float) |
|---|---|---:|---:|---:|
| `dsp_dot_f32` | dot product (16 elements) | 207 | 130 | 60608 |
| `dsp_fir_f32` | FIR, 9 taps (per sample) | 262 | 101 | 34154 |
| `dsp_biquad_f32` | biquad cascade, TDF-II, 2 sections (per sample) | 125 | 85 | 37577 |
| `dsp_lpf1_f32` | first-order low-pass | 35 | 35 | 4507 |
| `dsp_pid_f32` | PID, filtered derivative, clamped integrator | 66 | 66 | 16246 |
| `dsp_sincos_f32` | sin and cos, error < 3e-7 | 141 | 139 | 52756 |
| `dsp_atan2_f32` | atan2, error < 3e-7 | 223 | | 70612 |
| `dsp_sqrt_f32` | square root (FSSQRT) | 42 | | 5880 |
| `mc_clarke_f32` | Clarke | 38 | 38 | 4362 |
| `mc_park_f32` | Park | 51 | 53 | 14330 |
| `mc_park_inv_f32` | inverse Park | 51 | 53 | 14314 |
| `mc_svm_f32` | SVM, min-max injection | 90 | 89 | 14062 |
| `mc_pi_f32` | PI with clamped integrator | 46 | 46 | 8197 |
| `mc_ramp_f32` | rate limiter | 49 | | 946 |
| `mc_pll_f32` | angle-tracking PLL | 268 | | 69239 |
| `mc_foc_f32` | FOC current step (Clarke, Park, 2 PI, circle limit, inverse Park, SVM) | 451 | | 126003 |
| `mc_bemf_f32` | back-EMF observer in the estimated dq frame, angle error | 424 | | 120855 |
| `mc_mtpa_f32` | MTPA for an interior PMSM | 75 | 42 | 13446 |
| `mc_fw_f32` | field weakening by the voltage loop | 106 | 85 | 18135 |
| `pc_2p2z_f32` | 2-pole 2-zero compensator | 70 | 70 | 18980 |
| `pc_3p3z_f32` | 3-pole 3-zero compensator | 128 | | 26624 |
| `pc_rms_f32` | running RMS | 78 | | 13604 |
| `pc_pfc_iref_f32` | PFC current reference | 69 | | 28906 |
| `pc_mppt_po_f32` | MPPT, perturb and observe | 108 | | 5109 |

## Building and testing

    make host-test              # every function against double precision (gcc)
    make sim-test               # 56800EF build on the simulator: C vs asm, checksum, cycles
    make CPU=56800ex board-test # the C in soft float on the MC56F83000-EVK: checksum

The target builds need the toolchain (`TOOLCHAIN=`, default `../..` when
this is `libs/flib` inside dsp56800ex-open-toolchain) and its clang
(`LLVM=`). The assembly is assembled with `dsc-as --cpu=56800ef`.
