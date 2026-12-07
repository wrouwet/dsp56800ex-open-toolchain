# dsp56800ex-mclib

Motor-control and power-conversion building blocks for the NXP DSP56800EX
core (MC56F83xxx), in fixed point: each function exists as portable C and as
hand-written 56800EX assembly (the `_asm` variant), and the two give the same
bits. The set follows what the vendor libraries offer (NXP RTCESL, TI C2000
DCL / MotorControl SDK / DigitalPower SDK, ST MC SDK; see
[docs/survey.md](docs/survey.md)), written from the published mathematics.

Built and tested with the open toolchain
[dsp56800ex-open-toolchain](https://github.com/wrouwet/dsp56800ex-open-toolchain)
(LLVM-based C compiler, assembler, flasher, debugger; Linux, no vendor IDE).

## Functions

| Function | What it does |
|---|---|
| `mc_clarke`, `mc_clarke_inv` | Clarke transform (amplitude invariant) and inverse |
| `mc_park`, `mc_park_inv` | Park transform and inverse |
| `mc_sincos` | sin and cos of a Q15 angle (1.0 = pi), polynomial, error <= 3.5 LSB |
| `mc_svm` | space-vector modulation, min-max (third-harmonic) injection |
| `mc_pi` | parallel PI controller with anti-windup (clamped Q31 integrator) |
| `mc_iir1` | first-order IIR filter (Q14 coefficients) |
| `mc_ramp` | rate limiter with separate up and down steps |
| `mc_ema` | exponential moving average, Q31 accumulator |

Formats are in [include/mclib.h](include/mclib.h): frac16 is Q15, frac32
Q31; products are exact and sums saturate like the 56800EX's MAC followed
by a saturating move, which is how C and assembly stay bit-exact.

## Cycles per call

MC56F83789 at 100 MHz, code in flash, measured on the board by
`make board-test` (cycles per call including the call and return, the
empty loop subtracted; 256 calls on pseudo-random inputs):

| Function | C (clang -O2) | asm |
|---|---:|---:|
| clarke | 42 | 34 |
| clarke_inv | 59 | 39 |
| park | 66 | 54 |
| park_inv | 74 | 54 |
| sincos | 212 | 147 |
| svm | 431 | 108 |
| pi | 507 | 88 |
| iir1 | 89 | 41 |
| ramp | 49 | 39 |
| ema (sh 4) | 111 | 61 |

All functions: 0 mismatches between C and assembly, and the board's checksum
of the C outputs equals the host build's.

## Accuracy

`make host-test` checks every function against double precision (gcc on the
host):

| Function | worst error |
|---|---|
| clarke | 1.67 LSB |
| clarke_inv | 1.08 LSB |
| park, park_inv | 1.00 LSB |
| sincos | 3.48 LSB |
| svm | 1.87 LSB |
| pi | settles on the setpoint in closed loop with a first-order plant; output and integrator stay within the limits (anti-windup) |
| iir1, ema | within the expected truncation of the fixed-point recursion |

## Building and testing

    make host-test                  # every function against double precision
    make TOOLCHAIN=../dsp56800ex-open-toolchain
    make board-test                 # on an MC56F83000-EVK: C vs asm, checksum, cycles

`make board-test` flashes `build/board_test.bin` with the toolchain's
`dsc-probe`, runs it, reads the console log over the probe and compares the
checksum with the host build.

## Layout

    include/mclib.h        API and formats
    src/c/                 portable C
    src/asm/mclib_dsc.asm  56800EX assembly
    test/host_test.c       accuracy against double precision
    test/board_test.c      C vs asm on the board, cycle counts
    tools/board_run.py     flash, run, read the log, compare
    docs/survey.md         what the vendor libraries provide

## License

MIT, see [LICENSE](LICENSE).
