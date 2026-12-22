# Benchmarks on the board

    bench/run.py                     # everything: timer, CoreMark, Dhrystone, DSP
    bench/run.py timer               # clock and cycle-counter check
    bench/run.py coremark            # CoreMark at -O2 (quick: 300 iterations)
    bench/run.py coremark --full     # CoreMark's own >10 s calibrated run
    bench/run.py dhrystone           # Dhrystone 2.1
    bench/run.py dsp coremark --opt=-Os  # other flags (note the =)
    bench/run.py float               # single-precision kernels (see below)

When several benchmarks run, `run.py` ends with a summary of all of them
(cycles per tap/MAC/sample for the DSP kernels, CoreMark/MHz, DMIPS/MHz).

`run.py` builds each program with clang and dsc-as, flashes it, resets the
chip into debug mode and lets it run. Programs print through `printf()` to
the UART and to a RAM log, and return from `main()`, where crt0's DEBUGHLT
stops the core. The host only polls the halt status meanwhile: halting the
core to read memory would let the timer run on and spoil the timing.

## How time is measured

`board.c` sets the clock and a cycle counter:

- 48 MHz RC / 6 = 8 MHz, PLL x50 = 400 MHz, core and bus clock 100 MHz
  (the maximum). Flash runs at 25 MHz.
- Quad timer A channels 0 and 1, cascaded, count the bus clock: a 32-bit
  counter of core cycles, wrapping after 42.9 s.

`bench/run.py timer` checks both. It counts cycles for straight-line NOPs
and a simple loop, then times two runs that spin 1 s and 6 s by the counter
against the host's clock. The boot ROM's delay after reset cancels out of
the difference. Result: the counter runs at 100.0 MHz by the host's clock.

    1000 nops: 1506 cycles
    10000 iterations of a volatile counter loop: 170056 cycles

Straight-line code from flash takes about 1.5 cycles per instruction word.
The flash (25 MHz, with a small cache and prefetch) can't deliver one word
per cycle. Loops that fit in the cache run faster than that, and code
copied to RAM would too.

Reading the counter: `cycles()` reads channel 0's counter first; that read
copies channel 1 into its hold register at the same instant, so reading the
hold next gives a consistent 32-bit value. Every timer register is written
explicitly in `board_init()`: one control register (CSCTRL) read 0x211 after
reset, which reloaded the counter on every compare.

Using it:

- DSP kernels (`dsp/dsp.c`): `TIME(stmt, 10, c)` reads `cycles()`, runs the
  kernel 10 times and divides the difference by 10. An empty asm with a
  memory clobber in that loop keeps the compiler from computing a pure kernel
  (`dot`) once for all repetitions. Per-tap and per-MAC figures are that
  count divided by the work. Each kernel prints a checksum of its output,
  which must match a host build of the same source.
- CoreMark (`coremark/core_portme.c`): `start_time()` and `stop_time()` read
  `cycles()`; the score is iterations / (ticks / 100 000 000), and only runs
  that print "Correct operation validated" are quoted.

Getting the results out without disturbing the timing: `run.py` flashes the
program, resets the chip into debug mode and starts it, then only polls
whether the core has halted (halting it would stop the core while the timer
runs on). `main` returns, crt0 executes DEBUGHLT, and `run.py` reads the
program's `printf` output from a RAM buffer (`bench_log`) through the probe;
the same text goes to the UART.

Caveats: the figures include one `cycles()` pair and the repetition loop
(small next to the kernels; `run.py timer` prints the empty pair); code runs
from flash, so wait states are part of every figure; interrupts are masked
(crt0), so nothing else runs during a measurement.

## CoreMark

CoreMark is fetched from github.com/eembc/coremark at a fixed commit into
`../coremark` (next to the repo) and isn't modified. Only the port layer
(`coremark/core_portme.c`, `core_portme.h`) is ours: the cycle counter as
the timer, static memory, 16-bit `int` types, no floating point. A run
calibrates itself to more than 10 s, and CoreMark checks its own results
("Correct operation validated"). That is what `--full` runs (about 35 s at
-O2). By default `run.py` sets 300 iterations (about 8 s on the board):
CoreMark then reports an error for running under 10 s, so `run.py` checks
the list, matrix and state CRCs against the known values for the
performance-run data instead and reports "CRCs correct, quick run". The
score of a quick run is within noise of the full run; quote full runs.

Results, clang 23.1.6 with the DSC backend, 100 MHz, code from flash (2K
performance run; code size is the whole program including the runtime):

| Flags | CoreMark | CoreMark/MHz | Code (words) |
|-------|---------:|-------------:|-------------:|
| -O1   | 71.80    | 0.718        | 7023         |
| -O2   | 82.21    | 0.822        | 6910         |
| -O3   | 82.71    | 0.827        | 7090         |
| -Os   | 68.44    | 0.684        | 5803         |

With the loop work of docs/compiler-notes.md (address registers, MAC,
hardware loops, immediates) and multiplies whose operands are kept in
A, B and C (so that `IMPY32` needs no saved registers), -O2 gave
104.46 = 1.045 CoreMark/MHz (6341 words), validated; -O3 1.051 (6486
words) and -Os 0.806 (5361 words). With Tcc, CLB, IMAC32 and byte
post-increment (docs/compiler-notes.md, "Other instructions"), full runs
give -O2 1.042, -O3 1.050 and -Os 0.792 CoreMark/MHz, all validated: the
same within the 1-2.5 % that code placement in flash moves CoreMark. With
the delay slots and X:(Rn+N) table lookups: -O2 1.045, -O3 1.047, -Os
0.796.

These aren't published CoreMark scores: the CoreMark rules ask for a
report in a set format. Some lines of CoreMark's own output (Total time,
Iterations/Sec) show wrong values, because CoreMark prints 32-bit numbers
with `%d` and `int` is 16 bits here. `run.py` computes the score from the
iteration count and the cycle count, which are printed correctly.

## Dhrystone

Dhrystone 2.1 (`dhry.h`, `dhry_1.c`, `dhry_2.c`) is fetched unchanged from
github.com/sifive/benchmark-dhrystone at a fixed commit into
`../dhrystone`. The two files are compiled separately, as Dhrystone's rules
ask (no inlining across them), as the K&R C they are. Our part is
`dhrystone/dhry_port.c`: `clock()` from the cycle counter (Dhrystone's
`MSC_CLOCK` timing, with `CLK_TCK` = 100 MHz), a static `malloc` for its two
records and a `main` that prints the cycle count; `dhrystone/include` has
the minimal `time.h` and `stdio.h` it includes. `run.py` computes DMIPS
(Dhrystones per second / 1757) and checks every "should be" value that
Dhrystone prints.

`Number_Of_Runs` is an `int`, 16 bits here, so a run is 30000 iterations,
about 0.6 s, and Dhrystone prints "Measured time too small"; the cycle count
is exact regardless.

| Flags | Cycles per run | DMIPS/MHz | Code (words) |
|-------|---------------:|----------:|-------------:|
| -O2   | 1572           | 0.362     | 4091         |
| -O3   | 1572           | 0.362     | 4099         |
| -Os   | 1660           | 0.343     | 3972         |

Dhrystone spends much of its time in `strcpy`, `strcmp` and a struct copy:
-O2 took 2144 cycles per run (0.265) before byte post-increment and the
loop strength reduction hooks, 1832 after them, 1804 with RTSD delay slots
and 1572 with BRAD slots, word-copying `memcpy`, the faster `strcmp` and
X:(Rn+N) for global arrays (docs/compiler-notes.md).

## DSP kernels

    bench/run.py dsp [--opt=-Os]

`dsp/dsp.c` times Q15/Q31 kernels written in plain C, the way application
code would write them. Each kernel's outputs are hashed, and `run.py`
compares the hashes with a gcc build of the same file on the host
(`dsp/host_board.c`), so every run is also a correctness test. Inputs are
scaled so that no 32-bit sum overflows.

Cycles at -O2 (average of 10 calls, 100 MHz, code from flash), before and
after the loop work in docs/compiler-notes.md ("Loops: address registers,
MAC and hardware loops"):

| Kernel  | Work                                | Before        | Now           |
|---------|-------------------------------------|---------------|---------------|
| fir     | 64 outputs x 32 taps, Q15           | 42.3 per tap  | 2.16 per tap  |
| dot     | 256 Q15 products, 32-bit sum        | 37.2 per MAC  | 1.15 per MAC  |
| matmul8 | 8x8 Q15                             | 33.3 per MAC  | 5.6 per MAC   |
| fft64   | radix-2, Q15, 192 butterflies       | 234 per bfly  | 141 per bfly  |
| biquad  | 64 samples, Q31 data, 64-bit sums   | 598 per sample| 104 per sample|
| iir32   | 64 samples, Q31 data and coefficients, rounded Q31 products | 170 per sample | 44 per sample |
| iir64   | the same filter, exact 64-bit accumulator, one >> 31 | 117 per sample | 109 per sample |

What changed, in order of effect:

- **Addresses:** word-address induction variables in address registers,
  with post-increment (`X:(Rn)+`), instead of byte addresses computed in
  accumulators and shifted for every access.
- **MAC:** `IMAC.L` / `IMPY.L` for 16 x 16 -> 32-bit products, without
  sign extensions and the 32 x 32 `IMPY32`.
- **Hardware loops:** innermost loops run as `DO count,END`; the counter's
  add, compare and branch are gone.
- **Immediates:** `ADD.L #`, `CMP.L #`, `INC.L`, `DEC.L` instead of loading
  constants into an accumulator.
- **64-bit products:** `IMPY64` / `IMPY64UU` (32 x 32 -> 64) instead of
  `__muldi3`; a 64 x 64 multiply is one `IMPY64UU` and two `IMPY32`.
- **64-bit add / subtract:** `ADC` / `SBC` with the carry flag instead of
  comparing to find the carry.

The dot product and the FIR's inner loop now run as `rep` over one
dual-read fractional `mac`: 1.15 cycles per product for the dot product,
2.16 per tap for the FIR (its 32-tap inner loop pays a setup of about 20
cycles per output, including saving a borrowed pointer register). Still open:

- **FFT:** 141 cycles per butterfly (134 at -Os): the second half of each
  butterfly through `X:(Rn+N)`, the twiddle pointer stepping by a register.
  Still open: the inner loop has a branch (the twiddle table lookup) so it
  isn't a hardware loop, the 16-bit arithmetic is done in 32 bits with
  shifts, and some values spill.
- **iir32:** the same filter shape written as Q31 code usually is (Q31
  coefficients, each product `(int32_t)(((int64_t)c * x + (1 << 30)) >> 31)`,
  32-bit sums): one `MPY32` and four `MAC32` per sample, 44 cycles (170
  before). See docs/compiler-notes.md, "Q31 fractional multiplies".
- **Biquad:** 110 cycles per sample: two `IMPY64`, `ADC` for the 64-bit
  sums; the power-of-two coefficients become 64-bit shifts. A widened
  constant (InstCombine turns -12000 into 0x3FFFFFFFD120 when only bits
  14..45 are used) is narrowed back so that the product stays one `IMPY64`.
- **Unrolling:** full unrolling is capped at the -O2 threshold at every
  level (DSCTargetTransformInfo.h). At -O3 the default threshold unrolled
  matmul8's inner loop, hoisted all 64 `mb` values and spilled them: 10.8
  cycles per MAC, now 5.6 as at -O2.
- **Strided multiply-accumulate:** a rolled loop that multiplies a unit-step
  stream by a stream with a constant stride (a matrix column) becomes one
  `REP` over `mac ... X:(R0)+N,Y1 X:(R3)+,X0`, with N = the stride (R0/R3
  borrowed and parked if they are in use). matmul8 at -Os: 7.5 -> 6.6 cycles
  per MAC. Loops of 16 or more such products are not fully unrolled; at 8
  (matmul8 at -O2) unrolling measured better (5.6 against 6.5).
- **Parallel moves:** the fractional `MAC` (not `IMAC.L`) can load both
  operands of the next product in the same instruction; that needs Q15
  fractional semantics (`<< 1`, saturation), so it would come from
  intrinsics or a fractional type.
- **Code from RAM:** straight-line code from flash takes about 1.5 cycles
  per word.

## Float kernels and the DSP56800EF

`float/float.c`: single-precision kernels in plain C (dot product, FIR,
biquad cascade, matrix multiply, Newton square root with divisions, a sine
polynomial, a control step with int/float conversions) and the math
library's sinf, expf, logf, atan2f, sqrtf and powf (runtime/libm.c, included
under other names so the host build runs the same code). The checksum of
the outputs' bit patterns must match a host build (gcc
`-ffp-contract=off`): soft float, the EFPU and SSE all round each operation
like IEEE single precision.

    bench/run.py float                       # the EX board: soft float
    bench/run.py coremark dhrystone dsp float --cpu=56800ef   # the EF, simulated
    bench/run.py coremark dhrystone dsp float --sim           # the EX, simulated

`--sim` runs on the instruction-set simulator, `--cpu=56800ef` builds with
`-mcpu=56800ef` and implies it (there is no EF board). CoreMark then runs
10 iterations (the simulator manages about a million instructions a
second); its CRCs are still checked.

Results, -O2, cycles per unit. The board column is measured; the two
simulator columns use the simulator's timing model, fitted to the
board's library kernels (docs/simulator.md). It gets CoreMark and
Dhrystone within 10 %, hardware loops within about 30 % either way, and
soft float about a third low (the large compiler-rt code misses the
flash cache more than any per-instruction cost can say). Compare the two
simulator columns with each other first:

| | EX board | EX simulated | EF simulated |
|---|---:|---:|---:|
| CoreMark/MHz | 1.031 | 1.046 | 1.046 |
| Dhrystone DMIPS/MHz | 0.363 | 0.402 | 0.402 |
| fir (Q15, per tap) | 2.16 | 2.81 | 2.81 |
| dot (Q15, per MAC) | 1.14 | 1.44 | 1.44 |
| biquad (Q31, per sample) | 103.84 | 71.54 | 71.54 |
| fft64 (per butterfly) | 128.72 | 150.14 | 150.14 |
| fdot (per MAC) | 853 | 516 | 9.5 |
| ffir (per tap) | 830 | 502 | 8.9 |
| fbiquad (2 sections, per sample) | 6341 | 3883 | 82.3 |
| fmatmul (6 x 6, per MAC) | 794 | 479 | 9.4 |
| fnewton (4 divisions, per sqrt) | 5741 | 3580 | 92.9 |
| fsin (degree 9, per sin) | 3985 | 2460 | 38.3 |
| fctrl (per step) | 3686 | 2248 | 71.0 |
| sinf (runtime/libm.c, per call) | 7925 | 4890 | 230 |
| expf | 9138 | 5567 | 215 |
| logf | 11620 | 7135 | 243 |
| atan2f | 7078 | 4436 | 246 |
| sqrtf (EF: FSSQRT) | 1723 | 1666 | 23.5 |
| powf, double core (the EX's) | 50780 | 35065 | 34716 |
| powf, float-pair core (the EF's) | 81645 | 49162 | 1379 |

The integer side is the same core, so the EX and EF simulator columns
agree there. On the same timing model the EFPU runs these float kernels
17 to 70 times faster than soft float (the control step's clamps are
FSMAX / FSMIN, docs/compiler-notes.md); as soft float is underestimated,
the real ratio is likely higher still.

powf needs more than float precision (float's exp(y log x) loses
|y ln x| 2^-24 of relative accuracy), so it has two cores. The double
one is software on every DSC core and correctly rounded; the float-pair
one (hi + lo pairs, exact products by splitting) is within 0.5 + 2^-12
ulp and is what powf runs on the EF, 25 times faster there. In soft
float the pairs cost more than double, so the EX keeps the double core.

## The math library

`bench/run.py libm`: every function of runtime/libm.c (include/dsc_math.h),
cycles per call over 32 arguments in its usual range, call included,
-O2; the results' hash per function matches a host build on all three.
Worst errors are over every float in the function's range against glibc
in double (tests/libm/exhaustive.c); * marks two-argument functions,
sampled (tests/libm/accuracy.c). "exact" means glibc's bits.

| Function | EX board | EX simulated | EF simulated | worst error (ulp) |
|---|---:|---:|---:|---:|
| sinf | 7590 | 4839 | 228 | 1.52 |
| cosf | 7774 | 4912 | 232 | 1.53 |
| tanf | 8186 | 5187 | 215 | 2.86 |
| asinf | 7955 | 5408 | 177 | 2.40 |
| acosf | 8656 | 5703 | 214 | 1.28 |
| atanf | 5305 | 3438 | 128 | 2.83 |
| atan2f | 7251 | 4694 | 254 | 2.8 * |
| expf | 8846 | 5594 | 217 | 0.99 |
| exp2f | 6636 | 4216 | 186 | 1.23 |
| logf | 11658 | 7398 | 247 | 0.83 |
| log2f | 12108 | 7730 | 248 | 1.47 |
| log10f | 13520 | 8645 | 270 | 1.98 |
| tanhf | 10733 | 6831 | 277 | 1.33 |
| powf | 51242 | 35784 | 1486 | 0.5 + 2^-12 (EF) |
| sqrtf | 1718 | 1658 | 34.5 | 0.5 |
| hypotf | 3338 | 2729 | 132 | 2 * |
| fmodf | 454 | 305 | 257 | exact |
| floorf | 62.1 | 68.7 | 90.8 | exact |
| roundf | 55.8 | 57.1 | 66.8 | exact |
| ldexpf | 47.2 | 51.2 | 64.5 | exact |
| sincosf | 11780 | 7545 | 324 | as sinf, cosf |
| expm1f | 10034 | 6367 | 227 | 1.53 |
| log1pf | 13839 | 8824 | 341 | 2.47 |
| sinhf | 10760 | 6887 | 288 | 2.18 |
| coshf | 10274 | 6525 | 244 | 1.43 |
| asinhf | 18162 | 12131 | 465 | 3.23 |
| acoshf | 17690 | 11833 | 442 | 3.55 |
| atanhf | 15719 | 10041 | 426 | 3.55 |
| cbrtf | 9494 | 6162 | 231 | 2.89 |
| erff | 23811 | 15088 | 570 | 3.73 |
| erfcf | 25576 | 16156 | 571 | 7.9 |
| fmaf | 2031 | 1419 | 1419 | exact |
| exp10f | 11282 | 7155 | 280 | 1.15 |
| rintf | 1202 | 751 | 53.9 | exact |
| remainderf | 3387 | 2211 | 463 | exact |
| modff | 626 | 387 | 93.8 | exact |
| nextafterf | 472 | 374 | 134 | exact |

The EF column is the timing model's estimate. Soft float on the EX is
dominated by the compiler-rt calls: fmodf, floorf, roundf, ldexpf and the
other bit-level functions cost about the same on both cores, fmaf too
(its exact product is done in software double everywhere).
