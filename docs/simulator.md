# Instruction-set simulator (tools/dsc-sim)

`tools/isa/sim56800.py` executes flash images built by dsc-as, for the
DSP56800EX core and, with `--cpu=56800ef`, the DSP56800EF's floating-point
unit (`tools/isa/efpu.py`). It exists because there is no DSP56800EF
hardware to test the EF code generation on: the integer side is checked
against the EX board, and the float side against the host's IEEE
arithmetic and the EF manual's rules.

    tools/dsc-sim build/prog.bin                 # run to DEBUGHLT
    tools/dsc-sim prog.bin --trace 40 --trace-from my_func
    tools/dsc-sim prog.bin --x results:8         # dump X memory at the end
    tools/dsc-sim prog.bin --cpu=56800ef
    tools/dsc-gdb --sim [--cpu=56800ef] prog.bin  # source-level debugging, no board

## How it works

Each program address is decoded once with the disassembler's decoder
(`dsc56800ex.Decoder`, which includes the EFPU forms for 56800ef) and the
rendered instruction is executed by a handler per mnemonic. State: the
four 36-bit accumulators, X0/Y0/Y1, R0-R5/N/SP (24-bit), N3, M01, LC,
the DO-loop stack, SR, OMR, and for 56800ef F0-F7 and FPCSR. X memory is a
sparse word array; program RAM (P:$60000 + a) is X:a, as on the chip, so
code copied to RAM by crt0 (dsc-as --ram) runs from there.

Behaviour the board showed and the simulator reproduces (see
hardware-findings.md): X:(Rn+N) long accesses step N in longs; a long at
an odd address is the pair it belongs to (named by its upper word); CLB of
a 16-bit register counts 0 as 31; IMPY64 and the 32-bit fractional
multiplies' result layout and rounding.

Rules worth knowing when adding instructions:

- A whole accumulator as a 16-bit or 32-bit *move* source goes through the
  limiter (saturates when the extension is in use). As the source of an
  ALU operation with a 16-bit or 32-bit destination (ADD to Y0, CMP.L,
  AND.W ...) it is FF1 (or FF1:FF0) unlimited.
- Writing a word to an accumulator puts it in FF1, clears FF0 and
  sign-extends into FF2; IMPY.W keeps FF0; the word shifts (ASLL.W and
  friends) clear FF0 and use the low 4 bits of the count.
- MPY32/MAC32 parallel moves are long moves.

Timing: an estimate behind the board's cycle-counter registers (so
test programs that time themselves print simulated cycles). Each
instruction costs a weighted sum of its features (`TIMING` in
sim56800.py): 1.8 cycles, 0.9 more with 2 or more words, 0.14 per X
memory operand, 1.8 more for a taken conditional branch, 1.4 for BRA /
JMP, 0.9 for RTS / RTI; inside a DO loop's body or a REP, 1.0 and 0.9
(loops run from the flash cache); EFPU instructions add their latency
in the EF manual's timing table less one. The weights come from a
least-squares fit to the EX board (code in flash, 100 MHz core, 25 MHz
flash) over 416 cycle counts: the C and the assembly of every core,
mclib and pclib kernel, from their board tests. On those the model's
cycles are a median 0.97 of the measured ones (10-90 %: 0.79-1.18), on
held-out libraries the same; the old one-cycle-per-word model gave 0.71
(0.50-0.83). On the benchmarks, which were not in the fit: CoreMark and
Dhrystone within 10 %, hardware loops within about 30 % either way, soft
float about a third low (bench/README.md). The fit used
DSC_SIM_TIMING=only:FEATURE, which makes the counter count one feature;
other weights can be tried with DSC_SIM_TIMING="insn=2,taken=3".

Not modelled: interrupts and peripherals (the peripheral space is plain
memory, except the clock and UART status registers, which read "ready",
and the cycle counter), pipeline timing, modulo addressing (M01 must stay
$FFFF), the CORDIC unit.

## Interrupts

One peripheral is modelled beyond plain memory: PIT0 and its interrupt
(vector 95), which tests/c's t_irq, t_irq2 and t_irqf use. PIT0_CTRL's
CNT_EN starts it, it counts the timing model's cycles (the bus clock) with
the prescaler to MOD and sets PRF at each roll-over; with PRIE, an IPR10
priority and an SR mask that lets it in, the core pushes PC and SR as a
JSR does, raises the mask to the next level, writes the vector to
INTC_CTRL.VAB and runs the vector entry's JSR (at VBA 2^8 + 2 n) without
pushing again; RTI pops both. No interrupt is taken between REP and the
instruction it repeats, or inside delay slots. Other peripherals are still
plain memory (with the ready bits of the UART and the clock generator).

## The EFPU model

Single precision exactly as IEEE 754 for normal numbers, computed with
exact fractions and rounded once in the FPCSR rounding mode. Where IEEE
would produce a special value, the EFPU's defaults apply: Inf and NaN
inputs give a maximum-magnitude result (or zero, for a divisor or a
square root of a negative), denormal inputs count as zero, all of them set
FINV; overflow gives +-pmax, underflow +-0, decided after rounding.
Multiply-add rounds the product, then the sum. FG/FX are the guard and
sticky bits of the last rounded result. Compares order the raw bit
patterns as sign-magnitude numbers (+0 = -0) and set FPCC and the CCR.

tests/test_efpu.py checks this: round to nearest against the host's
float32 for random normal operands (+ - * / sqrt, multiply-add,
conversions), the other modes by bracketing the exact value, and the
special cases of each instruction.

## The CORDIC model

The EF's CORDIC engine (CX, CY, CZ in Q5.27, the control register CDC;
crdpld / crdpst move them to and from A10..D10 or Y) runs when CDC is
written with SRT, or on CZ writes with SRTZ, for MAX_ITER / 2 + 2 cycles;
a crdpld or crdpst issued before the end waits for it. The manual gives
the operations, scalings and gain constants but not the datapath, so
tools/isa/cordic.py is the textbook algorithm with stated assumptions:
32-bit wrapping registers, arithmetic right shifts, rounded angle tables
(circular angles in units of pi, hyperbolic in radians), hyperbolic
iterations 4 and 13 done twice and counted in MAX_ITER. With 24
iterations those reproduce the manual's 1/Kn and 1/Ln exactly, and every
function of its tables is within about 2^-22 of the exact value; the
last bits of real hardware may still differ.

tests/test_cordic.py covers the encodings, the functions against math
and a program through dsc-as; tests/c/t_crdeng.c runs
include/dsc_cordic.h (the instructions on the EF, the same algorithm in
C elsewhere) and must give the host's bits.

## Debugging on the simulator

`dsc-gdb --sim IMAGE.bin` (and `--cpu=56800ef` for EF code) runs the
debugger against the simulator instead of the board: tools/isa/simprobe.py
plays the probe. It answers the same calls (registers by the probe's
numbers, X and P memory, reset, flashing, halt / go / step) and models the
EOnCE breakpoint unit the way the board behaves: a fetch breakpoint stops
right after the instruction at its address has run, a data watchpoint one
instruction after the access, DEBUGHLT with the PC after it. "go" runs in
chunks of 200 000 instructions between the debugger's polls, so its
timeout and Ctrl-C work. On the EF the F registers are $f0..$f7 and
$fpcsr (DWARF registers 80..88), shown as hex and as float by `info
registers`; assigning a number to one stores its single-precision bits.

`tests/gdb/run.py --sim` runs the board's dsc-gdb session against it, the
PIT interrupt test included (where the interrupt lands follows the timing
model, so that check accepts any function there). `--cpu=56800ef` runs
the same session on code compiled with -mcpu=56800ef, plus the F
registers.

## Validation

    make sim-test                        # tests/c on the simulator
    TFLAGS=-O0 python3 tests/c/run_sim.py
    make -C libs/core sim-test           # library tests (also mclib, pclib)

tests/c/run_sim.py builds each C test as run.py does for the board and
compares the simulated results with the host's, word for word. Tests that
need a running timer (t_irq, t_irq2) are board only.
