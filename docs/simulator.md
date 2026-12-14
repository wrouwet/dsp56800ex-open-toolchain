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
test programs that time themselves print simulated cycles): one cycle per
program word, the EFPU latencies of the DSP56800EF manual, approximate
costs for jumps, calls, returns and taken branches. Checked against the
board on the core library's 45 assembly kernels, it gives a median 0.79
of the measured cycles (10-90%: 0.60-0.89): some EX instructions take more
than a cycle per word. Read simulated cycle counts as low by about a
fifth.

Not modelled: interrupts and peripherals (the peripheral space is plain
memory, except the clock and UART status registers, which read "ready",
and the cycle counter), pipeline timing, modulo addressing (M01 must stay
$FFFF), the CORDIC unit.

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

## Validation

    make sim-test                        # tests/c on the simulator
    TFLAGS=-O0 python3 tests/c/run_sim.py
    make -C libs/core sim-test           # library tests (also mclib, pclib)

tests/c/run_sim.py builds each C test as run.py does for the board and
compares the simulated results with the host's, word for word. Tests that
need a running timer (t_irq, t_irq2) are board only.
