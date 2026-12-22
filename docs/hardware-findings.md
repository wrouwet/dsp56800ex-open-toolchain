# Findings from running code on the MC56F83789 (mask 0N64Y)

Measured with `examples/nop-tests` and `dsc-probe run`, on the
MC56F83000-EVK at 48 MHz RC clock (bus 24 MHz).

## 1. PC-relative branch right after a not-taken conditional branch

A **1-word** `BRA`, `BSR` or taken `Bcc` placed **immediately after** a
**not-taken** 1-word `Bcc` or a not-taken `BRSET`/`BRCLR` lands **one word
past its target**.

| Instruction after a not-taken 1-word `bne` | Result |
|---|---|
| `bra` (1 word), forward or backward | lands at target + 1 |
| `beq` (taken, 1 word) | lands at target + 1 |
| `bsr` (1 word) | enters the subroutine one word late |
| `bra` (2 words, far target) | OK |
| `jmp`, `jsr`, `rts` | OK |
| `brclr` | OK |
| `nop` then `bra` | OK |

Also seen after `brset` (not taken) followed by `bra`, but not after a
2-word `Bcc` or after `jcc`. **A MOVE to or from P memory** (`move.w
P:(R0)+,Y0`, `move.w X0,P:(R0)+`) in the same slot does nothing (found when
crt0's data-copy loop copied nothing). A sweep of other instruction kinds in
that slot (immediates, X loads/stores, BFSET, MPY, REP, TFRA, JSR, ADDA)
showed no effect. Landing on an operand word showed up as an
illegal-instruction exception (vector 2).

### 1b. A pad NOP after a not-taken 1-word Bcc

Seen in the runtime's `__udivdi3` (at 100 MHz): dsc-as had padded short
branches to the size reserved in an earlier pass, as `bne .L` + `nop`
(`a236 e700`), and the next instruction was `move.l X:(SP-14),C`. When the
`bne` was not taken, a single-step trace went from the `bne` to the
instruction after the `move.l`, and the function returned wrong quotients
(171 / 10 gave 0x2ac1). printf's digit loop then ran away; in longer runs
the probe lost the chip and once dropped off USB. The same code without the
pad (the 1-word `bne` directly followed by the `move.l`) and with the 2-word
`bne` both worked. dsc-as now takes the longer form of the instruction
instead of padding (`dsc_asm.encode(..., prefer=n)`). It pads only where no
encoding of that size exists.

The core manual doesn't mention this. `dsc-as` inserts one NOP between
such a pair (`tools/isa/hazards.py`).

## 2. HI/LS conditions need OMR.CM

`bhi`/`bls` (and the HS/LO aliases) are documented as "only available when
the CM bit is set in the OMR" (manual A-57). With CM clear (the reset value,
and what NXP's startup sets) `cmp.l A,B; bhi` was not taken for
B = $01921fb5 > A = $00ffffff. CC/CS work in both modes. The compiler never
emits HI/LS: unsigned `x > c` becomes `x >= c+1` and `a > b` becomes
`b < a`.

## 3. OMR.NL set at startup breaks DO + ENDDO

NXP's `MC56F83xxx_init.asm` does
`bfset #$8000,OMR` ("ensure NL=1, enables nested DO loops"). The manual
describes NL as a status bit ("a nested DO loop is active", cleared at
reset). With NL set, a DO loop exited with ENDDO followed by another DO
raised the hardware-stack-overflow interrupt (vector 4). With NL left at 0
the same code works. Our `runtime/crt0.asm` leaves NL at 0.

## 4. NOPs that are not needed

`dsc-as` inserts NOPs for a conservative set of pipeline dependencies
(`tools/isa/hazards.py`). `examples/nop-tests` runs those cases with and
without the NOPs (`dsc-as --no-hazard-nops`) and compares results and PIT
cycle counts, bus clocks per 1000 iterations:

| Case | With NOP | Without | |
|---|---|---|---|
| multiply result → next multiply's source | 10016 | 10020 | hardware stalls; NOP only costs a word |
| two-stage instruction → Bcc | 13019 | 13018 | same |
| Jcc → Jcc | 15024 | 14028 | NOP costs a cycle |
| Tcc with R0,R1 → Tcc | 9012 | 8016 | NOP costs a cycle |
| LA load → LA read | 11016 | 9013 | two NOPs cost two cycles |

All results were identical with and without the NOPs, including ENDDO
followed by BRA (manual example 8-8). These rules are candidates for
removal; the NOPs required by the manual (10.4.2, 10.4.3) stay.

## 5. EOnCE breakpoint unit: control values found by experiment

The core manual describes the breakpoint unit's triggers but not the bit
layout of its control register OB0CR (EOnCE register 0x11, 24 bits; probe
register number 52; OB0AR1 = 53, OB0AR2 = 54, OB0CNTR = 56). The values
below were found on the MC56F83789 with `tools/experiments/obcr_probe.py`,
which arms a value, lets a running program hit the address and checks
whether the core entered debug mode:

| OB0CR | Effect |
|---|---|
| 0xC00000 | halt on an instruction fetch from OB0AR1 |
| 0xC00200 | halt on a fetch from OB0AR1 or OB0AR2 (two breakpoints) |
| 0xC00100, 0xC00400 | also trigger on either address, with different stop points; not used |

Bits 22 and 23 must both be set (neither alone halts). Adding bit 0-5, 7 or
11 to 0xC00000 stops the fetch trigger.

Behaviour: the trigger fires on *fetches*, and the core stops after the
matching instruction has executed (PC = address + length). The pipeline
also fetches the word after a branch that is then taken; that fetch fires
the trigger too, and the core stops somewhere else (at the branch target).
`tools/dsc-gdb` tells the two apart by where the core stopped and resumes
after a prefetch.

Data triggers use bit 23 with bit 20 (reads) and/or bit 21 (writes), and
bit 22 clear; OB0AR1 holds the X word address:

| OB0CR | Effect |
|---|---|
| 0x900000 | halt on a read of X:OB0AR1 |
| 0xA00000 | halt on a write of X:OB0AR1 |
| 0xB00000 | halt on a read or a write |

Found with hello-c's loops: X:$E100 (PIT0_CTRL, polled and cleared), X:$E251
(GPIOF_DR, read-modify-write) and X:$E0A3 (QSCI2_STAT, only read) each
stopped exactly as expected, and an address nothing uses never stopped. The
core stops one instruction after the accessing one (a read at P:$29E stopped
at $2A2, past the next instruction). 32-bit moves match on their first
word. An earlier search had tried only 0xC00000 plus low bits (the fetch
setting of bits 22-23), which never fires on data.

OB0AR2 did not work as a second data comparator: adding bits 8, 9 or 10
(the fetch "AR1 or AR2" setting is bit 9) or bit 15 made the unit halt, but
not depending on the address in OB0AR2, so these modes are not used.
`tools/dsc-gdb` therefore has one hardware watchpoint, used when no
breakpoint needs the unit.

The breakpoint registers survive a reset: `dsc-probe` clears OB0CR before
resetting the chip, or a breakpoint left by a debugger stops the next
program.

## 6. MOVE.L between SP and an accumulator does nothing useful

`move.l SP,A` (encoded E067) loads 0 into A, and `move.l A10,SP` /
`move.l B10,SP` (E027, E127) leave SP unchanged. Both encodings exist in
the instruction table and assemble, but on the MC56F83789 SP only moves
correctly through the address unit: `tfra SP,Rn`, `tfra Rn,SP`,
`adda #k,SP,Rn`, `adda #k,Rn,SP` all work. Measured with a test program
that stores the results to X memory. `dsc-as` rejects the two accumulator
forms; the compiler reads and writes SP only with TFRA/ADDA.

## 7. Long accesses through X:(Rn+d) need an even address

For `move.l` with X:(Rn+xxxx), the offset is scaled by 2 and the effective
word address must be even. With an odd address the core raises an
exception (misaligned access), and it is imprecise: it is taken about two
instructions later, so the stacked return address points past the faulting
instruction. X:(SP-k) long accesses are different: there an odd address
selects the long by its upper word, which is how the compiler addresses
frame slots. The frame pointer used for dynamic allocations (R5) is
therefore SP+1, even, and addresses longs by their low word.

## 8. Clocks, boot ROM and timers, found while setting up benchmarks

- **Clock after reset:** the core comes out of reset on the full 48 MHz RC
  oscillator (OCCS_CTRL PRECS = 3), not on 48 MHz / 6. That gives a 24 MHz
  bus clock without any setup. To run the PLL from 8 MHz, select RC48/6
  explicitly first, otherwise it can't lock (48 MHz x 50 is out of range).
  bench/board.c then reaches the full 100 MHz.
- **Boot ROM delay:** after a reset into debug mode the boot ROM takes
  about 4.9 s before the application starts (measured; docs/probe-protocol.md
  saw a few seconds after any reset).
- **DEBUGHLT:** it stops the core only after a reset into debug mode.
  After a normal reset it does nothing (crt0's `done` loop just spins).
- **Quad timer:** CSCTRL of TMRA channels 0 and 1 read 0x211 at start-up,
  so COMP1 was reloaded from CMPLD1 (0) on every compare. Set CSCTRL,
  SCTRL and CMPLD1 explicitly.
- **EOnCE fetch breakpoint:** armed on crt0's `done` right after a reset
  into debug mode (core halted at the boot ROM, then GO), it led to crt0's
  `unexpected_irq` with the stacked PC at `done`, instead of a halt. Not
  understood yet; dsc-gdb's breakpoints, armed later in a run, do halt.
- **Flash speed:** straight-line NOPs from flash take about 1.5 cycles each
  at 100 MHz (flash at 25 MHz).

## 9. IMPY64 / IMPY64UU result layout

`impy64 A,B,C:Y` (32 x 32 -> 64, signed) leaves the upper 32 bits of the
product in the destination accumulator (C10) and the lower 32 bits in Y
(Y1:Y0). IMPY64UU does the same for unsigned operands. Checked against the
host's 64-bit products for every pair of the test values, including
0x80000000 x 0x80000000 (tests/c/t_mul64.c).

## 10. X:(Rn+N) long accesses address Rn + 2 * N

`move.w X:(Rn+N),...` reads the word at Rn + N, but `move.l X:(Rn+N),...`
(and the store) addresses the long at Rn + 2 * N: for longs, N counts longs,
as the encoded offset of `X:(Rn+xxxx)` does. Measured with N from -4 to 7
(tests/c/t_rnn.c). The compiler keeps accesses at one loop-invariant
distance to a single size and loads N with the distance in words for word
accesses and in longs for long accesses.

## 11. 32-bit fractional multiplies: MPY32, MAC32, MPY64

Measured against the core manual's description (tests/c/t_frac32.c, every
pair of 16 edge values, exact rounding ties, both rounding modes):

- `mpy64 S1,S2,D` leaves the high 32 bits of the fractional product 2ab
  (64-bit, wrapping: -2^31 * -2^31 gives 0x80000000, no saturation) in D and
  the low 32 bits in Y. The high half equals C's
  `(int32_t)(((int64_t)a * b) >> 31)`.
- `mpy32 S1,S2,D` rounds the high half: convergent (ties to even) with
  OMR.R clear, round half up with OMR.R set. With R set it equals C's
  `(int32_t)(((int64_t)a * b + (1 << 30)) >> 31)`.
- `mac32 S1,S2,D` adds that rounded high half, sign-extended, to the 36-bit
  accumulator D (the extension bits change as for a 36-bit addition).

Sources: two of A, B, C, Y (A,A A,B A,C A,Y B,C B,Y C,C C,Y, as IMPY32).
crt0 sets OMR.R (NXP's startup clears it), so the compiler can use MPY32
and MAC32 for the C rounding idiom.

## 12. CLB on a 16-bit register counts 0 as 32 bits

`clb S,D` puts the number of leading sign bits minus one in D: leading zeros
for a positive source, leading ones for a negative one. For an accumulator
it counts bits 31..0 (A10; the extension is ignored), as the manual says.
For X0, Y0 or Y1 it counts the 16 bits as the top half of a 32-bit value
with a zero low word (tests/c/t_clb.c): every value gives the 16-bit count,
including 0xFFFF (15), except 0, which gives 31 rather than 15. The
compiler's 16-bit `clz` masks the count with 15 for that reason.

## 13. DO right after a not-taken conditional branch skips the loop

A `DO` (and, untested, `DOSLC`) that is the **first or second instruction
after a not-taken 1-word `Bcc`** does not run its body: LC and LA are
loaded, LF is set, but execution continues after the loop end, with LF
still set. The next DO then counts as nested (OMR.NL) and things fall
apart from there (tests/c/t_doalign.c, measured on the MC56F83789, a
2-word body counted 0 times for n = 5):

| Between the `blt` (not taken) and the `do` | Body runs |
|---|---|
| nothing | no |
| `nop` | no |
| `asra R2` | no |
| `asra R2`, `nop` | yes |
| `nop`, `nop` | yes |
| (no branch before, `asra R2`) | yes |

Found when hardware loops spread to loops of the form `if (n < 1) skip;
asra; do n` (tests/c/t_hwloop.c at -Os failed on the chip, passed on the
simulator; at -O2 the same code happened to work at a different address).
The manual says nothing about it. `dsc-as` keeps two instructions between
a conditional branch and a DO (`tools/isa/hazards.py`: 2 NOPs right
after, 1 with one instruction between).

## 14. Branches inside a DO loop: lost iterations and hangs

DO loops whose body contains a **taken branch** misbehave on the
MC56F83789, though the core manual allows branches inside a DO body (it
only forbids BRA / BRAD at LA and LA - 1) and the simulator runs them
right. Found when DSCHWLoops made DO loops of loops with an `if` inside
(`-mllvm -dsc-hwloop-multiblock`): tests/c/t_hwmulti.c lost iterations in
a clamp loop (its branches landed at LA - 3 and LA - 1) and t_huffman hung.

tools/experiments/dobranch (t_dobranch.c / .asm, run with tests/c/run.py
from that directory's files copied into tests/c) counts the iterations of
one-word-instruction loops whose conditional branch skips three NOPs to a
target at LA - k, taken every iteration or every other one. In one image
(counts 5, 3, 8):

| Target | Taken every iteration | Taken every other iteration |
|---|---|---|
| LA | 3, 2, 4 | 2, 2, 2 |
| LA - 1 | right | 4, 2, 6 |
| LA - 2 .. LA - 4 | right | right (LA - 2) |

With more variants in the image, or the same variant alone at other
addresses (other functions before it replaced by `rts`), runs ended in an
unexpected interrupt (the core at `unexpected_irq`, presumably a hardware
stack error after loop state went wrong), at points that moved with the
addresses: a variant that passed alone once failed in a later image with
only the padding before it changed. No safe rule came out of it, so:

- the compiler makes DO loops of single-block loops only (multi-block is
  behind `-dsc-hwloop-multiblock`, off);
- hand-written assembly keeps branches out of DO bodies: a loop with
  branches counts in software (`dec.w`, `bne`); flib's EFPU assembly was
  changed so (the 56800EF has the same looping hardware, presumably).

Loops without branches inside, nested DO and REP, and DO loops left by
their natural end are not affected (the C suite, the libraries and the
benchmarks use thousands of them).
