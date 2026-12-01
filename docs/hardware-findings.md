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
