# C model and calling convention (DSP56800EX)

## Memory

- Data memory (X) is 2^24 16-bit words; program memory (P) is separate.
  *(manual 3.3)*
- Two kinds of data address *(manual 3.4.5.1, 3.5.1)*:
  - word address: one per 16-bit word, used by `.B`, `.W`, `.L` and most
    instructions;
  - byte address = word address << 1, bit 0 selects the byte (0 = low byte,
    little-endian), used by the `.BP` instructions (MOVE.BP, MOVEU.BP, ...).
    Byte pointers reach the lower 2^23 words only, never P space.
  - Conversion: `ASLA` (word to byte), `ASRA` (byte to word; arithmetic,
    so a pointer stepped below its object, even below 0 by loop strength
    reduction, still converts right; LSRA, logical, did not).
- Long words: even word address, low word first. Through SP the effective
  address is the odd (upper) word. Misaligned long accesses trap.
  *(manual 3.4.5.4, 3.5.3)*

## Data model

| Type | Size | Alignment |
|---|---|---|
| char | 8 bits | 1 byte (globals start on a word) |
| short, int | 16 bits | 2 bytes |
| long, float | 32 bits | 4 bytes (even word) |
| long long, double | 64 bits | 4 bytes |
| pointers | 32 bits (24 used) | 4 bytes |

Structs are laid out byte by byte with natural alignment:
`struct { char a; short b; char c; long d; char e[3]; }` has offsets 0, 2,
4, 8, 12 and size 16.

**All data pointers hold byte addresses.** LLVM's pointers carry no pointee
type, so `char *` and `short *` must share one representation. Byte accesses
map straight to `.BP` instructions; word and long accesses through a
register shift the pointer right once (`LSRA`). Globals (absolute addresses)
and stack slots (`X:(SP-k)`) need no shift. In the assembly a data label is
a word address and the byte pointer to it is written `sym*2`. Code addresses
(function pointers) are P-space word addresses.

The alternatives were word pointers with 16-bit chars (LLVM doesn't
support bytes other than 8 bits upstream, and byte data would waste half the
RAM) or type-dependent pointer representations (impossible with opaque
pointers).

## Calling convention

| | Registers |
|---|---|
| 8/16-bit arguments | Y0, Y1, A1, B1, then the stack |
| 32-bit arguments | A, B (as A10, B10) |
| pointer arguments | R2, R3 |
| struct-return address | R0 |
| return 8/16-bit | Y0 |
| return 32-bit | A |
| return pointer | R2 |
| callee-saved | C10, D10, R4, R5 |

- Stack arguments: the caller stores them at the top of its frame, the
  first at `X:(SP)`, going down; the callee finds the first at `SP_in - 2`
  (below the return PC and SR that JSR pushed).
- Variadic functions and calls pass every argument on the stack; `va_arg`
  walks down.
- Structs passed by value: the caller makes a private copy and passes its
  address like a pointer argument.
- The stack grows upward. Frames are an even number of words so SP stays
  odd and long words on the stack sit at the odd (upper-word) address the
  hardware expects.

## Registers inside the backend

- 16-bit values live in X0, Y0, Y1 or an accumulator's FF1 word (A1...).
  The backend keeps FF0 zero for such values, so whole-accumulator
  ADD/SUB/NEG give the right 16-bit result; stores use `A1` so nothing
  saturates. A1 and A10 are aliases, not sub-registers, because a word write
  to an accumulator (`MOVE.W x,A`) clears FF0.
- 32-bit values live in A10..D10; the extension words A2..D2 are not used.
- Unsigned `>` and `<=` are rewritten into carry-clear/carry-set tests: the
  HI/LS conditions only work with OMR.CM set (manual A-57).

## Runtime

Multiply, divide and remainder use libgcc-named helpers (`runtime/libgcc.c`);
64-bit helpers and soft float are compiler-rt's C sources, compiled with
this compiler. `runtime/printf.c` provides the printf family.

Atomics (`_Atomic`, `<stdatomic.h>`, `__atomic_*`, `__sync_*`) up to 32
bits are lock-free and lay out like the plain types. The core has no
atomic read-modify-write instructions, so every atomic access becomes a
call to `runtime/atomic.c` (`__atomic_fetch_add_2` and so on), which masks
interrupts around it (`__dsc_irq_save` / `__dsc_irq_restore` in crt0):
safe against interrupt handlers on this single core. Fences only stop the
compiler from moving memory accesses.

## Debug information

`clang -g` emits DWARF 5 as assembler text; `dsc-as` turns it into
`IMAGE.dbg` (JSON: the line table built from `.loc`, the symbols, and the
`.debug_*` sections assembled as bytes, concatenated per section the way a
linker would). `tools/dsc-gdb` reads it with pyelftools. `-g` does not
change the generated code.

Conventions a DWARF consumer needs:

- Code addresses (`DW_AT_low_pc`, line table, location list ranges) are P
  word addresses; `DW_AT_high_pc` and other lengths are in words.
- `DW_OP_addr` / `DW_OP_addrx` give a data symbol's X *word* address; the C
  (byte) address is twice that.
- The frame base is SP (`DW_OP_reg23`). `DW_OP_fbreg N` means the byte
  address 2*SP + N, valid once the prologue (`adda #k,SP`) has run.
- Register values in `DW_OP_bregN` are byte addresses (pointers in R0-R5),
  except SP, which holds a word address.
- DWARF register numbers (there is no published numbering): the probe's
  register numbers for 16-bit registers (X0 0, Y0 1, Y1 2, A0 3, A1 4, B0 6,
  B1 7, C0 9, C1 10, D0 12, D1 13, SR 16, SP 23, N 26, R0-R5 27-32, PC 37)
  and 64-68 for the 32-bit pairs A10, B10, C10, D10, Y (high word first).
- JSR pushes the return address's low 16 bits, then SR; SR bits 14..10 hold
  the return address's upper 5 bits. On entry to a function the return
  address is at X:(SP-1) and SR at X:(SP); the caller's SP is SP-2.

## Frames with dynamic allocation

Variable-length arrays and `alloca` move SP at run time. Such functions get
a frame pointer: R5 (callee-saved, so the prologue saves it first) is set
to SP+1 after the prologue, and all frame slots are addressed through it
(`X:(R5-k)`); the epilogue sets SP back to R5-1, which also frees the
dynamic blocks. A block starts at word SP+1 (the stack grows up) and its
size is rounded up to an even number of words, so SP stays odd and longs
stay aligned. R5 is even because long accesses through X:(Rn+d) need even
addresses (see docs/hardware-findings.md, 7). Computed goto (`goto *p`)
loads the target, a P word address, into N for `jmp (N)`.

## Inline assembly

GCC-style `__asm__` with operands is supported (tests/c/t_asm.c):

| Constraint | Register | Printed as |
|---|---|---|
| `"r"`, 16-bit value | Y0, Y1 or X0 | `Y0` |
| `"r"`, 32-bit value | an accumulator | `A` (the full accumulator, as ALU instructions take it); `%L0` prints `A10` for `move.l` |
| `"a"` | address register R0-R5, N | `R2` |
| `"b"` | A or B (32-bit), A1 or B1 (16-bit): the accumulators MPY32/MAC32 with a parallel move write | `A` |
| `"y"`, `"{y}"` | the 32-bit Y (Y1:Y0), their second operand | `Y` |
| `"q"` | R0-R3, the address registers of parallel moves | `R2` |
| `"i"`, `"n"` | constant | `#5` |
| `"{Y0}"` etc. | that register | its name |
| `"{a}"`..`"{d}"`, `register long x __asm__("a")` | that accumulator (A10..D10) | `A` |

Clobbers name registers the same way: `"a"`..`"d"` (accumulators),
`"y0"`, `"y1"`, `"x0"`, `"r0"`..`"r5"`, `"n"`, `"memory"`. (Before
2026-12-03 the backend silently dropped `"a"`..`"d"` clobbers, because the
accumulators' register names are A10..D10; an output could then be put in a
clobbered accumulator.) Clobbering three accumulators leaves only one for
32-bit operands; pin operands with register variables instead (see
tests/c/t_mul64.c).

C pointers hold byte addresses: before using one in `X:(Rn)`, shift it
(`lsra`), as the compiler does. Example:

    __asm__("add %1,%0" : "+r"(a) : "r"(b));                 /* long a, b: add B,A */
    __asm__ volatile("move.w SR,%0" : "=r"(sr));
    __asm__ volatile("lsra %0\n\tmove.l %L1,X:(%0)" : "+a"(p) : "r"(v) : "memory");

A 2P2Z filter step with `mac32 C,%[y],%[x] X:(%[alt])+,C` and
`"+b"(x), "+q"(p), "=&q"(alt), "=&y"(y)` operands is in tests/c/t_asm2.c;
before these constraints, such code had to pin every operand with register
variables. MPY32/MAC32 round the doubled product to the upper 32 bits
(ties upward, measured on the chip with OMR as after reset):
`(int32_t)(((int64_t)a * b + 0x40000000) >> 31)` in C, not a plain `>> 31`.

Inline assembly is passed to dsc-as as text, so dsc-as checks it and inserts
the pipeline NOPs. Memory operands (`"m"`) are not supported.

## Interrupt handlers

`__attribute__((interrupt))` makes a C function an interrupt handler: it
saves every register it modifies (all caller-saved registers too if it calls
other functions), and returns with `RTI`; the hardware stacks PC and SR.
Name it after the vector so it replaces crt0's weak default
(tests/c/t_irq2.c):

    __attribute__((interrupt)) void __vec_95(void)   /* PIT0 roll-over */
    {
        DSC_REG16(PIT0_BASE + PIT_CTRL) &= ~PIT_CTRL_PRF;
        ticks++;
    }

The accumulator extension registers (A2, B2...) and the hardware loop
registers are not saved; compiled code doesn't depend on them.

## Q31 fractional multiplies

The 56800EX has 32 x 32 fractional multiplies, but C has no fractional
type, so the compiler recognises the usual C spellings of a Q31 multiply
(before 64-bit operations are split into halves) and uses them when both
operands provably fit in 32 signed bits:

| C | Instruction |
|---|---|
| `(int32_t)(((int64_t)a * b) >> 31)` | `MPY64` (high half; exact) |
| `(int32_t)(((int64_t)a * b + (1 << 30)) >> 31)` | `MPY32` (rounded half up) |
| `acc + ` the rounded product | `MAC32` |

The results are bit-exact with C (tests/c/t_q31frac.c), which is why the
rounding form needs OMR.R set: crt0 sets it, NXP's startup clears it
(convergent rounding, which differs from the C idiom on exact ties). A
subtraction of a rounded product stays MPY32 plus SUB: `MAC32 -a,b` rounds
-2ab, which differs from C on ties. No intrinsics or assembly are needed;
a Q31 biquad written this way (bench/dsp/dsp.c, iir32) runs at 44 cycles per
sample instead of 170.

The 16-bit forms are recognised the same way, for operands that fit in 16
signed bits: `(int16_t)(((int32_t)a * b) >> 15)` becomes `MPY` and the
rounded form (`+ 0x4000`) `MPYR`, each followed by a move of the
accumulator's high half (tests/c/t_q15mul.c).

## Other instructions the compiler uses

- `Tcc` (transfer if condition) for selects (`c ? x : y`) on 16- and 32-bit
  values: comparison, then one conditional move, no branch. Tcc writes only
  A or B, from the other one or from X0/Y0/Y1, so selection uses pseudos on
  any registers; after register allocation they become one Tcc when the
  registers fit, otherwise a few moves through A/B (tests/c/t_select.c).
- `CLB` for `__builtin_clz` and friends: `clz(x) = CLB(x >> 1)` (the shift
  makes the top bit 0 and adds the leading zero that cancels CLB's "minus
  one"); ctz and clrsb are built on it by LLVM (tests/c/t_clb.c).
- `IMAC32` for `acc + a * b` on 32-bit integers whose factors don't both
  fit in 16 bits (those use the 16-bit multiplies, which keep A, B and C
  free); iir64 in bench/dsp went from 109 to 96 cycles per sample.
- Byte accesses with post-increment (`moveu.bp X:(Rn)+`, `move.bp
  ...,X:(Rn)+`), like the word and long ones. Together with telling loop
  strength reduction that Rn+Rm isn't an addressing mode (and to count
  instructions before registers), a byte loop keeps one pointer per stream:
  `strcpy` is 4 instructions per byte instead of 10, and Dhrystone went from
  0.265 to 0.311 DMIPS/MHz.
- `BFTSTL` / `BFTSTH` for `(x & m) == 0` and `(x & m) == m` (and `!=`) on
  16 bits, followed by a carry branch or Tcc: no copy of x to mask, and on a
  word in memory no load (`while (!(REG & BIT));` is `bftstl` and `bcs`)
  (tests/c/t_bittest.c). BRSET/BRCLR would do the same in one instruction
  but take only an 8-bit mask and a 7-bit branch offset, which would need
  branch relaxation in dsc-as.
- `SAT` for saturation: LLVM turns the C clamp of a 16-bit sum into
  `llvm.sadd.sat` / `llvm.ssub.sat`, which become `move.w a,A`, `add b,A`,
  `sat A,Y0` (it was some 30 instructions); a clamp to 16 bits of a 32-bit
  value known to fit in 20 bits becomes `sxt.l`, `asl16`, `sat` (SAT
  saturates the 36-bit accumulator, so the value has to reach the extension
  intact) (tests/c/t_satinsn.c).
- `IMPYUU` for `(uint32_t)a * b` with both factors known to fit in 16
  unsigned bits, taken from the accumulators' low halves; one of them is kept
  in A or C, which makes every pair encodable. For two 16-bit registers only
  the low halves are set (one move each), the second factor in B, so that a
  product into A needs no callee-saved register: 3 instructions in all.
- `ABS` for `abs()` on 32 bits, after `SXT.L` (the extension must be a copy
  of bit 31); INT_MIN wraps to itself as in C.
- `X:(Rn+N)` for global arrays indexed by a variable: `&g[x]` with 16- or
  32-bit elements is rewritten from `g*2 + (x << k)` (byte address) to
  `(g + (x << (k-1))) << 1`, with `g` the word address, so the access is
  `move.l #g,R0`, x into N, `move.w X:(R0+N),...` instead of forming the
  byte address and shifting it back. A 16-bit index (zero- or any-extended,
  or masked to 16 bits) goes into N with one `moveu.w`, which zero-extends:
  a table lookup takes 3 instructions instead of about 10
  (tests/c/t_gindex.c).

Delay slots are filled by the assembler, which alone knows exact
instruction sizes: in compiler output (.s files) dsc-as turns `rts` (8
cycles) into `rtsd` (5) and `bra` (5) into `brad` (3), and moves the
instructions just before them into the three (RTSD) or two (BRAD)
delay-slot words, padding with NOP; each word moved saves a cycle. A `bra`
right before the end of a DO loop stays (BRAD may not sit at LA or LA-1).
Moved are instructions without symbolic operands (so their size is exact)
that leave SP, SR and the loop registers alone and aren't flow control
(core manual 4.3.2); they may hop over SP-only instructions such as
`suba #2,SP` when they share no register or memory access with them, never
cross a label, and never take the instruction a REP repeats or a two-stage
instruction (a multiply: the NOP a dependent next instruction needs would
fall at the branch target or in the caller, where the assembler's hazard
check doesn't look). BRAD counts as a PC-relative branch for the measured
quirk after a not-taken Bcc (docs/hardware-findings.md): moving the
instructions out from between a `bcc` and a `bra` can make them adjacent,
and the assembler then puts a NOP between them. If a hazard NOP would land in the slots the file is
assembled without them. `--delay-slots=size` (what the test and bench
runners pass for -Os) fills only slots that need no NOP; `off` keeps RTS.

In the runtime, `memcpy` copies words when both pointers are even (the odd
last byte first), 2 instructions per byte instead of 5, and `memset` (which
LLVM calls for struct and array clears) fills words the same way; `strcmp`
loads both bytes with post-increment before comparing, 6 instructions per
character, and `strlen` takes 4 (tests/c/t_strfn.c).

16-bit division in the runtime (`__udivhi3` and friends, runtime/libgcc.c)
uses the DIV iteration as in the core manual (5.3.4.2): `asl`, clear C,
`rep #16` / `div`, about 25 cycles instead of a 16-step C loop. DIV takes a
signed 16-bit divisor and needs the shifted dividend's high word below it,
so divisors of 1 and of 0x8000 and above are handled apart; for the rest
the quotient is below 2^15 and fits (tests/c/t_div16.c). 32-bit division by
a divisor of 2..0x7FFF takes three DIV runs: the high word, then two bytes
of the low word, each with a dividend below d * 2^8 so that the quotient
fits; other 32-bit divisions keep the shift-and-subtract loop
(tests/c/t_div32.c).

`setjmp`/`longjmp` are hand-written (runtime/setjmp.asm, include/setjmp.h):
`jmp_buf` holds the registers a function must preserve (C10, D10, R4, R5),
SP, and the two-word return frame that `jsr` pushed (PC and SR), which is
saved because later calls overwrite that stack area; `longjmp` puts the
frame back and returns through it. Clang marks `setjmp` returns-twice, so
the function calling it keeps nothing in registers across the call; the
register restore is for its callers (tests/c/t_setjmp.c checks this case).

## Loops: address registers, MAC and hardware loops

Pointers are byte addresses, X memory is word addressed, and instruction
selection puts every i32 value in an accumulator. Left alone, each word
access in a loop computed its byte address in an accumulator, copied it to
an address register and shifted it (LSRA): about five instructions per
load, and the four accumulators ran out. Four passes change that (bench/
README.md has the cycle counts):

- **DSCWordAddr** (IR, after loop strength reduction): word and long
  accesses whose address advances by a constant number of bytes per
  iteration get a word-address induction variable w, with the address
  written as `(w << 1) + offset` next to each access. `SelectAddrW` then
  uses w as the base register directly. At most three such variables per
  loop: more cost spills (seen in a radix-2 FFT). The pass also copies
  16 -> 32-bit sign extensions into the blocks of the multiplies that use
  them, which LICM had hoisted out of loops.
- **DSCAGUOpt** (machine SSA): webs of pointer values (PHIs, copies,
  additions of a constant, LSRR #1, constants) that end up in address
  registers move to the AGU class, so the arithmetic becomes ADDA and the
  copies go. A definition that can't be done in the AGU (a pointer loaded
  from memory, as `f->h` for a loop over a struct's array) is an input:
  copied to an address register once, after its definition (2026-12-21;
  before, the whole web stayed in accumulators and every access paid a
  copy: an EF FIR's inner loop went from 7 instructions to 3). Then an
  access at offset 0 whose base is otherwise only incremented by the
  access size becomes `X:(Rn)+`.
- **IMPY.L / IMAC.L**: `mul (sext i16), (sext i16)` and its sum into an
  accumulator are single instructions. Every pair of FF1 registers encodes
  (manual, table A-8).
- **DSCHWLoops**: an innermost single-block loop without calls, whose
  counter has a computable trip count (a constant, a sign-extended
  16-bit bound with init 0 and step 2^k, or a down-counter from a sign- or
  zero-extended 16-bit n, or n - c for `for (i = c; i < n; i++)`, tested
  for zero after each decrement, the shape
  loop strength reduction gives `for (i = 0; i < n; i++)`, or a
  down-counter from n + c tested unsigned >= K after each decrement, the
  shape of `for (j = m - 1; j > 0; j--)`, whose count max(n + c - K + 1, 1)
  is computed in the preheader), becomes `DO count,END`. Before
  register allocation the preheader gets DOSETUP (a terminator, so copies
  at the end of the block come before it) and the loop ends with DOEND.
  After block placement the DO goes right before the body, at the end of
  the preheader or in a block of its own, and the instruction after the
  body is the end label. DO loads LC itself, so an interrupt can't fall
  between loading the count and starting the loop. Only innermost loops
  without calls: DO loops nest two deep in hardware, so a function never
  has more than one active and an interrupt handler adds at most one more.
  Loops of several blocks (branches inside the body) can become DO loops
  too with `-mllvm -dsc-hwloop-multiblock`: a DOTOP marker keeps the
  header from being tail-duplicated, and the final pass lays the body out
  header first and latch last with at least two instructions in the
  latch. Off by default: on the chip such loops lost iterations or hung
  (docs/hardware-findings.md 14), though the simulator runs them right.

A loop of exactly two post-increment word loads and an IMAC.L of the two
values goes one step further, after register allocation: a preload, then
`rep n-1` over a fractional MAC with a dual parallel read
(`mac Y1,X0,A X:(R0)+,Y1 X:(R3)+,X0`), then a last MAC. Fractional MAC
doubles each product; `asl` before and `asr` after keep the low 32 bits
exact (also for -32768 * -32768, which needs the 36-bit accumulator; tests
c/t_mac.c). The first read must go through R0, R1 or R4 and the second
through R3, so the pointers are renamed: into a free register, or R0/R1
is borrowed (its value parked in a free accumulator, or pushed on the
stack) and restored after. If the tap count is used again (an outer
loop), it is restored after REP's n-1. The accumulator must be A or B.
The pre-RA pass also hints R0, R3 and A for such loops. Dot product: 1.15
cycles per product; FIR: 2.16 per tap.

dsc-as checks the pipeline hazards between the last and the first
instruction of a DO loop (the manual says they apply across the loop's
back edge) and pads the end of the body.

With all four, the dot product's inner loop is

    do      Y0,.LBB2_2
    move.w  X:(R1)+,Y0
    move.w  X:(R0)+,Y1
    imac.l  Y1,Y0,A

Accesses at a loop-invariant, non-constant distance from another stream
(the two halves of an FFT butterfly, `x[k]` and `x[k + len/2]`, or two rows
of a matrix) share its induction variable: DSCWordAddr writes their address
as `(w + d) << 1` and instruction selection makes it `X:(Rn+N)`, with the
distance in N (in longs for long accesses: the hardware doubles N there,
docs/hardware-findings.md). A stream may also step by a loop-invariant
register (`ADDA Rm,Rn`, e.g. an FFT twiddle index). DSCAGUOpt moves the
copies of such loop-invariant values into address registers out of the loop.
The 64-point FFT went from 182 to 141 cycles per butterfly.

## The DSP56800EF floating-point unit (-mcpu=56800ef)

The EF core adds the EFPU: eight 32-bit registers F0-F7, FPCSR, and
single-precision arithmetic, compares and conversions (tools/isa/
dsc56800ef.py has the encodings, tools/isa/efpu.py the semantics the
simulator uses). `-mcpu=56800ef` (processor `56800ef`, feature `efpu`)
makes f32 a legal type in the FPR class:

- **ABI unchanged.** float arguments and results travel in A10/B10 (and
  on the stack) as 32-bit patterns, CCBitConvertToType<i32> in
  DSCCallingConv.td, so EF code calls EX libraries and the soft-float
  helpers and vice versa. FSPLD / FSPST move between accumulators (or Y)
  and F registers.
- **Loads and stores** use FSMLD.L / FSMST.L through a register
  (X:(Rn+d), and X:(Rn)+ for loads in loops, formed by DSCAGUOpt; there is
  no post-increment store) and in the frame (X:(SP-k) at the slot's low
  word, which is even: the X:(Rn+xxxx) form names a long by its low word,
  unlike MOVE.L X:(SP-k)). Absolute addresses (globals) and X:(Rn+N) have
  no EFPU form and go through an accumulator (MOVE.L, FSPLD / FSPST).
- **Constants**: the bit pattern into an accumulator, then FSPLD.
- **Compares**: FSCMPEQ / FSCMPGT / FSCMPLT set the CCR's N and Z (Z =
  equal for EQ, Z = not greater for GT, N = less for LT), then the usual
  branch or Tcc on EQ/NE/LT/GE. Ordered and unordered predicates are the
  same: EFPU results are never NaN, and NaN patterns compare as numbers.
  A run of selects on one condition that includes a float select (what
  SimplifyCFG makes of `if (x[i] > m) { m = x[i]; k = i; }`) becomes one
  branch with PHIs before instruction selection (DSCSelectBranch): one
  compare instead of one per select, and no Tcc for the integer one.
  A lone float select is a branch diamond on the F registers (SelectF32, the
  custom inserter of Select16/32: a Bcc and an FSFLD; 2026-12-21; before,
  the bit patterns went through a Tcc on A and B, which saved and
  restored both accumulators when they were live; in a loop of one block
  it stays that Tcc, so the loop can still become a DO loop), except
  clamps against
  a constant other than +-0 (`x > c ? c : x`, and a nested
  `x > hi ? hi : x < lo ? lo : x` with lo <= hi), which become FSMIN /
  FSMAX: equal nonzero values have equal bits, so the result is the
  select's (tests/c/t_fclamp.c); only an x holding a NaN bit pattern,
  which EFPU arithmetic never produces, gives the constant where the
  select would compare it as a number. Against 0 the select stays,
  since FSMAX may return the other zero. bench/float's control step (three
  clamps) went from 84 to 49 simulated cycles (the timing model of the
  time; 68 on the present one).
- **Multiply-add**: `a * b + c` (fmul then fadd, or llvm.fmuladd, which
  the backend splits) becomes FSMADD when the product has no other use;
  FSMADD rounds the product and then the sum, exactly the two C
  operations. Likewise `a * b - c` (FSMSUB) and `-(a * b + c)` (FSNMADD).
  `c - a * b` is not FSNMSUB: that computes -(a*b - c), which is -0
  where C gives +0.
- fmaxnum / fminnum (`__builtin_elementwise_maxnum`) are FSMAX / FSMIN;
  sqrt is FSSQRT (`__builtin_elementwise_sqrt`, which never calls
  sqrtf for errno). int <-> float conversions are FSCFSI / FSCFUI /
  FSCTSIZ / FSCTUIZ (16-bit integers go through 32 bits); 64-bit ones
  and everything with double stay library calls.
- Interrupt handlers also save the F registers they use, and the FPCSR
  when their EFPU arithmetic changes it (FSSST / FSSLD through A10, which
  is then saved too): the handler's flags don't leak into the interrupted
  code. The handler runs with the interrupted code's rounding mode; one
  that needs a particular mode sets it (efpu_set_rounding). Tests:
  tests/c/t_irqf.c (float work in a PIT0 handler while main keeps floats
  in F registers, on the simulator; without the handler's F-register
  restores 13 of its 35 results differ from the host's, without the FPCSR
  restore its flag check fails), test_efpu_codegen test_interrupt_fpcsr.
- FPCSR: EFPU arithmetic, conversions and compares use and define it
  (rounding mode in, flags out); it is reserved, and inline asm can
  clobber it ("fpcsr"). Inline asm takes floats in F registers with the
  `f` constraint; clang knows f0-f7 and fpcsr as register names.
  include/dsc_efpu.h wraps the FPCSR (rounding mode, sticky flags) and
  the half-precision conversions (with a portable C version of the
  latter for other targets; tests/c/t_half.c). SelectionDAG scheduling
  doesn't order arithmetic against FPCSR writes by itself, so code that
  switches rounding modes passes its results through EFPU_ORDER(x).
- **Half precision**: `_Float16` (and `__fp16`, storage only) on both
  cores: a 16-bit IEEE half in memory and argument registers, arithmetic
  in float, rounded back to half at each result. The conversions are
  FSCFH / FSCTH on the EF (inline), compiler-rt's __extendhfsf2 /
  __truncsfhf2 (runtime/) on the EX. In the normal half range (2^-14 ..
  65504) both give the same bits as the host's gcc (tests/c/t_float16.c);
  beyond it the EX follows IEEE (infinities, subnormal halves) and the EF
  its EFPU (+-65504, subnormals flushed; as dsc_efpu.h's
  efpu_f32_to_f16 does on any target). Before this, `__fp16` stopped
  instruction selection on the EF (test_efpu_codegen test_half).
- **Math library**: include/dsc_math.h and runtime/libm.c (single
  precision, standard names; sqrtf is FSSQRT on the EF). It is plain C,
  so the EF's version is just the EF compiler's: tests/c/t_libm.c gives
  the host build's bits at -O2, -O0 and -Os. Writing it found a crash: the
  DAG combiner turns a select between two float constants into a load
  from a constant-pool table, which the backend has no lowering for;
  DSCTargetLowering::reduceSelectOfFPConstantLoads now declines that
  (test_efpu_codegen test_select_of_float_constants).
- **CORDIC**: no compiler support beyond inline asm. include/dsc_cordic.h
  has the functions of the manual's tables (sincos, atan2 with the
  magnitude, sinh/cosh/exp, atanh, sqrt and ln) as crdpld / crdpst on the
  EF and as the same algorithm in C elsewhere. The CORDIC registers are
  not saved by the compiler: an interrupt handler that uses them must.
- **dsc-as**: no EFPU instruction is moved into a delay slot (whether the
  coprocessor may run there isn't documented, and the filler doesn't
  track F registers: a store of F0 hopped over the FSPLD that set it
  before this rule).
- **Denormal mode**: the driver passes
  -fdenormal-fp-math-f32=preserve-sign for -mcpu=56800ef (the EFPU reads
  denormal inputs as zero and flushes denormal results to a signed zero).
  Under the IEEE default the optimiser folds (a - b > 0) into (a > b),
  which differs when a - b underflows.

Differences from IEEE: no infinities, NaNs or denormals (overflow gives
+-FLT_MAX, underflow 0, special inputs give defaults), so tests/c's
t_ieee is skipped for the EF. Everything else in tests/c passes on the
simulator with -mcpu=56800ef, and tests/c/t_efpu.c exercises the EFPU
paths (multiply-add chains, compares, conversions, spills, float structs).

