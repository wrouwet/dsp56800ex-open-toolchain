# C compiler: Clang + an LLVM backend for the DSP56800E/EX

Status: compiles C for the MC56F83789 and **passes differential tests on the
chip**: `tests/c/run.py` builds each `tests/c/t_*.c` with host gcc and with
clang for the DSC, runs it on the board through the probe and compares every
result (16/32/64-bit integer arithmetic, shifts, compares, division, bit
operations, chars and strings, structs, calls, control flow, soft float).
`tests/ll/run_ll.py` calls llc-compiled IR functions from an assembly
harness. `examples/hello-c` runs on the board.

## Layout

| Path | What |
|---|---|
| `llvm/DSC/` | the LLVM target (`-mtriple=dsc`), symlinked into `llvm-project/llvm/lib/Target/DSC` |
| `clang/DSC.{h,cpp}` | Clang target info (`--target=dsc`), symlinked into `clang/lib/Basic/Targets/` |
| `patches/llvm-23.1.6-dsc.patch` | the few changes to LLVM itself: `Triple::dsc`, its DataLayout, runtime libcalls, Clang target registration, and one fix: `LiveRegSet` sized its register-unit range by the number of registers, which is smaller than the number of units here (MachineSink's pressure check asserted) |
| `setup.sh` | clones LLVM 23.1.6, applies the patch, links the sources and builds `clang` and `llc` |
| `tests/` | LLVM IR smoke tests |

Building from scratch takes a few hours on 4 cores:

    compiler/setup.sh            # -> ../llvm-build/bin/clang, llc

## Flow

    clang --target=dsc -O2 -S foo.c -o foo.s      # C -> dsc-as assembly
    dsc-as -o app.bin crt0.asm foo.s ...          # assemble + lay out
    dsc-probe flash 0 app.bin

There is no linker yet: dsc-as assembles all sources of a program together and
lays out the sections itself (code in P memory, data in X memory). See
`examples/hello-c`.

## Model (details in docs/compiler-notes.md)

- `char` 8 bits, `short`/`int` 16, `long` 32 (aligned to 4 bytes), pointers 32
  bits (24 used).
- **All data pointers are byte addresses.** Byte accesses use the `.BP`
  instructions directly; word and long accesses shift the pointer right once
  (`asra`). Globals are accessed by absolute address and frame slots via
  `X:(SP-k)`, so neither needs the shift.
- In the assembly, data labels are word addresses (like everywhere in
  dsc-as); the compiler writes a byte pointer to a global as `sym*2`.
- Registers: 16-bit arguments in Y0, Y1, A1, B1; 32-bit in
  A, B; pointers in R2, R3; results in Y0 / A / R2; struct-return address in
  R0. C10, D10, R4 and R5 are callee-saved.
- 16-bit values live in X0, Y0, Y1 or an accumulator's FF1 word. The backend
  keeps FF0 zero for such values, so whole-accumulator ADD/SUB/NEG give the
  right 16-bit result; stores use `A1` (no saturation).
- The stack grows upward and SP stays odd (frames are an even number of
  words).
- Multiply, divide and remainder call libgcc-named helpers
  (`runtime/libgcc.c`); 64-bit helpers and soft float come from compiler-rt's
  C sources (compiled by this compiler, see `tests/c/run.py`).
- 16-bit accumulator registers (A1...) are aliases of the 32-bit ones (A10...),
  not sub-registers: a word write to an accumulator clears FF0, and treating
  A1 as part of a live A10 let the register coalescer corrupt longs.
- Unsigned > and <= are rewritten to CC/CS conditions (HI/LS need OMR.CM).
- Variable-length arrays and `alloca` use R5 as a frame pointer (SP+1);
  SP is only read and written with TFRA/ADDA, because MOVE.L between SP
  and an accumulator doesn't work on the chip. Computed goto jumps through N.
- 16- and 32-bit multiplies use IMPY.W and IMPY32 (low half of the
  product, no saturation, measured on the chip). Only some register pairs
  encode; MUL16P and MUL32P are expanded after register allocation into an
  encodable form, saving two registers on the stack in the worst case
  (MUL32P's operands are allocated to A, B or C, which IMPY32 can encode,
  so that case is left for x * x in B).
  32 x 32 -> 64 products (SMUL_LOHI / UMUL_LOHI, so also every i64
  multiply) use IMPY64 / IMPY64UU: upper half in the destination, lower
  half in Y (MUL64SP / MUL64UP, expanded the same way).
- 64-bit add / subtract use ADDC/ADDE (SUBC/SUBE): ADD then ADC Y,A. With
  OMR.CM clear the carry comes out of bit 35; operands are sign-extended
  (SXT.L) first, which makes it the carry out of bit 31.
- Dense switches use jump tables: `.long` code labels in .rodata, the entry
  loaded through its byte address and jumped to with JMP (N).
- Atomics become calls to runtime/atomic.c, which masks interrupts.
- `__attribute__((interrupt))` handlers: save what they modify, return with
  RTI (docs/compiler-notes.md).
- Inline assembly with operands: "r" (Y0/Y1/X0, or an accumulator for
  32-bit values), "a" (address registers), immediates; see
  docs/compiler-notes.md.
- The DataLayout has no aggregate alignment (`a:16` would make LLVM pad
  structs of chars differently from clang); globals and stack slots are
  word-aligned by MinGlobalAlign and the frame lowering instead.

- `-mcpu=56800ef` compiles for the DSP56800EF: float arithmetic,
  compares, min/max, square root, multiply-add and int conversions use
  the floating-point unit (F0-F7) instead of soft float, and
  `__DSP56800EF__` is defined. Floats are still passed and returned in
  A/B, so EX and EF code link together. Assemble the output with
  `dsc-as --cpu=56800ef`; there is no EF chip here, so it is tested on the
  simulator (`TFLAGS=-mcpu=56800ef tests/c/run_sim.py`,
  docs/compiler-notes.md).

## Not done yet

- An ELF object format and linker; MAC/fractional multiplies for DSP
  code are only reachable through inline assembly.
- Debug information covers lines, variables and types (`-g`, see
  docs/compiler-notes.md); there is no call frame information, so
  tools/dsc-gdb unwinds the stack by reading each function's prologue.
