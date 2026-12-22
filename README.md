# Open toolchain for the DSP56800E/EX (NXP 56800 digital signal controllers)

An open, Linux-native C toolchain for NXP's 56800E/EX family of digital
signal controllers, developed and tested on the **MC56F83000-EVK**
(MC56F83789). Everything runs from the command line and Makefiles, with
open-source tools only.

| Piece | What |
|---|---|
| `compiler/` | an LLVM backend (`-mtriple=dsc`) and Clang target (`--target=dsc`) for the DSP56800EX, on LLVM 23.1.6 |
| `tools/dsc-as` | assembler; also lays out code (P flash) and data (X RAM) and inserts the NOPs the pipeline needs |
| `tools/dsc-objdump` | disassembler |
| `tools/dsc-sim` | instruction-set simulator (56800EX, and the 56800EF's floating-point unit) |
| `tools/dsc-probe` | flash, run, halt, step, registers and memory through the board's on-board OSJTAG probe (USB, pyusb) |
| `tools/osjtag-update` | update the probe's (JM60) firmware through its USB bootloader |
| `tools/uart-console` | the board's UART |
| `runtime/` | startup code, integer helpers, `printf`, string functions, single-precision math (`include/dsc_math.h`: sinf, expf, sqrtf...); soft float from compiler-rt |
| `include/` | MC56F83789 register addresses (assembly and C) |
| `examples/` | `hello-asm`, `hello-c` (LED blink + `printf`), `nop-tests` (pipeline experiments) |
| `isa/opcodes.json` | the instruction set as data, from the public DSP56800E/EX reference manual |

## Quick start

Step-by-step walkthrough (build, flash, UART, debugging): **[HOWTO.md](HOWTO.md)**.


Prebuilt binaries: see the Releases page (Linux x86-64). From source:

    compiler/setup.sh                  # clone LLVM 23.1.6, apply the patch, build clang + llc (hours)
    sudo cp udev/60-mc56f83000-evk.rules /etc/udev/rules.d/
    pip install pyusb                  # or: apt install python3-usb
    cd examples/hello-c
    make LLVM=../../../llvm-build/bin  # build/hello.bin
    make flash                         # program and run
    make uart                          # watch the output

## Testing

- `make test`: assembler/disassembler unit tests (no hardware).
- `tests/c/run.py`: differential C tests. Each `tests/c/t_*.c` is compiled
  with the host's gcc and with clang for the DSC, run on the board through
  the probe, and every result is compared (99 programs, about 27,000 results, at -O2 and -O0:
  integer, float and double arithmetic, DSP fixed point, structs, calls,
  varargs, interrupts, printf...).
- `tests/gdb/run.py`: drives `tools/dsc-gdb` in batch mode against a demo
  program at -O0 and -O2 and checks breakpoints, stepping, backtraces and
  printed values (needs the board).
- `bench/run.py`: benchmarks on the board at 100 MHz with a cycle counter
  (bench/README.md). CoreMark: 1.05 CoreMark/MHz at -O2, validated; DSP
  kernels, e.g. a Q15 dot product at 1.15 cycles per MAC.
- `tests/ll/run_ll.py`: LLVM IR functions called from an assembly harness on
  the board.

## Libraries

`libs/` holds three fixed-point DSP libraries, each function in C and in hand-written
56800EX assembly, bit-exact with each other on the MC56F83000-EVK (see
libs/README.md for the function lists, cycle counts and accuracy):

- `libs/core` (`dsp_`, 58 functions): math, filters, PI/PID/PR and other
  controllers, PLLs, ramps, transforms and modulation shared by both;
- `libs/mclib` (`mc_`, 71): motor control: FOC pieces, observers, position
  sensors, BLDC / stepper / SRM, field weakening, identification;
- `libs/pclib` (`pc_`, 73): power conversion: PFC, DC-DC (LLC, DAB, PSFB,
  ...), grid-tie and grid-forming inverters, MPPT, battery management,
  frequency response analysis.

`libs/flib` adds single-precision versions for the DSP56800EF (below).

    cd libs && make host-test          # every function against double precision
    cd libs/mclib && make board-test   # C vs asm on the board, cycles per call

## DSP56800EF (floating-point core)

The DSP56800EF (MC56F80xxx) is the EX core plus a single-precision
floating-point unit (EFPU) and a CORDIC coprocessor. The toolchain
supports it, verified on an instruction-set simulator: no EF board was
available, so the simulator's integer side was checked against the EX
board and its float side against IEEE arithmetic on the host.

- `--cpu=56800ef` for `tools/dsc-as` and `tools/dsc-objdump` (EFPU and
  CORDIC instructions; rejected without it).
- `clang --target=dsc -mcpu=56800ef`: float arithmetic, compares and
  conversions on the EFPU instead of soft float. The calling convention
  is unchanged, so EF and EX code link together. Denormals flush to zero
  (as the EFPU does); there are no infinities or NaNs.
- `tools/dsc-sim prog.bin --cpu=56800ef` runs an image
  ([docs/simulator.md](docs/simulator.md)); `make sim-test` runs the C
  tests on it, with `TFLAGS=-mcpu=56800ef` for the EF.
  `tools/dsc-gdb --sim --cpu=56800ef prog.bin` debugs EF code at source
  level on the simulator (breakpoints, watchpoints, stepping, the F
  registers).
- `_Float16` (half precision: FSCFH / FSCTH on the EF, compiler-rt on
  the EX), `include/dsc_math.h` (sinf, atan2f, expf, logf, powf, sqrtf on
  FSSQRT and the rest of C99's float functions: runtime/libm.c, the same
  bits on every core; errors and cycles in bench/README.md),
  `include/dsc_efpu.h` (rounding mode, flags, half precision) and
  `include/dsc_cordic.h` (sin/cos, atan2 and magnitude, sinh/cosh, exp,
  atanh, sqrt and ln on the CORDIC, with a bit-identical C version for
  other targets). The CORDIC model's internal rounding is not documented
  by the manual, so on silicon the last bits may differ.
- `libs/flib`: single-precision versions of core/mclib/pclib kernels, in
  C and EFPU assembly, with the same bits on the host, the EX board (soft
  float) and the simulated EF.

Details: "The DSP56800EF floating-point unit" in
[docs/compiler-notes.md](docs/compiler-notes.md).

## Documentation

- [compiler/README.md](compiler/README.md): compiler status and design
- [docs/compiler-notes.md](docs/compiler-notes.md): C data model and calling convention
- [docs/simulator.md](docs/simulator.md): the instruction-set simulator
- [docs/hardware-findings.md](docs/hardware-findings.md): pipeline behaviour measured on the chip
- [docs/probe-protocol.md](docs/probe-protocol.md), [docs/probe-firmware.md](docs/probe-firmware.md): the debug probe
- [isa/README.md](isa/README.md): instruction encoding notes

## Licenses

Tools, runtime, examples and docs: MIT. The LLVM backend in `compiler/` is
meant for LLVM and uses its license (Apache-2.0 with LLVM exceptions).
Register definitions come from NXP's BSD-3-Clause device headers. See
`release/LICENSES.md`.
