# DSC toolchain for the NXP MC56F83000-EVK (Linux, x86-64)

A small, self-contained C toolchain for the MC56F83789 (DSP56800EX core) on
the MC56F83000-EVK, running natively on Linux: compile, flash, run and
inspect a C program from the command line, with open tools only.

| Piece | What it is |
|---|---|
| `bin/clang`, `bin/llc` | Clang/LLVM 23.1.6 with a new DSC backend (`--target=dsc`) |
| `bin/dsc-as` | assembler that also lays out the program (code in P flash, data in X RAM); there is no separate linker |
| `bin/dsc-objdump` | disassembler |
| `bin/dsc-probe` | talks to the board's on-board OSJTAG probe over USB: flash, run, halt, step, registers, memory |
| `bin/uart-console` | the board's UART (needs `picocom`) |
| `runtime/` | startup code, libgcc-style helpers, `printf`, soft float |
| `examples/hello-c` | blinks the green LED and prints over the UART with `printf` |

## Quick start

    sudo apt install python3-usb picocom       # pyusb and a terminal for the UART
    sudo cp udev/60-mc56f83000-evk.rules /etc/udev/rules.d/ && sudo udevadm control --reload
    # plug the board in at J8 (USB only; leave the barrel jack alone);
    # if it was already plugged in, unplug and replug it so the rule applies

    cd examples/hello-c
    make            # C -> assembly (clang) -> image (dsc-as): build/hello.bin
    make flash      # program the flash through the probe and run
    make uart       # watch the output: banner, dots, seconds

Debugging, minimal: `make halt`, `make step`, `make regs`, `make go`,
`make reset`, and `bin/dsc-probe read x ADDR N` for memory. Source-level
debugging (gdb) does not exist yet; `build/hello.lst` maps addresses to
assembly and `build/hello.s` is the compiler output.

## The C model

`char` 8 bits, `short`/`int` 16, `long` 32, `long long` 64, pointers 32 (24
used), `float` IEEE single in software. Registers and calls follow
a fixed register convention. All data pointers are byte addresses; a peripheral
register at X word address `a` is `*(volatile uint16_t *)(a * 2)` (see
`DSC_REG16` in `include/mc56f83789.h`). Details: `docs/compiler-notes.md`
and `docs/README.md`.

Status: the compiler passes differential tests against gcc on the chip
(about 11,500 results over integer, float and double arithmetic,
structs, calls, varargs, interrupts, printf). It is young: no debug info, no jump tables, no hardware
multiply yet, and a single-file "link" by dsc-as.

## Things worth knowing

- `docs/hardware-findings.md`: pipeline behaviour found on this chip that
  the assembler works around.
- `docs/probe-firmware.md`: a factory-fresh board may need a one-time probe
  firmware update (`bin/osjtag-update`).
- `bin/clang` and `bin/llc` are static except for glibc and need glibc 2.38
  or newer (Ubuntu 24.04, Debian 13, Fedora 39 or later). Elsewhere, build
  from source with `compiler/setup.sh`.
- Always pass `--target=dsc` to clang (the Makefiles do).
