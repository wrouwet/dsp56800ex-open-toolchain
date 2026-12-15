# How to: compile, flash, run and debug hello_world on the MC56F83000-EVK

This walks through `examples/hello-c` step by step: a C program that blinks
the board's green LED every 250 ms and prints over the UART with `printf`.
Every command is shown, plus what it does and what you should see.

## 0. What you need

- An NXP **MC56F83000-EVK** and a USB cable for its **J8** connector (the
  on-board OSJTAG debug probe, which also provides the UART). The board is
  powered from USB; leave the barrel jack alone.
- A Linux PC, x86-64.
- Python 3 with **pyusb**, `make`, and picocom for the UART (pyelftools
  too, for the source-level debugger). The compiler
  is native, but the assembler, the probe tool and the UART helper are
  Python scripts, and the probe tool uses pyusb to reach the board:

      sudo apt install python3 python3-usb python3-pyelftools picocom make   # Debian/Ubuntu
      # Fedora: sudo dnf install python3-pyusb python3-pyelftools picocom make
      # in a virtualenv/conda, or any distribution: pip install pyusb

  Check: `python3 -c "import usb.core; print('pyusb ok')"`. If `python3`
  is a virtualenv or conda Python, install pyusb with its `pip`: it does not
  see the apt package. Without pyusb, `make flash` stops with
  *No module named 'usb'*.

## 1. Get the toolchain

Either:

**a) Prebuilt** (Releases page of this repository):

    tar xf dsc-toolchain-<date>-linux-x86_64.tar.xz
    cd dsc-toolchain-<date>-linux-x86_64
    bin/clang --version                  # clang version 23.1.6 ...

The tarball has the same layout as this repository plus `bin/` (clang,
llc and wrappers for the tools). The commands below work from its top
directory.

**b) From source** (a few hours on 4 cores, about 5 GB of disk):

    git clone https://github.com/wrouwet/dsp56800ex-open-toolchain.git
    dsp56800ex-open-toolchain/compiler/setup.sh

`setup.sh` clones LLVM 23.1.6 next to the repository (`../llvm-project`),
applies `compiler/patches/llvm-23.1.6-dsc.patch`, links the DSC backend
sources in and builds `clang` and `llc` into `../llvm-build/bin`. The
Makefiles find them there.

## 2. Give your user access to the board

Linux lets only root open USB devices unless a udev rule says otherwise.
The rule in `udev/` opens the probe to the `plugdev` group and to whoever
is logged in at the desktop, and names the board's UART `/dev/mc56f-uart`:

    sudo cp udev/60-mc56f83000-evk.rules /etc/udev/rules.d/
    sudo udevadm control --reload
    sudo usermod -aG plugdev,dialout $USER     # for SSH / no desktop session; then log in again

A rule applies when the device is plugged in, so **unplug and replug** the
board if it was already connected. Without this step `make flash` stops
with *usb.core.USBError: access denied (insufficient permissions)*.

Plug the board in at J8 and check:

    lsusb | grep 15a2
    # Bus 001 Device 012: ID 15a2:005e Freescale Semiconductor, Inc. OSBDM - Debug Port

    python3 tools/dsc-probe info
    # probe: hw 0x10 sw 0x01 build 31 rev 27 target type 5 board id 0x29
    # chip JTAG ID: 0x0b34561d
    # core: running

The udev rule also creates `/dev/mc56f-uart`, the board's UART.

If `dsc-probe info` can't reach the chip on a factory-fresh board, its probe
may need a one-time firmware update: see `docs/probe-firmware.md`.

## 3. The program

`examples/hello-c/hello.c`:

1. sets the clocks: the 48 MHz internal RC oscillator, bus at 24 MHz;
2. enables clocks to GPIO ports D and F, the UART (QSCI2) and the timer (PIT0);
3. makes GPIOF9 (green LED) an output and puts the UART pins in peripheral mode;
4. sets the UART to 115200 baud and PIT0 to roll over every 250 ms;
5. prints a banner with `printf`, then loops: toggle the LED, print a dot
   (every 8th time the elapsed seconds instead), wait for the timer.

Peripheral registers are accessed with `DSC_REG16(address)` from
`include/mc56f83789.h`. Register addresses on this chip are 16-bit **word**
addresses in X memory, while C pointers hold **byte** addresses, so the macro
multiplies by 2.

`printf` comes from `runtime/printf.c`. It sends each character to
`__dsc_putchar()`, which hello.c implements with the UART.

## 4. Build

    cd examples/hello-c
    make

That runs three kinds of steps; here they are by hand.

**4a. Compile C to assembly** with clang's DSC backend:

    ../../bin/clang --target=dsc -O2 -ffreestanding -fno-builtin -I../../include \
        -S hello.c -o build/hello.s

(From a source build, use `../../../llvm-build/bin/clang`.)
`build/hello.s` is readable DSP56800EX assembly, for example the timer wait:

    .LBB0_7:
        move.w  X:$e100,Y1
        bfclr   #$fffb,Y1
        tst.w   Y1
        beq     .LBB0_7

- `-ffreestanding -fno-builtin`: no hosted C library; the compiler must not
  turn loops into library calls.
- `--target=dsc`: 16-bit `int`, 32-bit `long` and pointers.

**4b. The runtime** (`make -C ../../runtime`): startup code, integer helpers
(`libgcc.c`), `memcpy` and friends (`string.c`), `printf.c` and compiler-rt's
soft-float and 64-bit helpers, compiled the same way into `runtime/build/*.s`.
The release tarball ships them prebuilt.

**4c. Assemble and lay out** with `dsc-as`. There is no separate linker:
`dsc-as` assembles all files of the program together, places code in P
flash and data in X RAM, and inserts the NOPs the pipeline needs. Files
given with `-L` are libraries: they are only included if the program uses
something they define (here: `printf` and the integer helpers it needs):

    python3 ../../tools/dsc-as -o build/hello.bin -l build/hello.lst \
        ../../runtime/crt0.asm build/hello.s \
        $(for f in ../../runtime/build/*.s; do echo -L $f; done)

- `runtime/crt0.asm`: the vector table, the flash configuration word at
  P:0200 (do not change it: a wrong FSEC value secures the chip), and the
  startup code that copies initialized data into RAM, clears `.bss`, sets
  the stack and calls `main`.
- `build/hello.bin`: the flash image, raw 16-bit little-endian words from P:0000.
- `build/hello.lst`: every line with its address and code words, then the
  symbol table. Use it to find where a function or variable lives.

## 5. Flash and run

    make flash
    # programmed 3104 words at P:000000 in 3.8 s
    # verified
    # running

`dsc-probe flash 0 build/hello.bin` loads a small programming agent into the
chip's RAM, streams the image to it over JTAG, verifies it, resets the chip
and lets it run. After reset the chip's boot ROM runs for a moment, then the
program starts: the green LED blinks four times a second.

## 6. Watch the UART

The board has no separate serial cable: the chip's UART (QSCI2) is wired to
the on-board OSJTAG probe, which also appears on the PC as a USB serial port
(USB CDC-ACM, driver `cdc_acm`, built into all common distributions). Plug in
J8 and Linux creates `/dev/ttyACM0` (or ACM1, ...); with the udev rule from
step 2 it is also called `/dev/mc56f-uart`. Check:

    ls -l /dev/mc56f-uart /dev/ttyACM*
    # lrwxrwxrwx ... /dev/mc56f-uart -> ttyACM0
    # crw-rw----+ 1 root plugdev 166, 0 ... /dev/ttyACM0

The settings are 115200 baud, 8 data bits, no parity, 1 stop bit (8N1), no
flow control. `make uart` runs `tools/uart-console`, which opens the port
with **picocom** in this terminal (and reconnects after a reset or replug):

    sudo apt install picocom          # Fedora: sudo dnf install picocom
    make uart
    # [uart-console] /dev/mc56f-uart at 115200 8N1; quit with Ctrl-A Ctrl-X, then Ctrl-C
    # hello world from MC56F83789, built with clang on Linux
    # ....... 2 s
    # ....... 4 s

Quit picocom with **Ctrl-A Ctrl-X**, then Ctrl-C to stop `uart-console`.
Press the board's reset button (or `make reset`) to see the banner again.

Any other terminal program works the same way, for example:

    picocom -b 115200 --imap lfcrlf /dev/mc56f-uart
    screen /dev/mc56f-uart 115200                  # quit: Ctrl-A k
    python3 -m serial.tools.miniterm /dev/mc56f-uart 115200   # needs pyserial

Only one program can have the port open at a time. If it opens but stays
silent: you may not be allowed to open it (step 2: the udev rule, or the
`dialout` group and a new login), another program has it, or on some
distributions ModemManager probes new serial ports for a few seconds after
plugging in; wait, or `sudo systemctl stop ModemManager`.

## 7. Debug

### 7a. Source-level debugging with dsc-gdb

`tools/dsc-gdb` is a command-line debugger with gdb's commands. It talks to
the chip through the on-board probe (like `dsc-probe`) and reads the debug
information that `clang -g` produces; `dsc-as` writes it next to the image
as `build/hello.dbg`. The Makefile always compiles with `-g` (it doesn't
change the code). It needs pyelftools to read variables and types:

    sudo apt install python3-pyelftools        # or: pip install pyelftools

Optimized code (the default `-O2`) keeps variables in registers and inlines
small functions, so lines are skipped and some variables are
`<optimized out>`. For stepping that follows the source, build at `-O0`:

    make clean all OPT=-O0 && make flash
    make gdb                                   # tools/dsc-gdb build/hello.bin

A session:

    (dsc-gdb) break hello.c:61
    Breakpoint 1 at P:0002a8: hello.c:61
    (dsc-gdb) run
    Breakpoint 1, main () at hello.c:61
    61          if (ticks % 8 == 7)
    (dsc-gdb) print ticks
    ticks = 0
    (dsc-gdb) continue
    Breakpoint 1, main () at hello.c:61
    61          if (ticks % 8 == 7)
    (dsc-gdb) print ticks
    ticks = 1
    (dsc-gdb) next
    64              uart_putc('.');
    (dsc-gdb) next
    65          wait_tick();
    (dsc-gdb) step
    28      while (!(DSC_REG16(PIT0_BASE + PIT_CTRL) & PIT_CTRL_PRF))
    (dsc-gdb) bt
    *#0  P:0002ca in wait_tick () at hello.c:28
     #1  P:0002c1 in main () at hello.c:66
    (dsc-gdb) finish
    Run till exit from wait_tick ()
    66      }
    (dsc-gdb) list
    ...
    (dsc-gdb) quit

`run` resets the chip and runs to the first breakpoint; `start` runs to
`main`. Ctrl-C stops a running program. The commands:

| Command | What it does |
|---|---|
| `break LOC`, `tbreak LOC`, `delete [N]`, `info breakpoints` | breakpoints; LOC is `function`, `file.c:LINE`, `LINE` or `*ADDRESS` |
| `break LOC if COND`, `condition N [COND]`, `ignore N COUNT` | stop only when COND is true (e.g. `n == 2 && !done`); pass the next COUNT crossings. The core stops at each crossing to test it, a few milliseconds each |
| `watch EXPR` | stop when the value changes: in hardware (full speed) for one watchpoint of up to two words with no breakpoint enabled, otherwise `continue` single-steps (a few hundred instructions a second) |
| `rwatch EXPR`, `awatch EXPR` | hardware read / read-or-write watchpoint (same conditions) |
| `watch EXPR if COND`, `condition N COND`, `disable`/`enable N` | conditional watchpoints; `disable` and `enable` take watchpoint numbers too (disabling the breakpoints frees the comparator for a hardware watch) |
| `run`, `start`, `continue`, `halt` | reset and run; run to `main`; resume; stop |
| (program end) | when `main` returns, crt0's `done` loop executes DEBUGHLT: dsc-gdb prints `[Inferior 1 (program) exited with code N]` (N from Y0, also in `$_exitcode`) and refuses to continue until `run`/`start`/`jump`. An interrupt without a `__vec_N` handler stops in `unexpected_irq` with the vector number (from INTC_CTRL.VAB) and where it was taken; `up` shows the interrupted frame |
| `step`, `next`, `finish`, `until LOC` | source line into / over calls; run until the function returns (prints the return value); run to LOC |
| `jump LOC` | continue at LOC (registers and stack unchanged, so stay in the current function) |
| `stepi`, `nexti`, `disassemble` | machine instructions |
| `print [/x] EXPR`, `display EXPR`, `set var X = V` | variables (locals, arguments, globals), `s->pts[2].y`, `*p`, `&v`, `table[i] + 1`, `$a1`, `$pc`, casts such as `*(unsigned short *)0x1c200` (pointers hold byte addresses: that is X:$E100), `table + 1`, function calls such as `sum(table, 5)`, `table[1]@3` (three elements from `table[1]`), comparisons and `&& || !` |
| `print` operators | C operators with C precedence: arithmetic, comparisons, `&& \|\| !`, bitwise `& \| ^ ~`, shifts, `?:`, casts, `= += \|= ...` (also on `$reg`, e.g. `set var $sr = $sr & ~0x300` unmasks interrupts) |
| `$1`, `$`, `$$`, `$$N`, `show values` | gdb's value history: each `print` keeps a copy of its value (`print` shows the expression rather than `$N`; `show values` lists the numbers) |
| `call FUNC(ARGS)` | run a function of the program and print what it returns |
| `ptype EXPR`, `whatis EXPR` | the type of an expression; `ptype` lists struct members and enum values |
| `info locals`, `info args`, `info registers [NAMES]`, `x/8xh ADDR` | variables, core registers, memory (`/b` bytes at byte addresses, `/h` words at word addresses, `x/s p` the string a `char *` points to) |
| `backtrace [full] [N\|-N]`, `up`, `down`, `frame N`, `frame function NAME`, `frame apply all\|N CMD` | call stack (`full` adds each frame's locals; N innermost or -N outermost frames); select a frame by number or function; run a command in each frame |
| `list [LOC]` | source |
| `find[/b/h/w] START, END\|+LEN, VALUES`, `dump binary memory FILE START END`, `restore FILE binary ADDR` | search X memory (`find &table, +10, 30, 40`, `find/b &buf, +64, "abc"`; byte addresses), save it to a file, load a file into it |
| `define NAME` ... `end`, `source FILE`, `commands [N]` ... `end` | your own commands (`$arg0`, `$argc`); run the commands in a file; commands to run when breakpoint N stops |
| `if EXPR` ... `else` ... `end`, `while EXPR` ... `end`, `loop_break`, `loop_continue` | control flow in scripts, user commands and breakpoint commands (`set $i = 0` then `while $i < 5` ... `set $i = $i + 1` ... `end`) |
| `info line [LOC]`, `info scope LOC` | the code addresses of a source line (sets `$_`, so `x/4i $_` follows); the variables visible at LOC and where each lives (stack offset, register, or the ranges of an optimized variable) |
| `info io`, `info io BLOCK [REG...]` | the peripheral blocks that include/mc56f83789.inc names; a block's registers read from the chip, with the named bits and fields decoded (`info io occs ctrl`). Data registers are read only when named (a read can take a byte from a FIFO), and a block whose clock is gated may not answer |
| `save breakpoints FILE` | write the breakpoints (conditions, ignore counts, commands, disabled ones) as commands for `source FILE` |
| `monitor reset`, `monitor hwreset` | reset and stop at the reset vector; pulse the RESET pin |

Batch use (scripts, CI): `dsc-gdb --batch -ex "break main" -ex run -ex
"info locals" build/hello.bin`. In batch mode a `run` or `continue` gives up
after 120 s (`--timeout`). `tests/gdb/run.py` tests the debugger this way.

At `-O2` small functions are inlined. A breakpoint on such a function stops
in its first inlined copy, and `bt` shows each inlined call as its own frame
(`sum () (inlined into twice)`), with the caller at the call's line; `up`
and `down` move between them. `finish` doesn't work in an inlined frame
(use `next` or `until`).

How breakpoints work, and their limits:

- The core's EOnCE unit gives two hardware breakpoints. Code runs from
  flash, so there are no software breakpoints. With more breakpoints set,
  the first two enabled ones are armed. `next`, `finish` and `until` use one
  comparator for their own stop; a breakpoint in the called function still
  stops them (with the first enabled breakpoint on the other comparator).
- The comparator triggers on instruction *fetches*, and the core stops after
  the matching instruction has run. A breakpoint therefore stops just after
  the first instruction of its line. The pipeline also fetches instructions
  it doesn't execute (the one after a taken branch); dsc-gdb recognises such
  stops by where the core halted and resumes silently.
- Functions in the runtime (`printf`, the integer and float helpers) have no
  debug information; `step` steps over them.
- `print f(x)` and `call f(x)` run `f` on the chip with the registers and
  the stack saved and restored; it returns to crt0's `done` loop, so none of
  the stopped program runs. Breakpoints are off during the call. Arguments
  must fit in registers (up to four 16-bit, two pointers, two 32-bit), not
  structs, and the function must have debug information and not be inlined.
- The breakpoint unit has one data comparator (docs/hardware-findings.md),
  shared with breakpoints, so a watchpoint runs in hardware only while it is
  the only one and no breakpoint is enabled (`disable` them first);
  otherwise `watch` single-steps and is slow. The core stops one
  instruction after the access, so the line shown can be the next one. A
  long is watched on its first word, which 32-bit moves address.

No board at hand? `tools/dsc-gdb --sim build/hello.bin` runs the same
debugger on the instruction-set simulator (peripherals are plain memory
there apart from PIT0, and the UART output isn't shown).

### 7b. Low-level: dsc-probe

The probe can stop the core, single-step and read registers and memory:

    make halt                  # stop the core
    make regs                  # all core registers (the core stays halted)
    #    x0 = 0x000001      y0 = 0x000000      y1 = 0x008000      a0 = 0x000004
    #    ...
    #    pc = 0x0002e8      (for example)
    make step                  # execute one instruction
    make go                    # continue

Find out where you are: look up the `pc` value in `build/hello.lst`.

Read memory, here the GPIOF data register (X:$E251; the LED is bit 9,
mask $0200):

    python3 ../../tools/dsc-probe read x 0xe251 1
    # X:00e251  dd7e

Read program memory, or a variable whose word address you found in the
listing's symbol table:

    python3 ../../tools/dsc-probe read p 0x208 16
    python3 ../../tools/dsc-probe read x 0x10 8

Other useful commands:

    make reset                           # software reset, then run
    python3 ../../tools/dsc-probe hwreset    # pulse the RESET pin, when the chip no longer answers
    make dis                             # disassemble build/hello.bin

## 8. Change something

Make the LED blink twice as fast: in `hello.c` change

    #define BLINK_TICKS  (BUS_HZ / 1024 / 4) /* 250 ms */

to `/ 8`, then:

    make && make flash

## 9. Troubleshooting

| Symptom | Cause, fix |
|---|---|
| `No module named 'usb'` | pyusb is missing (step 0) |
| `access denied (insufficient permissions)` | udev rule missing or board not replugged (step 2) |
| `probe 15a2:005e not found` | board not plugged in at J8, or no udev rule / plugdev membership (step 2) |
| `command 0x30 failed` | the chip doesn't answer JTAG (e.g. a program that ran away): `dsc-probe hwreset`, or unplug and replug |
| `make: .../bin/clang: No such file` | set `LLVM=` to the directory with clang: `make LLVM=/path/to/llvm-build/bin` |
| UART shows nothing | another program has `/dev/mc56f-uart` open; you're not in `dialout`/`plugdev`; or ModemManager is probing the port (step 6) |
| `uart-console needs picocom` | `sudo apt install picocom` |
| LED blinks but text is garbled | wrong baud rate: use 115200 |
| `dsc-probe info` works but the chip ID is wrong or 0 | probe firmware: `docs/probe-firmware.md` |

## Next

- `examples/hello-asm`: the same program in assembly.
- `tests/c/run.py`: compile the C test suite for the board and compare every
  result with the host's gcc (needs the board).
- `docs/compiler-notes.md`: data model and calling convention, for mixing C
  and assembly.
- The DSP56800EF (floating-point core): build with `-mcpu=56800ef` and run
  on `tools/dsc-sim --cpu=56800ef` (README, "DSP56800EF").
