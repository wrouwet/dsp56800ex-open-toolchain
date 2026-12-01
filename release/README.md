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
| `bin/dsc-gdb` | source-level debugger (gdb commands) using the probe and the `-g` debug info |
| `bin/uart-console` | the board's UART (needs `picocom`) |
| `runtime/` | startup code, libgcc-style helpers, `printf`, soft float |
| `examples/hello-c` | blinks the green LED and prints over the UART with `printf` |

## Getting started

### 1. Python 3 and pyusb

`clang` and `llc` are native programs, but `dsc-as`, `dsc-probe`,
`uart-console` and `osjtag-update` are Python 3 scripts. `dsc-probe` (used by
`make flash`) talks to the board over USB with the **pyusb** module. Install
it once:

    sudo apt install python3 python3-usb python3-pyelftools picocom   # Debian/Ubuntu; picocom: UART terminal, pyelftools: dsc-gdb
    # Fedora: sudo dnf install python3-pyusb python3-pyelftools picocom
    # any distribution, or inside a virtualenv/conda: pip install pyusb

Check: `python3 -c "import usb.core; print('pyusb ok')"`. Without it,
`make flash` fails with *No module named 'usb'*. If `python3` on your PATH is
a virtualenv or conda Python, install pyusb with that environment's `pip`;
the apt package is only seen by the system Python.

### 2. Permission to use the board's USB probe

By default only root may open USB devices. The udev rule in `udev/` gives
access to members of the `plugdev` group and to the user logged in at the
desktop, and names the board's serial port `/dev/mc56f-uart`. From this
directory:

    sudo cp udev/60-mc56f83000-evk.rules /etc/udev/rules.d/
    sudo udevadm control --reload
    sudo usermod -aG plugdev,dialout $USER     # needed over SSH / without a desktop session

Then **unplug and replug the board** at J8 (USB only; leave the barrel jack
alone): the rule only applies when the device appears. The group change
needs a new login (log out and in, or a new SSH session).

Check: `lsusb -d 15a2:005e` lists the probe, and `bin/dsc-probe info` prints
the chip's JTAG ID 0x0b34561d. Without the rule you get *usb.core.USBError:
access denied (insufficient permissions)*.

### 3. Build, flash, run

    cd examples/hello-c
    make            # C -> assembly (clang) -> image (dsc-as): build/hello.bin
    make flash      # program the flash through the probe and run: the green LED blinks
    make uart       # watch the output: banner, dots, seconds (step 4)

### 4. The UART console on the PC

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

### When something fails

| Error | Fix |
|---|---|
| `No module named 'usb'` | step 1 |
| `access denied (insufficient permissions)` | step 2, then replug the board |
| `probe 15a2:005e not found` | board not plugged in at J8, or a charge-only cable |
| `command 0x30 failed` | the chip doesn't answer JTAG: `bin/dsc-probe hwreset`, or replug |
| UART: `Permission denied` on `/dev/mc56f-uart` | step 2 (`dialout`/`plugdev`, new login) |
| `uart-console needs picocom` | step 4: `sudo apt install picocom` |
| UART waits forever for the port | board not plugged in at J8; `ls /dev/ttyACM*` should list it |

The step-by-step walk-through, including debugging, is `HOWTO.md` (in this
directory). Sources: https://github.com/wrouwet/dsp56800ex-open-toolchain

Debugging: `make gdb` starts `bin/dsc-gdb`, a source-level debugger with
gdb's commands (breakpoints, step/next/finish, print variables and structs,
backtrace); it needs `python3-pyelftools`. Build with `make clean all
OPT=-O0` for stepping that follows the source. See HOWTO.md step 7. Low
level: `make halt`, `make step`, `make regs`, `make go`, `make reset`, and
`bin/dsc-probe read x ADDR N` for memory.

## The C model

`char` 8 bits, `short`/`int` 16, `long` 32, `long long` 64, pointers 32 (24
used), `float` IEEE single in software. Registers and calls follow
a fixed register convention. All data pointers are byte addresses; a peripheral
register at X word address `a` is `*(volatile uint16_t *)(a * 2)` (see
`DSC_REG16` in `include/mc56f83789.h`). Details: `docs/compiler-notes.md`
and `docs/README.md`.

Status: the compiler passes differential tests against gcc on the chip
(about 11,700 results over integer, float and double arithmetic,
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
