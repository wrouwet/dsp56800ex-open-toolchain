# dsp56800ex motor and power control libraries

Fixed-point building blocks for the NXP DSP56800EX core (MC56F83xxx), split
the way NXP's RTCESL splits its libraries:

| Library | Prefix | What |
|---|---|---|
| [core](core) | `dsp_` | shared math, transforms, modulation, filters, controllers, ramps, PLLs |
| [mclib](mclib) | `mc_` | motor control: sensing, observers, sensors, start-up, field weakening, identification, drives |
| [pclib](pclib) | `pc_` | power control: PFC, DC-DC, inverters and grid, protection, MPPT, batteries, metering |
| [flib](flib) | `dsp_`/`mc_`/`pc_` + `_f32` | single precision for the DSP56800EF (floating-point unit): filters, math (also on the CORDIC engine), FOC, compensators |

Every function exists as portable C and as hand-written 56800EX assembly
(the `_asm` variant), and the two give the same bits. flib, the
floating-point library, is for the DSP56800EF and its assembly uses the
EF's floating-point unit (see [flib/README.md](flib/README.md)). mclib and pclib link
the core library. Each library has its own header, sources, tests and
README with the function list, the cycle counts measured on an
MC56F83789 and the accuracy against double precision. The set follows what
the vendor libraries offer (NXP RTCESL, TI C2000 DCL / MotorControl SDK /
DigitalPower SDK, ST MC SDK; see [docs/survey.md](docs/survey.md)), written
from the published mathematics.

Built and tested with
[dsp56800ex-open-toolchain](https://github.com/wrouwet/dsp56800ex-open-toolchain)
(LLVM-based C compiler, assembler, flasher, debugger; Linux, no vendor IDE),
where these directories live under `libs/`.

## Using a library

Compile the library's `src/c/*.c` (or assemble `src/asm/*_dsc.asm` for the
assembly versions) together with the core library's, and add
`core/include` and the library's `include` to the include path:

    #include "mclib.h"      /* includes dsp.h */

    dsp_clarke(&iabc, &iab);
    dsp_park_asm(&iab, &sc, &idq);
    mc_bemfdq_asm(&obs, &udq, &idq, w);

## Building and testing

    make host-test          # all three libraries against double precision
    make                    # the three board test images
    make -C mclib board-test   # on an MC56F83000-EVK: C vs asm, checksum, cycles
    make -C mclib sim-test     # the same on the simulator (no board; cycles estimated)
    make -C mclib CPU=56800ef sim-test   # compiled for the DSP56800EF (integer code, EF compiler)
    make -C flib sim-test      # the DSP56800EF float library (simulator only: no EF board)

Outside the toolchain tree, pass `TOOLCHAIN=` (the toolchain checkout).

## Layout

    core/ mclib/ pclib/ flib/   the libraries (include/, src/c/, src/asm/, test/, README.md)
    board/                 board support for the board tests (clock, UART, cycle counter)
    tools/board_run.py     flash a test image, run it, read the log, compare
    tools/sim_run.py       the same on the toolchain's instruction-set simulator
    docs/survey.md         what the vendor libraries provide

## License

MIT, see [LICENSE](LICENSE).
