# Benchmarks on the board

    bench/run.py timer               # clock and cycle-counter check
    bench/run.py coremark            # CoreMark at -O2
    bench/run.py coremark --opt=-Os  # other flags (note the =)

`run.py` builds each program with clang and dsc-as, flashes it, resets the
chip into debug mode and lets it run. Programs print through `printf()` to
the UART and to a RAM log, and return from `main()`, where crt0's DEBUGHLT
stops the core. The host only polls the halt status meanwhile: halting the
core to read memory would let the timer run on and spoil the timing.

## How time is measured

`board.c` sets the clock and a cycle counter:

- 48 MHz RC / 6 = 8 MHz, PLL x50 = 400 MHz, core and bus clock 100 MHz
  (the maximum). Flash runs at 25 MHz.
- Quad timer A channels 0 and 1, cascaded, count the bus clock: a 32-bit
  counter of core cycles, wrapping after 42.9 s.

`bench/run.py timer` checks both. It counts cycles for straight-line NOPs
and a simple loop, then times two runs that spin 1 s and 6 s by the counter
against the host's clock. The boot ROM's delay after reset cancels out of
the difference. Result: the counter runs at 100.0 MHz by the host's clock.

    1000 nops: 1506 cycles
    10000 iterations of a volatile counter loop: 170056 cycles

Straight-line code from flash takes about 1.5 cycles per instruction word.
The flash (25 MHz, with a small cache and prefetch) can't deliver one word
per cycle. Loops that fit in the cache run faster than that, and code
copied to RAM would too.

## CoreMark

CoreMark is fetched from github.com/eembc/coremark at a fixed commit into
`../coremark` (next to the repo) and isn't modified. Only the port layer
(`coremark/core_portme.c`, `core_portme.h`) is ours: the cycle counter as
the timer, static memory, 16-bit `int` types, no floating point. A run
calibrates itself to more than 10 s, and CoreMark checks its own results
("Correct operation validated").

Results, clang 23.1.6 with the DSC backend, 100 MHz, code from flash (2K
performance run; code size is the whole program including the runtime):

| Flags | CoreMark | CoreMark/MHz | Code (words) |
|-------|---------:|-------------:|-------------:|
| -O1   | 71.80    | 0.718        | 7023         |
| -O2   | 82.21    | 0.822        | 6910         |
| -O3   | 82.71    | 0.827        | 7090         |
| -Os   | 68.44    | 0.684        | 5803         |

These aren't published CoreMark scores: the CoreMark rules ask for a
report in a set format. Some lines of CoreMark's own output (Total time,
Iterations/Sec) show wrong values, because CoreMark prints 32-bit numbers
with `%d` and `int` is 16 bits here. `run.py` computes the score from the
iteration count and the cycle count, which are printed correctly.
