#!/usr/bin/env python3
"""Benchmarks on the MC56F83789: build, flash, run, report.

Usage: bench/run.py [timer] [coremark] [dhrystone] [dsp] [float] [libm] [--opt=-O2]
                    [--sim] [--cpu=56800ex|56800ef]

--sim runs the programs on the instruction-set simulator (tools/dsc-sim)
instead of the board: cycle counts come from its timing model, which are
estimates (docs/simulator.md). --cpu=56800ef builds for the DSP56800EF
(the floating-point unit) and implies --sim: there is no EF board.

Each program calls board_init() (100 MHz core, cycle counter), prints its
results with printf() and returns from main(), where crt0 halts the core.
The host only polls the halt status while the program runs (halting the
core would let the timer run on), then reads the console log from RAM.

CoreMark is fetched from github.com/eembc/coremark at a fixed commit into
../coremark (next to the repo) and built with bench/coremark/core_portme.*.
"""
import argparse
import importlib.machinery
import importlib.util
import os
import re
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
TOP = os.path.dirname(HERE)
WORK = os.path.dirname(TOP)
LLVM = os.environ.get("LLVM", os.path.join(WORK, "llvm-build", "bin"))
BUILD = os.environ.get("BENCH_BUILD", os.path.join(HERE, "build"))
COREMARK = os.environ.get("COREMARK", os.path.join(WORK, "coremark"))
COREMARK_URL = "https://github.com/eembc/coremark.git"
COREMARK_REV = "1f483d5"
DHRYSTONE = os.environ.get("DHRYSTONE", os.path.join(WORK, "dhrystone"))
DHRYSTONE_URL = "https://github.com/sifive/benchmark-dhrystone.git"
DHRYSTONE_REV = "0ddff53"
DHRY_RUNS = 30000           # Number_Of_Runs is an int: at most 32767 here
CORE_HZ = 100_000_000
RUNTIME = ["libgcc", "string", "printf"]
SIM = False                             # --sim: the simulator instead of the board
CPU = "56800ex"                         # --cpu
SIM_CYCLES = 2_000_000_000              # give up after this many simulated cycles
REG_OB0CR = 52                          # EOnCE breakpoint unit control (tools/dsc-gdb)
# compiler-rt helpers (64-bit division for printf, soft float and double); dsc-as takes
# only the ones a program references.
CRT_DIR = os.path.join(WORK, "llvm-project", "compiler-rt", "lib", "builtins")
CRT_FILES = ["ashldi3", "lshrdi3", "ashrdi3", "muldi3", "udivmoddi4", "divdi3", "udivdi3",
             "moddi3", "umoddi3", "addsf3", "subsf3", "mulsf3", "divsf3", "comparesf2",
             "floatsisf", "floatunsisf", "fixsfsi", "fixunssfsi", "fp_mode",
             "adddf3", "subdf3", "muldf3", "divdf3", "comparedf2", "floatsidf", "fixdfsi",
             "extendsfdf2", "truncdfsf2"]


def builtins_asm():
    out = []
    os.makedirs(os.path.join(BUILD, "crt"), exist_ok=True)
    for f in CRT_FILES:
        src = os.path.join(CRT_DIR, f + ".c")
        dst = os.path.join(BUILD, "crt", f + ".s")
        if not os.path.exists(dst) or os.path.getmtime(dst) < os.path.getmtime(
                os.path.join(LLVM, "clang")):
            sh([os.path.join(LLVM, "clang"), "--target=dsc", "-O2", "-ffreestanding",
                "-fno-builtin", "-I" + CRT_DIR, "-S", src, "-o", dst])
        out.append(dst)
    return out


def load_probe():
    path = os.path.join(TOP, "tools", "dsc-probe")
    loader = importlib.machinery.SourceFileLoader("dsc_probe", path)
    spec = importlib.util.spec_from_loader("dsc_probe", loader)
    mod = importlib.util.module_from_spec(spec)
    loader.exec_module(mod)
    return mod


def sh(cmd, **kw):
    r = subprocess.run(cmd, capture_output=True, text=True, **kw)
    if r.returncode:
        raise RuntimeError(f"{' '.join(cmd)}\n{r.stdout}{r.stderr}")
    return r.stdout


def fetch_coremark():
    if not os.path.exists(os.path.join(COREMARK, "core_main.c")):
        print(f"fetching CoreMark into {COREMARK}")
        sh(["git", "clone", "-q", COREMARK_URL, COREMARK])
    sh(["git", "-C", COREMARK, "checkout", "-q", COREMARK_REV])


def build(name, sources, opt, defines=(), includes=(), extra=()):
    os.makedirs(BUILD, exist_ok=True)
    flags = opt.split()
    cflags = ["--target=dsc", "-ffreestanding", "-I" + HERE, "-I" + os.path.join(TOP, "include")]
    if CPU != "56800ex":
        cflags.append("-mcpu=" + CPU)
    cflags += ["-I" + i for i in includes] + ["-D" + d for d in defines]
    program, libs = [], []
    for src in sources + [os.path.join(TOP, "runtime", r + ".c") for r in RUNTIME]:
        out = os.path.join(BUILD, f"{name}.{os.path.basename(src)[:-2]}.s")
        lib = os.path.dirname(src) == os.path.join(TOP, "runtime")
        sh([os.path.join(LLVM, "clang")] + cflags +
           (["-O2", "-fno-builtin"] if lib else flags + list(extra)) + ["-S", src, "-o", out])
        (libs if lib else program).append(out)
    image = os.path.join(BUILD, name + ".bin")
    lst = os.path.join(BUILD, name + ".lst")
    ds = "--delay-slots=size" if "-Os" in flags or "-Oz" in flags else "--delay-slots=speed"
    sh([sys.executable, os.path.join(TOP, "tools", "dsc-as"), ds, "--cpu=" + CPU, "-o", image, "-l", lst,
        os.path.join(TOP, "runtime", "crt0.asm")] + program +
       [x for l in libs + builtins_asm() for x in ("-L", l)])
    syms = {}
    in_syms = False
    for line in open(lst):
        if line.startswith("; symbols"):
            in_syms = True
        elif in_syms and line.strip():
            v, k = line.split()
            syms[k] = int(v, 16)
    return image, syms


def code_words(syms):
    """Program words: everything below the copy of initialised data."""
    return syms["__data_load"] - 0x208 if "__data_load" in syms else None


PEEK = {}   # longs named in run(..., peek=) as read after the last run


def run_sim(image, syms, peek=()):
    """run() on the simulator: from reset to crt0's DEBUGHLT."""
    sys.path.insert(0, os.path.join(TOP, "tools", "isa"))
    import struct
    import sim56800
    data = open(image, "rb").read()
    c = sim56800.CPU(list(struct.unpack(f"<{len(data) // 2}H", data)), cpu=CPU)
    t0 = time.monotonic()
    try:
        c.run(max_steps=SIM_CYCLES)
        raise RuntimeError(f"no halt after {c.steps} instructions (P:{c.pc:06x})")
    except sim56800.Halt:
        pass
    n = c.xr(syms["bench_log_len"])
    raw = [c.xr(syms["bench_log"] + i) for i in range((n + 1) // 2)]
    data = b"".join(w.to_bytes(2, "little") for w in raw)[:n]
    PEEK.clear()
    for name in peek:
        PEEK[name] = c.xr(syms[name]) | c.xr(syms[name] + 1) << 16
    return data.decode("latin-1").replace("\r", ""), time.monotonic() - t0


def run(probe_mod, image, syms, timeout, peek=()):
    """Flash, run from reset until the core halts. Returns (log, host seconds);
    the 32-bit variables named in peek are read into PEEK after the halt."""
    if SIM:
        return run_sim(image, syms, peek)
    p = probe_mod.Probe()
    try:
        p.init()
        p.hw_reset_halt()
        p.agent_start()
        words = p.agent_program(0, probe_mod.load_image(image))
        p.agent_verify(0, words)
        p.cmd([probe_mod.CMD_HALT])
        p.write_words("x", syms["bench_log_len"], [0])
        # Reset into debug mode and let it run: when main returns, crt0's
        # DEBUGHLT stops the core (after a normal reset DEBUGHLT does nothing).
        p.reset(probe_mod.RESET_TO_DEBUG)
        time.sleep(0.05)
        if not p.halted():
            p.cmd([probe_mod.CMD_HALT])
        p.write_reg(REG_OB0CR, 0)
        p.cmd([probe_mod.CMD_GO])
        t0 = time.monotonic()
        while not p.halted():
            if time.monotonic() - t0 > timeout:
                p.cmd([probe_mod.CMD_HALT])
                raise RuntimeError(f"no halt after {timeout} s")
            time.sleep(0.01)
        secs = time.monotonic() - t0
        pc = p.read_reg(probe_mod.REGS.index("pc"))
        if os.environ.get("BENCH_DEBUG"):
            print(f"halted after {secs:.2f} s at P:{pc:06x} (done = P:{syms['done']:06x})")
        n = p.read_words("x", syms["bench_log_len"], 1)[0]
        raw = p.read_words("x", syms["bench_log"], (n + 1) // 2) if n else []
        data = b"".join(w.to_bytes(2, "little") for w in raw)[:n]
        PEEK.clear()
        for name in peek:
            lo, hi = p.read_words("x", syms[name], 2)
            PEEK[name] = lo | hi << 16
        return data.decode("latin-1").replace("\r", ""), secs
    finally:
        p.close()


def bench_timer(probe_mod, opt):
    """Cycle counts of simple code, and the counter against the host clock:
    two runs that spin 1 s and 6 s by the counter; the difference of the
    host's reset-to-halt times cancels the boot ROM's delay after reset
    (about 5 s, docs/probe-protocol.md)."""
    if SIM:
        print("timer: needs the board (the simulator's counter is its own timing model)")
        return []
    host = {}
    for secs in (1, 6):
        image, syms = build(f"timer{secs}", [os.path.join(HERE, "timer", "timer_check.c"),
                                             os.path.join(HERE, "board.c")], opt,
                            defines=[f"WALL_SECS={secs}"])
        log, host[secs] = run(probe_mod, image, syms, 60)
    print(log.rstrip())
    rate = 5 * CORE_HZ / (host[6] - host[1])
    print(f"host clock: 1 s and 6 s by the counter took {host[1]:.2f} s and {host[6]:.2f} s "
          f"from reset to halt (boot ROM delay {host[1] - 1:.1f} s); the counter runs at "
          f"{rate / 1e6:.1f} MHz by the host's clock (polling: +-0.5 %)")


def bench_coremark(probe_mod, opt, full=False):
    """CoreMark: by default a quick run of a fixed 300 iterations (about 3 s;
    the cycle counter makes the score exact); full=True calibrates to the
    10 s that CoreMark's reporting rules ask for."""
    fetch_coremark()
    srcs = [os.path.join(COREMARK, f) for f in
            ("core_list_join.c", "core_main.c", "core_matrix.c", "core_state.c", "core_util.c")]
    srcs += [os.path.join(HERE, "coremark", "core_portme.c"), os.path.join(HERE, "board.c")]
    flags = opt
    # the simulator runs some 1M instructions a second: 10 iterations
    iters = 10 if SIM else 300
    image, syms = build("coremark", srcs, opt,
                        defines=[f'FLAGS_STR="{flags}"', "PERFORMANCE_RUN=1"] +
                        ([] if full else [f"ITERATIONS={iters}"]),
                        includes=[os.path.join(HERE, "coremark"), COREMARK])
    log, secs = run(probe_mod, image, syms, 120)
    print(log.rstrip())
    it = re.search(r"Iterations\s*:\s*(\d+)", log)
    ticks = re.search(r"Total ticks\s*:\s*(\d+)", log)
    ok = "Correct operation validated" in log
    # A quick run fails only CoreMark's 10 s rule ("Errors detected"); its
    # results are right if the list, matrix and state CRCs are the known
    # values for the performance-run data (what CoreMark's own check uses).
    crcs = dict(re.findall(r"\[0\]crc(list|matrix|state)\s*:\s*(0x[0-9a-f]+)", log))
    crc_ok = crcs == {"list": "0xe714", "matrix": "0x1fd7", "state": "0x8e3a"}
    status = "validated" if ok else ("CRCs correct, quick run (not a reportable score)"
                                     if crc_ok and not full else "NOT VALIDATED")
    if it and ticks:
        score = int(it.group(1)) / (int(ticks.group(1)) / CORE_HZ)
        kind = "full run" if full else f"{it.group(1)} iterations"
        print(f"\nCoreMark {score:.2f} at 100 MHz = {score / 100:.3f} CoreMark/MHz, "
              f"{status}; {opt}; {kind}; "
              f"code {code_words(syms)} words; host saw {secs:.1f} s")
        return [("CoreMark", f"{score / 100:.3f} CoreMark/MHz ({status}, {kind})")]
    return [("CoreMark", "no result")]


def fetch_dhrystone():
    if not os.path.exists(os.path.join(DHRYSTONE, "dhry_1.c")):
        print(f"fetching Dhrystone into {DHRYSTONE}")
        sh(["git", "clone", "-q", DHRYSTONE_URL, DHRYSTONE])
    sh(["git", "-C", DHRYSTONE, "checkout", "-q", DHRYSTONE_REV])


def bench_dhrystone(probe_mod, opt):
    """Dhrystone 2.1: dhry_1.c and dhry_2.c compiled separately (no
    cross-file inlining), K&R C as written; DMIPS = Dhrystones/s / 1757.
    Number_Of_Runs is a 16-bit int, so the run is shorter than Dhrystone's
    2 s and it prints "Measured time too small"; the cycle count is exact."""
    fetch_dhrystone()
    srcs = [os.path.join(DHRYSTONE, f) for f in ("dhry_1.c", "dhry_2.c")]
    srcs += [os.path.join(HERE, "dhrystone", "dhry_port.c"), os.path.join(HERE, "board.c")]
    image, syms = build("dhrystone", srcs, opt,
                        defines=["MSC_CLOCK", f"DHRY_ITERS={DHRY_RUNS}", "main=dhry_main"],
                        includes=[os.path.join(HERE, "dhrystone", "include"), DHRYSTONE],
                        extra=["-std=gnu99", "-Wno-implicit-function-declaration",
                               "-Wno-implicit-int", "-Wno-return-type", "-w"])
    log, secs = run(probe_mod, image, syms, 120)
    print(log.rstrip())
    m = re.search(r"Dhrystone cycles: (\d+) for (\d+) runs", log)
    # Dhrystone's self-check: every "should be" with a literal value.
    checks = re.findall(r"^[ \t]*(\S[^:\n]*):[ \t]+(.*)\n[ \t]+should be:[ \t]+(.*)$", log, re.M)
    bad = [n for n, got, want in checks
           if not want.startswith(("Number_Of_Runs", "(implementation")) and got.strip() != want.strip()]
    ok = bool(checks) and not bad
    if not m:
        return [("Dhrystone", "no result")]
    cyc, runs = int(m.group(1)), int(m.group(2))
    per_s = runs * CORE_HZ / cyc
    dmips_mhz = per_s / 1757 / (CORE_HZ / 1e6)
    status = "results correct" if ok else "WRONG: " + ", ".join(bad)
    print(f"\nDhrystone {cyc / runs:.1f} cycles per run, {per_s:.0f} Dhrystones/s = "
          f"{dmips_mhz:.3f} DMIPS/MHz at 100 MHz, {status}; {opt}; code {code_words(syms)} words")
    return [("Dhrystone", f"{dmips_mhz:.3f} DMIPS/MHz ({cyc / runs:.0f} cycles/run, {status})")]


def bench_dsp(probe_mod, opt, name="dsp"):
    """DSP kernels (or with name "float" the single-precision ones); their
    checksums must match a host (gcc) build."""
    src = os.path.join(HERE, name, name + ".c")
    image, syms = build(name, [src, os.path.join(HERE, "board.c")], opt)
    log, secs = run(probe_mod, image, syms, 60)
    print(log.rstrip())
    exe = os.path.join(BUILD, name + ".host")
    sh(["gcc", "-O2", "-ffp-contract=off", "-I" + HERE, src, os.path.join(HERE, "dsp", "host_board.c"),
        "-o", exe])
    want = dict(re.findall(r"^(\S+) .* hash (\w+)$", sh([exe]), re.M))
    got = dict(re.findall(r"^(\S+) .* hash (\w+)$", log, re.M))
    bad = [k for k in want if got.get(k) != want[k]]
    print(f"checksums: {'all match the host build' if not bad else 'MISMATCH in ' + ', '.join(bad)}"
          f" ({opt}, code {code_words(syms)} words)")
    rows = [(m.group(1), f"{m.group(2)} cycles/{m.group(3)}")
            for m in re.finditer(r"^(\S+)\s+\d+ cycles\s+([\d.]+) cycles/(\w+)", log, re.M)]
    return rows + [("checksums", "all match the host build" if not bad
                    else "MISMATCH in " + ", ".join(bad))]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("which", nargs="*", default=["timer", "coremark", "dhrystone", "dsp"])
    ap.add_argument("--opt", default="-O2")
    ap.add_argument("--full", action="store_true",
                    help="CoreMark: calibrate to 10 s (the reporting rules) instead of 300 iterations")
    ap.add_argument("--sim", action="store_true", help="run on the instruction-set simulator")
    ap.add_argument("--cpu", default="56800ex", choices=["56800ex", "56800ef"])
    a = ap.parse_args()
    global SIM, CPU
    CPU = a.cpu
    SIM = a.sim or CPU == "56800ef"
    probe_mod = None if SIM else load_probe()
    summary = []
    for w in a.which:
        if w == "coremark":
            rows = bench_coremark(probe_mod, a.opt, a.full)
        else:
            rows = {"timer": bench_timer, "dsp": bench_dsp,
                    "float": lambda p, o: bench_dsp(p, o, "float"),
                    "libm": lambda p, o: bench_dsp(p, o, "libm"),
                    "dhrystone": bench_dhrystone}[w](probe_mod, a.opt)
        summary += rows or []
    if len(a.which) > 1 and summary:
        where = (f"{CPU} on the simulator (timing model: estimates)" if SIM
                 else "100 MHz, code from flash")
        print(f"\nSummary ({a.opt}, {where}):")
        for name, value in summary:
            print(f"  {name:<10} {value}")


if __name__ == "__main__":
    main()
