#!/usr/bin/env python3
"""Benchmarks on the MC56F83789: build, flash, run, report.

Usage: bench/run.py [timer] [coremark] [dsp] [--opt=-O2]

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
BUILD = os.path.join(HERE, "build")
COREMARK = os.environ.get("COREMARK", os.path.join(WORK, "coremark"))
COREMARK_URL = "https://github.com/eembc/coremark.git"
COREMARK_REV = "1f483d5"
DHRYSTONE = os.environ.get("DHRYSTONE", os.path.join(WORK, "dhrystone"))
DHRYSTONE_URL = "https://github.com/sifive/benchmark-dhrystone.git"
DHRYSTONE_REV = "0ddff53"
DHRY_RUNS = 30000           # Number_Of_Runs is an int: at most 32767 here
CORE_HZ = 100_000_000
RUNTIME = ["libgcc", "string", "printf"]
REG_OB0CR = 52                          # EOnCE breakpoint unit control (tools/dsc-gdb)
# compiler-rt helpers (64-bit division for printf, soft float); dsc-as takes
# only the ones a program references.
CRT_DIR = os.path.join(WORK, "llvm-project", "compiler-rt", "lib", "builtins")
CRT_FILES = ["ashldi3", "lshrdi3", "ashrdi3", "muldi3", "udivmoddi4", "divdi3", "udivdi3",
             "moddi3", "umoddi3", "addsf3", "subsf3", "mulsf3", "divsf3", "comparesf2",
             "floatsisf", "floatunsisf", "fixsfsi", "fixunssfsi", "fp_mode"]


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
    sh([sys.executable, os.path.join(TOP, "tools", "dsc-as"), ds, "-o", image, "-l", lst,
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


def run(probe_mod, image, syms, timeout, peek=()):
    """Flash, run from reset until the core halts. Returns (log, host seconds);
    the 32-bit variables named in peek are read into PEEK after the halt."""
    p = probe_mod.Probe()
    try:
        p.init()
        p.hw_reset()
        time.sleep(0.1)
        if not p.halted():
            p.cmd([probe_mod.CMD_HALT])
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
    image, syms = build("coremark", srcs, opt,
                        defines=[f'FLAGS_STR="{flags}"', "PERFORMANCE_RUN=1"] +
                        ([] if full else ["ITERATIONS=300"]),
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


def bench_dsp(probe_mod, opt):
    """DSP kernels; their checksums must match a host (gcc) build."""
    src = os.path.join(HERE, "dsp", "dsp.c")
    image, syms = build("dsp", [src, os.path.join(HERE, "board.c")], opt)
    log, secs = run(probe_mod, image, syms, 60)
    print(log.rstrip())
    exe = os.path.join(BUILD, "dsp.host")
    sh(["gcc", "-O2", "-I" + HERE, src, os.path.join(HERE, "dsp", "host_board.c"), "-o", exe])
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
    a = ap.parse_args()
    probe_mod = load_probe()
    summary = []
    for w in a.which:
        if w == "coremark":
            rows = bench_coremark(probe_mod, a.opt, a.full)
        else:
            rows = {"timer": bench_timer, "dsp": bench_dsp,
                    "dhrystone": bench_dhrystone}[w](probe_mod, a.opt)
        summary += rows or []
    if len(a.which) > 1 and summary:
        print(f"\nSummary ({a.opt}, 100 MHz, code from flash):")
        for name, value in summary:
            print(f"  {name:<10} {value}")


if __name__ == "__main__":
    main()
