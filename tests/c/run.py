#!/usr/bin/env python3
"""Differential C tests: host gcc vs clang --target=dsc on the MC56F83789.

Usage: tests/c/run.py [TEST.c ...] [--host-only] [-v]

Each test file defines run_tests() using the R*() macros of harness.h. The
host build prints (line, value) pairs; the target build is flashed, run until
it sets test_done, and its results are read back with the probe.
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
TOP = os.path.dirname(os.path.dirname(HERE))
LLVM = os.environ.get("LLVM", os.path.join(os.path.dirname(TOP), "llvm-build", "bin"))
BUILD = os.path.join(HERE, "build")
# TFLAGS: extra flags for the target build only, e.g. TFLAGS="-O0 -g"
TFLAGS = os.environ.get("TFLAGS", "").split()
CFLAGS = ["-O2", "-fwrapv", "-I" + HERE, "-I" + os.path.join(os.path.dirname(TOP), "llvm-project", "compiler-rt", "lib", "builtins")]


def load_probe():
    path = os.path.join(TOP, "tools", "dsc-probe")
    loader = importlib.machinery.SourceFileLoader("dsc_probe", path)
    spec = importlib.util.spec_from_loader("dsc_probe", loader)
    mod = importlib.util.module_from_spec(spec)
    loader.exec_module(mod)
    return mod


def sh(cmd):
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode:
        raise RuntimeError(f"{' '.join(cmd)}\n{r.stdout}{r.stderr}")
    return r.stdout


MAX_RESULTS = int(re.search(r"#define MAX_RESULTS (\d+)",
                            open(os.path.join(HERE, "target_main.c")).read()).group(1))


def host_results(test, name):
    exe = os.path.join(BUILD, name + ".host")
    sh(["gcc"] + CFLAGS + ["-o", exe, os.path.join(HERE, "host_main.c"), test])
    out = []
    for line in sh([exe]).split():
        out.append(line)
    return [(int(out[i]), int(out[i + 1], 16)) for i in range(0, len(out), 2)]


# compiler-rt builtins (soft float, 64-bit integer helpers), built once.
CRT_DIR = os.path.join(os.path.dirname(TOP), "llvm-project", "compiler-rt", "lib", "builtins")
CRT_FILES = ["addsf3", "subsf3", "mulsf3", "divsf3", "negsf2", "comparesf2", "floatsisf",
             "floatunsisf", "fixsfsi", "fixunssfsi", "ashldi3", "lshrdi3", "ashrdi3", "muldi3",
             "udivmoddi4", "divdi3", "udivdi3", "moddi3", "umoddi3", "fp_mode",
             "adddf3", "subdf3", "muldf3", "divdf3", "negdf2", "comparedf2", "floatsidf", "floatunsidf", "fixdfsi", "fixunsdfsi", "extendsfdf2", "truncdfsf2", "floatdidf", "fixdfdi", "fixunsdfdi", "mulsc3", "extendhfsf2", "truncsfhf2"]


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


def target_build(test, name, extra_c=()):
    srcs = [test, os.path.join(HERE, "target_main.c"), os.path.join(TOP, "runtime", "libgcc.c"),
            os.path.join(TOP, "runtime", "string.c"), os.path.join(TOP, "runtime", "printf.c"),
            os.path.join(TOP, "runtime", "atomic.c")]
    srcs += list(extra_c)
    asm = []
    for src in srcs:
        out = os.path.join(BUILD, f"{name}.{os.path.basename(src)[:-2]}.s")
        sh([os.path.join(LLVM, "clang"), "--target=dsc", "-ffreestanding", "-fno-builtin", "-S"]
           + CFLAGS + TFLAGS + [src, "-o", out])
        asm.append(out)
    image = os.path.join(BUILD, name + ".bin")
    lst = os.path.join(BUILD, name + ".lst")
    companion = test[:-2] + ".asm"      # optional hand-written assembly
    program = asm[:2] + ([companion] if os.path.exists(companion) else [])
    libs = asm[2:] + [os.path.join(TOP, "runtime", "setjmp.asm")] + builtins_asm()
    # (libs: runtime, only what's referenced is assembled in)
    ds = "--delay-slots=" + os.environ.get(
        "DELAY_SLOTS", "size" if {"-Os", "-Oz"} & set(TFLAGS) else "speed")
    cpu = ["--cpu=56800ef"] if "-mcpu=56800ef" in TFLAGS else []
    sh([sys.executable, os.path.join(TOP, "tools", "dsc-as"), ds] + cpu + ["-o", image, "-l", lst,
        os.path.join(TOP, "runtime", "crt0.asm")] + program +
       [x for lib in libs for x in ("-L", lib)])
    syms = {}
    in_syms = False
    for line in open(lst):
        if line.startswith("; symbols"):
            in_syms = True
        elif in_syms and line.strip():
            v, k = line.split()
            syms[k] = int(v, 16)
    return image, syms


def target_results(probe_mod, image, syms, timeout=30):
    p = probe_mod.Probe()
    try:
        p.init()
        p.hw_reset_halt()               # a previous test may have run away
        p.agent_start()
        words = p.agent_program(0, probe_mod.load_image(image))
        p.agent_verify(0, words)
        p.cmd([probe_mod.CMD_HALT])
        # RAM survives the reset: clear the done flag and the trace of the
        # previous test, or we'd read its results while the boot ROM runs.
        p.write_words("x", syms["test_done"], [0])
        p.write_words("x", 0x5F00, [0, 0])
        p.reset(probe_mod.RESET_TO_NORMAL)
        t0 = time.monotonic()
        while True:
            time.sleep(0.3)
            if not p.halted():
                p.cmd([probe_mod.CMD_HALT])
            if p.read_words("x", syms["test_done"], 1)[0] == 0xD0E5:
                break
            if time.monotonic() - t0 > timeout:
                pc = p.read_reg(probe_mod.REGS.index("pc"))
                n, line = p.read_words("x", 0x5F00, 2)
                raise RuntimeError(f"target timed out, pc = {pc:06x}; last result "
                                   f"{n} from line {line}")
            p.cmd([probe_mod.CMD_GO])
        n = p.read_words("x", syms["n_results"], 1)[0]
        if n > MAX_RESULTS:
            raise RuntimeError(f"{n} results, but target_main.c keeps only {MAX_RESULTS}: "
                               "split the test")
        raw = []
        for i in range(0, 2 * n, 512):
            raw += p.read_words("x", syms["results"] + i, min(512, 2 * n - i))
        return [raw[2 * i] | raw[2 * i + 1] << 16 for i in range(n)]
    finally:
        p.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("tests", nargs="*")
    ap.add_argument("--host-only", action="store_true")
    ap.add_argument("-v", action="store_true")
    a = ap.parse_args()
    tests = a.tests or sorted(os.path.join(HERE, f) for f in os.listdir(HERE)
                              if f.startswith("t_") and f.endswith(".c"))
    os.makedirs(BUILD, exist_ok=True)
    probe_mod = None if a.host_only else load_probe()
    failed = 0
    for test in tests:
        name = os.path.basename(test)[:-2]
        try:
            want = host_results(test, name)
            if a.host_only:
                print(f"{name}: {len(want)} host results")
                continue
            image, syms = target_build(test, name)
            got = target_results(probe_mod, image, syms)
        except Exception as e:
            print(f"{name}: ERROR {e}")
            failed += 1
            continue
        bad = [(i, w, g) for i, (w, g) in enumerate(zip(want, got)) if w[1] != g]
        if len(got) != len(want):
            bad.append((min(len(got), len(want)), (0, len(want)), len(got)))
        if bad:
            failed += 1
            print(f"{name}: FAIL {len(bad)} of {len(want)}")
            for i, (line, w), g in bad[:int(os.environ.get("SHOW", 12))]:
                print(f"   result {i} (line {line}): want {w:08x} got {g:08x}")
        else:
            print(f"{name}: ok ({len(want)} results)")
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
