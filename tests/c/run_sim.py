#!/usr/bin/env python3
"""The differential C tests on the instruction-set simulator instead of the
board: host gcc vs clang --target=dsc run by tools/isa/sim56800.py.

Usage: tests/c/run_sim.py [TEST.c ...] [--cpu 56800ex|56800ef] [-v]
TFLAGS as for run.py (extra target compiler flags); TFLAGS=-mcpu=56800ef
builds for the EF core and simulates its EFPU.
"""
import argparse
import importlib.machinery
import importlib.util
import os
import struct
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
TOP = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(TOP, "tools", "isa"))
import sim56800  # noqa: E402

loader = importlib.machinery.SourceFileLoader("run_c", os.path.join(HERE, "run.py"))
spec = importlib.util.spec_from_loader("run_c", loader)
run = importlib.util.module_from_spec(spec)
loader.exec_module(run)


# Tests that need peripherals the simulator doesn't model (it has PIT0 and
# its interrupt: t_irq, t_irq2 and t_irqf run).
BOARD_ONLY = set()
# Tests of IEEE special values (Inf, NaN, denormals), which the EF's EFPU
# replaces with its defaults (+-max, 0): tests/test_efpu.py checks those.
EX_ONLY = {"t_ieee"}


def sim_results(image, syms, cpu, max_steps=200_000_000):
    words = list(struct.unpack(f"<{os.path.getsize(image) // 2}H", open(image, "rb").read()))
    c = sim56800.CPU(words, cpu=cpu)
    done = syms["test_done"]
    try:
        while c.steps < max_steps:
            for _ in range(10000):
                c.step()
            if c.xr(done) == 0xD0E5:
                break
        else:
            raise RuntimeError(f"no test_done after {c.steps} steps, pc {c.pc:06x}")
    except sim56800.Halt:
        raise RuntimeError(f"halted at P:{c.pc:06x}")
    n = c.xr(syms["n_results"])
    base = syms["results"]
    return [c.xr(base + 2 * i) | c.xr(base + 2 * i + 1) << 16 for i in range(n)], c.steps


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("tests", nargs="*")
    ap.add_argument("--cpu", default="56800ef" if "-mcpu=56800ef" in run.TFLAGS else "56800ex")
    ap.add_argument("-v", action="store_true")
    a = ap.parse_args()
    tests = a.tests or sorted(os.path.join(HERE, f) for f in os.listdir(HERE)
                              if f.startswith("t_") and f.endswith(".c"))
    os.makedirs(run.BUILD, exist_ok=True)
    failed = 0
    for test in tests:
        name = os.path.basename(test)[:-2]
        if name in BOARD_ONLY and not a.tests:
            print(f"{name}: skipped (board only)")
            continue
        if name in EX_ONLY and a.cpu == "56800ef" and not a.tests:
            print(f"{name}: skipped (IEEE special values: not on the EFPU)")
            continue
        t0 = time.time()
        try:
            want = run.host_results(test, name)
            image, syms = run.target_build(test, name)
            got, steps = sim_results(image, syms, a.cpu)
        except Exception as e:
            print(f"{name}: ERROR {e}")
            failed += 1
            continue
        bad = [(i, w, g) for i, (w, g) in enumerate(zip(want, got)) if w[1] != g]
        if len(got) != len(want):
            bad.append((min(len(got), len(want)), (0, len(want)), len(got)))
        dt = time.time() - t0
        if bad:
            failed += 1
            print(f"{name}: FAIL {len(bad)} of {len(want)} ({steps} steps, {dt:.1f} s)")
            for i, (line, w), g in bad[:int(os.environ.get("SHOW", 6))]:
                print(f"   result {i} (line {line}): want {w:08x} got {g:08x}")
        else:
            print(f"{name}: ok ({len(want)} results, {steps} steps, {dt:.1f} s)")
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
