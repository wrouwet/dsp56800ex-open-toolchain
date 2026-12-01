#!/usr/bin/env python3
"""Run llc-compiled IR functions on the chip and check their results.

Usage: tests/ll/run_ll.py

Compiles basic.ll and ops.ll with llc -mtriple=dsc, generates an assembly
harness that calls each function with the arguments below (DSC
register convention; stack arguments where the convention says so), stores
the results in X RAM and compares them with the values computed here.
"""
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
TOP = os.path.dirname(os.path.dirname(HERE))
LLC = os.path.expanduser("~/mc56f83000-workspace/llvm-build/bin/llc")
sys.path.insert(0, os.path.join(TOP, "tests", "c"))
import run as crun  # noqa: E402  (probe helpers)

M16, M32, M64 = 0xFFFF, 0xFFFFFFFF, (1 << 64) - 1


def s16(v):
    v &= M16
    return v - 0x10000 if v & 0x8000 else v


def s32(v):
    v &= M32
    return v - (1 << 32) if v & 0x80000000 else v


def s64(v):
    v &= M64
    return v - (1 << 64) if v >> 63 else v


# (function, args, result kind, expected)
# args: ("w", reg, value) 16-bit register, ("l", acc, value) 32-bit,
#       ("p", reg, symbol) byte pointer to a harness buffer,
#       ("sw", k, value) / ("sl", k, value) stack word/long at call-frame
#       offset k words (the callee's SP_in-2-k).
# result: "w" Y0, "l" A10, "q" A10:B10 (64-bit), "p" R2 (as byte address)
CASES = []


def case(fn, args, kind, want):
    CASES.append((fn, args, kind, want))


for a, b in [(5, 7), (0xFFFF, 1), (0x8000, 0x8000), (1234, 4321)]:
    case("add16", [("w", "Y0", a), ("w", "Y1", b)], "w", (a + b) & M16)
for a, b, c in [(100, 30, 7), (0x1234, 0x0034, 3), (7, 9, 1)]:
    x = (a - b) & M16
    y = x & c
    z = y | 256
    w = z ^ 3
    s = (w << 2) & M16
    t = (s16(s) >> 1) & M16
    u = t >> (c & 15)
    case("arith", [("w", "Y0", a), ("w", "Y1", b), ("w", "A1", c)], "w", u)
for a, b in [(0x12345678, 0x11111111), (0xFFFFFFFF, 2), (100000, 200000)]:
    case("add32", [("l", "A", a), ("l", "B", b)], "l", (a + b) & M32)
for a, b in [(0xFFFF, 0xFFFF), (0x8000, 0x7FFF), (5, 6)]:
    case("widen", [("w", "Y0", a), ("w", "Y1", b)], "l", (s16(a) + b) & M32)
case("narrow", [("l", "A", 0x12345678)], "w", 0x5678)
case("load_global", [], "w", 6)
case("load_global", [], "w", 7)
case("load_byte_global", [("w", "Y0", 0)], "w", ord("b"))
case("deref", [("p", "R2", "buf16")], "w", 0x1003)
case("get_ptr", [], "p", ("bytes", 0))
case("load_long", [("p", "R2", "buf32")], "l", 0x89ABCDEF)
for a, b in [(5, 3), (-5, 3), (0x7FFF, -0x8000), (4, 4)]:
    case("max", [("w", "Y0", a & M16), ("w", "Y1", b & M16)], "w", max(a, b) & M16)
for a, b in [(1, 2), (2, 1), (0xFFFFFFFF, 1), (5, 5)]:
    case("umin32", [("l", "A", a), ("l", "B", b)], "w", 1 if a < b else 2)
case("sum", [("p", "R2", "buf16"), ("w", "Y0", 6)], "w",
     sum([0x1000, 0x1001, 0x1002, 0x1003, 0x1004, 0x1005]) & M16)
case("locals", [("w", "Y0", 0x4242)], "w", (0x4242 + 0) & M16)          # ext() echoes Y0+Y1
case("caller", [("w", "Y0", 10)], "w", (10 + 7 + 10) & M16)
case("mul", [("w", "Y0", 300), ("w", "Y1", 7)], "w", 2100)
case("mul", [("w", "Y0", 0xFFFF), ("w", "Y1", 0xFFFF)], "w", 1)
for a, b in [(1, 2), (0xFFFFFFFF, 1), (0x123456789ABCDEF0, 0x0FEDCBA987654321)]:
    case("add64", [("l", "A", a & M32), ("l", "B", a >> 32), ("sl", 0, b & M32),
                   ("sl", 2, b >> 32)], "q", (a + b) & M64)
    case("sub64", [("l", "A", a & M32), ("l", "B", a >> 32), ("sl", 0, b & M32),
                   ("sl", 2, b >> 32)], "q", (a - b) & M64)
    case("cmp64", [("l", "A", a & M32), ("l", "B", a >> 32), ("sl", 0, b & M32),
                   ("sl", 2, b >> 32)], "w", int(s64(a) < s64(b)))
for a, n in []:                         # needs __ashldi3 (runtime, C)
    case("shl64", [("l", "A", a & M32), ("l", "B", a >> 32), ("sl", 0, n), ("sl", 2, 0)],
         "q", (a << n) & M64)
case("lots", [("w", "Y0", 1), ("w", "Y1", 2), ("w", "A1", 3), ("w", "B1", 4), ("sw", 0, 50)],
     "w", 51)
for v in [0x7F, 0x80, 0xFF, 0x1234]:
    case("sext8", [("w", "Y0", v)], "l", s16(v & 0xFF if v & 0x80 == 0 else (v & 0xFF) - 256) & M32)
for a, n in [(0x80000000, 4), (0x12345678, 31), (-1000, 3)]:
    case("ashr32v", [("l", "A", a & M32), ("l", "B", n)], "l", (s32(a) >> n) & M32)
case("bigframe", [("w", "Y0", 0x5A5A)], "w", 0x5A5A)
case("charlocal", [("w", "Y0", 0x1234)], "w", 0x34)
for x, r in [(0, 10), (1, 20), (2, 30), (7, 70), (3, 0), (0xFFFF, 0)]:
    case("sw", [("w", "Y0", x)], "w", r)
case("selp", [("w", "Y0", 0), ("p", "R2", "buf16"), ("p", "R3", "buf32")], "p", ("buf16", 0))
case("selp", [("w", "Y0", 1), ("p", "R2", "buf16"), ("p", "R3", "buf32")], "p", ("buf32", 0))
case("ptrcmp", [("p", "R2", "buf16"), ("p", "R3", "buf32")], "w", 0)   # buf32 comes first
case("ptrcmp", [("p", "R2", "buf32"), ("p", "R3", "buf16")], "w", 1)
case("load_index", [("p", "R2", "buf32"), ("w", "Y0", 1)], "l", 0x01234567)
case("icall", [("p", "R2", "fn:add16_echo"), ("w", "Y0", 41)], "w", 42)

HARNESS_DATA = """
        .data
        .p2align 2
buf32:  .long $89ABCDEF, $01234567, 5, 6
buf16:  .short $1000, $1001, $1002, $1003, $1004, $1005, $1006, $1007
        .bss
        .p2align 2
results: .zero {n}
test_done: .zero 2
"""

STUBS = """
        .text
ext:    add Y1,Y0                       ; echo Y0 + Y1
        rts
add16_echo:
        add.w #1,Y0
        rts
__ashldi3:                              ; referenced, not called by these cases
__muldi3:
__udivhi3:
__divsi3:
memcpy:
        debughlt
__mulhi3:                               ; until clang builds runtime/libgcc.c
        impy.w Y1,Y0,Y0
        rts
"""


def gen_harness():
    global CASES
    CASES = CASES[:int(os.environ.get("LIMIT", len(CASES)))]
    if os.environ.get("ONLY"):
        CASES = [c for c in CASES if c[0] in os.environ["ONLY"].split(",")]
    out = ["        .text", "main:"]
    slot = 0
    expect = []
    for fn, args, kind, want in CASES:
        frame = 0
        for a in args:
            if a[0] in ("sw", "sl"):
                frame = max(frame, a[1] + 2)
        frame = (frame + 3) & ~3
        if frame:
            out.append(f"        adda #{frame},SP,SP")
        for a in args:
            t = a[0]
            if t == "sl":
                out.append(f"        move.l #{a[2]},A")
                out.append(f"        move.l A10,X:(SP-{a[1]})" if a[1] else "        move.l A10,X:(SP)")
            elif t == "sw":
                out.append(f"        move.w #{a[2]},X0")
                out.append(f"        move.w X0,X:(SP-{a[1]})" if a[1] else "        move.w X0,X:(SP)")
        for a in args:
            t = a[0]
            if t == "w":
                reg = {"A1": "A", "B1": "B"}.get(a[1], a[1])
                out.append(f"        move.w #{a[2]},{reg}")
            elif t == "l":
                out.append(f"        move.l #{a[2]},{a[1]}")
            elif t == "p":
                sym = a[2]
                out.append(f"        move.l #{sym[3:]},{a[1]}" if sym.startswith("fn:")
                           else f"        move.l #{sym}*2,{a[1]}")
        out.append(f"        jsr {fn}")
        if frame:
            out.append(f"        adda #{-frame},SP,SP")
        if kind == "w":
            out.append(f"        move.w Y0,X:results+{slot}")
            expect.append((fn, want))
            slot += 1
        elif kind in ("l", "q", "p") and slot & 1:
            expect.append(("pad", None))
            slot += 1
        if kind == "l":
            out.append(f"        move.l A10,X:results+{slot}")
            expect += [(fn, want & M16), (fn, want >> 16)]
            slot += 2
        elif kind == "q":
            out.append(f"        move.l A10,X:results+{slot}")
            out.append(f"        move.l B10,X:results+{slot + 2}")
            expect += [(fn, (want >> 16 * i) & M16) for i in range(4)]
            slot += 4
        elif kind == "p":
            out.append(f"        move.l R2,A")
            out.append(f"        move.l A10,X:results+{slot}")
            expect += [(fn, ("lo", want)), (fn, ("hi", want))]
            slot += 2
    out += ["        move.w #$D0E5,X:test_done", "halt:   bra halt"]
    return "\n".join(out) + "\n" + STUBS + HARNESS_DATA.format(n=2 * slot + 4), expect


def main():
    b = os.path.join(HERE, "build")
    os.makedirs(b, exist_ok=True)
    asm = []
    for ll in ("basic.ll", "ops.ll"):
        s = os.path.join(b, ll[:-3] + ".s")
        crun.sh([LLC, "-mtriple=dsc", "-O2", os.path.join(HERE, ll), "-o", s])
        asm.append(s)
    harness, expect = gen_harness()
    hs = os.path.join(b, "harness.s")
    open(hs, "w").write(harness)
    image = os.path.join(b, "ll.bin")
    lst = os.path.join(b, "ll.lst")
    crun.sh([sys.executable, os.path.join(TOP, "tools", "dsc-as"), "-o", image, "-l", lst,
             os.path.join(TOP, "runtime", "crt0.asm"), hs] + asm)
    syms = {}
    in_syms = False
    for line in open(lst):
        if line.startswith("; symbols"):
            in_syms = True
        elif in_syms and line.strip():
            v, k = line.split()
            syms[k] = int(v, 16)
    probe = crun.load_probe()
    p = probe.Probe()
    try:
        p.init()
        if not p.halted():
            p.cmd([probe.CMD_HALT])
        p.agent_start()
        words = p.agent_program(0, probe.load_image(image))
        p.agent_verify(0, words)
        p.cmd([probe.CMD_HALT])
        p.write_words("x", syms["test_done"], [0])     # RAM survives reset
        p.reset(probe.RESET_TO_NORMAL)
        t0 = time.monotonic()
        while True:
            time.sleep(0.3)
            if not p.halted():
                p.cmd([probe.CMD_HALT])
            if p.read_words("x", syms["test_done"], 1)[0] == 0xD0E5:
                break
            if time.monotonic() - t0 > 20:
                sys.exit(f"timeout, pc {p.read_reg(probe.REGS.index('pc')):06x}")
            p.cmd([probe.CMD_GO])
        got = p.read_words("x", syms["results"], len(expect))
    finally:
        p.close()
    bad = 0
    for i, ((fn, want), g) in enumerate(zip(expect, got)):
        if fn == "pad":
            continue
        if isinstance(want, tuple):
            half, (sym, off) = want
            v = syms[sym] * 2 + off
            want = v & M16 if half == "lo" else v >> 16
        if want != g:
            bad += 1
            print(f"  {fn}: word {i}: want {want:04x} got {g:04x}")
    print(f"{len(expect) - bad}/{len(expect)} result words ok, {len(CASES)} calls")
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
