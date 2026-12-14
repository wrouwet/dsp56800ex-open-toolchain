#!/usr/bin/env python3
"""EFPU semantics of the simulator (tools/isa/efpu.py) against the host.

Round to nearest: normal results must equal IEEE float32 (computed in
double and rounded once more, which is exact for + - * / sqrt of float32
operands). Other rounding modes: the result brackets the exact value.
Special operands: the default results and flags of the DSP56800EF
manual's tables (inputs that are Inf, NaN or denormal; overflow,
underflow, divide by zero; conversions that saturate)."""
import math
import os
import random
import struct
import subprocess
import sys
import tempfile
import unittest
from fractions import Fraction as Q

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tools", "isa"))
import efpu  # noqa: E402
import sim56800  # noqa: E402

PMAX, NMAX = 0x7F7FFFFF, 0xFF7FFFFF
INF, NAN, DEN = 0x7F800000, 0x7FC00000, 0x00000123
ONE, TWO = 0x3F800000, 0x40000000


def f2b(x):
    return struct.unpack("<I", struct.pack("<f", x))[0]


def b2f(b):
    return struct.unpack("<f", struct.pack("<I", b))[0]


def rnd_norm(r):
    """A random normal float32 bit pattern, exponents kept moderate."""
    e = r.randint(127 - 40, 127 + 40)
    return r.getrandbits(1) << 31 | e << 23 | r.getrandbits(23)


class Unit:
    def __init__(self, mode=0):
        self.c = sim56800.CPU([], cpu="56800ef")
        self.c.fpcsr = mode

    def op(self, mn, *vals):
        """Run mn on F0, F1 (, F2 for multiply-add) -> F2 / F1."""
        for i, v in enumerate(vals):
            self.c.f[i] = v
        n = len(vals)
        if mn in ("fsabs", "fsnabs", "fsneg", "fssqrt") or mn.startswith(("fscf", "fsct")):
            efpu.execute(self.c, mn, "F0,F1")
            return self.c.f[1]
        if mn.startswith(("fscmp", "fstst")):
            efpu.execute(self.c, mn, "F0,F1")
            return self.c.fpcsr >> 28
        efpu.execute(self.c, mn, "F0,F1,F2")
        return self.c.f[2] if n == 2 or mn.endswith(("madd", "msub")) else self.c.f[2]

    def flags(self):
        f = self.c.fpcsr
        return {k for k, b in (("INV", efpu.FINV), ("OVF", efpu.FOVF), ("UNF", efpu.FUNF),
                               ("DBZ", efpu.FDBZ), ("INXS", efpu.FINXS)) if f & b}


class TestRoundNearest(unittest.TestCase):
    def test_arith_vs_host(self):
        r = random.Random(1)
        u = Unit()
        for _ in range(4000):
            a, b = rnd_norm(r), rnd_norm(r)
            fa, fb = b2f(a), b2f(b)
            for mn, want in (("fsadd", fa + fb), ("fssub", fa - fb), ("fsmul", fa * fb),
                             ("fsdiv", fa / fb)):
                w = f2b(want)
                if efpu.kind(w) != "norm":
                    continue
                self.assertEqual(u.op(mn, a, b), w, f"{mn} {a:08x} {b:08x}")

    def test_sqrt_vs_host(self):
        r = random.Random(2)
        u = Unit()
        for _ in range(3000):
            a = rnd_norm(r) & 0x7FFFFFFF
            self.assertEqual(u.op("fssqrt", a), f2b(math.sqrt(b2f(a))), f"{a:08x}")

    def test_madd_rounds_product_first(self):
        r = random.Random(3)
        u = Unit()
        for _ in range(2000):
            a, b, d = rnd_norm(r), rnd_norm(r), rnd_norm(r)
            p = b2f(f2b(b2f(a) * b2f(b)))
            for mn, want in (("fsmadd", p + b2f(d)), ("fsmsub", p - b2f(d)),
                             ("fsnmadd", -(p + b2f(d))), ("fsnmsub", -(p - b2f(d)))):
                w = f2b(want)
                if efpu.kind(w) != "norm" or efpu.kind(f2b(p)) != "norm":
                    continue
                u.c.f[:3] = [a, b, d]
                efpu.execute(u.c, mn, "F0,F1,F2")
                self.assertEqual(u.c.f[2], w, f"{mn} {a:08x} {b:08x} {d:08x}")

    def test_int_conversions(self):
        u = Unit()
        r = random.Random(4)
        vals = [0, 1, -1, 2**24 + 1, -(2**24) - 3, 2**31 - 1, -(2**31), 123456789]
        vals += [r.randint(-(2**31), 2**31 - 1) for _ in range(500)]
        for v in vals:
            self.assertEqual(u.op("fscfsi", v & 0xFFFFFFFF), f2b(float(v)), v)
            self.assertEqual(u.op("fscfui", v & 0xFFFFFFFF), f2b(float(v & 0xFFFFFFFF)), v)
        for _ in range(2000):
            a = rnd_norm(r)
            x = b2f(a)
            if abs(x) < 2**31:
                self.assertEqual(u.op("fsctsiz", a), int(x) & 0xFFFFFFFF, f"{a:08x}")
                self.assertEqual(u.op("fsctsi", a), round(x) & 0xFFFFFFFF, f"{a:08x}")
            if 0 <= x < 2**32:
                self.assertEqual(u.op("fsctuiz", a), int(x), f"{a:08x}")

    def test_fraction_conversions(self):
        u = Unit()
        self.assertEqual(u.op("fscfsf", 0x40000000), f2b(0.5))
        self.assertEqual(u.op("fscfsf", 0x80000000), f2b(-1.0))
        self.assertEqual(u.op("fsctsf", f2b(0.5)), 0x40000000)
        self.assertEqual(u.op("fsctsf", f2b(-1.0)), 0x80000000)
        self.assertEqual(u.op("fsctsf", f2b(1.0)), 0x7FFFFFFF)
        self.assertIn("INV", u.flags())
        self.assertEqual(u.op("fsctsf", f2b(-0.25)), 0xE0000000)

    def test_half(self):
        u = Unit()
        for x, h in ((1.0, 0x3C00), (-2.0, 0xC000), (65504.0, 0x7BFF), (0.0, 0)):
            self.assertEqual(u.op("fscth", f2b(x)), h)
            self.assertEqual(u.op("fscfh", h), f2b(x))
        self.assertEqual(u.op("fscth", f2b(1e6)), 0x7BFF)
        self.assertIn("OVF", u.flags())
        self.assertEqual(u.op("fscth", f2b(-1e-9)), 0x8000)
        self.assertIn("UNF", u.flags())
        self.assertEqual(u.op("fscfh", 0x7C00), PMAX)      # half Inf
        self.assertIn("INV", u.flags())


class TestRoundingModes(unittest.TestCase):
    def test_bracket(self):
        r = random.Random(5)
        for mode in (1, 2, 3):
            u = Unit(mode)
            for _ in range(1500):
                a, b = rnd_norm(r), rnd_norm(r)
                for mn, exact in (("fsadd", efpu.value(a) + efpu.value(b)),
                                  ("fsmul", efpu.value(a) * efpu.value(b)),
                                  ("fsdiv", efpu.value(a) / efpu.value(b))):
                    got = u.op(mn, a, b)
                    if exact == 0:
                        continue
                    g = efpu.value(got)
                    up = efpu.value(got + 1) if got & 0x7FFFFFFF < PMAX else None
                    dn = efpu.value(got - 1) if got & 0x7FFFFF else None
                    if mode == 1:                       # toward zero
                        self.assertLessEqual(abs(g), abs(exact))
                        if up is not None:
                            self.assertGreater(abs(up), abs(exact))
                    elif mode == 2:                     # toward +inf
                        self.assertGreaterEqual(g, exact)
                        nxt = dn if g > 0 else up
                        if nxt is not None:
                            self.assertLess(nxt, exact)
                    else:                               # toward -inf
                        self.assertLessEqual(g, exact)
                        nxt = up if g > 0 else dn
                        if nxt is not None:
                            self.assertGreater(nxt, exact)

    def test_int_modes(self):
        x = f2b(2.5)
        for mode, want in ((0, 2), (1, 2), (2, 3), (3, 2)):
            self.assertEqual(Unit(mode).op("fsctsi", x), want)
        x = f2b(-2.5)
        for mode, want in ((0, -2), (1, -2), (2, -2), (3, -3)):
            self.assertEqual(Unit(mode).op("fsctsi", x), want & 0xFFFFFFFF)


class TestSpecial(unittest.TestCase):
    def test_add_specials(self):
        u = Unit()
        self.assertEqual(u.op("fsadd", INF, ONE), PMAX)
        self.assertEqual(u.flags(), {"INV"})
        self.assertEqual(u.op("fsadd", ONE, NAN | 1 << 31), NMAX)
        self.assertEqual(u.op("fsadd", DEN, TWO), TWO)
        self.assertEqual(u.flags(), {"INV"})
        self.assertEqual(u.op("fsadd", 0, 0x80000000), 0)            # +0 + -0
        self.assertEqual(Unit(3).op("fsadd", 0, 0x80000000), 0x80000000)
        self.assertEqual(u.op("fsadd", ONE, ONE | 1 << 31), 0)         # exact zero
        self.assertEqual(u.op("fsadd", PMAX, PMAX), PMAX)
        self.assertEqual(u.flags(), {"OVF", "INXS"})

    def test_underflow(self):
        u = Unit()
        tiny = 0x00800000                                              # pmin
        self.assertEqual(u.op("fsmul", tiny, 0x3F000000), 0)           # pmin / 2
        self.assertEqual(u.flags(), {"UNF", "INXS"})
        self.assertEqual(u.op("fsmul", tiny | 1 << 31, 0x3F000000), 0x80000000)
        # add underflow gives +0 except in round toward -inf
        self.assertEqual(u.op("fssub", 0x00C00000, tiny), 0)
        self.assertEqual(Unit(3).op("fssub", 0x00C00000, tiny), 0x80000000)

    def test_mul_div(self):
        u = Unit()
        self.assertEqual(u.op("fsmul", INF, 0), 0)
        self.assertEqual(u.op("fsmul", INF | 1 << 31, TWO), NMAX)
        self.assertEqual(u.op("fsdiv", ONE, 0), PMAX)
        self.assertEqual(u.flags(), {"DBZ"})
        self.assertEqual(u.op("fsdiv", 0, 0), PMAX)
        self.assertEqual(u.flags(), {"INV"})
        self.assertEqual(u.op("fsdiv", ONE, INF | 1 << 31), 0x80000000)
        self.assertEqual(u.op("fsdiv", 0, TWO), 0)

    def test_sqrt_special(self):
        u = Unit()
        self.assertEqual(u.op("fssqrt", ONE | 1 << 31), 0x80000000)
        self.assertEqual(u.flags(), {"INV"})
        self.assertEqual(u.op("fssqrt", INF), PMAX)
        self.assertEqual(u.op("fssqrt", 0x80000000), 0x80000000)

    def test_int_saturation(self):
        u = Unit()
        self.assertEqual(u.op("fsctsi", f2b(3e9)), 0x7FFFFFFF)
        self.assertIn("INV", u.flags())
        self.assertEqual(u.op("fsctsi", f2b(-2147483648.0)), 0x80000000)
        self.assertNotIn("INV", u.flags())
        self.assertEqual(u.op("fsctui", f2b(-5.0)), 0)
        self.assertEqual(u.op("fsctui", f2b(5e9)), 0xFFFFFFFF)
        self.assertEqual(u.op("fsctsi", NAN), 0)
        self.assertEqual(u.op("fsctsi", INF | 1 << 31), 0x80000000)

    def test_compare_codes(self):
        u = Unit()
        self.assertEqual(u.op("fscmpeq", 0, 0x80000000), 0b0100)        # +0 == -0
        self.assertEqual(u.op("fscmpgt", TWO, ONE), 0b0000)            # Z clear when true
        self.assertEqual(u.op("fscmpgt", ONE, TWO), 0b0100)
        self.assertEqual(u.op("fscmplt", ONE | 1 << 31, ONE), 0b1000)
        self.assertEqual(u.c.sr & 0xF, 0b1000)                          # CCR too
        self.assertEqual(u.op("fststgt", INF, PMAX), 0b0000)           # raw e, f order
        self.assertIn("INV", u.flags())

    def test_minmax(self):
        u = Unit()
        self.assertEqual(u.op("fsmax", 0x80000000, 0), 0)
        self.assertEqual(u.op("fsmin", 0x80000000, 0), 0x80000000)
        self.assertEqual(u.op("fsmax", NAN, ONE), ONE)
        self.assertEqual(u.op("fsmax", INF, ONE), PMAX)
        self.assertEqual(u.op("fsmin", DEN | 1 << 31, ONE), 0x80000000)

    def test_inexact_sticky_and_gx(self):
        u = Unit()
        u.op("fsadd", ONE, 0x33800000)                                  # 1 + 2^-24: tie
        self.assertTrue(u.c.fpcsr & efpu.FG)
        self.assertFalse(u.c.fpcsr & efpu.FX)
        self.assertIn("INXS", u.flags())
        u.op("fsadd", ONE, ONE)                                         # exact: FINXS stays
        self.assertIn("INXS", u.flags())
        self.assertFalse(u.c.fpcsr & (efpu.FG | efpu.FX))


class TestMoves(unittest.TestCase):
    def test_register_and_memory_moves(self):
        c = sim56800.CPU([], cpu="56800ef")
        c.acc["A"] = 0x12345678
        efpu.execute(c, "fspld", "A10,F3")
        self.assertEqual(c.f[3], 0x12345678)
        c.f[1] = 0x80000001
        efpu.execute(c, "fspst", "F1,B10")
        self.assertEqual(c.acc["B"], -0x7FFFFFFF)                     # FF2 = sign
        c.r["R2"] = 0x100
        c.xw32(0x100, 0xCAFEF00D)
        efpu.execute(c, "fsmld.l", "X:(R2)+,F0")
        self.assertEqual((c.f[0], c.r["R2"]), (0xCAFEF00D, 0x102))
        efpu.execute(c, "fsmst.w", "F0,X:(R2+3)")
        self.assertEqual(c.xr(0x105), 0xF00D)
        c.fpcsr = 2
        efpu.execute(c, "fssst", "FPCSR,Y")
        self.assertEqual(c.rd("Y"), 2)


class TestProgram(unittest.TestCase):
    """dsc-as --cpu=56800ef, then the simulator: decode, operands, flow."""

    SRC = """
        .text
start:
        move.l  #$3fc00000,A            ; 1.5
        fspld   A10,F0
        move.l  #$40200000,A            ; 2.5
        fspld   A10,F1
        fsmul   F0,F1,F2                ; 3.75
        fsadd   F2,F0,F3                ; 5.25
        fsdiv   F3,F1,F4                ; 2.1
        fssqrt  F3,F5
        fsctsi  F3,F6                   ; 5
        fspst   F4,B10
        fspst   F6,C10
        move.l  #$200,R0
        fsmst.l F5,X:(R0+4)
        fsmld.w X:(R0+4),F7
        ; sum of 1..10 as floats, in a hardware loop
        move.l  #0,A
        fspld   A10,F2
        move.l  #$3f800000,A
        fspld   A10,F0                  ; 1.0
        fsfld   F0,F1                   ; i
        move.w  #10,Y0
        do      Y0,done
        fsadd   F2,F1,F2
        fsadd   F1,F0,F1
done:
        fscmpgt F2,F3                   ; 55 > 5.25: Z clear
        fssst   FPCSR,D10
        fspst   F2,Y
        debughlt
"""

    def test_run(self):
        with tempfile.TemporaryDirectory() as d:
            src, out = os.path.join(d, "a.asm"), os.path.join(d, "a.bin")
            with open(src, "w") as f:
                f.write(self.SRC)
            subprocess.run([sys.executable, os.path.join(os.path.dirname(efpu.__file__), "..", "dsc-as"),
                            "--cpu=56800ef", "-o", out, src], check=True, capture_output=True)
            with open(out, "rb") as f:
                data = f.read()
        c = sim56800.CPU(list(struct.unpack(f"<{len(data) // 2}H", data)), cpu="56800ef")
        with self.assertRaises(sim56800.Halt):
            c.run(10000)
        self.assertEqual(c.acc["B"] & 0xFFFFFFFF, f2b(5.25 / 2.5))
        self.assertEqual(c.acc["C"], 5)
        self.assertEqual(c.f[5], f2b(math.sqrt(5.25)))
        self.assertEqual(c.xr32(0x204), c.f[5])
        self.assertEqual(c.f[7], c.f[5] & 0xFFFF)
        self.assertEqual(c.rd("Y"), f2b(55.0))
        self.assertEqual(c.acc["D"] >> 28 & 0xF, 0)       # FPCC after fscmpgt (true)
        self.assertEqual(c.sr & 4, 0)


if __name__ == "__main__":
    unittest.main()
