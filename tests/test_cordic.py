#!/usr/bin/env python3
"""The DSP56800EF CORDIC engine: crdpld / crdpst encodings, the
simulator's model (tools/isa/cordic.py) against math over the manual's
input ranges, and a program through dsc-as and the simulator (start by
CDC or by a CZ write, the wait of an early read). The model's rounding
is an assumption (see cordic.py); tests/c/t_crdeng.c checks that the
simulated instructions and include/dsc_cordic.h's C agree bit for bit."""
import math
import os
import struct
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tools", "isa"))
import cordic  # noqa: E402
import dsc56800ef  # noqa: E402
import sim56800  # noqa: E402

q, f = cordic.q27, cordic.from_q27
DSC_AS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tools", "dsc-as")


def cdc(miu, t, n=24):
    return miu << 14 | t << 13 | n << 8


class TestEncoding(unittest.TestCase):
    def test_roundtrip(self):
        for ireg, h in (("A10", 0), ("B10", 1), ("C10", 2), ("D10", 3), ("Y", 7)):
            for k, creg in enumerate(("CX", "CY", "CZ", "CDC")):
                w = dsc56800ef.encode(f"crdpld {ireg},{creg}", int)
                self.assertEqual(w, [0x4388 + h, k << 12 | 0x023])
                self.assertEqual(dsc56800ef.decode(w)[0], f"crdpld {ireg},{creg}")
                w = dsc56800ef.encode(f"crdpst {creg},{ireg}", int)
                self.assertEqual(w, [0x4398 + h, k << 6 | 0x02B])
                self.assertEqual(dsc56800ef.decode(w)[0], f"crdpst {creg},{ireg}")

    def test_no_clash_with_fspld(self):
        self.assertEqual(dsc56800ef.decode([0x4388, 0x1022])[0], "fspld A10,F1")
        self.assertEqual(dsc56800ef.decode([0x4398, 0x006A])[0], "fspst F1,A10")


class TestModel(unittest.TestCase):
    """The functions of the manual's tables, 24 iterations."""
    TOL = 1e-6

    def test_gains(self):
        kn = math.prod(math.sqrt(1 + 4.0 ** -i) for i in range(24))
        ln = math.prod(math.sqrt(1 - 4.0 ** -i) for i in cordic.hyperbolic_steps(24))
        self.assertEqual(round(cordic.Q27 / kn), 0x04DBA76D)
        self.assertEqual(round(cordic.Q27 / ln), 0x09A8F439)

    def test_sincos(self):
        for k in range(-500, 501, 7):
            a = k / 1000
            x, y, _ = cordic.run(0x04DBA76D, 0, q(a), cdc(0, 0))
            self.assertAlmostEqual(f(x), math.cos(a * math.pi), delta=self.TOL)
            self.assertAlmostEqual(f(y), math.sin(a * math.pi), delta=self.TOL)

    def test_atan(self):
        for k in range(-160, 161, 3):
            v = k / 10
            _, _, z = cordic.run(0x03333333, q(v * 0.4), 0, cdc(0, 1))
            self.assertAlmostEqual(f(z) * math.pi, math.atan(v), delta=self.TOL)

    def test_hyperbolic(self):
        for k in range(-100, 101, 5):
            a = k / 100
            x, y, _ = cordic.run(0x09A8F439, 0, q(a), cdc(1, 0))
            self.assertAlmostEqual(f(x), math.cosh(a), delta=self.TOL)
            self.assertAlmostEqual(f(y), math.sinh(a), delta=self.TOL)
        for k in range(-80, 81, 5):
            _, _, z = cordic.run(q(1), q(k / 100), 0, cdc(1, 1))
            self.assertAlmostEqual(f(z), math.atanh(k / 100), delta=self.TOL)

    def test_sqrt_ln(self):
        for k in range(12, 935, 11):
            v = k / 100
            x, _, z = cordic.run(q((v + 1) / 2), q((v - 1) / 2), 0, cdc(1, 1))
            self.assertAlmostEqual(f(x) * 1.2074970677631, math.sqrt(v), delta=self.TOL)
            self.assertAlmostEqual(2 * f(z), math.log(v), delta=self.TOL)


class TestProgram(unittest.TestCase):
    SRC = """
        .text
start:
        move.l  #$04DBA76D,A            ; 1/Kn
        crdpld  A10,CX
        clr     B
        crdpld  B10,CY
        move.l  #$01555555,C            ; 1/6 (pi/6)
        crdpld  C10,CZ
        move.l  #$1801,D                ; circular rotation, 24 iterations, start
        crdpld  D10,CDC
        crdpst  CY,B10                  ; sin(pi/6), after the run
        crdpst  CX,C10
        move.l  #$1802,D                ; start on CZ writes
        crdpld  D10,CDC
        move.l  #$04DBA76D,A
        crdpld  A10,CX
        clr     A
        crdpld  A10,CY
        move.l  #$04000000,A            ; 1/2
        crdpld  A10,CZ
        crdpst  CX,Y                    ; cos(pi/2)
        crdpst  CDC,D10
        debughlt
"""

    def test_run(self):
        with tempfile.TemporaryDirectory() as d:
            src, out = os.path.join(d, "a.asm"), os.path.join(d, "a.bin")
            with open(src, "w") as fh:
                fh.write(self.SRC)
            subprocess.run([sys.executable, DSC_AS, "--cpu=56800ef", "-o", out, src], check=True,
                           capture_output=True)
            with open(out, "rb") as fh:
                data = fh.read()
            r = subprocess.run([sys.executable, DSC_AS, "-o", out, src], capture_output=True, text=True)
            self.assertNotEqual(r.returncode, 0)            # not without --cpu=56800ef
        c = sim56800.CPU(list(struct.unpack(f"<{len(data) // 2}H", data)), cpu="56800ef")
        with self.assertRaises(sim56800.Halt):
            c.run(1000)
        self.assertAlmostEqual(f(c.acc["B"]), 0.5, delta=1e-6)
        self.assertEqual(c.acc["B"] >> 32, 0)               # extension from bit 31
        self.assertAlmostEqual(f(c.acc["C"]), math.sqrt(3) / 2, delta=1e-6)
        self.assertAlmostEqual(f(c.rd("Y")), 0.0, delta=1e-6)
        self.assertEqual(c.acc["D"], 0x1802)                # SRT reads as 0
        # the first crdpst waited for the run: 24 / 2 + 2 cycles after the start
        self.assertGreaterEqual(c.cycles, 14)


if __name__ == "__main__":
    unittest.main()
