#!/usr/bin/env python3
"""runtime/libm.c against glibc on the host (tests/libm/accuracy.c): the
exact functions give glibc's bits, the approximations stay within their
documented ulp bounds (include/dsc_math.h). tests/c/t_libm.c checks that
the DSC targets give the host build's bits."""
import os
import shutil
import subprocess
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))


@unittest.skipUnless(shutil.which("gcc"), "needs gcc")
class TestLibm(unittest.TestCase):
    def test_accuracy(self):
        with tempfile.TemporaryDirectory() as d:
            exe = os.path.join(d, "acc")
            subprocess.run(["gcc", "-O2", "-ffp-contract=off", "-o", exe,
                            os.path.join(HERE, "libm", "accuracy.c"), "-lm"], check=True)
            r = subprocess.run([exe], capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stdout)


if __name__ == "__main__":
    unittest.main()
