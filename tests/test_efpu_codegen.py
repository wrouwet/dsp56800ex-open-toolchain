#!/usr/bin/env python3
"""clang -mcpu=56800ef: float C becomes EFPU instructions (and the default
CPU keeps soft float). Needs the built compiler (../llvm-build), skipped
otherwise. The results themselves are checked on the simulator by
tests/c/run_sim.py with TFLAGS=-mcpu=56800ef."""
import os
import re
import subprocess
import tempfile
import unittest

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
CLANG = os.environ.get("CLANG", os.path.expanduser("~/mc56f83000-workspace/llvm-build/bin/clang"))


def compile_c(src, cpu="56800ef"):
    with tempfile.TemporaryDirectory() as d:
        c = os.path.join(d, "t.c")
        with open(c, "w") as f:
            f.write(src)
        out = subprocess.run([CLANG, "--target=dsc", f"-mcpu={cpu}", "-O2", "-ffreestanding",
                              "-S", c, "-o", "-"], check=True, capture_output=True, text=True)
    return [ln.split(None, 1)[0] for ln in out.stdout.splitlines()
            if ln.startswith("\t") and not ln.strip().startswith(".")]


@unittest.skipUnless(os.path.exists(CLANG), "llvm-build not built")
class TestEFPUCodegen(unittest.TestCase):
    def test_arith(self):
        ops = compile_c("float f(float a, float b, float c) { return (a + b) * c / (a - b); }")
        for mn in ("fsadd", "fssub", "fsmul", "fsdiv"):
            self.assertIn(mn, ops)
        self.assertFalse(any(o == "jsr" for o in ops))

    def test_flush_to_zero(self):
        # the EFPU flushes denormals: a - b can be 0 with a > b, so the
        # subtraction must stay (denormal mode preserve-sign for float)
        ops = compile_c("int f(float a, float b) { float d = a - b; return d > 0.0f; }")
        self.assertIn("fssub", ops)

    def test_clamp(self):
        # clamps against constants other than +-0 become FSMAX / FSMIN,
        # nested ones too (min of a max with a smaller bound)
        ops = compile_c("float f(float x) { return x > 0.9f ? 0.9f : x < -0.9f ? -0.9f : x; }")
        self.assertIn("fsmax", ops)
        self.assertIn("fsmin", ops)
        self.assertNotIn("fscmpgt", ops)
        ops = compile_c("float f(float x) { return 2.0f < x ? x : 2.0f; }")
        self.assertIn("fsmax", ops)
        # against 0 the select stays: max(-0, +0) may give the other zero
        ops = compile_c("float f(float x) { return x < 0.0f ? 0.0f : x; }")
        self.assertNotIn("fsmax", ops)
        # bounds the wrong way round are not a clamp
        ops = compile_c("float f(float x) { return x > -0.5f ? -0.5f : x < 0.5f ? 0.5f : x; }")
        self.assertNotIn("fsmin", ops)

    def test_interrupt_fpcsr(self):
        # a handler with EFPU arithmetic saves and restores the FPCSR (and
        # the F registers); one that only moves floats doesn't, nor does
        # an ordinary function
        ops = compile_c("volatile float g; __attribute__((interrupt)) void h(void) { g = g * 1.5f; }")
        self.assertIn("fssst", ops)
        self.assertIn("fssld", ops)
        self.assertIn("rti", ops)
        ops = compile_c("volatile float g, k; __attribute__((interrupt)) void h(void) { g = k; }")
        self.assertNotIn("fssst", ops)
        ops = compile_c("volatile float g; void f(void) { g = g * 1.5f; }")
        self.assertNotIn("fssst", ops)

    def test_half(self):
        # __fp16 storage (this crashed instruction selection on the EF)
        # and _Float16 arithmetic: FSCFH / FSCTH on the EF, compiler-rt
        # calls on the EX
        src = ("__fp16 h; float f(void) { return h; } void g(float x) { h = x; }"
               " _Float16 m(_Float16 a, _Float16 b) { return a * b; }")
        ops = compile_c(src)
        self.assertIn("fscfh", ops)
        self.assertIn("fscth", ops)
        self.assertNotIn("jsr", ops)
        ops = compile_c(src, cpu="56800ex")
        self.assertIn("jsr", ops)

    def test_select_of_float_constants(self):
        # a select between two float constants stays a select (the DAG
        # combiner's constant-pool table had no lowering: instruction
        # selection failed on libm's atan2f)
        ops = compile_c("float f(float y) { return y > 0.0f ? 1.5f : -1.5f; }")
        self.assertIn("fscmpgt", ops)

    def test_float_select_diamond(self):
        # outside a loop of one block, a float select is a branch over an
        # FSFLD on the F registers, not a Tcc of the bit patterns through A
        # and B (which saved them on the stack when live)
        ops = compile_c("float f(float a, float b, float c) { return a > b ? c : a * b; }")
        self.assertTrue("beq" in ops or "bne" in ops)
        self.assertNotIn("tgt", ops)
        self.assertNotIn("tle", ops)

    def test_float_select_in_loop(self):
        # in a loop of one block it stays a Tcc, so the loop stays one block
        # and becomes a DO loop
        src = """void f(const float *x, float *y, short n) {
            for (short i = 0; i < n; i++) y[i] = x[i] > 2.5f ? x[i] * 3.0f : x[i] * 0.5f; }"""
        ops = compile_c(src)
        self.assertIn("do", ops)
        self.assertTrue(any(o.startswith("t") and o in ("tgt", "tle", "tne", "teq", "tlt", "tge")
                            for o in ops))

    def test_argmax_one_branch(self):
        # `if (x[i] > m) { m = x[i]; k = i; }`: SimplifyCFG makes a float and
        # an int select on one compare; DSCSelectBranch makes them one
        # branch again (one FSCMPGT, no Tcc and no stack traffic in the loop)
        src = """float f(const float *x, short n, short *idx) {
            float m = x[0]; short k = 0;
            for (short i = 1; i < n; i++) if (x[i] > m) { m = x[i]; k = i; }
            *idx = k; return m; }"""
        ops = compile_c(src)
        self.assertEqual(ops.count("fscmpgt"), 1)
        self.assertNotIn("tne", ops)
        self.assertNotIn("teq", ops)

    def test_delay_line_do_loop(self):
        # `for (j = m - 1; j > 0; j--) z[j] = z[j - 1]` ends with an unsigned
        # test against 3 after the decrement: still a DO loop (the count
        # clamped to >= 1 in the preheader), on both cores
        for cpu, ty in (("56800ef", "float"), ("56800ex", "short")):
            ops = compile_c(f"void f({ty} *z, short m) {{ for (short j = m - 1; j > 0; j--) z[j] = z[j - 1]; }}", cpu)
            self.assertIn("do", ops, cpu)
            self.assertNotIn("bcc", ops, cpu)

    def test_counted_from_one_do_loop(self):
        # `for (i = 1; i < n; i++)`: a down-counter from n - 1, still a DO
        # loop on both cores
        for cpu, ty in (("56800ef", "float"), ("56800ex", "short")):
            ops = compile_c(f"void f({ty} *z, const {ty} *x, short n) {{ for (short i = 1; i < n; i++) z[i] = x[i - 1]; }}", cpu)
            self.assertIn("do", ops, cpu)

    def test_select_from_data_register(self):
        # EX argmax: the integer selects save nothing on the stack (Tcc
        # X0,A takes the loaded value; a free accumulator for the index)
        src = """short f(const short *x, short n, short *idx) { short m = x[0]; short k = 0;
            for (short i = 1; i < n; i++) if (x[i] > m) { m = x[i]; k = i; }
            *idx = k; return m; }"""
        ops = compile_c(src, "56800ex")
        body = ops[ops.index("do"):ops.index("add.w")]
        self.assertEqual(body.count("tgt"), 2)
        self.assertNotIn("move.l", body)

    def test_loaded_pointer_post_increment(self):
        # pointers loaded from a struct feed the AGU once (DSCAGUOpt
        # inputs): the dot loop's loads are X:(Rn)+, no accumulator copies
        src = """typedef struct { const float *h; const float *s; short n; } t;
            float f(const t *p) { float y = 0.0f;
            for (short i = 0; i < p->n; i++) y = p->h[i] * p->s[i] + y;
            return y; }"""
        with tempfile.TemporaryDirectory() as d:
            c = os.path.join(d, "t.c")
            with open(c, "w") as fh:
                fh.write(src)
            asm = subprocess.run([CLANG, "--target=dsc", "-mcpu=56800ef", "-O2", "-ffreestanding",
                                  "-S", c, "-o", "-"], check=True, capture_output=True,
                                 text=True).stdout
        self.assertEqual(len(re.findall(r"fsmld\.l\tX:\(R\d\)\+", asm)), 2)

    def test_multiply_add(self):
        self.assertIn("fsmadd", compile_c("float f(float a, float b, float c) { return a * b + c; }"))
        self.assertIn("fsmsub", compile_c("float f(float a, float b, float c) { return a * b - c; }"))
        # c - a * b is not FSNMSUB (-0 instead of +0)
        ops = compile_c("float f(float a, float b, float c) { return c - a * b; }")
        self.assertNotIn("fsnmsub", ops)

    def test_compares_and_conversions(self):
        ops = compile_c("int f(float a, float b) { return a < b; }")
        self.assertIn("fscmplt", ops)
        ops = compile_c("long f(float a) { return (long)a; } float g(long x) { return x; }")
        self.assertIn("fsctsiz", ops)
        self.assertIn("fscfsi", ops)
        ops = compile_c("float f(float a, float b) { return __builtin_elementwise_maxnum(a, b)"
                        " + __builtin_elementwise_sqrt(a); }")
        self.assertIn("fsmax", ops)
        self.assertIn("fssqrt", ops)

    def test_ex_stays_soft_float(self):
        ops = compile_c("float f(float a, float b) { return a * b; }", cpu="56800ex")
        self.assertFalse(any(re.match(r"fs", o) for o in ops))
        self.assertIn("jsr", ops)

    def test_macro(self):
        ops = compile_c("#ifdef __DSP56800EF__\nint f(void) { return 1; }\n#endif\n")
        self.assertTrue(ops)


if __name__ == "__main__":
    unittest.main()
