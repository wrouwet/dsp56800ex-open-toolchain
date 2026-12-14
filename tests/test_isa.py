"""Standalone tests for the DSP56800EX tools. No board needed: they check
encodings against the manual and the chip, and compare against golden data
in tests/golden/.

Run: python3 -m unittest discover -s tests   (or: make test)
"""
import os
import re
import struct
import subprocess
import sys
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
GOLDEN = os.path.join(ROOT, "tests", "golden")
sys.path.insert(0, os.path.join(ROOT, "tools", "isa"))

import dsc56800ex as isa  # noqa: E402
import dsc_asm  # noqa: E402


def load_words(name):
    data = open(os.path.join(GOLDEN, name), "rb").read()
    return list(struct.unpack(f"<{len(data) // 2}H", data))


def literal(s):
    s = s.strip()
    neg = s.startswith("-")
    s = s.lstrip("-+")
    v = int(s[1:], 16) if s.startswith("$") else int(s, 0)
    return -v if neg else v


def sweep(dec, words, start):
    """Linear sweep from start; yields decoded instructions."""
    pc = start
    while pc < len(words):
        insn = dec.decode(pc, words[pc:pc + 4])
        if insn is None:
            pc += 1
            continue
        yield insn
        pc += len(insn)


class TestDisassembler(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.dec = isa.Decoder()
        cls.img = load_words("hello-asm.bin")

    def test_vector_table(self):
        self.assertEqual(self.dec.decode(0, self.img[:4]).text, "jmp $208")

    def test_startup_sequence(self):
        text = [i.text for i in sweep(self.dec, self.img[:0x220], 0x208)]
        self.assertEqual(text[0], "bfclr #2,X:$e320")       # COP off
        self.assertIn("moveu.w #$ffff,M01", text)

    def test_adda_is_signed_17_bit(self):
        # ADDA #xxxx,Rm,Rn: bit V (bit 11) is bit 16 of the immediate.
        self.assertEqual(self.dec.decode(0, [0x8AB4, 0xFFFA, 0, 0]).text, "adda #-6,SP,R0")


class TestAssembler(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.dec = isa.Decoder()

    def test_roundtrip_image(self):
        """Disassembling and reassembling hello-asm gives back the words."""
        words = load_words("hello-asm.bin")
        n, bad = 0, []
        for insn in sweep(self.dec, words, 0x208):
            got = dsc_asm.encode(insn.text, insn.addr, literal, self.dec)
            alt = self.dec.decode(insn.addr, got + [0, 0, 0])
            if got != insn.words and (alt is None or alt.text != insn.text):
                bad.append(f"{insn.addr:06x} {insn.text}")
            n += 1
        self.assertGreater(n, 100)
        self.assertEqual(bad, [])

    def test_adda_negative(self):
        got = dsc_asm.encode("adda #-4,SP,SP", 0, literal, self.dec)
        self.assertEqual(got, [0x8ABF, 0xFFFC])

    def test_bp_offsets_zero_extend(self):
        # X:(Rn+xxxx) zero-extends for .BP: a negative byte offset needs the
        # 24-bit form.
        got = dsc_asm.encode("move.bp X:(R0-1),Y0", 0, literal, self.dec)
        self.assertEqual(len(got), 3)

    def test_two_extension_words_in_pattern_order(self):
        # BFSET #<MASK16>,X:xxxx stores the address word first. Getting this
        # wrong made hello-asm flip bits in RAM instead of enabling clocks.
        got = dsc_asm.encode("bfset #$a,X:$e40c", 0x100, literal, self.dec)
        self.assertEqual(got, [0x8254, 0xE40C, 0x000A])

    def test_move_l_imm16_is_sign_extended(self):
        # A 16-bit immediate is sign-extended into R0, so $e320 needs the
        # 24-bit form.
        got = dsc_asm.encode("move.l #$e320,R0", 0x100, literal, self.dec)
        self.assertEqual(got, [0xE418, 0xE320, 0x0000])

    def test_branch_offset_base(self):
        # "bra *" at P:$100 is offset -1 from the word after the opcode.
        self.assertEqual(dsc_asm.encode("bra $100", 0x100, literal, self.dec), [0xA97F])

    def test_prefer_longer_branch_to_padding(self):
        """With prefer=2 a short Bcc comes out as the 2-word form: a NOP pad
        after a not-taken 1-word Bcc loses the next instruction on the chip."""
        short = dsc_asm.encode("bne $110", 0x100, literal, self.dec)
        self.assertEqual(len(short), 1)
        long = dsc_asm.encode("bne $110", 0x100, literal, self.dec, prefer=2)
        self.assertEqual(len(long), 2)
        insn = self.dec.decode(0x100, long + [0, 0])
        self.assertEqual(insn.text.split()[0].lower(), "bne")
        self.assertIn("110", insn.text)

    def test_brclr_offset_base(self):
        # Measured on the chip: BRCLR's offset counts from the end of the
        # instruction. A polling loop on itself is offset -3 for the 3-word
        # form. Getting this wrong crashed hello-asm's putc.
        got = dsc_asm.encode("brclr #$8000,X:$e0a3,$246", 0x246, literal, self.dec)
        self.assertEqual(got, [0x8A54, 0xE0A3, 0x80FD])
        got = dsc_asm.encode("brclr #0,X:(R0),$60007", 0x60000, literal, self.dec)
        self.assertEqual(got, [0x8A40, 0x0005])

    def test_long_absolute_address_is_halved(self):
        # Long accesses encode absolute addresses halved (manual 3.6.5.3);
        # the agent's first long store landed at twice the address.
        got = dsc_asm.encode("move.l Y,X:$f06", 0x100, literal, self.dec)
        self.assertEqual(got, [0xD77D, 0x0783])
        self.assertEqual(self.dec.decode(0x100, got + [0, 0]).text, "move.l Y,X:$f06")

    def test_reg5_fields_by_position(self):
        # Executed on the chip: 0x8704 copies X0 to Y1, so in
        # MOVE.W DDDDD,HHHHH the source is bits 4:0 (Table A-12) and the
        # destination bits 11:7 (Table A-11).
        self.assertEqual(self.dec.decode(0, [0x8704, 0, 0, 0]).text, "move.w X0,Y1")
        self.assertEqual(dsc_asm.encode("move.w Y1,X0", 0, literal, self.dec), [0x8407])
        self.assertEqual(dsc_asm.encode("move.w X:$f01,Y0", 0, literal, self.dec),
                         [0xF57C, 0x0F01])

    def test_or_w_operand_order(self):
        # On the chip, OR.W X0,Y0 left the result in Y0: aaa = source.
        got = dsc_asm.encode("or.w X0,Y0", 0, literal, self.dec)
        self.assertEqual(got, [0x7AC9])

    def test_label_defined_twice_is_an_error(self):
        # The later definition used to win silently, so branches to the
        # first one landed in other code.
        with tempfile.TemporaryDirectory() as d:
            src = os.path.join(d, "dup.asm")
            with open(src, "w") as f:
                f.write("        .text\nf:\n        bra     x\nx:\n        rts\nx:\n        nop\n        rts\n")
            r = subprocess.run([sys.executable, os.path.join(ROOT, "tools", "dsc-as"), "-o",
                                os.path.join(d, "dup.bin"), src], capture_output=True, text=True)
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("label x already defined at", r.stderr)

    def test_ram_code(self):
        # --ram FILE: FILE's code is linked at P:$60000 + __ramtext_x, after
        # .bss, and stored in flash at __ramtext_load for crt0 to copy.
        with tempfile.TemporaryDirectory() as d:
            main, fast = os.path.join(d, "main.asm"), os.path.join(d, "fast.asm")
            with open(main, "w") as f:
                f.write("        .text\nstart:\n        jsr     fast\n        rts\n"
                        "        .bss\nbuf:\n        .zero 10\n")
            with open(fast, "w") as f:
                f.write("        .text\nfast:\n        nop\n        rts\n")
            out, lst = os.path.join(d, "a.bin"), os.path.join(d, "a.lst")
            subprocess.run([sys.executable, os.path.join(ROOT, "tools", "dsc-as"), "-o", out, "-l", lst,
                            "--ram", fast, main, fast], check=True, capture_output=True)
            listing = open(lst).read()
            image = open(out, "rb").read()
        sym = dict((k, int(v, 16)) for v, k in re.findall(r"^([0-9a-f]{6})  (\S+)$", listing, re.M))
        self.assertEqual(sym["fast"], 0x60000 + sym["__ramtext_x"])
        self.assertEqual(sym["__ramtext_words"], 2)
        self.assertGreaterEqual(sym["__ramtext_x"], sym["__bss_end"])
        self.assertEqual(sym["__end"], sym["__ramtext_x"] + 2)
        load = sym["__ramtext_load"]
        self.assertEqual(struct.unpack("<2H", image[2 * load:2 * load + 4]), (0xE700, 0xE708))

    def test_hello_asm_builds_to_baseline(self):
        ex = os.path.join(ROOT, "examples", "hello-asm")
        out = os.path.join(ex, "build", "test-hello.bin")
        os.makedirs(os.path.dirname(out), exist_ok=True)
        subprocess.run([sys.executable, os.path.join(ROOT, "tools", "dsc-as"), "-o", out,
                        "startup.asm", "main.asm"], cwd=ex, check=True, capture_output=True)
        self.assertEqual(open(out, "rb").read(),
                         open(os.path.join(GOLDEN, "hello-asm.bin"), "rb").read())

class TestEFPU(unittest.TestCase):
    """DSP56800EF EFPU instructions (tools/isa/dsc56800ef.py): every form
    encodes, decodes back to the same text, and no two share an encoding;
    they need --cpu=56800ef."""

    def test_roundtrip_all_forms(self):
        import itertools
        import dsc56800ef as ef
        ev = lambda x: int(x, 0)
        forms = []
        for m, form, _ in ef.REG_OPS:
            for a, b, d in itertools.product(range(8), repeat=3):
                forms.append({"abd": f"{m} F{a},F{b},F{d}", "ad": f"{m} F{a},F{d}",
                              "bd": f"{m} F{b},F{d}", "ab": f"{m} F{a},F{b}"}[form])
        for r in ("A10", "B10", "C10", "D10", "Y"):
            for f in range(8):
                forms += [f"fspld {r},F{f}", f"fspst F{f},{r}"]
            forms += [f"fssld {r},FPCSR", f"fssst FPCSR,{r}"]
        for mn in ("fsmld.l", "fsmld.w"):
            for rg in ef.BASE_REGS:
                for md in ("+", "-", ""):
                    forms += [f"{mn} X:({rg}){md},F{f}" for f in range(8)]
        for mn in ("fsmld.l", "fsmld.w", "fsmst.l", "fsmst.w"):
            for rg in ef.BASE_REGS:
                for off in (0, 2, -2, 32767, -32768):
                    ea = f"X:({rg}{'+' if off >= 0 else '-'}{abs(off)})"
                    forms += [f"{mn} {ea},F{f}" if "ld" in mn else f"{mn} F{f},{ea}" for f in range(8)]
        seen = {}
        for t in set(forms):
            w = ef.encode(t, ev)
            self.assertEqual(ef.decode(w)[0], t, t)
            self.assertNotIn(tuple(w), seen, t)
            seen[tuple(w)] = t

    def test_known_encodings(self):
        # Table 5-8 / Appendix C: fsadd F2,F0,F3 = 0x438F_0 Fd=3 Fb=0 Fa=2 op=000000;
        # fspld Y,F1: hhh = 111 makes the upper word 0x438F too (op 0x22 tells it apart).
        import dsc56800ef as ef
        ev = lambda x: int(x, 0)
        self.assertEqual(ef.encode("fsadd F2,F0,F3", ev), [0x438F, 0x3080])
        self.assertEqual(ef.encode("fspld Y,F1", ev), [0x438F, 0x1022])
        self.assertEqual(ef.decode([0x438F, 0x1022])[0], "fspld Y,F1")
        self.assertEqual(ef.encode("fssld A10,FPCSR", ev), [0x4388, 0x2025])

    def test_needs_cpu(self):
        with tempfile.TemporaryDirectory() as d:
            src = os.path.join(d, "f.asm")
            with open(src, "w") as f:
                f.write("        .text\n        fsadd   F0,F1,F2\n        rts\n")
            dsc_as = os.path.join(ROOT, "tools", "dsc-as")
            r = subprocess.run([sys.executable, dsc_as, "-o", os.path.join(d, "a.bin"), src],
                               capture_output=True, text=True)
            self.assertNotEqual(r.returncode, 0)
            self.assertIn("needs --cpu=56800ef", r.stderr)
            r = subprocess.run([sys.executable, dsc_as, "--cpu=56800ef", "-o", os.path.join(d, "a.bin"), src],
                               capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, r.stderr)
            self.assertEqual(struct.unpack("<3H", open(os.path.join(d, "a.bin"), "rb").read()),
                             (0x438F, 0x2200, 0xE708))     # Fd=2 Fb=1 Fa=0, then rts


if __name__ == "__main__":
    unittest.main()
