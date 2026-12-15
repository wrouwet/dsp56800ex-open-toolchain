"""DSP56800E/EX instruction decoder, driven by isa/opcodes.json.

opcodes.json is extracted from the DSP56800E/EX Reference Manual, Appendix A
(tools/isa/extract_opcodes.py). Each entry has a mnemonic, an operand
template using the manual's notation, and one 16-character bit pattern per
program word. The register tables below come from Appendix A.5 and Chapter 4.
"""
import json
import os
import re

import dsc56800ef

CPUS = ("56800ex", "56800ef")

PREFIX = "11100AAA0A11AAAA"   # extension word that carries address bits 23:16
_RES = None                   # reserved encoding

# --- Register tables (index = field value) ---------------------------------

T_F = ["A", "B"]
T_FF = ["A", "B", "C", "D"]
T_FFF = ["A", "B", "C", "D", "X0", "Y0", "Y", "Y1"]
T_EEE = ["A", "B", "C", "D", "X0", "Y0", _RES, "Y1"]
T_fff = ["A", "B", "C", "D", _RES, _RES, "Y", _RES]
T_ccc = ["A1", "B1", "C1", "D1", "X0", "Y0", _RES, "Y1"]
T_DD = ["X0", "Y0", _RES, "Y1"]
T_GGG = ["A", "B", "C", "A1", "X0", "Y0", "B1", "Y1"]
T_GGGG = T_GGG + ["R0", "R1", "R2", "R3", "R4", "R5", "N", _RES]
T_RR = ["R0", "R1", "R2", "R3"]
T_RRR = ["R0", "R1", "R2", "R3", "R4", "R5", "N", "SP"]
T_NNN = ["R0", "R1", "R2", "R3", "R4", "R5", "N", _RES]
T_CCC = ["cc", "cs", "ne", "eq", "ge", "lt", "gt", "le"]
T_CCCC = T_CCC + [_RES, _RES, _RES, _RES, "hi", "ls", "nn", "nr"]

# Table A-11, DDDDD: (load, store)
T_DDDDD = [
    ("A", "A1"), ("A1", "A"), ("B", "B1"), ("B1", "B"),
    ("C", "C1"), ("C1", "C"), ("D", "D1"), ("D1", "D"),
    ("X0", "X0"), ("A2", "A2"), ("Y0", "Y0"), ("B2", "B2"),
    (_RES, "Y"), ("A0", "A0"), ("Y1", "Y1"), ("B0", "B0"),
    ("R0", "R0"), ("SP", "SP"), ("R1", "R1"), ("N3", "N3"),
    ("R2", "R2"), ("M01", "M01"), ("R3", "R3"), ("HWS", "HWS"),
    ("R4", "R4"), ("OMR", "OMR"), ("R5", "R5"), ("SR", "SR"),
    ("N", "N"), ("LC", "LC"), (_RES, _RES), ("LA", "LA"),
]
# Table A-12, ddddd for bit manipulation
T_ddddd = ["A", "B", "C", "D", "X0", "Y0", _RES, "Y1",
           "R0", "R1", "R2", "R3", "R4", "R5", "N", _RES,
           "A1", "B1", "C1", "D1", "A2", "B2", "A0", "B0",
           "SP", "N3", "M01", "HWS", "OMR", "SR", "LC", "LA"]
T_dd = ["C2", "D2", "C0", "D0"]   # order still to be confirmed
# Table A-13: hhh / hhhh, (word load, word store, long load, long store)
_H = [("A", "A1", "A", "A10"), ("B", "B1", "B", "B10"), ("C", "C1", "C", "C10"),
      ("D", "D1", "D", "D10"), ("X0", "X0", _RES, _RES), ("Y0", "Y0", _RES, _RES),
      (_RES, "Y", _RES, _RES), ("Y1", "Y1", "Y", "Y")]
T_hhh = _H
T_hhhh = _H + [(r, r, r, r) for r in ("R0", "R1", "R2", "R3", "R4", "R5", "N")] \
    + [(_RES,) * 4]
T_dddd_L = ["A2", "B2", "C2", "D2", "X0", "Y0", "LC2", "Y1",
            "SP", "N3", "M01", "HWS", "OMR", "SR", "LC", "LA"]
# Table A-9: JJJ / JJ source register for ALU ops with parallel moves
T_JJJ = ["~F", "F", "C", "F", "X0", "Y0", "C", "Y1"]
T_JJ = ["X0", "Y0", "~F", "Y1"]
# Table A-8: QQ, QQQ (first, second source)
T_QQ = [("Y0", "X0"), ("Y1", "X0"), ("C1", "Y0"), ("Y1", "Y0")]
T_QQQ_SHIFT = [("C1", "Y1"), ("B1", "Y1"), ("Y0", "Y0"), ("A1", "Y0"),
               ("Y0", "X0"), ("Y1", "X0"), ("C1", "Y0"), ("Y1", "Y0")]
T_QQQ_SU = [("Y1", "C1"), ("Y1", "B1"), ("Y0", "Y0"), ("Y0", "A1"),
            ("X0", "Y0"), ("X0", "Y1"), ("Y0", "C1"), ("Y0", "Y1")]
T_QQQ = [("C1", "Y1"), ("Y1", "B1"), ("Y0", "Y0"), ("Y0", "A1"),
         ("X0", "Y0"), ("X0", "Y1"), ("C1", "Y0"), ("Y0", "Y1")]
QQQ_SHIFT_OPS = {"ASRR.W", "ASLL.W", "LSRR.W", "ASRAC", "LSRAC"}
QQQ_SU_OPS = {"MPYSU", "MACSU"}
# Table A-15: dual parallel read
T_vvvv = {
    0b0000: ("X:(R0),Y0", "X:(R3)+,X0"), 0b0100: ("X:(R0),Y0", "X:(R3)-,X0"),
    0b1000: ("X:(R0),Y1", "X:(R3)+,X0"), 0b1100: ("X:(R0),Y1", "X:(R3)-,X0"),
    0b0001: ("X:(R1),Y0", "X:(R3)+,X0"), 0b0101: ("X:(R1),Y0", "X:(R3)-,X0"),
    0b1001: ("X:(R1),Y1", "X:(R3)+,X0"), 0b1101: ("X:(R1),Y1", "X:(R3)-,X0"),
    0b1010: ("X:(R0),Y1", "X:(R3)+,C"), 0b1110: ("X:(R0),Y1", "X:(R3)+N3,C"),
    0b0011: ("X:(R4),Y0", "X:(R3)+,X0"), 0b0111: ("X:(R4),Y0", "X:(R3)+N3,X0"),
    0b1011: ("X:(R4),Y1", "X:(R3)+,C"), 0b1111: ("X:(R4),Y1", "X:(R3)+N3,C"),
}
# Table A-8: JJJJJ (first, second source) for IMPY.L / IMAC.L style ops
T_JJJJJ = [("A1", "A1"), ("A1", "X0"), ("A1", "Y1"), ("A1", "Y0"),
           ("B1", "A1"), ("B1", "X0"), ("B1", "Y1"), ("B1", "Y0"),
           ("C1", "A1"), ("C1", "X0"), ("C1", "Y1"), ("C1", "Y0"),
           ("D1", "A1"), ("D1", "X0"), ("D1", "Y1"), ("D1", "Y0"),
           _RES, ("B1", "B1"), ("B1", "C1"), ("B1", "D1"),
           _RES, ("X0", "X0"), ("X0", "Y1"), ("X0", "Y0"),
           _RES, ("C1", "D1"), ("C1", "C1"), ("D1", "D1"),
           _RES, ("Y1", "Y0"), ("Y1", "Y1"), ("Y0", "Y0")]
# Table A-8: qqq pairs for the integer multiplies on accumulator halves
T_qqq_IMPY = [("A1", "A0"), ("A1", "B0"), ("A1", "C0"), ("A1", "D0"),
              ("B1", "C0"), ("B1", "D0"), ("C1", "C0"), ("C1", "D0")]     # IMPYUU, IMPYSU
T_qqq_IMAC = [("A0", "A1"), ("A0", "B1"), ("A0", "C1"), ("A0", "D1"),
              ("B0", "C1"), ("B0", "D1"), ("C0", "C1"), ("C0", "D1")]     # IMACUS, IMACUU
T_qqq_IMPYUU_FF = [("A0", "A0"), ("A0", "B0"), ("A0", "C0"), ("A0", "D0"),
                   ("B0", "C0"), ("B0", "D0"), ("C0", "C0"), ("C0", "D0")]  # IMPYUU ..,FF
# 56800EX 32-bit multiplies (Appendix A.3.1)
T_SSS32 = [("A", "A"), ("A", "B"), ("A", "C"), ("A", "Y"),
           ("B", "C"), ("B", "Y"), ("C", "C"), ("C", "Y")]
T_DD32 = ["A", "B", "C", "Y"]
T_SS32 = [("B", "Y"), ("C", "Y"), ("-C", "Y"), _RES]
T_GG32 = ["A", "B", "C", "Y"]
T_MM = ["({r})+", "({r}+N)", "({r})-", "({r})"]
T_iii_SP = [-8, -7, -6, -5, -4, -3, -2, -1]


class Reserved(Exception):
    """The candidate decodes to a reserved encoding; try another entry."""


def _sext(v, bits):
    return v - (1 << bits) if v & (1 << (bits - 1)) else v


def _pick(table, v):
    r = table[v]
    if r is _RES:
        raise Reserved
    return r


class Entry:
    def __init__(self, raw):
        self.mnemonic = raw["mnemonic"]
        self.template = re.sub(r">([A-Za-z])", r">,\1", raw["operands"].replace("–", "-"))
        self.words = raw["words"]
        self.tags = raw.get("tags") or [""] * len(self.words)
        self.has_prefix = self.words[0] == PREFIX
        self.kinds = []          # 'prefix', 'ext', or 'base' per word
        self.masks = []
        for i, w in enumerate(self.words):
            if i == 0 and self.has_prefix:
                kind = "prefix"
            elif len(set(w)) == 1 and w[0].isalpha():
                kind = "ext"
            else:
                kind = "base"
            self.kinds.append(kind)
            mask = int("".join("1" if c in "01" else "0" for c in w), 2)
            val = int("".join(c if c in "01" else "0" for c in w), 2)
            self.masks.append((mask, val))
        self.fixed_bits = sum(bin(m).count("1") for m, _ in self.masks)

    def __len__(self):
        return len(self.words)

    def matches(self, words):
        if len(words) < len(self.words):
            return False
        return all((w & m) == v for w, (m, v) in zip(words, self.masks))

    def fields(self, words):
        """Collect field bits by letter from the base words, MSB first.

        Returns (value, width, runs): runs[letter] lists (value, width) of
        each contiguous run, for templates that use one letter for two
        operands (SXT.L FF,FFF).
        """
        f, width, runs = {}, {}, {}
        for w, pat, kind in zip(words, self.words, self.kinds):
            if kind != "base":
                continue
            prev = None
            for bit, c in enumerate(pat):
                if c in "01":
                    prev = None
                    continue
                b = (w >> (15 - bit)) & 1
                f[c] = (f.get(c, 0) << 1) | b
                width[c] = width.get(c, 0) + 1
                r = runs.setdefault(c, [])
                if prev == c:
                    v, n = r[-1]
                    r[-1] = ((v << 1) | b, n + 1)
                else:
                    r.append((b, 1))
                prev = c
        # Split fields read in bit-position order (MSB first), as
        # This holds for hhh, MM, vvvv and iii. The exception is the
        # condition field of Bcc <OFFSET18> ("0CCC0110 1CAA"): its lone bit
        # is the MSB (E568 is BLT).
        for c, rs in runs.items():
            if len(rs) > 1 and c == "C":
                longest = max(range(len(rs)), key=lambda k: rs[k][1])
                order = [r for k, r in enumerate(rs) if k != longest] + [rs[longest]]
                v = 0
                for rv, rw in order:
                    v = (v << rw) | rv
                f[c] = v
        return f, width, runs

    def reg5_field(self, pos):
        """(letter, lsb) of the 5-bit register field for operand pos.

        The manual's letter case for these fields is inconsistent; what
        decides the meaning is the position, as executing instructions on
        the chip shows: a field at bits 11:7 uses Table A-11 (with load and
        store columns), one at bits 4:0 uses Table A-12. With two fields
        (MOVE.W DDDDD,HHHHH) the source is at bits 4:0 and the destination
        at bits 11:7.
        """
        fields = []
        for w, kind in zip(self.words, self.kinds):
            if kind != "base":
                continue
            for m in re.finditer(r"([Dd])\1{4}", w):
                fields.append((m.group(1), 15 - (m.end() - 1)))
        if len(fields) == 2:
            fields.sort(key=lambda lf: lf[1])
            return fields[0] if pos == 0 else fields[1]
        return fields[0]

    def prefix_bits(self, words):
        if not self.has_prefix:
            return 0
        w = words[0]
        return (((w >> 8) & 7) << 5) | (((w >> 6) & 1) << 4) | (w & 0xF)

    def ext_words(self, words):
        """Extension words in template order (.s before .d, .lwr before .upr)."""
        ext = [(t, w) for w, k, t in zip(words, self.kinds, self.tags) if k == "ext"]
        order = {"s": 0, "d": 1, "lwr": 0, "upr": 1}
        if any(t for t, _ in ext):
            ext.sort(key=lambda tw: order.get(tw[0], 0))
        return [w for _, w in ext]

    def ext_letters(self):
        """Letter of each extension word, in the same order as ext_words()."""
        ext = [(t, p[0]) for p, k, t in zip(self.words, self.kinds, self.tags) if k == "ext"]
        order = {"s": 0, "d": 1, "lwr": 0, "upr": 1}
        if any(t for t, _ in ext):
            ext.sort(key=lambda tc: order.get(tc[0], 0))
        return [c for _, c in ext]


class ExtWords:
    """Hands out an entry's extension words to operand tokens.

    When an entry has both immediate ("iiii...") and address ("AAAA...")
    extension words, each kind is taken from its own words, in pattern
    order: e.g. BFSET #<MASK16>,X:xxxx stores the address word first even
    though the template names the mask first. Otherwise the words are used
    in template order.
    """

    def __init__(self, e, words):
        ext = e.ext_words(words)
        letters = e.ext_letters()
        if "i" in letters and "A" in letters:
            self.i = iter([w for w, c in zip(ext, letters) if c == "i"])
            self.a = iter([w for w, c in zip(ext, letters) if c != "i"])
        else:
            self.i = self.a = iter(ext)

    def imm(self):
        return next(self.i)

    def addr(self):
        return next(self.a)


class Insn:
    def __init__(self, addr, entry, words, text):
        self.addr, self.entry, self.words, self.text = addr, entry, words, text

    def __len__(self):
        return len(self.words)


class Decoder:
    def __init__(self, table=None, cpu="56800ex"):
        if cpu not in CPUS:
            raise ValueError(f"cpu must be one of {', '.join(CPUS)}")
        self.cpu = cpu                  # 56800ef: the EFPU instructions too
        if table is None:
            table = os.path.join(os.path.dirname(__file__), "..", "..", "isa", "opcodes.json")
        with open(table) as f:
            self.entries = [Entry(r) for r in json.load(f)]
        self.entries.sort(key=lambda e: (-e.fixed_bits, not e.template.startswith("X:")))
        # The manual lists a few patterns twice with operands swapped (e.g.
        # ADD.W EEE,X:(SP-xx) and ADD.W X:(SP-xx),EEE). Read them as
        # the memory-source form; drop the other.
        seen, unique = set(), []
        for e in self.entries:
            key = (e.mnemonic, tuple(e.masks), tuple(e.kinds))
            if key not in seen:
                seen.add(key)
                unique.append(e)
        self.entries = unique
        self.errors = {}    # (mnemonic, template) -> (count, last error)
        # The entries that can match a first word with a given top nibble,
        # in the same order (the first match wins, as with the full list).
        self.by_nibble = []
        for nib in range(16):
            w = nib << 12
            self.by_nibble.append([e for e in self.entries
                                   if (w & e.masks[0][0] & 0xF000) == (e.masks[0][1] & 0xF000)])

    def decode(self, addr, words):
        """Decode the instruction at addr; words is a list starting there."""
        if self.cpu == "56800ef":
            hit = dsc56800ef.decode(words)
            if hit:
                return Insn(addr, hit[1], words[:2], hit[0])
        for e in self.by_nibble[words[0] >> 12 & 0xF]:
            if not e.matches(words):
                continue
            try:
                text = render(e, addr, words[:len(e)])
            except Reserved:
                continue
            except (KeyError, StopIteration, IndexError) as err:
                key = (e.mnemonic, e.template, "/".join(e.words))
                n, _ = self.errors.get(key, (0, None))
                self.errors[key] = (n + 1, repr(err))
                continue
            return Insn(addr, e, words[:len(e)], text)
        return None


# --- Operand rendering -------------------------------------------------------

_TOKEN = re.compile(r"#<[^>]*>|X:<<pp|[XP]:<ea_(?:m|MM)>|X:\([^)]*\)[+-]?N?|X:x+|X:aa|"
                    r"<OFFSET\d+>|<ABS\d+>|#x+|[A-Za-z~][A-Za-z0-9~]*(?:\.[LlHh])?")


def _split_ops(s):
    """Split operands on commas outside <...> (as in #<-64,63>)."""
    out, depth, cur = [], 0, ""
    s_ = s.replace("<<", "\0\0")          # X:<<pp is not a bracket
    for c, orig in zip(s_, s):
        depth += c == "<"
        depth -= c == ">"
        c = orig
        if c == "," and depth == 0:
            out.append(cur)
            cur = ""
        else:
            cur += c
    return out + [cur] if s else []


def _hex(v):
    return f"${v:x}" if v > 9 else str(v)


def sign_extends_imm16(mnemonic):
    return mnemonic.endswith(".L")


def render(e, addr, words):
    f, width, runs = e.fields(words)
    ext = ExtWords(e, words)
    # Bcc/BRA/BSR offsets count from the word after the opcode word
    # (confirmed on the chip for BRA). BRSET/BRCLR differ, see "AA".
    pcrel = addr + (2 if e.has_prefix else 1)
    # Long accesses: absolute addresses and immediate offsets are encoded
    # halved and doubled by the AGU (manual 3.6.5.3, 6.5 and Table 6-2).
    scale = 2 if e.mnemonic.endswith(".L") else 1
    hi = e.prefix_bits(words)
    mn = e.mnemonic
    tpl = e.template
    # Split the core operation from a parallel move ("FFF X:(R0)+,Y0").
    parts = tpl.split(" ", 1)
    if parts[0].startswith("X:<ea_m>,reg1"):       # MOVE.W dual read, no core op
        parts = ["", tpl]
    ops = _split_ops(parts[0])
    pmove = _split_ops(parts[1]) if len(parts) > 1 else []
    regs_to_mem = len(ops) == 2 and not ops[0].startswith(("X:", "P:")) and \
        ops[1].startswith(("X:", "P:"))
    reg_move = mn.startswith("MOVE") and len(ops) == 2 and \
        not any(o.startswith(("X:", "P:", "#")) for o in ops)
    template_rn_pairs = len(re.findall(r"\bRn\b", tpl)) >= 2

    def reg_field(letter, table):
        if letter not in f:
            raise KeyError(letter)
        return _pick(table, f[letter])

    count = {}

    def nth(t):
        """0 for the first occurrence of token t in the template, 1 for the next."""
        k = count.get(t, 0)
        count[t] = k + 1
        return k

    def rn(first=False):
        # "Rn,Rn": the source is the n field, the destination the R field
        # (8124 is TFRA R1,R0).
        if first and "n" in f and width.get("n") == 3:
            return _pick(T_RRR, f["n"])
        # Rn uses R letters: 2 bits -> R0-R3, 3 bits -> R0-R5,N,SP.
        if "R" in f:
            return _pick(T_RR if width["R"] == 2 else T_RRR, f["R"])
        if "N" in f:
            return _pick(T_NNN, f["N"])
        if "S" in f:
            return _pick(T_RRR, f["S"])
        raise KeyError("R")

    def run_of(letter, n):
        """Value of the letter's run that is n bits wide."""
        if width.get(letter) == n:
            return f[letter]
        for v, w in runs.get(letter, []):
            if w == n:
                return v
        raise KeyError(letter)

    def tok(t, pos, side):
        store = side == "src"
        if t == "F":
            return reg_field("F", T_F)
        if t == "~F":
            return T_F[f["F"] ^ 1]
        if t in ("F1",):
            return ["A1", "B1"][f["F"]]
        if t == "FF":
            # SAT FF,FFF: the source is bb, F is the 3-bit destination.
            if "b" in f and width["b"] == 2:
                return reg_field("b", T_FF)
            return _pick(T_FF, run_of("F", 2)) if "F" in f else reg_field("b", T_FF)
        if t == "FFF" and len(ops) == 1 and "b" in f and width["b"] == 3 and \
                f["b"] != f.get("F"):
            raise Reserved      # NEG FFF: bbb must repeat the register
        if t == "FFF":
            # "FFF,FFF": source in bbb (bits 5:3), destination in FFF.
            if "F" in f and "b" in f and width["b"] == 3 and tpl.count("FFF") >= 2 and \
                    nth("FFF") == 0:
                return reg_field("b", T_FFF)
            if "F" in f:
                return _pick(T_FFF, run_of("F", 3))
            return reg_field("b", T_FFF)
        if t == "FFF1":
            if "J" in f and width["J"] == 5:
                # Table A-8 order. For products the order is cosmetic:
                # Assemblers accept both orders (6F77 is MACR -Y0,Y1,Y or
                # MACR -Y1,Y0,Y).
                pair = _pick(T_JJJJJ, f["J"])
                return pair[pos]
            return reg_field("c", T_ccc) if "c" in f else reg_field("F", T_ccc)
        if t == "fff":
            return reg_field("f", T_fff)
        if t == "EEE":
            # "EEE,EEE" uses aaa (bits 5:3) for the source and EEE (bits
            # 8:6) for the destination, like TFR's bbb/fff. To be confirmed
            # by calibration.
            if "E" in f and "a" in f and width["a"] == 3:
                return reg_field("a" if pos == 0 else "E", T_EEE)
            return reg_field("E", T_EEE) if "E" in f else reg_field("a", T_EEE)
        if t == "GGG":
            return reg_field("G", T_GGG)
        if t == "GGGG":
            return reg_field("G", T_GGGG)
        if t == "DD":
            if "J" in f:
                tab = T_JJJ if width["J"] == 3 else T_JJ
                s = tab[f["J"]]
                return {"F": T_F[f.get("F", 0)], "~F": T_F[f.get("F", 0) ^ 1]}.get(s, s)
            return reg_field("D", T_DD)
        if t in ("DDDDD", "HHHHH", "SSSS"):
            letter, lsb = e.reg5_field(pos)
            if lsb == 7:
                r = _pick(T_DDDDD, f[letter])[1 if store else 0]
            else:
                r = _pick(T_ddddd, f[letter])
            if r is _RES:
                raise Reserved
            # HHHHH (signed word loads) and SSSS (unsigned) share encodings
            # in MOVE.W/MOVEU.W; each alias owns its own registers.
            unsigned = r in ("R0", "R1", "R2", "R3", "R4", "R5", "N", "SP", "M01", "N3",
                             "LA", "LC", "HWS", "OMR", "SR")
            if t == "HHHHH" and unsigned or t == "SSSS" and not unsigned:
                raise Reserved
            return r
        if t == "dd":
            return reg_field("d", T_dd)
        if t in ("HHH", "HHH.L", "HHHH", "HHHH.L"):
            tab = T_hhh if t.startswith("HHH.") or t == "HHH" else T_hhhh
            col = (2 if t.endswith(".L") else 0) + (1 if store else 0)
            r = _pick(tab, f["h"])[col]
            if r is _RES:
                raise Reserved
            return r
        if t == "dddd.L":
            return reg_field("d", T_dddd_L)
        if t == "SSS":
            return reg_field("S", T_NNN)
        if t == "RRR":
            for letter in "RNS":
                if letter in f:
                    return _pick(T_RRR, f[letter])
            raise KeyError("R")
        if t == "Rn":
            return rn(first=nth("Rn") == 0 and template_rn_pairs)
        if t in ("Q1", "Q2", "Q3", "Q4", "-Q1"):
            tab = T_QQ if width.get("Q") == 2 else (
                T_QQQ_SHIFT if mn in QQQ_SHIFT_OPS else T_QQQ_SU if mn in QQQ_SU_OPS else T_QQQ)
            pair = tab[f["Q"]]
            # Table A-8 order. Product operand order is cosmetic (see
            # JJJJJ), except for the signed x unsigned MPYSU/MACSU: there
            # the manual's template says Q2,Q1 but the pair goes in table
            # order (753E is MACSU Y0,A1,C).
            first = t in ("Q1", "Q3", "-Q1")
            if mn in QQQ_SU_OPS:
                first = pos == 0
            if "-C1" in tpl:
                # MAC -C1,Q2: only rows with C1 as first source are this
                # instruction; the others decode as MPYR.
                if pair[0] != "C1":
                    raise Reserved
                return pair[1]
            r = pair[0 if first else 1]
            return "-" + r if t.startswith("-") else r
        if t in ("q1.h", "q1.l", "q2.h", "q2.l"):
            if mn.startswith("IMAC"):
                tab = T_qqq_IMAC
            elif mn == "IMPYUU" and tpl.endswith(",FF"):
                tab = T_qqq_IMPYUU_FF
            else:
                tab = T_qqq_IMPY
            return _pick(tab, f["q"])[0 if t.startswith("q1") else 1]
        if t in ("XA1", "XA2"):
            return T_SSS32[f["s"]][0 if t == "XA1" else 1]
        if t == "XD":
            return T_DD32[f["e"]]
        if t in ("XK1", "XK2"):
            pair = _pick(T_SS32, f["k"])
            return pair[0 if t == "XK1" else 1]
        if t == "XG":
            return T_GG32[f["g"]]
        if t == "#xxx":
            return "#" + _hex(ext.imm())
        if t == "#xxxx" and "V" in f:
            v = ext.imm() | f["V"] << 16       # ADDA: signed 17-bit
            return "#-" + _hex(0x20000 - v) if f["V"] else "#" + _hex(v)
        if t in ("#xxxx", "#<MASK16>"):
            v = ext.imm()
            # Long-word ops sign-extend a 16-bit immediate (to 24 bits for
            # AGU registers, 36 for accumulators); see MOVE.L in Appendix A.
            if t == "#xxxx" and mn.endswith(".L") and v & 0x8000:
                return "#-" + _hex(0x10000 - v)
            return "#" + _hex(v)
        if t == "#xxxxxx":
            if "lwr" in e.tags:
                lo, hi8 = ext.imm(), ext.imm()
                return "#" + _hex(((hi8 & 0xFF) << 16) | lo)
            return "#" + _hex((hi << 16) | ext.imm())
        if t == "#xxxxxxxx":
            lo, hi16 = ext.imm(), ext.imm()
            return "#" + _hex((hi16 << 16) | lo)
        if t.startswith("#<"):
            rng = t[2:-1]
            if rng == "MASK8":
                m = f["i"]
                return "#" + _hex(m << 8 if f.get("U") else m)
            letter = next((c for c in "Bia" if c in f), "B")
            v, n = f[letter], width[letter]
            lo = int(rng.split(",")[0].split("-")[0] or -int(rng.split(",")[0][1:]))
            if rng.startswith("-"):
                v = _sext(v, n)
            elif rng == "1-64":
                v = 64 - v      # SUBA #<1-64>,SP stores 64 - n
            return "#" + str(v)
        if t == "X:xxxx":
            return "X:" + _hex(ext.addr() * scale)
        if t == "X:xxxxxx":
            return "X:" + _hex(((hi << 16) | ext.addr()) * scale)
        if t == "X:aa":
            return "X:" + _hex(f["p"])
        if t == "X:<<pp":
            return "X:<<" + _hex(0xFFC0 + f["p"])
        if t in ("X:<ea_m>", "P:<ea_m>"):
            r = T_RR[f["R"]]
            return t[0] + ":(" + r + ")+" + ("N" if f["m"] else "")
        if t == "X:<ea_MM>":
            return "X:" + T_MM[f["M"]].format(r=rn())
        if t.startswith("X:("):
            inner = t[3:]
            if inner.startswith("SP-xx)"):
                return f"X:(SP-{(64 - f['a']) * scale})"
            if inner.startswith("SP-x)"):
                return f"X:(SP{T_iii_SP[f['i']]})"
            if inner.startswith(("Rn+xxxxxx)", "RRR+xxxxxx)")):
                return f"X:({rn()}+{_hex(((hi << 16) | ext.addr()) * scale)})"
            if inner.startswith(("Rn+xxxx)", "RRR+xxxx)")):
                # .BP zero-extends the offset (byte pointers, table 6-4)
                off = (ext.addr() if mn.endswith(".BP") else _sext(ext.addr(), 16)) * scale
                return f"X:({rn()}{'+' if off >= 0 else '-'}{abs(off)})"
            if inner.startswith(("Rn+x)", "RRR+x)")):
                return f"X:({rn()}+{f['i']})"
            if inner.startswith(("Rn)", "RRR)")):
                return "X:(" + rn() + inner[inner.index(")"):]
            return t        # literal forms such as X:(SP)+, X:(R1)+
        if t == "<OFFSET7>":
            off = _sext((f["A"] << 6) | f["a"], 7)
            return _hex((pcrel + off) & 0xFFFFFF)
        if t == "AA":
            # BRSET/BRCLR count from the end of the instruction (measured on
            # the chip by single-stepping 2- and 3-word forms).
            off = _sext((f["A"] << 6) | f["a"], 7)
            return _hex((addr + len(e) + off) & 0xFFFFFF)
        if t == "<OFFSET18>":
            off = _sext((f["A"] << 16) | ext.addr(), 18)
            return _hex((pcrel + off) & 0xFFFFFF)
        if t == "<OFFSET22>":
            off = _sext((hi << 16) | ext.addr(), 22) if e.has_prefix else _sext(ext.addr(), 16)
            return _hex((pcrel + off) & 0xFFFFFF)
        if t == "<ABS16>":
            v = ext.addr()
            # DO/DOSLC encode the last address of the loop; the operand is
            # the address after it ("do R2,$213e" stores $213d).
            return _hex(v + 1 if mn.startswith("DO") else v)
        if t == "<ABS19>":
            return _hex((f["A"] << 16) | ext.addr())
        if t == "<ABS21>":
            v = ((hi << 16) | ext.addr()) & 0x1FFFFF
            return _hex(v + 1 if mn.startswith("DO") else v)
        if t in ("cc",):
            return t
        return t       # literal register names and keywords

    def subst(op_list, kind):
        out = []
        for i, op in enumerate(op_list):
            side = "src" if (kind == "core" and (regs_to_mem or reg_move) and i == 0) else "dst"
            if kind == "pmove" and len(op_list) == 2 and not op_list[0].startswith("X:") \
                    and i == 0:
                side = "src"
            out.append(_TOKEN.sub(lambda m: tok(m.group(0), i, side), op))
        return ",".join(out)

    if "C" in f and width["C"] in (3, 4) and "cc" in mn:
        mn = mn.replace("cc", _pick(T_CCCC if width["C"] == 4 else T_CCC, f["C"]))
    text = mn.lower()
    core = subst(ops, "core")
    if core:
        text += " " + core
    if pmove:
        if "reg1" in tpl:
            p, s = T_vvvv.get(f["v"], (None, None))
            if p is None:
                raise Reserved
            # The primary read's mode comes from m: (Rj)+ or (Rj)+N.
            reg, dst = p[3:].split("),")
            p = f"X:({reg})+{'N' if f.get('m') else ''},{dst}"
            text += f"  {p} {s}"
        else:
            text += "  " + subst(pmove, "pmove")
    return text
