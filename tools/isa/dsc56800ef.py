"""DSP56800EF Embedded Floating-Point Unit (EFPU): encode and decode.

Every EFPU instruction is two program words (opcode[31:16], opcode[15:0]),
in the coprocessor opcode space (DSP56800EF Reference Manual, section 5.11.2
and Appendix C). The upper word marks the instruction and names any integer
register; the lower word holds up to three F registers and an operation code:

    lower = Fd[14:12] Fb[11:9] Fa[8:6] op[5:0]      (bit 15 = 0)

Register operations (upper word 0x438F; compares and tests 0x43AF):

    fsadd Fa,Fb,Fd   Fd = Fa + Fb          fscmpgt Fa,Fb   FPCC from Fa > Fb
    fsabs Fa,Fd      Fd = |Fa|             fscfsi Fb,Fd    Fd = float(int32 Fb) ...

Moves between an F register (or FPCSR) and a 32-bit integer register
(A10, B10, C10, D10, Y: field hhh = 0, 1, 2, 3, 7 in upper[2:0]):

    fspld A10,F2    upper 0x4388+h    fspst F2,A10   upper 0x4398+h
    fssld A10,FPCSR                   fssst FPCSR,A10

Memory (32-bit .l or 16-bit .w into Fd[15:0], upper half cleared):

    fsmld.l X:(Rn)+,Fd   X:(Rn)-   X:(Rn)       (register indirect)
    fsmld.l X:(Rn+xxxx),Fd   fsmst.l Fa,X:(Rn+xxxx)  (.w too; xxxx = signed
                                                     16-bit word offset)

CORDIC engine (tools/isa/cordic.py), the same upper words as fspld and
fspst with their own operation codes:

    crdpld A10,CZ   upper 0x4388+h, lower Cd[14:12] 0x023
    crdpst CX,A10   upper 0x4398+h, lower Cs[8:6]  0x02B
                    (CX, CY, CZ, CDC = 0 .. 3)

Rn is R0-R5, N or SP. The manual labels the 16-bit offset field
"signed_offset[16:1]" in Appendix C and "[15:1]" in table 5-8, while the
text defines the address as the base register plus the 16-bit signed offset
in opcode[15:0]; this module follows the text (a word offset, as in the
integer core's X:(Rn+xxxx)). That reading is not confirmed on hardware.
"""
import re

UPPER_OP = 0x438F       # register operations
UPPER_CMP = 0x43AF      # compares and tests (no destination)

# (mnemonic, operand form, op[5:0])
#   abd: Fa,Fb,Fd    ad: Fa,Fd    bd: Fb,Fd    ab: Fa,Fb (compare / test)
REG_OPS = [
    ("fsadd", "abd", 0x00), ("fssub", "abd", 0x01), ("fsmadd", "abd", 0x02),
    ("fsmsub", "abd", 0x03), ("fsabs", "ad", 0x04), ("fsnabs", "ad", 0x05),
    ("fsneg", "ad", 0x06), ("fssqrt", "ad", 0x07), ("fsmul", "abd", 0x08),
    ("fsdiv", "abd", 0x09), ("fsnmadd", "abd", 0x0A), ("fsnmsub", "abd", 0x0B),
    ("fscmpgt", "ab", 0x0C), ("fscmplt", "ab", 0x0D), ("fscmpeq", "ab", 0x0E),
    ("fscfui", "bd", 0x10), ("fscfsi", "bd", 0x11), ("fscfsf", "bd", 0x13),
    ("fsctui", "bd", 0x14), ("fsctsi", "bd", 0x15), ("fsctsf", "bd", 0x17),
    ("fsctuiz", "bd", 0x18), ("fsctsiz", "bd", 0x1A),
    ("fststgt", "ab", 0x1C), ("fststlt", "ab", 0x1D), ("fststeq", "ab", 0x1E),
    ("fsfld", "ad", 0x20), ("fsmax", "abd", 0x30), ("fsmin", "abd", 0x31),
    ("fscfh", "bd", 0x39), ("fscth", "bd", 0x3D),
]
_BY_NAME = {m: (form, op) for m, form, op in REG_OPS}
_BY_OP = {op: (m, form) for m, form, op in REG_OPS}

INT_REGS = {0: "A10", 1: "B10", 2: "C10", 3: "D10", 7: "Y"}
_INT_NUM = {"A10": 0, "A": 0, "B10": 1, "B": 1, "C10": 2, "C": 2, "D10": 3, "D": 3, "Y": 7}
BASE_REGS = ["R0", "R1", "R2", "R3", "R4", "R5", "N", "SP"]
MODES = {0: "(Rn)+", 2: "(Rn)-", 3: "(Rn)"}     # m[1:0]; 01 is not supported

MNEMONICS = set(_BY_NAME) | {"fspld", "fspst", "fssld", "fssst",
                             "fsmld.l", "fsmld.w", "fsmst.l", "fsmst.w",
                             "crdpld", "crdpst"}
CRD_REGS = ["CX", "CY", "CZ", "CDC"]


class EFError(Exception):
    pass


class Entry:
    """What callers of the integer decoder read from an Insn's entry."""
    def __init__(self, mnemonic, template):
        self.mnemonic, self.template = mnemonic.upper(), template


def is_efpu(mnemonic):
    return mnemonic.lower() in MNEMONICS


def _freg(s):
    m = re.fullmatch(r"F([0-7])", s.strip(), re.I)
    if not m:
        raise EFError(f"expected F0-F7, got {s!r}")
    return int(m.group(1))


def _ireg(s):
    r = s.strip().upper()
    if r in ("A", "B", "C", "D"):               # the whole accumulator: its 32 bits
        r += "10"
    if r not in _INT_NUM:
        raise EFError(f"expected A10, B10, C10, D10 (or A..D) or Y, got {s!r}")
    return _INT_NUM[r]


def _creg(s):
    r = s.strip().upper()
    if r not in CRD_REGS:
        raise EFError(f"expected CX, CY, CZ or CDC, got {s!r}")
    return CRD_REGS.index(r)


def _base(s):
    r = s.strip().upper()
    if r not in BASE_REGS:
        raise EFError(f"expected R0-R5, N or SP, got {s!r}")
    return BASE_REGS.index(r)


def encode(text, evaluate):
    """Encode one EFPU instruction; evaluate(expr) -> int for offsets."""
    parts = text.strip().split(None, 1)
    mn, rest = parts[0].lower(), parts[1] if len(parts) > 1 else ""
    ops = [o.strip() for o in rest.split(",")] if rest.strip() else []
    if mn in _BY_NAME:
        form, op = _BY_NAME[mn]
        need = {"abd": 3, "ad": 2, "bd": 2, "ab": 2}[form]
        if len(ops) != need:
            raise EFError(f"{mn}: {need} operands")
        a = b = d = 0
        if form == "abd":
            a, b, d = map(_freg, ops)
        elif form == "ad":
            a, d = map(_freg, ops)
        elif form == "bd":
            b, d = map(_freg, ops)
        else:
            a, b = map(_freg, ops)
        upper = UPPER_CMP if form == "ab" else UPPER_OP
        return [upper, d << 12 | b << 9 | a << 6 | op]
    if mn in ("crdpld", "crdpst"):
        if len(ops) != 2:
            raise EFError(f"{mn}: 2 operands")
        if mn == "crdpld":
            return [0x4388 + _ireg(ops[0]), _creg(ops[1]) << 12 | 0x023]
        return [0x4398 + _ireg(ops[1]), _creg(ops[0]) << 6 | 0x02B]
    if mn in ("fspld", "fssld"):
        if len(ops) != 2:
            raise EFError(f"{mn}: 2 operands")
        h = _ireg(ops[0])
        if mn == "fssld":
            if ops[1].upper() != "FPCSR":
                raise EFError("fssld: destination is FPCSR")
            return [0x4388 + h, 0x2025]
        return [0x4388 + h, _freg(ops[1]) << 12 | 0x22]
    if mn in ("fspst", "fssst"):
        if len(ops) != 2:
            raise EFError(f"{mn}: 2 operands")
        h = _ireg(ops[1])
        if mn == "fssst":
            if ops[0].upper() != "FPCSR":
                raise EFError("fssst: source is FPCSR")
            return [0x4398 + h, 0x00AD]
        return [0x4398 + h, _freg(ops[0]) << 6 | 0x2A]
    if mn in ("fsmld.l", "fsmld.w"):
        if len(ops) != 2:
            raise EFError(f"{mn}: 2 operands")
        d = _freg(ops[1])
        mem, lng = ops[0].replace(" ", ""), mn.endswith(".l")
        m = re.fullmatch(r"X:\(([A-Za-z0-9]+)\)([+-]?)", mem, re.I)
        if m:
            r = _base(m.group(1))
            mode = {"+": 0, "-": 2, "": 3}[m.group(2)]
            upper = 0x4280 | (mode >> 1) << 5 | (r >> 2) << 4 | lng << 3 | (mode & 1) << 2 | (r & 3)
            return [upper, d << 12 | 0x22] if lng else [upper, d << 13 | 0x44]
        r, off = _offset(mem, evaluate)
        return [(0x4800 if lng else 0x4900) | d << 3 | r, off & 0xFFFF]
    if mn in ("fsmst.l", "fsmst.w"):
        if len(ops) != 2:
            raise EFError(f"{mn}: 2 operands")
        a = _freg(ops[0])
        mem = ops[1].replace(" ", "")
        if re.fullmatch(r"X:\(\w+\)", mem, re.I):     # stores have no (Rn) form: (Rn+0)
            mem = mem[:-1] + "+0)"
        r, off = _offset(mem, evaluate)
        return [(0x4880 if mn.endswith(".l") else 0x4980) | a << 3 | r, off & 0xFFFF]
    raise EFError(f"not an EFPU instruction: {mn}")


def _offset(mem, evaluate):
    m = re.fullmatch(r"X:\(([A-Za-z0-9]+)([+-].+)\)", mem, re.I)
    if not m:
        raise EFError(f"expected X:(Rn+xxxx), got {mem!r}")
    r = _base(m.group(1))
    off = evaluate(m.group(2).lstrip("+")) if m.group(2)[0] == "+" else -evaluate(m.group(2)[1:])
    if not -32768 <= off <= 32767:
        raise EFError(f"offset {off} out of range")
    return r, off


def _soff(v):
    return v - 0x10000 if v & 0x8000 else v


def decode(words):
    """(text, Entry) for an EFPU instruction at words[0:2], else None."""
    if len(words) < 2:
        return None
    up, lo = words[0], words[1]
    hit = _BY_OP.get(lo & 0x3F) if up in (UPPER_OP, UPPER_CMP) and not lo & 0x8000 else None
    if hit:
        # (0x438F is also fspld/fssld with h = Y: their operation codes,
        # 0x22 and 0x25, aren't register operations, so they fall through.)
        a, b, d = lo >> 6 & 7, lo >> 9 & 7, lo >> 12 & 7
        mn, form = hit
        if (form == "ab") != (up == UPPER_CMP):
            return None
        if form == "abd":
            return f"{mn} F{a},F{b},F{d}", Entry(mn, "Fa,Fb,Fd")
        if form == "ad" and b == 0:
            return f"{mn} F{a},F{d}", Entry(mn, "Fa,Fd")
        if form == "bd" and a == 0:
            return f"{mn} F{b},F{d}", Entry(mn, "Fb,Fd")
        if form == "ab" and d == 0:
            return f"{mn} F{a},F{b}", Entry(mn, "Fa,Fb")
        return None
    if up & 0xFFF8 == 0x4388 and (up & 7) in INT_REGS:
        reg = INT_REGS[up & 7]
        if lo == 0x2025:
            return f"fssld {reg},FPCSR", Entry("fssld", "hhh,FPCSR")
        if lo & 0xCFFF == 0x0023:
            return f"crdpld {reg},{CRD_REGS[lo >> 12 & 3]}", Entry("crdpld", "hhh,Cd")
        if lo & 0x8FFF == 0x0022:
            return f"fspld {reg},F{lo >> 12 & 7}", Entry("fspld", "hhh,Fd")
        return None
    if up & 0xFFF8 == 0x4398 and (up & 7) in INT_REGS:
        reg = INT_REGS[up & 7]
        if lo == 0x00AD:
            return f"fssst FPCSR,{reg}", Entry("fssst", "FPCSR,hhh")
        if lo & 0xFF3F == 0x002B:
            return f"crdpst {CRD_REGS[lo >> 6 & 3]},{reg}", Entry("crdpst", "Cs,hhh")
        if lo & 0xFE3F == 0x002A:
            return f"fspst F{lo >> 6 & 7},{reg}", Entry("fspst", "Fa,hhh")
        return None
    if up & 0xFFC0 == 0x4280:
        mode = (up >> 5 & 1) << 1 | (up >> 2 & 1)
        r = (up >> 4 & 1) << 2 | (up & 3)
        lng = up >> 3 & 1
        if mode not in MODES:
            return None
        ea = "X:" + MODES[mode].replace("Rn", BASE_REGS[r])
        if lng and lo & 0x8FFF == 0x0022:
            return f"fsmld.l {ea},F{lo >> 12 & 7}", Entry("fsmld.l", "X:<ea_MM>,Fd")
        if not lng and lo & 0x1FFF == 0x0044:
            return f"fsmld.w {ea},F{lo >> 13 & 7}", Entry("fsmld.w", "X:<ea_MM>,Fd")
        return None
    kind = {0x4800: ("fsmld.l", True), 0x4900: ("fsmld.w", True),
            0x4880: ("fsmst.l", False), 0x4980: ("fsmst.w", False)}.get(up & 0xFFC0)
    if kind:
        mn, load = kind
        f, r, off = up >> 3 & 7, up & 7, _soff(lo)
        ea = f"X:({BASE_REGS[r]}{'+' if off >= 0 else '-'}{abs(off)})"
        if load:
            return f"{mn} {ea},F{f}", Entry(mn, "X:(Rn+xxxx),Fd")
        return f"{mn} F{f},{ea}", Entry(mn, "Fa,X:(Rn+xxxx)")
    return None
