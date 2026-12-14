"""Pipeline hazards the DSP56800EX doesn't interlock in hardware.

The assembler inserts NOPs for these. Rules come from the core manual
(section 10.4), plus a conservative set for cases that examples/nop-tests
measures on the chip (docs/hardware-findings.md says which turned out
unnecessary):

  two-stage -> two-stage   A multiply-type instruction finishes in EX2; if
                           the next one uses its destination as a
                           multiplier source: 1 NOP (the chip also stalls).
  two-stage -> Bcc/Jcc     a conditional branch right after a two-stage
                           instruction (or TFR with a parallel move): 1 NOP.
  Jcc -> Jcc               1 NOP (conservative).
  Tcc+AGU -> Tcc           1 NOP after a Tcc that also transfers an AGU
                           register (conservative).
  write LA, ENDDO          2 NOPs after (conservative; LA loads from memory
                           other than pops, BFxxx and CLR on LA).
  write LC -> DO/DOSLC/REP 2 NOPs (manual 10.4.3.1).
  write N3/M01, bit op on N, then use: 2 NOPs (manual 10.4.2).
  SWI -> SWI               3 NOPs (manual 9.3.3.3).
  Bcc/BRSET/BRCLR -> BRA/BSR/Bcc or a P-memory move
                           1 NOP. Not in the manual; measured on the
                           MC56F83789: right after a not-taken 1-word Bcc or
                           BRSET/BRCLR, a 1-word PC-relative branch lands one
                           word past its target, and a MOVE to or from P
                           memory does nothing.

  Bcc/BRSET/BRCLR -> DO/DOSLC within two instructions
                           2 NOPs right after, 1 with one instruction
                           between. Measured on the MC56F83789 (docs/
                           hardware-findings.md 13): a DO that is the first
                           or second instruction after a not-taken Bcc skips
                           its body and leaves LF set; with two instructions
                           (NOPs too) between, it loops.

nops_between(prev, cur, prev2) returns how many NOPs go between two
instructions, given as (mnemonic, operand text) pairs; prev2 is the
instruction before prev (or None).
"""
import re

TWO_STAGE = {"MPY", "MPYR", "MAC", "MACR", "MPYSU", "MACSU", "IMPY.W", "IMPY.L", "IMAC.L",
             "IMPYUU", "IMACUU", "IMPYSU", "IMACUS", "ASLL.W", "ASRR.W", "LSRR.W", "ASRAC",
             "LSRAC", "MPY32", "MAC32", "IMPY32", "IMAC32", "MPY64", "IMPY64", "IMPY64UU"}

# Register aliases: what physically overlaps.
_PARTS = {
    "A": {"A", "A2", "A1", "A0", "A10"}, "B": {"B", "B2", "B1", "B0", "B10"},
    "C": {"C", "C2", "C1", "C0", "C10"}, "D": {"D", "D2", "D1", "D0", "D10"},
    "Y": {"Y", "Y1", "Y0"},
}


def _regs(name):
    name = name.upper().lstrip("-~")
    for whole, parts in _PARTS.items():
        if name in parts:
            return parts if name in (whole, whole + "10") else {name, whole}
    return {name}


def _overlap(a, b):
    return bool(_regs(a) & _regs(b))


def _core_ops(ops):
    core = ops.split()[0] if ops.strip() else ""
    return [o for o in re.split(r",(?![^(]*\))", core) if o]


def _dest(mn, ops):
    o = _core_ops(ops)
    return o[-1] if o else None


def _mul_sources(mn, ops):
    o = _core_ops(ops)
    return o[:2] if len(o) >= 3 else []


def _is_cond_branch(mn):
    return re.fullmatch(r"(B|J)(CC|CS|NE|EQ|GE|LT|GT|LE|HI|LS|NN|NR|HS|LO)D?", mn) is not None \
        or mn in ("BRSET", "BRCLR")


NO_WRITE = ("TST", "CMP", "BFTST", "BRSET", "BRCLR")


def _writes(mn, ops, reg):
    """Does the instruction write register reg (as its last core operand)?"""
    if mn.startswith(NO_WRITE):
        return False
    d = _dest(mn, ops)
    return d is not None and d.upper() == reg and not d.upper().startswith("X:")


_PCREL_BRANCH = re.compile(r"(BRA|BRAD|BSR|B(CC|CS|NE|EQ|GE|LT|GT|LE|HI|LS|NN|NR))")


def nops_between(prev, cur, prev2=None):
    if prev is None:
        pm = po = None
    else:
        pm, po = prev
    cm, co = cur
    n = 0
    if pm is None:
        return n
    if cm.startswith("SWI") and pm.startswith("SWI"):
        n = max(n, 3)
    if _is_cond_branch(pm) and not pm.startswith("J") and \
            (_PCREL_BRANCH.fullmatch(cm) or "P:" in co.upper()):
        n = max(n, 1)
    if cm in ("DO", "DOSLC"):
        if _is_cond_branch(pm) and not pm.startswith("J"):
            n = max(n, 2)
        elif prev2 is not None and _is_cond_branch(prev2[0]) and not prev2[0].startswith("J"):
            n = max(n, 1)
    if pm in TWO_STAGE and cm in TWO_STAGE:
        d = _dest(pm, po)
        if d and any(_overlap(d, s) for s in _mul_sources(cm, co)):
            n = max(n, 1)
    if (pm in TWO_STAGE or (pm == "TFR" and len(po.split()) > 1)) and _is_cond_branch(cm):
        n = max(n, 1)
    if re.fullmatch(r"J(CC|CS|NE|EQ|GE|LT|GT|LE|HI|LS|NN|NR|HS|LO)", pm) and cm.startswith("J"):
        n = max(n, 1)
    tcc = r"T(CC|CS|NE|EQ|GE|LT|GT|LE|HI|LS|NN|NR)"
    if re.fullmatch(tcc, pm) and re.fullmatch(tcc, cm) and len(po.split()) > 1:
        n = max(n, 1)                   # Tcc with an AGU transfer, then Tcc
    la_write = _writes(pm, po, "LA") and (pm.startswith(("BF", "CLR")) or
                                         (":" in po and not re.search(r"\)[+-]", po)))
    if la_write or pm == "ENDDO":
        n = max(n, 2)
    if _writes(pm, po, "LC") and cm in ("DO", "DOSLC", "REP"):
        n = max(n, 2)
    if _writes(pm, po, "N3") or _writes(pm, po, "M01") or \
            (pm.startswith("BF") and _writes(pm, po, "N")):
        n = max(n, 2)
    return n
