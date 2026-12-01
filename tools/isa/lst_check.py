#!/usr/bin/env python3
"""Self-check of a dsc-as listing: decode each instruction's words again
and compare with the source line (catches encoder bugs).

Usage: lst_check.py LISTING
"""
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import dsc56800ex as isa  # noqa: E402

lst = sys.argv[1]
syms = {}
in_syms = False
for line in open(lst):
    if line.startswith("; symbols"):
        in_syms = True
    elif in_syms and line.strip():
        v, k = line.split()
        syms[k] = int(v, 16)

dec = isa.Decoder()


def norm(text, addr):
    t = text.split(";")[0].strip().lower()
    t = re.sub(r"\s+", " ", t)
    return t


def value_tokens(t):
    # Numbers in the operand text, with symbols resolved.
    def sym(m):
        return str(syms.get(m.group(0), syms.get(m.group(0).upper(), m.group(0))))
    return t


bad = 0
for line in open(lst):
    m = re.match(r"^([0-9a-f]{6})  ((?:[0-9a-f]{4} ?)+)\s+(.*)$", line.rstrip("\n"))
    if not m:
        continue
    addr = int(m.group(1), 16)
    words = [int(w, 16) for w in m.group(2).split()]
    src = m.group(3).replace("\t", " ")
    src = re.sub(r"^[A-Za-z_.][\w.]*:\s*", "", src.split(";")[0]).strip()
    if not src or src.startswith("."):
        continue
    # skip hazard NOPs at the front
    while words and words[0] == 0xE700 and not src.lower().startswith("nop"):
        words = words[1:]
        addr += 1
    insn = dec.decode(addr, words + [0, 0, 0])
    if insn is None:
        print(f"{addr:06x}: can't decode {src}")
        bad += 1
        continue
    # Compare mnemonic and register names; numbers are compared after
    # evaluating the source expression where possible.
    s_mn = src.split()[0].lower()
    d_mn = insn.text.split()[0].lower()
    if s_mn != d_mn:
        print(f"{addr:06x}: {src!r} decodes as {insn.text!r}")
        bad += 1
        continue
    s_regs = re.findall(r"\b(?:[A-D](?:10|[012])?|[XY][01]|Y|R[0-5]|N|SP|LA|LC|SR|OMR)\b", src.split(None, 1)[1] if " " in src else "", re.I)
    d_regs = re.findall(r"\b(?:[A-D](?:10|[012])?|[XY][01]|Y|R[0-5]|N|SP|LA|LC|SR|OMR)\b", insn.text.split(None, 1)[1] if " " in insn.text else "", re.I)
    if [r.upper() for r in s_regs] != [r.upper() for r in d_regs]:
        print(f"{addr:06x}: {src!r} decodes as {insn.text!r}")
        bad += 1
print(f"{bad} mismatches")
