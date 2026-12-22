#!/usr/bin/env python3
"""Calling-convention checks for hand-written assembly (the libs' src/asm):

- a stack slot X:(SP-k) of a long must lie in the frame the function made
  (k + 2 <= the ADDA #n,SP before it): a slot outside it overwrites the
  caller's return address and SR;
- the callee-saved registers (C, D, R4, R5, in any part) may only be
  written by a function that saves them on the stack (a store of the
  register to X:(SP...)) first.

A function starts at a label right after a comment line (its prototype,
as the libs write them); other labels are local to it.

Usage: asm_abi_check.py FILE.asm ...   (exit 1 on a finding)"""
import re
import sys

SAVED = {"C": "C", "C0": "C", "C1": "C", "C2": "C", "C10": "C",
         "D": "D", "D0": "D", "D1": "D", "D2": "D", "D10": "D",
         "R4": "R4", "R5": "R5"}
LABEL = re.compile(r"^([A-Za-z_][A-Za-z0-9_]*):")
INSN = re.compile(r"^\s+([a-z][a-z0-9.]*)\s*(.*?)\s*(;.*)?$")


def check(path):
    """A function starts at a label right after a comment (its prototype,
    as the libs write them); other labels are local to the function."""
    bad = []
    fn, frame, saved = None, 0, set()
    prev = ";"
    for no, line in enumerate(open(path), 1):
        m = LABEL.match(line)
        if m:
            if prev.startswith(";") or fn is None:
                fn, frame, saved = m.group(1), 0, set()
            if not line[m.end():].strip():
                continue
            line = " " * m.end() + line[m.end():]
        if line.strip():
            prev = line.strip()
        m = INSN.match(line)
        if not m or fn is None:
            continue
        mn, ops = m.group(1), m.group(2)
        a = re.match(r"#(\d+),SP$", ops)
        if mn == "adda" and a:
            frame = int(a.group(1))
        parts = [p.strip() for p in ops.split(",")] if ops else []
        # a store of a register to the stack: saved from here on
        if len(parts) == 2 and parts[1].upper().startswith("X:(SP"):
            r = SAVED.get(parts[0].upper())
            if r:
                saved.add(r)
        for k in re.findall(r"X:\(SP-(\d+)\)", ops):
            if mn.endswith(".l") or "move.l" == mn or mn.startswith("fsm"):
                if int(k) + 2 > frame:
                    bad.append(f"{path}:{no}: {fn}: X:(SP-{k}) outside the {frame}-word frame")
        # the destination: the last operand of a write
        if parts and mn not in ("cmp", "cmp.w", "cmp.l", "tst", "tst.w", "tst.l", "do", "rep",
                                "bftsth", "bftstl", "brclr", "brset", "jsr", "bsr"):
            d = parts[-1].upper()
            r = SAVED.get(d)
            if r and r not in saved and not d.startswith("X:"):
                bad.append(f"{path}:{no}: {fn}: writes {d} (callee-saved) without saving it")
    return bad


def main():
    bad = []
    for p in sys.argv[1:]:
        bad += check(p)
    for b in bad:
        print(b)
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
