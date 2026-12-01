#!/usr/bin/env python3
"""Round-trip test: disassemble an image, reassemble each instruction at its
address, and compare the words.

Usage: test_roundtrip.py IMAGE [--base ADDR] [-v]
"""
import argparse
import collections
import os
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import dsc56800ex as isa  # noqa: E402
import dsc_asm  # noqa: E402


def evaluate(s):
    s = s.strip()
    neg = s.startswith("-")
    s = s.lstrip("-+")
    v = int(s[1:], 16) if s.startswith("$") else int(s, 0)
    return -v if neg else v


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("image")
    ap.add_argument("--base", type=lambda s: int(s, 0), default=0)
    ap.add_argument("-v", action="store_true")
    a = ap.parse_args()
    data = open(a.image, "rb").read()
    words = list(struct.unpack(f"<{len(data) // 2}H", data))
    dec = isa.Decoder()
    pc, ok, diff, fail = a.base, 0, 0, 0
    bad = collections.Counter()
    while pc < a.base + len(words):
        i = pc - a.base
        insn = dec.decode(pc, words[i:i + 4])
        if insn is None:
            pc += 1
            continue
        try:
            got = dsc_asm.encode(insn.text, pc, evaluate, dec)
        except dsc_asm.AsmError:
            fail += 1
            bad[f"FAIL {insn.entry.mnemonic} {insn.entry.template}"] += 1
            if a.v:
                print(f"{pc:06x} FAIL  {insn.text}")
            pc += len(insn)
            continue
        if got == insn.words:
            ok += 1
        else:
            # A different but equivalent encoding is fine if it decodes to
            # the same text.
            alt = dec.decode(pc, got + [0, 0, 0])
            if alt is not None and alt.text.replace("+0)", ")") == insn.text.replace("+0)", ")"):
                ok += 1
            else:
                diff += 1
                bad[f"DIFF {insn.entry.mnemonic} {insn.entry.template}"] += 1
                if a.v:
                    print(f"{pc:06x} DIFF  {insn.text}: "
                          f"{' '.join(f'{w:04x}' for w in insn.words)} -> "
                          f"{' '.join(f'{w:04x}' for w in got)}")
        pc += len(insn)
    print(f"{ok} ok, {diff} different, {fail} failed")
    for k, n in bad.most_common(25):
        print(f"  {n:4} {k}")


if __name__ == "__main__":
    main()
