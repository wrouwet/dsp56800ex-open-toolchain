#!/usr/bin/env python3
"""Extract the opcode tables from the DSP56800E/EX Reference Manual (Appendix A).

Input is `pdftotext -layout DSP56800ERM.pdf` output. Writes JSON: a list of
{"mnemonic", "operands", "words"}, where each word is a 16-character string
of '0', '1' or field letters, MSB first. A 16-letter run such as
"AAAAAAAAAAAAAAAA" is a whole extension word. Extension words the manual
tags (.lwr/.upr for 32-bit immediates, .s/.d for source/destination
addresses) carry the tag in "tags", parallel to "words".

Usage: extract_opcodes.py rm.txt isa/opcodes.json
"""
import json
import re
import sys

BIT = re.compile(r"^[01A-Za-z]$")


def parse_line(line):
    toks = line.split()
    if len(toks) == 1:
        word, _, tag = toks[0].partition(".")
        # A whole word written as one token: an extension word
        # ("AAAAAAAAAAAAAAAA") or a field-only word ("iiiiiiiiUAaaaaaa").
        if len(word) == 16 and word.isalpha():
            return None, None, toks[0]
    if len(toks) < 16 or not all(BIT.match(t) for t in toks[-16:]):
        return None
    head = toks[:-16]
    bits = "".join(toks[-16:])
    if not head:
        return None, None, bits
    return head[0], " ".join(head[1:]), bits


# The 56800EX 32-bit multiplies (Appendix A.3.1) give their encodings as
# Verilog literals with their own fields. Rename the fields so they don't
# collide with letters used elsewhere, and use dedicated operand tokens:
#   SSS -> s (source pair XA1,XA2), DD -> e (destination XD),
#   SS -> k (source pair XK1,XK2), GG -> g (parallel move register XG).
EX_TEMPLATES = {
    "FF1,FF1,FF": "XA1,XA2,XD",
    "-FF1,FF1,FF": "-XA1,XA2,XD",
    "FF1,FF1,FF:Y": "XA1,XA2,XD:Y",
    "Q1,Q2,F X:<ea_m>,GG": "XK1,XK2,F X:<ea_m>,XG",
    "Q1,Q2,F GG,X:<ea_m>": "XK1,XK2,F XG,X:<ea_m>",
}


def extract_ex_multiplies(lines):
    out = []
    pat = re.compile(r"^\s+([A-Z0-9]+32|[A-Z0-9]+64(?:UU)?)\s+(.+?)\s+16[\u2019']b([01A-Za-z_]+)\s*$")
    for line in lines:
        m = pat.match(line)
        if not m:
            continue
        ops = re.sub(r"\s+", " ", m.group(2).strip())
        if ops not in EX_TEMPLATES:
            continue
        bits = m.group(3).replace("_", "")
        if "SS" in bits and "SSS" not in bits:
            bits = bits.replace("S", "k")
        bits = bits.replace("S", "s").replace("D", "e").replace("G", "g")
        out.append({"mnemonic": m.group(1), "operands": EX_TEMPLATES[ops],
                    "words": [bits], "tags": [""]})
    return out


def main(src, dst):
    lines = open(src, encoding="utf-8").read().splitlines()
    # Opcode rows can continue on a page without an "Instruction Opcodes:"
    # heading, so scan everything from the first heading up to section A.5.
    first = next(i for i, l in enumerate(lines) if re.match(r"^\s*Instruction Opcodes:", l))
    last = max(i for i, l in enumerate(lines) if re.match(r"^A\.5 Instruction Opcode Encoding", l))
    entries, cur = [], None
    for line in lines[first:last]:
        if re.match(r"^\s*(Timing|Memory):", line):
            cur = None
            continue
        # A whole word given as a hex literal (ADD.W EEE,X:(SP-xx): "$E702").
        m = re.match(r"^\s{20,}\$([0-9A-F]{4})\s*$", line)
        if m and cur is not None:
            cur["words"].append(format(int(m.group(1), 16), "016b"))
            cur["tags"].append("")
            continue
        parsed = parse_line(line)
        if parsed is None:
            # Second operand line of a dual parallel read: "X:<ea_v>,reg2".
            m = re.match(r"^\s{8,}(X:<ea_v>,reg2)\s*$", line)
            if m and cur is not None:
                cur["operands"] += " " + m.group(1)
            continue
        mnem, ops, bits = parsed
        word, _, tag = bits.partition(".")
        if mnem:
            cur = {"mnemonic": mnem, "operands": ops, "words": [word], "tags": [tag]}
            entries.append(cur)
        elif cur is not None:
            cur["words"].append(word)
            cur["tags"].append(tag)
    entries += extract_ex_multiplies(lines)
    json.dump(entries, open(dst, "w"), indent=0)
    print(f"{len(entries)} opcode entries")


if __name__ == "__main__":
    main(*sys.argv[1:3])
