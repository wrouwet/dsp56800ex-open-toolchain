#!/usr/bin/env python3
"""Run a test image on the instruction-set simulator until main returns,
print its console log: board_run.py without the board.

Usage: sim_run.py TOOLCHAIN IMAGE.bin IMAGE.lst [CHECKSUM [FLOAT_CHECKSUM]]
       [--cpu 56800ex|56800ef]

Uses tools/isa/sim56800.py of dsp56800ex-open-toolchain. Same checks as
board_run.py. Cycle counts printed by the image come from the
simulator's timing model (the board's timer reads its cycle count): an
estimate, not a measurement."""
import os, re, struct, sys

args = [a for a in sys.argv[1:] if not a.startswith("--cpu")]
cpu = next((a.split("=", 1)[1] for a in sys.argv[1:] if a.startswith("--cpu=")), "56800ex")
top, image, lst = args[:3]
want = args[3] if len(args) > 3 else None
want_f = args[4] if len(args) > 4 else None
sys.path.insert(0, os.path.join(top, "tools", "isa"))
import sim56800  # noqa: E402

syms, in_syms = {}, False
for line in open(lst):
    if line.startswith("; symbols"):
        in_syms = True
    elif in_syms and line.strip():
        v, k = line.split()
        syms[k] = int(v, 16)

data = open(image, "rb").read()
c = sim56800.CPU(list(struct.unpack(f"<{len(data) // 2}H", data)), cpu=cpu)
try:
    c.run(max_steps=500_000_000)
    sys.exit(f"no halt after {c.steps} steps (P:{c.pc:06x})")
except sim56800.Halt:
    pass
n = c.xr(syms["bench_log_len"])
raw = [c.xr(syms["bench_log"] + i) for i in range((n + 1) // 2)]
log = b"".join(w.to_bytes(2, "little") for w in raw)[:n].decode("latin-1").replace("\r", "")
print(log, end="")
print(f"({c.steps} instructions simulated)")
if want is not None:
    got = re.search(r"^checksum (\w+)", log, re.M)
    ok = bool(got and got.group(1) == want) and re.search(r"mismatches 0\b", log) is not None
    ok = ok and not re.search(r"total mismatches [1-9]", log)
    msg = f"sim vs host checksum: {'match' if got and got.group(1) == want else 'DIFFERENT'}"
    if want_f is not None:
        gf = re.search(r"^float checksum (\w+)", log, re.M)
        ok = ok and bool(gf and gf.group(1) == want_f)
        msg += f", float {'match' if gf and gf.group(1) == want_f else 'DIFFERENT'}"
    print(f"{msg}; {'PASS' if ok else 'FAIL'}")
    sys.exit(0 if ok else 1)
