#!/usr/bin/env python3
"""Find which OB0CR values make the EOnCE breakpoint unit halt the core at
the address in OB0AR1. Needs hello-c flashed (its wait loop at ADDR)."""
import sys, time, importlib.util, importlib.machinery, os
HERE = os.path.dirname(os.path.abspath(__file__))
loader = importlib.machinery.SourceFileLoader("dp", os.path.join(HERE, "..", "dsc-probe"))
spec = importlib.util.spec_from_loader("dp", loader); dp = importlib.util.module_from_spec(spec); loader.exec_module(dp)
OCR, OSR, OB0CR, OB0AR1, OB0AR2, OB0MSK, OB0CNTR, PC = 39, 41, 52, 53, 54, 55, 56, 37
ADDR = int(sys.argv[1], 0)
AR2 = int(os.environ['AR2'], 0) if os.environ.get('AR2') else None
cands = [int(v, 0) for v in sys.argv[2:]] or [1 << b for b in range(24)]
p = dp.Probe(); p.init()

def in_app():
    p.cmd([dp.CMD_HALT])
    p.read_reg(PC)                  # the first read after connecting can be stale
    return p.read_reg(PC) < 0x1000

for v in cands:
    if not in_app():
        p.hw_reset(); time.sleep(2.0); p.init()
        if not in_app():
            print("program not running"); sys.exit(1)
    p.write_reg(OB0CR, 0)
    p.write_reg(OB0CNTR, int(os.environ.get('CNT', '0'), 0))
    p.write_reg(OB0AR1, ADDR)
    if AR2 is not None:
        p.write_reg(OB0AR2, AR2)
    p.write_reg(OB0CR, v)
    rb = p.read_reg(OB0CR)
    p.cmd([dp.CMD_GO])
    time.sleep(float(os.environ.get('WAIT', '0.1')))
    h = p.halted()
    if not h:
        p.cmd([dp.CMD_HALT])
    pc = p.read_reg(PC)
    osr = p.read_reg(OSR)
    print(f"OB0CR={v:06x} (reads {rb:06x}): {'HALTED' if h else 'running'} pc={pc:06x} osr={osr:04x}")
    p.write_reg(OB0CR, 0)
    p.cmd([dp.CMD_GO])
