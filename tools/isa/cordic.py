"""DSP56800EF CORDIC engine: the simulator's model.

Programming model: CX, CY, CZ (32-bit, Q5.27: 5 integer bits with the
sign, 27 fraction bits) and the control register CDC:

    bit 14 MIU   0 circular, 1 hyperbolic coordinates
    bit 13 T     0 rotation (drive z to 0), 1 vectoring (drive y to 0)
    12:8 MAX_ITER   iterations (typically 24)
    bit 1 SRTZ   start after every write to CZ
    bit 0 SRT    start on this write (reads as 0)

crdpld <A10|B10|C10|D10|Y>,<CX|CY|CZ|CDC> writes one, crdpst reads one
(into an accumulator, the extension takes the sign). A run takes
MAX_ITER / 2 + 2 cycles and doesn't block the core; a crdpld or crdpst
issued before it ends waits for it.

The manual gives the operations, the input scalings and the gain
constants, not the datapath, so this model is the textbook algorithm
with these assumptions (not checked on hardware; results may differ from
the silicon in the last bits):
  - 32-bit two's-complement registers, wrapping; the shifted operand
    is an arithmetic right shift (rounded toward minus infinity);
  - circular angles in units of pi (the manual's sin input -0.5 .. 0.5
    stands for -pi/2 .. pi/2, atan's output -1 .. 1 for -pi .. pi);
    the table holds atan(2^-i) / pi rounded to Q5.27, i = 0, 1, ...;
  - hyperbolic angles in natural units, the table atanh(2^-i) rounded to
    Q5.27, i = 1, 2, ... with iterations 4, 13 and 40 done twice, and
    MAX_ITER counting the repeats (24 iterations give the manual's
    1/Ln = 1.2074970677...);
  - rotation steps by d = +1 when z >= 0, vectoring by d = +1 when
    y < 0 (x is taken as positive).
"""
import math

M32 = 0xFFFFFFFF
Q27 = 1 << 27
CDC_SRT, CDC_SRTZ = 1, 2
CDC_MASK = 0x7F02                       # bits that read back (SRT reads as 0)

ATAN_PI = [round(math.atan(2.0 ** -i) / math.pi * Q27) for i in range(32)]
ATANH = [0] + [round(math.atanh(2.0 ** -i) * Q27) for i in range(1, 32)]


def hyperbolic_steps(n):
    """The shift of each of n hyperbolic iterations (4, 13, 40 twice)."""
    out, i = [], 1
    while len(out) < n:
        out.append(i)
        if i in (4, 13, 40) and len(out) < n:
            out.append(i)
        i += 1
    return out


def _s32(v):
    v &= M32
    return v - (1 << 32) if v >> 31 else v


def run(x, y, z, cdc):
    """One CORDIC execution on (x, y, z) (signed 32-bit) -> (x, y, z)."""
    n = cdc >> 8 & 31
    hyp, vec = cdc >> 14 & 1, cdc >> 13 & 1
    shifts = hyperbolic_steps(n) if hyp else list(range(n))
    for i in shifts:
        if vec:
            d = 1 if y < 0 else -1
        else:
            d = 1 if z >= 0 else -1
        xs, ys = x >> i, y >> i
        if hyp:
            x, y = _s32(x + d * ys), _s32(y + d * xs)
            z = _s32(z - d * ATANH[i])
        else:
            x, y = _s32(x - d * ys), _s32(y + d * xs)
            z = _s32(z - d * ATAN_PI[i])
    return x, y, z


REGS = {"CX": 0, "CY": 1, "CZ": 2, "CDC": 3}


class Cordic:
    def __init__(self):
        self.r = [0, 0, 0, 0]           # CX, CY, CZ (signed), CDC
        self.busy_until = 0

    def start(self, cpu):
        x, y, z = run(self.r[0], self.r[1], self.r[2], self.r[3])
        self.r[0], self.r[1], self.r[2] = x, y, z
        self.busy_until = cpu.cycles + (self.r[3] >> 8 & 31) // 2 + 2


def execute(cpu, mn, ops):
    c = getattr(cpu, "_cordic", None)
    if c is None:
        c = cpu._cordic = Cordic()
    if cpu.cycles < c.busy_until:       # the access waits for a running CORDIC
        cpu.cycles = c.busy_until
    p = [x.strip().upper() for x in ops.split(",")]
    if mn == "crdpld":
        src, dst = p
        src = src if src == "Y" else src[0]
        v = cpu.rd("Y") & M32 if src == "Y" else cpu.acc[src] & M32
        k = REGS[dst]
        if k == 3:
            c.r[3] = v & CDC_MASK
            if v & CDC_SRT:
                c.start(cpu)
        else:
            c.r[k] = _s32(v)
            if k == 2 and c.r[3] & CDC_SRTZ:
                c.start(cpu)
    elif mn == "crdpst":
        src, dst = p
        v = c.r[REGS[src]] & M32
        dst = dst if dst == "Y" else dst[0]
        if dst == "Y":
            cpu.wr("Y", v)
        else:
            cpu.acc[dst] = v - (1 << 32) if v >> 31 else v
    else:
        raise ValueError(f"not a CORDIC instruction: {mn}")


def q27(v):
    return _s32(round(v * Q27))


def from_q27(v):
    return _s32(v) / Q27

