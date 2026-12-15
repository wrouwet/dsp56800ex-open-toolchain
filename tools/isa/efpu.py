"""DSP56800EF EFPU semantics for the simulator (sim56800.py).

Single precision as IEEE 754 for normal numbers, with the EFPU's default
results instead of special values: Inf and NaN inputs give +-pmax (or a
zero, depending on the operation), denormal inputs count as zero, every
such input sets FINV; results never are Inf, NaN or denormal (overflow
gives +-pmax, underflow +-0, both decided after rounding). Rounding mode
from FPCSR[FRMC]. FPCSR: FPCC (31:28), sticky FINXS FINVS FDBZS FUNFS
FOVFS (21:17), FG FX (13:12, guard and sticky bits of the last rounded
result), FINV FDBZ FUNF FOVF (11:8, per instruction), FRMC (1:0).

Values are computed exactly and rounded once, as the instruction
descriptions define them; multiply-add rounds the product first, then the
sum. Sums, products and conversions are dyadic (m 2^e: Python integers,
round_dy); quotients and square roots use fractions (round_to). Both
round the same way (_finish).
"""
from fractions import Fraction as Q
import math
import re

M32 = 0xFFFFFFFF
PMAX = 0x7F7FFFFF
HPMAX = 0x7BFF
RN, RZ, RP, RM = 0, 1, 2, 3

FOVF, FUNF, FDBZ, FINV = 1 << 8, 1 << 9, 1 << 10, 1 << 11
FX, FG = 1 << 12, 1 << 13
FOVFS, FUNFS, FDBZS, FINVS, FINXS = 1 << 17, 1 << 18, 1 << 19, 1 << 20, 1 << 21


# ---- formats ----------------------------------------------------------------
class Fmt:
    def __init__(self, ebits, mbits):
        self.ebits, self.mbits = ebits, mbits
        self.bias = (1 << (ebits - 1)) - 1
        self.emax = self.bias
        self.emin = 1 - self.bias
        self.einf = (1 << ebits) - 1
        self.width = 1 + ebits + mbits

    def max(self, sign):
        return sign << (self.width - 1) | (self.einf - 1) << self.mbits | ((1 << self.mbits) - 1)

    def zero(self, sign):
        return sign << (self.width - 1)


SP = Fmt(8, 23)
HP = Fmt(5, 10)


def sign(b, f=SP):
    return b >> (f.width - 1) & 1


def kind(b, f=SP):
    e = b >> f.mbits & f.einf
    m = b & ((1 << f.mbits) - 1)
    if e == 0:
        return "zero" if m == 0 else "denorm"
    if e == f.einf:
        return "inf" if m == 0 else "nan"
    return "norm"


def value(b, f=SP):
    """Exact value of a normal number (zero for zero and denormals)."""
    if kind(b, f) != "norm":
        return Q(0)
    e = b >> f.mbits & f.einf
    m = b & ((1 << f.mbits) - 1) | 1 << f.mbits
    v = Q(m) * Q(2) ** (e - f.bias - f.mbits)
    return -v if sign(b, f) else v


def dyad(b, f=SP):
    """The exact value of a normal number as (m, e), value m 2^e ((0, 0)
    for zero and denormals)."""
    e = b >> f.mbits & f.einf
    if e == 0 or e == f.einf:
        return 0, 0
    m = b & ((1 << f.mbits) - 1) | 1 << f.mbits
    return (-m if b >> (f.width - 1) & 1 else m), e - f.bias - f.mbits


def special(b):
    return kind(b) in ("inf", "nan", "denorm")


def zerolike(b):
    return kind(b) in ("zero", "denorm")


def infnan(b):
    return kind(b) in ("inf", "nan")


class R:
    """A rounded result with its status."""

    def __init__(self, bits, g=0, x=0, ovf=0, unf=0):
        self.bits, self.g, self.x, self.ovf, self.unf = bits, g, x, ovf, unf

    @property
    def inexact(self):
        return bool(self.g or self.x or self.ovf or self.unf)


def round_to(v, mode, f=SP, unf_sign=None):
    """Round the exact non-zero value v to format f. unf_sign: sign of the
    zero an underflow gives (None: the sign of v)."""
    s = 1 if v < 0 else 0
    m = -v if s else v
    # exponent E with 2^E <= m < 2^(E+1)
    E = m.numerator.bit_length() - m.denominator.bit_length()
    if Q(2) ** E > m:
        E -= 1
    elif Q(2) ** (E + 1) <= m:
        E += 1
    scaled = m * Q(2) ** (f.mbits + 1 - E)          # mbits+2 bits: significand and guard
    q = scaled.numerator // scaled.denominator
    sticky = 1 if q * scaled.denominator != scaled.numerator else 0
    return _finish(s, q, sticky, E, mode, f, unf_sign)


def round_dy(m, e, mode, f=SP, unf_sign=None):
    """round_to for the non-zero value m 2^e (integers): the same result
    without fractions."""
    s = 1 if m < 0 else 0
    a = -m if s else m
    E = a.bit_length() - 1 + e
    k = e + f.mbits + 1 - E                         # a 2^k: significand and guard
    if k >= 0:
        q, sticky = a << k, 0
    else:
        q = a >> -k
        sticky = 1 if a & ((1 << -k) - 1) else 0
    return _finish(s, q, sticky, E, mode, f, unf_sign)


def _finish(s, q, sticky, E, mode, f, unf_sign):
    g = q & 1
    q >>= 1
    up = {RN: g and (sticky or q & 1), RZ: 0, RP: (g or sticky) and not s,
          RM: (g or sticky) and s}[mode]
    if up:
        q += 1
        if q >> (f.mbits + 1):
            q >>= 1
            E += 1
    if E > f.emax:
        return R(f.max(s), ovf=1)
    if E < f.emin:
        return R(f.zero(s if unf_sign is None else unf_sign), unf=1)
    bits = s << (f.width - 1) | (E + f.bias) << f.mbits | q & ((1 << f.mbits) - 1)
    return R(bits, g, sticky)


def round_int(v, mode):
    """Round to an integer: (int, guard, sticky)."""
    fl = math.floor(v)
    frac = v - fl
    g = 1 if frac >= Q(1, 2) else 0
    sticky = 1 if frac not in (0, Q(1, 2)) else 0
    s = v < 0
    # g/sticky as the bits below the integer's LSB, for the magnitude
    t = -v if s else v
    tf = t - math.floor(t)
    gm = 1 if tf >= Q(1, 2) else 0
    xm = 1 if (tf - Q(gm, 2)) != 0 else 0
    if mode == RN:
        r = fl + (1 if frac > Q(1, 2) or (frac == Q(1, 2) and fl & 1) else 0)
    elif mode == RZ:
        r = math.trunc(v)
    elif mode == RP:
        r = math.ceil(v)
    else:
        r = fl
    return r, gm, xm


# ---- the unit -----------------------------------------------------------------
class EFPU:
    def __init__(self, cpu):
        self.cpu = cpu

    @property
    def mode(self):
        return self.cpu.fpcsr & 3

    def status(self, inv=0, ovf=0, unf=0, dbz=0, r=None, gx=True):
        """Per-instruction flags (and their sticky copies); FG/FX from r
        unless an exception is signalled."""
        c = self.cpu.fpcsr & ~(FINV | FDBZ | FUNF | FOVF)
        if r is not None:
            ovf, unf = ovf or r.ovf, unf or r.unf
        exc = inv or ovf or unf or dbz
        if inv:
            c |= FINV | FINVS
        if dbz:
            c |= FDBZ | FDBZS
        if ovf:
            c |= FOVF | FOVFS | FINXS
        if unf:
            c |= FUNF | FUNFS | FINXS
        if gx:
            c &= ~(FG | FX)
            if r is not None and not exc:
                c |= (FG if r.g else 0) | (FX if r.x else 0)
                if r.g or r.x:
                    c |= FINXS
        self.cpu.fpcsr = c

    # arithmetic
    def add(self, a, b, unf_rm=True):
        inv = special(a) or special(b)
        sa, sb = sign(a), sign(b)
        if infnan(a):
            return R(SP.max(sa)), inv
        if infnan(b):
            return R(SP.max(sb)), inv
        if zerolike(a) and zerolike(b):
            return R(SP.zero(sa if sa == sb else int(self.mode == RM))), inv
        if zerolike(a):
            return R(b), inv
        if zerolike(b):
            return R(a), inv
        ma, ea = dyad(a)
        mb, eb = dyad(b)
        e = min(ea, eb)
        m = (ma << (ea - e)) + (mb << (eb - e))
        if m == 0:
            return R(SP.zero(int(self.mode == RM))), inv
        return round_dy(m, e, self.mode, unf_sign=int(self.mode == RM) if unf_rm else None), inv

    def mul(self, a, b):
        inv = special(a) or special(b)
        s = sign(a) ^ sign(b)
        if zerolike(a) or zerolike(b):
            return R(SP.zero(s)), inv
        if infnan(a) or infnan(b):
            return R(SP.max(s)), inv
        (ma, ea), (mb, eb) = dyad(a), dyad(b)
        return round_dy(ma * mb, ea + eb, self.mode), inv

    def div(self, a, b):
        inv = special(a) or special(b) or (kind(a) == "zero" and kind(b) == "zero")
        s = sign(a) ^ sign(b)
        dbz = kind(b) == "zero" and kind(a) == "norm"
        if infnan(b):
            return R(SP.zero(s)), inv, 0
        if zerolike(b) or infnan(a):
            return R(SP.max(s)), inv, dbz
        if zerolike(a):
            return R(SP.zero(s)), inv, 0
        return round_to(value(a) / value(b), self.mode), inv, 0

    def madd(self, a, b, d, sub):
        """a*b + d (sub: a*b - d), the product rounded first."""
        if sub:
            d ^= 1 << 31
        inv = special(a) or special(b) or special(d)
        s = sign(a) ^ sign(b)
        if zerolike(a) or zerolike(b):
            p = R(SP.zero(s))
        elif infnan(a) or infnan(b):
            return R(SP.max(s)), inv, None
        else:
            (ma, ea), (mb, eb) = dyad(a), dyad(b)
            p = round_dy(ma * mb, ea + eb, self.mode)
        if infnan(d):
            return R(SP.max(sign(d))), inv, p
        r, _ = self.add(p.bits, d)
        if zerolike(d) and kind(p.bits) != "zero":
            r = p
        return r, inv, p

    def sqrt(self, a):
        k, s = kind(a), sign(a)
        if k in ("zero", "denorm"):
            return R(SP.zero(s)), k == "denorm"
        if s:
            return R(SP.zero(1)), True
        if k in ("inf", "nan"):
            return R(SP.max(0)), True
        v = value(a)
        # exact enough: isqrt with plenty of extra bits, odd LSB if inexact
        sh = 80
        n = v * Q(2) ** (2 * sh)
        ni = n.numerator // n.denominator
        r = math.isqrt(ni)
        exact = r * r == ni and ni * n.denominator == n.numerator
        approx = Q(r, 2 ** sh) if exact else Q(2 * r + 1, 2 ** (sh + 1))
        return round_to(approx, self.mode), False

    # conversions
    def to_int(self, b, signed, frac, mode):
        k, s = kind(b), sign(b)
        lo, hi = (-(1 << 31), (1 << 31) - 1) if signed else (0, M32)
        if k in ("zero",):
            return 0, R(0), 0
        if k in ("denorm", "nan"):
            return 0, R(0), 1
        if k == "inf":
            return (lo if s else hi) & M32, R(0), 1
        if not signed and s:
            return 0, R(0), 0
        v = value(b) * (Q(2) ** 31 if frac else 1)
        r, g, x = round_int(v, mode)
        if r > hi:
            return hi & M32, R(0), 1
        if r < lo:
            return lo & M32, R(0), 1
        return r & M32, R(0, g, x), 0

    def from_int(self, v):
        return R(0) if v == 0 else round_dy(v, 0, self.mode)

    def cth(self, b):
        k, s = kind(b), sign(b)
        if k == "zero":
            return R(s << 15), 0
        if k in ("inf", "nan"):
            return R(HP.max(s)), 1
        if k == "denorm":
            return R(s << 15), 1
        return round_dy(*dyad(b), self.mode, HP), 0

    def cfh(self, h):
        k, s = kind(h, HP), sign(h, HP)
        if k == "zero":
            return R(s << 31), 0
        if k in ("inf", "nan"):
            return R(SP.max(s)), 1
        if k == "denorm":
            return R(s << 31), 1
        return round_dy(*dyad(h, HP), RN), 0

    # compares: sign-magnitude order of the raw bits, +0 = -0
    @staticmethod
    def key(b):
        m = b & 0x7FFFFFFF
        return -m if b >> 31 else m


_REG = re.compile(r"F([0-7])$")


def execute(cpu, mn, ops):
    u = getattr(cpu, "_efpu", None)
    if u is None:
        u = cpu._efpu = EFPU(cpu)
    F = cpu.f
    p = [x.strip() for x in ops.split(",")] if ops else []

    def fr(x):
        return int(_REG.match(x.upper()).group(1))

    def h_read(x):
        x = x.upper()
        return cpu.rd("Y") & M32 if x == "Y" else cpu.acc[x[0]] & M32

    def h_write(x, v):
        x = x.upper()
        if x == "Y":
            cpu.wr("Y", v)
        else:
            cpu.acc[x[0]] = v - (1 << 32) if v >> 31 else v   # FF2 = sign

    if mn in ("fsadd", "fssub", "fsmul", "fsdiv", "fsmax", "fsmin"):
        a, b, d = F[fr(p[0])], F[fr(p[1])], fr(p[2])
        if mn in ("fsadd", "fssub"):
            r, inv = u.add(a, b ^ (1 << 31) if mn == "fssub" else b)
            u.status(inv=inv, r=r)
        elif mn == "fsmul":
            r, inv = u.mul(a, b)
            u.status(inv=inv, r=r)
        elif mn == "fsdiv":
            r, inv, dbz = u.div(a, b)
            u.status(inv=inv, dbz=dbz, r=r)
        else:
            inv = special(a) or special(b)
            ka, kb = u.key(a), u.key(b)
            if mn == "fsmax":
                t = b if ka < kb else a
                if ka == kb and (a | b) & 0x7FFFFFFF == 0:
                    t = a & b                       # max(+0, -0) = +0
            else:
                t = a if ka < kb else b
                if ka == kb and (a | b) & 0x7FFFFFFF == 0:
                    t = a | b                       # min(+0, -0) = -0
            if kind(a) == "nan" and kind(b) != "nan":
                t = b
            if kind(b) == "nan" and kind(a) != "nan":
                t = a
            if kind(t) == "denorm":
                t = SP.zero(sign(t))
            elif infnan(t):
                t = SP.max(sign(t))
            r = R(t)
            if inv:
                u.status(inv=1)
        F[d] = r.bits
    elif mn in ("fsmadd", "fsmsub", "fsnmadd", "fsnmsub"):
        a, b, d = F[fr(p[0])], F[fr(p[1])], fr(p[2])
        r, inv, prod = u.madd(a, b, F[d], mn in ("fsmsub", "fsnmsub"))
        bits = r.bits ^ (1 << 31) if mn.startswith("fsn") else r.bits
        u.status(inv=inv, ovf=prod.ovf if prod else 0, unf=prod.unf if prod else 0, r=r)
        if prod is not None and prod.inexact:  # the product's rounding counts too
            cpu.fpcsr |= FINXS
        F[d] = bits
    elif mn in ("fsabs", "fsnabs", "fsneg"):
        a, d = F[fr(p[0])], fr(p[1])
        F[d] = {"fsabs": a & 0x7FFFFFFF, "fsnabs": a | 0x80000000, "fsneg": a ^ 0x80000000}[mn]
        if special(a):
            u.status(inv=1)
    elif mn == "fssqrt":
        a, d = F[fr(p[0])], fr(p[1])
        r, inv = u.sqrt(a)
        u.status(inv=inv, r=r)
        F[d] = r.bits
    elif mn == "fsfld":
        F[fr(p[1])] = F[fr(p[0])]
    elif mn in ("fscfsi", "fscfui", "fscfsf"):
        b, d = F[fr(p[0])], fr(p[1])
        if mn == "fscfsi":
            m, e = (b - (1 << 32) if b >> 31 else b), 0
        elif mn == "fscfui":
            m, e = b, 0
        else:
            m, e = (b - (1 << 32) if b >> 31 else b), -31
        r = R(0) if m == 0 else round_dy(m, e, u.mode)
        u.status(r=r)
        F[d] = r.bits
    elif mn in ("fsctsi", "fsctui", "fsctsf", "fsctsiz", "fsctuiz"):
        b, d = F[fr(p[0])], fr(p[1])
        mode = RZ if mn.endswith("z") else u.mode
        v, r, inv = u.to_int(b, mn.startswith("fscts"), mn == "fsctsf", mode)
        u.status(inv=inv, r=r)
        F[d] = v
    elif mn == "fscth":
        b, d = F[fr(p[0])], fr(p[1])
        r, inv = u.cth(b)
        u.status(inv=inv, r=r)
        F[d] = r.bits & 0xFFFF
    elif mn == "fscfh":
        b, d = F[fr(p[0])], fr(p[1])
        r, inv = u.cfh(b & 0xFFFF)
        u.status(inv=inv, r=r)
        F[d] = r.bits
    elif mn in ("fscmpeq", "fscmpgt", "fscmplt", "fststeq", "fststgt", "fststlt"):
        a, b = F[fr(p[0])], F[fr(p[1])]
        ka, kb = u.key(a), u.key(b)
        op = mn[-2:]
        cond = {"eq": ka == kb, "gt": ka > kb, "lt": ka < kb}[op]
        nzvc = {"eq": 4 if cond else 0, "gt": 0 if cond else 4, "lt": 8 if cond else 0}[op]
        if special(a) or special(b):
            u.status(inv=1)
        cpu.fpcsr = cpu.fpcsr & 0x0FFFFFFF | nzvc << 28
        cpu.sr = cpu.sr & ~0xF | nzvc
    elif mn == "fspld":
        F[fr(p[1])] = h_read(p[0])
    elif mn == "fspst":
        h_write(p[1], F[fr(p[0])])
    elif mn == "fssld":
        cpu.fpcsr = h_read(p[0])
    elif mn == "fssst":
        h_write(p[1], cpu.fpcsr)
    elif mn in ("fsmld.l", "fsmld.w"):
        mem, d = ops.rsplit(",", 1)
        if mn == "fsmld.l":
            F[fr(d)] = cpu.xr32(cpu.ea(mem, 2))
        else:
            F[fr(d)] = cpu.xr(cpu.ea(mem, 1))
    elif mn in ("fsmst.l", "fsmst.w"):
        a, mem = ops.split(",", 1)
        if mn == "fsmst.l":
            cpu.xw32(cpu.ea(mem, 2), F[fr(a)])
        else:
            cpu.xw(cpu.ea(mem, 1), F[fr(a)])
    else:
        raise NotImplementedError(mn)
