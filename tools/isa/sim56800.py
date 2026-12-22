"""Instruction-set simulator for the DSP56800EX core (and, with cpu=56800ef,
the DSP56800EF's EFPU): runs flash images built by dsc-as.

It executes the instructions the toolchain's compiler, runtime and
libraries use, from the decoder's rendered text (tools/isa/dsc56800ex.py):
each address is decoded once and cached as a handler with its operands.
Semantics follow the DSP56800E/EX Reference Manual (Appendix A, and Table
B-3 for the condition codes); the reference is the EX board itself: the
C differential tests and the libraries' board tests must give the same
results here (tests/c/run_sim.py). Not modelled: interrupts, peripherals
(their addresses are plain memory), pipeline timing (dsc-as already puts
NOPs where the hardware would see a hazard), modulo addressing (M01 must
stay $FFFF).

Memory: X data space words (24-bit addresses); P program space = the
image, with program RAM (P:$60000 + a) aliased to X:a as on the chip.
"""
import os
import re

import dsc56800ex as isa

M16, M24, M32, M36 = 0xFFFF, 0xFFFFFF, 0xFFFFFFFF, 0xFFFFFFFFF
P_RAM = 0x60000

# SR bits
C_, V_, Z_, N_, U_, E_, L_, SZ_ = 1, 2, 4, 8, 16, 32, 64, 128
LF_ = 0x8000

ACCS = ("A", "B", "C", "D")


class SimError(Exception):
    pass


class Halt(Exception):
    pass


def s16(v):
    v &= M16
    return v - 0x10000 if v & 0x8000 else v


def s24(v):
    v &= M24
    return v - 0x1000000 if v & 0x800000 else v


def s32(v):
    v &= M32
    return v - 0x100000000 if v & 0x80000000 else v


def s36(v):
    v &= M36
    return v - 0x1000000000 if v & 0x800000000 else v


def _num(s):
    s = s.strip()
    neg = s.startswith("-")
    s = s.lstrip("+-")
    v = int(s[1:], 16) if s.startswith("$") else int(s, 0)
    return -v if neg else v


class CPU:
    def __init__(self, image, cpu="56800ex"):
        self.p = list(image)
        self.x = {}
        self.acc = dict.fromkeys(ACCS, 0)       # 36-bit signed
        self.r = {k: 0 for k in ("R0", "R1", "R2", "R3", "R4", "R5", "N", "SP")}
        self.x0 = self.y0 = self.y1 = 0         # 16-bit unsigned
        self.n3 = self.m01 = 0
        self.lc = self.la = 0
        self.hws = []
        self.sr = 0x0300                        # interrupts masked
        self.omr = 0
        self.pc = 0
        self.cycles = 0
        self.steps = 0
        self.dec = isa.Decoder(cpu=cpu)
        self.cache = {}
        self.cpu = cpu
        self.loops = []                         # (start, LA, LC) of active DO loops
        self.rep = 0
        self.f = [0] * 8                        # EFPU F0-F7 (32-bit)
        self.fpcsr = 0
        self._disp = {}                         # mnemonic -> handler (exec)
        self._pit_on = False                    # PIT0 counting (see _pit_tick)
        self._pit_cnt = self._pit_last = 0

    # ---- memory -------------------------------------------------------
    # Peripheral status registers that startup and console code poll read
    # as "ready" (everything else in the peripheral space is plain memory).
    READY = {0xE2B2: 0x0061,                    # OCCS_STAT: PLL locked, PLL clock selected
             0xE083: 0xC000, 0xE093: 0xC000, 0xE0A3: 0xC000}   # QSCIn_STAT: TDRE, TIDLE

    TMR0_CNTR, TMR1_HOLD = 0xE145, 0xE154      # the board's cycle counter (cascaded)

    # Interrupts: PIT0 (what tests/c's t_irq and t_irq2 use) through the
    # INTC. PIT0_CTRL: CNT_EN bit 0, PRIE bit 1, PRF bit 2 (set at each
    # roll-over, cleared by writing 0), prescaler 2^(bits 6:3); it counts
    # bus clocks (= the timing model's cycles) to MOD, then rolls over.
    PIT0_CTRL, PIT0_MOD, PIT0_VECTOR = 0xE100, 0xE101, 95
    INTC_IPR10, INTC_VBA, INTC_CTRL = 0xE30A, 0xE30D, 0xE31B

    def xr(self, a):
        a &= M24
        r = self.READY.get(a)
        if r is not None:
            return r
        if a == self.TMR0_CNTR:                 # reading CNTR latches channel 1 into HOLD
            cyc = int(self.cycles)              # fractional with fitted weights
            self._hold = cyc >> 16 & M16
            return cyc & M16
        if a == self.TMR1_HOLD:
            return getattr(self, "_hold", 0)
        return self.x.get(a, 0)

    def xw(self, a, v):
        a &= M24
        self.x[a] = v & M16
        if a == self.PIT0_CTRL:
            on = bool(v & 1)
            if on and not self._pit_on:
                self._pit_cnt, self._pit_last = 0, self.cycles
            self._pit_on = on

    def xr32(self, a):
        # a long is the even/odd word pair: an odd address (X:(SP-k)) names
        # it by its upper word (hardware-findings 7)
        a &= ~1
        return self.xr(a) | self.xr(a + 1) << 16

    def xw32(self, a, v):
        a &= ~1
        self.xw(a, v)
        self.xw(a + 1, v >> 16)

    def pr(self, a):
        if a >= P_RAM:
            return self.xr(a - P_RAM)
        return self.p[a] if a < len(self.p) else 0xFFFF

    # ---- condition codes ---------------------------------------------
    def cc(self, mask, **bits):
        for k, v in bits.items():
            b = {"C": C_, "V": V_, "Z": Z_, "N": N_, "U": U_, "E": E_, "L": L_}[k]
            if v:
                self.sr |= b
            else:
                self.sr &= ~b
        return None

    def flag(self, b):
        return 1 if self.sr & b else 0

    def cc36(self, res, v=None, c=None):
        """Standard flags for a 36-bit accumulator result (res unwrapped)."""
        w = res & M36
        n = w >> 35 & 1
        bits = {"N": n, "Z": w == 0,
                "E": not (((w >> 31) & 0x1F) in (0, 0x1F)),
                "U": ((w >> 31) & 1) == ((w >> 30) & 1)}
        if v is not None:
            bits["V"] = v
            if v:
                self.sr |= L_
        if c is not None:
            bits["C"] = c
        self.cc(0, **bits)

    def cc32(self, res, v=None, c=None, ze=False):
        w = res & M32
        bits = {"N": w >> 31 & 1, "Z": w == 0, "E": False,
                "U": ((w >> 31) & 1) == ((w >> 30) & 1)}
        if v is not None:
            bits["V"] = v
        if c is not None:
            bits["C"] = c
        self.cc(0, **bits)

    def cc16(self, res, v=None, c=None):
        w = res & M16
        bits = {"N": w >> 15 & 1, "Z": w == 0}
        if v is not None:
            bits["V"] = v
        if c is not None:
            bits["C"] = c
        self.cc(0, **bits)

    def cond(self, c):
        C, V, Z, N = self.flag(C_), self.flag(V_), self.flag(Z_), self.flag(N_)
        U, E = self.flag(U_), self.flag(E_)
        return {"cc": not C, "hs": not C, "cs": C, "lo": C, "ne": not Z, "eq": Z,
                "ge": not (N ^ V), "lt": N ^ V, "gt": not (Z or (N ^ V)), "le": Z or (N ^ V),
                "hi": not (C or Z), "ls": C or Z, "nn": not (Z or (not U and not E)),
                "nr": Z or (not U and not E)}[c]

    # ---- registers -----------------------------------------------------
    def rd(self, name):
        """A register's value as the instruction sees it: accumulators
        36-bit signed, X0/Y0/Y1/parts unsigned 16, Y 32, Rn 24."""
        n = name.upper()
        if n in ACCS:
            return self.acc[n]
        if n in ("X0",):
            return self.x0
        if n == "Y0":
            return self.y0
        if n == "Y1":
            return self.y1
        if n == "Y":
            return self.y1 << 16 | self.y0
        if n in self.r:
            return self.r[n]
        if len(n) == 2 and n[0] in "ABCD" and n[1] in "012":
            a = self.acc[n[0]] & M36
            return {"0": a & M16, "1": a >> 16 & M16, "2": a >> 32 & 0xF}[n[1]]
        if len(n) == 3 and n[0] in "ABCD" and n[1:] == "10":
            return self.acc[n[0]] & M32
        if n == "N3":
            return self.n3
        if n == "M01":
            return self.m01
        if n == "OMR":
            return self.omr
        if n == "SR":
            return self.sr
        if n == "LC":
            return self.lc
        if n == "LA":
            return self.la
        if n == "HWS":
            return self.hws[-1] if self.hws else 0
        raise SimError(f"register {name}")

    def wr(self, name, v):
        n = name.upper()
        if n in ACCS:
            self.acc[n] = s36(v)
        elif n == "X0":
            self.x0 = v & M16
        elif n == "Y0":
            self.y0 = v & M16
        elif n == "Y1":
            self.y1 = v & M16
        elif n == "Y":
            self.y1, self.y0 = v >> 16 & M16, v & M16
        elif n in self.r:
            self.r[n] = v & M24
        elif len(n) == 2 and n[0] in "ABCD" and n[1] in "012":
            a = self.acc[n[0]] & M36
            if n[1] == "0":
                a = a & ~M16 | v & M16
            elif n[1] == "1":
                a = a & ~(M16 << 16) | (v & M16) << 16
            else:
                a = a & M32 | (v & 0xF) << 32
            self.acc[n[0]] = s36(a)
        elif len(n) == 3 and n[0] in "ABCD" and n[1:] == "10":
            self.acc[n[0]] = s32(v)             # A10 = v, A2 sign-extended
        elif n == "N3":
            self.n3 = v & M16
        elif n == "M01":
            self.m01 = v & M16
        elif n == "OMR":
            self.omr = v & M16
        elif n == "SR":
            self.sr = v & M16
        elif n == "LC":
            self.lc = v & M16
        elif n == "LA":
            self.la = v & M24
        elif n == "HWS":
            self.hws.append(v & M24)
        else:
            raise SimError(f"register {name}")

    def word_src(self, name):
        """16-bit source value of a register in a move or word operation:
        a whole accumulator gives its MSP, limited (Table 5-3)."""
        n = name.upper()
        if n in ACCS:
            a = self.acc[n]
            if -(1 << 31) <= a < (1 << 31):
                return a >> 16 & M16
            self.sr |= L_
            return 0x7FFF if a > 0 else 0x8000
        return self.rd(n) & M16

    def alu_src(self, name):
        """16-bit operand of an ALU instruction: an accumulator gives its
        FF1 portion unlimited (the extension and FF0 are ignored)."""
        n = name.upper()
        if n in ACCS:
            return self.acc[n] >> 16 & M16
        return self.rd(n) & M16

    def alu_src32(self, name):
        """32-bit operand of a long ALU instruction: FF1:FF0 unlimited."""
        n = name.upper()
        if n in ACCS:
            return self.acc[n] & M32
        if n.startswith("X:"):
            return self.xr32(self.ea(name, 2))
        return self.long_src(n)

    def word_dst(self, name, v):
        """Write a 16-bit value: an accumulator gets it in its MSP, LSP
        cleared, extension sign-extended."""
        n = name.upper()
        if n in ACCS:
            self.acc[n] = s16(v) << 16
        elif n in self.r:
            self.r[n] = s16(v) & M24           # sign-extended
        else:
            self.wr(n, v)

    def long_src(self, name):
        n = name.upper()
        if n in ACCS:
            a = self.acc[n]
            if -(1 << 31) <= a < (1 << 31):
                return a & M32
            self.sr |= L_
            return 0x7FFFFFFF if a > 0 else 0x80000000
        if n in self.r:
            return self.r[n]
        return self.rd(n) & M32

    def long_dst(self, name, v):
        n = name.upper()
        if n in ACCS or (len(n) == 3 and n.endswith("10")):
            self.acc[n[0]] = s32(v)
        elif n in self.r:
            self.r[n] = v & M24
        else:
            self.wr(n, v)

    # ---- effective addresses -------------------------------------------
    _MEM = re.compile(r"^X:\((\w+)\)([+-])?(N)?$|^X:\((\w+)([+-])([^)]+)\)$|^X:(\$?[0-9a-fA-F]+)$")

    def ea(self, op, size=1, byte=False):
        """Effective address of a memory operand; post-modifies the
        register (by size words, or 1 for byte pointers)."""
        m = self._MEM.match(op)
        if not m:
            raise SimError(f"memory operand {op}")
        if m.group(1):
            reg, post, n = m.group(1).upper(), m.group(2), m.group(3)
            a = self.r[reg]
            if post == "+" and n:
                self.r[reg] = (a + self.r["N"]) & M24
            elif post == "+":
                self.r[reg] = (a + size) & M24
            elif post == "-":
                self.r[reg] = (a - size) & M24
            return a
        if m.group(4):
            reg, sign, off = m.group(4).upper(), m.group(5), m.group(6)
            if off.upper() == "N":
                # long accesses: N counts longs (hardware-findings 10)
                return (self.r[reg] + s24(self.r["N"]) * size) & M24
            o = _num(off)
            if sign == "-":
                o = -o
            return (self.r[reg] + o) & M24
        return _num(m.group(7)) & M24

    def mem_byte_r(self, ba, signed):
        w = self.xr(ba >> 1)
        b = (w >> 8) if ba & 1 else (w & 0xFF)
        if signed and b & 0x80:
            b -= 0x100
        return b

    def mem_byte_w(self, ba, v):
        w = self.xr(ba >> 1)
        if ba & 1:
            w = w & 0xFF | (v & 0xFF) << 8
        else:
            w = w & 0xFF00 | v & 0xFF
        self.xw(ba >> 1, w)

    # ---- running ----------------------------------------------------------
    def fetch(self, pc):
        hit = self.cache.get(pc)
        if hit:
            return hit
        words = [self.pr(pc + k) for k in range(4)]
        insn = self.dec.decode(pc, words)
        if insn is None:
            raise SimError(f"P:{pc:06x}: can't decode {' '.join(f'{w:04x}' for w in words)}")
        text = insn.text
        mn, _, rest = text.partition(" ")
        hit = (len(insn), mn.lower(), rest.strip(), insn.entry.mnemonic,
               self._cost(mn.lower(), len(insn), rest))
        self.cache[pc] = hit
        return hit

    # Timing model (an estimate): a weighted sum of features of each
    # instruction, plus a cost for a taken conditional branch. The weights
    # were fitted to the EX board (code in flash, docs/simulator.md):
    # 416 cycle counts of the core / mclib / pclib kernels and the bench
    # DSP loops. DSC_SIM_TIMING="key=value,..." overrides some of them;
    # "only:key" counts one feature alone (one cycle each, the rest zero),
    # which is how a fit measures the features of a timed region.
    #   insn / multi   instructions, and those of 2 or more words
    #   linsn / lmulti the same inside a DO loop's body or repeated by REP
    #                  (insn and multi count only the others): loops run
    #                  from the flash cache
    #   words   program words (0: insn and multi describe the length)
    #   call / ret / jump / do   JSR BSR / RTS RTI / BRA JMP / DO, extra
    #   fixed   extra cycles: RTSD 3, BRAD 1, an EFPU instruction its
    #           latency in the EF manual's timing table less one (FSDIV
    #           12, FSSQRT 14, others 1), CRD* 1
    #   mem     X memory operands (each X: in the operands)
    #   taken   a taken conditional branch
    TIMING = {"insn": 1.8, "multi": 0.9, "linsn": 1.0, "lmulti": 0.9, "words": 0,
              "call": 0, "ret": 0.9, "jump": 1.4, "do": 0.3, "fixed": 1, "mem": 0.14,
              "taken": 1.8}
    _env = os.environ.get("DSC_SIM_TIMING", "")
    if _env.startswith("only:"):
        TIMING = {k: 0 for k in TIMING}
        TIMING[_env[5:]] = 1
    elif _env:
        for _kv in _env.split(","):
            _k, _v = _kv.split("=")
            TIMING[_k.strip()] = float(_v)
    _CLASS = {"jsr": "call", "bsr": "call", "rts": "ret", "rti": "ret", "bra": "jump",
              "jmp": "jump", "do": "do"}
    _FIXED = {"rtsd": 3, "brad": 1}
    _FLOW = set(_CLASS) | set(_FIXED)

    @classmethod
    def features(cls, mn, words, ops=""):
        f = {"insn": 1, "mem": ops.upper().count("X:"), "multi": int(words >= 2), "words": words}
        if mn.startswith("fs"):
            f["fixed"] = {"fsdiv": 12, "fssqrt": 14}.get(mn, 1)
        elif mn.startswith("crd"):
            f["fixed"] = 1
        elif mn in cls._FIXED:
            f["fixed"] = cls._FIXED[mn]
        elif mn in cls._CLASS:
            f[cls._CLASS[mn]] = 1
        return f

    @classmethod
    def _cost(cls, mn, words, ops=""):
        """(cost outside loops, cost inside a DO body or REP)"""
        t, f = cls.TIMING, cls.features(mn, words, ops)
        out = sum(t.get(k, 0) * v for k, v in f.items())
        f["linsn"], f["lmulti"] = f.pop("insn"), f.pop("multi")
        return out, sum(t.get(k, 0) * v for k, v in f.items())

    def step(self):
        pc = self.pc
        n, mn, ops, emn, (cost, lcost) = self.fetch(pc)
        self.pc = pc + n
        self.steps += 1
        lp = self.loops
        self.cycles += lcost if lp and lp[-1][0] <= pc < lp[-1][1] else cost
        if self.rep:
            # REP: this instruction runs rep times in all
            count, self.rep = self.rep, 0
            self.cycles += lcost * (count - 1)
            for _ in range(count):
                self.exec(mn, ops, pc, n)
            self.pc = pc + n
        else:
            self.exec(mn, ops, pc, n)
            if mn[0] == "b" and self.pc != pc + n and mn not in self._FLOW:
                self.cycles += self.TIMING["taken"]     # conditional branch taken
        self._loop_end(pc, n)
        if self._pit_on and not self.rep:
            self._pit_tick()

    def _pit_tick(self):
        ctrl = self.x.get(self.PIT0_CTRL, 0)
        period = (self.x.get(self.PIT0_MOD, 0) + 1) << (ctrl >> 3 & 0xF)
        self._pit_cnt += self.cycles - self._pit_last
        self._pit_last = self.cycles
        if self._pit_cnt >= period:
            self._pit_cnt %= period
            ctrl |= 4                           # PRF
            self.x[self.PIT0_CTRL] = ctrl
        if ctrl & 6 == 6:                       # PRF and PRIE: request
            self._interrupt(self.PIT0_VECTOR, self.x.get(self.INTC_IPR10, 0) >> 12 & 3)

    def _interrupt(self, vec, ipr):
        """Take interrupt vec of IPR field ipr (0 off, 1..3 = level 0..2)
        if the SR's mask lets it in: push PC and SR as JSR does, raise the
        mask, note the vector in INTC_CTRL.VAB and run the vector entry's
        JSR / JMP without a second push."""
        if ipr == 0:
            return
        level, mask = ipr - 1, self.sr >> 8 & 3
        if mask == 3 or level < mask:
            return
        ret = self.pc
        self._push(ret & M16)
        self._push(self.sr & ~0x7C00 | (ret >> 16 & 0x1F) << 10)
        self.sr = self.sr & ~0x0300 | min(level + 1, 3) << 8
        ctrl = self.x.get(self.INTC_CTRL, 0)
        self.x[self.INTC_CTRL] = ctrl & ~0x1FC0 | vec << 6
        entry = (self.x.get(self.INTC_VBA, 0) << 8) + 2 * vec
        n, mn, ops, _, (cost, _l) = self.fetch(entry)
        self.cycles += cost
        self.pc = _num(ops) if mn in ("jsr", "jmp") else entry

    def _loop_end(self, pc, n):
        # DO loop: the loop's operand is the address after its body; when
        # the body's last instruction has run, back to the start until LC
        # runs out.
        if self.loops:
            start, end, saved = self.loops[-1]
            if self.pc == end and start <= pc < end:
                if self.lc > 1:
                    self.lc -= 1
                    self.pc = start
                else:
                    self.loops.pop()
                    self.lc = saved
                    if not self.loops:
                        self.sr &= ~LF_

    def run(self, max_steps=50_000_000, stop=None):
        for _ in range(max_steps):
            if stop and stop(self):
                return True
            self.step()
        return False

    # ---- execution ---------------------------------------------------------
    def exec(self, mn, ops, pc, n):
        h = self._disp.get(mn)
        if h is None:
            h = self._handler(mn)
            if h is None:
                raise SimError(f"P:{pc:06x}: {mn} {ops}: not simulated")
            self._disp[mn] = h
        return h(ops)

    def _handler(self, mn):
        """The function that executes mnemonic mn (given the operand text),
        found once per mnemonic and kept in _disp."""
        h = getattr(self, "i_" + mn.replace(".", "_"), None)
        if h is not None:
            return h
        if mn.startswith("fs"):
            return lambda ops: self.efpu(mn, ops)
        if mn.startswith("crd"):
            return lambda ops: self.cordic(mn, ops)
        m = re.fullmatch(r"b(cc|cs|ne|eq|ge|lt|gt|le|hi|ls|nn|nr|hs|lo)", mn)
        if m:
            cc = m.group(1)

            def branch(ops):
                if self.cond(cc):
                    self.pc = _num(ops)
            return branch
        m = re.fullmatch(r"t(cc|cs|ne|eq|ge|lt|gt|le|hi|ls|nn|nr|hs|lo)", mn)
        if m:
            cc = m.group(1)
            return lambda ops: self._tcc(cc, ops)
        return None

    def _split(self, ops):
        # "mac Y1,X0,A  X:(R0)+,Y1 X:(R3)+,X0": core operands, then parallel moves
        parts = re.split(r"\s+", ops.strip()) if ops.strip() else []
        core = parts[0].split(",") if parts else []
        return core, parts[1:]

    def _pmoves(self, moves, size=1):
        """Parallel moves (long ones for size 2: MPY32/MAC32): memory read
        now, registers written by the caller after the ALU result (returns
        the writes)."""
        out = []
        for mv in moves:
            src, dst = mv.split(",")
            if src.upper().startswith("X:"):
                a = self.ea(src, size)
                out.append((dst, self.xr32(a) if size == 2 else self.xr(a)))
            elif size == 2:
                self.xw32(self.ea(dst, 2), self.long_src(src))
            else:
                self.xw(self.ea(dst), self.word_src(src))
        return out

    # data moves
    def i_move_w(self, ops):
        core, rest = self._split(ops)
        if rest:                                # dual read: X:(R0)+,Y0 X:(R3)+,X0
            writes = self._pmoves([",".join(core)] + rest)
            for d, v in writes:
                self.word_dst(d, v)
            return
        src, dst = core
        if src.startswith("#"):
            v = _num(src[1:])
        elif src.upper().startswith("X:"):
            v = self.xr(self.ea(src))
        elif src.upper().startswith("P:"):     # program memory (crt0's .data copy)
            v = self.pr(self.ea("X:" + src[2:]))
        else:
            v = self.word_src(src)
        if dst.upper().startswith("X:"):
            self.xw(self.ea(dst), v)
        else:
            self.word_dst(dst, v)

    def i_moveu_w(self, ops):
        src, dst = ops.split(",")
        if src.startswith("#"):
            v = _num(src[1:])
        elif src.upper().startswith("X:"):
            v = self.xr(self.ea(src))
        else:
            v = self.word_src(src)
        if dst.upper() in self.r:
            self.r[dst.upper()] = v & M16           # zero-extended
        else:
            self.wr(dst, v)

    def i_move_l(self, ops):
        src, dst = ops.split(",")
        if src.startswith("#"):
            v = _num(src[1:])
        elif src.upper().startswith("X:"):
            v = self.xr32(self.ea(src, 2))
        else:
            v = self.long_src(src)
        if dst.upper().startswith("X:"):
            self.xw32(self.ea(dst, 2), v)
        else:
            self.long_dst(dst, v)

    def _bp(self, ops, signed):
        src, dst = ops.split(",")
        if src.upper().startswith("X:"):
            b = self.mem_byte_r(self.ea(src, 1, True), signed)
            self.word_dst(dst, b)
        else:
            v = self.word_src(src) if src.upper() not in ACCS else self.acc[src.upper()] >> 16
            self.mem_byte_w(self.ea(dst, 1, True), v)

    def i_move_bp(self, ops):
        self._bp(ops, True)

    def i_moveu_bp(self, ops):
        self._bp(ops, False)

    def i_tfr(self, ops):
        src, dst = ops.split(",")
        s, d = src.upper(), dst.upper()
        if s in ACCS:
            v = self.acc[s]
        elif s == "Y":
            v = s32(self.rd("Y"))
        else:
            v = s16(self.rd(s)) << 16
        if d in ACCS:
            self.acc[d] = s36(v)
        elif d == "Y":
            self.wr("Y", v & M32)               # an accumulator's A10
        else:
            self.wr(d, v >> 16 if s in ACCS else v)

    def _tcc(self, c, ops):
        src, dst = ops.split(",")
        if self.cond(c):
            s = src.upper()
            self.acc[dst.upper()] = self.acc[s] if s in ACCS else s16(self.rd(s)) << 16

    def i_tfra(self, ops):
        s, d = ops.split(",")
        self.r[d.upper()] = self.r[s.upper()]

    # AGU
    def i_adda(self, ops):
        p = ops.split(",")
        if len(p) == 2:
            s, d = p
            v = _num(s[1:]) if s.startswith("#") else self.r[s.upper()]
            self.r[d.upper()] = (self.r[d.upper()] + v) & M24
        else:
            s, a, d = p
            v = _num(s[1:]) if s.startswith("#") else self.r[s.upper()]
            self.r[d.upper()] = (self.r[a.upper()] + v) & M24

    def i_suba(self, ops):
        s, d = ops.split(",")
        v = _num(s[1:]) if s.startswith("#") else self.r[s.upper()]
        self.r[d.upper()] = (self.r[d.upper()] - v) & M24

    def i_cmpa(self, ops):
        s, d = ops.split(",")
        a, b = self.r[d.upper()], self.r[s.upper()]
        r = a - b
        w = r & M24
        self.cc(0, N=w >> 23 & 1, Z=w == 0, V=(s24(a) - s24(b)) != s24(r), C=a < b)

    def i_asla(self, ops):
        s, d = ops.split(",")
        self.r[d.upper()] = self.r[s.upper()] << 1 & M24

    def i_lsra(self, ops):
        self.r[ops.upper()] >>= 1

    def i_asra(self, ops):
        r = ops.upper()
        self.r[r] = (s24(self.r[r]) >> 1) & M24

    # arithmetic on accumulators / registers
    def _dst_is_acc(self, d):
        return d.upper() in ACCS

    def _src36(self, s):
        s = s.upper()
        if s in ACCS:
            return self.acc[s]
        if s == "Y":
            return s32(self.rd("Y"))
        return s16(self.rd(s)) << 16

    def _addsub(self, ops, sign, carry=False):
        core, rest = self._split(ops)
        writes = self._pmoves(rest)
        src, dst = core
        if self._dst_is_acc(dst):
            a = self.acc[dst.upper()]
            b = self._src36(src)
            if carry:
                b += self.flag(C_) if sign > 0 else self.flag(C_)
            r = a + b if sign > 0 else a - b
            c = ((a & M36) + (b & M36)) >> 36 & 1 if sign > 0 else (a & M36) < (b & M36)
            if carry and sign < 0:
                c = (a & M36) < ((b & M36))
            self.acc[dst.upper()] = s36(r)
            self.cc36(r, v=s36(r) != r, c=c)
        else:                                   # 16-bit destination
            a = s16(self.rd(dst))
            b = s16(self.alu_src(src))
            r = a + b if sign > 0 else a - b
            c = ((a & M16) + (b & M16)) >> 16 & 1 if sign > 0 else (a & M16) < (b & M16)
            self.wr(dst, r)
            self.cc16(r, v=s16(r) != r, c=c)
        for d, v in writes:
            self.word_dst(d, v)

    def i_add(self, ops):
        self._addsub(ops, 1)

    def i_sub(self, ops):
        self._addsub(ops, -1)

    def i_adc(self, ops):
        s, d = ops.split(",")
        a, b = self.acc[d.upper()], s32(self.rd("Y")) + self.flag(C_)
        r = a + b
        self.acc[d.upper()] = s36(r)
        self.cc36(r, v=s36(r) != r, c=((a & M36) + (b & M36)) >> 36 & 1)

    def i_sbc(self, ops):
        s, d = ops.split(",")
        a, b = self.acc[d.upper()], s32(self.rd("Y")) + self.flag(C_)
        r = a - b
        self.acc[d.upper()] = s36(r)
        self.cc36(r, v=s36(r) != r, c=(a & M36) < (b & M36))

    def _addw(self, ops, sign):
        s, d = ops.split(",")
        if s.startswith("#"):
            b = s16(_num(s[1:]))
        elif s.upper().startswith("X:"):
            b = s16(self.xr(self.ea(s)))
        else:
            b = s16(self.alu_src(s))
        if self._dst_is_acc(d):
            a = self.acc[d.upper()]
            r = a + (b << 16) if sign > 0 else a - (b << 16)
            self.acc[d.upper()] = s36(r)
            self.cc36(r, v=s36(r) != r, c=((a & M36) + ((b << 16) & M36)) >> 36 & 1 if sign > 0 else (a & M36) < ((b << 16) & M36))
        else:
            a = s16(self.rd(d))
            r = a + b if sign > 0 else a - b
            self.wr(d, r)
            self.cc16(r, v=s16(r) != r, c=((a & M16) + (b & M16)) >> 16 & 1 if sign > 0 else (a & M16) < (b & M16))

    def i_add_w(self, ops):
        self._addw(ops, 1)

    def i_sub_w(self, ops):
        self._addw(ops, -1)

    def i_add_l(self, ops):
        s, d = ops.split(",")
        b = s16(_num(s[1:])) if s.startswith("#") else s32(self.alu_src32(s))
        a = s32(self.acc[d.upper()])
        r = a + b
        self.acc[d.upper()] = s32(r)
        self.cc32(r, v=s32(r) != r, c=((a & M32) + (b & M32)) >> 32 & 1)

    def i_sub_l(self, ops):
        s, d = ops.split(",")
        b = s16(_num(s[1:])) if s.startswith("#") else s32(self.alu_src32(s))
        a = s32(self.acc[d.upper()])
        r = a - b
        self.acc[d.upper()] = s32(r)
        self.cc32(r, v=s32(r) != r, c=(a & M32) < (b & M32))

    def _incdec_w(self, ops, k):
        d = ops
        if d.upper().startswith("X:"):
            a = self.ea(d)
            v = s16(self.xr(a))
            r = v + k
            self.xw(a, r)
            self.cc16(r, v=s16(r) != r, c=(v & M16) + (k & M16) > M16 if k > 0 else (v & M16) < 1)
        elif self._dst_is_acc(d):
            a = self.acc[d.upper()]
            r = a + (k << 16)
            self.acc[d.upper()] = s36(r)
            self.cc36(r, v=s36(r) != r, c=((a & M36) + ((k << 16) & M36)) >> 36 & 1 if k > 0 else (a & M36) < (1 << 16))
        else:
            v = s16(self.rd(d))
            r = v + k
            self.wr(d, r)
            self.cc16(r, v=s16(r) != r, c=(v & M16) + 1 > M16 if k > 0 else (v & M16) < 1)

    def i_inc_w(self, ops):
        self._incdec_w(ops, 1)

    def i_dec_w(self, ops):
        self._incdec_w(ops, -1)

    def i_inc_l(self, ops):
        a = s32(self.acc[ops.upper()])
        r = a + 1
        self.acc[ops.upper()] = s32(r)
        self.cc32(r, v=s32(r) != r, c=(a & M32) == M32)

    def i_dec_l(self, ops):
        a = s32(self.acc[ops.upper()])
        r = a - 1
        self.acc[ops.upper()] = s32(r)
        self.cc32(r, v=s32(r) != r, c=(a & M32) == 0)

    def i_neg(self, ops):
        d = ops.upper()
        if d in ACCS:
            a = self.acc[d]
            r = -a
            self.acc[d] = s36(r)
            self.cc36(r, v=s36(r) != r, c=a != 0)
        else:
            a = s16(self.rd(d))
            r = -a
            self.wr(d, r)
            self.cc16(r, v=s16(r) != r, c=a != 0)

    def i_abs(self, ops):
        d = ops.upper()
        a = self.acc[d]
        r = abs(a)
        self.acc[d] = s36(r)
        self.cc36(r, v=s36(r) != r)

    def i_clr(self, ops):
        self.acc[ops.upper()] = 0
        self.cc(0, N=0, Z=1, V=0, E=0, U=1)

    def i_clr_w(self, ops):
        if ops.upper().startswith("X:"):
            self.xw(self.ea(ops), 0)
        else:
            self.wr(ops, 0)

    def _cmp(self, a, b, bits):
        r = a - b
        if bits == 36:
            c = (a & M36) < (b & M36)
            self.cc36(r, v=s36(r) != r, c=c)
        elif bits == 32:
            self.cc32(r, v=s32(r) != r, c=(a & M32) < (b & M32))
        else:
            self.cc16(r, v=s16(r) != r, c=(a & M16) < (b & M16))

    def i_cmp(self, ops):
        s, d = ops.split(",")
        if self._dst_is_acc(d):
            self._cmp(self.acc[d.upper()], self._src36(s), 36)
        else:
            self._cmp(s16(self.rd(d)), s16(self.alu_src(s)), 16)

    def i_cmp_w(self, ops):
        s, d = ops.split(",")
        if s.startswith("#"):
            b = s16(_num(s[1:]))
        elif s.upper().startswith("X:"):
            b = s16(self.xr(self.ea(s)))
        else:
            b = s16(self.alu_src(s))
        a = s16(self.alu_src(d)) if self._dst_is_acc(d) else s16(self.rd(d))
        self._cmp(a, b, 16)

    def i_cmp_l(self, ops):
        s, d = ops.split(",")
        b = s16(_num(s[1:])) if s.startswith("#") else s32(self.alu_src32(s))
        self._cmp(s32(self.acc[d.upper()]), b, 32)

    def i_tst(self, ops):
        a = self.acc[ops.upper()]
        self.cc36(a, v=0, c=0)

    def i_tst_l(self, ops):
        a = s32(self.acc[ops.upper()])
        self.cc32(a, v=0, c=0)

    def i_tst_w(self, ops):
        d = ops.upper()
        if d.startswith("X:"):
            v = self.xr(self.ea(ops))
        elif d in ACCS:
            v = self.alu_src(d)
        else:
            v = self.rd(d)
        self.cc16(v, v=0, c=0)

    # logic
    def _logic_w(self, ops, f):
        s, d = ops.split(",")
        r = f(self.alu_src(s), self.rd(d) if not self._dst_is_acc(d) else self.rd(d.upper() + "1"))
        if self._dst_is_acc(d):
            self.wr(d.upper() + "1", r)
        else:
            self.wr(d, r)
        self.cc16(r, v=0)

    def i_and_w(self, ops):
        self._logic_w(ops, lambda a, b: a & b)

    def i_or_w(self, ops):
        self._logic_w(ops, lambda a, b: a | b)

    def i_eor_w(self, ops):
        self._logic_w(ops, lambda a, b: a ^ b)

    def _logic_l(self, ops, f):
        s, d = ops.split(",")
        r = f(self.acc[s.upper()] & M32, self.acc[d.upper()] & M32) & M32
        a = self.acc[d.upper()] & M36
        self.acc[d.upper()] = s36(a & ~M32 | r)
        self.cc32(r, v=0)

    def i_and_l(self, ops):
        self._logic_l(ops, lambda a, b: a & b)

    def i_or_l(self, ops):
        self._logic_l(ops, lambda a, b: a | b)

    def i_eor_l(self, ops):
        self._logic_l(ops, lambda a, b: a ^ b)

    def i_not_w(self, ops):
        d = ops.upper()
        if d in ACCS:                           # bits 31-16 only
            r = ~self.alu_src(d) & M16
            self.wr(d + "1", r)
        else:
            r = ~self.rd(d) & M16
            self.wr(d, r)
        self.cc16(r, v=0)

    # shifts
    def i_asl(self, ops):
        d = ops.upper()
        a = self.acc[d]
        r = a << 1
        self.acc[d] = s36(r)
        self.cc36(r, v=((a ^ r) >> 35) & 1, c=(a & M36) >> 35 & 1)

    def i_asr(self, ops):
        d = ops.upper()
        a = self.acc[d]
        self.acc[d] = a >> 1
        self.cc36(a >> 1, v=0, c=a & 1)

    def i_asl16(self, ops):
        s, d = ops.split(",")
        self.acc[d.upper()] = s36(self._src36(s) << 16)

    def i_asr16(self, ops):
        s, d = ops.split(",")
        self.acc[d.upper()] = self._src36(s) >> 16

    def i_lsr16(self, ops):
        s, d = ops.split(",")
        self.acc[d.upper()] = (self._src36(s) & M36) >> 16

    def _sh_count(self, s):
        return _num(s[1:]) if s.startswith("#") else self.alu_src(s)

    def _shift_l(self, ops, kind):
        s, d = ops.split(",")
        n = self._sh_count(s)
        dd = d.upper()
        if dd in ACCS:
            v = self.acc[dd] & M32
            if kind == "asll":
                r = (v << (n & 31)) & M32
                res = s32(r)
            elif kind == "asrr":
                res = s32(v) >> (n & 31) if n < 32 else (s32(v) >> 31)
            else:
                res = v >> (n & 31) if n < 32 else 0
            self.acc[dd] = s36(res) if kind != "lsrr" else res
            self.cc32(res, ze=True)
            if kind == "asll":
                self.cc(0, N=(res >> 31) & 1)
        else:
            v = self.rd(dd) & M16
            if kind == "asll":
                r = (v << (n & 15)) & M16
            elif kind == "asrr":
                r = (s16(v) >> (n & 15)) & M16
            else:
                r = v >> (n & 15)
            self.wr(dd, r)
            self.cc16(r)

    def i_asll_l(self, ops):
        self._shift_l(ops, "asll")

    def i_asrr_l(self, ops):
        self._shift_l(ops, "asrr")

    def i_lsrr_l(self, ops):
        self._shift_l(ops, "lsrr")

    def _shift_w(self, ops, kind):
        # S,D (shift D by S) or S1,S2,D (shift S1 by S2 into D); the count
        # is the low 4 bits; an accumulator destination gets the result in
        # its MSP, LSP cleared, extended from bit 31 (zero for LSRR)
        p = ops.split(",")
        if len(p) == 2:
            cnt, src, dst = p[0], p[1], p[1]
        else:
            src, cnt, dst = p
        n = self._sh_count(cnt) & 15
        v = self.alu_src(src) if not src.startswith("#") else _num(src[1:])
        if kind == "asll":
            r = (v << n) & M16
        elif kind == "asrr":
            r = (s16(v) >> n) & M16
        else:
            r = v >> n
        dd = dst.upper()
        if dd in ACCS:
            self.acc[dd] = r << 16 if kind == "lsrr" else s16(r) << 16
        else:
            self.wr(dd, r)
        self.cc16(r)

    def i_asll_w(self, ops):
        self._shift_w(ops, "asll")

    def i_asrr_w(self, ops):
        self._shift_w(ops, "asrr")

    def i_lsrr_w(self, ops):
        self._shift_w(ops, "lsrr")

    def i_lsl_w(self, ops):
        v = self.rd(ops) & M16
        r = v << 1 & M16
        self.wr(ops, r)
        self.cc16(r, v=0, c=v >> 15 & 1)

    def i_lsr_w(self, ops):
        v = self.rd(ops) & M16
        self.wr(ops, v >> 1)
        self.cc16(v >> 1, v=0, c=v & 1)

    # extension / saturation / normalisation
    def i_sxt_l(self, ops):
        s, d = ops.split(",")
        self.acc[d.upper()] = s32(self.acc[s.upper()])

    def i_sxt_b(self, ops):
        s, d = ops.split(",")
        sv = s.upper()
        if d.upper() in ACCS:
            v = self.acc[sv] >> 16 if sv in ACCS else s16(self.rd(sv))
            b = v & 0xFF
            self.acc[d.upper()] = ((b - 0x100) if b & 0x80 else b) << 16
        else:
            v = self.alu_src(sv) if sv in ACCS else self.rd(sv)
            b = v & 0xFF
            self.wr(d, (b - 0x100) if b & 0x80 else b)

    def i_zxt_b(self, ops):
        s, d = ops.split(",")
        sv = s.upper()
        v = (self.acc[sv] >> 16 if sv in ACCS else self.rd(sv)) & 0xFF
        if d.upper() in ACCS:
            self.acc[d.upper()] = v << 16
        else:
            self.wr(d, v)

    def i_sat(self, ops):
        s, d = ops.split(",")
        a = self.acc[s.upper()]
        if d.upper() in ACCS:
            v = max(-(1 << 31), min((1 << 31) - 1, a))
            self.acc[d.upper()] = v
        else:
            self.wr(d, self.word_src(s))

    def i_clb(self, ops):
        # leading sign bits minus one of A10 (extension ignored), or of a
        # 16-bit register as the top half of a 32-bit value (0 gives 31;
        # hardware-findings 12)
        s, d = ops.split(",")
        v = self.acc[s.upper()] & M32 if s.upper() in ACCS else (self.rd(s) & M16) << 16
        sign = v >> 31 & 1
        k = 0
        for i in range(30, -1, -1):
            if (v >> i & 1) == sign:
                k += 1
            else:
                break
        self.wr(d, k)
        self.cc16(k, v=0)

    # bit manipulation
    def _bf(self, ops, op):
        mask_s, dst = ops.split(",", 1)
        mask = _num(mask_s[1:])
        if dst.upper().startswith("X:"):
            a = self.ea(dst)
            v = self.xr(a)
            wb = lambda r: self.xw(a, r)
        else:
            d = dst.upper()
            v = self.alu_src(d) if d in ACCS else self.rd(d)
            wb = (lambda r: self.word_dst(d, r)) if d in ACCS else (lambda r: self.wr(d, r))
        if op in ("tsth", "set", "clr", "chg"):
            c = (v & mask) == mask
        else:
            c = (v & mask) == 0
        if op == "set":
            wb(v | mask)
        elif op == "clr":
            wb(v & ~mask)
        elif op == "chg":
            wb(v ^ mask)
        if not (dst.upper() == "SR" and op in ("set", "clr", "chg")):
            self.cc(0, C=c)

    def i_bfset(self, ops):
        self._bf(ops, "set")

    def i_bfclr(self, ops):
        self._bf(ops, "clr")

    def i_bfchg(self, ops):
        self._bf(ops, "chg")

    def i_bftsth(self, ops):
        self._bf(ops, "tsth")

    def i_bftstl(self, ops):
        self._bf(ops, "tstl")

    def i_brclr(self, ops):
        p = ops.split(",")
        mask, dst, tgt = _num(p[0][1:]), ",".join(p[1:-1]), p[-1]
        v = self.xr(self.ea(dst)) if dst.upper().startswith("X:") else self.rd(dst)
        c = (v & mask & 0xFF) == 0
        self.cc(0, C=c)
        if c:
            self.pc = _num(tgt)

    def i_brset(self, ops):
        p = ops.split(",")
        mask, dst, tgt = _num(p[0][1:]), ",".join(p[1:-1]), p[-1]
        v = self.xr(self.ea(dst)) if dst.upper().startswith("X:") else self.rd(dst)
        c = (v & mask & 0xFF) == (mask & 0xFF)
        self.cc(0, C=c)
        if c:
            self.pc = _num(tgt)

    # multiply
    def _ms(self, s):
        neg = s.startswith("-")
        r = s.lstrip("-").upper()
        v = s16(self.alu_src(r) if r in ACCS else self.rd(r))
        return (-v if neg else v)

    def _mul(self, ops, acc, rnd=False):
        core, rest = self._split(ops)
        writes = self._pmoves(rest)
        s1, s2, d = core
        p = 2 * self._ms(s1) * self._ms(s2)
        if s1.startswith("-") and not s2.startswith("-"):
            pass
        dd = d.upper()
        r = (self.acc[dd] if acc else 0) + p
        if rnd:
            r = self._round(r)
        self.acc[dd] = s36(r)
        self.cc36(r, v=s36(r) != r if acc else 0)
        for dst, v in writes:
            self.word_dst(dst, v)

    def _round(self, r):
        if self.omr & 0x20:                     # R: two's-complement rounding
            return (r + 0x8000) & ~M16
        lo = r & M16
        r2 = (r + 0x8000) & ~M16
        if lo == 0x8000 and not (r2 >> 16) & 1 == 0:
            pass
        if lo == 0x8000:                        # convergent: round to even
            r2 = r & ~M16
            if (r >> 16) & 1:
                r2 += 0x10000
        return r2

    def i_mpy(self, ops):
        self._mul(ops, False)

    def i_mac(self, ops):
        self._mul(ops, True)

    def i_mpyr(self, ops):
        self._mul(ops, False, True)

    def i_macr(self, ops):
        self._mul(ops, True, True)

    def i_mpysu(self, ops):
        s1, s2, d = ops.split(",")
        a = s16(self.rd(s1))
        b = self.rd(s2) & M16
        r = 2 * a * b
        self.acc[d.upper()] = s36(r) if d.upper() in ACCS else 0
        if d.upper() not in ACCS:
            self.wr(d, r >> 16)
        self.cc36(r, v=0)

    def i_impy_w(self, ops):
        s1, s2, d = ops.split(",")
        p = s16(self.alu_src(s1) if s1.upper() in ACCS else self.rd(s1)) * s16(self.rd(s2))
        if d.upper() in ACCS:                   # FF1 = product, FF2 sign, FF0 kept
            a = self.acc[d.upper()]
            self.acc[d.upper()] = s16(p) << 16 | a & M16
        else:
            self.wr(d, p)
        self.cc(0, N=(p >> 15) & 1, Z=(p & M16) == 0, V=s16(p) != p)

    def i_impy_l(self, ops):
        s1, s2, d = ops.split(",")
        p = s16(self.alu_src(s1)) * s16(self.alu_src(s2))
        if d.upper() == "Y":
            self.wr("Y", p & M32)
        else:
            self.acc[d.upper()] = p
        self.cc36(p, v=0)

    def i_imac_l(self, ops):
        s1, s2, d = ops.split(",")
        p = s16(self.alu_src(s1)) * s16(self.alu_src(s2))
        r = self.acc[d.upper()] + p
        self.acc[d.upper()] = s36(r)
        self.cc36(r, v=s36(r) != r)

    def i_impyuu(self, ops):
        s1, s2, d = ops.split(",")
        p = (self.rd(s1) & M16) * (self.rd(s2) & M16)
        self.acc[d.upper()] = p
        self.cc36(p, v=0)

    def _x32(self, s):
        s = s.upper()
        return s32(self.rd("Y")) if s == "Y" else s32(self.acc[s])

    def i_impy32(self, ops):
        s1, s2, d = ops.split(",")
        p = s32(self._x32(s1) * self._x32(s2))
        self.long_dst(d, p)
        self.cc32(p, v=0)

    def i_imac32(self, ops):
        s1, s2, d = ops.split(",")
        r = s32(self._x32(s1) * self._x32(s2) + self._x32(d))
        self.long_dst(d, r)
        self.cc32(r)

    def _impy64(self, ops, unsigned):
        s1, s2, d = ops.split(",")
        hi, lo = d.split(":")
        a, b = self._x32(s1), self._x32(s2)
        if unsigned:
            a, b = a & M32, b & M32
        p = a * b
        self.long_dst(hi, p >> 32)
        self.wr(lo, p & M32)
        if not unsigned:
            self.cc32(p >> 32, v=0)

    def i_impy64(self, ops):
        self._impy64(ops, False)

    def i_impy64uu(self, ops):
        self._impy64(ops, True)

    def _frac32(self, ops, acc):
        core, rest = self._split(ops)
        writes = self._pmoves(rest, 2)
        s1, s2, d = core
        p = self._x32(s1) * self._x32(s2)       # Q62
        if self.omr & 0x20:
            r = (p + (1 << 30)) >> 31
        else:
            q, rem = divmod(p, 1 << 31)
            r = q + (1 if rem > (1 << 30) or (rem == (1 << 30) and q & 1) else 0)
        if acc:
            r += self.acc[d.upper()] if d.upper() in ACCS else self._x32(d)
        self.long_dst(d, r) if d.upper() == "Y" else self.acc.__setitem__(d.upper(), s36(r))
        self.cc36(r, v=0)
        for dst, v in writes:
            if dst.upper() in ACCS or dst.upper() == "Y":
                self.long_dst(dst, v)
            else:
                self.word_dst(dst, v)

    def i_mpy32(self, ops):
        self._frac32(ops, False)

    def i_mac32(self, ops):
        self._frac32(ops, True)

    def i_mpy64(self, ops):
        s1, s2, d = ops.split(",")
        p = 2 * self._x32(s1) * self._x32(s2)
        self.acc[d.upper()] = s36(p >> 32)
        self.wr("Y", p & M32)
        self.cc36(p >> 32, v=0)

    def i_div(self, ops):
        s, d = ops.split(",")
        dd = d.upper()
        dv = s16(self.rd(s))
        a = self.acc[dd] & M36
        c_in = self.flag(C_)
        sign_d = a >> 35 & 1
        x = (a << 1 | c_in) & M36
        hi = s36(x) >> 16
        if sign_d ^ (dv < 0 and 1 or 0):
            hi += dv
        else:
            hi -= dv
        r = (hi << 16 | x & M16) & M36
        self.acc[dd] = s36(r)
        c = 0 if (r >> 35) & 1 else 1
        v = (a >> 35 & 1) != (x >> 35 & 1)
        self.cc(0, C=c, V=v)
        if v:
            self.sr |= L_

    # control
    def i_bra(self, ops):
        self.pc = _num(ops)

    def i_jmp(self, ops):
        o = ops.strip()
        self.pc = self.r[o[1:-1].upper()] if o.startswith("(") else _num(o)

    def _push(self, v):
        self.r["SP"] = (self.r["SP"] + 1) & M24
        self.xw(self.r["SP"], v)

    def _pop(self):
        v = self.xr(self.r["SP"])
        self.r["SP"] = (self.r["SP"] - 1) & M24
        return v

    def _call(self, target):
        ret = self.pc
        self._push(ret & M16)
        self._push(self.sr & ~0x7C00 | (ret >> 16 & 0x1F) << 10)
        self.pc = target

    def i_jsr(self, ops):
        o = ops.strip()
        self._call(self.r[o[1:-1].upper()] if o.startswith("(") else _num(o))

    def i_bsr(self, ops):
        self._call(_num(ops))

    def _ret(self):
        sr = self._pop()
        lo = self._pop()
        return lo | (sr >> 10 & 0x1F) << 16

    def i_rts(self, ops):
        self.pc = self._ret()

    def i_rti(self, ops):
        sr = self._pop()
        lo = self._pop()
        self.sr = sr
        self.pc = lo | (sr >> 10 & 0x1F) << 16

    def _delayed(self, words, target):
        # run the delay-slot instructions (words program words after this)
        end = self.pc + words
        while self.pc < end:
            pc = self.pc
            n, mn, ops, _, (cost, _l) = self.fetch(pc)
            self.pc = pc + n
            self.cycles += cost
            self.exec(mn, ops, pc, n)
        self.pc = target

    def i_rtsd(self, ops):
        t = self._ret()
        self._delayed(3, t)

    def i_brad(self, ops):
        self._delayed(2, _num(ops))

    def i_nop(self, ops):
        pass

    def i_debughlt(self, ops):
        raise Halt()

    def i_rep(self, ops):
        o = ops.strip()
        self.rep = _num(o[1:]) if o.startswith("#") else self.rd(o) & M16
        if self.rep == 0:
            # skip the next instruction
            n, *_ = self.fetch(self.pc)
            self.pc += n

    def i_do(self, ops):
        cnt_s, end_s = ops.split(",")
        cnt = (_num(cnt_s[1:]) if cnt_s.startswith("#") else self.rd(cnt_s)) & M16
        end = _num(end_s)
        if cnt == 0:
            self.pc = end                       # LC = 0: the body is skipped
            return
        self.loops.append((self.pc, end, self.lc))
        self.lc = cnt
        self.sr |= LF_

    # ---- EFPU (DSP56800EF) ----------------------------------------------
    def efpu(self, mn, ops):
        import efpu
        efpu.execute(self, mn, ops)

    def cordic(self, mn, ops):
        import cordic
        cordic.execute(self, mn, ops)
