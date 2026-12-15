"""The board's debug probe (tools/dsc-probe's Probe) played by the
instruction-set simulator, so dsc-gdb can debug a program without a board,
and DSP56800EF code at all (dsc-gdb --sim [--cpu=56800ef]).

It implements the calls dsc-gdb makes: halt / go / step, core registers
by the probe's numbers, X and P memory, reset, flashing, and the EOnCE
breakpoint unit as dsc-gdb programs it (two fetch comparators, or one
data-access comparator). Its behaviour follows what the board showed:
a fetch breakpoint stops the core right after the instruction at the
address has run, a data watch one instruction after the accessing one,
DEBUGHLT with the PC after it. Register numbers 80..87 are F0..F7 and 88
the FPCSR (the compiler's DWARF numbers), on the EF only.

"go" lets the program run: each call to halted() simulates up to
`chunk` more instructions, so dsc-gdb's polling (its timeout, Ctrl-C)
works as with the board. Peripherals are plain memory except PIT0 and
its interrupt (docs/simulator.md).
"""
import sim56800

CMD_HALT, CMD_GO, CMD_STEP = 0x20, 0x21, 0x22
RESET_TO_DEBUG, RESET_TO_NORMAL = 0, 1
REG_OSR, REG_OB0CR, REG_OB0AR1, REG_OB0AR2 = 41, 52, 53, 54
OSR_DEBUG = 0x0030
FETCH_HALT, FETCH2_HALT = 0xC00000, 0xC00200
DATA_READ, DATA_WRITE = 1 << 20, 1 << 21
REG_F0, REG_FPCSR = 80, 88

# dsc-probe's register numbering
REGS = ("x0 y0 y1 a0 a1 a2 b0 b1 b2 c0 c1 c2 d0 d1 d2 omr sr la la2 lc lc2 "
        "hws0 hws1 sp n3 m01 n r0 r1 r2 r3 r4 r5 shm01 shn shr0 shr1 pc").split()


class SimProbeError(Exception):
    pass


class _CPU(sim56800.CPU):
    """The simulator with a hook on X data accesses (for watchpoints)."""
    watch = None            # X word address, or None
    hooked = True           # off while the debugger itself reads and writes
    hit = False

    def xr(self, a):
        if self.watch is not None and self.hooked and self.watch_kind & DATA_READ and \
                a & 0xFFFFFF == self.watch:
            self.hit = True
        return super().xr(a)

    def xw(self, a, v):
        if self.watch is not None and self.hooked and self.watch_kind & DATA_WRITE and \
                a & 0xFFFFFF == self.watch:
            self.hit = True
        super().xw(a, v)


class SimProbe:
    def __init__(self, image, cpu="56800ex", chunk=200_000):
        self.image = list(image)
        self.cpu = cpu
        self.chunk = chunk
        self.running = False
        self.ob0cr = self.ar1 = self.ar2 = 0
        self.c = None
        self._new_cpu({})
        self.is_halted = True
        self.stop_reason = None

    def _new_cpu(self, xmem):
        self.c = _CPU(self.image, cpu=self.cpu)
        self.c.x = dict(xmem)               # RAM survives a reset
        self._apply_watch()

    def _apply_watch(self):
        kind = self.ob0cr & (DATA_READ | DATA_WRITE)
        self.c.watch = self.ar1 if kind and self.ob0cr not in (FETCH_HALT, FETCH2_HALT) else None
        self.c.watch_kind = kind

    def _fetch_bps(self):
        if self.ob0cr == FETCH_HALT:
            return {self.ar1}
        if self.ob0cr == FETCH2_HALT:
            return {self.ar1, self.ar2}
        return set()

    # ---- the probe's calls ----------------------------------------------
    def init(self):
        pass

    def close(self):
        pass

    def halted(self):
        if self.running:
            self._run_chunk()
        return self.is_halted

    def cmd(self, packet):
        op = packet[0]
        if op == CMD_HALT:
            self.running = False
            self.is_halted = True
        elif op == CMD_STEP:
            self._step()
            self.is_halted = True
        elif op == CMD_GO:
            self._run()
        else:
            raise SimProbeError(f"probe command {op:#x} not simulated")
        return [0]

    def _step(self):
        """One instruction; True if the core halts by itself (DEBUGHLT)."""
        try:
            self.c.step()
        except sim56800.Halt:
            self.stop_reason = "debughlt"
            return True
        return False

    def _run(self):
        self.c.hit = False
        self.is_halted = False
        self.running = True
        self._run_chunk()

    def _run_chunk(self):
        bps = self._fetch_bps()
        for _ in range(self.chunk):
            at_bp = self.c.pc in bps
            if self._step():
                break
            if at_bp:
                self.stop_reason = "breakpoint"
                break
            if self.c.hit:
                # the core stops one instruction after the accessing one
                self.c.hit = False
                self._step()
                self.stop_reason = "watchpoint"
                break
        else:
            return                          # still running
        self.running = False
        self.is_halted = True

    def read_reg(self, n):
        c = self.c
        if n == REG_OSR:
            return OSR_DEBUG if self.is_halted else 0
        if n == REG_OB0CR:
            return self.ob0cr
        if n == REG_OB0AR1:
            return self.ar1
        if n == REG_OB0AR2:
            return self.ar2
        if REG_F0 <= n < REG_F0 + 8 or n == REG_FPCSR:
            if self.cpu != "56800ef":
                raise SimProbeError("F registers: only with --cpu=56800ef")
            return c.fpcsr if n == REG_FPCSR else c.f[n - REG_F0]
        if not 0 <= n < len(REGS):
            raise SimProbeError(f"register {n} not simulated")
        name = REGS[n]
        if name == "pc":
            return c.pc
        if name in ("hws0", "hws1"):
            k = 1 if name == "hws0" else 2
            return c.hws[-k] if len(c.hws) >= k else 0
        if name in ("la2", "lc2", "shm01", "shn", "shr0", "shr1"):
            return 0
        return c.rd(name)

    def write_reg(self, n, v):
        c = self.c
        if n == REG_OB0CR:
            self.ob0cr = v
            self._apply_watch()
        elif n == REG_OB0AR1:
            self.ar1 = v & 0xFFFFFF
            self._apply_watch()
        elif n == REG_OB0AR2:
            self.ar2 = v & 0xFFFFFF
        elif REG_F0 <= n < REG_F0 + 8 or n == REG_FPCSR:
            if self.cpu != "56800ef":
                raise SimProbeError("F registers: only with --cpu=56800ef")
            if n == REG_FPCSR:
                c.fpcsr = v & 0xFFFFFFFF
            else:
                c.f[n - REG_F0] = v & 0xFFFFFFFF
        elif 0 <= n < len(REGS):
            name = REGS[n]
            if name == "pc":
                c.pc = v & 0xFFFFFF
            elif name in ("hws0", "hws1", "la2", "lc2", "shm01", "shn", "shr0", "shr1"):
                pass
            else:
                c.wr(name, v)
        else:
            raise SimProbeError(f"register {n} not simulated")

    def read_words(self, space, addr, n):
        c = self.c
        c.hooked = False
        try:
            if space == "p":
                return [c.pr(addr + i) for i in range(n)]
            return [c.xr(addr + i) for i in range(n)]
        finally:
            c.hooked = True

    def write_words(self, space, addr, words):
        c = self.c
        if space == "p":
            self._program(addr, words)
            return
        c.hooked = False
        try:
            for i, w in enumerate(words):
                c.xw(addr + i, w)
        finally:
            c.hooked = True

    def _program(self, addr, words):
        end = addr + len(words)
        if end > len(self.image):
            self.image += [0xFFFF] * (end - len(self.image))
        self.image[addr:end] = [w & 0xFFFF for w in words]
        self.c.p = list(self.image)
        self.c.cache = {}

    def reset(self, mode):
        self._new_cpu(self.c.x)
        self.running = False
        self.is_halted = True
        if mode == RESET_TO_NORMAL:
            self._run()

    def hw_reset(self):
        self.reset(RESET_TO_NORMAL)

    def hw_reset_halt(self, tries=8):
        self.reset(RESET_TO_DEBUG)

    # flashing (dsc-probe's flash agent)
    def agent_start(self):
        pass

    def agent_program(self, addr, words, progress=None):
        self._program(addr, words)
        return len(words)

    def agent_verify(self, addr, words):
        return self.image[addr:addr + len(words)] == [w & 0xFFFF for w in words]
