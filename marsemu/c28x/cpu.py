"""The C28x CPU: registers, word-addressed memory, interrupts and the run loop.

Memory is one array of 2^22 16-bit words.  Each 64-word page has a type:
plain RAM, memory-mapped I/O (dispatched to a peripheral), read-only (flash,
OTP, boot ROM; writes go to ``rom_write`` if set) or RAM that holds decoded
code (a write drops the decoded instructions there, for code copied to RAM).
"""
from __future__ import annotations

import logging
from array import array
from typing import Callable, Dict, List, Optional

from .isa import M16, M22, M32, REPEATABLE, Insn, Unimplemented, disasm, match, render
from .semantics import build
from .timing import CYCLES, ILLEGAL, INTERRUPT, INTERRUPT_PIE, PLAIN, Load, Pipeline, timing

log = logging.getLogger("emu.c28x")

PAGE_SHIFT = 6
RAM, IO, ROM, CODE = 0, 1, 2, 3
#: vector numbers (SPRU430F table 3-1)
V_RESET, V_INT1, V_DLOGINT, V_RTOSINT, V_NMI, V_ILLEGAL = 0, 1, 15, 16, 18, 19


class CpuFault(Exception):
    pass


class C28x:
    """Register file and execution of a C28x core (OBJMODE=1, AMODE=0)."""

    def __init__(self, clock):
        self.clock = clock
        self.mem = array("H", bytes(2 << 22))
        self.ptype = bytearray(1 << (22 - PAGE_SHIFT))
        self.io: Dict[int, object] = {}            # page -> peripheral (read16/write16 by address)
        self.icache: Dict[int, Insn] = {}
        #: write to a ROM page: fn(addr, value) (flash programming); None = ignored
        self.rom_write: Optional[Callable[[int, int], None]] = None
        #: vector fetch for interrupt k: fn(k) -> handler address (the PIE); None = vector table at 0xD00
        self.vector_hook: Optional[Callable[[int], int]] = None
        #: whether the vectors come from the PIE now
        self.pie_on: Optional[Callable[[], int]] = None
        #: called when the CPU acknowledges interrupt k (the PIE clears and re-raises lines)
        self.ack_hook: Optional[Callable[[int], None]] = None
        self.code_hooks: Dict[int, Callable] = {}
        #: IACK #16bit: fn(value) (starts CLA tasks)
        self.iack_hook: Optional[Callable[[int], None]] = None
        #: (first word, end, distance): memory seen at a second address
        self.mirrors: tuple = ()
        #: strict mode: whether there is code to fetch at an address; an illegal instruction: fn(pc, word)
        self.fetchable: Optional[Callable[[int], bool]] = None
        self.on_illegal: Optional[Callable[[int, int], None]] = None
        self.trace: Optional[Callable[[int, str], None]] = None
        self.insn_count = 0
        self._io_list: Optional[list] = None
        self._core = None
        #: what holds up the instructions, and how long the interrupt handlers take
        self.pipe = Pipeline(self)
        self.handler_load = Load(clock)
        self.reset()

    # ------------------------------------------------------------------ state
    def reset(self):
        self.acc = self.p = self.xt = 0
        self.xar = [0] * 8
        self.pc = 0x3FFFC0
        self.rpc = 0
        self.sp = 0x400
        self.dp = 0
        self.sxm = self.ovm = self.tc = self.c = self.z = self.n = self.v = 0
        self.pm = 0
        self.ovc = 0
        self.intm = 1
        self.dbgm = 1
        self.page0 = 0
        self.vmap = 1
        self.spa = 0
        self.loop = 0
        self.eallow = 0
        self.idlestat = 0
        self.amode = 0
        self.objmode = 0
        self.m0m1map = 1
        self.xf = 0
        self.arp = 0
        self.ier = self.ifr = self.dbgier = 0
        self.dbgstat = 0
        self.rptc = 0
        self.rpt_pending = False
        self.rpt_i = 0
        self.rpt_last = True
        self.bio = 0
        self.idle_wait = False
        #: the CLA is the one that reads and writes; a half of a 32-bit access
        self.in_cla = 0
        self.w32 = 0
        self.halted: Optional[str] = None
        #: a fast-forwarded delay loop: the CPU waits at ``wait_pc`` for
        #: ``wait_left`` cycles (interrupts still run meanwhile)
        self.wait_pc = -1
        self.wait_left = 0
        self._pipe_reset()

    def _pipe_reset(self) -> None:
        self.pipe.reset()
        self.handler_load.stack.clear()

    def set_flash(self, page: int, random: int, otp: int, pipe: int) -> None:
        """The flash's wait states and FOPT.ENPIPE."""
        self.pipe.set_flash(page, random, otp, pipe)

    @property
    def st0(self) -> int:
        return (self.sxm | self.ovm << 1 | self.tc << 2 | self.c << 3 | self.z << 4 | self.n << 5 | self.v << 6
                | self.pm << 7 | (self.ovc & 63) << 10)

    @st0.setter
    def st0(self, v: int) -> None:
        self.sxm, self.ovm, self.tc, self.c = v & 1, v >> 1 & 1, v >> 2 & 1, v >> 3 & 1
        self.z, self.n, self.v = v >> 4 & 1, v >> 5 & 1, v >> 6 & 1
        self.pm = v >> 7 & 7
        o = v >> 10 & 63
        self.ovc = o - 64 if o & 32 else o

    @property
    def st1(self) -> int:
        return (self.intm | self.dbgm << 1 | self.page0 << 2 | self.vmap << 3 | self.spa << 4 | self.loop << 5
                | self.eallow << 6 | self.idlestat << 7 | self.amode << 8 | self.objmode << 9
                | self.m0m1map << 11 | self.xf << 12 | self.arp << 13)

    @st1.setter
    def st1(self, v: int) -> None:
        self.intm, self.dbgm, self.page0, self.vmap = v & 1, v >> 1 & 1, v >> 2 & 1, v >> 3 & 1
        self.spa, self.loop, self.eallow, self.idlestat = v >> 4 & 1, v >> 5 & 1, v >> 6 & 1, v >> 7 & 1
        self.amode, self.objmode, self.m0m1map, self.xf = v >> 8 & 1, v >> 9 & 1, v >> 11 & 1, v >> 12 & 1
        self.arp = v >> 13 & 7

    def regs(self) -> dict:
        r = {"PC": self.pc, "RPC": self.rpc, "ACC": self.acc, "P": self.p, "XT": self.xt, "SP": self.sp,
             "DP": self.dp, "ST0": self.st0, "ST1": self.st1, "IER": self.ier, "IFR": self.ifr}
        for i, v in enumerate(self.xar):
            r[f"XAR{i}"] = v
        return r

    # ----------------------------------------------------------------- memory
    def map(self, start: int, end: int, kind: int, periph=None) -> None:
        """Set the type of the pages in [start, end) (64-word granularity)."""
        for pg in range(start >> PAGE_SHIFT, (end + 63) >> PAGE_SHIFT):
            self.ptype[pg] = kind
            if kind == IO:
                self.io[pg] = periph
            else:
                self.io.pop(pg, None)
            if self._io_list is not None:
                self._io_list[pg] = periph if kind == IO else None

    def rd16(self, a: int) -> int:
        if self.ptype[a >> 6] == IO:
            return self.io[a >> 6].read16(a) & M16
        return self.mem[a]

    def wr16(self, a: int, v: int) -> None:
        t = self.ptype[a >> 6]
        if t == RAM:
            self.mem[a] = v
        elif t == IO:
            self.io[a >> 6].write16(a, v & M16)
        elif t == CODE:
            self.mem[a] = v
            ic = self.icache
            for dist in (0, *(d for lo, hi, d in self.mirrors if lo <= a + d < hi)):
                ic.pop(a + dist, None)
                ic.pop(a + dist - 1, None)
            if self._core is not None:
                self._core.invalidate(a)
        elif self.rom_write is not None:
            self.rom_write(a, v)

    def rd32(self, a: int) -> int:
        a &= 0x3FFFFE
        if self.ptype[a >> 6] == IO:
            p = self.io[a >> 6]
            if hasattr(p, "read32"):
                return p.read32(a) & M32
            self.w32 = 1
            v = (p.read16(a) & M16) | ((p.read16(a + 1) & M16) << 16)
            self.w32 = 0
            return v
        m = self.mem
        return m[a] | (m[a + 1] << 16)

    def wr32(self, a: int, v: int) -> None:
        a &= 0x3FFFFE
        t = self.ptype[a >> 6]
        if t == RAM:
            m = self.mem
            m[a] = v & M16
            m[a + 1] = v >> 16
        elif t == IO:
            p = self.io[a >> 6]
            if hasattr(p, "write32"):
                p.write32(a, v & M32)
            else:
                self.w32 = 1
                p.write16(a, v & M16)
                p.write16(a + 1, (v >> 16) & M16)
                self.w32 = 0
        else:
            self.wr16(a, v & M16)
            self.wr16(a + 1, (v >> 16) & M16)

    # the same by an executing instruction: with the cycles it waits for the access
    def _t_read(self, a: int, n: int, program: bool) -> None:
        self.pipe.read(a, n, self.ptype[a >> 6] == IO, program)

    def _t_write(self, a: int, n: int) -> None:
        self.pipe.write(a, n, self.ptype[a >> 6] == IO)

    def xrd16(self, a: int) -> int:
        self._t_read(a, 1, False)
        return self.rd16(a)

    def xrd32(self, a: int) -> int:
        self._t_read(a & 0x3FFFFE, 2, False)
        return self.rd32(a)

    def xwr16(self, a: int, v: int) -> None:
        self._t_write(a, 1)
        self.wr16(a, v)

    def xwr32(self, a: int, v: int) -> None:
        self._t_write(a & 0x3FFFFE, 2)
        self.wr32(a, v)

    # program space: no pipeline protection (SPRU430F 4.5.1)
    def prd16(self, a: int) -> int:
        self._t_read(a, 1, True)
        return self.rd16(a)

    def prd32(self, a: int) -> int:
        self._t_read(a & 0x3FFFFE, 2, True)
        return self.rd32(a)

    def pwr16(self, a: int, v: int) -> None:
        self.wr16(a, v)

    def peek(self, a: int) -> int:
        """Read without side effects (debugger, disassembly)."""
        if self.ptype[a >> 6] == IO:
            p = self.io[a >> 6]
            return p.peek16(a) & M16 if hasattr(p, "peek16") else 0
        return self.mem[a]

    def load(self, addr: int, words) -> None:
        self.mem[addr:addr + len(words)] = array("H", words)
        for a in list(self.icache):
            if addr <= self.where(a) < addr + len(words):
                del self.icache[a]
        if self._core is not None:
            self._core.flush()

    def flush(self) -> None:
        self.icache.clear()
        if self._core is not None:
            self._core.flush()

    # ----------------------------------------------------------------- decode
    def where(self, a: int) -> int:
        """Where the memory seen at ``a`` is in ``mem``."""
        for lo, hi, dist in self.mirrors:
            if lo <= a < hi:
                return a - dist
        return a

    def decode(self, pc: int) -> Insn:
        at, at2 = self.where(pc), self.where((pc + 1) & M22)
        w1 = self.mem[at] if self.fetchable is None or self.fetchable(pc) else 0
        w2 = self.mem[at2]
        m = match(w1, w2)
        if m is None or (w1 in (0x0000, 0xFFFF)):
            ins = Insn(pc, 1, self._illegal_fn(pc, w1), f".word 0x{w1:04x}", flow="trap")
            ins.timing = ILLEGAL
        else:
            k, f, size, syn = m
            text = render(k, f, syn, pc, size)
            flow = None
            try:
                fn = build(k, f, pc, size)
            except Unimplemented as e:
                fn, flow = self._unimpl_fn(pc, text, str(e)), "unimpl"
            ins = Insn(pc, size, fn, text, flow, repeatable=k in REPEATABLE, key=k)
            ins.timing = timing(k, f, syn) if flow is None else PLAIN
        hook = self.code_hooks.get(pc)
        if hook is not None:
            inner = ins.fn

            def hooked(c, inner=inner, hook=hook):
                if hook(c) is not False:
                    inner(c)
            ins.fn = hooked
        for pg in (at >> PAGE_SHIFT, at2 >> PAGE_SHIFT):
            if self.ptype[pg] == RAM:
                self.ptype[pg] = CODE
        self.icache[pc] = ins
        return ins

    def add_code_hook(self, addr: int, fn: Callable) -> None:
        """Call ``fn(cpu)`` before the instruction at ``addr``; returning False skips it."""
        self.code_hooks[addr] = fn
        self.icache.pop(addr, None)
        if self._core is not None:
            self._core.invalidate(addr)
            self._core.invalidate(addr + 1)

    def _illegal_fn(self, pc, w):
        def fn(c):
            c.pc = pc
            if self.on_illegal is not None:     # strict mode: the trap, as on the chip
                self.on_illegal(pc, w)
                c.enter(V_ILLEGAL, pc + 1)
                return
            log.error("illegal instruction 0x%04x at 0x%06x", w, pc)
            c.trap(V_ILLEGAL, pc + 1, False)
        return fn

    def _unimpl_fn(self, pc, text, why):
        def fn(c):
            c.pc = pc
            raise CpuFault(f"instruction not implemented by marsemu at 0x{pc:06x}: {text} ({why})")
        return fn

    def disasm(self, addr: int):
        return disasm(self.peek, addr)

    # ------------------------------------------------------------- interrupts
    def _push32(self, v):
        self.wr32(self.sp, v)
        self.sp = (self.sp + 2) & M16

    def _pop32(self):
        self.sp = (self.sp - 2) & M16
        return self.rd32(self.sp)

    def _vector(self, k: int) -> int:
        if self.vector_hook is not None:
            return self.vector_hook(k)
        if self.vmap:
            return self.rd32(0x3FFFC0 + 2 * k)
        return self.rd32(0x000000 + 2 * k)

    def enter(self, k: int, ret: int) -> None:
        """Automatic context save and vector fetch for interrupt/trap k."""
        self.sp = (self.sp + 1) & M16
        self._push32((self.xt & 0xFFFF0000) | self.st0)
        self._push32(self.acc)
        self._push32(self.p)
        self._push32(((self.xar[1] & M16) << 16) | (self.xar[0] & M16))
        self._push32((self.dp << 16) | self.st1)
        self._push32((self.dbgstat << 16) | self.ier)
        self._push32(ret)
        vec = self._vector(k)
        if 1 <= k <= 16:
            self.ier &= ~(1 << (k - 1)) & M16
        self.intm = 1
        self.dbgm = 1
        self.loop = 0
        self.eallow = 0
        self.idlestat = 0
        self.idle_wait = False
        self.pc = vec & M22
        self._entered(k, self.pc)

    def _entered(self, k: int, vec: int) -> None:
        self.handler_load.enter(k, vec)

    def load_rows(self, clear: bool = False) -> list:
        """(handler, CPU interrupt, count, own cycles, longest) since the last clear."""
        rows = [(vec, *h) for vec, h in self.handler_load.handlers.items()]
        if clear:
            self.handler_load.clear()
        return rows

    def iret(self) -> None:
        self.pc = self._pop32() & M22
        v = self._pop32()
        self.ier = v & M16
        self.dbgstat = v >> 16
        v = self._pop32()
        st1 = v & M16
        # LOOP, IDLESTAT and M0M1MAP are not restored
        keep = self.loop << 5 | self.idlestat << 7 | self.m0m1map << 11
        self.st1 = (st1 & ~((1 << 5) | (1 << 7) | (1 << 11))) | keep
        self.dp = v >> 16
        v = self._pop32()
        self.xar[0] = (self.xar[0] & 0xFFFF0000) | (v & M16)
        self.xar[1] = (self.xar[1] & 0xFFFF0000) | (v >> 16)
        self.p = self._pop32()
        self.acc = self._pop32()
        v = self._pop32()
        self.st0 = v & M16
        self.xt = (self.xt & M16) | (v & 0xFFFF0000)
        self.sp = (self.sp - 1) & M16
        self.handler_load.leave(CYCLES["IRET"])

    def trap(self, k: int, ret: int, as_intr: bool) -> None:
        if k == V_ILLEGAL:
            self.halted = f"illegal instruction at 0x{self.pc:06x}"
        self.enter(k, ret)

    def idle(self) -> None:
        self.idlestat = 1
        self.idle_wait = True

    def pending(self) -> int:
        """Highest-priority interrupt the CPU would take now (1..16), or 0."""
        if self.intm:
            return 0
        bits = self.ifr & self.ier
        if not bits:
            return 0
        return (bits & -bits).bit_length()

    def take(self, k: int) -> None:
        self.ifr &= ~(1 << (k - 1)) & M16
        if self.ack_hook is not None:
            self.ack_hook(k)
        ret = self.pc
        self.enter(k, ret)
        if self.pc != ret:
            self.pipe.next = -1
        self.clock.cycles += self._entry_cycles()

    def _entry_cycles(self) -> int:
        return INTERRUPT_PIE if self.pie_on is not None and self.pie_on() else INTERRUPT

    # ---------------------------------------------------------------- running
    def run(self, cycles: int) -> int:
        """Execute about ``cycles`` cycles (see :mod:`.timing` for what an
        instruction takes); returns the cycles used.  Stops early on IDLE or
        when :attr:`halted` is set."""
        clock = self.clock
        start = clock.cycles
        self.limit = start + cycles
        cache = self.icache
        decode = self.decode
        pipe = self.pipe
        n = 0
        while clock.cycles < self.limit:
            if self.ifr and not self.intm:
                k = self.pending()
                if k:
                    self.take(k)
            if self.idle_wait or self.halted:
                break
            pc = self.pc
            if pc == self.wait_pc and self.wait_left:
                break
            ins = cache.get(pc)
            if ins is None:
                ins = decode(pc)
            self._one(pc, ins)
            n += 1
            if self.rpt_pending:
                self.rpt_pending = False
                pc = self.pc
                ins = cache.get(pc) or decode(pc)
                cnt = self.rptc
                n += 1
                if not ins.repeatable or not cnt:
                    self._one(pc, ins)
                    continue
                t = ins.timing
                pipe.issue(pc, ins.size, t.use)
                self.pc = (pc + ins.size) & M22
                if ins.key == "NOP" and ins.size == 1 and (self.mem[self.where(pc)] & 0xFF) == 0:
                    clock.cycles += cnt + 1
                    continue
                for i in range(cnt + 1):
                    self.rpt_i = i
                    self.rpt_last = i == cnt
                    ins.fn(self)
                    clock.cycles += 1
                self.rpt_i = 0
                self.rpt_last = True
                clock.cycles += t.cycles - 1
                if t.wr:
                    pipe.wrote(t.wr, 0)
        self.insn_count += n
        return clock.cycles - start

    def _one(self, pc: int, ins: Insn) -> None:
        t = ins.timing
        self.pipe.issue(pc, ins.size, t.use)
        self.pc = nxt = (pc + ins.size) & M22
        ins.fn(self)
        if t.wr:
            self.pipe.wrote(t.wr, t.cycles)
        if self.pc == nxt:
            self.clock.cycles += t.cycles
        else:
            self.clock.cycles += t.taken
            self.pipe.next = -1         # (another interrupt may lead to nxt: the queue is empty all the same)


# ------------------------------------------------------------------ accelerator
REGISTERS = ("acc", "p", "xt", "pc", "rpc", "sp", "dp", "sxm", "ovm", "tc", "c", "z", "n", "v", "pm", "ovc",
             "intm", "dbgm", "page0", "vmap", "spa", "loop", "eallow", "idlestat", "amode", "objmode", "m0m1map",
             "xf", "arp", "ier", "ifr", "dbgier", "dbgstat", "rptc", "rpt_pending", "rpt_i", "rpt_last", "bio",
             "idle_wait", "wait_pc", "wait_left", "insn_count", "in_cla", "w32")
_BOOLS = ("rpt_pending", "rpt_last", "idle_wait")


class _Xar:
    """``cpu.xar`` of an accelerated CPU: the registers live in the C core."""
    __slots__ = ("core",)

    def __init__(self, core):
        self.core = core

    def __getitem__(self, i):
        return self.core.get_xar(i)

    def __setitem__(self, i, v):
        self.core.set_xar(i, v & M32)

    def __len__(self):
        return 8

    def __iter__(self):
        return (self.core.get_xar(i) for i in range(8))

    def __eq__(self, other):
        return list(self) == list(other)


def _prop(name):
    def get(self):
        return getattr(self._core, name)

    def put(self, v):
        setattr(self._core, name, int(v))
    return property(get, put)


class AcceleratedC28x(C28x):
    """A C28x whose register file and execution live in the native core
    (``marsemu.c28x._c28x``); decoding, unported instructions, interrupt
    entry and all peripherals stay in Python."""

    for _n in REGISTERS:
        locals()[_n] = _prop(_n)
    del _n

    @property
    def xar(self):
        return self._xar

    @xar.setter
    def xar(self, values):
        for i, v in enumerate(values):
            self._core.set_xar(i, v & M32)

    @property
    def st0(self):
        return self._core.st0

    @st0.setter
    def st0(self, v):
        self._core.st0 = v

    @property
    def st1(self):
        return self._core.st1

    @st1.setter
    def st1(self, v):
        self._core.st1 = v

    @property
    def halted(self):
        return self._halted

    @halted.setter
    def halted(self, v):
        self._halted = v
        self._core.halted = 1 if v else 0

    def iret(self) -> None:
        self._core.iret()

    def _pipe_reset(self) -> None:
        self._core.t_reset()

    def set_flash(self, page: int, random: int, otp: int, pipe: int) -> None:
        self._core.t_flash(page, random, otp, pipe)

    # (an instruction that runs in Python: the core holds the clock)
    def _t_read(self, a: int, n: int, program: bool) -> None:
        self._core.t_read(a, n, program)

    def _t_write(self, a: int, n: int) -> None:
        self._core.t_write(a, n)

    def _entered(self, k: int, vec: int) -> None:
        self._core.load_enter(k, vec)

    def load_rows(self, clear: bool = False) -> list:
        return self._core.load_state(clear)

    def run(self, cycles: int) -> int:
        return self._core.run(cycles)

    @property
    def limit(self):
        return self._core.limit

    @limit.setter
    def limit(self, v):
        self._core.limit = v

    def _c_decode(self, pc: int):
        """What the core needs of the instruction at ``pc``: (key, size, L, A,
        C, S, n, m, B, K, flags, cycles, taken, address registers used, written)."""
        ins = self.decode(pc)       # (the core may have written there since the last time)
        w1 = self.mem[self.where(pc)]
        w2 = self.mem[self.where((pc + 1) & M22)]
        m = match(w1, w2)
        flags = 0
        if ins.flow == "unimpl":
            return (-1, ins.size, 0, 0, 0, 0, 0, 0, 0, 0, 8, *ins.timing)
        if ins.flow == "trap" or m is None:
            return (-1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 4, *ins.timing)
        k, f, size, _ = m
        if ins.repeatable:
            flags |= 1
        if pc in self.code_hooks:
            flags |= 2
        return (_KEY_INDEX[k], size, f.get("L", 0), f.get("A", 0), f.get("C", 0), f.get("S", 0), f.get("n", 0),
                f.get("m", 0), f.get("B", 0), f.get("K", 0), flags, *ins.timing)

    def _c_take(self, k: int) -> int:
        """Interrupt k is taken (the core saves the context): acknowledge it
        and return its vector and the cycles of the entry."""
        if self.ack_hook is not None:
            self.ack_hook(k)
        return self._vector(k) & M22 | self._entry_cycles() << 24

    def _c_py(self, pc: int) -> None:
        ins = self.icache.get(pc) or self.decode(pc)
        ins.fn(self)


def _key_index():
    from .isa import TABLE
    return {k: i for i, (k, *_) in enumerate(TABLE)}


_KEY_INDEX = _key_index()


def accelerate(cpu: C28x) -> bool:
    """Move ``cpu`` onto the native core if it is built; returns whether it was."""
    if isinstance(cpu, AcceleratedC28x):
        return True
    try:
        from . import _c28x
    except ImportError:
        return False
    from .isa import TABLE
    state = {n: getattr(cpu, n) for n in REGISTERS}
    xar = list(cpu.xar)
    halted = cpu.halted
    io_list = [None] * len(cpu.ptype)
    for pg, p in cpu.io.items():
        io_list[pg] = p
    cpu._io_list = io_list
    cpu.__class__ = AcceleratedC28x
    for n in REGISTERS + ("xar", "halted"):
        cpu.__dict__.pop(n, None)
    core = _c28x.Core(cpu.mem, cpu.ptype, io_list, cpu.clock, cpu._c_decode, cpu._c_py, None,
                      cpu._c_take, lambda a, v: cpu.rom_write(a, v) if cpu.rom_write is not None else None,
                      lambda v: cpu.iack_hook(v) if cpu.iack_hook is not None else None, None,
                      [k for k, *_ in TABLE])
    cpu._core = core
    cpu._xar = _Xar(core)
    for n, v in state.items():
        setattr(core, n, int(v))
    for i, v in enumerate(xar):
        core.set_xar(i, v)
    cpu._halted = halted
    core.halted = 1 if halted else 0
    p = cpu.pipe
    core.t_flash(p.page, p.random, p.otp, p.pipe)
    return True
