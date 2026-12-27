"""Memory-mapped I/O dispatch.

Every peripheral is a :class:`Peripheral` that owns an address window.  The
bus maps large MMIO windows into Unicorn once and dispatches each access to
the peripheral that owns the 1 KiB page, falling back to a plain register
file (:class:`UnknownPeripheral`) so that firmware touching hardware we do
not model reads back what it wrote instead of crashing.
"""
from __future__ import annotations

import logging
from collections import Counter
from typing import TYPE_CHECKING, Callable, Dict, Iterable, List, Optional

if TYPE_CHECKING:  # pragma: no cover
    from .machine import Machine

log = logging.getLogger("emu.bus")

PAGE = 0x400


class Peripheral:
    """Base class: a bank of 32-bit registers with optional side effects.

    Subclasses override :meth:`read32` / :meth:`write32` (word aligned
    offsets).  Byte and half-word accesses are merged into word accesses by
    the base class, which is what the AHB/APB bridges of these MCUs do too.
    """

    size = PAGE
    #: register offset -> name, used for traces (filled from the SVD database)
    reg_names: Dict[int, str] = {}
    #: for a plain register file: offsets something else gives meaning to (a
    #: board model that reads them), or True for all; not reported as unmodelled
    handled = ()
    #: offsets :meth:`read32` computes without changing anything (a counter, pin
    #: levels, a clock): :meth:`snapshot` asks it for these
    pure_reads = ()
    #: offsets it computes *with* side effects: a snapshot shows the stored value
    raw_reads = ()

    def __init__(self, machine: "Machine", name: str, base: int, irqs: Optional[Dict[str, int]] = None):
        self.m = machine
        self.name = name
        self.base = base
        self.irqs = irqs or {}
        self.regs: Dict[int, int] = {}
        self.reset_values: Dict[int, int] = {}

    # -- helpers -------------------------------------------------------------
    def reset(self) -> None:
        self.regs = dict(self.reset_values)

    def system_reset(self, why: str) -> None:
        """A reset with the power on (``why``: see :meth:`Machine.request_reset`).
        Overridden by blocks that keep something over it."""
        self.reset()

    def r(self, off: int) -> int:
        return self.regs.get(off, 0)

    def set_bits(self, off: int, mask: int) -> None:
        self.regs[off] = self.regs.get(off, 0) | mask

    def clr_bits(self, off: int, mask: int) -> None:
        self.regs[off] = self.regs.get(off, 0) & ~mask & 0xFFFFFFFF

    def irq(self, which: str = "", level: bool = True) -> None:
        """Pend (level=True) the named interrupt line of this peripheral."""
        n = self.irqs.get(which) if which else (next(iter(self.irqs.values())) if self.irqs else None)
        if n is not None and level:
            self.m.nvic.set_pending(16 + n)

    def reg_name(self, off: int) -> str:
        return self.reg_names.get(off, f"+0x{off:03x}")

    # -- word access (override) ------------------------------------------------
    def read32(self, off: int) -> int:
        return self.regs.get(off, 0)

    def write32(self, off: int, value: int) -> None:
        self.regs[off] = value

    # -- sub-word plumbing -------------------------------------------------------
    def read(self, off: int, size: int) -> int:
        aligned = off & ~3
        val = self.read32(aligned)
        shift = (off & 3) * 8
        return (val >> shift) & ((1 << (size * 8)) - 1)

    def write(self, off: int, size: int, value: int) -> None:
        aligned = off & ~3
        if size == 4 and not (off & 3):
            self.write32(aligned, value & 0xFFFFFFFF)
            return
        shift = (off & 3) * 8
        mask = ((1 << (size * 8)) - 1) << shift
        old = self.regs.get(aligned, 0)
        self.write32(aligned, ((old & ~mask) | ((value << shift) & mask)) & 0xFFFFFFFF)

    def peek(self, off: int) -> int:
        """A register's value without the side effects of reading it."""
        return self.read32(off) if off in self.pure_reads else self.regs.get(off, 0)

    def snapshot(self) -> dict:
        """The registers by name, without the side effects of reading them:
        ``{"base": address, "regs": {name: value}, "raw": [names]}``.  The
        CPU could read another value from those in ``raw``."""
        names = {o: self.reg_name(o) for o in sorted(set(self.reg_names) | set(self.regs))}
        shared = [n for n, k in Counter(names.values()).items() if k > 1]     # e.g. the G4's OPAMP CSRs
        names = {o: f"{n}+0x{o:03x}" if n in shared else n for o, n in names.items()}
        return {"base": self.base,
                "regs": {n: Peripheral.peek(self, o) for o, n in names.items()},
                "raw": [n for o, n in names.items() if o in self.raw_reads]}

    def tick(self) -> None:  # optional per-slice hook
        pass

    def __repr__(self) -> str:
        return f"<{type(self).__name__} {self.name}@0x{self.base:08x}>"


class PollResolver:
    """Breaks busy-wait loops on registers nobody models.

    When the same register is read many times in a row without any write to
    the peripheral, the firmware is almost certainly waiting for a status
    bit.  We then return the value with all bits inverted once, which
    satisfies both "wait until set" and "wait until clear" loops, and log it
    so a proper model can be written."""

    threshold = 200

    def __init__(self):
        self.last = None
        self.count = 0
        self.resolved: set = set()

    def note_write(self):
        self.last = None
        self.count = 0

    def read(self, periph, off, value):
        if self.last == off:
            self.count += 1
            if self.count >= self.threshold:
                self.count = 0
                if off not in self.resolved:
                    self.resolved.add(off)
                    log.info("%s %s polled %d times without change: returning 0x%08x once "
                             "(unmodelled status bit?)", periph.name, periph.reg_name(off), self.threshold,
                             value ^ 0xFFFFFFFF)
                periph.m.bus.note(periph, off, "poll", value ^ 0xFFFFFFFF)
                if periph.m.strict:
                    periph.m.violation("unmodelled", f"{periph.name}+{off:x}", f"waited for {periph.name} "
                                       f"{periph.reg_name(off)}, which is not modelled: marsemu made up its value")
                return value ^ 0xFFFFFFFF
        else:
            self.last = off
            self.count = 1
        return value


class UnknownPeripheral(Peripheral):
    """Register file for hardware we don't model (see :meth:`Bus.unmodelled`)."""

    def __init__(self, machine, name, base):
        super().__init__(machine, name, base)
        self.poll = PollResolver()

    def _hole(self, off: int) -> None:
        if self.m.strict and self.m.running:
            self.m.violation("unmodelled", self.name, f"{self.name} used: marsemu knows no peripheral there", note=True)

    def read32(self, off):
        self._hole(off)
        self.m.bus.note(self, off, "read", self.regs.get(off, 0))
        return self.poll.read(self, off, self.regs.get(off, 0))

    def write32(self, off, value):
        self._hole(off)
        self.m.bus.note(self, off, "write", value)
        self.poll.note_write()
        self.regs[off] = value


Tracer = Callable[[str, "Peripheral", int, int, int], None]


class Bus:
    """Dispatches MMIO windows to peripherals."""

    def __init__(self, machine: "Machine"):
        self.m = machine
        self.pages: Dict[int, Peripheral] = {}
        self.peripherals: Dict[str, Peripheral] = {}
        self.tracers: List[Tracer] = []
        self.windows: List[tuple] = []
        self.unknown_names: Dict[int, str] = {}
        #: address -> (peripheral, offset), filled on first access
        self._routes: Dict[int, tuple] = {}
        #: strict mode: peripheral -> what the CPU reaches in its place (see core.strict)
        self.gate: Optional[Callable[[Peripheral], Peripheral]] = None
        #: ctypes callbacks of the directly mapped windows (kept alive here)
        self._mmio_callbacks: List[tuple] = []
        #: (peripheral, offset, access) -> entry of :meth:`unmodelled`
        self._unmodelled: Dict[tuple, dict] = {}

    def note(self, p: Peripheral, off: int, access: str, value: int) -> None:
        """Record that the CPU used a register nothing models."""
        h = p.handled
        if access != "poll" and (h is True or off in h or not self.m.running):
            return          # given meaning elsewhere, or not the CPU (DMA, a debugger)
        rec = self._unmodelled.get((p.name, off, access))
        if rec is not None:
            rec["count"] += 1
            return
        pc = self.m.pc
        self._unmodelled[p.name, off, access] = {
            "kind": "poll" if access == "poll" else "register", "peripheral": p.name, "register": p.reg_name(off),
            "address": p.base + off, "access": "read" if access == "poll" else access, "value": value,
            "count": 1, "pc": pc, "t": round(self.m.clock.seconds, 6)}
        log.debug("unmodelled %s %s %s = 0x%08x (pc=0x%08x)", p.name, access, p.reg_name(off), value, pc)

    def unmodelled(self) -> List[dict]:
        """What the firmware used that nothing here models, in the order it
        first did: registers of blocks without a model (``kind`` "register"),
        those whose value was made up to end a wait loop ("poll") and memory
        that does not exist ("memory": a page of zeros was put there).  Each
        with the ``pc``, time and value of the first access, and for
        registers the number of accesses.  Registers a *modelled* block ignores are not listed."""
        return sorted(list(self._unmodelled.values()) + list(getattr(self.m, "auto_pages", {}).values()),
                      key=lambda e: e["t"])

    def attach(self, p: Peripheral) -> Peripheral:
        self._routes.clear()
        self.peripherals[p.name] = p
        for a in range(p.base & ~(PAGE - 1), p.base + p.size, PAGE):
            cur = self.pages.get(a)
            if cur is None or (cur.base == a and cur.size >= PAGE and p.size >= PAGE):
                self.pages[a] = p
            else:
                # several small blocks share this page (e.g. STM32G4 ADC1/ADC2/common)
                if not isinstance(cur, _Splitter):
                    cur = _Splitter(self.m, a, [cur])
                    self.pages[a] = cur
                cur.add(p)
        return p

    def get(self, name: str) -> Peripheral:
        return self.peripherals[name]

    def snapshot(self, names: Optional[Iterable[str]] = None) -> Dict[str, dict]:
        """:meth:`Peripheral.snapshot` of the named peripherals (default: all)."""
        return {n: self.peripherals[n].snapshot() for n in (self.peripherals if names is None else names)}

    def describe(self, names: str) -> str:
        """The registers of the peripherals in ``names`` (separated by spaces)
        as text, for the command line; the known names if there are none."""
        known = {n.upper(): n for n in self.peripherals}
        want = names.upper().split()
        bad = [n for n in want if n not in known]
        if bad or not want:
            return (f"no peripheral {', '.join(bad)}; " if bad else "") + "peripherals: " + " ".join(sorted(known.values()))
        out = []
        for name, s in self.snapshot([known[n] for n in want]).items():
            out.append(f"{name} at 0x{s['base']:08x}")
            out += [f"  {r:<12} 0x{v:08x}" + ("  (stored value; the CPU may read another)" if r in s["raw"] else "")
                    for r, v in s["regs"].items()]
            out += [f"  {k}: {v}" for k, v in s.items() if k not in ("base", "regs", "raw")]
        return "\n".join(out)

    def owner(self, addr: int) -> Peripheral:
        page = addr & ~(PAGE - 1)
        p = self.pages.get(page)
        if p is None:
            name = self.unknown_names.get(page, f"MMIO_{page:08x}")
            p = UnknownPeripheral(self.m, name, page)
            self.pages[page] = p
            self.peripherals[name] = p
        return p

    def route(self, addr: int):
        """(peripheral, offset) that serves ``addr``, through any page splitter."""
        r = self._routes.get(addr)
        if r is None:
            p = self.owner(addr)
            if isinstance(p, _Splitter):
                p = p._find(addr - p.base) or p
            if self.gate is not None:
                p = self.gate(p)
            r = self._routes[addr] = (p, addr - p.base)
        return r

    def forget_routes(self) -> None:
        """Which peripheral answers at an address has changed."""
        self._routes.clear()

    def map_window(self, base: int, size: int) -> None:
        uc = self.m.uc
        routes = self._routes

        def rd(uc_, offset, sz, _ud):
            addr = base + offset
            r = routes.get(addr) or self.route(addr)
            p, off = r
            v = p.read32(off) if sz == 4 and not off & 3 else p.read(off, sz)
            if self.tracers:
                for t in self.tracers:
                    t("r", p, off, sz, v)
            return v

        def wr(uc_, offset, sz, value, _ud):
            addr = base + offset
            r = routes.get(addr) or self.route(addr)
            p, off = r
            if self.tracers:
                for t in self.tracers:
                    t("w", p, off, sz, value)
            if sz == 4 and not off & 3:
                p.write32(off, value & 0xFFFFFFFF)
            else:
                p.write(off, sz, value)

        if not self._map_direct(uc, base, size, routes):
            uc.mmio_map(base, size, rd, None, wr, None)
        self.windows.append((base, size, rd, wr))

    def _map_direct(self, uc, base: int, size: int, routes) -> bool:
        """Register the window's callbacks with unicorn's C API directly.

        Firmware driving a power stage touches peripheral registers hundreds
        of thousands of times per second; the binding's ``mmio_map`` puts two
        Python layers in front of each access. These callbacks do the same
        routing in one, with the binding's error handling: an exception stops
        the emulation and is raised from ``emu_start``. Returns False (use the
        binding) if its internals are not as expected."""
        try:
            from unicorn.unicorn_py3 import unicorn as ucmod
            read_t, write_t, lib = ucmod.MMIO_READ_CFUNC, ucmod.MMIO_WRITE_CFUNC, ucmod.uclib
            handle = uc._uch
            uc._hook_exception  # noqa: B018 - the binding reports hook errors here
        except (ImportError, AttributeError):
            return False
        route = self.route
        bus = self

        def fail(e):
            if uc._hook_exception is None:
                uc._hook_exception = e
            uc.emu_stop()

        def rd(_h, offset, sz, _ud):
            try:
                addr = base + offset
                p, off = routes.get(addr) or route(addr)
                v = p.read32(off) if sz == 4 and not off & 3 else p.read(off, sz)
                if bus.tracers:
                    for t in bus.tracers:
                        t("r", p, off, sz, v)
                return v
            except BaseException as e:
                fail(e)
                return 0

        def wr(_h, offset, sz, value, _ud):
            try:
                addr = base + offset
                p, off = routes.get(addr) or route(addr)
                if bus.tracers:
                    for t in bus.tracers:
                        t("w", p, off, sz, value)
                if sz == 4 and not off & 3:
                    p.write32(off, value & 0xFFFFFFFF)
                else:
                    p.write(off, sz, value)
            except BaseException as e:
                fail(e)

        cb_r, cb_w = read_t(rd), write_t(wr)
        if lib.uc_mmio_map(handle, base, size, cb_r, None, cb_w, None) != 0:
            return False
        self._mmio_callbacks.append((cb_r, cb_w))   # the C side holds no reference
        return True

    # direct access helpers (no tracing), used by DMA etc.
    def read(self, addr: int, size: int = 4) -> int:
        p = self.owner(addr)
        return p.read(addr - p.base, size)

    def write(self, addr: int, value: int, size: int = 4) -> None:
        p = self.owner(addr)
        p.write(addr - p.base, size, value)


class _Splitter(Peripheral):
    """Dispatches one 1 KiB page to several sub-page peripherals."""

    def __init__(self, machine, page, parts):
        super().__init__(machine, f"PAGE_{page:08x}", page)
        self.parts = []
        for p in parts:
            self.add(p)

    def add(self, p):
        self.parts.append(p)
        self.parts.sort(key=lambda x: -x.base)

    def _find(self, off):
        addr = self.base + off
        for p in self.parts:
            if p.base <= addr < p.base + p.size:
                return p
        return None

    def read(self, off, size):
        p = self._find(off)
        if p is None:
            self.m.bus.note(self, off & ~3, "read", 0)
            return 0
        return p.read(self.base + off - p.base, size)

    def write(self, off, size, value):
        p = self._find(off)
        if p is None:
            self.m.bus.note(self, off & ~3, "write", value)
        else:
            p.write(self.base + off - p.base, size, value)

    # aligned words come here directly
    def read32(self, off):
        return self.read(off, 4)

    def write32(self, off, value):
        self.write(off, 4, value)
