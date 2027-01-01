"""Strict mode of the TMS320F2803x: the emulated chip refuses what the real one refuses.

The counterpart of :mod:`marsemu.core.strict` (the N32G45x's).  Every rule is
from TI's public manuals: the "TMS320F2803x Microcontrollers Technical
Reference Manual" (SPRUI10, "TRM" here), the TMS320F2803x datasheet (SPRS584)
and the "TMS320C28x CPU and Instruction Set Reference Guide" (SPRU430).  Where
they do not say what the chip does, or shipped firmware does it with no harm,
the entry is a note.

:func:`enable` gives a machine a :class:`Guard`.  It owns

* a table with what is wrong with an access to each word below 0x8000
  (:data:`PROT` and the others), asked by the Python peripherals
  (``C28xPeripheral.read16``) and, in C, by the native ones;
* the pages: memory that does not exist, the PIE vector table and the RAM
  blocks that belong to the CLA are I/O pages of small objects below, so that
  plain RAM is as fast as without strict mode;
* the CLA's own view of the first 64K words (page types and objects).

The interpreted and the native core both end up in :meth:`Guard.access`, so
they report the same."""
from __future__ import annotations

import logging
import random
from array import array
from typing import Dict, List, Optional, Tuple

from ..core.pins import attach
from .cpu import IO, M16, RAM, ROM
from .f2803x import BLOCKS, BOOT_ROM, FLASH_BASE, FLASH_END, OTP_BASE, OTP_END

log = logging.getLogger("emu.c28x")

#: what is wrong with an access to a word (_c28x.c: AT_*)
PROT, ABSENT, CLOCK, ONLY16, ONLY32 = 1, 2, 4, 8, 16
#: the manuals disagree whether it needs EALLOW: a note (no register of the native peripherals)
MAYBE_PROT = 32
#: what the native core tells (_c28x.c: ST_*)
ST_ACCESS, ST_MMEMCFG, ST_PIE, ST_VECTOR, ST_CLA_ILLEGAL, ST_ADC = range(6)

_EPWM = (0x12, 0x13, 0x14, 0x15, 0x17, 0x18, 0x20, 0x21, 0x26, 0x28, 0x30, 0x31, 0x32, 0x33, 0x34)
#: registers that need EALLOW (the CLA: MEALLOW) to be written, as offsets in their block: TRM tables
#: 1-92 to 1-102, 1-29 to 1-33 (NMI) and 3-1 (ePWM), datasheet tables 7-24 (ADC), 7-26 (comparators) and
#: 7-37 (HRCAP), TRM 14.7.1.5 (eCAN; the registers with only some bits protected are in f2803x_can).
#: Not here: XINT and LIN, where the manuals contradict each other or do not name the registers.
PROTECTED: Dict[str, Tuple[int, ...]] = {
    "DEVEMU": (0, 1), "SYSPWR": (0, 1, 2), "FLASH": (0, 2, 3, 4, 5, 6, 7), "CSM": (*range(8), 0xF),
    "CLA1": tuple(range(0x80)), "SYSCTRL": tuple(range(0x20)), "GPIOCTRL": tuple(range(0x40)),
    "GPIOINT": (0, 1, 2, 8, 9), "NMIWD": (0, 2, 3, 5),
    **{f"COMP{i}": (0, 4) for i in (1, 2, 3)}, **{f"EPWM{i}": _EPWM for i in range(1, 8)},
    "ADC": (0x0, 0x1, *range(0x8, 0xD), 0x10, 0x12, 0x14, 0x15, *range(0x20, 0x30), 0x40, 0x41, 0x4C),
    "HRCAP1": (0,), "HRCAP2": (0,),
    "ECANA": (0x16, 0x17, 0x20, 0x21, 0x24, 0x25, 0x2E, 0x2F),     # CANBTC, CANGIM, CANMIM, CANTSC
}
#: HCIFR, HCICLR, HCIFRC: protected in TRM tables 5-3 to 5-5 (and its example sets EALLOW), not in datasheet table 7-37
MAYBE_PROTECTED: Dict[str, Tuple[int, ...]] = {"HRCAP1": (1, 2, 3), "HRCAP2": (1, 2, 3)}

PCLKCR0, PCLKCR1, PCLKCR2, PCLKCR3 = 0xC, 0xD, 0x9, 0x10
#: block -> (clock register, bit): TRM tables 1-15 to 1-18
CLOCKS: Dict[str, Tuple[int, int]] = {
    "ADC": (PCLKCR0, 3), "ECANA": (PCLKCR0, 14), "SCIA": (PCLKCR0, 10), "SPIA": (PCLKCR0, 8),
    "SPIB": (PCLKCR0, 9), "I2CA": (PCLKCR0, 4), "LINA": (PCLKCR0, 1),
    **{f"EPWM{i}": (PCLKCR1, i - 1) for i in range(1, 8)}, "ECAP1": (PCLKCR1, 8), "EQEP1": (PCLKCR1, 14),
    "HRCAP1": (PCLKCR2, 8), "HRCAP2": (PCLKCR2, 9), "CLA1": (PCLKCR3, 14),
    **{f"COMP{i}": (PCLKCR3, i - 1) for i in (1, 2, 3)},
}
#: their registers (or the module) cannot be used without the clock, says the TRM (8.8, 14.7.5.3); of the
#: others it only says that they stand still
CLOCK_STATED = {"ADC", "ECANA"}

#: the CLA's data RAMs and program RAM: (first word, end, MMEMCFG bit, name)
DATA_RAMS = ((0x8800, 0x8C00, 4, "L1 (CLA data RAM 0)"), (0x8C00, 0x9000, 5, "L2 (CLA data RAM 1)"))
PROG_RAM = (0x9000, 0xA000, 0, "L3 (CLA program RAM)")
#: written by the CLA only / by the CPU only
CLA_TO_CPU, CPU_TO_CLA = (0x1480, 0x1500), (0x1500, 0x1580)
VECTORS = (0x0D00, 0x0E00)
#: RAM that holds anything after power-on (the manuals promise no value)
POWER_ON_RAM = ((0x0000, 0x0800), VECTORS, (0x1480, 0x1580), (0x8000, 0xA000))


class _Nowhere:
    """Memory that is not there: reads as 0."""

    def __init__(self, guard: "Guard"):
        self.g = guard

    def read16(self, a):
        self.g.missing(a, None)
        return 0

    def write16(self, a, v):
        self.g.missing(a, v)

    def peek16(self, a):
        return 0


class _Vectors:
    """The PIE vector table for the CPU: RAM that needs EALLOW to be written."""

    def __init__(self, guard: "Guard"):
        self.g = guard
        self.mem = guard.m.cpu.mem

    def read16(self, a):
        return self.mem[a]

    peek16 = read16

    def write16(self, a, v):
        if self.g.cpu.eallow:
            self.mem[a] = v
        else:
            self.g.say("eallow", "PIE vectors", f"PIE vector table (0x{a:04x}) written without EALLOW")


class _ClaOwned:
    """A RAM block that MMEMCFG gave to the CLA: the CPU reads 0 there and its writes are ignored."""

    def __init__(self, guard: "Guard", name: str):
        self.g = guard
        self.name = name

    def read16(self, a):
        self.g.say("cla", f"{self.name} read", f"{self.name} read by the CPU at 0x{a:04x} while it is the CLA's: 0")
        return 0

    def write16(self, a, v):
        self.g.say("cla", f"{self.name} written", f"{self.name} written by the CPU at 0x{a:04x} while it is the "
                   "CLA's: ignored")

    def peek16(self, a):
        return self.g.cpu.mem[a]


class _NotForTheCla:
    """What the CLA does not reach: its bus has the message RAMs, its data RAMs, the ADC results, the
    comparators and the ePWMs (TRM 10.2.2, 10.3, datasheet 7.6)."""

    def __init__(self, guard: "Guard"):
        self.g = guard

    def _say(self, a, what):
        name = next((n for lo, hi, _, n in DATA_RAMS + (PROG_RAM,) if lo <= a < hi), None)
        why = f"{name} belongs to the CPU" if name and a < PROG_RAM[0] else f"{name or 'the address'} is not on its bus"
        self.g.say("cla", f"cla {what} {name or a >> 6}", f"the CLA {what} 0x{a:04x}: {why}")

    def read16(self, a):
        self._say(a, "reads")
        return 0

    def write16(self, a, v):
        self._say(a, "writes")

    def peek16(self, a):
        return 0


class ClaBus:
    """Memory as the CLA sees it, for the interpreted CLA (the native one has the same tables)."""

    def __init__(self, guard: "Guard"):
        self.g = guard
        self.mem = guard.m.cpu.mem
        self.ptype = guard.cla_ptype
        self.io = guard.cla_io

    def rd16(self, a):
        if self.ptype[a >> 6] == IO:
            return self.io[a >> 6].read16(a) & M16
        return self.mem[a]

    def wr16(self, a, v):
        t = self.ptype[a >> 6]
        if t == RAM:
            self.mem[a] = v & M16
        elif t == IO:
            self.io[a >> 6].write16(a, v & M16)
        else:
            self.g.rom_write(a, v)


class Guard:
    def __init__(self, machine):
        self.m = m = machine
        self.cpu = cpu = m.cpu
        self.attr = bytearray(0x8000)
        self.cla_ptype = bytearray(0x400)
        self.cla_io: List[object] = [None] * 0x400
        self._names: Dict[int, object] = {}
        self._base = self._rules()
        self.nowhere = _Nowhere(self)
        self._owned = {lo: _ClaOwned(self, name) for lo, _, _, name in DATA_RAMS + (PROG_RAM,)}
        self._map_cpu()
        self.gaps = self._find_gaps()
        self._map_cla()
        cpu.rom_write = self.rom_write
        cpu.fetchable = self.fetchable
        cpu.on_illegal = self.illegal
        self.bus = ClaBus(self)

    # ----------------------------------------------------------------- tables
    def _rules(self) -> bytes:
        t = bytearray([ABSENT]) * 0x8000
        for lo, hi in ((0, 0x800), VECTORS, (0x1480, 0x1580)):
            t[lo:hi] = bytes(hi - lo)
        for name, base, size in BLOCKS:
            for a in range(base, base + size):
                # peripheral frame 2 ignores 32-bit accesses (TRM table 1-94)
                t[a] = ONLY16 if 0x7000 <= a else 0
                self._names[a] = name
            for off in PROTECTED.get(name, ()):
                t[base + off] |= PROT
            for off in MAYBE_PROTECTED.get(name, ()):
                t[base + off] |= MAYBE_PROT
        for a in range(0x6000, 0x6040):         # the eCAN's control and status registers (TRM 14.4.2)
            t[a] |= ONLY32
        return bytes(t)

    def _map_cpu(self) -> None:
        cpu, rules = self.cpu, self._base
        # all that build() did not map is a read-only page there
        real = ((0, 0xA000), (FLASH_BASE, FLASH_END), (OTP_BASE, OTP_END), (BOOT_ROM, 0x400000), (0x3F8000, 0x3F8800))
        at = 0
        for lo, hi in sorted(real) + [(0x400000, 0x400000)]:
            if at < lo:
                cpu.map(at, lo, IO, self.nowhere)
            at = hi
        for a in range(0, 0x8000, 64):
            if rules[a:a + 64] == bytes([ABSENT]) * 64:
                cpu.map(a, a + 64, IO, self.nowhere)
        cpu.map(*VECTORS, IO, _Vectors(self))
        cpu.map(*CLA_TO_CPU, ROM)
        cpu.map(0x0B00, 0x0B40, ROM)            # ADCRESULT0-15

    def _find_gaps(self) -> List[Tuple[int, int]]:
        out, start = [], None
        for a in range(0x8000):
            if self._base[a] & ABSENT:
                start = a if start is None else start
            elif start is not None:
                out.append((start, a - 1))
                start = None
        return out + [(0xA000, OTP_BASE - 1), (OTP_END, FLASH_BASE - 1), (0x3F8800, BOOT_ROM - 1)]

    def _map_cla(self) -> None:
        no = _NotForTheCla(self)
        for pg in range(0x400):
            a = pg << 6
            if a == 0x0B00 or CPU_TO_CLA[0] <= a < CPU_TO_CLA[1]:
                kind, io = ROM, None
            elif CLA_TO_CPU[0] <= a < CLA_TO_CPU[1]:
                kind, io = RAM, None
            elif 0x6400 <= a < 0x6480 or 0x6800 <= a < 0x69C0:       # the comparators and the ePWMs
                kind, io = IO, self.cpu.io[pg]
            else:
                kind, io = IO, no
            self.cla_ptype[pg], self.cla_io[pg] = kind, io
        self._no_cla = no

    # ------------------------------------------------------------------ state
    def reset(self) -> None:
        """The chip was reset: its peripherals have their reset values already."""
        self.memcfg(self.m.cla.read(0x11))
        self.clocks()

    def clocks(self) -> None:
        """PCLKCR0-3 were written: which blocks have their clock."""
        regs = self.m.sysctrl.regs
        self.attr[:] = self._base
        for name, (reg, bit) in CLOCKS.items():
            p, off = self.m.peripherals[name], not regs.get(reg, 0) >> bit & 1
            if off:
                for a in range(p.base, p.base + p.size):
                    self.attr[a] |= CLOCK
            if reg != PCLKCR1 or bit > 6:
                p.stop_clock(off)
        # TBCLKSYNC holds the time bases of all ePWMs (TRM table 1-15)
        sync = regs.get(PCLKCR0, 0) >> 2 & 1
        for k in range(1, 8):
            self.m.epwm[k].stop_clock(not (sync and regs.get(PCLKCR1, 0) >> (k - 1) & 1))
        for i in range(3):
            self.m.get("CPUTIMER").stop_timer(i, not regs.get(PCLKCR3, 0) >> (8 + i) & 1)

    def memcfg(self, v: int) -> None:
        """MMEMCFG was written: whose L1, L2 and L3 are (TRM 10.3.2, 10.3.3)."""
        cpu = self.cpu
        for lo, hi, bit, _ in DATA_RAMS + (PROG_RAM,):
            cla = bool(v >> bit & 1)
            if (cpu.ptype[lo >> 6] == IO) != cla:
                cpu.map(lo, hi, IO if cla else RAM, self._owned[lo] if cla else None)
                cpu.flush()
            if lo != PROG_RAM[0]:       # (the CLA only fetches from its program RAM)
                for pg in range(lo >> 6, hi >> 6):
                    self.cla_ptype[pg] = RAM if cla else IO
                    self.cla_io[pg] = None if cla else self._no_cla

    # ----------------------------------------------------------------- reports
    def say(self, kind: str, key: str, text: str, note: bool = False, pc: Optional[int] = None) -> None:
        if self.cpu.in_cla and "CLA" not in text:
            text = "by the CLA: " + text
            key = "cla " + key
        self.m.violation(kind, key, text, note=note, pc=pc)

    def reg(self, a: int) -> str:
        name = self._names.get(a)
        if name is None:
            return f"0x{a:04x}"
        p = self.m.peripherals[name]
        return f"{name}.{p.reg_name(a - p.base)}"

    def _meallow(self) -> int:
        cla = self.m.cla
        return self.cpu._core.meallow if cla._in_core else cla.meallow

    def access(self, a: int, v: Optional[int]) -> bool:
        """Whether an access to a register goes on: a read, or a write of ``v``."""
        at = self.attr[a]
        if not at:
            return True
        cpu = self.cpu
        did = "read" if v is None else "written"
        if at & ABSENT:
            self.missing(a, v)
            return False
        if at & CLOCK:
            name = self._names[a]
            self.say("clock", f"{name} {did}", f"{name}: {did} with its clock off (first {self.reg(a)})",
                     note=name not in CLOCK_STATED)
            return False
        if cpu.w32:
            if at & ONLY16:
                self.say("memory", f"32 {self._names[a]} {did}", f"{self.reg(a)}: 32-bit access, which peripheral "
                         "frame 2 ignores")
                return False
        elif at & ONLY32:
            # "could potentially corrupt the register contents or return false data"
            self.say("can", f"16 {did}", f"{self.reg(a)} {did} with a 16-bit access: the eCAN's control registers "
                     "want 32-bit ones", note=True)
        if v is not None and at & PROT and not (self._meallow() if cpu.in_cla else cpu.eallow):
            self.no_eallow(self.reg(a))
            return False
        if v is not None and at & MAYBE_PROT and not cpu.eallow:
            self.say("eallow", self.reg(a), f"{self.reg(a)} written without EALLOW, which it needs by the reference "
                     "manual but not by the datasheet", note=True)
        return True

    def no_eallow(self, reg: str) -> None:
        self.say("eallow", reg, f"{reg} written without {'MEALLOW' if self.cpu.in_cla else 'EALLOW'}: ignored")

    def missing(self, a: int, v: Optional[int]) -> None:
        did = "read" if v is None else "write"
        lo, hi = next(((x, y) for x, y in self.gaps if x <= a <= y), (a, a))
        sp = self.cpu.sp
        if not self.cpu.in_cla and sp - 2 <= a <= sp + 2:
            self.say("stack", "outside", f"the stack is outside the RAM: SP = 0x{sp:04x}")
            return
        self.say("memory", f"{did} {lo:06x}", f"{did} of 0x{a:06x}: nothing there (0x{lo:06x}-0x{hi:06x})")

    def rom_write(self, a: int, v: int) -> None:
        if CPU_TO_CLA[0] <= a < CPU_TO_CLA[1]:
            self.say("cla", "CPU to CLA", f"the CLA writes the CPU's message RAM (0x{a:04x}): ignored")
        elif CLA_TO_CPU[0] <= a < CLA_TO_CPU[1]:
            self.say("cla", "CLA to CPU", f"the CPU writes the CLA's message RAM (0x{a:04x}): ignored")
        elif 0x0B00 <= a < 0x0B40:
            self.say("memory", "ADCRESULT", f"ADC result register written (0x{a:04x}): read-only")
        else:
            where = "flash" if FLASH_BASE <= a < FLASH_END else "OTP" if OTP_BASE <= a < OTP_END else "boot ROM"
            self.say("flash", where, f"{where} written at 0x{a:06x} by a plain store: only TI's flash API programs it"
                     if where != "boot ROM" else f"boot ROM written at 0x{a:06x}")

    # --------------------------------------------------------------- execution
    def fetchable(self, pc: int) -> bool:
        """Whether the CPU can fetch code at ``pc``: not from peripherals, missing memory, the CLA's
        message RAMs and its blocks (reads 0: an illegal instruction)."""
        pc = self.cpu.where(pc)
        return self.cpu.ptype[pc >> 6] != IO and not (CLA_TO_CPU[0] <= pc < CPU_TO_CLA[1] or 0xB00 <= pc < 0xB40)

    def illegal(self, pc: int, w: int) -> None:
        if not self.fetchable(pc):
            text = f"jump to 0x{pc:06x}, where there is no code to fetch: an illegal instruction trap"
        else:
            text = f"illegal instruction 0x{w:04x} at 0x{pc:06x}"
        self.say("fault", f"illegal {pc >> 6}", text, pc=pc)

    def cla_illegal(self, pc: int, task: int) -> None:
        cfg = self.m.cla.read(0x11)
        why = "its program RAM is the CPU's (MMEMCFG.PROGE is 0)" if not cfg & 1 else f"illegal opcode at 0x{pc:04x}"
        self.say("fault", "cla illegal", f"the CLA halts in task {task}: {why}", pc=pc)

    # ----------------------------------------------------------------- PIE, ADC
    def pie_cleared(self, off: int, old: int, new: int) -> None:
        """PIEIERx (even) or PIEIFRx (odd) lost bits."""
        group = off // 2
        if off & 1:
            self.say("pie", "PIEIFR", f"PIEIFR{group} flag cleared by software: an interrupt may be lost "
                     "(TRM 1.6.3.1, rule 1)", note=True)
        elif not self.cpu.intm and not self.m.pie.ack >> (group - 1) & 1:
            self.say("pie", "PIEIER", f"PIEIER{group} bit cleared with interrupts on: one on its way is taken with "
                     "the wrong vector (TRM 1.6.3.2)", note=True)

    def lost_vector(self, k: int) -> None:
        self.say("pie", "vector", f"INT{k} taken with no enabled flag left in PIE group {k}: vector of INT{k}.1",
                 note=True)

    def adc(self, what: int, a: int = 0, b: int = 0) -> None:
        if what == 0:
            self.say("adc", "disabled", "conversion started with ADCCTL1.ADCENABLE off: nothing is converted")
        elif what == 1:
            self.say("adc", "power", f"the ADC converts while not powered up (ADCCTL1 = 0x{a:04x})")
        elif what == 2:
            self.say("adc", "1 ms", "first conversion less than 1 ms after the ADC's power-up")
        else:
            self.say("adc", f"acqps {b}", f"SOC{a}: ACQPS = {b} is an invalid sample window")

    def from_core(self, what: int, a: int, b: int, c: int) -> bool:
        """The native core's reports."""
        if what == ST_ACCESS:
            return self.access(a, None if b < 0 else b)
        if what == ST_MMEMCFG:
            self.memcfg(a)
        elif what == ST_PIE:
            self.pie_cleared(a, b, c)
        elif what == ST_VECTOR:
            self.lost_vector(a)
        elif what == ST_CLA_ILLEGAL:
            self.cla_illegal(a, b)
        elif what == ST_ADC:
            self.adc(a, b, c)
        return True


def enable(machine, seed: int = 0) -> None:
    """Make ``machine`` (an F2803x that has not run yet, on its final core) strict."""
    m = machine
    rnd = random.Random(seed)
    for lo, hi in POWER_ON_RAM:
        m.cpu.mem[lo:hi] = array("H", rnd.randbytes(2 * (hi - lo)))
    m.strict = True
    m.guard = g = Guard(m)
    core = m.cpu._core
    if core is not None:
        from . import _c28x
        _c28x.strict_enable(core, g.attr, g.cla_ptype, g.cla_io, g.from_core, m.clock.hz // 1000)
    m.cpu.flush()
    attach(m)


__all__ = ["CLOCKS", "Guard", "PROTECTED", "enable"]
