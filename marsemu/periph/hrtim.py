"""STM32G4 HRTIM: master and timers A-F as periodic counters.

What firmware driving a power stage needs from it, not the waveforms: each
running timer unit counts its period (``PERxR`` at f_HRTIM x 32 / 2^CKPSC, up or
up and down) and, when its counter reaches a compare value or rolls over, raises the
interrupt that is enabled for that and fires the ADC trigger outputs (``ADC1R..ADC4R``)
it is a source of, which start the conversions of the ADCs whose trigger is that
HRTIM output.  Compare and output registers are plain registers a plant model
reads (duty cycles, output enable).

Only what somebody listens to (an enabled interrupt or an ADC trigger source) gets a
clock event, so idle units cost nothing; the other flags of a unit come with the last
such event of its period.  A new period or compare value counts from the next period
on, as with the preload registers on; without the preload it would at once.
The whole timer is
off until a power-stage model sets :attr:`Hrtim.active` (tens of kHz of
interrupts slow the emulation down a lot); until then the ADCs convert once
when started, as without a trigger.

The fault inputs (RM0440, 28.3.17) are modelled for the comparators
(``FLTxSRC`` = 1): while one is active the outputs of the timers it is enabled
for (``FLTxR``) leave the run state and cannot be enabled again, and their lock
bits (``FLTxLCK``, ``FLTLCK``) keep the configuration until a reset.  Their pins,
filters and event counters are not, nor is their blanking: its window starts when the timer
that belongs to the input is reset or rolls over (28.3.17), so it does nothing while that
timer stands still, which is how the Venus E Mini's inverter leaves it.

The external events (28.3.8) are modelled for the comparators too: one that is active
resets the outputs which name it in ``RSTxyR``, as long as it is active or, on an edge,
once; the next set event turns them on again.  That is a cycle-by-cycle current limit.
A plant model, which knows a mean over the period and no edges, asks :meth:`Hrtim.take_cut`
which outputs were reset.  Not modelled: the events' digital filters, blanking and windows
(``EECR3``, ``EExFR``), outputs they set, counters they reset and captures.
"""
from __future__ import annotations

from typing import Callable, Dict, List, Optional

from .n32g45x import Base

UNITS = "MABCDEF"
#: ADC trigger register bits per source unit: compare 1-4, period, reset and roll-over (RM0440, 28.5.71 and 72)
_TRG_BITS_13 = {"M": (0, 1, 2, 3, 4), "A": (None, None, 11, 12, 13, 14), "B": (None, None, 16, 17, 18, 19),
                "C": (None, None, 21, 22, 23), "D": (None, None, 25, 26, 27), "E": (None, None, 29, 30, 31),
                "F": (None, 10, 15, 20, 24, 28)}
_TRG_BITS_24 = {"M": (0, 1, 2, 3, 4), "A": (None, 10, None, 12, 13), "B": (None, 14, None, 16, 17),
                "C": (None, 18, None, 20, 21, 22), "D": (None, 23, None, 25, 26, 27), "E": (None, 28, 29, 30, None, 31),
                "F": (None, 11, 15, 19, 24)}
#: comparator on fault input 1-6 with FLTxSRC = 1 (RM0440, table 84)
FAULT_COMP = (2, 4, 6, 1, 3, 5)
#: comparators on external event 1-10 by EExSRC (RM0440, table 223); the others are timers' and the ADCs' watchdogs'
EVENT_COMP = ({1: 2}, {1: 4}, {1: 6}, {1: 1, 2: 5}, {1: 3, 2: 7}, {1: 2, 2: 1}, {1: 4}, {1: 6, 2: 3}, {1: 5, 3: 4}, {1: 7})
#: two events closer than the CPU's interrupt entry (12 cycles) are one for it: a compare value next to the
#: turning point of a counter that goes up and down
MERGE = 12
#: TIMxISR and TIMxDIER: compare 1-4, repetition, update, reset or roll-over
CMP, REP, UPD, RST = 0xF, 1 << 4, 1 << 6, 1 << 13


class HrtimUnit(Base):
    """One HRTIM timer unit (``HRTIM_Master`` or ``HRTIM_TIMx``)."""

    pure_reads = (0x10,)

    def __init__(self, machine, name, base, key: str):
        self.key = key
        self.ev = None
        self.periods = 0            # so often its last event came
        self.hrtim: Optional["Hrtim"] = None
        #: clock events every ``divider`` periods (a slower stand-in for a fast unit)
        self.divider = 1
        super().__init__(machine, name, base)
        self.register_levels()

    # timer registers: CR 0x00, ISR 0x04, ICR 0x08, DIER 0x0C, CNT 0x10, PER 0x14, REP 0x18, CMP1 0x1C,
    # CMP1C 0x20, CMP2 0x24, CMP3 0x28, CMP4 0x2C, CR2 0x6C
    CMP_OFF = (0x1C, 0x24, 0x28, 0x2C)

    def period_ticks(self) -> int:
        return self.regs.get(0x14, 0) & 0xFFFF

    def ckpsc(self) -> int:
        return self.regs.get(0x00, 0) & 7

    def period_cycles(self) -> float:
        """Period in f_HRTIM (= CPU) cycles; counting up and down takes two ``PERxR``."""
        per = self.period_ticks()
        if self.key != "M" and self.regs.get(0x6C, 0) & 0x10:       # TIMxCR2.UDM
            per *= 2
        return per * (1 << self.ckpsc()) / 32.0 if per else 0.0

    def frequency(self) -> float:
        c = self.period_cycles()
        return self.m.clock.hz / c if c else 0.0

    def compare(self, n: int) -> int:
        return self.regs.get(self.CMP_OFF[n - 1], 0) & 0xFFFF

    def duty(self, n: int) -> float:
        """Compare n as a fraction of the period."""
        per = self.period_ticks()
        return min(1.0, self.compare(n) / per) if per else 0.0

    def level(self):
        isr = self.regs.get(0x04, 0)
        ier = self.regs.get(0x0C, 0)
        on = isr & ier & (CMP | REP | UPD | (RST if self.key != "M" else 0))
        if self.key == "M" and self.hrtim:      # DLLRDY and BMPER have the master's interrupt
            common = self.hrtim.common
            on |= common.regs.get(common.ISR, 0) & common.regs.get(common.IER, 0) & 0x30000
        return {n: bool(on) for n in self.irqs}

    def reset(self):
        super().reset()
        if self.ev is not None:
            self.ev.cancel()
        #: the pending event, whether the counter runs and whether somebody listens to it
        self.ev, self._on, self._heard = None, False, False
        self._t0 = 0.0              # when the running period began
        self._points: list = []     # (cycles into the period, flags, ADC triggers) of its events
        self._i, self._length, self._stale = 0, 0.0, False
        self._left = 1              # roll-overs until the repetition event

    def _tick(self) -> float:
        return (1 << self.ckpsc()) / 32.0

    def counter(self) -> int:
        """CNTxR: where the counter is now."""
        c = self.period_cycles()
        if not self._on or not c:
            return self.regs.get(0x10, 0)
        n, per = int((self.m.now() - self._t0) % c / self._tick()), self.period_ticks()
        return 2 * per - n if n > per else n

    def read32(self, off):
        return self.counter() if off == 0x10 else self.regs.get(off, 0)

    def write32(self, off, v):
        old, hrtim = self.regs.get(off, 0), self.hrtim
        if off == 0x08:  # ICR: write 1 to clear
            self.regs[0x04] = self.regs.get(0x04, 0) & ~v
            return
        if off == 0x04 or off == 0x68 and old >> 31:        # FLTxR with FLTLCK set
            return
        if off == 0x10 and self._on:                        # only while the timer is stopped (28.5.16)
            return
        self.regs[off] = v
        if not hrtim:
            return
        if off == 0x00 and self.key == "M" or off == 0x0C:
            if v != old:
                hrtim.update()
                if off and self._on:
                    self.listen()
        elif off in (0x00, 0x14, 0x6C) or off in self.CMP_OFF:
            if self.ev is not None and not self._stale and self.m.now() < int(self._t0):
                self.ev.cancel()                            # this period's events are over, the next one is planned
                self.ev = self.m.clock.at(int(self._t0), self._reload, self.name)
            self._stale = True                              # seen at the next period
            if self._heard and self.ev is None:
                self.listen()
        elif off in (0x64, 0x68):                           # OUTxR, FLTxR
            hrtim.apply_faults()
        elif self.m.strict and v and (off in (0x4C, 0x50) or off in (0x3C, 0x44) and v & 0x7FE00000):
            hrtim.unmodelled(f"{self.name} {'sets outputs on external events' if off < 0x4C else 'filters external events'}")

    # clock
    def running(self) -> bool:
        return bool(self.hrtim and self.hrtim.active and self.hrtim.enabled(self.key))

    def start(self) -> None:
        """The counter runs, from the value in CNTxR."""
        self._on, self._left = True, self._repeat()
        self._t0 = self.m.now() - self.regs.get(0x10, 0) * self._tick()
        master = self.hrtim.units["M"]
        by = self.regs.get(0x54, 0) >> 4 & 0x1F             # RSTxR: reset by the master's period, compare 1-4
        if self.key != "M" and by and master._on:
            n = (by & -by).bit_length() - 1
            self._t0 = master._t0 + (master.compare(n) * master._tick() if n else 0)
        self.listen()

    def _catch_up(self) -> None:
        """Deliver what came due earlier in the running slice: the clock does so only at its end."""
        while self.ev is not None and self.ev.when <= self.m.now():
            self.ev.cancel()
            self.ev.fn()

    def stop(self) -> None:
        self._catch_up()
        if self._on:
            self.regs[0x10] = self.counter()                # it stops where it is
        self._on = False
        if self.ev is not None:
            self.ev.cancel()
            self.ev = None

    def _repeat(self) -> int:
        """REPxR: a repetition event comes every that many roll-overs (28.3.4)."""
        return (self.regs.get(0x18, 0) & 0xFF) + 1

    def restart(self) -> None:
        """A software reset (CR2.TxRST): the counter goes on from 0."""
        self._catch_up()
        self.regs[0x10] = 0
        if self._on:
            self._t0 = float(self.m.now())
            self.listen()

    def listen(self) -> None:
        """Look again at who wants which events, and schedule the next one."""
        self._catch_up()
        if self.ev is not None:
            self.ev.cancel()
            self.ev = None
        self._heard = self._on and self.hrtim.listened(self)
        if not self._heard:
            return
        self._plan()
        if not self._points:
            return
        now, step = self.m.now(), self._length
        self._t0 += (now - self._t0) // step * step
        self._i = 0
        while int(self._t0 + self._points[self._i][0]) <= now:
            self._i += 1
            if self._i == len(self._points):
                self._i, self._t0 = 0, self._t0 + step
        self.ev = self.m.clock.at(int(self._t0 + self._points[self._i][0]), self._event, self.name)

    def _plan(self) -> None:
        """The events of a period, from the registers."""
        self._stale = False
        length, per, tick = self.period_cycles(), self.period_ticks(), self._tick()
        self._length, self._points = length * self.divider, []
        if not length:
            return
        get = self.regs.get
        both = self.key != "M" and get(0x6C, 0) & 0x10      # TIMxCR2.UDM
        masks, ier = self.hrtim.trigger_masks(self.key), get(0x0C, 0)
        points: Dict[float, list] = {}

        def add(at, bits, mask):
            p = points.setdefault(at, [0, 0])
            p[0] |= bits
            p[1] |= mask
        silent = 0
        for n in range(4):
            c = self.compare(n + 1)
            if c > per:                                     # never reached
                continue
            if not ier >> n & 1 and not masks[n]:
                silent |= 1 << n
                continue
            up = c * tick
            add(up, 1 << n, masks[n])
            down = length - up                              # the same value again, on the way down
            if both and down - up >= MERGE and up + length - down >= MERGE:
                add(down, 1 << n, masks[n])
        # the roll-over: at 0, at PERxR or at both (28.3.6, TIMxCR2.ROM and ADROM).  The updates' sources other than
        # TIMxCR.TxRSTU are taken to come with the repetition
        roll = REP | UPD if self.key == "M" else REP | UPD | RST
        cr2 = get(0x6C, 0) if both else 0x440
        for at, sel in ((length, 1), (length / 2, 2)):
            bits = roll if ier & roll and cr2 >> 6 & 3 in (0, sel) else 0
            mask = masks[4] if cr2 >> 10 & 3 in (0, sel) else 0
            if bits or mask:
                add(at, bits, mask)
        if not ier & roll:
            silent |= roll
        if not points and self.hrtim.period_listeners:
            add(length, 0, 0)
        self._points = [(at, *points[at]) for at in sorted(points)]
        if self._points:
            at, bits, mask = self._points[-1]
            self._points[-1] = (at, bits | silent, mask)

    def _reload(self) -> None:
        """A period begins whose registers were written after the last event of the one before."""
        self._plan()
        self._i, points = 0, self._points
        self.ev = self.m.clock.at(int(self._t0 + points[0][0]), self._event, self.name) if points else None

    def _event(self) -> None:
        # The hot path of a power stage (tens of kHz): keep it short.
        hrtim, points = self.hrtim, self._points
        i = self._i
        _, bits, mask = points[i]
        i += 1
        if i == len(points):
            i = 0
            self.periods += 1
            self._t0 += self._length
            last = True
        else:
            last = False
        regs = self.regs
        if bits & REP:
            self._left -= self.divider
            if self._left > 0:                          # UPD too, unless TxRSTU makes one of each roll-over
                bits &= ~(REP if regs.get(0x00, 0) & 1 << 18 and self.key != "M" else REP | UPD)
            else:
                self._left = self._repeat()
        regs[0x04] = regs.get(0x04, 0) | bits
        if last and self._stale:
            self._plan()
            points = self._points
        self._i = i
        self.ev = self.m.clock.at(int(self._t0 + points[i][0]), self._event, self.name) if points else None
        if bits & regs.get(0x0C, 0):
            self.update_irq()
        if mask:
            hrtim.fire_triggers(mask)
        if last:
            for fn in hrtim.period_listeners:
                fn(self)


class HrtimCommon(Base):
    """``HRTIM_Common``: output enables, ADC triggers, the calibration of the DLL and the fault inputs' registers."""

    pure_reads = (0x14, 0x18, 0x1C)
    #: FLTINR1 to 4
    FLTINR = (0x50, 0x54, 0x88, 0x8C)
    EECR1, EECR2, EECR3 = 0x30, 0x34, 0x38
    CR2, ISR, ICR, IER, OENR, ODISR, ODSR, DLLCR = 0x04, 0x08, 0x0C, 0x10, 0x14, 0x18, 0x1C, 0x4C
    #: ISR: a calibration of the DLL has ended
    DLLRDY = 1 << 16
    #: HRTIM clocks it takes (the shortest period of repeated ones, RM0440 28.5.75; how long is not given)
    CAL_CLOCKS = 2048

    def __init__(self, machine, name, base):
        #: output enable bits (OENR/ODISR): TA1 bit 0, TA2 1, TB1 2, ... TF2 11
        self.outputs = 0
        self.hrtim: Optional["Hrtim"] = None
        self._cal = None
        super().__init__(machine, name, base)
        self.register_levels()

    def reset(self):
        super().reset()
        self.outputs = 0
        if self.hrtim:
            self.hrtim.faulted = self.hrtim.fault_inputs = self.hrtim._cut = 0
            self.hrtim.event_setup()
        if self._cal:
            self._cal.cancel()
        self._cal = None

    def level(self):
        # the faults only: RM0440, 28.3.22
        return {n: bool(self.regs.get(self.ISR, 0) & self.regs.get(self.IER, 0) & 0x7F) for n in self.irqs}

    def update_irq(self) -> None:
        super().update_irq()
        if self.hrtim:                          # the DLL's and the burst mode's requests
            self.hrtim.units["M"].update_irq()

    def _calibrated(self) -> None:
        self._cal = None
        self.flag(self.DLLRDY)

    def flag(self, bits: int) -> None:
        """Set interrupt flags."""
        self.regs[self.ISR] = self.regs.get(self.ISR, 0) | bits
        self.update_irq()

    def read32(self, off):
        if off == self.OENR:
            return self.outputs
        if off == self.ODSR:
            return self.hrtim.faulted if self.hrtim else 0
        if off in (self.ODISR, self.CR2, self.ICR):  # write only
            return 0
        return self.regs.get(off, 0)

    def write32(self, off, v):
        h = self.hrtim
        if off == self.OENR:
            self.outputs |= v & 0xFFF
            if h:
                h.faulted &= ~v
                h.apply_faults()
        elif off == self.ODISR:             # out of the fault state too
            self.outputs &= ~v & 0xFFF
            if h:
                h.faulted &= ~v
        elif off == self.CR2:               # software updates need nothing here: see the module doc
            for i, key in enumerate(UNITS if h else ""):
                if v >> 8 + i & 1:
                    h.units[key].restart()
        elif off == self.ICR:
            self.regs[self.ISR] = self.regs.get(self.ISR, 0) & ~v
        elif off not in (self.ISR, self.ODSR):
            if off in self.FLTINR and h:
                keep = h.fault_locked(off)
                v = v & ~keep | self.regs.get(off, 0) & keep
            old = self.regs.get(off, 0)
            self.regs[off] = v & ~1 if off == self.DLLCR else v
            # CAL starts one, CALEN repeated ones: only the first is modelled
            if off == self.DLLCR and v & 3 and self._cal is None:
                self._cal = self.m.clock.after(self.CAL_CLOCKS, self._calibrated, "hrtim-dll")
            if off == self.IER:
                self.update_irq()
            elif off in self.FLTINR and h:
                h.fault_setup()
            elif 0x3C <= off <= 0x48 and h and v != old:
                h.update()
                for u in h.units.values():
                    if u._on:
                        u.listen()
            elif self.EECR1 <= off <= self.EECR3 and h:
                h.event_setup()


class Hrtim:
    """Ties the units together with ``HRTIM_Common``: enables (master MCR),
    ADC triggers (ADC1R-ADC4R) and listeners for plant models."""

    def __init__(self, machine):
        self.m = machine
        self._active = False
        bus = machine.bus
        self.units: Dict[str, HrtimUnit] = {}
        for k in UNITS:
            u = bus.get("HRTIM_Master" if k == "M" else f"HRTIM_TIM{k}")
            u.hrtim = self
            self.units[k] = u
        self.common = bus.get("HRTIM_Common")
        self.common.hrtim = self
        #: called with (trigger number 1-4) when an HRTIM ADC trigger fires
        self.adc_listeners: List[Callable[[int], None]] = []
        #: called with the unit after each period of a running unit
        self.period_listeners: List[Callable[[HrtimUnit], None]] = []
        #: outputs in the fault state (ODSR), the same bits as :attr:`outputs`
        self.faulted = 0
        #: active fault inputs, FLT1 = bit 0
        self.fault_inputs = 0
        #: comparator -> [(external event, active low, EExSNS)]
        self._events: Dict[int, list] = {}
        #: level-sensitive external events that are active, event 1 = bit 0
        self.events = 0
        #: outputs that external events have reset since the last :meth:`take_cut`
        self._cut = 0

    def unmodelled(self, what: str) -> None:
        self.m.violation("unmodelled", f"HRTIM {what}", f"{what}: marsemu does not model that", note=True)

    @property
    def outputs(self) -> int:
        """The enabled outputs, see :class:`HrtimCommon`, that are on their pins."""
        out, pins = self.common.outputs, self.m.pins
        return pins.hrtim(out) if out and pins is not None else out

    @outputs.setter
    def outputs(self, bits: int) -> None:
        self.common.outputs = bits

    # -- external events
    def event_setup(self) -> None:
        """EECRx changed: which comparators are on which external events."""
        r = self.common.regs
        comp = self.m.bus.peripherals.get("COMP")
        self._events, self.events = {}, 0
        for n in range(10):
            v = r.get(self.common.EECR1, 0) >> 6 * n if n < 5 else r.get(self.common.EECR2, 0) >> 6 * (n - 5)
            k = EVENT_COMP[n].get(v & 3)
            if k is not None:
                low, sens = v >> 2 & 1, v >> 3 & 3
                self._events.setdefault(k, []).append((n, low, sens))
                if not sens and comp is not None and comp.output(k) != bool(low):
                    self.events |= 1 << n
        if self.m.strict and r.get(self.common.EECR3, 0) & 0x0F3CF3CF:
            self.unmodelled("the digital filter of external events 6 to 10")

    def _resets(self, events: int) -> int:
        """The outputs of running timers that these external events reset (RSTxyR bits 21 to 30)."""
        out = 0
        for i, key in enumerate("ABCDEF"):
            if self.enabled(key):                       # a stopped timer discards them (28.3.8)
                regs = self.units[key].regs
                out |= (bool(regs.get(0x40, 0) >> 21 & events) | bool(regs.get(0x48, 0) >> 21 & events) << 1) << 2 * i
        return out

    def take_cut(self) -> int:
        """The outputs (bits as in :attr:`outputs`) that an external event has reset since
        the last call, or still holds."""
        cut, self._cut = self._cut, 0
        return cut | self._resets(self.events) if self.events else cut

    # -- fault inputs
    def fault_locked(self, off: int) -> int:
        """The bits of a fault input register (FLTINR1-4) that are read-only: FLTxLCK
        locks FLTxE, P, SRC, F, BLK and itself until a reset."""
        r = self.common.regs
        mask = 0
        for n in range(1, 7):
            second = n > 4                              # inputs 5 and 6 are in FLTINR2 and 4
            pos = 8 * (n - (5 if second else 1))
            if not r.get(0x54 if second else 0x50, 0) >> pos + 7 & 1:
                continue
            if off == (0x54 if second else 0x50):
                mask |= 0xFF << pos
            elif off == (0x8C if second else 0x88):
                mask |= 3 << pos                        # BLKE, BLKS
            if off == 0x54:
                mask |= 1 << 15 + n                     # SRC[1]
        return mask

    def _fault_bits(self, n: int) -> int:
        """FLTxE, FLTxP, FLTxSRC[1:0] of fault input ``n`` (1-6) as bits 0-3."""
        r = self.common.regs
        v = r.get(0x50, 0) >> 8 * (n - 1) if n < 5 else r.get(0x54, 0) >> 8 * (n - 5)
        return v & 7 | (r.get(0x54, 0) >> 15 + n & 1) << 3

    def fault_setup(self) -> None:
        """The configuration changed: check it, and look at the inputs again."""
        comp = self.m.bus.peripherals.get("COMP")
        for n in range(1, 7):
            bits = self._fault_bits(n)
            if bits & 1 and self.m.strict and bits >> 2 != 1:
                self.m.violation("unmodelled", f"HRTIM_FLT{n}", f"HRTIM fault input {n} is on, but marsemu models the "
                                 "comparators as sources only", note=True)
            k = FAULT_COMP[n - 1]
            self._fault_input(n, bits & 1 and bits >> 2 == 1 and comp is not None and comp.output(k) == bool(bits & 2))

    def comp_output(self, k: int, level: bool) -> None:
        """The output of comparator ``k`` changed."""
        if k in FAULT_COMP:
            n = FAULT_COMP.index(k) + 1
            bits = self._fault_bits(n)
            if bits & 1 and bits >> 2 == 1:
                self._fault_input(n, level == bool(bits & 2))
        for n, low, sens in self._events.get(k, ()):
            if not sens:
                active = level != bool(low)
                self.events = self.events & ~(1 << n) | active << n
            else:
                active = sens >> (0 if level else 1) & 1        # rising, falling or both edges, whatever EExPOL says
            if active:
                self._cut |= self._resets(1 << n)

    def _fault_input(self, n: int, active) -> None:
        bit = 1 << n - 1
        if bool(active) == bool(self.fault_inputs & bit):
            return
        self.fault_inputs ^= bit
        if active:
            self.apply_faults()
            self.common.flag(1 << (n - 1 if n < 6 else 6))   # bit 5 is SYSFLT

    def apply_faults(self) -> None:
        """Take the running outputs of the timers with an active fault input to the
        fault state; one whose FAULTx bits (OUTxR) are 0 ignores it."""
        common = self.common                            # whatever is on a pin
        if not self.fault_inputs or not common.outputs:
            return
        for i, key in enumerate("ABCDEF"):
            regs = self.units[key].regs
            if not regs.get(0x68, 0) & 0x3F & self.fault_inputs:
                continue
            out = regs.get(0x64, 0)
            hit = (bool(out & 0x30) | bool(out & 0x300000) << 1) << 2 * i & common.outputs
            common.outputs &= ~hit
            self.faulted |= hit

    @property
    def active(self) -> bool:
        """Whether the timer units run (see the module doc)."""
        return self._active

    @active.setter
    def active(self, on: bool) -> None:
        self._active = bool(on)
        self.update()

    def enabled(self, key: str) -> bool:
        mcr = self.units["M"].regs.get(0x00, 0)
        return bool(mcr >> (16 + UNITS.index(key)) & 1)

    def _trg_regs(self):
        return [self.common.regs.get(0x3C + 4 * i, 0) for i in range(4)]

    def trigger_masks(self, key: str) -> List[int]:
        """ADC triggers (bit i = ADC(i+1)R) that compare 1-4 and the period of unit ``key`` are a source of."""
        masks = [0] * 5             # the roll-over with the period
        for i, reg in enumerate(self._trg_regs()):
            for n, b in enumerate((_TRG_BITS_13 if i in (0, 2) else _TRG_BITS_24)[key]):
                if b is not None and reg >> b & 1:
                    masks[min(n, 4)] |= 1 << i
        return masks

    def fire_triggers(self, mask: int) -> None:
        listeners = self.adc_listeners
        for i in range(4):
            if mask >> i & 1:
                for fn in listeners:
                    fn(i + 1)

    def listened(self, u: HrtimUnit) -> bool:
        return bool(u.regs.get(0x0C, 0) & (CMP | REP | UPD | RST) or any(self.trigger_masks(u.key)) or self.period_listeners)

    def update(self) -> None:
        """Timers were switched on or off (the master first: it resets others)."""
        for u in self.units.values():
            if u.running() != u._on:
                u.stop() if u._on else u.start()


__all__ = ["Hrtim", "HrtimCommon", "HrtimUnit"]
