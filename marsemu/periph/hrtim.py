"""STM32G4 HRTIM: master and timers A-F as periodic counters.

What firmware driving a power stage needs from it, not the waveforms: each
running timer unit counts its period (``PERxR`` at f_HRTIM x 32 / 2^CKPSC),
sets its compare/period/repetition flags once per period and raises its
interrupt when enabled, and fires the ADC trigger outputs (``ADC1R..ADC4R``)
it is a source of, which start the conversions of the ADCs whose regular
trigger is that HRTIM output.  Compare and output registers are plain
registers a plant model reads (duty cycles, output enable).

Only units somebody listens to (an enabled interrupt or an ADC trigger
source) get clock events, so idle units cost nothing.  The whole timer is
off until a power-stage model sets :attr:`Hrtim.active` (tens of kHz of
interrupts slow the emulation down a lot); until then the ADCs convert once
when started, as without a trigger.

The fault inputs (RM0440, 28.3.17) are modelled for the comparators
(``FLTxSRC`` = 1): while one is active the outputs of the timers it is enabled
for (``FLTxR``) leave the run state and cannot be enabled again, and their lock
bits (``FLTxLCK``, ``FLTLCK``) keep the configuration until a reset.  Their pins,
filters, blanking and event counters are not.
"""
from __future__ import annotations

from typing import Callable, Dict, List, Optional

from .n32g45x import Base

UNITS = "MABCDEF"
#: ADC trigger register bits per source unit: compare 1-4, period (master: bits 0-4)
_TRG_BITS_13 = {"M": (0, 1, 2, 3, 4), "A": (None, 10, 11, 12, 13), "B": (None, 15, 16, 17, 18),
                "C": (None, 20, 21, 22, 23), "D": (None, 24, 25, 26, 27), "E": (None, 28, 29, 30, 31)}
_TRG_BITS_24 = {"M": (0, 1, 2, 3, 4), "A": (None, 10, 11, 12, None), "B": (None, 14, 15, 16, None),
                "C": (None, 18, 19, 20, None), "D": (None, 21, 22, 23, None), "E": (None, 24, 25, 26, None),
                "F": (None, 28, 29, 30, 31)}
#: comparator on fault input 1-6 with FLTxSRC = 1 (RM0440, table 84)
FAULT_COMP = (2, 4, 6, 1, 3, 5)


class HrtimUnit(Base):
    """One HRTIM timer unit (``HRTIM_Master`` or ``HRTIM_TIMx``)."""

    pure_reads = (0x10,)

    def __init__(self, machine, name, base, key: str):
        self.key = key
        self.ev = None
        self.periods = 0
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
        on = isr & ier & 0x7F
        if self.key == "M" and self.hrtim:      # DLLRDY and BMPER have the master's interrupt
            common = self.hrtim.common
            on |= common.regs.get(common.ISR, 0) & common.regs.get(common.IER, 0) & 0x30000
        return {n: bool(on) for n in self.irqs}

    def read32(self, off):
        if off == 0x10 and self.ev is not None:  # counter: position in the current period
            c = self.period_cycles()
            if c:
                frac = ((self.m.clock.cycles - self._t0) % c) / c
                return int(frac * self.period_ticks())
        return self.regs.get(off, 0)

    def write32(self, off, v):
        if off == 0x08:  # ICR: write 1 to clear
            self.regs[0x04] = self.regs.get(0x04, 0) & ~v
            return
        if off == 0x04 or off == 0x68 and self.regs.get(off, 0) >> 31:       # FLTxR with FLTLCK set
            return
        self.regs[off] = v
        if off in (0x00, 0x0C, 0x14, 0x6C) and self.hrtim:
            self.hrtim.update()
        elif off in (0x64, 0x68) and self.hrtim:         # OUTxR, FLTxR
            self.hrtim.apply_faults()

    # clock
    def running(self) -> bool:
        return bool(self.hrtim and self.hrtim.active and self.hrtim.enabled(self.key))

    def start(self) -> None:
        if self.ev is not None:
            return
        self._t0 = self.m.clock.cycles
        self._acc = 0.0
        self._schedule()

    def stop(self) -> None:
        if self.ev is not None:
            self.ev.cancel()
            self.ev = None

    def _schedule(self) -> None:
        c = self.period_cycles()
        if c <= 0:
            self.ev = None
            return
        self._acc += c * self.divider
        n = int(self._acc)
        self._acc -= n
        self.ev = self.m.clock.after(max(n, 1), self._period, self.name)

    def _period(self) -> None:
        # The hot path of a power stage (tens of kHz): keep it to dict lookups.
        self.ev = None
        hrtim = self.hrtim
        if not (hrtim and hrtim._active and hrtim.enabled(self.key)):
            return
        self.periods += 1
        # compare 1-4 (bits 0-3), repetition (bit 4), update (bit 6) once per period
        regs = self.regs
        regs[0x04] = regs.get(0x04, 0) | 0x5F
        irq = regs.get(0x0C, 0) & 0x7F
        if irq:
            self.update_irq()
        mask = hrtim.trigger_mask(self.key)
        if mask:
            hrtim.fire_triggers(mask)
        listeners = hrtim.period_listeners
        for fn in listeners:
            fn(self)
        if irq or mask or listeners:
            self._schedule()


class HrtimCommon(Base):
    """``HRTIM_Common``: output enables, ADC triggers, the calibration of the DLL and the fault inputs' registers."""

    pure_reads = (0x14, 0x18, 0x1C)
    #: FLTINR1 to 4
    FLTINR = (0x50, 0x54, 0x88, 0x8C)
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
            self.hrtim.faulted = self.hrtim.fault_inputs = 0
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
        elif off == self.ICR:
            self.regs[self.ISR] = self.regs.get(self.ISR, 0) & ~v
        elif off not in (self.ISR, self.ODSR):
            if off in self.FLTINR and h:
                keep = h.fault_locked(off)
                v = v & ~keep | self.regs.get(off, 0) & keep
            self.regs[off] = v & ~1 if off == self.DLLCR else v
            # CAL starts one, CALEN repeated ones: only the first is modelled
            if off == self.DLLCR and v & 3 and self._cal is None:
                self._cal = self.m.clock.after(self.CAL_CLOCKS, self._calibrated, "hrtim-dll")
            if off == self.IER:
                self.update_irq()
            elif off in self.FLTINR and h:
                h.fault_setup()
            elif 0x3C <= off <= 0x48 and h:
                h.update()


class Hrtim:
    """Ties the units together with ``HRTIM_Common``: enables (master MCR),
    ADC triggers (ADC1R-ADC4R) and listeners for plant models."""

    def __init__(self, machine):
        self.m = machine
        self._active = False
        self._mask_state = None
        self._masks: Dict[str, int] = {}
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

    @property
    def outputs(self) -> int:
        """The enabled outputs, see :class:`HrtimCommon`, that are on their pins."""
        out, pins = self.common.outputs, self.m.pins
        return pins.hrtim(out) if out and pins is not None else out

    @outputs.setter
    def outputs(self, bits: int) -> None:
        self.common.outputs = bits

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
        if not self.fault_inputs or not self.outputs:
            return
        for i, key in enumerate("ABCDEF"):
            regs = self.units[key].regs
            if not regs.get(0x68, 0) & 0x3F & self.fault_inputs:
                continue
            out = regs.get(0x64, 0)
            hit = (bool(out & 0x30) | bool(out & 0x300000) << 1) << 2 * i & self.outputs
            self.outputs &= ~hit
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

    def _trg_mask(self, key: str) -> int:
        mask = 0
        for i, reg in enumerate(self._trg_regs()):
            bits = (_TRG_BITS_13 if i in (0, 2) else _TRG_BITS_24).get(key, ())
            for b in bits:
                if b is not None and reg >> b & 1:
                    mask |= 1 << i
        return mask

    def trigger_mask(self, key: str) -> int:
        """ADC triggers (bit i = ADC(i+1)R) unit ``key`` is a source of.

        Cached per value of the four trigger registers: they are set once at
        start-up, and this runs every period."""
        r = self.common.regs
        state = (r.get(0x3C, 0), r.get(0x40, 0), r.get(0x44, 0), r.get(0x48, 0))
        if state != self._mask_state:
            self._mask_state = state
            self._masks = {k: self._trg_mask(k) for k in UNITS}
        return self._masks[key]

    def fire_triggers(self, mask: int) -> None:
        listeners = self.adc_listeners
        for i in range(4):
            if mask >> i & 1:
                for fn in listeners:
                    fn(i + 1)

    def listened(self, u: HrtimUnit) -> bool:
        return bool(u.regs.get(0x0C, 0) & 0x7F) or bool(self.trigger_mask(u.key)) or bool(self.period_listeners)

    def update(self) -> None:
        for u in self.units.values():
            if self._active and u.running() and self.listened(u):
                u.start()
            else:
                u.stop()

    def unit_period(self, u: HrtimUnit) -> None:
        mask = self.trigger_mask(u.key)
        if mask:
            self.fire_triggers(mask)
        for fn in self.period_listeners:
            fn(u)


__all__ = ["Hrtim", "HrtimCommon", "HrtimUnit"]
