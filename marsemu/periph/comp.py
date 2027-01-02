"""STM32G4 comparators (COMP1-7) and the DACs that set their thresholds.

A comparator compares a pin with a DAC channel; its output goes to an EXTI
line and to the HRTIM's fault inputs and external events (RM0440, 24.3, tables 84 and
223).  Board models
say what is on a pin with :meth:`Comp.drive`, in 12-bit counts of VREF+, the
unit of the DACs and of the ADC channels.

The hysteresis is below the threshold: the output goes high above it and low once the
pin is that much lower (24.3.5).

Not modelled: blanking, inverting inputs other than a DAC, the lines to other timers.
"""
from __future__ import annotations

from typing import Dict, Optional

from .n32g45x import Base

#: non-inverting input by INPSEL (RM0440, table 199)
INP = (("PA1", "PB1"), ("PA7", "PA3"), ("PA0", "PC1"), ("PB0", "PE7"), ("PB13", "PD12"), ("PB11", "PD11"),
       ("PB14", "PD14"))
#: inverting input, INMSEL 4 and 5: (DAC, channel) (RM0440, table 200)
INM_DAC = ((("DAC3", 1), ("DAC1", 1)), (("DAC3", 2), ("DAC1", 2)), (("DAC3", 1), ("DAC1", 1)),
           (("DAC3", 2), ("DAC1", 1)), (("DAC4", 1), ("DAC1", 2)), (("DAC4", 2), ("DAC2", 1)),
           (("DAC4", 1), ("DAC2", 1)))
#: EXTI line of each output (RM0440, table 101); COMP6 and 7 are in the second bank, which marsemu's EXTI lacks
EXTI_LINE = (21, 22, 29, 30, 31, None, None)
#: hysteresis per step of CxCSR.HYST, mV (datasheet, table 79, typical)
HYST_MV = 9
LOCK, VALUE, POL = 1 << 31, 1 << 30, 1 << 15


class DacG4(Base):
    """DAC of the STM32G4: a holding register reaches the output at once, or with
    the trigger on (CR.TENx) at the trigger, of which the software's is modelled."""

    #: holding registers: offset -> (channel, position, bits missing below 12) of the values in it
    HOLD = {0x08: ((0, 0, 0),), 0x0C: ((0, 4, 0),), 0x10: ((0, 0, 4),),
            0x14: ((1, 0, 0),), 0x18: ((1, 4, 0),), 0x1C: ((1, 0, 4),),
            0x20: ((0, 0, 0), (1, 16, 0)), 0x24: ((0, 4, 0), (1, 20, 0)), 0x28: ((0, 0, 4), (1, 8, 4))}

    def reset(self):
        super().reset()
        self.hold = [0, 0]
        self._changed()

    def _changed(self) -> None:
        comp = self.m.bus.peripherals.get("COMP") if hasattr(self.m, "bus") else None
        if comp is not None:
            comp.refresh()

    def output(self, ch: int) -> Optional[int]:
        """The level of channel 1 or 2, counts; None while it is off."""
        return self.regs.get(0x28 + 4 * ch, 0) if self.regs.get(0x00, 0) >> 16 * (ch - 1) & 1 else None

    def read32(self, off):
        if off == 0x34:                             # SR: DACxRDY while the channel is on
            cr = self.regs.get(0x00, 0)
            return self.regs.get(off, 0) | (cr & 1) << 11 | (cr >> 16 & 1) << 27
        return self.regs.get(off, 0)

    def write32(self, off, v):
        if off in (0x2C, 0x30, 0x34):               # outputs, status
            return
        if off == 0x04:                             # SWTRGR: cleared by the hardware
            for k in (0, 1):
                if v >> k & 1 and self.regs.get(0x00, 0) >> 16 * k & 0x3E == 2:
                    self.regs[0x2C + 4 * k] = self.hold[k]
            self._changed()
            return
        self.regs[off] = v
        fields = self.HOLD.get(off)
        for k, pos, low in fields or ():
            self.hold[k] = (v >> pos & 0xFFF >> low) << low
        if not fields and off != 0x00:
            return
        for k in (0, 1):
            c = self.regs.get(0x00, 0) >> 16 * k
            hardware = c & 3 == 3 and c & 0x3C
            if hardware and self.m.strict:
                self.m.violation("unmodelled", f"{self.name}.{k + 1}", f"{self.name} channel {k + 1}: marsemu does not "
                                 "model its hardware triggers and updates the output at once", note=True)
            if hardware or not c & 2:
                self.regs[0x2C + 4 * k] = self.hold[k]
        self._changed()


class Comp(Base):
    """COMP1-7: ``CxCSR`` at 4 (x - 1)."""

    def __init__(self, machine, name, base):
        #: pin -> its level, counts
        self.inputs: Dict[str, int] = {}
        #: comparators whose effect the board model works out itself (a zero-crossing detector)
        self.elsewhere: set = set()
        #: VREF+ of the board, V: the boards' firmware converts with 3.0 and has the VREFBUF off
        self.vref = 3.0
        #: pin -> [(index, threshold, where it goes low again)] of the comparators that are on
        self._on: Dict[str, list] = {}
        self._high = [False] * 7            # above the threshold
        self._out = [False] * 7             # after the polarity
        #: how often each output went high
        self.rises = [0] * 7
        super().__init__(machine, name, base)

    def reset(self):
        super().reset()
        self.refresh()

    def read32(self, off):
        v = self.regs.get(off, 0)
        return v | VALUE if off <= 0x18 and self._high[off >> 2] else v

    def write32(self, off, v):
        if off > 0x18 or self.regs.get(off, 0) & LOCK:
            return
        self.regs[off] = v & ~VALUE
        self.refresh()
        if v & 1 and self.m.strict:
            self._check(off >> 2, v)

    def _check(self, k: int, v: int) -> None:
        if k in {n - 1 for n in self.elsewhere}:
            return
        pin = INP[k][v >> 8 & 1]
        if self.m.pins is not None:
            self.m.pins.check_analog(pin, f"COMP{k + 1}_INP")
        why = "its inverting input" if v >> 4 & 7 not in (4, 5) else "its blanking" if v & 0x380000 else \
            f"what is on {pin}" if pin not in self.inputs else None
        if why:
            self.m.violation("unmodelled", f"COMP{k + 1}", f"COMP{k + 1} is on, but marsemu does not model {why}",
                             note=True)

    def refresh(self) -> None:
        """The registers or a DAC changed: collect the thresholds and compare again."""
        self._on = {}
        for k in range(7):
            csr = self.regs.get(4 * k, 0)
            sel = csr >> 4 & 7
            level = None
            if csr & 1 and sel in (4, 5):
                dac, ch = INM_DAC[k][sel - 4]
                p = self.m.bus.peripherals.get(dac)
                level = p.output(ch) if p is not None else None
            if level is not None:
                low = level - int((csr >> 16 & 7) * HYST_MV * 4.096 / self.vref)
                self._on.setdefault(INP[k][csr >> 8 & 1], []).append((k, level, low))
            else:
                self._set(k, False, csr)
        for pin, comps in self._on.items():
            v = self.inputs.get(pin, 0)
            for k, level, low in comps:
                self._set(k, v > (low if self._high[k] else level), self.regs.get(4 * k, 0))

    def drive(self, pin: str, counts: int) -> None:
        """The voltage on ``pin`` (``"PC1"``), in 12-bit counts of VREF+."""
        self.inputs[pin] = counts
        high = self._high                   # up to once per switching period: keep it short
        for k, level, low in self._on.get(pin, ()):
            if (counts > (low if high[k] else level)) != high[k]:
                self._set(k, not high[k], self.regs[4 * k])

    def thresholds(self, pin: str) -> list:
        """The thresholds of the comparators on ``pin`` that are on, counts."""
        return [level for _, level, _ in self._on.get(pin, ())]

    def _set(self, k: int, high: bool, csr: int) -> None:
        self._high[k] = high
        out = bool(csr & 1) and high != bool(csr & POL)
        if out == self._out[k]:
            return
        self._out[k] = out
        self.rises[k] += out
        line = EXTI_LINE[k]
        if line is not None:
            self.m.bus.get("EXTI").edge(line, int(out))
        hrtim = getattr(self.m, "hrtim", None)
        if hrtim is not None:
            hrtim.comp_output(k + 1, out)

    def output(self, n: int) -> bool:
        """Output of comparator ``n`` (1-7), after its polarity."""
        return self._out[n - 1]


__all__ = ["Comp", "DacG4"]
