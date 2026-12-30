"""The DC side of a battery behind its BMS switches: packs, MOSFETs and the bus the converters are on.

A pack has a charge and a discharge MOSFET back to back.  With both closed,
current flows either way.  With one open it still flows the other way, through
its body diode: a pack whose discharge MOSFET is open takes current from a bus
above its own voltage, but does not feed a lower one.  With both open the pack is
off the bus.  A cell beyond its limits (:attr:`~.battery.LfpPack.runaway`) acts
like an open switch.

Each step finds the bus voltage at which the packs' currents add up to what the
converters put in or draw; packs at different voltages also charge each other.
Where no pack can conduct, the bus capacitors take the difference: the bus rises
until the chargers back off, or falls until the inverter stops.

Not modelled: the inrush when a switch closes onto a bus at another voltage, and
the BMS's pre-charge path.  The bus is then simply at the pack's voltage.
"""
from __future__ import annotations

import math
from typing import Callable, List, Sequence

from .battery import LfpPack


class BatteryNode:
    #: capacitance of the bus, F.  An effective value: it stands for the DC-link capacitors
    #: plus how fast the converters' control loops react
    CAP_F = 0.5
    #: how far above the BMS charge voltage the bus may rise before the converters'
    #: over-voltage protection cuts in (the surplus is then not delivered), V
    OVP_MARGIN_V = 2.0
    #: a converter's lowest input voltage, V per cell (assumed: under any BMS's cut-off)
    CUT_OUT_V = 2.0
    #: a stacked pack's MOSFETs and cable to the bus, ohm (assumed); it limits what flows between packs
    PATH_OHM = 0.01
    #: a drained bus stays here, so that nothing divides by 0 (the converter models need more than 1 V)
    FLOOR_V = 2.0

    def __init__(self, packs: Sequence[LfpPack], charge_voltage: Callable[[], float] = lambda: 0.0):
        """``charge_voltage``: what the BMS asks for, V (0: not known yet)."""
        self.packs = packs
        self.charge_voltage = charge_voltage
        self.cells = len(packs[0].cells)
        self.path_ohm = self.PATH_OHM if len(packs) > 1 else 0.0
        for p in packs:
            if p.runaway is None:
                p.runaway = True
        #: no pack takes, or gives, current
        self.charge_blocked = self.discharge_blocked = False
        #: the bus as the converters see it, V
        self.voltage = sum(p.voltage for p in packs) / len(packs)
        #: ... and what its capacitors are charged to.  It differs by the drop a current makes in the
        #: packs: with that in it, the bus and a pack that only conducts one way would take turns
        self._v = self.voltage

    @property
    def limit(self) -> float:
        """Where the converters' over-voltage protection stops the bus, V."""
        return (self.charge_voltage() or 3.6 * self.cells) + self.OVP_MARGIN_V

    @property
    def over(self) -> bool:
        """No converter may put more in."""
        return self.charge_blocked and self.voltage >= self.limit - 1e-6

    @property
    def under(self) -> bool:
        """Too low for a converter to take power out."""
        return self.voltage < self.CUT_OUT_V * self.cells

    def step(self, dc: float, dt: float, mos: Sequence[dict]) -> None:
        """``dc`` W go into the bus (+) or are drawn from it (-) for ``dt`` s.  ``mos``: each pack's
        ``charge`` and ``discharge`` MOSFET; one whose BMS has not said yet counts as closed."""
        if dt <= 0:
            return
        chg = [bool(m.get("charge", True)) and p.can_charge for m, p in zip(mos, self.packs)]
        dis = [bool(m.get("discharge", True)) and p.can_discharge for m, p in zip(mos, self.packs)]
        self.charge_blocked, self.discharge_blocked = not any(chg), not any(dis)
        rest = [p.rest_voltage for p in self.packs]
        # the packs feed the bus below `low` and take from it above `high`
        low = max((e for e, on in zip(rest, dis) if on), default=self.FLOOR_V)
        high = min((e for e, on in zip(rest, chg) if on), default=max(self.limit, low))
        if low >= high and any(chg) and any(dis):
            self.voltage, currents = self._solve(dc, rest, chg, dis)
            self._v = self.voltage
        else:
            half_c = 0.5 * self.CAP_F
            e = half_c * self._v ** 2 + dc * dt
            self._v = min(max(math.sqrt(max(e, 0.0) / half_c), low), high)
            # what the capacitors cannot supply or take is the packs'; but not the capacitors' own
            # charge from before a switch closed
            p = (e - half_c * self._v ** 2) / dt
            p = min(max(p, dc), 0.0) if dc < 0 else max(min(p, dc), 0.0)
            if p < 0 and any(dis) or p > 0 and any(chg):
                self.voltage, currents = self._solve(p, rest, chg, dis)
            else:
                self.voltage, currents = self._v, [0.0] * len(rest)
        for pack, i in zip(self.packs, currents):
            pack.step(dt, i)

    def _solve(self, power: float, rest: Sequence[float], chg: Sequence[bool], dis: Sequence[bool]):
        """The bus voltage at which the packs take ``power`` together, and their currents (+ = charge)."""
        ohm = [sum(c.r_ohm for c in p.cells) + self.path_ohm for p in self.packs]

        def currents(v: float) -> List[float]:
            return [(v - e) / r if (c if v > e else d) else 0.0 for e, r, c, d in zip(rest, ohm, chg, dis)]
        on = [e for e, c, d in zip(rest, chg, dis) if c or d]
        top = max(on)
        if len(rest) == 1:
            v = (top + math.sqrt(max(top * top + 4 * ohm[0] * power, 0.0))) / 2
            return v, currents(v)
        # v * sum(currents) grows with v from top / 2 on, where the packs give the most they can
        a, b = top / 2, top + max(power, 0.0) * max(ohm) / top
        for _ in range(45):
            v = (a + b) / 2
            if v * sum(currents(v)) < power:
                a = v
            else:
                b = v
        return b, currents(b)


__all__ = ["BatteryNode"]
