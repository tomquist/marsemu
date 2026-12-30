"""Electrical/thermal model of an LFP battery pack.

Deliberately simple but physical: coulomb counting per cell (cells can be
given different capacities and start SOCs to model imbalance), a typical LFP
open-circuit-voltage curve, an ohmic plus one RC polarisation term, and a
lumped thermal model.  Current is positive when charging (BMS convention).
"""
from __future__ import annotations

import bisect
import logging
import math
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Sequence

log = logging.getLogger(__name__)

# Typical LFP (graphite/LiFePO4) OCV curve at 25 degC, SOC -> V.
LFP_OCV = [
    (0.00, 2.500), (0.01, 2.900), (0.02, 3.050), (0.05, 3.180), (0.10, 3.220),
    (0.15, 3.245), (0.20, 3.260), (0.30, 3.280), (0.40, 3.292), (0.50, 3.300),
    (0.60, 3.310), (0.65, 3.320), (0.70, 3.328), (0.80, 3.333), (0.90, 3.338),
    (0.95, 3.345), (0.97, 3.360), (0.98, 3.390), (0.99, 3.450), (0.995, 3.520),
    (1.00, 3.600),
]

#: The same curve as a full cell rests: an LFP cell relaxes to about 3.45 V at
#: 100 %; it only reaches 3.6 V under charge current, which the cells' charge
#: knee (:attr:`Cell.charge_knee_v`, see :data:`LFP_CHARGE_KNEE_V`) adds.
LFP_OCV_RESTING = [(x, v) for x, v in LFP_OCV if x < 0.98] + [
    (0.98, 3.370), (0.99, 3.400), (0.995, 3.420), (1.00, 3.450)]
#: the rise from the resting voltage of a full cell to 3.6 V while it charges
LFP_CHARGE_KNEE_V = 0.15

#: beyond 0..100 % (packs with ``runaway``): V per unit of SOC.  A full cell reaches
#: 4.2 V at 102 %, an empty one 1.5 V at -2 %; the shape is an estimate
OVERCHARGE_V, OVERDISCHARGE_V = 30.0, 50.0
#: how far a cell goes before the pack takes, or gives, no more (4.5 V and 1.5 V)
OVERCHARGE_MAX, OVERDISCHARGE_MAX = 0.03, 0.02

#: what damages LFP cells: a voltage beyond these, and charging below this temperature.  Rounded, usual
#: limits, not those of the cells in a device; past them :meth:`LfpPack.abuse` tells
ABUSE_HIGH_V, ABUSE_LOW_V, ABUSE_CHARGE_C = 3.8, 2.0, 0.0
#: a charge current below this fraction of the capacity (per hour) does not count
ABUSE_CHARGE_C_RATE = 0.01


def _interp(table, x):
    xs = [a for a, _ in table]
    i = bisect.bisect_left(xs, x)
    if i <= 0:
        return table[0][1]
    if i >= len(table):
        return table[-1][1]
    (x0, y0), (x1, y1) = table[i - 1], table[i]
    return y0 + (y1 - y0) * (x - x0) / (x1 - x0)


@dataclass
class Cell:
    capacity_ah: float
    soc: float
    r_ohm: float = 0.0008          # DC resistance per cell
    rc_r: float = 0.0006           # polarisation
    rc_tau: float = 60.0
    v_rc: float = 0.0
    #: SOC (0..1) -> open-circuit voltage, V; default: the generic :data:`LFP_OCV`
    ocv_curve: Optional[Callable[[float], float]] = None
    #: the steep rise of an LFP cell at the end of charge, V at SOC 1 while
    #: charging (0: none). An OCV curve taken from a BMS's own tables stops at
    #: the resting voltage of a full cell; this is what makes the voltage
    #: under charge reach the BMS's cut-off. It follows the SOC, not the
    #: current, so a BMS that tapers the current on the voltage settles.
    charge_knee_v: float = 0.0
    charge_knee_soc: float = 0.97
    #: charge beyond the 0..1 of ``soc``, as a fraction of the capacity (< 0: below
    #: empty); stays 0 unless the pack has ``runaway``
    over: float = 0.0

    def ocv(self) -> float:
        soc = min(1.0, max(0.0, self.soc))
        v = self.ocv_curve(soc) if self.ocv_curve is not None else _interp(LFP_OCV, soc)
        return v + self.over * (OVERCHARGE_V if self.over > 0 else OVERDISCHARGE_V) if self.over else v

    def voltage(self, current_a: float) -> float:
        return self.ocv() + current_a * self.r_ohm + self.v_rc + (self.knee() if current_a > 0 else 0.0)

    def knee(self) -> float:
        """What charging adds at this SOC (``charge_knee_v``), V."""
        if not self.charge_knee_v or self.soc <= self.charge_knee_soc:
            return 0.0
        return self.charge_knee_v * ((min(1.0, self.soc) - self.charge_knee_soc) / (1.0 - self.charge_knee_soc)) ** 4


@dataclass
class LfpPack:
    """``cells`` LFP cells in series."""

    cells_n: int = 16
    capacity_ah: float = 100.0
    soc: float = 0.5
    temp_c: float = 25.0
    ambient_c: float = 25.0
    thermal_mass_j_per_k: float = 40_000.0   # ~ 50 kg pack
    cooling_w_per_k: float = 2.0
    spread: float = 0.0                     # +-fraction of SOC imbalance across cells
    cells: List[Cell] = field(default_factory=list)
    #: the cells' OCV curve and charge knee (see :class:`Cell`) when the pack builds its cells
    ocv_curve: Optional[Callable[[float], float]] = None
    charge_knee_v: float = 0.0
    current_a: float = 0.0
    charged_ah: float = 0.0
    discharged_ah: float = 0.0
    #: a full cell's voltage runs away upwards and an empty one's downwards, and
    #: past that the pack takes or gives nothing, so no charge is made or lost.
    #: Off (or None, where the device has not turned it on), the SOC stops at 0
    #: and 1 with the voltage at the ends of the OCV curve while current still flows
    runaway: Optional[bool] = None
    #: the time :meth:`abuse` gives, s
    clock: Callable[[], float] = field(default=lambda: 0.0, repr=False, compare=False)
    _abuse: Dict[str, List[float]] = field(default_factory=dict, repr=False, compare=False)

    def __post_init__(self):
        if not self.cells:
            for i in range(self.cells_n):
                off = 0.0
                if self.spread and self.cells_n > 1:
                    off = self.spread * (2 * i / (self.cells_n - 1) - 1)
                self.cells.append(Cell(self.capacity_ah, min(1.0, max(0.0, self.soc + off)),
                                       ocv_curve=self.ocv_curve, charge_knee_v=self.charge_knee_v))

    # -- state
    @property
    def cell_voltages(self) -> List[float]:
        return [c.voltage(self.current_a) for c in self.cells]

    @property
    def voltage(self) -> float:
        return sum(self.cell_voltages)

    @property
    def ocv(self) -> float:
        return sum(c.ocv() for c in self.cells)

    @property
    def rest_voltage(self) -> float:
        """The voltage the moment the current stops."""
        return sum(c.ocv() + c.v_rc for c in self.cells)

    @property
    def charge_from_voltage(self) -> float:
        """The voltage above which it takes current: ``rest_voltage``, plus the cells' rise under charge."""
        return self.rest_voltage + sum(c.knee() for c in self.cells)

    @property
    def mean_soc(self) -> float:
        return sum(c.soc for c in self.cells) / len(self.cells)

    def max_cell_v(self) -> float:
        return max(self.cell_voltages)

    def min_cell_v(self) -> float:
        return min(self.cell_voltages)

    @property
    def can_charge(self) -> bool:
        return not self.runaway or max(c.over for c in self.cells) < OVERCHARGE_MAX

    @property
    def can_discharge(self) -> bool:
        return not self.runaway or min(c.over for c in self.cells) > -OVERDISCHARGE_MAX

    # -- abuse
    def abuse(self) -> List[dict]:
        """What was done to the cells that damages real ones: ``kind``, ``text`` with the worst value, and
        the ``t`` of the first time.  The model's cells take no damage: it only tells."""
        text = {"overcharge": f"a cell charged to {{:.2f}} V (above {ABUSE_HIGH_V} V)",
                "overdischarge": f"a cell discharged to {{:.2f}} V (below {ABUSE_LOW_V} V)",
                "cold charge": f"charged at {{:.1f}} °C (below {ABUSE_CHARGE_C:.0f} °C)"}
        return [{"kind": k, "text": text[k].format(worst), "t": t} for k, (worst, t) in self._abuse.items()]

    def _note(self, kind: str, value: float, worse) -> None:
        if kind not in self._abuse:
            self._abuse[kind] = [value, self.clock()]
            log.warning("battery: %s", self.abuse()[-1]["text"])
        else:
            self._abuse[kind][0] = worse(self._abuse[kind][0], value)

    def _watch(self) -> None:
        i = self.current_a
        if i > ABUSE_CHARGE_C_RATE * self.capacity_ah and self.temp_c < ABUSE_CHARGE_C:
            self._note("cold charge", self.temp_c, min)
        if i and any(c.over for c in self.cells):          # only past full or empty does the voltage get there
            if i > 0 and self.max_cell_v() > ABUSE_HIGH_V:
                self._note("overcharge", self.max_cell_v(), max)
            elif i < 0 and self.min_cell_v() < ABUSE_LOW_V:
                self._note("overdischarge", self.min_cell_v(), min)

    # -- dynamics
    def current_for_power(self, power_w: float) -> float:
        """Current (A, + = charge) that moves ``power_w`` (+ = into the pack)."""
        if power_w > 0 and not self.can_charge or power_w < 0 and not self.can_discharge:
            return 0.0
        # P = I * (OCV + Vrc + I*R)  ->  solve the quadratic for I
        r = sum(c.r_ohm for c in self.cells)
        e = self.ocv + sum(c.v_rc for c in self.cells)
        disc = e * e + 4 * r * power_w
        if disc <= 0:
            return -e / (2 * r)
        return (-e + math.sqrt(disc)) / (2 * r)

    def step(self, dt: float, current_a: float, bleed_a: Optional[Sequence[float]] = None) -> None:
        """Advance by ``dt`` seconds with ``current_a`` flowing (+ = charge).
        ``bleed_a``: what a balancer takes out of each cell, A (not in ``current_a``
        nor in ``discharged_ah``)."""
        if current_a > 0 and not self.can_charge or current_a < 0 and not self.can_discharge:
            current_a = 0.0
        if self.runaway and current_a and dt > 0:   # a long step ends at the first cell's limit
            up = current_a > 0
            room = min((1 + OVERCHARGE_MAX - c.soc - c.over if up else c.soc + c.over + OVERDISCHARGE_MAX)
                       * c.capacity_ah for c in self.cells) * 3600.0 / dt
            current_a = min(current_a, max(room, 0.0)) if up else max(current_a, min(-room, 0.0))
        self.current_a = current_a
        for c in self.cells:
            soc = c.soc + c.over + current_a * dt / 3600.0 / c.capacity_ah
            c.soc = min(1.0, max(0.0, soc))
            c.over = soc - c.soc if self.runaway else 0.0
            a = math.exp(-dt / c.rc_tau)
            c.v_rc = c.v_rc * a + current_a * c.rc_r * (1 - a)
        for c, i in zip(self.cells, bleed_a or ()):
            soc = c.soc + c.over - i * dt / 3600.0 / c.capacity_ah
            c.soc = min(1.0, max(0.0, soc))
            c.over = soc - c.soc if self.runaway else 0.0
        if current_a > 0:
            self.charged_ah += current_a * dt / 3600.0
        else:
            self.discharged_ah -= current_a * dt / 3600.0
        heat = current_a * current_a * sum(c.r_ohm + c.rc_r for c in self.cells)
        self.temp_c += dt * (heat - self.cooling_w_per_k * (self.temp_c - self.ambient_c)) / self.thermal_mass_j_per_k
        self.soc = self.mean_soc
        self._watch()


class TemperatureLimits:
    """Where a pack's own protection forbids charging and discharging by the cells'
    temperature.  Assumed values, usual for LFP cells: for models of a BMS whose
    limits are not known."""

    CHARGE_C = (0.0, 55.0)
    DISCHARGE_C = (-20.0, 60.0)
    #: how far back inside it must be before the pack may go on
    RELEASE_K = 5.0

    def __init__(self):
        self.charge = self.discharge = True

    def update(self, temp_c: float) -> None:
        def ok(now, limits):
            k = 0.0 if now else self.RELEASE_K
            return limits[0] + k <= temp_c <= limits[1] - k
        self.charge, self.discharge = ok(self.charge, self.CHARGE_C), ok(self.discharge, self.DISCHARGE_C)
