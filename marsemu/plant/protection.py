"""Hardware protection of the inverter boards, and how to make it trip.

The Venus D, E 3.0 and C/E boards compare currents and the bus voltage in
hardware and keep a trip in a latch (:class:`TripLatch`).  The firmware shows
how it is wired: a rising edge on one input per comparator says what tripped, a
common status input is low while the latch is set, and an output held high
resets it.  Neither interrupt routine stops the PWM; the firmware does that in
its control loop's next interrupt (28 or 30 kHz), when it finds the status low.  So
the latch has to switch the power stage off itself, which is what the models do.

That interrupt has a higher priority than the comparators'.  A trip that comes
while it runs is found before the firmware has noted what tripped, and is reported
without it.  The board gives no reason why a trip should miss that time, so the
models do not avoid it.

The thresholds are set by parts of the board and not known.  Therefore no trip
comes from the models' currents and voltages here, only from :meth:`TripFaults.override`.
The Venus E Mini compares inside its MCUs instead, against thresholds its
firmware sets (see :mod:`~marsemu.plant.miniboards`).

The bridge current of the first three has a limit inside the MCU too
(:class:`BridgeLimit`): it cuts a switching period short and trips nothing.
"""
from __future__ import annotations

from typing import Callable, Dict, List, Optional, Sequence, Tuple


class TripFaults:
    """Trips by name, with the interface of the B2500's faults
    (:meth:`~marsemu.plant.b2500.B2500Plant.override`).  Subclasses have
    :attr:`TRIPS` and :meth:`_trip`."""

    #: the names :meth:`override` takes
    TRIPS: Sequence[str] = ()

    @property
    def overrides(self) -> Dict[str, str]:
        """The conditions that are held."""
        return self.__dict__.setdefault("_held", {})

    def check_override(self, name: str, value) -> Tuple[str, Optional[str]]:
        """The name and value :meth:`override` would use; ValueError if there is no such trip."""
        if name not in self.TRIPS:
            raise ValueError(f"unknown fault {name!r}; there are {', '.join(self.TRIPS)}")
        if value is None or value is False or value in ("clear", ""):
            return name, None
        if value is True:
            return name, "trip"
        if value not in ("trip", "hold"):
            raise ValueError(f"{name}: expected trip or hold, not {value!r}")
        return name, value

    def override(self, name: str, value="trip") -> None:
        """Let a hardware protection trip: ``"trip"`` once, ``"hold"`` for as long
        as the condition lasts, ``None`` ends it (the latch stays set until the
        firmware resets it)."""
        name, value = self.check_override(name, value)
        if value == "hold":
            self.overrides[name] = value
        else:
            self.overrides.pop(name, None)
        self._trip(name, value)

    def trip(self, name: str, hold: bool = False) -> None:
        """:meth:`override` with ``"trip"`` or ``"hold"``."""
        self.override(name, "hold" if hold else "trip")

    def _trip(self, name: str, value: Optional[str]) -> None:
        raise NotImplementedError


def fault_target(device):
    """What takes the faults of a whole device by name (``check_override``,
    ``override``, ``overrides``): a B2500's plant, the inverter board of the
    others if its firmware runs.  None if there is nothing."""
    for name in ("plant", "stage", "power", "micro"):
        x = getattr(device, name, None)
        if hasattr(x, "check_override"):
            return x
    return None


class TripLatch:
    """The latch of one board.  ``lines``: name -> (port, pin) of the inputs that
    say what tripped, ``ok``: the status input (1 = no trip), ``reset``: the
    output that resets it while high.

    While the reset is high nothing is kept, but a condition that lasts still
    shows (what the boards do then is not known; the firmware waits for a high
    status before it lets the reset go)."""

    def __init__(self, bus, lines: Dict[str, Tuple[str, int]], ok: Tuple[str, int], reset: Tuple[str, int],
                 changed: Optional[Callable[[], None]] = None):
        gpio = lambda pin: (bus.get(f"GPIO{pin[0]}"), pin[1])
        self._lines = {name: gpio(pin) for name, pin in lines.items()}
        self._ok, (port, pin) = gpio(ok), gpio(reset)
        self._changed = changed
        #: what is latched, in the order it came; the power stage is off while there is anything
        self.latched: List[str] = []
        self._held: set = set()
        #: trips and resets so far
        self.trips = self.resets = 0
        self._reset = False
        for g, p in self._lines.values():
            g.set_input(p, 0)
        self._ok[0].set_input(self._ok[1], 1)
        port.drive_watchers.append((pin, self._on_reset))

    @property
    def tripped(self) -> bool:
        return bool(self.latched)

    def set(self, name: str, value: Optional[str]) -> None:
        """A comparator's output: ``"trip"`` = a pulse, ``"hold"`` = on, None = off."""
        if value == "hold":
            self._held.add(name)
        else:
            self._held.discard(name)
        if value:
            if name in self.latched:                    # the line is up already: no edge
                if self._reset:
                    self._clear()
                return
            self.trips += 1
            self.latched.append(name)
        self._show()
        if self._reset:
            self._clear()

    def _on_reset(self, level: Optional[int]) -> None:
        self._reset = bool(level)
        if self._reset and self.latched:
            self.resets += 1
            self._clear()

    def _clear(self) -> None:
        self.latched = [n for n in self.latched if n in self._held]
        self._show()

    def _show(self) -> None:
        # the status first: the interrupt's edge comes from a latch that is set already
        self._ok[0].set_input(self._ok[1], 0 if self.latched else 1)
        if self._changed:
            self._changed()
        for name, (g, p) in self._lines.items():
            g.set_input(p, int(name in self.latched))

    def status(self) -> dict:
        return {"tripped": list(self.latched), "trips": self.trips, "resets": self.resets}


class BridgeLimit:
    """The cycle-by-cycle limit of the bridge current.

    The firmware sets comparator 1 (PA1, above DAC3 channel 1) and comparator 4 (PB0, below
    DAC1 channel 1) as external events of the HRTIM that reset the outputs of the bridge until the
    next period.  What is on the two pins is read from those thresholds: on the Venus E 3.0 they are
    +-25.0 A and on the Venus D +-21.5 A around mid-rail with the scale of the bridge current's ADC
    channel, which the C/E's (two round numbers, 300 or 311 and 3500) are taken to have too.

    The plant knows the mean current of a period, not its ripple, so the mean is what is limited
    here: real peaks reach the thresholds earlier.  No threshold is made up: without the firmware's DACs,
    comparators and ``RSTxyR`` there is no limit."""

    HIGH, LOW = "PA1", "PB0"

    def __init__(self, machine, outputs: int, ref: int = 2048):
        """``outputs``: those that have to be reset for the limit to act, :attr:`Hrtim.outputs` bits."""
        self.comp = machine.bus.get("COMP")
        self.hrtim = machine.hrtim
        self.outputs, self.ref = outputs, ref
        #: switching periods it cut short
        self.cuts = 0
        self.comp.drive(self.HIGH, ref)
        self.comp.drive(self.LOW, ref)

    def apply(self, i: float, a_per_count: float) -> Optional[float]:
        """``i``: the current the period would end with.  The one it is limited to, None if it is not."""
        counts = self._drive(i, a_per_count)
        if not self.hrtim.take_cut() & self.outputs:
            return None
        self.cuts += 1
        high, low = self.comp.thresholds(self.HIGH), self.comp.thresholds(self.LOW)
        limit = min([counts, *high]) if counts > self.ref else max([counts, *low])
        return (limit - self.ref) * a_per_count

    def idle(self, i: float, a_per_count: float) -> None:
        """The same with the bridge off: there is nothing to cut, now or later."""
        self._drive(i, a_per_count)
        self.hrtim.take_cut()

    def _drive(self, i: float, a_per_count: float) -> float:
        counts = self.ref + i / a_per_count
        self.comp.drive(self.HIGH, counts)
        self.comp.drive(self.LOW, counts)
        return counts


__all__ = ["BridgeLimit", "TripFaults", "TripLatch", "fault_target"]
