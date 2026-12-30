"""Run several emulated MCUs and Python models on one timeline.

Every emulator is advanced in short lockstep slices (1 ms by default); Python
models schedule callbacks on the shared timeline.  Cross-MCU traffic (CAN)
reaches an emulator at its exact arrival time through that emulator's own
event clock, so the slice length only bounds how late a reply to a frame sent
within the same slice can be seen by the sender.
"""
from __future__ import annotations

import heapq
import itertools
import logging
import time as _time
from typing import Callable, List, Optional, Tuple

from ..core.machine import is_halt
from ..core.strict import findings
from .canbus import CanBus, Frame, Node

log = logging.getLogger(__name__)


class DeviceHalted(RuntimeError):
    """An MCU of the device stopped for good (see :attr:`CoSim.halted`)."""

    def __init__(self, halted: dict):
        self.halted = halted
        super().__init__(f"{halted['name']} MCU halted at t={halted['t']:.3f} s: {halted['reason']}")


class CoSim:
    #: --realtime: how far behind wall-clock time the simulation may fall
    #: before it stops trying to catch up
    REALTIME_SLACK_S = 0.05

    def __init__(self, slice_s: float = 0.001, realtime: bool = False):
        self.slice_s = slice_s
        self.realtime = realtime
        self.now = 0.0
        self.emulators: List = []
        #: MCUs in other processes (see remote.RemoteMcu); they run concurrently
        self.remotes: List = []
        self._events: List[Tuple[float, int, Callable[[], None]]] = []
        self._seq = itertools.count()
        self.tickers: List[Callable[[float, float], None]] = []
        self.batteries: List = []
        self._wall0: Optional[float] = None
        #: the first MCU that stopped for good: {"name", "reason", "t"}, else None.
        #: The run ends with the slice it happened in; running on tries that MCU
        #: again and raises :class:`DeviceHalted` if it still cannot go on.
        self.halted: Optional[dict] = None
        #: raise :class:`DeviceHalted` at once instead of ending the run
        self.raise_on_halt = False
        self._names: dict = {}
        #: why an MCU was stopped on purpose (a breakpoint, stop()), and the end
        #: of the slice that interrupted: the next run completes it first
        self._stopped: Optional[str] = None
        self._open: Optional[float] = None

    # -- composition
    def add_battery(self, *packs) -> None:
        """Tell what damages these :class:`~.battery.LfpPack` in :meth:`violations`."""
        for p in packs:
            p.clock = lambda: self.now
            self.batteries.append(p)

    def battery_status(self) -> dict:
        """For a device's ``status()``: ``abuse``, what damages its cells, if anything did."""
        found = [a["text"] for p in self.batteries for a in p.abuse()]
        return {"abuse": found} if found else {}

    def add_emulator(self, emu, name: str = "control") -> None:
        self.emulators.append(emu)
        self._names[id(emu)] = name

    def add_remote(self, node) -> None:
        self.remotes.append(node)

    def close(self) -> None:
        for r in self.remotes:
            r.close()

    def at(self, t: float, fn: Callable[[], None]) -> None:
        heapq.heappush(self._events, (t, next(self._seq), fn))

    def after(self, dt: float, fn: Callable[[], None]) -> None:
        self.at(self.now + dt, fn)

    def every(self, period: float, fn: Callable[[float], None]) -> None:
        """Call ``fn(t)`` every ``period`` seconds of simulated time."""
        def tick():
            fn(self.now)
            self.after(period, tick)
        self.after(period, tick)

    # -- running
    def run(self, seconds: float, until: Optional[Callable[[], bool]] = None) -> str:
        """Advance by ``seconds``; returns why it ended (see :func:`run_lockstep`)."""
        return run_lockstep([self], seconds, until)

    def health(self) -> dict:
        """For status(): is an MCU halted, and the control MCU's resets and last fault."""
        m = self.emulators[0].machine
        return {"halted": self.halted, "resets": max(0, m.reset_count - 1),
                "last_reset": getattr(m, "last_reset", None), "last_fault": m.fault}

    def _halt(self, name: str, reason: str, t: float) -> None:
        if self.halted is None:
            self.halted = {"name": name, "reason": reason, "t": round(t, 6)}
            log.error("%s MCU halted at t=%.3fs: %s", name, t, reason)

    # One slice, in three parts so that several co-simulations can share a
    # slice (see run_lockstep): the MCUs in child processes of every
    # co-simulation run while the local ones run.
    def _begin(self, target: float) -> None:
        while self._events and self._events[0][0] <= target:
            t, _, fn = heapq.heappop(self._events)
            self.now = max(self.now, t)
            fn()
        for r in self.remotes:
            r.start(target)

    def _run_local(self, target: float) -> None:
        for e in self.emulators:
            m = e.machine
            cyc = int(round(target * m.clock.hz)) - m.clock.cycles
            if cyc <= 0:
                continue
            reason = m.run(cycles=cyc)
            if reason in (None, "time", "condition"):
                continue
            if is_halt(reason) and not getattr(m, "debugger", False):
                self._halt(self._names[id(e)], reason, m.clock.seconds)
            else:
                self._stopped = reason
                return

    def _end(self, target: float) -> None:
        for r in self.remotes:
            r.finish()
            halted = getattr(r, "halted", None)
            if halted:
                self._halt(getattr(r, "name", "remote"), *halted)
        dt = target - self.now
        self.now = target
        for tk in self.tickers:
            tk(self.now, dt)

    def violations(self) -> List[dict]:
        """What strict mode found on each MCU, as :meth:`Machine.violations` with its name as ``mcu``.
        MCUs in other processes tell theirs when they are closed.  If the device's control board is
        strict, also what damaged the cells (``mcu`` is ``battery``, without a ``pc``)."""
        found = [(self._names[id(e)], findings(e.machine)) for e in self.emulators]
        found += [(getattr(r, "name", "remote"), getattr(r, "violations", ())) for r in self.remotes]
        found = [{**v, "mcu": name} for name, vs in found for v in vs]
        if self.emulators and getattr(self.emulators[0].machine, "strict", False):
            # charging in the cold: where the real cells' limit is is not known, so it is only a note
            found += [{"kind": a["kind"], "text": a["text"], "note": a["kind"] == "cold charge", "count": 1, "t": a["t"],
                       "pc": None, "mcu": "battery"} for p in self.batteries for a in p.abuse()]
        return found


def run_lockstep(sims, seconds: float, until: Optional[Callable[[], bool]] = None,
                 slice_s: Optional[float] = None) -> str:
    """Advance several co-simulations (e.g. the ``sim`` of several devices in
    one house) by ``seconds`` on one shared timeline, slice by slice.

    Each slice runs every co-simulation's due events, then all of their MCUs
    (those in child processes concurrently with the local ones), then their
    tickers, so nothing in one device can run ahead of another by more than a
    slice.  The slice is the shortest of the co-simulations' ``slice_s``
    unless given; the co-simulations must be at the same time when called.
    ``--realtime`` pacing follows the first co-simulation's ``realtime``.

    Ends early when an MCU halts (see :attr:`CoSim.halted`) or is stopped on
    purpose in mid-slice.  Returns ``"time"``, ``"condition"`` or the reason
    the MCU gave."""
    sims = list(sims)
    if not sims:
        return "time"
    lead = sims[0]
    t0 = lead.now
    if lead._open is None and any(abs(s.now - t0) > 1e-9 for s in sims):
        raise ValueError("co-simulations are at different times: "
                         + ", ".join(f"{s.now:.3f}" for s in sims))
    if any(s._open != lead._open for s in sims):
        raise ValueError("a co-simulation was stopped in mid-slice: finish it with the ones it ran with first")
    step = slice_s or min(s.slice_s for s in sims)
    end = t0 + seconds
    if not t0 < end - 1e-12:
        return "time"               # nothing runs: what halted stays so
    again = [s for s in sims if s.halted]
    for s in sims:
        s.halted = None
    while lead.now < end - 1e-12:
        target = lead._open
        if target is None:
            target = min(end, lead.now + step)
            for s in sims:
                s._begin(target)
        for s in sims:
            s._open = s._stopped = None
        for s in sims:
            s._run_local(target)
        stopped = next((s._stopped for s in sims if s._stopped), None)
        if stopped:
            for s in sims:
                s._open = target
            return stopped
        for s in sims:
            s._end(target)
        if lead.realtime:
            if lead._wall0 is None:
                lead._wall0 = _time.monotonic() - lead.now
            ahead = lead.now - (_time.monotonic() - lead._wall0)
            if ahead > 0.002:
                _time.sleep(ahead)
            elif ahead < -CoSim.REALTIME_SLACK_S:
                # Behind (a slow phase or a stall): carry on from here
                # instead of running flat out to catch up, which would
                # make anything outside (a real Wi-Fi module, a broker)
                # look slow to the firmware and trip its timeouts.
                lead._wall0 = _time.monotonic() - lead.now
        halted = [s for s in sims if s.halted]
        if until is not None and until() and not any(s.raise_on_halt for s in halted):
            return "condition"
        if halted:
            if any(s in again or s.raise_on_halt for s in halted):
                raise DeviceHalted(halted[0].halted)
            return halted[0].halted["reason"]
        again = []
    return "time"


class EmulatorCanNode(Node):
    """Connects the CAN controller of an emulated MCU to a :class:`CanBus`."""

    def __init__(self, emu, periph: str, name: str = ""):
        self.emu = emu
        self.name = name or periph
        self.can = emu.machine.bus.get(periph)
        self.can.tx_listeners.append(self._tx)
        self.dropped = 0

    def _tx(self, ident: int, data: bytes, ext: bool) -> None:
        self.bus.send(self, ident, data, ext, t=self.emu.time)

    def deliver(self, f: Frame) -> None:
        m = self.emu.machine
        when = int(f.t * m.clock.hz)
        if when <= m.clock.cycles:
            self._inject(f)
        else:
            m.clock.at(when, lambda: self._inject(f), "can-rx")

    def _inject(self, f: Frame) -> None:
        ok = self.can.inject(f.ident, f.data, f.ext)
        if ok is False:
            self.dropped += 1


__all__ = ["CoSim", "DeviceHalted", "run_lockstep", "EmulatorCanNode", "CanBus", "Frame", "Node"]
