"""Run an emulated MCU in a separate process, in lockstep with the co-simulation.

Each MCU is single threaded Python + Unicorn, so a board with several MCUs
only uses several CPU cores if they live in different processes.  A
:class:`RemoteMcu` runs one :class:`~marsemu.emulator.Emulator` in a child
process; per co-simulation slice the parent sends "run until t" with the CAN
frames that arrived for it and a snapshot of whatever the board model needs,
and collects the frames the MCU sent.  The child runs while the parent runs
the other MCUs, so slices overlap.

Frames from the remote MCU reach the others at their own timestamps when
those are still ahead, otherwise at the start of the next slice: at most one
slice (default 1 ms) of extra latency.
"""
from __future__ import annotations

import logging
import multiprocessing as mp
import signal
import traceback
from typing import Any, Callable, List, Optional

from ..core.machine import is_halt
from ..core.strict import findings
from .canbus import Frame, Node

log = logging.getLogger(__name__)

#: s, the slice of a device with boards on UARTs.  Their bytes are at least that late from the start: a lag
#: that grew with the first whole slice after shorter ones would tear a frame apart
UART_SLICE_S = 0.002


def _advance(machine, target: float) -> Optional[tuple]:
    """Run ``machine`` up to ``target`` seconds; (reason, time) if it halted."""
    cyc = int(round(target * machine.clock.hz)) - machine.clock.cycles
    reason = machine.run(cycles=cyc) if cyc > 0 else None
    return (reason, machine.clock.cycles / machine.clock.hz) if is_halt(reason) else None


def over_the_wire(clock, uart, t: float, lag: float, data: bytes) -> None:
    """Bytes sent at ``t`` seconds reach ``uart`` ``lag`` seconds later.  A slice's bytes are known at its end only; with the
    same lag for all, a slice, they stay as far apart as they were.  A gap would be an idle line in the middle of a frame."""
    when = int(t * clock.hz) + int(round(lag * clock.hz))
    if when <= clock.cycles:
        uart.inject(data)
    else:
        clock.at(when, lambda: uart.inject(data), "uart-rx")


def _child(conn, build: Callable, args: tuple, can_periph: str, parent_end=None, keep_spacing: bool = False) -> None:
    # The fork inherits the parent's end of the pipe: closed here, so that the
    # parent dying (SIGKILL, a crash) ends recv() with EOFError instead of
    # leaving this process blocked in it for good.
    if parent_end is not None:
        parent_end.close()
    # Ctrl-C reaches the whole process group; the parent stops this MCU itself
    # ("stop"), after it has saved its state, rather than it dying mid-slice.
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    try:
        emu, sync = build(*args)
        m = emu.machine
        can = m.bus.get(can_periph)
        out: List[tuple] = []
        can.tx_listeners.append(lambda i, d, x: out.append((emu.time, i, bytes(d), x)))
        conn.send(("ready", None))
        while True:
            try:
                msg = conn.recv()
            except EOFError:        # the parent is gone
                return
            if msg[0] == "stop":
                emu.save_state()
                conn.send(("stopped", findings(emu.machine)))
                return
            _, target, frames, state = msg
            if state is not None:
                sync.apply(state)
            # frames that went by while this MCU was waiting for the slice: at
            # once, or (keep_spacing) as late as the first of them but still as
            # far apart as on the bus, for controllers without a receive FIFO
            lag = 0
            if keep_spacing and frames:
                lag = max(0, m.clock.cycles - int(frames[0][0] * m.clock.hz))
            for (t, ident, data, ext) in frames:
                when = int(t * m.clock.hz) + lag
                if when <= m.clock.cycles:
                    can.inject(ident, data, ext)
                else:
                    m.clock.at(when, lambda i=ident, d=data, x=ext: can.inject(i, d, x), "can-rx")
            halted = _advance(m, target)
            conn.send(("done", out[:], sync.report(), halted))
            out.clear()
    except Exception:  # pragma: no cover - reported to the parent
        conn.send(("error", traceback.format_exc()))


class RemoteMcu(Node):
    """CAN node backed by an emulator in a child process.

    ``build(*args)`` runs in the child and returns ``(emulator, sync)``;
    ``sync.apply(state)`` takes what :meth:`state` produced in the parent and
    ``sync.report()`` returns what :attr:`report` should hold afterwards.

    ``keep_spacing``: frames that arrive late (during the slice before) reach
    the MCU as far apart as they were on the bus, not all at once; a CAN
    controller that has mailboxes and no receive FIFO (the C2000's eCAN)
    would otherwise overwrite one with the next."""

    def __init__(self, name: str, build: Callable, args: tuple = (), can_periph: str = "CAN1",
                 state: Optional[Callable[[], Any]] = None, keep_spacing: bool = False):
        self.name = name
        self.state = state
        self.report: Any = None
        #: (reason, time) once the MCU stopped for good (see CoSim.halted)
        self.halted: Optional[tuple] = None
        #: what strict mode found, once closed
        self.violations: List[dict] = []
        self._pending: List[tuple] = []
        ctx = mp.get_context("fork")
        self.conn, child = ctx.Pipe()
        self.proc = ctx.Process(target=_child, args=(child, build, args, can_periph, self.conn, keep_spacing),
                                daemon=True)
        self.proc.start()
        child.close()
        msg = self.conn.recv()
        if msg[0] != "ready":
            raise RuntimeError(f"{name} failed to start:\n{msg[1]}")
        self._busy = False

    def deliver(self, f: Frame) -> None:
        self._pending.append((f.t, f.ident, f.data, f.ext))

    def start(self, target: float) -> None:
        try:
            self.conn.send(("run", target, self._pending, self.state() if self.state else None))
        except (BrokenPipeError, ConnectionResetError):
            raise RuntimeError(f"{self.name} exited (exit code {self.proc.exitcode})") from None
        self._pending = []
        self._busy = True

    def finish(self) -> None:
        try:
            msg = self.conn.recv()
        except EOFError:
            self._busy = False
            raise RuntimeError(f"{self.name} exited (exit code {self.proc.exitcode})") from None
        self._busy = False
        if msg[0] == "error":
            raise RuntimeError(f"{self.name} crashed:\n{msg[1]}")
        _, frames, self.report, self.halted = msg
        for (t, ident, data, ext) in frames:
            self.bus.send(self, ident, data, ext, t=t)

    def close(self) -> None:
        if self.proc.is_alive():
            try:
                if self._busy:
                    self.finish()
                self.conn.send(("stop",))
                what, result = self.conn.recv()
                if what == "stopped":
                    self.violations = result
                else:
                    log.error("%s failed while it stopped:\n%s", self.name, result)
            except (EOFError, OSError):
                pass
            self.proc.join(2)


class McuHost:
    """An emulator with its board model, advanced slice by slice, whose UARTs
    are its links to the outside: bytes in and out with their times.  Runs in
    this process or behind a pipe (:class:`RemoteUartMcu`)."""

    def __init__(self, build: Callable, args: tuple, uarts):
        self.emu, self.sync = build(*args)
        self.uarts = {n: self.emu.machine.bus.get(n) for n in uarts}
        self.out: List[tuple] = []
        self.lag = UART_SLICE_S             # or the longest slice
        for name, u in self.uarts.items():
            self.emu.taps.pop(name, None)
            u.device = None
            u.tx_listeners.append(lambda data, name=name: self.out.append((name, self.emu.time, bytes(data))))

    def run(self, target: float, received, state):
        """Advance to ``target`` with ``received`` bytes (uart, time, data)."""
        if state is not None:
            self.sync.apply(state)
        m = self.emu.machine
        self.lag = max(self.lag, target - m.clock.cycles / m.clock.hz)
        for name, t, data in received:
            over_the_wire(m.clock, self.uarts[name], t, self.lag, data)
        halted = _advance(m, target)
        out, self.out = self.out, []
        return out, self.sync.report(), halted


def _uart_child(conn, parent_end, build, args, uarts) -> None:
    parent_end.close()                                  # see _child
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    try:
        host = McuHost(build, args, uarts)
        conn.send(("ready", None))
        while True:
            try:
                msg = conn.recv()
            except EOFError:
                return
            if msg[0] == "stop":
                host.emu.save_state()
                conn.send(("stopped", findings(host.emu.machine)))
                return
            conn.send(("done", host.run(*msg[1:])))
    except Exception:  # pragma: no cover - reported to the parent
        conn.send(("error", traceback.format_exc()))


class RemoteUartMcu:
    """An MCU linked over UARTs, for :meth:`~marsemu.plant.cosim.CoSim.add_remote`.

    ``links`` maps each UART to where its bytes go: ``fn(time, data)``, called
    at the end of the slice they were sent in; :meth:`receive` queues bytes for
    the next slice.  ``build(*args)`` returns ``(emulator, sync)`` as for
    :class:`RemoteMcu`.  With ``parallel=False`` the MCU runs in this process."""

    def __init__(self, name: str, build: Callable, args: tuple, links: dict,
                 state: Optional[Callable[[], Any]] = None, parallel: bool = True):
        self.name, self.links, self.state = name, links, state
        self.report: Any = None
        self.halted: Optional[tuple] = None
        #: what strict mode found, once closed
        self.violations: List[dict] = []
        self._pending: List[tuple] = []
        self._busy = False
        #: how late what it sends arrives (see :func:`over_the_wire`): a whole slice, or the longest
        self.lag = UART_SLICE_S
        self._at: Optional[float] = None
        self.host = self.proc = None
        if not parallel:
            self.host = McuHost(build, args, tuple(links))
            return
        ctx = mp.get_context("fork")
        self.conn, child = ctx.Pipe()
        self.proc = ctx.Process(target=_uart_child, args=(child, self.conn, build, args, tuple(links)), daemon=True)
        self.proc.start()
        child.close()
        self._answer("ready")

    def _answer(self, what: str):
        try:
            msg = self.conn.recv()
        except EOFError:
            raise RuntimeError(f"{self.name} exited (exit code {self.proc.exitcode})") from None
        finally:
            self._busy = False
        if msg[0] != what:
            raise RuntimeError(f"{self.name} crashed:\n{msg[1]}")
        return msg[1]

    def receive(self, uart: str, t: float, data: bytes) -> None:
        self._pending.append((uart, t, data))

    def start(self, target: float) -> None:
        if self._at is not None:
            self.lag = max(self.lag, target - self._at)
        self._at = target
        job = (target, self._pending, self.state() if self.state else None)
        self._pending = []
        if self.host is not None:
            self._job = job
            return
        try:
            self.conn.send(("run", *job))
        except (BrokenPipeError, ConnectionResetError):
            raise RuntimeError(f"{self.name} exited (exit code {self.proc.exitcode})") from None
        self._busy = True

    def finish(self) -> None:
        sent, self.report, self.halted = (self.host.run(*self._job) if self.host is not None
                                          else self._answer("done"))
        for uart, t, data in sent:
            self.links[uart](t, data)

    def close(self) -> None:
        if self.host is not None:
            self.host.emu.save_state()
            self.violations = findings(self.host.emu.machine)
            return
        if self.proc.is_alive():
            try:
                if self._busy:
                    self._answer("done")
                self.conn.send(("stop",))
                self.violations = self._answer("stopped")
            except (EOFError, OSError):
                pass
            except RuntimeError as e:
                log.error("while it stopped: %s", e)
            self.proc.join(2)
