"""RemoteMcu's child process: it must never outlive the run that started it,
and it saves its state when the parent stops it, Ctrl-C or not."""
import os
import signal
import time
from types import SimpleNamespace

import pytest

from marsemu.plant.remote import RemoteMcu


def _fake_build(saved_path):
    """A stand-in MCU with the surface _child uses (no firmware needed)."""
    def save_state():
        open(saved_path, "w").write("saved")
    can = SimpleNamespace(tx_listeners=[], inject=lambda *a: None)
    clock = SimpleNamespace(hz=1_000_000, cycles=0, at=lambda *a: None)
    machine = SimpleNamespace(bus=SimpleNamespace(get=lambda name: can), clock=clock,
                              run=lambda cycles: setattr(clock, "cycles", clock.cycles + cycles))
    emu = SimpleNamespace(machine=machine, time=0.0, save_state=save_state)
    sync = SimpleNamespace(apply=lambda state: None, report=lambda: None)
    return emu, sync


def _wait_dead(proc, timeout=5.0):
    proc.join(timeout)
    return not proc.is_alive()


@pytest.mark.skipif(not hasattr(os, "fork"), reason="needs fork")
def test_child_exits_when_the_parent_end_of_the_pipe_closes(tmp_path):
    """The parent dying (SIGKILL, a crash) closes its end of the pipe; the
    child must see EOF then, which it can't while it holds a copy of that end
    itself (inherited through the fork)."""
    r = RemoteMcu("bms", _fake_build, (str(tmp_path / "state"),))
    r.start(0.001)
    r.finish()
    r.conn.close()
    assert _wait_dead(r.proc), "child kept running after the parent end closed"


@pytest.mark.skipif(not hasattr(os, "fork"), reason="needs fork")
def test_child_ignores_ctrl_c_and_saves_its_state_when_stopped(tmp_path):
    """Ctrl-C reaches the whole process group; the child must leave stopping
    to the parent, which then has it save its state."""
    saved = tmp_path / "state"
    r = RemoteMcu("bms", _fake_build, (str(saved),))
    os.kill(r.proc.pid, signal.SIGINT)
    time.sleep(0.2)
    assert r.proc.is_alive()
    r.start(0.001)
    r.finish()
    r.close()
    assert _wait_dead(r.proc)
    assert saved.read_text() == "saved"


@pytest.mark.skipif(not hasattr(os, "fork"), reason="needs fork")
def test_a_child_that_died_is_reported_not_waited_for(tmp_path):
    r = RemoteMcu("bms", _fake_build, (str(tmp_path / "state"),))
    r.proc.kill()
    assert _wait_dead(r.proc)
    with pytest.raises(RuntimeError, match="bms exited"):
        r.start(0.001)
        r.finish()


def _failing_build(saved_path):
    emu, sync = _fake_build(saved_path)
    emu.save_state = lambda: 1 / 0
    return emu, sync


@pytest.mark.skipif(not hasattr(os, "fork"), reason="needs fork")
def test_a_child_that_fails_while_it_stops_has_no_findings(tmp_path, caplog):
    r = RemoteMcu("bms", _failing_build, (str(tmp_path / "state"),))
    r.close()
    assert r.violations == [] and "bms failed while it stopped" in caplog.text and "ZeroDivisionError" in caplog.text


# ------------------------------------------------------------- boards on UARTs
def _uart_build(saved_path):
    """A stand-in MCU that answers every byte on UART5 one higher, 2 ms later."""
    clock = SimpleNamespace(hz=1_000_000, cycles=0, due=[])
    clock.at = lambda when, fn, name: clock.due.append((when, fn))

    class Uart:
        def __init__(self):
            self.tx_listeners, self.device = [], object()

        def inject(self, data):
            clock.due.append((clock.cycles + 2000, lambda: [fn(bytes(b + 1 for b in data)) for fn in self.tx_listeners]))
    uart = Uart()

    def run(cycles):
        end = clock.cycles + cycles
        while clock.due and min(clock.due, key=lambda d: d[0])[0] <= end:
            job = min(clock.due, key=lambda d: d[0])
            clock.due.remove(job)
            clock.cycles = job[0]
            emu.time = clock.cycles / clock.hz
            job[1]()
        clock.cycles = end
        emu.time = end / clock.hz
    emu = SimpleNamespace(machine=SimpleNamespace(bus=SimpleNamespace(get=lambda name: uart), clock=clock, run=run),
                          time=0.0, taps={}, save_state=lambda: open(saved_path, "w").write("saved"))
    seen = []
    return emu, SimpleNamespace(apply=seen.append, report=lambda: list(seen))


@pytest.mark.parametrize("parallel", [False, pytest.param(True, marks=pytest.mark.skipif(
    not hasattr(os, "fork"), reason="needs fork"))])
def test_uart_board_exchanges_bytes_and_state_each_slice(tmp_path, parallel):
    from marsemu.plant.remote import RemoteUartMcu
    got = []
    r = RemoteUartMcu("board", _uart_build, (str(tmp_path / "state"),), {"UART5": lambda t, d: got.append((t, d))},
                      state=lambda: "state", parallel=parallel)
    r.receive("UART5", 0.003, b"\x10\x20")
    for k in (1, 2):
        r.start(0.005 * k)
        r.finish()
    assert got == [(0.010, b"\x11\x21")]         # a slice of 5 ms and the 2 ms of the answer
    assert r.report == ["state", "state"]
    r.close()
    assert (tmp_path / "state").read_text() == "saved"


def test_bytes_keep_their_distance_across_the_slices():
    """A gap would be an idle line within a frame: the Venus E Mini's control then drops the answer."""
    from marsemu.plant.remote import McuHost, over_the_wire
    clock = SimpleNamespace(hz=1_000_000, cycles=0, due=[])
    clock.at = lambda when, fn, name: clock.due.append((when, fn))
    came = []
    uart = SimpleNamespace(tx_listeners=[], device=None, inject=lambda data: came.append(clock.cycles))

    def run(cycles):
        end = clock.cycles + cycles
        for job in sorted((d for d in clock.due if d[0] <= end), key=lambda d: d[0]):
            clock.due.remove(job)
            clock.cycles = job[0]
            job[1]()
        clock.cycles = end
    emu = SimpleNamespace(machine=SimpleNamespace(bus=SimpleNamespace(get=lambda name: uart), clock=clock, run=run),
                          time=0.0, taps={})
    host = McuHost(lambda: (emu, SimpleNamespace(apply=None, report=lambda: None)), (), ("UART5",))
    sent = [0.00195 + k * 0.00052 for k in range(8)]            # the first at the very end of a slice of 2 ms
    for k in range(6):                                          # each slice gets what was sent in the one before
        host.run(0.002 * (k + 1), [("UART5", t, b"x") for t in sent if 0.002 * (k - 1) < t <= 0.002 * k], None)
    assert len(came) == 8 and all(abs(b - a - 520) <= 1 for a, b in zip(came, came[1:]))

    clock.cycles, clock.due, came[:] = 0, [], []                # short slices before a whole one
    host = McuHost(lambda: (emu, SimpleNamespace(apply=None, report=lambda: None)), (), ("UART5",))
    for end, got in ((0.001, []), (0.0015, [0.00095]), (0.0035, [0.00147]), (0.0055, [])):
        host.run(end, [("UART5", t, b"x") for t in got], None)
    assert came == [2950, 3470]

    clock.cycles, clock.due, came[:] = 4000, [], []             # the other way, at the end of each slice
    for end in (0.004, 0.006, 0.008, 0.010):
        clock.cycles = int(end * 1e6)
        for job in [d for d in clock.due if d[0] <= clock.cycles]:
            clock.due.remove(job)
            came.append(job[0])
        for t in sent:
            if end - 0.002 < t <= end:
                over_the_wire(clock, SimpleNamespace(inject=lambda data: came.append(clock.cycles)), t, 0.002, b"x")
    came += [d[0] for d in clock.due]
    assert all(abs(b - a - 520) <= 1 for a, b in zip(sorted(came), sorted(came)[1:]))


def test_what_a_board_sends_is_equally_late_after_a_short_slice(tmp_path):
    from marsemu.plant.remote import RemoteUartMcu
    r = RemoteUartMcu("board", _uart_build, (str(tmp_path / "state"),), {}, parallel=False)
    lags = []
    for end in (0.001, 0.0015, 0.0035):
        r.start(end)
        r.finish()
        lags.append(r.lag)
    assert lags == [0.002] * 3
