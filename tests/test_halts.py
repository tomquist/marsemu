"""Halts, lock-ups and resets of a synthetic B2500 image are visible in
whole-device runs (no firmware needed)."""
import json
import os
import struct
import urllib.request

import pytest

from marsemu.plant.b2500 import B2500
from marsemu.plant.cosim import CoSim, DeviceHalted, run_lockstep
from test_core import BASE, boot, make, thumb

IWDG = 0x40003000
SPIN = thumb(0xE7FE)
BKPT = thumb(0xBE00, 0xE7FE)
UDF = thumb(0xDE00, 0xE7FE)
#: r0 = IWDG, r1 = 0xCCCC; [r0] = r1 (start the watchdog, 0.4 s by default), then UDF
IWDG_THEN_UDF = thumb(0x4801, 0x4902, 0x6001, 0xDE00) + struct.pack("<II", IWDG, 0xCCCC)


def image(program, handler=None):
    """A 4 KiB image; ``handler``: code of its HardFault handler."""
    _, img = make(program, {3: BASE + 0x500} if handler is not None else None)
    if handler is not None:
        img[0x500:0x500 + len(handler)] = handler
    return bytes(img)


def device(program, handler=None, **kw):
    return B2500(image(program, handler), control_kwargs={"profile": "b2500-v3"}, **kw)


# ------------------------------------------------------------------ the machine
def test_bkpt_without_a_debugger_is_a_hard_fault():
    m, img = make(BKPT, {3: BASE + 0x500})
    img[0x500:0x502] = SPIN
    boot(m, img)
    assert m.run(cycles=10_000) == "time"
    assert m.nvic.active == [3] and m.nvic.hfsr == 1 << 31
    boot(m, img)
    m.debugger = True
    assert m.run(cycles=10_000) == "bkpt at 0x08000400"


def test_faults_are_kept_in_order_with_their_registers():
    """The fault that started it is not lost to the one in the handler."""
    m, img = make(thumb(0x2107, 0xDE00), {3: BASE + 0x500})      # movs r1,#7 ; udf
    img[0x500:0x502] = UDF
    boot(m, img)
    for _ in range(3):          # running a halted CPU again adds nothing
        assert m.run(cycles=10_000).startswith("fault: undefined instruction at pc=0x08000500")
    first, second, halt = m.events
    assert [e["kind"] for e in m.events] == ["fault", "fault", "halt"]
    assert first["pc"] == 0x08000402 and first["regs"]["r1"] == 7 and first["cfsr"] == 1 << 16
    assert second["pc"] == halt["pc"] == 0x08000500
    assert halt["count"] == 3
    json.dumps(list(m.events))


def test_missing_hard_fault_handler_locks_up():
    m, img = make(UDF)
    boot(m, img)
    assert "no HardFault handler" in m.run(cycles=10_000)


def test_a_reset_vector_without_the_thumb_bit_is_a_fault():
    """The CPU starts in the state the vector's bit 0 names, and has no other than Thumb."""
    m, img = make(SPIN, {3: BASE + 0x500})
    img[4:8] = struct.pack("<I", BASE + 0x400)
    img[0x500:0x502] = SPIN
    boot(m, img)
    assert m.run(cycles=10_000) == "time"
    assert m.nvic.active == [3] and m.nvic.cfsr == 1 << 17 and "reset vector 0x08000400" in m.events[0]["reason"]


def test_lockup_lets_the_running_watchdog_reset_the_chip():
    m, img = make(IWDG_THEN_UDF, {3: BASE + 0x500})
    img[0x500:0x502] = UDF
    boot(m, img)
    assert m.run(seconds=1.0) == "time"
    assert m.reset_count == 3 and m.last_reset == "IWDG"
    assert m.clock.seconds == pytest.approx(1.0, abs=1e-3)
    assert [e["kind"] for e in m.events][:5] == ["fault", "fault", "lockup", "reset", "fault"]
    assert next(e["t"] for e in m.events if e["kind"] == "reset") == pytest.approx(0.41, abs=0.01)


def test_locked_up_cpu_takes_no_interrupts():
    m, img = make(IWDG_THEN_UDF, {3: BASE + 0x500, 2: BASE + 0x600})
    img[0x500:0x502] = UDF
    img[0x600:0x602] = SPIN
    boot(m, img)
    m.run(seconds=0.01)
    pc = m.pc
    m.nvic.set_pending(2)       # NMI
    m.run(seconds=0.01)
    assert m.pc == pc and m.reset_count == 1


def test_unmapped_memory_is_an_event():
    # r0 = 0x70000000 ; r1 = [r0]
    m, img = make(thumb(0x4801, 0x6801, 0xE7FE, 0xBF00) + struct.pack("<I", 0x70000000))
    boot(m, img)
    m.run(cycles=10_000)
    ev, = m.events
    assert ev["kind"] == "unmapped" and "0x70000000" in ev["reason"] and ev["pc"] == 0x08000402


# ------------------------------------------------------------------ whole device
def test_spinning_device_runs_its_full_time():
    d = device(SPIN)
    d.run(1.0)
    st = d.status()
    assert d.time == pytest.approx(1.0) and st["halted"] is None and st["resets"] == 0
    assert d.control.time == pytest.approx(1.0, abs=1e-3)


@pytest.mark.parametrize("program, handler, why", [
    (BKPT, UDF, "undefined instruction at pc=0x08000500"),
    (UDF, UDF, "undefined instruction at pc=0x08000500"),
    (UDF, None, "no HardFault handler"),
])
def test_halt_ends_the_run_and_shows_in_status(program, handler, why):
    d = device(program, handler)
    d.run(3.0)
    assert d.time < 0.1
    h = d.status()["halted"]
    assert h["name"] == "control" and why in h["reason"]
    json.dumps(d.status())
    with pytest.raises(DeviceHalted, match="control MCU halted"):    # it cannot be run on silently
        d.run(1.0)


def test_a_reset_brings_a_halted_device_back():
    d = device(UDF, UDF)
    d.run(1.0)
    d.control.machine.write(BASE + 0x400, SPIN)
    d.control.machine.uc.ctl_flush_tb()
    d.control.machine.request_reset("pin")
    d.run(1.0)
    st = d.status()
    assert d.time > 1.0 and st["halted"] is None
    assert st["resets"] == 1 and st["last_reset"] == "pin" and "undefined" in st["last_fault"]


def test_raise_on_halt():
    d = device(UDF, UDF)
    d.sim.raise_on_halt = True
    with pytest.raises(DeviceHalted):
        d.run(1.0)


def test_watchdog_brings_a_crashed_device_back():
    d = device(IWDG_THEN_UDF, UDF)
    d.run(1.0)
    st = d.status()
    assert d.time == pytest.approx(1.0) and st["halted"] is None
    assert st["resets"] == 2 and st["last_reset"] == "IWDG"


def test_deliberate_stop_is_not_a_halt_and_resumes():
    d = device(SPIN)
    m = d.control.machine
    ticks = []
    d.sim.every(0.02, ticks.append)
    m.clock.after_ms(105, lambda: m.stop("quit"))
    assert d.sim.run(1.0) == "quit"
    assert d.status()["halted"] is None and m.clock.seconds == pytest.approx(0.105, abs=1e-3)
    d.run(0.1)                  # completes the interrupted slice first
    assert d.time > 0.199 and m.clock.seconds == pytest.approx(d.time, abs=1e-3)
    assert ticks == sorted(set(ticks)) and len(ticks) == round(d.time / 0.02)


@pytest.mark.skipif(not hasattr(os, "fork"), reason="needs fork")
def test_halt_in_a_child_process_is_reported():
    from marsemu.plant.remote import RemoteMcu
    from types import SimpleNamespace

    def build():
        from marsemu.emulator import Emulator
        emu = Emulator(image(UDF, UDF), profile="aux")
        return emu, SimpleNamespace(apply=lambda s: None, report=lambda: None)
    sim = CoSim()
    sim.add_remote(RemoteMcu("bms", build))
    try:
        assert "undefined instruction" in sim.run(1.0)
        assert sim.halted["name"] == "bms" and sim.now < 0.1
    finally:
        sim.close()


# ------------------------------------------------------------------ CLI, HTTP, dashboard
def _cli(tmp_path, program, handler, *options):
    from marsemu.cli import main
    f = tmp_path / "x.bin"
    f.write_bytes(image(program, handler))
    from marsemu import emulator
    real = emulator.detect
    emulator.detect = lambda *a: emulator.PROFILES["b2500-v3"]
    try:
        return main(["b2500", str(f), "--http-port", "0", *options])
    finally:
        emulator.detect = real


def test_cli_exit_code_tells_a_halt(tmp_path, capsys):
    assert _cli(tmp_path, SPIN, None, "-t", "0.5", "--lenient") == 0
    assert _cli(tmp_path, BKPT, UDF) == 1            # no -t: it ends by itself
    out, err = capsys.readouterr()
    assert "control MCU fault: bkpt at pc=0x08000400" in out
    assert "control MCU halted at" in err


def test_events_over_http():
    from marsemu.plant.venus3_cli import House, serve_http
    d = device(UDF, SPIN)
    d.run(0.1)
    srv = serve_http(0, House({}), d.status, events=lambda: list(d.control.machine.events))
    try:
        with urllib.request.urlopen(f"http://127.0.0.1:{srv.server_address[1]}/events", timeout=5) as r:
            ev, = json.load(r)
        assert ev["kind"] == "fault" and ev["pc"] == 0x08000400
    finally:
        srv.shutdown()
        srv.server_close()


def test_session_shows_the_halt_and_logs_an_alarm(tmp_path, monkeypatch):
    from marsemu import emulator
    from marsemu.ui.session import B2500Session
    monkeypatch.setattr(emulator, "detect", lambda *a: emulator.PROFILES["b2500-v3"])
    f = tmp_path / "x.bin"
    f.write_bytes(image(UDF, UDF))
    s = B2500Session(str(f), speed=0)
    s.start()
    s._thread.join(20)
    assert not s._thread.is_alive()
    snap = s.read()
    assert "halted" in snap["snapshot"]["error"] and not snap["snapshot"]["running"]
    assert snap["snapshot"]["mcu"]["halted"]["name"] == "control" and snap["snapshot"]["mcu"]["resets"] == 0
    assert sum(e["ch"] == "ALARM" for e in snap["events"]) == 3      # two faults and the halt
    s.stop()


def test_the_same_fault_after_a_reset_is_a_new_event():
    m, img = make(UDF, {3: BASE + 0x500})
    # HardFault handler: SCB->AIRCR = VECTKEY | SYSRESETREQ
    img[0x500:0x510] = thumb(0x4801, 0x4902, 0x6001, 0xE7FE) + struct.pack("<II", 0xE000ED0C, 0x05FA0004)
    boot(m, img)
    seen = []
    m.event_hooks.append(lambda e: seen.append(e["kind"]))
    m.run(cycles=200_000)
    assert seen[:5] == ["fault", "reset", "fault", "reset", "fault"]


def test_locked_up_cpu_without_a_watchdog_stays_so_until_a_reset():
    m, img = make(UDF, {2: BASE + 0x600})               # no HardFault handler, but one for the NMI
    img[0x600:0x604] = SPIN + SPIN
    boot(m, img)
    assert "no HardFault handler" in m.run(cycles=1000)
    m.nvic.set_pending(2)
    assert "no HardFault handler" in m.run(cycles=1000)
    assert m.pc != BASE + 0x600 and m.nvic.irq_count[2] == 0
    m.write(BASE + 0x400, SPIN)
    m.uc.ctl_flush_tb()
    m.request_reset("pin")
    assert m.run(cycles=1000) == "time"


def test_running_for_no_time_keeps_the_halt():
    d = device(UDF, UDF)
    d.run(1.0)
    assert d.sim.run(0) == "time" and d.status()["halted"]
    with pytest.raises(DeviceHalted):
        d.run(1.0)


def test_raise_on_halt_also_when_the_condition_is_met():
    d = device(UDF, UDF)
    assert d.sim.run(1.0, until=lambda: True) == "condition"
    d = device(UDF, UDF)
    d.sim.raise_on_halt = True
    with pytest.raises(DeviceHalted):
        d.sim.run(1.0, until=lambda: True)


def test_lockstep_refuses_devices_stopped_in_different_slices():
    a, b = device(SPIN), device(SPIN)
    m = a.control.machine
    m.clock.after_ms(5, lambda: m.stop("quit"))
    assert a.sim.run(0.1) == "quit"
    with pytest.raises(ValueError, match="mid-slice"):
        run_lockstep([a.sim, b.sim], 0.1)
    a.sim.run(0.02 - a.sim.now)
    b.sim.run(a.sim.now)
    assert run_lockstep([a.sim, b.sim], 0.1) == "time"
