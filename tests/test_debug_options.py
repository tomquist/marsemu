"""Debugging options on whole-device commands, the event log and the GDB
server, with synthetic images (no firmware needed)."""
import json
import socket
import struct

import pytest

from marsemu.analysis.gdbstub import GdbServer
from marsemu.cli import build_parser, main
from test_core import BASE, boot, make, thumb
from test_halts import IWDG_THEN_UDF, SPIN, UDF, device, image

#: movs r4,#0 ; loop: adds r4,#1 ; ldr r0,=0x20000100 ; str r4,[r0] ; b loop
COUNT = thumb(0x2400, 0x3401, 0x4801, 0x6004, 0xE7FB, 0xBF00) + struct.pack("<I", 0x20000100)
#: r0 = GPIOB ; r1 = [r0] ; [r0] = r1 ; b .
GPIO = thumb(0x4801, 0x6801, 0x6001, 0xE7FE) + struct.pack("<I", 0x40010C00)

OPTIONS = ["--gdb", "3333", "--no-watchdog", "--uid", "00" * 12, "--device-type", "HMJ-2", "--trace-irq",
           "--trace-mmio", "t", "--coverage", "c", "--inject", "3:+=cd=1"]


@pytest.mark.parametrize("cmd", [["run", "a"], ["b2500", "a"], ["venus3", "a", "b"], ["venusd", "a", "b"],
                                 ["venusa", "a", "b"], ["venusce", "a", "b"], ["jupiter", "a"], ["venusmini", "a"]])
def test_every_mcu_command_takes_the_debugging_options(cmd):
    a = build_parser().parse_args(cmd + OPTIONS)
    assert a.gdb == 3333 and a.no_watchdog and a.trace_mmio == "t" and a.inject == ["3:+=cd=1"]


@pytest.fixture
def b2500(tmp_path, monkeypatch):
    from marsemu import emulator
    monkeypatch.setattr(emulator, "detect", lambda *a: emulator.PROFILES["b2500-v3"])

    def run(program, *options, handler=None):
        f = tmp_path / "x.bin"
        f.write_bytes(image(program, handler))
        return main(["b2500", str(f), "--http-port", "0", *options])
    return run


def test_whole_device_traces_and_coverage(b2500, tmp_path):
    t, c = tmp_path / "t", tmp_path / "c"
    assert b2500(GPIO, "-t", "0.2", "--trace-mmio", str(t), "--coverage", str(c)) == 0
    lines = [x.split()[1:4] for x in t.read_text().splitlines()]
    assert [x[:2] for x in lines] == [["08000402", "r"], ["08000404", "w"]] and lines[0][2].startswith("GPIOB.")
    assert "0x08000400" in c.read_text()


def test_whole_device_without_watchdog(b2500, capsys):
    assert b2500(IWDG_THEN_UDF, "-t", "1", "--lenient", handler=UDF) == 0          # recovers by itself
    assert "reset (IWDG)" in capsys.readouterr().out
    assert b2500(IWDG_THEN_UDF, "-t", "1", "--no-watchdog", handler=UDF) == 1


def test_whole_device_json_log_has_events_and_status(b2500, tmp_path):
    log = tmp_path / "j"
    assert b2500(SPIN, "-t", "1", "--lenient", "--status-every", "0.4", "--json-log", str(log), "--inject", "0.5:a/b=cd=1") == 0
    rows = [json.loads(x) for x in log.read_text().splitlines()]
    status = [r for r in rows if r["kind"] == "status"]
    assert len(status) == 2 and {"t", "ac_w", "soc", "grid", "resets"} <= set(status[0])
    assert [r["text"] for r in rows if r["kind"] == "MQTT<"] == ["a/b cd=1"]


def test_json_log_records_what_the_module_reports(tmp_path):
    from types import SimpleNamespace
    from marsemu.debugopts import EventPrinter
    d = device(SPIN)
    p = EventPrinter(d.control, SimpleNamespace(json_log=str(tmp_path / "j"), at=True), echo=False)
    p.attach()
    d.control.fc41d.emit("mqtt_publish", "t", b"x=1")
    d.control.fc41d.emit("at", "AT+QSTAAPINFO=home,secret")
    p.close()
    a, b = [json.loads(x) for x in open(tmp_path / "j")]
    assert a["kind"] == "MQTT>" and a["text"] == "t x=1"
    assert b["kind"] == "AT" and "secret" not in b["text"]


# ------------------------------------------------------------------ GDB
class Cpu:
    """An emulator as far as GdbServer needs one."""

    def __init__(self, program):
        self.machine = boot(*make(program))

    def run(self, seconds):
        return self.machine.run(seconds=seconds)


@pytest.fixture
def gdb():
    ends = []

    def attach(emu, **kw):
        g = GdbServer(emu, 0, **kw)
        g.conn, other = socket.socketpair()
        ends.extend((g.conn, other))
        g.peer = other
        g.m.debugger = True
        return g
    yield attach
    for s in ends:
        s.close()


def le(v):
    return struct.pack("<I", v).hex()


def test_gdb_registers_breakpoints_and_watchpoints(gdb):
    g = gdb(Cpu(COUNT))
    assert g.handle("pf") == le(BASE + 0x400)
    assert g.handle("P1=" + le(0x1234)) == "OK" and g.handle("p1") == le(0x1234)
    assert g.handle("g")[8:16] == le(0x1234)
    loop = BASE + 0x402
    assert g.handle(f"Z0,{loop:x},2") == "OK"
    assert g.handle("c").startswith("T05swbreak") and g.m.pc == loop
    assert g.handle("c").startswith("T05swbreak") and g.m.reg("r4") == 1
    assert g.handle(f"z0,{loop:x},2") == "OK"
    assert g.handle("Z2,20000100,4") == "OK"
    assert g.handle("c") == "T05watch:20000100;"
    assert g.handle("m8000400,2") == "0024"
    assert g.handle("s") == "S05"


def test_gdb_runs_the_whole_device(gdb):
    """Continue advances the co-simulation, so its callbacks (meter, status,
    setup) fire up to the breakpoint, and time goes on evenly after it."""
    # r1 = 0x1B0000 ; loop: subs r1,#1 ; bne loop ; (0.05 s at 2 cycles) movs r5,#9 ; b start
    d = device(thumb(0x211B, 0x0409, 0x3901, 0xD1FD, 0x2509, 0xE7F9))
    m = d.control.machine
    ticks = []
    d.sim.every(0.005, ticks.append)
    g = gdb(d.control, sim=d.sim)
    g.handle(f"Z0,{BASE + 0x408:x},2")
    for n in (1, 2, 3):
        assert g.handle("c").startswith("T05swbreak") and m.pc == BASE + 0x408
        t = m.clock.seconds
        assert abs(d.time - t) <= d.sim.slice_s + 1e-9
        assert abs(len(ticks) - t / 0.005) <= d.sim.slice_s / 0.005 + 1
    assert t > 0.06


def test_gdb_ctrl_c_stops_the_whole_device(gdb):
    d = device(SPIN)
    g = gdb(d.control, sim=d.sim)
    g.peer.sendall(b"\x03")
    assert g.handle("c") == "S02"
    # also between two slices, when no MCU is running
    d.sim.every(0.02, lambda t: setattr(g, "hit", "S02"))
    assert g.handle("c") == "S02"


def test_gdb_gets_a_crash_as_a_stop(gdb):
    d = device(UDF, UDF)
    g = gdb(d.control, sim=d.sim)
    assert g.handle("c") == "S05"
    assert d.sim.halted is None and d.control.machine.pc == BASE + 0x500


def test_gdb_gets_a_crash_as_a_stop_with_the_watchdog_running(gdb):
    d = device(IWDG_THEN_UDF, UDF)
    g = gdb(d.control, sim=d.sim)
    assert g.handle("c") == "S05"
    assert d.control.machine.reset_count == 1


def test_halt_of_another_mcu_under_gdb_ends_the_command(b2500, monkeypatch, capsys):
    from marsemu.debugopts import DebugTools
    monkeypatch.setattr(DebugTools, "serve_gdb", lambda self, sim=None: setattr(
        sim, "halted", {"name": "bms", "reason": "fault: test", "t": 0.0}))
    assert b2500(SPIN, "-t", "0.1", "--gdb", "1") == 1
    assert "bms MCU halted" in capsys.readouterr().err


def test_cortex_m_only_options_say_so_on_a_c28x(capsys):
    from types import SimpleNamespace
    from marsemu.c28x.machine import C28xMachine
    from marsemu.debugopts import DebugTools
    emu = SimpleNamespace(machine=C28xMachine())
    args = build_parser().parse_args(["run", "a", "--watch", "0x100"])
    with pytest.raises(SystemExit, match="Cortex-M"):
        DebugTools(emu, args, None)
    args = build_parser().parse_args(["run", "a", "--report-unmodelled"])
    DebugTools(emu, args, SimpleNamespace(close=lambda: None)).finish()
    out = capsys.readouterr().out
    assert "nothing unmodelled" not in out and "Cortex-M" in out


def test_gdb_connection_that_breaks_leaves_no_debugger(monkeypatch):
    g = GdbServer(Cpu(COUNT), 0)
    near, far = socket.socketpair()

    class Listener:
        setsockopt = bind = listen = lambda self, *a: None
        accept = lambda self: (near, None)

    def reset():
        assert g.m.debugger
        raise ConnectionResetError
    monkeypatch.setattr("marsemu.analysis.gdbstub.socket.socket", lambda *a: Listener())
    g._recv_packet = reset
    with pytest.raises(ConnectionResetError):
        g.serve()
    assert not g.m.debugger and near.fileno() == -1
    far.close()


def test_strict_mode_is_the_default(b2500, capsys):
    missing = thumb(0x4801, 0x6801, 0xE7FE, 0xBF00) + struct.pack("<I", 0x70000000)
    assert b2500(missing, "-t", "0.2", handler=SPIN) == 3
    assert "read of 0x70000000" in capsys.readouterr().out
    assert b2500(missing, "-t", "0.2", "--lenient", handler=SPIN) == 0
    assert "strict:" not in capsys.readouterr().out
    with pytest.raises(SystemExit):
        b2500(SPIN, "--strict", "--lenient")


@pytest.mark.parametrize("strict", [True, False])
def test_only_strict_boards_count_as_checked(strict):
    from marsemu.emulator import Emulator
    from marsemu.plant.cosim import CoSim
    emu, sim = Emulator(image(SPIN), profile="b2500-v3", strict=strict), CoSim()
    sim.add_emulator(emu)
    emu.machine.violation("clock chip", "x", "some models note this without strict mode too", note=True)
    assert len(sim.violations()) == strict


def test_boards_without_a_strict_mode_run_without_it():
    from marsemu.core.strict import CLOCK_MAPS, NotSupported
    from marsemu.emulator import PROFILES, Emulator
    for name, p in PROFILES.items():
        if p.soc == "f2803x":
            continue
        assert Emulator(image(SPIN), profile=name).machine.strict is (p.soc in CLOCK_MAPS), name
        assert not Emulator(image(SPIN), profile=name, strict=False).machine.strict
        if p.soc not in CLOCK_MAPS:
            with pytest.raises(NotSupported):
                Emulator(image(SPIN), profile=name, strict=True)


def test_strict_mode_decides_the_exit_code(b2500, capsys):
    assert b2500(SPIN, "-t", "0.2", "--strict") == 0
    assert "nothing found" in capsys.readouterr().out
    assert b2500(GPIO, "-t", "0.2", "--strict", "--strict-seed", "5") == 0           # only a note: GPIOB has no clock
    assert "note: GPIOB: written with its clock off" in capsys.readouterr().out
    missing = thumb(0x4801, 0x6801, 0xE7FE, 0xBF00) + struct.pack("<I", 0x30000000)
    assert b2500(missing, "-t", "0.2", "--strict", handler=SPIN) == 3
    assert "memory: read of 0x30000000" in capsys.readouterr().out
    jump = thumb(0x4801, 0x4700, 0xE7FE, 0xBF00) + struct.pack("<I", 0x30000001)
    assert b2500(jump, "-t", "0.2", "--strict", handler=SPIN) == 3
    assert "instruction fetch from 0x30000000" in capsys.readouterr().out
