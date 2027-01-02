"""Debugging options shared by ``run`` and the whole-device commands: tracing,
coverage, GDB, timed MQTT messages, the MCU's identity and the event log."""
from __future__ import annotations

import json
import logging
import re
from typing import List

from .core.strict import findings

#: Wi-Fi passwords in the AT transcript: AT+QSTAAPINFO[DEF]=<ssid>,<pwd>, and
#: the app's BLE frame "<ssid><.,.><pwd>" that a real module passes on raw.
_WIFI_AT = re.compile(r"(AT\+QSTAAPINFO(?:DEF)?=[^,]*,)(.*)", re.IGNORECASE)
_WIFI_BLE = re.compile(r"(<\.,\.>).*")


def redact_wifi(text: str) -> str:
    text = _WIFI_AT.sub(r"\1<password>", text)
    return _WIFI_BLE.sub(r"\1<password>", text)


def add_strict_options(p) -> None:
    g = p.add_argument_group("strict mode", "Of every board whose firmware runs.")
    s = g.add_mutually_exclusive_group()
    s.add_argument("--strict", action="store_true", default=None,
                   help="refuse what the chip refuses (accesses to missing memory, peripherals without a clock, wrong "
                        "baud rates, ...), list it at exit and exit with 3: the default")
    s.add_argument("--lenient", dest="strict", action="store_false",
                   help="let the firmware get as far as possible instead: it may run here and fail on the device")
    g.add_argument("--strict-seed", type=int, default=0, metavar="SEED",
                   help="strict mode: another random content of the RAM at power-on")


def strict_options(args) -> dict:
    """The keyword arguments of :class:`~marsemu.emulator.Emulator` for them."""
    out: dict = {}
    if args.strict is not None:
        out["strict"] = args.strict
    if args.strict_seed:
        out["strict_seed"] = args.strict_seed
    return out


def strict_report(machine, sim=None) -> int:
    """Print what strict mode found; returns the exit code: 3 if there is a violation.  With
    ``sim`` (a closed :class:`~marsemu.plant.cosim.CoSim`) on any MCU of the device."""
    all_ = sim.violations() if sim else findings(machine)
    if not getattr(machine, "strict", False) and not all_:
        return 0
    found = [v for v in all_ if not v["note"]]
    print("strict: would not work on the device:" if found else "strict: nothing found (this is no proof that it "
          "works on a device)")
    for v in found + [v for v in all_ if v["note"]]:
        mcu = f"{v['mcu']}: " if v.get("mcu", "control") != "control" else ""
        print(f"  {mcu}{'note' if v['note'] else v['kind']}: {v['text']}, first at t={v['t']:.3f}"
              + (f" pc=0x{v['pc']:08x}" if v["pc"] is not None else "")
              + (f", {v['count']} times" if v["count"] > 1 else ""), flush=True)
    return 3 if found else 0

def add_debug_options(p) -> None:
    add_strict_options(p)
    g = p.add_argument_group("debugging", "Of the MCU that talks to the Wi-Fi module; the other boards of a "
                             "whole device (BMS, inverter, MPPT) are not covered.")
    g.add_argument("--device-type", help="factory device type to seed, e.g. HMA-1 or HMJ-2 (B2500 only; default: "
                   "HMJ-2 for builds for the HMJ board, else the profile's)")
    g.add_argument("--uid", help="MCU unique ID as 24 hex digits (default: derived from the image)")
    g.add_argument("--gdb", metavar="PORT", type=int, help="halt at reset and serve the GDB remote protocol")
    g.add_argument("--no-watchdog", action="store_true", help="a watchdog that expires does not reset (handy when debugging)")
    g.add_argument("--lsi-hz", type=int, metavar="HZ",
                   help="frequency of the MCU's low-speed oscillator, which clocks the watchdog (default 40000; the "
                        "N32G45x's datasheet allows 30000 to 60000; Cortex-M images only)")
    g.add_argument("--cpu-speed", type=float, default=100, metavar="PERCENT",
                   help="how fast the MCU's CPU works, in percent of what the manuals give for each instruction: shows "
                        "whether a firmware gets by with less, e.g. 80; timers and buses keep their speed (default 100; "
                        "Cortex-M images only)")
    g.add_argument("--inject", action="append", default=[], metavar="T:TOPIC=PAYLOAD",
                   help="at virtual second T deliver an MQTT message, e.g. '30:+/App/+/ctrl=cd=1' "
                        "(+ in the topic is replaced by the firmware's subscription)")
    g.add_argument("--trace-mmio", metavar="FILE", help="write every peripheral access to FILE")
    g.add_argument("--trace-irq", action="store_true", help="log exception entry/exit")
    g.add_argument("--coverage", metavar="FILE", help="write executed basic blocks to FILE at exit")
    g.add_argument("--watch", action="append", default=[], metavar="ADDR[:LEN]",
                   help="print, and write to --json-log, each write of the CPU to these bytes, with pc, old and new "
                        "value, e.g. 0x20001234:2 (LEN default 4; Cortex-M images only)")
    g.add_argument("--report-unmodelled", action="store_true",
                   help="list at exit what the firmware used that is not modelled (also with -v; Cortex-M images only)")
    g.add_argument("--worn-flash", action="store_true",
                   help="programming and erasing the MCU's flash takes the datasheet's longest time, as after 10000 "
                        "erases, instead of the typical one (Cortex-M images only)")
    g.add_argument("--latency-seed", type=int, metavar="SEED",
                   help="vary the response times of the network's HTTP servers and of the built-in meter at random "
                        "(default: always the same)")


def emulator_options(args) -> dict:
    """The keyword arguments of :class:`~marsemu.emulator.Emulator` among them."""
    out: dict = {"watchdog": not args.no_watchdog}
    if args.uid:
        out["uid"] = bytes.fromhex(args.uid)
    if args.device_type:
        out["device_type"] = args.device_type
    if args.latency_seed is not None:
        out["latency_seed"] = args.latency_seed
    if args.lsi_hz is not None:
        out["lsi_hz"] = args.lsi_hz
    if args.cpu_speed != 100:
        out["cpu_speed"] = args.cpu_speed
    if args.worn_flash:
        out["worn_flash"] = True
    return {**out, **strict_options(args)}


class EventPrinter:
    """Prints what the device does (``echo``) and writes it to ``--json-log``:
    one object per line with ``t``, ``kind`` and ``text``."""

    def __init__(self, emu, args, echo: bool = True):
        self.emu = emu
        self.args = args
        self.echo = echo
        self.json = open(args.json_log, "a") if args.json_log else None

    def ts(self) -> str:
        return f"[{self.emu.time:9.3f}]"

    def record(self, obj: dict) -> None:
        if self.json:
            self.json.write(json.dumps(obj) + "\n")
            self.json.flush()

    def out(self, kind: str, text: str, show: bool = False, **extra) -> None:
        if kind.startswith("AT"):
            text = redact_wifi(text)
        if self.echo or show:
            print(f"{self.ts()} {kind:<8} {text}", flush=True)
        self.record({"t": round(self.emu.time, 4), "kind": kind, "text": text, **extra})

    def attach(self) -> None:
        e = self.emu
        a = self.args
        e.on("mqtt_publish", lambda t, p: self.out("MQTT>", f"{t} {p.decode('latin1')}", topic=t))
        e.on("mqtt_subscribe", lambda t: self.out("MQTT-SUB", t))
        e.on("mqtt_connect", lambda s: self.out("MQTT", f"connected #{s.idx} {s.host}:{s.port} id={s.client_id}"))
        e.on("ble_notify", lambda u, d: self.out("BLE>", f"{u} {d.hex()}", data=d.hex()))
        e.on("ble_name", lambda n: self.out("BLE", f"name {n}"))
        e.on("http", lambda m, u, b: self.out("HTTP", f"{m} {u}" + (f" body={b[:200]!r}" if b else "")))
        e.on("ota", lambda u: self.out("OTA", f"module update requested from {u}"))
        e.on("wifi_config", lambda s, pw: self.out("WIFI", f"credentials set ssid={s!r}"))
        e.on("tcp_send", lambda sid, d, extra: self.out("SOCK>", f"#{sid} {d.hex() if any(b < 32 and b not in (10, 13) for b in d) else d.decode('latin1')} {extra or ''}"))
        if a.at:
            e.on("at", lambda l: self.out("AT", l))
            # answers of a real module (--module-serial), with how long after
            # the MCU's last line they arrived (wall clock)
            e.on("at_rx", lambda l, ms=None: self.out("AT<", l if ms is None else f"{l}  (+{ms:.0f} ms)"))
        if not getattr(a, "quiet_uart", False):
            only = getattr(a, "uart", None)

            def con(ch, line):
                if ch in ("USART1", "USART2", "USART3", "UART4", "UART5", "UART6", "UART7", "itm"):
                    if only and ch not in only:
                        return
                    self.out(ch, line)
            e.console_listeners.append(con)

    def close(self) -> None:
        if self.json:
            self.json.close()
            self.json = None


def unmodelled_report(machine) -> List[str]:
    """:meth:`Bus.unmodelled <marsemu.core.bus.Bus.unmodelled>` as text, a line per entry."""
    out = []
    for e in getattr(machine.bus, "unmodelled", list)():        # not on a C28x
        at = f"first at t={e['t']:.3f} pc=0x{e['pc']:08x}"
        if e["kind"] == "memory":
            out.append(f"unmapped memory 0x{e['address']:08x}: {e['access']}, {at}")
            continue
        what = f"{e['peripheral']}.{e['register']} (0x{e['address']:08x})"
        if e["kind"] == "poll":
            out.append(f"{what}: polled without end, value forced to 0x{e['value']:08x} {e['count']}x, {at}")
        else:
            out.append(f"{what}: {e['access']} {e['count']}x, {at}, value 0x{e['value']:08x}")
    return out


class DebugTools:
    """Applies the options to a running :class:`~marsemu.emulator.Emulator`."""

    def __init__(self, emu, args, printer: EventPrinter):
        self.emu, self.args, self.printer = emu, args, printer
        self.tracer = self.coverage = None
        if args.trace_irq:
            emu.machine.exc_trace = True
            logging.getLogger("emu.cpu").setLevel(logging.DEBUG)
        if args.trace_mmio:
            from .analysis.trace import MmioTracer
            self.tracer = MmioTracer(emu, args.trace_mmio)
        if args.coverage:
            from .analysis.trace import Coverage
            self.coverage = Coverage(emu)
        self._inject(args.inject)
        if args.watch and not hasattr(emu.machine, "add_mem_hook"):
            raise SystemExit("--watch works on Cortex-M images only")
        for spec in args.watch:
            addr, _, size = spec.partition(":")
            emu.machine.add_mem_hook(int(addr, 0), self._written, int(size or "4", 0))

    def _written(self, a) -> None:
        w = 2 * a.size
        self.printer.out("WATCH", f"0x{a.addr:08x}: 0x{a.old:0{w}x} -> 0x{a.new:0{w}x} at pc=0x{a.pc:08x}", show=True,
                         addr=a.addr, size=a.size, old=a.old, new=a.new, pc=a.pc)

    def _inject(self, specs) -> None:
        subs = []
        pending = []
        for spec in specs:
            t, _, rest = spec.partition(":")
            topic, _, payload = rest.partition("=")
            pending.append((float(t), topic, payload.encode()))
        if not pending:
            return
        pending.sort()
        self.emu.on("mqtt_subscribe", subs.append)

        def injector():
            while pending and self.emu.time >= pending[0][0]:
                _, topic, payload = pending.pop(0)
                if "+" in topic and subs:
                    from .fc41d.module import topic_matches
                    cands = [s for s in subs if topic_matches(topic, s)] or subs
                    topic = cands[0]
                self.printer.out("MQTT<", f"{topic} {payload.decode('latin1')}", show=True)
                self.emu.mqtt_inject(topic, payload)
        self.emu.machine.slice_hooks.append(injector)

    def serve_gdb(self, sim=None) -> None:
        """Wait for gdb and serve it until it detaches.  With ``sim`` (a
        :class:`~marsemu.plant.cosim.CoSim`) the whole device runs when the CPU does."""
        if not self.args.gdb:
            return
        from .analysis.gdbstub import GdbServer
        GdbServer(self.emu, self.args.gdb, sim=sim).serve()

    def finish(self, sim=None) -> int:
        """Write and print the results; returns the exit code of :func:`strict_report`."""
        if self.coverage:
            self.coverage.save(self.args.coverage)
        if self.tracer:
            self.tracer.close()
        self.printer.close()
        if not hasattr(self.emu.machine.bus, "unmodelled"):
            if self.args.report_unmodelled:
                print("--report-unmodelled works on Cortex-M images only: nothing was recorded")
        elif self.args.report_unmodelled or self.args.verbose:
            lines = unmodelled_report(self.emu.machine)
            print("not modelled, but used by the firmware:" if lines else "nothing unmodelled was used")
            for line in lines:
                print("  " + line, flush=True)
        return strict_report(self.emu.machine, sim)
