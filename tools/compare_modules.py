#!/usr/bin/env python3
"""Run the same MCU firmware with different module firmwares and compare what comes out.

    python tools/compare_modules.py B2500.bin VENUS.bin --module QUECTEL.rbl --module image_bk7231n_app.ota.rbl \\
        --ssid MyNetwork --wifi-password MyPassword

Each MCU firmware boots once with each module image, until it is online and
settled.  Then every check runs in a fork of that booted emulator:

* ``requests``: status requests over MQTT (``cd=1``) at staggered moments, and
  how many the device answered and how fast.  Real devices miss some: the MCU
  does not listen while it does something else.
* ``ble``: a phone connects and asks for the status.
* faults: the network or a part misbehaves for a while; the number is how many
  seconds after its end the device answers a request again (asked every 3 to 7 s).

The table ends with the AT commands that failed with one module only.  Times
are the device's, not this computer's.  Needs ``os.fork`` (Linux, macOS).
"""
from __future__ import annotations

import argparse
import collections
import json
import os
import random
import re
import statistics
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

STATUS = b"cd=1"
BLE_STATUS = bytes.fromhex("7305230356")


class Device:
    def __init__(self, firmware: str, module: str, args):
        from marsemu.emulator import Emulator
        from marsemu.fc41d.module import Fc41dConfig
        from marsemu.fc41d.options import network_config
        self.e = e = Emulator(firmware, fc41d_firmware=module,
                              fc41d=Fc41dConfig(**network_config(args)))
        self.m = e.fc41d
        self.m.keep_transcript = True
        self.topic = None
        self.published, self.notified = [], []
        self.waited = 0.0
        e.on("mqtt_subscribe", self._subscribed)
        e.on("mqtt_publish", lambda topic, payload, *a: "/device/" in topic and self.published.append(e.time))
        e.on("ble_notify", lambda uuid, data: self.notified.append(bytes(data)))

    def _subscribed(self, topic, *a) -> None:
        if topic.endswith("ctrl"):
            self.topic = topic

    def quiet(self, seconds: float, at_most: float = 20) -> None:
        """Run until the device has published nothing for ``seconds``."""
        end = self.e.time + at_most
        while self.e.time < end:
            n = len(self.published)
            self.e.run(seconds, until=lambda: len(self.published) > n)
            if len(self.published) == n:
                return

    def answers(self, seconds: float) -> bool:
        """Ask for the status; whether anything came back within ``seconds``, which pass either way.

        ``waited`` is how long it took.  After a miss a late answer gets time to
        arrive, so that it does not count for the next request."""
        n, t = len(self.published), self.e.time
        asked = self.e.mqtt_inject(self.topic, STATUS)
        self.e.run(seconds)
        if asked and len(self.published) > n:
            self.waited = self.published[n] - t
            return True
        if asked:
            self.quiet(4)
        return False


# ------------------------------------------------------------------- faults
# Each starts a fault and returns (its length in seconds, how to end it).
def _nothing() -> None:
    pass


def _cut(d: Device, drop):
    """Lose the packets for which ``drop(protocol, (port, port))`` says so."""
    lan = d.m.lan
    out, into = lan._ethernet, lan._ip

    def ports(protocol, body):
        return (int.from_bytes(body[:2], "big"), int.from_bytes(body[2:4], "big")) if protocol in (6, 17) else (0, 0)

    def ethernet(dst, src, ethertype, p):
        if ethertype != 0x0800 or not drop(p[9], ports(p[9], p[(p[0] & 15) * 4:])):
            out(dst, src, ethertype, p)

    def ip(src, dst, protocol, body):
        return True if drop(protocol, ports(protocol, body)) else into(src, dst, protocol, body)

    lan.ap.on_ethernet, lan._ip = ethernet, ip

    def heal():
        lan.ap.on_ethernet, lan._ip = out, into
    return heal


def _disconnect(d: Device) -> None:
    for s in list(d.m.mqtt.values()):
        if s.connected:
            d.m._mqtt_drop(s, 1)


def broker_drops(d):
    """the broker closes the connection"""
    _disconnect(d)
    return 0, _nothing


def broker_refuses(d):
    """the broker refuses connections for 40 s"""
    net, accept = d.m.net, d.m.net.mqtt_open
    net.mqtt_open = lambda s, cb: net._later(50, lambda: cb(5))
    _disconnect(d)
    return 40, lambda: setattr(net, "mqtt_open", accept)


def broker_silent(d):
    """packets to and from the broker get lost for 100 s"""
    port = {s.port for s in d.m.mqtt.values()}
    return 100, _cut(d, lambda proto, ports: proto == 6 and bool(port & set(ports)))


def dns_silent(d):
    """the broker drops, and no name is answered for 40 s"""
    lan, answer = d.m.lan, d.m.lan._dns
    lan._dns = lambda q: b""
    _disconnect(d)
    return 40, lambda: setattr(lan, "_dns", answer)


def dns_unknown(d):
    """the broker drops, and no name exists for 40 s"""
    lan = d.m.lan
    lan.resolvable = lambda name: False
    _disconnect(d)
    return 40, lambda: setattr(lan, "resolvable", lambda name: True)


def http_silent(d):
    """packets to and from web servers get lost for 60 s"""
    return 60, _cut(d, lambda proto, ports: proto == 6 and bool({80, 443} & set(ports)))


def no_internet(d):
    """nothing but DHCP gets through for 60 s"""
    return 60, _cut(d, lambda proto, ports: not (proto == 17 and 67 in ports))


def packet_loss(d):
    """15 % of the packets get lost for 60 s"""
    rnd = random.Random(1)
    return 60, _cut(d, lambda proto, ports: rnd.random() < 0.15)


def wifi_10s(d):
    """the access point is gone for 10 s"""
    d.m.wifi_disconnect()
    return 10, d.m._wifi_connected


def wifi_70s(d):
    """the access point is gone for 70 s"""
    d.m.wifi_disconnect()
    return 70, d.m._wifi_connected


def module_restarts(d):
    """the module alone loses power for a moment"""
    d.m.power_off()
    d.m.power_on()
    return 0, _nothing


def mcu_restarts(d):
    """the MCU alone restarts"""
    d.e.machine.reset()
    return 0, _nothing


def many_messages(d):
    """30 messages at once"""
    gap, d.m.cfg.mqtt_recv_gap_ms = d.m.cfg.mqtt_recv_gap_ms, 0
    for _ in range(30):
        d.e.mqtt_inject(d.topic, STATUS)
    d.m.cfg.mqtt_recv_gap_ms = gap
    return 1, _nothing


def long_message(d):
    """a message of 900 bytes"""
    d.e.mqtt_inject(d.topic, STATUS + b"," + b"x" * 900)
    return 3, _nothing


FAULTS = {f.__name__: f for f in (broker_drops, broker_refuses, broker_silent, dns_silent, dns_unknown, http_silent,
                                  no_internet, packet_loss, wifi_10s, wifi_70s, module_restarts, mcu_restarts,
                                  many_messages, long_message)}


# ------------------------------------------------------------------- checks
def requests(d: Device, args) -> dict:
    waited = []
    for i in range(args.requests):
        if d.answers(1.4 + 0.11 * (i % 7)):
            waited.append(d.waited)
    typical = f", typically after {statistics.median(waited):.1f} s" if waited else ""
    return {"value": f"{len(waited)}/{args.requests}{typical}", "answered": len(waited), "waited": waited}


def ble(d: Device, args) -> dict:
    for _ in range(4):
        n = len(d.notified)
        d.e.ble_write(BLE_STATUS)
        d.e.run(4, until=lambda: len(d.notified) > n)
        if len(d.notified) > n:
            return {"value": "yes", "answered": 1}
    return {"value": "**no**", "answered": 0}


def fault(d: Device, args, name: str) -> dict:
    resets, before = d.e.machine.reset_count, len(d.published)
    seconds, heal = FAULTS[name](d)
    if seconds:
        d.e.run(seconds)
    heal()
    note = ""
    if name == "many_messages":
        d.quiet(3, at_most=args.patience)       # answers to those 30 are none to the requests below
        note = f"{len(d.published) - before} answers, then "
    t = d.e.time
    while d.e.time < t + args.patience:
        asked = d.e.time
        if d.answers(3):
            back = asked + d.waited - t
            more = sum(d.answers(3) for _ in range(6))
            resets = d.e.machine.reset_count - resets - (name == "mcu_restarts")
            return {"value": f"{note}{back:.0f} s" + (f", then {more}/6" if more < 4 else "") +
                    (f", {resets} MCU resets" if resets else ""), "back": round(back, 1), "after": more, "resets": resets}
    return {"value": "**never**", "back": None}


def failed_commands(d: Device) -> dict:
    """AT command -> how often it was answered with an error."""
    out, last = collections.Counter(), ""
    for _, way, data in d.m.transcript:
        text = bytes(data).decode("latin1")
        if way == ">":
            m = re.match(r"AT(\+\w+[=?]?)", text)
            last = m.group(1) if m else last
        elif re.search(r"(^|\n)ERROR\r\n", text):
            out[last] += 1
    return dict(out)


def run(firmware: str, module: str, args, checks, out: str) -> None:
    """One MCU firmware with one module firmware; writes the results as JSON."""
    wall = time.monotonic()
    d = Device(firmware, module, args)
    d.e.run(args.patience, until=lambda: d.topic)
    result = {"online": d.topic and round(d.e.time, 1)}
    if d.topic:
        d.e.run(12)
        result["errors"] = failed_commands(d)
        for name, check in checks:
            r, w = os.pipe()
            pid = os.fork()
            if not pid:
                try:
                    # the last command stays: its answer may still be to come
                    d.m.transcript[:] = [x for x in d.m.transcript if x[1] == ">"][-1:]
                    answer = check(d, args)
                    os.write(w, json.dumps({**answer, "errors": failed_commands(d)}).encode())
                except BaseException as e:  # noqa: BLE001 - reported in the table
                    os.write(w, json.dumps({"value": f"failed: {e!r}"[:200]}).encode())
                os._exit(0)
            os.close(w)
            with os.fdopen(r, "rb") as f:
                data = f.read()
            os.waitpid(pid, 0)
            result[name] = json.loads(data) if data else {"value": "crashed"}
            for command, times in result[name].pop("errors", {}).items():
                result["errors"][command] = result["errors"].get(command, 0) + times
            print(f"{os.path.basename(firmware)} + {os.path.basename(module)}: {name} {result[name]['value']} "
                  f"({time.monotonic() - wall:.0f} s)", file=sys.stderr, flush=True)
    with open(out, "w") as f:
        json.dump(result, f)


def render(firmware: str, modules, results, names) -> str:
    rows = [["", *(os.path.basename(m) for m in modules)],
            ["online after", *(f"{r['online']:.0f} s" if r.get("online") else "**never**" for r in results)]]
    for n in names:
        what = (FAULTS[n].__doc__ if n in FAULTS else {"requests": "MQTT requests answered", "ble": "answers over BLE"}[n])
        rows.append([what, *(r.get(n, {}).get("value", "-") for r in results)])
    table = ["| " + " | ".join(r) + " |" for r in rows]
    table.insert(1, "|---" * (len(modules) + 1) + "|")
    text = [f"### {os.path.basename(firmware)}", "", *table]
    commands = sorted({c for r in results for c in r.get("errors", {})})
    odd = [c for c in commands if not all(c in r.get("errors", {}) for r in results)]
    if odd:
        text += ["", "Answered with ERROR by one only: " + "; ".join(
            f"`AT{c}` ({', '.join(os.path.basename(m) for m, r in zip(modules, results) if c in r.get('errors', {}))})"
            for c in odd)]
    return "\n".join(text)


def main() -> None:
    from marsemu.fc41d.options import add_network_options
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("firmware", nargs="+", help="MCU firmware images")
    ap.add_argument("--module", action="append", required=True, metavar="IMAGE.rbl",
                    help="module firmware (repeatable; the reference first)")
    add_network_options(ap, ports=False)
    ap.add_argument("--check", action="append", choices=["requests", "ble", *FAULTS], help="only this (repeatable)")
    ap.add_argument("--requests", type=int, default=45, help="how many status requests (default %(default)s)")
    ap.add_argument("--patience", type=float, default=150, metavar="SECONDS",
                    help="how long to wait for the device to come online or back (default %(default)s)")
    ap.add_argument("--jobs", type=int, default=2, help="pairs of firmware to run at the same time (default %(default)s)")
    ap.add_argument("--json", metavar="FILE", help="also write the results there")
    args = ap.parse_args()
    names = args.check or ["requests", "ble", *FAULTS]
    checks = [(n, {"requests": requests, "ble": ble}.get(n) or (lambda d, a, n=n: fault(d, a, n))) for n in names]
    with tempfile.TemporaryDirectory(prefix="compare-") as tmp:
        jobs = [(f, m, os.path.join(tmp, f"{i}-{j}.json"))
                for i, f in enumerate(args.firmware) for j, m in enumerate(args.module)]
        running = 0
        for f, m, out in jobs:
            if running >= args.jobs:
                os.wait()
                running -= 1
            if not os.fork():
                code = 1
                try:
                    run(f, m, args, checks, out)
                    code = 0
                except BaseException as e:  # noqa: BLE001 - reported, and the table has a gap
                    print(f"{f} + {m}: {e!r}", file=sys.stderr, flush=True)
                os._exit(code)
            running += 1
        while running:
            os.wait()
            running -= 1

        def load(path):
            try:
                with open(path) as f:
                    return json.load(f)
            except OSError:
                return {}
        results = [load(out) for _, _, out in jobs]
    n = len(args.module)
    for i, f in enumerate(args.firmware):
        print(render(f, args.module, results[i * n:(i + 1) * n], names) + "\n", flush=True)
    if args.json:
        with open(args.json, "w") as f:
            json.dump([{"firmware": a, "module": b, **r} for (a, b, _), r in zip(jobs, results)], f, indent=1)


if __name__ == "__main__":
    main()
