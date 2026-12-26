"""Command line options for the Wi-Fi module, shared by the commands that run a device."""
from __future__ import annotations

from typing import Tuple

from .module import Fc41dConfig


def add_network_options(parser, ports: bool = True) -> None:
    parser.add_argument("--ssid", help=f"name of the emulated Wi-Fi network (default {Fc41dConfig.ssid})")
    parser.add_argument("--wifi-password", metavar="PASSWORD",
                        help="its WPA2 password, for module firmware with a network built in, such as ESPHome's "
                             f"(default {Fc41dConfig.password})")
    if ports:
        parser.add_argument("--module-port", action="append", default=[], type=module_port,
                            metavar="[[HOST:]PORT:]MODULE_PORT",
                            help="with --fc41d-firmware: make a TCP port of the module reachable on this computer "
                                 "(6053: ESPHome's API, 8892: its updates; repeatable)")


def network_config(args) -> dict:
    """The :class:`Fc41dConfig` fields for these options."""
    return {"ssid": Fc41dConfig.ssid if args.ssid is None else args.ssid,
            "password": Fc41dConfig.password if args.wifi_password is None else args.wifi_password,
            "network_given": args.ssid is not None or args.wifi_password is not None}


def module_port(spec: str) -> Tuple[str, int, int]:
    """``[[HOST:]PORT:]MODULE_PORT`` as (host, port, module port)."""
    rest, _, port = spec.rpartition(":")
    host, _, local = rest.rpartition(":")
    numbers = int(local or port), int(port)
    if not all(0 < n < 65536 for n in numbers):
        raise ValueError(spec)
    return host.strip("[]") or "127.0.0.1", *numbers


def forward_ports(emu, ports) -> None:
    """Open the ``--module-port`` ports of a device's control board."""
    if ports and not hasattr(emu.fc41d, "forward"):
        raise SystemExit("marsemu: --module-port needs --fc41d-firmware: the module model has no ports of its own")
    for host, local, port in ports:
        print(f"module port {port} on {host}:{emu.fc41d.forward(port, local, host)}", flush=True)
