"""A new device gets its Wi-Fi network from its owner, with the app.

marsemu stores the network in a new module (:attr:`Fc41dConfig.wifi_provisioned`),
which is enough for a device whose MCU leaves that alone. Others, such as the CT
meters, keep the network themselves and give the module a preset one until the
app has sent another. This does what the owner does then: it connects over
Bluetooth, sends name and password, and leaves.
"""
from __future__ import annotations

import logging

from .update import app_frame

log = logging.getLogger("marsemu.wifi")

#: the app's command that sets the network
SET_WIFI = 0x05


class WifiSetup:
    POLL_MS = 250.0
    #: from the preset network to the owner with the phone, and from the connection to the command
    START_S = 5.0
    LINKED_S = 2.0
    #: how long the device may take to give the module the network
    REPLY_S = 15.0

    def __init__(self, module, pending: bool):
        self.module = module
        #: the device is new: nobody has set its network yet
        self.pending = pending and module.cfg.wifi_provisioned
        self._running = self._linked = False
        module.on("wifi_config", self._config)
        module.on("ble_state", self._ble_state)

    def _want(self):
        return self.module.cfg.ssid, self.module.cfg.password

    def _config(self, ssid: str, password: str) -> None:
        if (ssid, password) == self._want():
            self.pending = False
        elif self.pending and not self._running:
            self._running = True
            clock = self.module.m.clock
            log.info("the device has a preset Wi-Fi network: sending it %r over Bluetooth, as the app does", self._want()[0])
            steps = self._steps()
            next(steps)

            def poll():
                if next(steps, None) is not None:
                    clock.after_ms(self.POLL_MS, poll, "wifi-setup")
            clock.after_ms(self.START_S * 1000.0, poll, "wifi-setup")

    def _ble_state(self, state: str) -> None:
        if state == "connected" and not self._linked:
            self.pending = False                # somebody else sees to the device
        elif state == "disconnected":
            self._linked = False

    def _wait(self, seconds: float):
        clock = self.module.m.clock
        end = clock.seconds + seconds
        while self.pending and self._linked and clock.seconds < end:
            yield True

    def _steps(self):
        mod = self.module
        yield True
        while self.pending and not self._linked:        # (again if the connection was lost before the command)
            while self.pending and not mod.ble_adv:
                yield True
            if not self.pending:
                return
            self._linked = True
            mod.ble_connect()
            yield from self._wait(self.LINKED_S)
            if self.pending and not self._linked:
                yield True
        if not self._linked:
            return
        if self.pending:
            mod.ble_write(app_frame(SET_WIFI, "<.,.>".join(self._want()).encode("utf-8", "surrogateescape")))
            yield from self._wait(self.REPLY_S)
        if self.pending:
            log.warning("the device did not take the Wi-Fi network %r over Bluetooth", self._want()[0])
            self.pending = False
        if self._linked:
            mod.ble_disconnect()
