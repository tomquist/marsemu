"""Update the firmware of an emulated B2500 the way a phone does: over the Bluetooth of
its (emulated) module, into the running firmware or bootloader.

The image goes in as published; the device's own code receives, stores, checks and starts
it.  Nothing here writes to the emulated flash.

Two generations of bootloader exist, and an image fits one of them (:class:`UpdateImage`):

* *old* (HMB V131+, HMA V119-V220, V221.2-V221.7 and V241-V255, HMJ V100): the application is linked at
  0x08002800.  The running application stores the update in the upper half of the flash,
  and the bootloader copies it after a reset.
* *new* (HMA V222.1 and V224+, HMJ V104+): linked at 0x08007800.  The application restarts into the
  bootloader, which receives the update itself, in place of the old application.

HMA V221.1 (HMJ V101 is the same file) leads from one to the other: an update for the old
generation that replaces the bootloader.  The device then waits for an image of the new one.
HMA V223.1 is built like it, but its bootloader is not where its program takes it from.

Whether an image fits is for the device to decide, as in reality.  It accepts some that it
can't start afterwards, and so does the emulated one: V223.1, an old image on a new bootloader,
or the firmware of something else: it looks at the size and the checksum only.

The protocol was read from the firmwares and tried with them in the emulator; no app was
recorded.  What is known is therefore what the firmware accepts, not what an app sends.
Frames are ``73 <length> <command> <payload> <xor>``, answers ``73 <length, 2 bytes>
<command> 00 <payload> <xor>``:

====  =================================  ==============================================
cmd   payload                            answer
====  =================================  ==============================================
3A    00, 02 (over Bluetooth)            01 00
50    size, checksum (both u32)          "OK"
51    offset (u32), 128 bytes            the offset, once the block is in the flash
52    --                                 01: accepted, 00: size or checksum do not match
====  =================================  ==============================================

The checksum is the complement of the sum of all bytes.  Every image carries both numbers
in front of its application, and those are what is sent, also if the content does not match them.
"""
from __future__ import annotations

import logging
import os
import re
import struct
from typing import Callable, Dict, Generator, List, Optional, Tuple, Union

log = logging.getLogger("emu.update")

BLOCK = 128
#: generation -> (offset of the image's size and checksum, offset of the application)
LAYOUTS = {"old": (0x2000, 0x2800), "new": (0x7000, 0x7800)}
#: a phone's next write leaves with the next connection event (assumed; 15 to 30 ms are usual)
ROUND_TRIP_MS = 20.0


class UpdateError(Exception):
    """The update did not go through; the text says why."""


def checksum(data: bytes) -> int:
    return ~sum(data) & 0xFFFFFFFF


class UpdateImage:
    """What of a published B2500 image (a file or its bytes) an update sends."""

    def __init__(self, image: Union[str, os.PathLike, bytes]):
        self.name = "image"
        if not isinstance(image, (bytes, bytearray)):
            self.name = os.path.basename(os.fspath(image))
            with open(image, "rb") as f:
                image = f.read()
        image = bytes(image)
        records = {gen: struct.unpack_from("<2I", image, record)
                   for gen, (record, start) in LAYOUTS.items() if len(image) >= start + 8}
        good = [gen for gen, (size, check) in records.items()
                if 0 < size <= len(image) - LAYOUTS[gen][1] and checksum(image[LAYOUTS[gen][1]:][:size]) == check]
        #: does the content match the size and the checksum that the image carries?
        self.intact = bool(good)
        # a damaged one: by where an application starts
        gens = good or [gen for gen in records if self._has_application(image, LAYOUTS[gen][1])]
        #: replaces the bootloader: it has the records of both generations, each for one part of it
        self.migration = len(good) == 2
        #: the bootloader it is for; None for a file that is no B2500 image, which is sent as it is
        self.generation: Optional[str] = gens[0] if gens else None
        if not gens:
            if not image:
                raise UpdateError(f"{self.name}: the file is empty")
            self.payload, self.size, self.checksum = image, len(image), checksum(image)
            return
        size, check = records[self.generation]
        start = LAYOUTS[self.generation][1]
        self.payload = image[start:] if self.migration else image[start:start + size]
        #: what the device is told to expect
        self.size, self.checksum = (len(self.payload), checksum(self.payload)) if self.migration else (size, check)

    @staticmethod
    def _has_application(image: bytes, start: int) -> bool:
        """Is there a vector table: a stack in the RAM and a start address behind the table?"""
        sp, reset = struct.unpack_from("<2I", image, start)
        return sp >> 20 == 0x200 and 0x08000000 + start < reset < 0x08080000


def frame(cmd: int, payload: bytes = b"") -> bytes:
    n = 4 + len(payload)
    # the length does not hold a whole block's: its lower 7 bits are sent, and accepted
    return _closed(bytes([0x73, n if n < 0x80 else n & 0x7F, cmd]) + payload)


def app_frame(cmd: int, payload: bytes = b"\x01") -> bytes:
    return _closed(bytes([0x73, 5 + len(payload), 0x23, cmd]) + payload)


def _closed(data: bytes) -> bytes:
    x = 0
    for b in data:
        x ^= b
    return data + bytes([x])


def parse_reply(data: bytes) -> Optional[Tuple[bool, int, bytes]]:
    """(from an application command?, command, payload) of a notification, or None."""
    if len(data) < 5 or data[0] != 0x73 or _closed(data[:-1]) != data:
        return None
    if data[2] == 0x23:
        return True, data[3], data[4:-1]
    if data[1] << 8 | data[2] == len(data) and len(data) > 5 and not data[4]:
        return False, data[3], data[5:-1]
    return None


class FirmwareUpdate:
    """Sends ``image`` to ``device`` (a :class:`~marsemu.plant.b2500.B2500`, or the
    :class:`~marsemu.emulator.Emulator` of one) while something else runs the device::

        update = FirmwareUpdate(b, "B2500V23_All_V221.1.bin", say=print)
        update.start()
        b.run(120, until=lambda: update.done)

    or use :func:`install_update`, which does all of that.  ``on_done(ok)`` is called at the
    end.  From another thread than the device's, start it with ``emu.fc41d.post(update.start)``."""

    #: how long the device may take, in emulated seconds, to answer / to be back after a restart
    REPLY_S = 5.0
    RESTART_S = 90.0
    #: from hearing the device to being connected (0.3 s with the module's own firmware on the emulated chip)
    CONNECT_S = 0.5

    def __init__(self, device, image, say: Optional[Callable[[str], None]] = None,
                 on_done: Optional[Callable[[bool], None]] = None):
        self.emu = emu = getattr(device, "control", device)
        if not emu.profile.name.startswith("b2500"):
            raise UpdateError(f"only for the B2500, not {emu.profile.name}")
        if emu.external is not None:
            raise UpdateError("only over the emulated Wi-Fi module, not a real one")
        self.image = image if isinstance(image, UpdateImage) else UpdateImage(image)
        self._say = say
        self.on_done = on_done
        self.done = False
        self.ok = False
        #: why it failed, or None
        self.error: Optional[str] = None
        #: bytes the device has confirmed
        self.sent = 0
        #: what the device said about itself before and after (type, id, mac, version, ...)
        self.before: Dict[str, str] = {}
        self.after: Dict[str, str] = {}
        self._replies: List[Tuple[bool, int, bytes]] = []
        self._adverts = 0
        self._linked = False
        self._steps: Optional[Generator] = None
        self._ready: Callable[[], bool] = lambda: False
        self._waits = 0

    # ------------------------------------------------------------ outside
    def start(self) -> None:
        if self._steps is not None:
            raise RuntimeError("an update runs once")
        self._handlers = (("ble_notify", self._notified), ("ble_adv", self._advertising),
                          ("ble_state", lambda _what: self._soon()))
        for event, fn in self._handlers:
            self.emu.on(event, fn)
        self.emu.machine.reset_hooks.append(self._soon)
        self._steps = self._update()
        self._advance(None)

    @property
    def started(self) -> bool:
        return self._steps is not None

    def cancel(self, why: str = "cancelled") -> None:
        """Send nothing more; the device keeps what it has."""
        if self._steps is not None and not self.done:
            self._finish(why)

    @property
    def running(self) -> str:
        """What the MCU runs: "old" or "new" (an application of that generation) or "bootloader"."""
        vtor = self.emu.machine.nvic.vtor & 0x000FFFFF
        return next((gen for gen, (_, start) in LAYOUTS.items() if vtor == start), "bootloader")

    # ------------------------------------------------------------- driver
    def _notified(self, _uuid, data) -> None:
        reply = parse_reply(bytes(data))
        if reply:
            self._replies.append(reply)
            self._soon()

    def _advertising(self, on) -> None:
        self._adverts += bool(on)
        self._soon()

    def _soon(self) -> None:
        if not self.done:
            self.emu.machine.clock.after_ms(ROUND_TRIP_MS, self._poll, "update")

    def _poll(self) -> None:
        if not self.done and self._ready():
            self._advance(True)

    def _advance(self, met: Optional[bool]) -> None:
        self._waits += 1
        self._ready = lambda: False
        try:
            self._ready, seconds = self._steps.send(met)
        except (StopIteration, UpdateError) as end:
            self._finish(str(end) if isinstance(end, UpdateError) else None)
            return
        wait = self._waits
        self.emu.machine.clock.after_ms(seconds * 1000.0, lambda: self._expired(wait), "update-timeout")
        self._soon()                    # it may be so already

    def _expired(self, wait: int) -> None:
        if not self.done and wait == self._waits:
            self._advance(self._ready())

    def _finish(self, error: Optional[str]) -> None:
        self.done, self.ok, self.error = True, error is None, error
        for event, fn in self._handlers:
            self.emu.fc41d.listeners[event].remove(fn)
        self.emu.machine.reset_hooks.remove(self._soon)
        if self._linked and self.emu.fc41d.ble_connected:
            self.emu.fc41d.ble_disconnect()
        if error:
            self._tell(f"failed: {error}")
        if self.on_done:
            self.on_done(self.ok)

    def _tell(self, text: str) -> None:
        log.info("%s", text)
        if self._say:
            self._say(text)

    # -------------------------------------------------------------- steps
    # Each yields (condition, seconds) and is told whether the condition was met in time.
    def _ask(self, data: bytes, seconds: Optional[float] = None, resets: bool = False):
        """The answer's payload; None if there is none in time (or the device restarted instead)."""
        app = data[2] == 0x23
        key = (app, data[3] if app else data[2])
        m = self.emu.machine
        count = m.reset_count
        self._replies.clear()

        def answers():
            return [p for is_app, cmd, p in self._replies if (is_app, cmd) == key]
        self.emu.ble_write(data)
        yield lambda: bool(answers()) or m.reset_count != count, seconds or self.REPLY_S
        if m.reset_count != count and not resets:
            raise UpdateError(f"the device restarted instead of answering command {key[1]:02X}")
        return answers()[0] if answers() else None

    def _link(self, adverts: Optional[int] = None):
        """Connect once the device advertises (anew, after ``adverts`` times)."""
        mod = self.emu.fc41d

        def there():
            return mod.ble_connected or mod.ble_adv if adverts is None else self._adverts > adverts and mod.ble_adv
        if not (yield there, self.RESTART_S):
            raise UpdateError(f"the device did not advertise within {self.RESTART_S:.0f} s")
        if not mod.ble_connected:
            # a phone has to hear the device first.  Connected at once, the module's report falls into its reply
            # to AT+QBLEADVSTART: HMJ-2 116 misses that, repeats the command, gets an ERROR and resets the module
            yield lambda: False, self.CONNECT_S
            mod.ble_connect()
            self._linked = True

    def _identify(self):
        """Its own description, or {} if it gives none (HMB)."""
        for _ in range(3):
            got = yield from self._ask(app_frame(0x04), 2.0)
            text = (got or b"").decode("latin1")
            if "=" in text:
                return dict(re.findall(r"(\w+)=([^,]*)", text))
        return {}

    def _update(self):
        img, m = self.image, self.emu.machine
        yield from self._link()
        self.before = yield from self._identify()
        where = self.running
        self._tell(f"{self._describe(self.before)}; sending {img.name} ({len(img.payload)} bytes)")
        if img.generation is None:
            self._tell("note: this is no B2500 image; the whole file is sent, with its own size and checksum")
        elif not img.intact:
            self._tell("note: the image does not match the size and checksum it carries")
        if img.generation and where != img.generation and (where, img.generation) != ("bootloader", "new"):
            self._tell(f"note: the image is for the {img.generation} bootloader"
                       + ("; HMA V221.1 (HMJ V101) leads there" if where == "old" else ""))
        if where == "new":
            adverts, count = self._adverts, m.reset_count
            got = yield from self._ask(app_frame(0x2B), resets=True)
            if m.reset_count == count:
                raise UpdateError("the application did not restart into its bootloader"
                                  + (f" (it answered {got.hex()})" if got else ""))
            self._tell("restarted into the bootloader")
            yield from self._link(adverts)
        yield from self._transfer()
        adverts, count = self._adverts, m.reset_count
        self._expect(0x52, (yield from self._ask(frame(0x52), resets=True)), b"\x01")
        self._tell("the device accepted it")
        if not (yield lambda: m.reset_count != count, self.RESTART_S):
            raise UpdateError("the device accepted the update but did not restart")
        self._tell("restarting")
        yield from self._link(adverts)
        self.after = yield from self._identify()
        want = "bootloader" if img.migration else img.generation or ("old" if where == "old" else "new")
        if self.running != want:
            raise UpdateError(f"after the restart the device runs its {self.running}, not the "
                              + ("bootloader" if img.migration else "application"))
        self._tell(f"done: {self._describe(self.after)}"
                   + ("; its new bootloader waits for an update of the new generation" if img.migration
                      else "; the bootloader is the one it had"))

    def _transfer(self):
        img = self.image
        self._expect(0x3A, (yield from self._ask(frame(0x3A, b"\x00\x02"))), b"\x01")
        self._expect(0x50, (yield from self._ask(frame(0x50, struct.pack("<2I", img.size, img.checksum)))), b"OK")
        for at in range(0, len(img.payload), BLOCK):
            offset = struct.pack("<I", at)
            block = img.payload[at:at + BLOCK]
            got = yield from self._ask(frame(0x51, offset + block))
            if got is None and at and len(block) < BLOCK:
                # a last block of a few bytes only gets no answer from some; the device still has it
                self._tell("the last block was not confirmed; asking the device to install it all the same")
                break
            self._expect(0x51, got, offset, f" at 0x{at:x}")
            before, self.sent = self.sent, at + len(block)
            if self.sent * 10 // len(img.payload) != before * 10 // len(img.payload):
                self._tell(f"{self.sent * 100 // len(img.payload)} %")

    @staticmethod
    def _expect(cmd: int, got: Optional[bytes], want: bytes, where: str = "") -> None:
        if got is None:
            raise UpdateError(f"no answer to command {cmd:02X}{where}")
        if not got.startswith(want):
            raise UpdateError(f"the device refused command {cmd:02X}{where} (it answered {got.hex()})")

    def _describe(self, info: Dict[str, str]) -> str:
        what = "bootloader" if self.running == "bootloader" else "application"
        return f"{info.get('type', 'B2500')}, {what} " + info.get("version", "of unknown version")


def install_update(device, image, say: Optional[Callable[[str], None]] = None, timeout: float = 600.0) -> FirmwareUpdate:
    """Run ``device`` until ``image`` is installed and started (see :class:`FirmwareUpdate`).
    Raises :class:`UpdateError` if that fails or takes over ``timeout`` emulated seconds."""
    update = FirmwareUpdate(device, image, say)
    update.start()
    if not update.done:
        try:
            device.run(timeout, until=lambda: update.done)
        except BaseException as exc:        # also a Ctrl-C: nothing goes on behind the caller's back
            update.cancel(f"the run ended: {exc!r}")
            raise
    if not update.done:
        m = update.emu.machine
        update.cancel(f"the device halted ({m.fault})" if getattr(m, "fault", None) else f"not finished after {timeout:.0f} s")
    if not update.ok:
        raise UpdateError(update.error)
    return update


__all__ = ["FirmwareUpdate", "UpdateError", "UpdateImage", "install_update"]
