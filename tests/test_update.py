"""Firmware updates over Bluetooth, a program that replaces itself, and what a state_dir keeps of it."""
import glob
import json
import os
import struct
from types import SimpleNamespace

import pytest

from marsemu import B2500
from marsemu.core.clock import Clock
from marsemu.emulator import Emulator
from marsemu.update import (FirmwareUpdate, UpdateError, UpdateImage, app_frame, checksum, frame, install_update,
                            parse_reply)
from test_core import BASE, boot, make, thumb

FW = os.environ.get("MARSEMU_FIRMWARE", "firmware")


# ----------------------------------------------------------------- images
def published(generation="old", size=0x1000, extra=b""):
    """An image as they are published: size and checksum in front of the application."""
    record, start = {"old": (0x2000, 0x2800), "new": (0x7000, 0x7800)}[generation]
    app = bytes(i * 7 & 0xFF for i in range(size))
    img = bytearray(b"\xff" * start) + app + extra
    struct.pack_into("<2I", img, record, len(app), checksum(app))
    return bytes(img), app


def migration():
    """Like HMA V221.1: a small old-generation application, more behind it, and a record for that too."""
    img = bytearray(published("old", 0x2800)[0]) + bytes(range(256)) * 0x120
    img[0x7000:0x7008] = struct.pack("<2I", 0x2000, checksum(img[0x7800:0x9800]))
    app = img[0x2800:0x5000]
    struct.pack_into("<2I", img, 0x2000, len(app), checksum(app))
    return bytes(img)


def test_an_update_sends_the_application_that_the_image_describes():
    for gen in ("old", "new"):
        img, app = published(gen, extra=b"\xff" * 0x800)
        u = UpdateImage(img)
        assert (u.generation, u.payload, u.migration) == (gen, app, False)


def test_an_image_that_replaces_the_bootloader_is_sent_whole():
    img = migration()
    u = UpdateImage(img)
    assert u.migration and u.generation == "old" and u.payload == img[0x2800:]


@pytest.mark.parametrize("gen", ["old", "new"])
def test_a_damaged_image_is_sent_with_the_numbers_it_carries(gen):
    img, app = published(gen)
    img, start = bytearray(img), len(img) - len(app)
    struct.pack_into("<2I", img, start, 0x20008000, 0x08000000 + start + 0x201)
    u = UpdateImage(img)
    assert not u.intact and u.generation == gen and u.payload == img[start:]
    assert (u.size, u.checksum) == (len(app), checksum(app))
    cut = UpdateImage(img[:-0x100])
    assert cut.size == len(app) and len(cut.payload) == len(app) - 0x100


def test_a_foreign_file_is_sent_as_it_is():
    foreign = bytes(range(256)) * 0x90
    d, said = FakeDevice(accept=False), []
    with pytest.raises(UpdateError, match="refused command 52"):
        install_update(d, foreign, said.append)
    assert d.stored == foreign and any("no B2500 image" in line for line in said)
    with pytest.raises(UpdateError, match="empty"):
        UpdateImage(b"")


def test_frames():
    assert frame(0x52).hex() == "73045225"
    assert app_frame(0x2B).hex() == "7306232b017c"
    assert len(frame(0x51, bytes(132))) == 136 and frame(0x51, bytes(132))[1] == 8
    assert parse_reply(bytes.fromhex("7300083a00010040")) == (False, 0x3A, b"\x01\x00")
    assert parse_reply(bytes.fromhex("7306232b017c")) == (True, 0x2B, b"\x01")
    assert parse_reply(bytes.fromhex("7300083a00010041")) is None          # wrong xor
    assert parse_reply(b"") is None


# ----------------------------------------------------------------- the sender
class FakeDevice:
    """Answers like a B2500, as far as the sender can tell."""

    def __init__(self, vtor=0x08002800, uboot=True, accept=True, mute_at=None, restarts=True, comes_up_as=None):
        clock = Clock()
        self.machine = SimpleNamespace(clock=clock, reset_hooks=[], reset_count=1, nvic=SimpleNamespace(vtor=vtor))
        self.profile, self.external = SimpleNamespace(name="b2500-v2"), None
        self.fc41d = self
        self.listeners = {}
        self.ble_adv, self.ble_connected = True, False
        self.accept, self.mute_at, self.restarts, self.comes_up_as = accept, mute_at, restarts, comes_up_as
        self.uboot, self.frames, self.stored = uboot, [], b""

    def on(self, event, fn):
        self.listeners.setdefault(event, []).append(fn)

    def emit(self, event, *args):
        for fn in list(self.listeners.get(event, [])):
            fn(*args)

    def ble_connect(self):
        self.ble_connected = True

    def ble_disconnect(self):
        self.ble_connected = False

    def restart(self):
        self.machine.reset_count += 1
        self.ble_adv = self.ble_connected = False
        for h in list(self.machine.reset_hooks):
            h()

        def up():
            self.machine.nvic.vtor = self.comes_up_as or self.machine.nvic.vtor
            self.ble_adv = True
            self.emit("ble_adv", True)
        self.machine.clock.after_ms(3000, up)

    def ble_write(self, data):
        assert self.ble_connected
        self.frames.append(data)
        cmd, rest = data[2], data[3:-1]
        if cmd == 0x23:
            if data[3] == 0x04:
                self.answer(app_frame(0x04, b"type=HMA-1,version=1.2" + b",uboot_version=107" * self.uboot))
            elif self.restarts:
                self.comes_up_as, then = 0x08000000, self.comes_up_as
                self.restart()
                self.machine.clock.after_ms(3001, lambda: setattr(self, "comes_up_as", then))
            return
        if cmd == 0x51:
            at = len(self.stored)
            self.stored += rest[4:]
            if self.mute_at == at:              # it has the block and does not say so
                return
            rest = rest[:4]
        good = b"\x01" if self.accept else b"\x00"
        payload = {0x3A: b"\x01\x00", 0x50: b"OK", 0x51: rest, 0x52: good}[cmd]
        n = 6 + len(payload)
        body = bytes([0x73, n >> 8, n, cmd, 0]) + payload
        x = 0
        for b in body:
            x ^= b
        self.answer(body + bytes([x]))
        if cmd == 0x52 and self.accept:
            self.machine.clock.after_ms(100, self.restart)

    def answer(self, data):
        self.machine.clock.after_ms(10, lambda: self.emit("ble_notify", "ff02", data))

    def run(self, seconds, until):
        clock = self.machine.clock
        end = clock.seconds + seconds
        while clock.seconds < end and not until():
            when = clock.next_deadline()
            if when is None:
                return
            clock.cycles = max(clock.cycles, when)
            clock.run_due()


def test_an_update_of_the_old_generation():
    img, app = published("old", 0x1010)          # the last block is a short one
    d, said = FakeDevice(), []
    u = install_update(d, img, said.append)
    assert u.ok and u.after["version"] == "1.2" and d.stored == app and u.sent == len(app)
    assert not any(f[2:4] == b"\x23\x2b" for f in d.frames)
    assert said[-1].startswith("done")
    assert not d.ble_connected and not d.machine.reset_hooks and not any(d.listeners.values())


def test_an_update_of_the_new_generation_goes_to_the_bootloader():
    img, app = published("new")
    d = FakeDevice(vtor=0x08007800, comes_up_as=0x08007800)
    assert install_update(d, img).ok and d.stored == app
    assert sum(f[2:4] == b"\x23\x2b" for f in d.frames) == 1 and d.machine.reset_count == 3


@pytest.mark.parametrize("dev, gen, text", [
    (dict(vtor=0x08002800, accept=False), "new", "refused command 52"),
    (dict(vtor=0x08007800, comes_up_as=0x08000000), "old", "after the restart the device runs its bootloader"),
    (dict(vtor=0x08007800, restarts=False), "new", "did not restart into its bootloader"),
    (dict(accept=False), "old", "refused command 52"),
    (dict(mute_at=256), "old", "no answer to command 51 at 0x100"),
    (dict(comes_up_as=0x08000000), "old", "after the restart the device runs its bootloader"),
])
def test_an_update_that_can_not_work_says_why(dev, gen, text):
    d = FakeDevice(**dev)
    with pytest.raises(UpdateError, match=text):
        install_update(d, published(gen)[0])
    assert not d.machine.reset_hooks and not any(d.listeners.values())


def test_the_device_decides_about_another_generation():
    d, said = FakeDevice(accept=False), []
    img, app = published("new")
    with pytest.raises(UpdateError, match="refused command 52"):
        install_update(d, img, said.append)
    assert d.stored == app and any("for the new bootloader" in line for line in said)


def test_a_last_block_without_an_answer_leaves_it_to_the_device():
    img, app = published("old", 0x1001)
    d, said = FakeDevice(mute_at=0x1000), []
    u = install_update(d, img, said.append)
    assert u.ok and d.stored == app and u.sent == 0x1000
    assert any("not confirmed" in line for line in said)


def test_a_restart_in_the_middle_ends_the_update():
    d = FakeDevice()
    u = FirmwareUpdate(d, published("old")[0])
    u.start()
    d.run(60, lambda: len(d.stored) >= 512)
    d.restart()
    d.run(60, lambda: u.done)
    assert u.done and not u.ok and "restarted" in u.error


def test_an_update_that_took_too_long_is_over():
    d, img = FakeDevice(), published("old")[0]
    with pytest.raises(UpdateError, match="not finished after 2 s"):
        install_update(d, img, timeout=2)
    assert not d.machine.reset_hooks and not any(d.listeners.values())
    d.stored = b""
    assert install_update(d, img).ok


def test_an_update_ends_when_the_run_fails():
    d = FakeDevice()
    run = d.run

    def fails(seconds, until):
        run(seconds, lambda: len(d.stored) >= 512)
        raise OSError("the disk is full")
    d.run = fails
    with pytest.raises(OSError):
        install_update(d, published("old")[0])
    assert not d.machine.reset_hooks and not any(d.listeners.values())
    run(5, lambda: False)
    assert len(d.stored) == 512


def test_only_an_emulated_b2500_gets_updates():
    img = published("old")[0]
    d = FakeDevice()
    d.external = object()                       # a real Wi-Fi module on a serial port
    with pytest.raises(UpdateError, match="not a real one"):
        FirmwareUpdate(d, img)
    d = FakeDevice()
    d.profile.name = "venus3"
    with pytest.raises(UpdateError, match="only for the B2500"):
        FirmwareUpdate(d, img)


def test_the_command_tells_of_updates_that_did_not_finish(tmp_path, capsys):
    from marsemu import cli
    dev, new = tmp_path / "dev.bin", tmp_path / "new.bin"
    dev.write_bytes(image(OLD).replace(b"\xff" * 32, b"AT+QBLE\0MST_B2500\0".ljust(32, b"\0"), 1))
    new.write_bytes(published("old")[0])
    args = ["b2500", str(dev), "--http-port", "0", "--no-setup", "-t", "0.01"]
    assert cli.main([*args, "--update", str(new), "--update", str(new)]) == 1
    err = capsys.readouterr().err
    assert "new.bin: not finished" in err and "new.bin: not started" in err
    new.write_bytes(b"")
    assert cli.main([*args, "--update", str(new)]) == 2


# ----------------------------------------------------------------- a program that replaces itself
OLD = thumb(0xB662, 0xE7FD)                     # 1: cpsie i ; b 1b
NEW = thumb(0x3501, 0xE7FD)                     # 1: adds r5,#1 ; b 1b


def test_a_replaced_program_runs_as_it_is_after_a_reset_within_one_run():
    """The instruction where the old program had a cpsie i is not one any more."""
    m, old = make(OLD)
    boot(m, old)
    assert m.install_unmask_exits(bytes(old), BASE)
    _, new = make(NEW)
    new += b"\xff" * 0x1000 + thumb(0xB662, 0xBF00, 0xBF00)     # longer than the old one

    def update():
        m.load_flash(bytes(new))
        m._reset_req = "SYSRESETREQ"
    m.clock.after_ms(1, update)
    m.run(seconds=0.002)
    assert m.reset_count == 2 and m.reg("r5") > 1000
    assert set(m.unmask_table) == {BASE + 0x2000}


@pytest.mark.parametrize("guarded", [False, True])
def test_an_idle_loop_can_be_removed_again(guarded):
    # 1: adds r5,#1 ; b 1b -- slept through, r5 stays small; removed, it counts
    m, img = make(NEW)
    if guarded:
        from marsemu.core.strict import enable
        enable(m, 0)
    boot(m, img)
    m.set_idle_loop(BASE + 0x400)
    m.run(seconds=0.001)
    asleep = m.reg("r5")
    m.remove_idle_loop(BASE + 0x400)
    m.remove_idle_loop(BASE + 0x400)            # twice does no harm
    m._sleeping = False
    m.run(seconds=0.001)
    assert asleep < 10 and m.reg("r5") > 1000


# ----------------------------------------------------------------- the state_dir
def image(program):
    return bytes(make(program)[1])


def emulator(program, path, **kw):
    return Emulator(image(program), profile="b2500-v3", state_dir=str(path), **kw)


def replaced(emu, program):
    """As if the firmware had written another program into its flash and restarted."""
    emu.machine.load_flash(image(program))
    emu.machine._reset_req = "SYSRESETREQ"
    emu.run(seconds=0.001)


def test_the_device_keeps_its_update(tmp_path):
    emu, called = emulator(OLD, tmp_path), []
    emu.program_hooks.append(lambda: called.append(emu.image[0x400:0x404]))
    replaced(emu, NEW)
    assert called == [NEW]
    again = emulator(OLD, tmp_path)
    assert again.machine.flash_bytes()[0x400:0x404] == NEW and again.image[0x400:0x404] == NEW
    assert again.uid == emu.uid


def test_another_image_file_replaces_what_is_in_the_flash(tmp_path):
    emu = emulator(OLD, tmp_path)
    replaced(emu, NEW)
    other = emulator(thumb(0x3601, 0xE7FD), tmp_path)
    assert other.machine.flash_bytes()[0x400:0x404] == thumb(0x3601, 0xE7FD)
    assert other.uid == emu.uid                                 # still the same chip


def test_a_state_dir_of_an_older_version_starts_with_the_image_file(tmp_path):
    emu = emulator(OLD, tmp_path)
    replaced(emu, NEW)
    (tmp_path / "device.json").unlink()
    assert emulator(OLD, tmp_path).machine.flash_bytes()[0x400:0x404] == OLD


def test_settings_are_no_new_program(tmp_path):
    emu, called = emulator(OLD, tmp_path), []
    emu.program_hooks.append(lambda: called.append(1))
    replaced(emu, NEW)
    flash = bytearray(emu.machine.flash_bytes())
    flash[0x3F000:0x3F004] = b"\x01\x02\x03\x04"
    emu.machine.load_flash(bytes(flash))
    emu.machine._reset_req = "SYSRESETREQ"
    emu.run(seconds=0.001)
    assert called == [1]


@pytest.mark.parametrize("damage", [
    lambda d: (d / "flash.bin").write_bytes((d / "flash.bin").read_bytes()[:0x300]),
    lambda d: (d / "device.json").write_text(""),
    lambda d: (d / "device.json").write_text("[]"),
])
def test_a_damaged_state_dir_starts_with_the_image_file(tmp_path, damage):
    emulator(OLD, tmp_path).run(seconds=0.001)
    damage(tmp_path)
    assert emulator(OLD, tmp_path).machine.flash_bytes()[0x400:0x404] == OLD


@pytest.mark.parametrize("nth", [1, 2, 3, 4])
def test_an_interrupted_save_never_mixes_up_the_images(tmp_path, monkeypatch, nth):
    from marsemu import emulator as mod
    emulator(OLD, tmp_path).run(seconds=0.001)
    other, real, calls = emulator(NEW, tmp_path), mod.write_whole, []

    def cut(path, data):
        calls.append(path)
        if len(calls) == nth:
            raise OSError("the disk is full")
        real(path, data)
    monkeypatch.setattr(mod, "write_whole", cut)
    with pytest.raises(OSError):
        other.run(seconds=0.001)
    monkeypatch.undo()
    assert emulator(OLD, tmp_path).machine.flash_bytes()[0x400:0x404] == OLD


@pytest.mark.parametrize("nth", [1, 2])
def test_a_save_of_another_image_that_fails_leaves_the_update_before_it(tmp_path, monkeypatch, nth):
    from marsemu import emulator as mod
    replaced(emulator(OLD, tmp_path), NEW)
    other, real, calls = emulator(thumb(0x3601, 0xE7FD), tmp_path), mod.write_whole, []

    def cut(path, data):
        calls.append(path)
        if len(calls) == nth:
            raise OSError("the disk is full")
        real(path, data)
    monkeypatch.setattr(mod, "write_whole", cut)
    with pytest.raises(OSError):
        other.run(seconds=0.001)
    monkeypatch.undo()
    assert emulator(OLD, tmp_path).machine.flash_bytes()[0x400:0x404] == NEW


def test_a_c2000_device_saves_its_state(tmp_path):
    img = bytes.fromhex("7f00a70b") + bytes(64) + "AT+QVERSION".encode("utf-16-le") + bytes(64)
    emu = Emulator(img, state_dir=str(tmp_path))
    emu.save_state()
    assert (tmp_path / "flash.bin").exists() and (tmp_path / "fc41d.json").exists()
    assert not (tmp_path / "device.json").exists()
    Emulator(img, state_dir=str(tmp_path)).save_state()


def test_the_chip_id_given_last_is_kept(tmp_path):
    uid = bytes(range(12))
    emulator(OLD, tmp_path, uid=uid).run(seconds=0.001)
    assert json.loads((tmp_path / "device.json").read_text())["uid"] == uid.hex()
    assert emulator(OLD, tmp_path).uid == uid
    assert emulator(OLD, tmp_path, uid=bytes(12)).uid == bytes(12)


# ----------------------------------------------------------------- published images
def found(pattern):
    files = sorted(glob.glob(f"{FW}/{pattern}"))
    if not files:
        pytest.skip(f"{pattern} not available")
    return files[0]


class Unfinished(FirmwareUpdate):
    """Asks to install the update when only its first blocks have arrived."""

    def _transfer(self):
        whole = self.image.payload
        yield from self._ask(frame(0x3A, b"\x00\x02"))
        yield from self._ask(frame(0x50, struct.pack("<2I", len(whole), self.image.checksum)))
        for at in range(0, 16 * 128, 128):
            yield from self._ask(frame(0x51, struct.pack("<I", at) + whole[at:at + 128]))


def healthy(b):
    m = b.control.machine
    return m.fault is None and [v for v in m.violations() if not v["note"]] == []


@pytest.mark.firmware
def test_the_migration_image_replaces_the_bootloader_once(tmp_path):
    """HMA V220 takes V221.1, which leaves a new bootloader that waits; also after a power cycle."""
    kw = dict(control_kwargs=dict(state_dir=str(tmp_path), strict=True))
    old, new = found("HMA-1/V220/*.bin"), found("HMA-1/V221/*.bin")
    b = B2500(old, **kw)
    try:
        u = install_update(b, new)
        assert (u.before["version"], u.after["version"], u.running) == ("220.12", "222.1", "bootloader")
        assert healthy(b)
        with open(new, "rb") as f:
            assert b.control.machine.flash_bytes()[:0x7000] == f.read()[0xF000:0x16000]
    finally:
        b.close()
    b, advertising = B2500(old, **kw), []
    try:
        b.control.on("ble_adv", advertising.append)
        b.run(20, until=lambda: bool(advertising))
        assert advertising and b.control.machine.reset_count == 1 and healthy(b)
    finally:
        b.close()


@pytest.mark.firmware
def test_the_new_bootloader_takes_an_application_after_an_unfinished_one(tmp_path):
    """V221.1 -> V224.1, longer than the image the run began with; the device keeps it."""
    kw = dict(control_kwargs=dict(state_dir=str(tmp_path), strict=True))
    first, new = found("HMA-1/V221/*.bin"), found("HMA-1/V224/*V224.1.bin")
    b = B2500(first, **kw)
    try:
        u = Unfinished(b, new)
        u.start()
        b.run(60, until=lambda: u.done)
        assert "refused command 52" in u.error and u.running == "bootloader"
        u = install_update(b, new)
        assert u.after["version"] == "224.1" and u.after["uboot_version"] == "107" and healthy(b)
        fresh = Emulator(new)
        assert b.control.watchdog_waits == fresh.watchdog_waits and b.control.idle_loop == fresh.idle_loop
        uid = b.control.uid
    finally:
        b.close()
    b, subs = B2500(first, **kw), []
    try:
        b.control.on("mqtt_subscribe", subs.append)
        b.run(40, until=lambda: bool(subs))
        assert subs and b.control.machine.reset_count == 1 and b.control.uid == uid
    finally:
        b.close()


@pytest.mark.firmware
def test_an_application_restarts_into_its_bootloader_for_an_update():
    """HMJ-2 V118 -> V116, by bootloader 108."""
    b = B2500(found("HMJ-2/V118/*.bin"))
    try:
        u = install_update(b, found("HMJ-2/V116/*.bin"))
        assert u.before["version"] == "118.3" and u.after["version"] == "116.6"
        b.run(5)
        assert b.plant.layout and b.control.machine.fault is None
    finally:
        b.close()


@pytest.mark.firmware
def test_the_old_bootloader_finishes_an_update_after_a_power_cut(tmp_path):
    """HMB V144 -> V142; the power goes while the bootloader copies the new application."""
    kw = dict(control_kwargs=dict(state_dir=str(tmp_path)))
    old, img = found("HMB-1/V144/*.bin"), UpdateImage(found("HMB-1/V142/*.bin"))
    size, m = len(img.payload), None

    def app():
        return m.flash_bytes()[0x2800:0x2800 + size]
    b = B2500(old, **kw)
    try:
        m = b.control.machine
        b.run(20)           # while it asks for the time, after joining, it misses commands
        u = FirmwareUpdate(b, img)
        u.start()
        b.run(120, until=lambda: u.done or m.reset_count == 2)
        assert not u.done, u.error
        b.run(1.5)
        m.power_cut(1)
        assert app()[:0x800] == img.payload[:0x800] and app() != img.payload
    finally:
        b.close()
    b, subs = B2500(old, **kw), []
    try:
        m = b.control.machine
        b.control.on("mqtt_subscribe", subs.append)
        b.run(40, until=lambda: bool(subs))
        assert subs and app() == img.payload and m.fault is None and m.reset_count == 2
    finally:
        b.close()


@pytest.mark.firmware
@pytest.mark.parametrize("old, new", [("HMA-1/V220/*.bin", "B2500V23_All_V223.1.bin"), ("HMA-1/V224/*V224.1.bin", "HMA-1/V220/*.bin")])
def test_an_image_that_the_device_accepts_can_leave_it_dead(old, new, tmp_path):
    """V223.1 brings no bootloader, and an old application does not start behind a new one."""
    old, said = found(old), []
    kw = dict(control_kwargs=dict(state_dir=str(tmp_path)))
    b = B2500(old, **kw)
    try:
        with pytest.raises(UpdateError, match="the device halted"):
            install_update(b, found(new), said.append)
        assert "the device accepted it" in said
    finally:
        b.close()
    b, advertising = B2500(old, **kw), []                   # nor after a power cycle
    try:
        b.control.on("ble_adv", advertising.append)
        b.run(20, until=lambda: bool(advertising))
        assert b.control.machine.fault and not any(advertising)
    finally:
        b.close()


@pytest.mark.firmware
def test_the_wifi_module_updates_itself_when_a_phone_says_so():
    """HMA V232 passes the address on; the module's own firmware downloads and installs the package."""
    from marsemu.fc41d.net import Network
    archive = os.environ.get("MARSEMU_ARCHIVE", "")
    old, new = (glob.glob(f"{archive}/**/{v}/*.rbl", recursive=True) for v in ("202409090159", "202512040635"))
    if not archive or not old or not new:
        pytest.skip("module packages not available")
    net = Network()                             # offline: this rule answers, nothing leaves the host
    with open(new[0], "rb") as f:
        net.add_http_rule("module.rbl", 200, f.read())
    b = B2500(found("HMA-1/V232/*.bin"), control_kwargs=dict(network=net, fc41d_firmware=old[0]))
    try:
        e, subs, versions = b.control, [], []
        e.on("mqtt_subscribe", subs.append)
        e.on("at_rx", lambda line, ms=None: "+QVERSION" in str(line) and versions.append(str(line)))
        b.run(60, until=lambda: bool(subs))
        program, before = e.machine.flash_bytes()[:0x30000], len(subs)
        e.ble_write(app_frame(0x24, b"\xaahttp://fw.example.com/module.rbl"))
        b.run(60, until=lambda: len(subs) > before)
        assert "202409090159" in versions[0] and "202512040635" in versions[-1]
        assert len(subs) > before               # online again, by itself
        assert e.machine.flash_bytes()[:0x30000] == program and e.machine.reset_count == 1
    finally:
        b.close()
