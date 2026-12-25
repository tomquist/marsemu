"""The FC41D's own chip: container format, AES, CPU and basic peripherals (no firmware needed)."""
import gzip
import struct
import zlib

import pytest

from marsemu.bk7231n import rbl
from marsemu.bk7231n.aes import AES, cbc_decrypt, key_wrap
from marsemu.bk7231n.chip import APP_BASE, Bk7231n


def test_aes_fips197():
    pt = bytes.fromhex("00112233445566778899aabbccddeeff")
    for n, ct in ((16, "69c4e0d86a7b0430d8cdb78070b4c55a"), (24, "dda97ca4864cdfe06eaf70a0ec0d7191"),
                  (32, "8ea2b7ca516745bfeafc49904b496089")):
        a = AES(bytes(range(n)))
        assert a.encrypt(pt).hex() == ct
        assert a.decrypt(bytes.fromhex(ct)) == pt


def test_key_wrap_rfc3394():
    assert key_wrap(bytes(range(16)), bytes.fromhex("00112233445566778899AABBCCDDEEFF")).hex() == \
        "1fa68b0a8112b447aef34bd8fb5a7b829d3e862371d2cfe5"


def make_rbl(image, version=b"TEST_V1"):
    body = gzip.compress(image, mtime=0)
    body += b"\0" * (-len(body) % 16)
    aes, prev, out = AES(rbl.KEY), rbl.IV, []
    for i in range(0, len(body), 16):
        prev = aes.encrypt(bytes(a ^ b for a, b in zip(body[i:i + 16], prev)))
        out.append(prev)
    body = b"".join(out)
    h = rbl.HEADER.pack(rbl.MAGIC, 0x102, 1, b"app", version, b"0", zlib.crc32(body), rbl.fnv1a(image), len(image),
                        len(body), 0)[:-4]
    return h + struct.pack("<I", zlib.crc32(h)) + body


def test_rbl_roundtrip_and_errors():
    image = bytes(range(256)) * 9
    pkg = make_rbl(image)
    r = rbl.unpack(pkg)
    assert (r.image, r.version, r.partition, r.signed) == (image, "TEST_V1", "app", False)
    n = rbl.SECURE_HEADER
    signed = rbl.SECURE_MAGIC.ljust(n, b"\x55") + pkg[n:] + pkg[:n]
    assert rbl.is_rbl(signed)
    r = rbl.unpack(signed)
    assert r.signed and r.image == image and r.package == pkg
    with pytest.raises(rbl.RblError):
        rbl.unpack(pkg[:-1] + bytes((pkg[-1] ^ 1,)))
    with pytest.raises(rbl.RblError):
        rbl.unpack(pkg, key=b"x" * 32)
    assert cbc_decrypt(rbl.KEY, rbl.IV, pkg[rbl.HEADER.size:])[:2] == b"\x1f\x8b"


def arm(*words):
    return struct.pack(f"<{len(words)}I", *words)


def test_timer_interrupt_reaches_the_vector_and_returns():
    c = Bk7231n()
    code = bytearray(0x200)
    # reset: branch to 0x100; IRQ vector: branch to 0x80
    code[0:4] = arm(0xEA00003E)
    code[0x18:0x1C] = arm(0xEA000018)
    # irq handler: r8 += 1 through RAM, clear the timer, return
    code[0x80:0x80 + 28] = arm(0xE2877001, 0xE5960000, 0xE5860000, 0xE25EF004, 0, 0, 0)
    # main: enable IRQs in the CPSR, count in r5
    code[0x100:0x100 + 16] = arm(0xE10F0000, 0xE3C00080, 0xE121F000, 0xE2855001)
    code[0x110:0x114] = arm(0xEAFFFFFD)
    c.load_app(bytes(code))
    m = c.m
    m.reset()
    m.set_reg("R6", 0x802A0C)
    m.bus.write(0x802A00, 2600)                 # 100 us
    m.bus.write(0x802A0C, 1)
    m.bus.write(0x802040, 1 << 8)
    m.bus.write(0x802044, 1)
    m.run(seconds=0.00105)
    assert m.reg("R7") == 10 and m.irq_entries == 10
    assert m.reg("CPSR") & 0x1F == 0x13
    assert m.reg("R5") > 10_000


def test_uart_rx_interrupt_on_silence_and_tx_timing():
    c = Bk7231n()
    c.load_app(arm(0xEAFFFFFE))
    m, u = c.m, c.uart1
    m.reset()
    m.bus.write(0x802100, 0x1B | 225 << 8)       # 8N1, 115200
    m.bus.write(0x802104, 0x3040)
    m.bus.write(0x802110, 0x42)
    u.inject(b"AT\r\n")
    m.run(seconds=0.0003)
    assert not c.icu.level & 1
    m.run(seconds=0.002)
    assert c.icu.level & 1 and m.bus.read(0x802114) & 0x42 == 0x40
    assert bytes(m.bus.read(0x80210C) >> 8 for _ in range(4)) == b"AT\r\n"
    out = []
    u.on_tx = lambda b: out.append((m.clock.seconds, b))
    t = m.clock.seconds
    for b in b"OK":
        m.bus.write(0x80210C, b)
    m.run(seconds=0.001)
    assert b"".join(b for _, b in out) == b"OK"
    assert out[1][0] - t == pytest.approx(20 / 115200, rel=0.02)


def test_flash_program_erase_and_read_back():
    c = Bk7231n()
    c.load_app(arm(0xEAFFFFFE))
    m, w, r = c.m, c.m.bus.write, c.m.bus.read
    m.reset()

    def op(code, addr):
        w(0x803000, 1 << 29 | code << 24 | addr)
        m.run(seconds=0.2)
        assert not r(0x803000) >> 31
    for i in range(8):
        w(0x803004, 0x11111111 * i)
    op(12, 0x1E7000)
    op(5, 0x1E7000)
    assert [r(0x803008) for _ in range(8)] == [0x11111111 * i for i in range(8)]
    op(13, 0x1E7000)
    op(5, 0x1E7000)
    assert r(0x803008) == 0xFFFFFFFF


def test_vectors_forward_to_the_application():
    c = Bk7231n()
    w = struct.unpack("<8I", c.m.code[0:32])
    for i, v in enumerate(w):
        off = (v & 0xFFFFFF) - (1 << 24 if v & 0x800000 else 0)
        assert 4 * i + 8 + 4 * off == APP_BASE + 4 * i
