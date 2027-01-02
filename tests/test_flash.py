"""Flash operations take their time, and the chip's rules hold."""
import struct

import pytest

from marsemu.core.machine import Machine
from marsemu.core.strict import enable
from marsemu.periph import n32g45x, stm32

FLASH, CELL, RAM = 0x40022000, 0x08001000, 0x20001000
#: r0 = CELL ; r1 = value ; r2 = FLASH ; store r1,[r0] ; loop: ldr r3,[r2,#sr] ; adds r4,#1 ; b loop
STR, STRH = 0x6001, 0x8001


def chip(kind="n32", store=STR, sr=0x0C, strict=False, at=0x200):
    m = Machine(flash_size=0x80000, sram_size=0x20000)
    if kind == "n32":
        n32g45x.build(m)
    elif kind == "g4":
        stm32.build_g4(m, uid=bytes(12))
    else:
        stm32.build_f0(m, uid=bytes(12), flash_kb=512)
    code = struct.pack("<8H3I", 0x4803, 0x4904, 0x4A04, store, 0x6803 | 2 << 3 | (sr >> 2) << 6, 0x3401, 0xE7FD, 0xBF00,
                       CELL, 0x12345678, FLASH)
    img = bytearray(b"\xff" * 0x400)
    # SysTick: ldr r7,=RAM ; ldr r6,[r7] ; adds r6,#1 ; str r6,[r7] ; bx lr
    struct.pack_into("<16I", img, 0, 0x20010000, 0x08000201, *[0x08000301] * 13, 0x08000381)
    img[0x200:0x200 + len(code)] = code
    img[0x300:0x302] = b"\xfe\xe7"
    img[0x380:0x390] = struct.pack("<6HI", 0x4F02, 0x683E, 0x3601, 0x603E, 0x4770, 0xBF00, RAM)
    m.load_flash(bytes(img))
    if strict:
        enable(m)
    m.reset()
    m.write(RAM, bytes(4))
    f = m.bus.get("FLASH")
    f.locked = False
    f.regs[f.CR] = 1
    return m, f


def ms(m):
    return m.clock.ms


def test_the_cpu_stands_still_while_a_word_is_programmed():
    m, f = chip()
    seen = []
    m.clock.after_ms(0.05, lambda: seen.append(m.reg("r4")))        # the rest of the chip goes on
    m.bus.write(0xE000E014, m.clock.ms_to_cycles(0.02) - 1)
    m.bus.write(0xE000E010, 7)                                      # SysTick every 0.02 ms: waits, and only once
    m.run(seconds=0.110e-3)
    assert m.reg("r4") == 0 and seen == [0] and m.r32(RAM) == 0 and m.r32(CELL) == 0x12345678
    m.run(seconds=0.008e-3)
    assert m.reg("r4") > 50 and m.r32(RAM) == 1 and m.reg("r3") == f.EOP
    assert f.busy_cycles == m.clock.ms_to_cycles(0.112)


def test_a_worn_flash_is_slower():
    m, f = chip()
    f.worn = True
    m.run(seconds=0.220e-3)
    assert m.reg("r4") == 0
    m.run(seconds=0.008e-3)
    assert m.reg("r4") > 50


@pytest.mark.parametrize("strict", [False, True])
def test_code_in_ram_runs_on_and_sees_the_busy_flag(strict):
    m, f = chip(strict=strict)
    m.write(RAM + 0x100, m.read(0x08000200, 0x1C))
    m.set_reg("pc", RAM + 0x101)
    m.run(seconds=0.05e-3)
    assert m.reg("r4") > 1000 and m.reg("r3") == f.BSY
    assert f.read32(f.SR) == f.BSY
    m.run(seconds=0.07e-3)
    assert f.read32(f.SR) == f.EOP and m.violations() == []


def test_an_erase_takes_two_milliseconds_and_is_counted():
    m, f = chip(store=0x6011)                                       # str r1,[r2]: replaced below
    code = struct.pack("<8H2I", 0x4803, 0x4904, 0x6101, 0x3401, 0xE7FD, 0xBF00, 0xBF00, 0xBF00, FLASH, 0x42)
    m.load_flash(code, 0x200)
    f.regs[0x14] = CELL
    m.write(CELL, bytes(8))
    m.reset()
    f.locked = False
    f.regs[0x14] = CELL
    m.run(seconds=1.99e-3)
    assert m.reg("r4") == 0
    m.run(seconds=0.02e-3)
    assert m.reg("r4") > 50 and m.read(CELL, 8) == b"\xff" * 8 and f.wear == {0x1000: 1}


def test_the_g4s_other_bank_can_be_read_meanwhile():
    for size, held in ((0x800, False), (0x40000, True)):            # the code's bank ends before CELL, or not
        m, f = chip("g4", sr=0x10)
        f.bank_size = size
        m.load_flash(struct.pack("<I", CELL + 4), 0x210)            # the second word starts the programming
        m.reset()
        f.locked = False
        f.regs[f.CR] = 1
        m.run(seconds=0.07e-3)
        assert (m.reg("r4") == 0) is held


def test_a_half_word_is_a_bus_error_on_the_n32():
    m, f = chip(store=STRH, strict=True)
    m.run(seconds=0.001)
    assert "bus error" in m.fault and m.read(CELL, 4) == b"\xff" * 4
    m, f = chip("f0", store=STRH)
    m.run(seconds=0.001)
    assert m.fault is None and m.read(CELL, 4) == b"\x78\x56\xff\xff"


def test_only_an_erased_word_can_be_written():
    for before, mode, ok in ((0xFFFFFFFF, 0, True), (0x12345678, 0, False), (0x12345678, 1 << 8, True),
                             (0x12345679, 1 << 8, False)):
        m, f = chip(strict=True)
        m.write(CELL, struct.pack("<I", before))
        f.regs[f.CR] |= mode
        m.run(seconds=0.001)
        assert (m.r32(CELL) == 0x12345678) is (ok or before == 0x12345678)
        assert bool(f.regs.get(f.SR, 0) & f.PGERR) is not ok and bool(m.violations()) is not ok


def test_a_wrong_key_locks_until_the_reset():
    for kind, key in (("n32", 4), ("g4", 8)):
        m, f = chip(kind)
        f.reset()
        for k in (0x45670123, 0x45670123, 0x45670123, 0xCDEF89AB):
            f.write32(key, k)
        assert f.locked
        f.reset()
        for k in (0x45670123, 0xCDEF89AB):
            f.write32(key, k)
        assert not f.locked and not f.regs[f.CR] & (0x80 if kind == "n32" else 1 << 31)


def test_a_power_cut_leaves_the_word_half_written():
    m, f = chip()
    m.run(seconds=0.05e-3)
    assert m.power_cut(1)
    v = m.r32(CELL)
    assert v not in (0x12345678, 0xFFFFFFFF) and v & 0x12345678 == 0x12345678
    m, f = chip()
    m.run(seconds=0.2e-3)
    assert not m.power_cut(1) and m.r32(CELL) == 0x12345678


def test_bytes_lost_during_a_flash_operation_are_a_note():
    for flash in (True, False):
        m, f = chip(strict=True)
        if not flash:                                               # nobody reads the port at all
            m.load_flash(b"\xfe\xe7", 0x200)
            m.reset()
        m.bus.get("RCC").write32(0x18, 1 << 14 | 1 << 2)
        m.bus.get("GPIOA").write32(0x04, 0x44444444)           # RX is an input
        u = m.bus.get("USART1")
        u.write32(u.O_BRR, u.pclk() // 1_000_000)
        u.write32(u.O_CR1, 0x2004)
        u.inject(b"12345")
        m.run(seconds=0.11e-3)
        assert u.rx_overruns and [(v["kind"], v["note"]) for v in m.violations()] == [("uart", flash)]


def test_a_flash_operation_is_no_excuse_for_code_in_ram():
    m, f = chip(strict=True)
    m.write(RAM + 0x100, m.read(0x08000200, 0x1C))
    m.set_reg("pc", RAM + 0x101)
    m.bus.get("RCC").write32(0x18, 1 << 14 | 1 << 2)
    m.bus.get("GPIOA").write32(0x04, 0x44444444)           # RX is an input
    u = m.bus.get("USART1")
    u.write32(u.O_BRR, u.pclk() // 1_000_000)
    u.write32(u.O_CR1, 0x2004)
    u.inject(b"12345")
    m.run(seconds=0.11e-3)
    assert m.clock.cycles < m._flash_until
    assert u.rx_overruns and [(v["kind"], v["note"]) for v in m.violations()] == [("uart", False)]
