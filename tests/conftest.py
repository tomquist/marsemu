import os
import struct
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))


def synthetic_b2500_image(size: int = 0x8000) -> bytes:
    """A B2500-shaped image without any firmware in it: a vector table whose
    handlers all spin (``b .``), so the machine runs and the plant is ours."""
    base = 0x08000000
    img = bytearray(b"\xff" * size)
    img[:256] = struct.pack("<64I", 0x20008000, base + 0x401, *[base + 0x401] * 62)
    img[0x400:0x402] = b"\xfe\xe7"
    return bytes(img)


class PlantBench:
    """A :class:`B2500Plant` on a bare N32G452: the test plays the firmware by
    setting pins, references and front-end registers."""

    def __init__(self, profile: str = "b2500-v3", **kw):
        from marsemu.core.machine import Machine
        from marsemu.periph import n32g45x
        from marsemu.plant.b2500 import B2500Plant
        m = Machine()
        n32g45x.build(m, uid=b"\0" * 12, flash_kb=256)
        self.emu = SimpleNamespace(machine=m, image=b"\0" * 64, base=0x08000000,
                                   profile=SimpleNamespace(name=profile, device_type="HMB-1" if profile == "b2500-v1" else "HMA-1"))
        self.plant = p = B2500Plant(self.emu, **kw)
        p._schedule = lambda: None                    # run() ticks it, not the machine's clock
        self.pack, self.afe = p.pack, p.afe
        for t in (p.tim8, p.tim2):                    # as the firmware sets them up: 4000 counts, PWM mode 1
            t.regs.update({0x2C: 3999, 0x1C: 0x6060})
        p.tim8.regs.update({0x3C: int(4374 - 62 * p.arrays[0].vmp), 0x40: 0})   # both PV inputs at the MPP,
        p.tim2.regs.update({0x40: int(4374 - 62 * p.arrays[1].vmp), 0x3C: 0})   # no current limit

    def pins(self, *high: int) -> None:
        """Drive these GPIOB pins high, the others low (6/7 PV, 14/15 outputs)."""
        self.plant.gpiob.regs[0x0C] = sum(1 << k for k in high)

    def output_ma(self, ma: float) -> None:
        for off, v in ((0x00, 0x10001), (0x08, int(610 + (ma - 5) / 5.9)), (0x14, int(610 + (ma - 5) / 5.9))):
            self.plant.dac.write32(off, v)

    def afe_write(self, reg: int, *values: int) -> None:
        """Write front-end registers over its I2C protocol."""
        from marsemu.periph.sh36735 import crc8_07
        for k, v in enumerate(values):
            self.afe.start(False)
            assert all([self.afe.write(b) for b in (reg + k, v, crc8_07([0x34, reg + k, v]))])
            self.afe.stop()

    def afe_read(self, reg: int, n: int) -> list:
        self.afe.start(False)
        self.afe.write(reg)
        self.afe.write(n)
        self.afe.start(True)
        data = [self.afe.read() for _ in range(n + 1)]
        self.afe.stop()
        return data[:n]

    def run(self, seconds: float) -> None:
        for _ in range(round(seconds / self.plant.dt)):
            self.plant._tick()

    def bus_power(self) -> float:
        """What the converters leave for the packs, W (+ = charge)."""
        p = self.plant
        return sum(c.dc_power for c in p.pv) + sum(o.dc_power for o in p.out) - p.STANDBY_W

    def pack_power(self) -> float:
        return sum(q.voltage * q.current_a for q in [self.pack] + self.plant.ext_packs)


@pytest.fixture
def b2500_bench():
    """Factory of :class:`PlantBench`; keywords go to :class:`B2500Plant`."""
    return PlantBench


@pytest.fixture
def b2500_image():
    return synthetic_b2500_image()
