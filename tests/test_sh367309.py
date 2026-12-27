"""SH367309 protections: thresholds, delays, status, flags and FETs, against the
register layout of the public datasheet."""
import pytest

from marsemu.periph.sh36735 import crc8_07
from marsemu.periph.sh367309 import BFLAG1, BFLAG2, BSTATUS1, BSTATUS2, CONF, CUR, CURRENT_TRIPS, Sh367309
from marsemu.plant.b2500 import RSENSE_OHM, afe_ntc_kohm

#: example thresholds: OV 3.80/3.65 V 1 s, UV 2.20/2.34 V 1 s, OCD1 40 mV 4 s,
#: OCD2 50 mV 600 ms, SC 170 mV, OCC 40 mV 2 s, auto-release off
CONFIG = {0x00: 0x0E, 0x01: 0x00, 0x02: 0x62, 0x03: 0xF8, 0x04: 0x62, 0x05: 0xDA, 0x06: 110, 0x07: 117,
          0x0C: 0x28, 0x0D: 0x28, 0x0E: 0x44, 0x0F: 0x2B, 0x10: 0x24}
DSG, CHG = 1, 2


def ratio(temp_c, cold=False):
    rt = afe_ntc_kohm(temp_c)
    return round((rt / (rt + 6.8 + 0.05 * 0x28) - (0.5 if cold else 0)) * 512)


class Bench:
    def __init__(self, **config):
        self.chip = Sh367309()
        cfg = {**CONFIG, 0x11: ratio(60), 0x12: ratio(50), 0x13: ratio(-5, True), 0x14: ratio(0, True),
               0x15: ratio(70), 0x16: ratio(60), 0x17: ratio(-20, True), 0x18: ratio(-15, True),
               **{int(k[1:], 16): v for k, v in config.items()}}
        for reg, v in cfg.items():
            self.write(reg, v)
        self.set()

    def write(self, reg, v):
        self.chip.start(False)
        assert all([self.chip.write(b) for b in (reg, v, crc8_07([0x34, reg, v]))])
        self.chip.stop()

    def set(self, mv=3300.0, cell=5, temp=25.0, amps=0.0):
        cells = [3300.0] * 14
        cells[cell] = mv
        self.chip.set_cells_mv(cells)
        for k, t in enumerate((25.0, temp, 25.0)):
            self.chip.set_ntc_kohm(k, afe_ntc_kohm(t))
        self.chip.set_current(amps, RSENSE_OHM)

    def run(self, s):
        for _ in range(round(s * 10)):
            self.chip.cycle()

    def state(self):
        r = self.chip.regs
        return r[BSTATUS1], r[BSTATUS2], self.chip.fets()


# condition, its delay, status bits, flag register and bits, FETs left on, not yet released, released
CASES = {
    "OV": (dict(mv=3810), 1.0, (0x01, 0), (BFLAG1, 0x01), DSG, dict(mv=3700), dict(mv=3640), 0.2),
    "UV": (dict(mv=2190), 1.0, (0x02, 0), (BFLAG1, 0x02), CHG, dict(mv=2300), dict(mv=2350), 0.2),
    "OTC": (dict(temp=62), 2.0, (0, 0x02), (BFLAG2, 0x02), DSG, dict(temp=55), dict(temp=48), 2.0),
    "UTC": (dict(temp=-7), 2.0, (0, 0x01), (BFLAG2, 0x01), DSG, dict(temp=-3), dict(temp=2), 2.0),
}


@pytest.mark.parametrize("name", CASES)
def test_trip_delay_status_flag_fet_and_release(name):
    over, delay, status, (flag, bit), fets, still, back, t_back = CASES[name]
    b = Bench()
    b.run(5)
    assert b.state() == (0, 0, 3) and not b.chip.trips
    b.set(**over)
    b.run(delay - 0.1)
    assert b.state() == (0, 0, 3), "not before the delay"
    b.run(0.1)
    assert b.state() == (*status, fets) and b.chip.trips == {name} and b.chip.regs[flag] & bit
    b.write(CONF, 0x70)
    assert b.chip.fets() == fets, "CONF cannot close the FET"
    b.set(**still)
    b.run(10)
    assert b.state() == (*status, fets), "held down to the recovery value"
    b.set(**back)
    b.run(t_back - 0.1)
    assert b.state() == (*status, fets)
    b.run(0.1)
    assert b.state() == (0, 0, 3)
    assert b.chip.regs[flag] & bit, "the flag stays until it is written 0"
    b.write(flag, 0)
    assert not b.chip.regs[flag] & bit


def test_a_short_excursion_does_not_trip():
    b = Bench()
    for _ in range(5):
        b.set(mv=3900)
        b.run(0.9)
        b.set()
        b.run(0.1)
    assert b.state() == (0, 0, 3)


def test_hot_and_cold_discharge_limits():
    for temp, bits in ((75, 0x0A), (-25, 0x05)):      # past the charge limit as well
        b = Bench()
        b.set(temp=temp)
        b.run(2)
        assert b.state() == (0, bits, 0)


@pytest.mark.parametrize("amps, delay, bits, fets", [
    (-55, 4.0, 0x04, CHG), (-70, 0.6, 0x08, CHG), (-230, 0.1, 0x20, CHG), (55, 2.0, 0x10, DSG)])
def test_over_current_latches_until_the_ocrc_sequence(amps, delay, bits, fets):
    b = Bench()
    b.set(amps=amps)
    b.run(delay - 0.1)
    assert not b.chip.trips & CURRENT_TRIPS
    b.run(0.1)
    assert b.chip.regs[BSTATUS1] & bits and b.chip.fets() == fets
    b.set()
    b.run(100)
    assert b.chip.fets() == fets
    b.write(CONF, 0x70)
    assert b.chip.fets() == fets, "OCRC did not go 0-1-0"
    b.write(CONF, 0xF0)
    b.write(CONF, 0x70)
    assert b.state() == (0, 0, 3)


def test_over_current_options_open_both_fets_and_release_by_timer():
    b = Bench(r00=0x2E, r01=0x02)                     # OCPM, OCRA; OCRT 01 = 16 s
    b.set(amps=-70)
    b.run(1)
    assert b.chip.fets() == 0
    b.set()
    b.run(10)
    assert b.chip.fets() == 0
    b.run(6)
    assert b.state() == (0, 0, 3)


def test_enmos_closes_the_charge_fet_again_while_discharging():
    for sconf1, fets in ((0x0E, DSG), (0x4E, DSG | CHG)):
        b = Bench(r00=sconf1)
        b.set(mv=3900, amps=-5)
        b.run(2)
        assert b.chip.regs[BSTATUS1] == 1 and b.chip.fets() == fets
        b.set(mv=3900)
        b.run(0.1)
        assert b.chip.fets() == DSG


def test_soft_reset_clears_the_protection_state():
    b = Bench()
    b.set(mv=3900)
    b.run(2)
    b.chip.start(False)
    for x in (0xEA, 0xC0, crc8_07([0x34, 0xEA, 0xC0])):
        b.chip.write(x)
    assert b.state() == (0, 0, 3) and b.chip.regs[BFLAG1] == 0


def test_default_eeprom_is_consistent_and_leaves_a_healthy_pack_alone():
    chip = Sh367309()
    r = chip.regs
    ov, ovr = ((r[2] & 3) << 8 | r[3]) * 5, ((r[4] & 3) << 8 | r[5]) * 5
    assert ov > ovr > 3300 and r[6] < r[7]
    for mv, temp in ((3300, 25), (2900, 0), (3600, 45)):
        chip.set_cells_mv([mv] * 14)
        for k in range(3):
            chip.set_ntc_kohm(k, afe_ntc_kohm(temp))
        for _ in range(1000):
            chip.cycle()
        assert not chip.trips and chip.fets() == 3


def test_protection_can_be_turned_off():
    b = Bench()
    b.chip.protection = False
    b.set(mv=4400, temp=95)
    b.run(60)
    assert b.state() == (0, 0, 3)


def test_balancing_by_register_only_with_the_bal_bit_and_for_a_minute():
    for reg, bit, mask in ((0x41, 0x20, 1 << 13), (0x42, 0x01, 1), (0x42, 0x80, 1 << 7), (0x41, 0x01, 1 << 8)):
        b = Bench(r00=0x1E)
        b.write(reg, bit)
        assert b.chip.balancing() == mask
        b.run(50)
        b.write(reg, bit)                             # starts the minute again
        b.run(59)
        assert b.chip.balancing() == mask
        b.run(2)
        assert b.chip.balancing() == 0 and b.chip.regs[reg] == 0
    b = Bench(r00=0x0E)
    b.write(0x42, 0x01)
    b.run(1)
    assert b.chip.balancing() == 0, "SCONF1 BAL clear: the chip decides"


def test_balancing_by_the_chip_above_balv_but_not_when_hot():
    b = Bench(r08=175)                                # 3.50 V
    b.set(mv=3520, cell=9)
    b.run(1)
    assert b.chip.balancing() == 1 << 9
    b.set(mv=3520, cell=9, temp=65)
    b.run(3)
    assert b.chip.trips == {"OTC"} and b.chip.balancing() == 0


def test_current_thresholds_beyond_the_measuring_range():
    b = Bench(r0C=0xFF, r0D=0xFF, r0E=0x90)                # SC at 320 mV; CUR ends at 244 mV
    b.set(amps=-300 / 1000 / RSENSE_OHM)
    b.run(0.2)
    assert not b.chip.trips
    b.set(amps=-340 / 1000 / RSENSE_OHM)
    b.run(0.2)
    assert b.chip.trips == {"SC"}
    assert int.from_bytes(b.chip.regs[CUR:CUR + 2], "big", signed=True) == -32768     # what the firmware reads
