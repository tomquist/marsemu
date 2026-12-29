"""SH367309 protections: thresholds, delays, status, flags and FETs, against the
register layout of the public datasheet; low power, watchdog, EEPROM and strict mode."""
import pytest

from marsemu.periph.sh36735 import crc8_07
from marsemu.periph.sh367309 import BFLAG1, BFLAG2, BSTATUS1, BSTATUS2, CONF, CUR, CURRENT_TRIPS, Sh367309
from marsemu.plant.b2500 import RSENSE_OHM, afe_ntc_kohm

#: example thresholds: OV 3.80/3.65 V 1 s, UV 2.20/2.34 V 1 s, OCD1 40 mV 4 s,
#: OCD2 50 mV 600 ms, SC 170 mV, OCC 40 mV 2 s, auto-release off
CONFIG = {0x00: 0x0E, 0x01: 0x00, 0x02: 0x62, 0x03: 0xF8, 0x04: 0x62, 0x05: 0xDA, 0x06: 110, 0x07: 117, 0x08: 250,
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

    def read(self, reg, n):
        self.chip.start(False)
        self.chip.write(reg), self.chip.write(n)
        self.chip.start(True)
        data = bytes(self.chip.read() for _ in range(n + 1))
        self.chip.stop()
        return data[:n]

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
    assert b.state() == (0, 0, 0) and b.chip.regs[BFLAG1] == 0, "warming up"
    b.set()
    b.run(0.2)
    assert b.chip.fets() == 0 and b.read(0x4E, 2) == b"\0\0"
    b.run(0.1)
    assert b.state() == (0, 0, 3)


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


# -- what the front end does besides
def test_secondary_over_voltage_opens_both_fets_until_a_reset():
    b = Bench(r0B=195, r10=0x25, r02=0xF3, r03=0xFF)      # PF at 3.90 V, 16 s; OV out of the way
    b.set(mv=3920)
    b.run(15.8)
    assert b.chip.fets() == 3
    b.run(0.3)
    assert b.state() == (0x40, 0, 0) and b.chip.regs[BFLAG1] & 0x40
    b.set(mv=3300)
    b.write(BFLAG1, 0)
    b.run(100)
    assert b.state() == (0x40, 0, 0), "neither the voltage nor the flag releases it"
    assert int.from_bytes(b.read(0x4E + 10, 2), "big") * 5 / 32 == 3920, "the ADCs stand still"
    b.write(CONF, 0x72)
    assert b.chip.state == "run" and b.chip.regs[CONF] == 0x70, "no SLEEP"
    b.write(0xEA, 0xC0)
    b.set(mv=3920)
    b.run(470)
    assert "PF" not in b.chip.trips, "not watched for 8 minutes"
    b.run(30)
    assert "PF" in b.chip.trips
    b = Bench(r0B=195, r01=0x10, r02=0xF3, r03=0xFF)      # DIS_PF
    b.set(mv=3920)
    b.run(30)
    assert b.state() == (0, 0, 3)


def test_watchdog_opens_the_fets_until_its_flag_is_cleared():
    b = Bench(r00=0x1E)
    b.write(0x72, 0xFF)
    assert b.read(0x72, 1) == b"\x03"
    b.write(CONF, 0x74)
    b.write(0x42, 1)
    b.run(3.8)
    b.read(BSTATUS1, 1)                               # any valid transfer feeds it
    b.run(3.8)
    assert b.chip.fets() == 3
    b.run(0.3)
    assert b.state() == (0x80, 0, 0) and b.chip.regs[BFLAG1] == 0x80 and b.chip.regs[0x42] == 0
    b.read(BSTATUS1, 1)
    assert b.chip.fets() == 0
    b.write(BFLAG1, 0x7F)
    assert b.state() == (0, 0, 3)
    b.write(0x72, 0)                                  # 32 s
    b.run(31.8)
    assert b.chip.fets() == 3
    b.write(CONF, 0x70)
    b.run(100)
    assert b.chip.fets() == 3


def test_sleep_and_idle_end_with_a_start_and_by_themselves():
    b = Bench(r00=0x1E)
    b.write(0x42, 1)
    b.write(CONF, 0x72)
    assert b.chip.state == "sleep" and b.chip.fets() == 0 and b.chip.regs[0x42] == 0
    b.set(mv=4400)
    b.run(10)
    assert not b.chip.trips and b.read(CONF, 1) == b"\x70" and b.chip.fets() == 3
    assert b.chip.regs[BFLAG2] & 0x40
    b.set()
    b.write(CONF, 0x72)
    b.chip.charger = True
    b.run(0.4)
    assert b.chip.state == "sleep"
    b.run(0.1)
    assert b.chip.state == "run"
    b.chip.charger = None

    b.set(amps=-5)
    b.write(CONF, 0x71)
    b.run(1)
    assert b.chip.state == "run", "there is current"
    b.set()
    b.run(0.1)
    assert b.chip.state == "idle" and b.chip.fets() == 3
    b.set(mv=4400)
    b.run(10)
    assert not b.chip.trips, "voltages are not watched"
    b.set(mv=4400, amps=-5)
    b.run(1.2)
    assert b.chip.state == "run" and b.chip.trips == {"OV"}
    b.write(CONF, 0x71)
    b.run(0.1)
    assert b.chip.state == "run" and b.chip.regs[CONF] == 0x70, "not with a protection in force"


def test_conversion_flags_follow_the_converters_and_the_alarm_pin():
    b, causes = Bench(), []
    b.chip.alarm = causes.append
    b.run(1)
    assert causes == ["VADC"] * 10
    b.write(CONF, 0x78)
    causes.clear()
    b.run(2)
    assert causes.count("CADC") == 8 and causes.count("VADC") == 20
    b.write(BFLAG2, 0)
    assert b.chip.regs[BFLAG2] == 0x30, "the conversion flags cannot be written"
    assert b.read(BFLAG2, 1) == b"\x30" and b.read(BFLAG2, 1) == b"\0"
    b.run(0.1)
    assert b.read(BFLAG2, 1) == b"\x10", "10 and 4 Hz"
    b.set(mv=4400)
    causes.clear()
    b.run(1)
    assert "OV" in causes


def test_voltages_are_measured_between_the_balancing_only():
    b = Bench(r00=0x1E)
    b.write(0x42, 1)
    b.run(0.1)
    b.read(BFLAG2, 1)
    b.set(mv=3400)
    b.run(0.4)
    assert b.read(BFLAG2, 1) == b"\x80" and int.from_bytes(b.read(0x58, 2), "big") * 5 / 32 == 3300
    b.run(0.1)
    assert b.read(BFLAG2, 1) == b"\x90" and int.from_bytes(b.read(0x58, 2), "big") * 5 / 32 == 3400


def test_state_detection_voltage_and_ctl_pin():
    amps = 0.4e-3 / RSENSE_OHM
    for chs, bits in ((0x24, 0x40), (0x64, 0)):           # 200 and 500 uV
        b = Bench(r10=chs)
        b.set(amps=-amps)
        b.run(1)
        assert b.chip.regs[0x45] & 0xC0 == bits
    for ctlc, fets in enumerate((3, DSG, CHG, 0)):
        b = Bench(r01=ctlc << 2)
        b.chip.ctl = False
        b.run(0.1)
        assert b.chip.fets() == fets


def test_a_direction_has_to_last():
    b = Bench()
    for amps in (5, -5) * 5:
        b.set(amps=amps)
        b.run(0.1)
        assert not b.chip.regs[0x45] & 0xC0
    b.run(0.1)
    assert b.chip.regs[0x45] & 0xC0 == 0x40


def test_unplugging_releases_over_currents():
    b = Bench(r02=0x6A)                               # LDRT 10: 1 s
    b.chip.load = True
    b.set(amps=-70)
    b.run(1)
    assert b.chip.trips == {"OCD2"}
    b.set()
    b.run(5)
    assert b.chip.trips
    b.chip.load = False
    b.run(0.9)
    assert b.chip.trips
    b.run(0.1)
    assert not b.chip.trips
    b.set(amps=55)
    b.run(2)
    b.set()
    b.chip.charger = False
    b.run(0.4)
    assert b.chip.trips == {"OCC"}
    b.run(0.1)
    assert not b.chip.trips


def test_under_voltage_options():
    b = Bench(r01=0x21)                               # UV_OP, EUVR
    b.chip.charger, b.chip.load = False, True
    b.set(mv=2100)
    b.run(1)
    assert b.chip.fets() == 0
    b.chip.charger = True
    b.run(0.1)
    assert b.chip.fets() == CHG
    b.set()
    b.run(5)
    assert b.chip.trips == {"UV"}, "the load is still there"
    b.chip.load = False
    b.run(0.2)
    assert not b.chip.trips
    b = Bench(r00=0x8E, r01=0x80, r09=100, r0A=50)    # pre-charge below 2.00 V, none below 1.00 V
    b.set(mv=1900)
    b.run(1.8)
    assert b.chip.regs[0x45] & 0x0F == CHG
    b.run(1)
    assert b.chip.regs[0x45] & 0x0F == 4, "the pre-charge FET instead of the charge FET"
    b.write(CONF, 0x30)                               # without PCHMOS
    assert b.chip.regs[0x45] & 0x0F == CHG
    b.write(CONF, 0x70)
    b.set(mv=900)
    b.run(1)
    assert b.chip.regs[0x45] & 0x0F == 8


def test_pre_charge_and_the_charging_ban_need_their_bits_and_their_time():
    b = Bench(r00=0x0E, r01=0x00, r09=100, r0A=50)    # neither ENPCH nor E0VB
    b.set(mv=900)
    b.run(5)
    assert b.chip.trips == {"UV"} and b.chip.regs[0x45] & 0x0F == CHG
    b = Bench(r00=0x8E, r01=0x80, r09=100, r0A=50)
    b.set(mv=900)
    b.run(0.9)
    assert not b.chip.regs[0x45] & 8
    b.run(0.1)
    assert b.chip.regs[0x45] & 8, "ten cycles"
    b = Bench(r00=0x8E, r09=100)
    b.set(mv=1900, temp=65)
    b.run(3)
    assert b.chip.trips == {"UV", "OTC"} and b.chip.regs[0x45] & 0x0F == 0, "no pre-charge when hot"


def test_unplugging_releases_every_discharge_over_current():
    for amps, name in ((-55, "OCD1"), (-70, "OCD2"), (-230, "SC")):
        b = Bench()
        b.set(amps=amps)
        b.run(0.1 if name == "SC" else 4)
        assert name in b.chip.trips
        b.set()
        b.chip.load = False
        b.run(1.1)
        assert not b.chip.trips


def test_what_keeps_idle_and_sleep_away():
    b = Bench()
    b.set(mv=4400)
    b.write(CONF, 0x71)
    b.run(0.5)
    assert b.chip.state == "run", "a protection's delay is running"
    b.run(0.6)
    assert b.chip.trips == {"OV"} and b.chip.regs[CONF] == 0x70
    b = Bench(r01=0x80, r0A=100, r06=90)              # L0V above the under-voltage
    b.set(mv=1900)
    b.run(1.5)
    b.write(CONF, 0x71)
    b.run(1)
    assert not b.chip.trips and b.chip.state == "run" and b.chip.regs[CONF] == 0x70
    b = Bench()
    b.chip.charger = True
    b.write(CONF, 0x72)
    assert b.chip.state == "run" and b.chip.regs[CONF] == 0x70


def test_the_alarm_pin_tells_what_woke_the_chip():
    b, causes = Bench(), []
    b.chip.alarm = causes.append
    b.write(CONF, 0x72)
    b.chip.charger = True
    b.run(0.5)
    b.chip.charger = None
    b.set()
    b.write(CONF, 0x71)
    b.run(0.1)
    assert b.chip.state == "idle"
    b.set(amps=-5)
    b.run(0.1)
    assert [c for c in causes if c != "VADC"] == ["charger", "current"]
    b.set()
    b.write(CONF, 0x72)
    b.read(CONF, 1)
    assert "start" not in causes


def test_only_valid_writes_feed_the_watchdog():
    b = Bench()
    b.write(0x72, 3)
    b.write(CONF, 0x74)
    b.run(3)
    b.write(0x72, 3)
    b.run(3)
    assert b.chip.fets() == 3
    b.chip.start(False)
    assert not all([b.chip.write(x) for x in (0x72, 3, 0)])
    causes = []
    b.chip.alarm = causes.append
    b.run(6)
    assert b.chip.trips == {"WDT"} and causes.count("WDT") == 1
    b.write(BFLAG1, 0)
    b.run(3.8)
    assert b.chip.fets() == 3, "it counts from the release"


def test_no_balancing_while_the_chip_does_not_measure():
    b = Bench(r00=0x1E, r10=0x24, r0B=195, r02=0xF3, r03=0xFF)
    b.write(0x42, 1)
    assert b.chip.balancing() == 1
    b.set(mv=3920)
    b.run(9)
    b.write(0x42, 1)
    assert b.chip.trips == {"PF"} and b.chip.balancing() == 0


# -- the EEPROM and strict mode
class Chip(Bench):
    """A chip on a strict machine whose clock the test sets."""

    def __init__(self, strict=True, path=None):
        self.found, self.t = [], 0.0
        test = self

        class Machine:
            clock = type("Clock", (), {"seconds": property(lambda _: test.t)})()

            def violation(self, kind, key, text, note=False):
                test.found.append((key, note))
        self.m = Machine()
        self.m.strict = strict
        self.chip = Sh367309(machine=self.m, path=path)
        self.set()

    def send(self, reg, v):
        self.t += 0.05
        self.chip.start(False)
        ok = [self.chip.write(b) for b in (reg, v, crc8_07([0x34, reg, v]))]
        self.chip.stop()
        return all(ok)

    def vpro(self, on, wait=0.02):
        self.chip.set_vpro(on)
        self.t += wait


def test_eeprom_needs_vpro_and_a_reset():
    b = Chip()
    old = b.chip.eeprom[6]
    assert b.send(6, 100) and b.found == [("VPRO", False)] and b.chip.eeprom[6] == old
    assert b.chip.regs[0x45] & 0x10, "EEPR_WR"
    b.vpro(True, 0.0)
    b.t -= 0.045
    b.send(6, 100)
    assert len(b.found) == 2, "VPRO needs 10 ms"
    b.t += 0.01
    b.run(0.1)
    assert b.chip.fets() == 0, "no FETs while programming"
    b.set(mv=4400)
    b.chip.set_current(-300, RSENSE_OHM)
    b.run(60)
    assert not b.chip.trips and b.read(0x4E + 10, 2) != b"\x6e\x00", "neither measured nor protected"
    b.set()
    assert b.send(6, 100) and len(b.found) == 2
    assert b.read(6, 1) == b"\x64" and b.chip.regs[6] == old and not b.chip.regs[0x45] & 0x10
    b.t += 0.035
    b.vpro(False)
    assert len(b.found) == 2
    assert b.chip.regs[6] == 100 and b.chip.regs[BFLAG2] == 0x80
    b.run(0.3)
    assert b.send(6, 110) and b.send(0xEA, 0xC0) and b.chip.regs[6] == 100


def test_eeprom_bytes_need_35_ms_and_wear_out():
    b = Chip()
    b.vpro(True)
    b.send(6, 100)
    b.t -= 0.02
    assert not b.send(7, 101) and b.found == [("pause", False)] and b.chip.eeprom[7] != 101
    b.found.clear()
    for k in range(100):
        b.send(7, k)
    assert not b.found
    b.send(7, 0)
    assert b.found == [("wear", False)] and b.chip.wear[7] == 101


def test_an_eeprom_byte_is_lost_if_vpro_or_the_chip_goes_too_soon():
    for end, key in ((lambda b: b.vpro(False), "cut short"), (lambda b: b.send(0xEA, 0xC0), "cut short")):
        b = Chip()
        old = b.chip.eeprom[6]
        b.vpro(True)
        b.send(6, 100)
        b.t -= 0.03                                   # send() waits 50 ms first
        end(b)
        assert b.found == [(key, False)] and b.chip.regs[6] == b.chip.eeprom[6] == old


def test_a_refused_eeprom_write_does_not_delay_the_next():
    b = Chip()
    b.send(1, b.chip.eeprom[1] | 0x10)
    assert b.found == [("VPRO DIS_PF", True)] and not b.chip.eeprom[1] & 0x10
    b.t -= 0.045                                      # 5 ms later
    assert b.send(CONF, 0x70) and len(b.found) == 1
    b.t -= 0.0495                                     # 0.5 ms
    assert not b.send(CONF, 0x40) and b.found[1:] == [("pause", False)] and b.chip.regs[CONF] == 0x70


def test_strict_mode_answers_250_ms_after_a_reset():
    b = Chip()
    b.send(0xEA, 0xC0)
    b.run(0.2)
    b.t += 0.249
    assert not b.chip.start(False)
    b.t += 0.002                                      # wherever the 100 ms cycles stand
    assert b.chip.start(False)
    assert b.found == [("warm-up", False)]


def test_no_answer_right_after_vpro_goes_is_only_a_note():
    """Shipped B2500 firmware addresses the chip then, and copes."""
    b = Chip()
    b.chip.set_vpro(True)
    b.t += 0.02
    b.chip.set_vpro(False)
    assert not b.chip.start(False) and b.found == [("warm-up VPRO", True)]
    b.run(0.3)
    b.t += 1
    b.send(0xEA, 0xC0)
    assert not b.chip.start(False) and b.found[1:] == [("warm-up", False)], "after a command it is one"


def test_a_read_without_a_register_gets_no_stale_data():
    b = Chip()
    b.chip.start(False)
    b.chip.write(CONF), b.chip.write(1)
    b.chip.start(True), b.chip.stop()
    b.send(CONF, 0x70)
    b.chip.start(True)
    assert b.found == [("read", False)] and b.chip.read() == 0xFF
    b.chip.stop()
    b.t += 1
    b.chip.start(False)
    for x in (BFLAG1, 0, crc8_07([0x34, BFLAG1, 0])):
        assert b.chip.write(x)
    assert not b.chip.write(0) and b.found[1:] == [("length", False)]


def test_eeprom_content_outlives_the_chip(tmp_path):
    path = str(tmp_path / "afe.json")
    b = Chip(strict=False, path=path)
    b.vpro(True)
    b.send(6, 100)
    b.vpro(False)
    b.send(1, 0x12)
    assert b.chip.regs[1] == 0x12, "outside strict mode it works all the same"
    b.chip.save()
    again = Chip(strict=False, path=path).chip
    assert again.regs[6] == again.eeprom[6] == 100 and again.wear[6] == 1
    assert again.regs[1] == 0, "but not for long without VPRO"
    (tmp_path / "afe.json").write_text("{")
    assert Sh367309(path=path).eeprom[6] != 100


def test_an_eeprom_whose_vpro_pin_is_not_known_keeps_every_write():
    b = Chip(strict=False)
    b.send(6, 100)
    b.send(0xEA, 0xC0)
    assert b.chip.regs[6] == 100


def test_strict_mode_lists_what_the_bus_refuses():
    b = Chip()
    b.chip.regs[0] = 0x0E
    b.chip.start(False)
    b.chip.write(CONF), b.chip.write(0)
    assert not b.chip.write(0) and b.found.pop() == ("CRC", False)
    assert b.send(0x43, 0) and b.found.pop() == ("read-only", False)
    assert b.send(0x41, 1) and b.found.pop() == ("BAL", False)
    b.t += 1
    b.chip.start(False)
    b.chip.write(0x4E), b.chip.write(2)
    b.t += 0.02
    assert b.chip.start(True) and not b.found
    b.chip.read()
    b.t += 0.03
    assert b.chip.read() == 0xFF and b.found.pop() == ("time-out", False)
    b.chip.stop()
    b.t += 1
    assert b.send(CONF, 0x70) and not b.found, "the next start works"
    b.send(0xEA, 0xC0)
    assert not b.chip.start(False) and b.found.pop() == ("warm-up", False)
    b.run(0.3)
    assert b.chip.start(False)
    b.chip.clocked(100_000)
    assert not b.found
    b.chip.clocked(400_000)
    assert b.found == [("SCL", False)]
    b.chip.clocked(5_000)
    assert len(b.found) == 2


def test_the_i2c_unit_tells_its_clock(monkeypatch):
    from test_manual_bus import CLKCTRL, CTRL1, EN, Bus
    for ccr, found in ((180, []), (45, ["SCL"])):     # 100 and 400 kHz
        chip = Sh367309()
        b = Bus(monkeypatch, strict=True, slave=chip)
        chip.machine = b.m
        b.w(CTRL1, 0)
        b.w(CLKCTRL, ccr)
        b.w(CTRL1, EN)
        b.address(0)
        assert [k[1] for k in b.m._violations if k[0] == "front end"] == found
