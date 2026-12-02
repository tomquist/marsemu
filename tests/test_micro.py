"""The Venus D inverter board model (no firmware needed)."""
import math
import struct

from marsemu.core.machine import Machine
from marsemu.periph import stm32
from marsemu.plant import micro as M
from marsemu.plant.battery import LfpPack
from marsemu.plant.canbus import Frame


def _g4():
    m = Machine(hz=170_000_000, sram_size=128 * 1024)
    stm32.build_g4(m, uid=bytes(12))
    return m


class _Emu:
    def __init__(self, machine):
        self.machine = machine
        self.persist = []


class _Pack:
    voltage = 52.8


# ------------------------------------------------------------------ board model
def test_llc_tank_gain_is_one_at_resonance_and_falls_above_it():
    spec = M.MicroBoardSpec()
    llc = M.Llc(None, spec)
    assert abs(llc.tank_gain(spec.llc_fr_hz) - 1.0) < 1e-9
    assert llc.tank_gain(1.5 * spec.llc_fr_hz) < 1.0
    assert llc.tank_gain(157e3) < llc.tank_gain(100e3) < 1.0


def _board(**kw):
    m = _g4()
    plant = M.MicroPlant(_Emu(m), _Pack(), M.MicroBoardSpec(**kw))
    master = m.hrtim.units["M"]
    master.write32(0x00, 2)                    # CKPSC = 2: f_HRTIM x 32 / 4
    master.write32(0x14, M.INV_PERIOD)         # 28 kHz
    a = m.hrtim.units["A"]
    a.write32(0x14, M.INV_PERIOD)
    return m, plant


def _relays(m, grid=True, eps=False):
    gd = m.bus.get("GPIOD")
    gd.write32(0x18, ((1 << 15) | (1 << 7) if grid else 0) | ((1 << 3) if eps else 0))


def test_board_sensors_use_the_firmware_scaling():
    m, plant = _board()
    for _ in range(140):                       # a quarter period (5 ms)
        plant._on_trigger(1)
    v1 = m.bus.get("ADC1").values
    v5 = m.bus.get("ADC5").values
    grid_v = (v1[3] - v1[14]) * M.V_AC_PER_COUNT
    assert abs(grid_v - plant.v_grid) < 0.3
    vbat = (v5[12] / 2048 - 1) * 3.0 / 0.031636
    assert abs(vbat - 52.8) < 0.05
    assert m.bus.get("GPIOB").read32(0x10) >> 1 & 1, "protection latch reads 'no fault'"


def test_board_bridge_off_and_relays_closed_draws_nothing():
    """With the bridge's switches off and the bus above the grid's peak, the
    body diodes block: no current, no power (a node voltage one step late
    once made this look like 1.4 kW from the grid)."""
    m, plant = _board()
    _relays(m, grid=True)
    plant.vbus = 440.0
    for _ in range(1400):
        plant._on_trigger(1)
    assert plant.i == 0.0 and abs(plant.p_ac_avg) < 1e-9


def test_board_bridge_duty_drives_current_into_the_grid():
    """Bridge on, its voltage leading the grid's a little (bus held at 440 V):
    power flows into the grid; lagging, out of it."""
    for lead, export in ((0.004, True), (-0.004, False)):
        m, plant = _board()
        _relays(m, grid=True)
        m.hrtim.outputs = M.OUT_INV
        a = m.hrtim.units["A"]
        amp = 230 * math.sqrt(2) / 440.0
        for _ in range(2800):                  # 5 periods
            plant.vbus = 440.0
            mod = amp * math.sin(plant.theta + 2 * math.pi * 50 / 28000 + lead)
            x = int(abs(mod) * M.INV_PERIOD)
            a.write32(0x24, M.INV_PERIOD - x if mod > 0 else M.OFF)
            a.write32(0x2C, M.INV_PERIOD - x if mod < 0 else M.OFF)
            plant._on_trigger(1)
        p = plant.p_ac_avg
        assert (p > 100) if export else (p < -100), plant.status()


def test_board_island_output_feeds_the_backup_load():
    m, plant = _board(grid_present=False, eps_load_w=300.0)
    _relays(m, grid=False, eps=True)
    plant.vbus = 440.0
    m.hrtim.outputs = M.OUT_INV
    a = m.hrtim.units["A"]
    for k in range(2800):
        mod = 0.74 * math.sin(2 * math.pi * 50 * k / 28000)
        x = int(abs(mod) * M.INV_PERIOD)
        a.write32(0x24, M.INV_PERIOD - x if mod > 0 else M.OFF)
        a.write32(0x2C, M.INV_PERIOD - x if mod < 0 else M.OFF)
        plant._on_trigger(1)
    assert plant.p_eps_avg > 100 and plant.p_ac_avg == 0.0
    v4 = m.bus.get("ADC4").values
    assert v4[2] != M.REF, "backup voltage sensed while its relay is closed"


# ------------------------------------------------------------------ the view on the bus
class _View(M._MicroView):
    pass


def test_micro_view_decodes_commands_bms_and_the_firmwares_telemetry():
    v = _View()
    v._init_view(LfpPack(soc=0.5), M.MicroBoardSpec())
    v._watch(Frame(0x00014101, struct.pack("<i", 800), True, 1.0))           # control: 800 W
    v._watch(Frame(0x01410ACB, struct.pack("<HHHH", 0x0D, 116, 0xFFFF, 1), True, 1.0))
    v._watch(Frame(0x1801AA01, struct.pack("<HhhH", 5280, -150, 250, 456), True, 1.0))
    v._watch(Frame(0x1803AA01, struct.pack("<HHHBB", 568, 500, 500, 3, 0), True, 1.0))
    block = bytearray(48)
    block[2] = 1
    struct.pack_into("<III", block, 4, 0, 0x80, 0)
    struct.pack_into("<HH", block, 0x10, 2306, 500)
    struct.pack_into("<hh", block, 0x20, 300, 310)
    for k in range(6):
        v._watch(Frame(((k + 1) << 24) | 0x00410110, bytes(block[8 * k:8 * k + 8]), True, 1.0))
    assert v.reference == 800 and v.version == 116
    assert v.bms_soc == 45.6 and v.bms_flags == 3 and v.bms_dis_i == 50.0
    assert v.connected and v.err1 == 0x80 and v.temp_inv == 30.0 and v.temp_llc == 31.0
    assert v.limits()[0] > 0
