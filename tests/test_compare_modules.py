"""tools/compare_modules.py: the parts that need no firmware."""
import importlib.util
import os
import types

import pytest

PATH = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools", "compare_modules.py")


@pytest.fixture(scope="module")
def tool():
    spec = importlib.util.spec_from_file_location("compare_modules", PATH)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


class Lan:
    """What _cut() needs of marsemu.bk7231n.lan.Lan."""

    def __init__(self):
        self.seen = []
        self.ap = self
        self.on_ethernet = self._ethernet

    def _ethernet(self, dst, src, ethertype, p):
        self.seen.append(("out", ethertype))

    def _ip(self, src, dst, protocol, body):
        self.seen.append(("in", protocol))
        return True


class Fake:
    def __init__(self):
        self.m = self
        self.lan = Lan()


def packet(protocol, src, dst):
    return bytes([0x45]) + bytes(8) + bytes([protocol]) + bytes(10) + src.to_bytes(2, "big") + dst.to_bytes(2, "big")


def test_a_cut_drops_only_the_chosen_packets_until_it_heals(tool):
    d = Fake()
    heal = tool._cut(d, lambda protocol, ports: protocol == 6 and 8883 in ports)
    lan = d.lan
    lan.on_ethernet(b"", b"", 0x0800, packet(6, 50000, 8883))
    lan._ip(b"", b"", 6, packet(6, 8883, 50000)[20:])
    assert lan.seen == []
    lan.on_ethernet(b"", b"", 0x0800, packet(6, 50000, 80))
    lan.on_ethernet(b"", b"", 0x0806, b"")
    lan._ip(b"", b"", 17, packet(17, 53, 50000)[20:])
    assert lan.seen == [("out", 0x0800), ("out", 0x0806), ("in", 17)]
    heal()
    lan.on_ethernet(b"", b"", 0x0800, packet(6, 50000, 8883))
    assert len(lan.seen) == 4


def test_errors_are_counted_for_the_command_they_answer(tool):
    d = Fake()
    d.transcript = [(0, ">", b"AT+QICLOSE=1\r\n"), (0, "<", b"ERROR\r\n"), (0, ">", b"AT+QVERSION\r\n"),
                    (0, "<", b"+QVERSION:1\r\nOK\r\n"), (0, ">", b"AT+QIOPEN=0,\"UDP"), (0, ">", b" SERVICE\"\r\n"),
                    (0, "<", b"\r\nERROR\r\n")]
    assert tool.failed_commands(d) == {"+QICLOSE=": 1, "+QIOPEN=": 1}


def test_the_table_shows_gaps_and_errors_of_one_module_only(tool):
    results = [{"online": 14.7, "errors": {"+QICLOSE=": 2, "+QSTAST?": 1}, "requests": {"value": "44/45"}},
               {"online": None, "errors": {"+QSTAST?": 1}}]
    text = tool.render("x/B2500.bin", ["a/stock.rbl", "b/mine.rbl"], results, ["requests", "wifi_10s"])
    assert "| online after | 15 s | **never** |" in text
    assert "| MQTT requests answered | 44/45 | - |" in text
    assert "| the access point is gone for 10 s | - | - |" in text
    assert "`AT+QICLOSE=` (stock.rbl)" in text and "QSTAST" not in text


class Slow:
    """A device that answers every request ``delay`` seconds later."""

    def __init__(self, delay):
        self.time, self.delay, self.due, self.asked = 0.0, delay, [], []

    def mqtt_inject(self, topic, payload):
        self.asked.append(self.time)
        self.due.append(self.time + self.delay)
        return True

    def run(self, seconds, until=lambda: False):
        end = self.time + seconds
        while self.time < end - 1e-9 and not until():
            self.time += 0.05
            while self.due and self.due[0] <= self.time:
                self.device.published.append(self.due.pop(0))


def slow(tool, delay):
    d = tool.Device.__new__(tool.Device)
    d.e, d.published, d.topic, d.waited = Slow(delay), [], "x/ctrl", 0.0
    d.e.device = d
    return d


def test_only_an_answer_in_time_counts(tool):
    class args:
        requests = 14
    d = slow(tool, 0.3)
    r = tool.requests(d, args)
    assert r["value"] == "14/14, typically after 0.3 s"
    gaps = {round(b - a, 1) for a, b in zip(d.e.asked, d.e.asked[1:])}
    assert min(gaps) >= 1.4 and len(gaps) > 4               # staggered, not on the heels of the answer
    assert tool.requests(slow(tool, 2.5), args)["answered"] == 0


def test_an_answer_that_was_due_belongs_to_its_command(tool):
    d = slow(tool, 1)
    d.m = types.SimpleNamespace(transcript=[(0, ">", b"AT+QFOO=1\r\n"), (0.1, "<", b"ERROR\r\n")])
    assert tool.failed_commands(d) == {"+QFOO=": 1}


@pytest.mark.parametrize("lost, value", [(0, "30 answers, then 1 s"), (29, "1 answers, then 1 s")])
def test_a_burst_that_is_answered_is_not_a_slow_recovery(tool, lost, value):
    d = slow(tool, 0.6)
    d.m = types.SimpleNamespace(cfg=types.SimpleNamespace(mqtt_recv_gap_ms=200))
    d.e.machine = types.SimpleNamespace(reset_count=1)
    inject = d.e.mqtt_inject

    def burst(topic, payload):
        inject(topic, payload)
        if len(d.e.asked) <= 30:
            d.e.due[-1] = d.e.time + 0.6 * len(d.e.asked)
            if len(d.e.asked) > 30 - lost:
                d.e.due.pop()
        return True
    d.e.mqtt_inject = burst

    class args:
        patience = 60
    assert tool.fault(d, args, "many_messages")["value"] == value
