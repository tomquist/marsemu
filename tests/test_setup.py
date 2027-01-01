"""The commands a whole device is set up with (no firmware needed)."""
from types import SimpleNamespace

from marsemu.plant.venus3_cli import configure_self_consumption


def _device(answers_from: float, cls=SimpleNamespace, command="cd=2,", user=None):
    """A stand-in that answers commands from ``answers_from`` seconds on."""
    handlers, sent, jobs = {}, [], []

    def inject(topic, cmd):
        sent.append((sim.now, cmd))
        for fn in handlers.get("mqtt_message", []):
            fn(topic, cmd.encode())
        if sim.now >= answers_from:
            for fn in handlers.get("mqtt_publish", []):
                fn("dev", cmd.encode())
    sim = SimpleNamespace(now=0.0, tickers=[], after=lambda dt, fn: jobs.append((sim.now + dt, fn)))
    control = SimpleNamespace(on=lambda k, fn: handlers.setdefault(k, []).append(fn), mqtt_inject=inject, image=b"")
    device = cls.__new__(cls)
    device.control, device.sim = control, sim
    configure_self_consumption(device)
    for fn in handlers["mqtt_subscribe"]:
        fn("ctrl")
    if user:
        jobs.append((3.0, lambda: inject("ctrl", user)))
    while jobs and sim.now < 60:
        job = min(jobs, key=lambda j: j[0])
        jobs.remove(job)
        sim.now = job[0]
        job[1]()
    return [c for _, c in sent if c.startswith(command)]


def test_mode_is_sent_again_until_the_device_answers():
    """Venus control 147 and 148 lose the command that follows their
    subscription, and stayed in manual mode."""
    assert _device(0.0) == ["cd=2,md=0"]
    assert _device(5.0) == ["cd=2,md=0"] * 2
    assert _device(1e9) == ["cd=2,md=0"] * 4


def test_the_setup_does_not_undo_what_someone_chose_meanwhile():
    from marsemu.plant.jupiter import Jupiter
    assert _device(1e9, Jupiter, user="cd=2,md=0") == ["cd=2,md=1", "cd=2,md=0"]
    assert _device(1e9, Jupiter, user="cd=1") == ["cd=2,md=1"] * 4


def test_a_jupiter_gets_its_meter_until_it_answers():
    """The C Plus 143 loses a command that comes right after its meter poll, and never steered."""
    from marsemu.plant.jupiter import Jupiter
    meter = "cd=16,meter=3,mac=112233445566"
    assert _device(0.0, Jupiter, "cd=16,") == [meter]
    assert _device(5.0, Jupiter, "cd=16,") == [meter] * 2


def test_a_venus_ce_gets_its_mode_after_the_meter_until_it_answers():
    """Control 154 loses commands around its meter polls, and a meter command drops it back to manual mode."""
    from marsemu.plant.venusce import VenusCE
    meter, mode = "cd=18,meter=3,mac=112233445566", "cd=2,md=0"
    assert _device(0.0, VenusCE, "cd=") == [meter, mode]
    assert _device(3.0, VenusCE, "cd=") == [meter, meter, mode]
    assert _device(1e9, VenusCE, "cd=") == [meter] * 4 + [mode] * 4
    assert _device(1e9, VenusCE, "cd=", user="cd=2,md=1") == [meter, "cd=2,md=1"], "a mode chosen meanwhile counts"


def _b2500(answer, user=None, lost=lambda sent: False, profile="b2500-v3", v1=False):
    """Set up a stand-in B2500 whose status is ``answer(commands so far)``; the commands and messages.
    ``user(command, send)`` sees every command of the setup and may send its own."""
    from marsemu.plant.b2500 import B2500
    from marsemu.plant.cosim import CoSim
    sim, handlers, sent, said = CoSim(), {}, [], []

    def inject(topic, cmd):
        sent.append(cmd)
        if lost(sent):
            return
        handlers.get("mqtt_message", lambda *a: None)(topic, cmd.encode())
        if user and not topic == "user":
            user(cmd, lambda c, dt: sim.after(dt, lambda: inject("user", c)))
        if cmd == "cd=1":
            handlers["mqtt_publish"]("dev", answer(sent).encode())
    dev = B2500.__new__(B2500)
    dev.sim, dev.plant = sim, SimpleNamespace(v1=v1)
    dev.control = SimpleNamespace(image=b"meter=", profile=SimpleNamespace(name=profile), on=lambda k, fn: handlers.setdefault(k, fn), mqtt_inject=inject)
    configure_self_consumption(dev, say=said.append)
    handlers["mqtt_subscribe"]("ctrl")
    sim.run(300)
    return sent, said


def test_b2500_commands_are_sent_again_until_the_status_shows_them():
    sent, _ = _b2500(lambda s: "cs=0,md=1,c1=4" if s.count("cd=18,md=1") >= 3 else "cs=1,md=0,c1=0")
    assert sent.count("cd=3,md=0") == sent.count("cd=18,md=1") == 3
    sent, said = _b2500(lambda s: "cs=1,md=1,c1=4")             # still charges first
    assert sent.count("cd=3,md=0") == 6 and "did not take" in said[-1]


def test_b2500_commands_are_those_of_the_firmware_not_of_the_board():
    sent, _ = _b2500(lambda s: "cs=0,md=1,c1=4", v1=True)
    assert any(c.startswith("cd=27,") for c in sent) and "cd=4,md=3" not in sent
    assert _b2500(lambda s: "", profile="b2500-v1")[0] == ["cd=4,md=3"]


def test_a_failed_b2500_phase_detection_is_reported_and_started_again():
    sent, said = _b2500(lambda s: f"cs=0,md=1,c1={4 if 'cd=18,md=0' in s else 11}")
    assert sent.count("cd=18,md=0") == 1 and any("phase detection failed" in x for x in said)
    sent, said = _b2500(lambda s: "cs=0,md=1,c1=11")
    assert sent.count("cd=18,md=0") == 2 and "again: the outputs stay off" in said[-1]


def test_a_mode_chosen_during_the_restart_of_the_detection_counts():
    def user(cmd, send):
        if cmd == "cd=18,md=0":
            send(chosen, 3.0)
    for chosen, starts in (("cd=18,md=0,x=1", 1), ("cd=1", 2)):         # a mode; a mere status request
        sent, _ = _b2500(lambda s: f"cs=0,md={0 if chosen in s and starts == 1 else 1},c1="
                                   f"{4 if 'cd=18,md=0' in s else 11}", user)
        assert sent.count("cd=18,md=1") == starts and sent.count("cd=18,md=0") == 1


def test_a_mode_chosen_before_the_failure_is_noticed_counts():
    def user(cmd, send):
        if cmd == "cd=1" and not user.done:
            user.n += 1
            if user.n == 2:                                 # the first status of the watch, c1=11
                user.done = True
                send("cd=18,md=0,x=1", 3.0)
    user.n, user.done = 0, False
    sent, _ = _b2500(lambda s: "cs=0,md=1,c1=11", user)
    assert "cd=18,md=0,x=1" in sent and "cd=18,md=0" not in sent and sent.count("cd=18,md=1") == 1


def test_a_mode_chosen_while_the_setup_repeats_its_commands_counts():
    def user(cmd, send):
        if cmd == "cd=18,md=1" and not user.done:
            user.done = True
            send("cd=18,md=0", 1.0)
    user.done = False
    sent, said = _b2500(lambda s: "cs=1,md=0", user)
    assert sent.count("cd=18,md=1") == sent.count("cd=3,md=0") == 1 and "someone else" in said[-1]


def test_the_meter_command_does_not_reset_a_mode_chosen_just_before():
    def user(cmd, send):
        if cmd == "cd=3,md=0":
            send("cd=18,md=1", 1.0)
    sent, _ = _b2500(lambda s: "cs=1,md=0", user)
    assert sent == ["cd=3,md=0", "cd=18,md=1", "cd=1"]


def test_a_lost_command_of_the_setup_does_not_hide_the_same_one_of_the_user():
    def user(cmd, send):
        if cmd == "cd=1" and not user.sent:
            user.sent = True
            send("cd=18,md=0", 59.0)                        # soon after the setup's own, which got lost
    user.sent = False
    sent, _ = _b2500(lambda s: "cs=0,md=1,c1=11", user, lambda s: s[-1] == "cd=18,md=0" and s.count(s[-1]) == 1)
    assert sent.count("cd=18,md=0") == 2 and sent.count("cd=18,md=1") == 1


def test_a_b2500_without_a_detection_state_is_left_alone():
    sent, _ = _b2500(lambda s: "cs=0,md=1")
    assert "cd=18,md=0" not in sent and sent.count("cd=1") <= 16


def test_latency_varies_only_with_a_seed():
    from marsemu.core.machine import Machine
    from marsemu.fc41d.module import Fc41d, Fc41dConfig
    from marsemu.fc41d.net import Network
    from marsemu.periph import n32g45x
    m = Machine()
    n32g45x.build(m)

    def trips(seed):
        f = Fc41d(m, Network(), Fc41dConfig(latency_seed=seed))
        return [f.round_trip_ms(300) for _ in range(5)]
    assert trips(None) == [300] * 5
    assert trips(1) == trips(1) != trips(2) and all(90 <= t <= 1200 for t in trips(1))


def test_a_lost_meter_command_is_sent_again():
    sent, _ = _b2500(lambda s: f"cs=0,md=1,ct_t={3 if s.count('cd=27,meter=3,mac=112233445566') > 1 else 7},c1=4")
    assert sent.count("cd=27,meter=3,mac=112233445566") == 2


def test_a_mode_someone_else_chose_is_left_alone():
    def answer(s):
        answer.n += 1
        return "cs=0,md=1,c1=8" if answer.n < 3 else "cs=0,md=0,c1=11"
    answer.n = 0
    sent, _ = _b2500(answer)
    assert "cd=18,md=0" not in sent and sent.count("cd=18,md=1") == 1


def _module():
    from marsemu.core.machine import Machine
    from marsemu.fc41d.module import Fc41d, Fc41dConfig
    from marsemu.fc41d.net import Network
    from marsemu.periph import n32g45x
    m = Machine()
    n32g45x.build(m)
    f, out = Fc41d(m, Network(), Fc41dConfig()), []
    f.attach(SimpleNamespace(inject=lambda d: out.append((m.clock.ms, bytes(d)))))
    f.powered = True

    def wait(ms):
        m.clock.advance(m.clock.ms_to_cycles(ms))
        m.clock.run_due()
    return f, out, wait


def test_the_module_answers_a_publish_slowly_and_everything_else_after_it():
    from marsemu.fc41d.module import Socket
    f, out, wait = _module()
    f.sockets[1] = Socket(1, "UDP SERVICE", "", 0, 5, 1)
    with f._answering("QMTPUB"):
        f.ok()
    f.command("AT+QVERSION")
    f.socket_received(1, b"data", ("192.168.1.2", 5))
    f.socket_closed(1)
    for _ in range(400):
        wait(0.5)
    text = [d for _, d in out]
    assert abs(out[0][0] - 36) < 1 and text[0] == b"OK\r\n"
    assert b"+QVERSION" in text[1] and text[2] == b"OK\r\n" and b'"recv"' in text[3] and b'"closed"' in text[4]
    assert out[3][0] - out[2][0] >= 6


def test_a_lost_command_is_reported_even_without_a_listener(caplog):
    """marsemu repeats what a user would have to repeat, but the firmware did lose it."""
    _device(5.0)
    assert [r.levelname for r in caplog.records] == ["WARNING"] and "'cd=2,md=0'; sending it again" in caplog.text
    caplog.clear()
    _device(1e9)
    assert len(caplog.records) == 4 and "it may not be set up" in caplog.records[-1].message
    caplog.clear()
    _device(0.0)
    assert not caplog.records


def test_repeated_b2500_commands_are_reported_with_what_the_status_shows():
    _, said = _b2500(lambda s: "cs=0,md=1,ct_t=3,c1=4" if s.count("cd=18,md=1") >= 2 else "cs=1,md=0")
    assert sum("sending the commands again" in x for x in said) == 1 and any("md=0, cs=1" in x for x in said)


def test_made_up_factory_data_is_logged_once(caplog):
    import logging
    from marsemu.plant.cosim import CoSim
    from marsemu.plant.battery import LfpPack
    from marsemu.plant.venusa import AMppt
    caplog.set_level(logging.INFO, "marsemu.setup")
    AMppt(CoSim(), LfpPack())
    assert len(caplog.records) == 1 and "reference voltage is a constant" in caplog.text
