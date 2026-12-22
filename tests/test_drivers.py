"""Parts of the user's own: a driver file and its name in the settings."""

import asyncio
import json
import math
import sys
import time
import types

import pytest

import drivers
from config import Config
from robot import Robot
from config_rules import reboot_reasons as _reboot_reasons
from servo_bank import ServoBank


class _Ws:
    def __init__(self):
        self.frames = []

    def broadcast(self, text, key=None, must=False):
        self.frames.append(json.loads(text if isinstance(text, str) else b"".join(text)))

    def notices(self):
        return [f["message"] for f in self.frames if f["op"] == "notice"]

    def last(self, topic):
        return [f["msg"] for f in self.frames if f["op"] == "publish" and f["topic"] == topic][-1]


@pytest.fixture
def add(monkeypatch):
    def add(module, cls, obj):
        m = types.ModuleType(module)
        setattr(m, cls, obj)
        monkeypatch.setitem(sys.modules, module, m)
    return add


def robot_with(tmp_path, settings, bank=True):
    cfg = Config(str(tmp_path / "config.json"))
    cfg.update(settings)
    ws = _Ws()
    return Robot(cfg, ServoBank(cfg) if bank else None, ws), ws


@pytest.mark.parametrize("name", ["", None, "../x", "a.b", "a b", 3, ["x"]])
def test_only_driver_files_can_be_loaded(name):
    for kind in ("motor", "servo", "encoder", "lidar", "sensor"):
        with pytest.raises(ValueError):
            drivers.load(kind, name)


def test_the_parts_of_smabo_are_the_defaults():
    from config import DEFAULTS
    assert drivers.load("motor", DEFAULTS["dc"]["driver"]).__name__ == "Motors"
    assert drivers.load("servo", DEFAULTS["servos"]["driver"]).__name__ == "Servos"
    assert drivers.load("encoder", DEFAULTS["encoder"]["driver"]).__name__ == "Encoder"
    assert drivers.load("lidar", DEFAULTS["lidar"]["driver"]).__name__ == "Ld06"


# -- servos -------------------------------------------------------------------
class Bus:
    """A bus servo that tells its angle."""
    at = {7: 20.0}
    dead = False

    def __init__(self, cfg):
        self.sent = []

    def write(self, spec, angle):
        if self.dead:
            raise OSError("bus")
        self.sent.append((spec["id"], angle))

    def off(self, spec):
        self.sent.append((spec["id"], None))

    def read(self, spec):
        if self.dead:
            raise OSError("bus")
        return self.at[spec["id"]]


def joint(**over):
    return dict({"min_angle": -90, "max_angle": 90, "init_angle": 0, "max_speed": 0, "enabled": True}, **over)


MIXED = {"modes": {"servos": True}, "servos": {"joints": {"lift": joint(driver="bus", id=7, invert=True)}}}


def test_kinds_of_servos_can_be_mixed_and_one_tells_its_angle(tmp_path, add, monkeypatch):
    add("servo_bus", "Servos", Bus)
    monkeypatch.setattr(Bus, "dead", False)

    async def run():
        r, ws = robot_with(tmp_path, MIXED)
        r.on_server_connect()
        sent = json.loads(ws.last("/config")["data"])["servos"]["joints"]
        assert sent["lift"]["reads_position"] is True and "reads_position" not in sent["head_pan"]
        assert "reads_position" not in r.config_json()["servos"]["joints"]["lift"]    # not a setting
        r.enable_servos(True)
        bus = r.servos._drivers["bus"]
        assert bus.sent == [(7, 20.0)]                     # holds where it is, does not jump
        r.servo_group.set_angle_deg("lift", 45)
        r.servo_group.set_angle_deg("head_pan", 45)
        assert bus.sent[-1] == (7, -45)
        state = r.servo_group.get_state()
        assert math.degrees(state["lift"]) == pytest.approx(-20)        # measured, invert undone
        assert "head_pan" in state
        monkeypatch.setattr(Bus, "dead", True)
        assert "lift" not in r.servo_group.get_state()                  # never the told angle
        assert "head_pan" in r.servo_group.get_state()
        assert len([n for n in ws.notices() if "servo bus" in n]) == 1  # told once
        monkeypatch.setattr(Bus, "dead", False)
        assert "lift" in r.servo_group.get_state() and r._problems == {}
        r.enable_servos(False)
    asyncio.run(run())


def test_a_servo_driver_that_does_not_start_leaves_out_its_joints_only(tmp_path, add):
    def broken(cfg):
        raise RuntimeError("no bus")
    add("servo_bus", "Servos", broken)

    async def run():
        r, ws = robot_with(tmp_path, MIXED)
        r.on_server_connect()                              # told also to who connects later
        assert any("servo bus does not work" in n for n in ws.notices())
        r.enable_servos(True)
        assert "lift" not in r.servo_group.joints and "head_pan" in r.servo_group.joints
        assert r.status_json()["servo_driver"] is False
        r.enable_servos(False)
    asyncio.run(run())


def test_a_missing_pca9685_is_not_a_notice(tmp_path, monkeypatch):
    """Many robots have no servos."""
    import servo_pca9685

    def no_board(*a, **k):
        raise OSError(19)
    monkeypatch.setattr(servo_pca9685, "PCA9685", no_board)

    async def run():
        r, ws = robot_with(tmp_path, {"modes": {"servos": True}})
        r.on_server_connect()
        r.enable_servos(True)
        assert ws.notices() == [] and r.servo_group is None
    asyncio.run(run())


# -- motors and encoders --------------------------------------------------------
class Wheel:
    def __init__(self):
        self.duty, self.dead = 0, False

    def drive(self, duty):
        if self.dead:
            raise OSError("motor")
        self.duty = duty

    def stop(self, brake=False):
        self.duty = 0


class MyMotors:
    def __init__(self, dc):
        self.left, self.right = Wheel(), Wheel()


def test_motors_of_the_users_own_stop_together(tmp_path, add):
    add("motor_mine", "Motors", MyMotors)

    async def run():
        r, ws = robot_with(tmp_path, {"dc": {"driver": "mine"}}, bank=False)
        r.apply_modes({"dc_drive": True})
        left, right = r.drive.left.hw, r.drive.right.hw
        r.drive.set_cmd_vel(0.1, 0)
        assert left.duty > 0 and right.duty > 0
        left.dead = True
        for _ in range(3):
            r.drive.set_cmd_vel(0.1, 0)
            assert right.duty == 0                         # not round on one wheel
        assert len([n for n in ws.notices() if "motor driver" in n]) == 1
        left.dead = False
        r.drive.set_cmd_vel(0.1, 0)
        assert right.duty > 0 and r._problems == {}
        r.apply_modes({})
    asyncio.run(run())


@pytest.mark.parametrize("settings", [{"dc": {"driver": "nothere"}}, {"encoder": {"driver": "nothere"}}])
def test_a_missing_driver_stops_only_the_driving(tmp_path, settings):
    async def run():
        r, ws = robot_with(tmp_path, settings)
        r.cfg.update({"modes": {"encoder_drive": True, "servos": True, "lidar": True}})
        r.start()
        assert r.drive is None and "odom" not in r._tasks and "drive_wd" not in r._tasks
        assert r.servo_group is not None and r.lidar is not None
        assert any("does not work" in n for n in ws.notices())
        r.on_message(json.dumps({"op": "publish", "topic": "/cmd_vel", "msg": {}}))
        r.apply_modes({})
    asyncio.run(run())


def test_no_driving_under_speed_control_without_the_encoders(tmp_path, add):
    class Enc:
        dead = False

        def __init__(self, spec):
            pass

        def read_and_reset(self):
            if Enc.dead:
                raise OSError("encoder")
            return 0
    add("encoder_mine", "Encoder", Enc)
    add("motor_mine", "Motors", MyMotors)

    async def run():
        r, ws = robot_with(tmp_path, {"dc": {"driver": "mine"},
                                      "encoder": {"driver": "mine", "publish_rate": 200}}, bank=False)
        r.apply_modes({"encoder_drive": True})
        assert r.status_json()["encoders"] == {"left": None, "right": None}
        r.drive.set_cmd_vel(0.1, 0)
        await asyncio.sleep(0.05)
        assert r.drive.left.hw.duty > 0
        Enc.dead = True
        await asyncio.sleep(0.05)
        assert r.drive.left.hw.duty == 0
        r.drive.set_cmd_vel(0.1, 0)
        assert r.drive.left.hw.duty == 0
        n = len(ws.frames)
        await asyncio.sleep(0.05)
        assert len(ws.frames) == n                         # no "stands still" either
        Enc.dead = False
        await asyncio.sleep(0.05)
        r.drive.set_cmd_vel(0.1, 0)
        assert r.drive.left.hw.duty > 0
        r.apply_modes({})
    asyncio.run(run())


# -- lidar ----------------------------------------------------------------------
def test_a_lidar_that_fails_is_started_again(tmp_path, add, monkeypatch):
    made = []

    class Mine:
        def __init__(self, cfg):
            made.append(self)

        async def run(self, publish):
            publish("/scan", {"n": len(made)})
            raise OSError("lidar")

        def alive(self):
            return True
    add("lidar_mine", "Lidar", Mine)
    real = asyncio.sleep
    monkeypatch.setattr("robot.asyncio.sleep", lambda s: real(0.001))

    async def run():
        r, ws = robot_with(tmp_path, {"lidar": {"driver": "mine"}, "modes": {"lidar": True}}, bank=False)
        r.enable_lidar(True)
        await real(0.05)
        assert len(made) > 1
        assert len([n for n in ws.notices() if "lidar driver" in n]) == 1
        r.enable_lidar(False)
    asyncio.run(run())


# -- settings ---------------------------------------------------------------------
def test_a_new_driver_needs_a_reboot_the_same_one_does_not():
    from config import DEFAULTS
    r = lambda patch: _reboot_reasons(patch, DEFAULTS)  # noqa: E731
    assert r({"dc": {"driver": "tb6612"}, "servos": {"driver": "pca9685"}, "encoder": {"driver": "irq"}}) == []
    assert r({"dc": {"driver": "x"}}) == ["dc.driver"]
    assert r({"encoder": {"driver": "x"}}) == ["encoder.driver"]
    assert r({"servos": {"driver": "x"}}) == ["servos.driver"]
    assert r({"servos": {"joints": {"head_pan": {"driver": "x"}}}}) == ["servos.joints.driver"]
    assert r({"servos": {"joints": {"head_pan": {"max_speed": 3}}}}) == []


# -- the templates work as they are --------------------------------------------------
def test_motor_template():
    from motor_example import Motors
    m = Motors({"left_pins": [1, 2], "right_pins": [3, 4], "pwm_freq": 1000})
    m.left.drive(0.5)
    m.right.drive(-1)
    assert (m.left._a.duty(), m.left._b.duty()) == (511, 0)
    assert (m.right._a.duty(), m.right._b.duty()) == (0, 1023)
    m.left.stop(True)
    assert (m.left._a.duty(), m.left._b.duty()) == (1023, 1023)


def test_servo_template(tmp_path):
    from servo_example import Servos
    s = Servos(None)
    spec = joint(pin=13, min_us=500, max_us=2500)
    s.off(spec)
    s.write(spec, 0)
    assert s._pwm[13].duty_u16() == pytest.approx(65535 * 1500 / 20000, abs=1)
    s.off(spec)
    assert s._pwm[13].duty_u16() == 0
    assert not hasattr(s, "read")                           # it cannot tell its angle


def test_encoder_template():
    from encoder_example import Encoder
    e = Encoder({"pulse": 1, "dir": 2})
    e._dir.value(1)
    e._on_pulse(None)
    e._on_pulse(None)
    assert e.read_and_reset() == 2 and e.read_and_reset() == 0 and e.moved
    e._dir.value(0)
    e._on_pulse(None)
    assert e.read_and_reset() == -1


def test_lidar_template(tmp_path, monkeypatch):
    import lidar_example
    ms = lambda: int(time.monotonic() * 1000)  # noqa: E731
    monkeypatch.setattr(lidar_example, "time", types.SimpleNamespace(
        ticks_ms=ms, ticks_diff=lambda a, b: a - b))
    monkeypatch.setattr(asyncio, "sleep_ms", lambda n: asyncio.sleep(0.005), raising=False)
    sent = []

    async def run():
        lidar = lidar_example.Lidar(Config(str(tmp_path / "c.json")))
        assert lidar.alive() is False
        task = asyncio.create_task(lidar.run(lambda t, m: sent.append((t, m))))
        await asyncio.sleep(0.05)
        task.cancel()
        assert lidar.alive() is True
    asyncio.run(run())
    topic, msg = sent[0]
    assert topic == "/scan" and len(msg["ranges"]) == 180 and msg["range_max"] == 12.0
