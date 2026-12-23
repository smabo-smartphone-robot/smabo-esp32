"""Joint angles → pulses: servo_controller.py on top of servo_pca9685.py."""

import pytest

import servo_pca9685
from conftest import defaults_at
from servo_controller import JointGroup
from servo_pca9685 import Servos


class Cfg:
    def get(self, path, default=None):
        return defaults_at(path, default)


def spec(**over):
    s = {"channel": 2, "min_angle": -90, "max_angle": 90, "min_us": 500, "max_us": 2500,
         "init_angle": 0, "max_speed": 0, "invert": False, "enabled": True}
    s.update(over)
    return s


def pulse_us(servos, channel):
    """The last pulse sent to a channel; None = output cut."""
    reg = 0x06 + 4 * channel
    data = [d for _, d in servos.pca.i2c.writes if d[0] == reg][-1]
    off = data[3] | data[4] << 8
    return None if off & 0x1000 else off / 4096 * 20000


@pytest.mark.parametrize("angle,us", [(-90, 500), (0, 1500), (45, 2000), (90, 2500), (200, 2500)])
def test_angle_becomes_a_pulse_within_the_limits(angle, us):
    servos = Servos(Cfg())
    JointGroup(servos, {"j": spec()}).set_angle_deg("j", angle)
    assert pulse_us(servos, 2) == pytest.approx(us, abs=3)


def test_invert_mirrors_the_servo_but_not_the_reported_angle():
    servos = Servos(Cfg())
    group = JointGroup(servos, {"j": spec(invert=True)})
    group.set_angle_deg("j", 45)
    assert pulse_us(servos, 2) == pytest.approx(1000, abs=3)
    assert group.get_state()["j"] == pytest.approx(0.785, abs=1e-3)


def test_a_disabled_joint_is_let_go_and_ignores_commands():
    servos = Servos(Cfg())
    JointGroup(servos, {"j": spec(enabled=False)}).set_angle_deg("j", 45)
    assert pulse_us(servos, 2) is None


def test_the_joint_group_needs_only_write_and_off():
    """What another servo driver has to offer."""
    calls = []

    class Mine:
        def write(self, spec, angle):
            calls.append((spec["id"], angle))

        def off(self, spec):
            calls.append((spec["id"], None))

    group = JointGroup(Mine(), {"a": spec(id=7), "b": spec(id=8, enabled=False)})
    group.set_angle_deg("a", 120)
    assert calls == [(7, 0.0), (8, None), (7, 90)]


def test_a_missing_board_is_an_error_at_start_and_not_alive_later(monkeypatch):
    servos = Servos(Cfg())
    assert servos.alive() is True
    servos.pca.i2c.missing = True
    assert servos.alive() is False

    class NoBoard(servo_pca9685.I2C):
        def __init__(self, *a, **k):
            super().__init__()
            self.missing = True

    monkeypatch.setattr(servo_pca9685, "I2C", NoBoard)
    with pytest.raises(OSError):
        Servos(Cfg())


class _Rec:
    def __init__(self):
        self.calls = []

    def write(self, spec, angle):
        self.calls.append((spec["channel"], angle))

    def off(self, spec):
        self.calls.append((spec["channel"], None))


def test_a_velocity_joint_turns_at_the_speed_it_is_told_and_stops_on_its_own(monkeypatch):
    import servo_controller
    now = [0]
    monkeypatch.setattr(servo_controller, "_ticks_ms", lambda: now[0])
    rec = _Rec()
    group = JointGroup(rec, {"arm": spec(channel=1), "wheel": spec(channel=5, mode="velocity", max_speed=180)})
    assert "wheel" in group.spinners and "wheel" not in group.joints
    assert rec.calls[-1] == (5, 0.0)                      # starts stopped: the middle of the range
    group.set_velocity("wheel", 3.14159265 / 2)           # half of 180 deg/s
    assert rec.calls[-1] == (5, pytest.approx(45.0))
    group.set_velocity("wheel", -10)                      # beyond full speed
    assert rec.calls[-1] == (5, -90.0)
    now[0] = 400
    group._stop_idle_spinners(now[0])
    assert rec.calls[-1] == (5, -90.0)
    now[0] = 600                                          # no command for 0.5 s
    group._stop_idle_spinners(now[0])
    assert rec.calls[-1] == (5, 0.0)
    assert "wheel" not in group.get_state()


def test_hold_freezes_the_joints_until_released():
    rec = _Rec()
    group = JointGroup(rec, {"arm": spec(channel=1, max_speed=90), "wheel": spec(channel=5, mode="velocity")})
    group.set_velocity("wheel", 1.0)
    group.load_trajectory(["arm"], [{"positions": [1.0]}])
    group.hold()
    assert rec.calls[-1] == (5, 0.0) and group._traj_queue == []
    n = len(rec.calls)
    group.set_angle_deg("arm", 50)
    group.set_velocity("wheel", 1.0)
    group.load_trajectory(["arm"], [{"positions": [1.0]}])
    assert len(rec.calls) == n and group._traj_queue == []
    group.release()
    group.set_angle_deg("arm", 50)
    assert group._target["arm"] == 50
