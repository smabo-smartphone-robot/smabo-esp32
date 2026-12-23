"""What a settings screen can set, as each driver tells it (config_schema.py)."""

import sys
import types

import config_schema
from config import Config

FILES = ["main.py", "motor_tb6612.py", "motor_example.py", "motor_mine.mpy", "servo_pca9685.py", "servo_bank.py",
         "servo_controller.py",
         "servo_example.py", "encoder_irq.py", "lidar_ld06.py", "sensor_example.py", "sensors.py"]


def cfg(tmp_path, settings=None):
    c = Config(str(tmp_path / "config.json"))
    c.update(settings or {})
    return c


def part(schema, name):
    return next(p for p in schema["parts"] if p["part"] == name)


def keys(p):
    return [s["key"] for s in p["settings"]]


def test_the_drivers_on_the_microcontroller_by_file_name():
    assert config_schema.available("motor", FILES) == ["example", "mine", "tb6612"]
    assert config_schema.available("lidar", FILES) == ["ld06"]
    assert config_schema.available("sensor", FILES) == ["example"]  # sensors.py is not a driver
    assert config_schema.available("servo", FILES) == ["example", "pca9685"]  # nor servo_bank.py


def test_smabo_parts_tell_their_settings(tmp_path):
    s = config_schema.schema(cfg(tmp_path), FILES)
    assert s["version"] == 1
    dc = part(s, "dc")
    assert (dc["driver"], dc["driver_key"], dc["kind"]) == ("tb6612", "dc.driver", "motor")
    assert keys(dc)[:2] == ["dc.pins.stby", "dc.pins.ain1"]
    assert {"key": "dc.pwm_freq", "type": "int", "min": 100, "max": 40000, "unit": "Hz",
            "help": "PWM frequency"} in dc["settings"]
    assert all(it["reboot"] for it in dc["settings"] if it["type"] == "pin")
    assert keys(part(s, "encoder")) == ["encoder.left.a", "encoder.left.b", "encoder.right.a", "encoder.right.b"]
    assert keys(part(s, "lidar")) == ["lidar.uart", "lidar.rx", "lidar.tx", "lidar.baud"]
    servos = part(s, "servos")
    assert "i2c.sda" in keys(servos)
    # a joint's own: in its entry, for every joint; "per" is not passed on
    assert "servos.joints.head_pan.channel" in keys(servos)
    assert "servos.joints.arm_joint_4.max_us" in keys(servos)
    assert not any("per" in it for it in servos["settings"])


def test_a_joint_with_its_own_driver_and_a_sensor_are_parts_of_their_own(tmp_path):
    c = cfg(tmp_path, {"servos": {"joints": {"head_pan": {"driver": "example", "pin": 13}}},
                       "sensors": {"front": {"driver": "example", "pin": 4}}})
    s = config_schema.schema(c, FILES)
    assert "servos.joints.head_pan.channel" not in keys(part(s, "servos"))
    own = part(s, "servos.joints.head_pan")
    assert (own["driver_key"], own["driver"]) == ("servos.joints.head_pan.driver", "example")
    assert keys(own) == ["servos.joints.head_pan.pin", "servos.joints.head_pan.min_us", "servos.joints.head_pan.max_us"]
    front = part(s, "sensors.front")
    assert (front["driver_key"], keys(front)) == ("sensors.front.driver", ["sensors.front.pin"])


def test_a_driver_that_tells_nothing_or_does_not_load(tmp_path, monkeypatch):
    m = types.ModuleType("motor_quiet")
    m.Motors = type("Motors", (), {})
    monkeypatch.setitem(sys.modules, "motor_quiet", m)
    s = config_schema.schema(cfg(tmp_path, {"dc": {"driver": "quiet"}, "lidar": {"driver": "gone"}}), FILES)
    assert part(s, "dc")["settings"] is None
    assert part(s, "lidar")["settings"] is None
    assert part(s, "lidar")["drivers"] == ["ld06"]


def test_odd_items_are_left_out_or_made_plain(tmp_path, monkeypatch):
    m = types.ModuleType("motor_odd")
    m.Motors = type("Motors", (), {"SETTINGS": [{"key": "dc.x", "type": "what"}, {"type": "int"}, "x", {"key": ""}]})
    monkeypatch.setitem(sys.modules, "motor_odd", m)
    s = config_schema.schema(cfg(tmp_path, {"dc": {"driver": "odd"}}), FILES)
    assert part(s, "dc")["settings"] == [{"key": "dc.x", "type": "str"}]


def test_every_driver_of_smabo_tells_well_formed_settings():
    import drivers
    for kind, name in [("motor", "tb6612"), ("motor", "example"), ("servo", "pca9685"), ("servo", "example"),
                       ("encoder", "irq"), ("encoder", "example"), ("lidar", "ld06"), ("lidar", "example"),
                       ("sensor", "example")]:
        items = drivers.load(kind, name).SETTINGS
        for it in items:
            assert it["type"] in ("int", "float", "str", "bool", "pin", "pins"), (kind, name, it)
            assert set(it) <= {"key", "type", "min", "max", "unit", "help", "reboot", "per"}, (kind, name, it)
