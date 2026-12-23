"""The user's own distance sensors: sensor_<driver>.py + the settings → /range."""

import asyncio
import json
import sys
import types

import pytest

import drivers
import sensors
from config import Config
from robot import Robot


class _Ws:
    def __init__(self):
        self.frames = []

    def broadcast(self, text, key=None, must=False):
        self.frames.append(json.loads(text))

    def ranges(self):
        return [f["msg"] for f in self.frames if f.get("topic") == "/range"]

    def notices(self):
        return [f["message"] for f in self.frames if f["op"] == "notice"]


@pytest.fixture
def driver(monkeypatch):
    """Adds sensor_<name>.py with the given read()."""
    def add(name, read):
        made = []

        class Sensor:
            def __init__(self, spec):
                self.spec, self.closed = spec, False
                made.append(self)

            def deinit(self):
                self.closed = True
        Sensor.read = read
        module = types.ModuleType("sensor_" + name)
        module.Sensor = Sensor
        monkeypatch.setitem(sys.modules, "sensor_" + name, module)
        return made
    return add


def _robot(tmp_path, entries):
    ws = _Ws()
    robot = Robot(Config(str(tmp_path / "config.json")), servos=None, ws=ws)
    robot.cfg.update({"sensors": entries, "modes": {"servos": False}})
    return robot, ws


def test_one_file_and_a_setting_add_a_sensor(tmp_path, driver):
    made = driver("mine", lambda self: self.spec["fixed"])

    async def run():
        robot, ws = _robot(tmp_path, {
            "front": {"driver": "mine", "fixed": 0.4, "fov_deg": 180, "max_range": 1.5, "rate": 50},
            "off": {"driver": "mine", "fixed": 1, "enabled": False}})
        robot.start()
        await asyncio.sleep(0.07)
        msgs = ws.ranges()
        assert len(msgs) >= 2 and {m["header"]["frame_id"] for m in msgs} == {"front"}
        assert msgs[0]["range"] == 0.4 and msgs[0]["max_range"] == 1.5
        assert msgs[0]["field_of_view"] == pytest.approx(3.14159, abs=1e-3)
        assert robot.status_json()["sensors"] == {"front": True}
        # changed over REST: restarted with the new settings, the old one released
        robot.set_config({"sensors": {"front": {"fixed": 0.2}}})
        assert made[0].closed
        await asyncio.sleep(0.03)
        assert ws.ranges()[-1]["range"] == 0.2
        robot.set_config({"sensors": {"front": {"enabled": False}}})
        assert robot.status_json()["sensors"] == {}
        assert not [t for t in robot._tasks if t.startswith("range_")]
    asyncio.run(run())


def test_an_async_read_and_nothing_in_reach(tmp_path, driver):
    async def read(self):
        await asyncio.sleep(0)
        return None
    driver("slow", read)

    async def run():
        robot, ws = _robot(tmp_path, {"front": {"driver": "slow", "max_range": 1.2}})
        robot.start()
        await asyncio.sleep(0.03)
        assert ws.ranges()[0]["range"] is None      # nothing in reach
    asyncio.run(run())


def test_a_failing_sensor_is_silent_told_once_and_tried_again(tmp_path, driver, monkeypatch):
    monkeypatch.setattr(sensors, "_RETRY_S", 0.01)
    state = {"broken": True}

    def read(self):
        if state["broken"]:
            raise OSError("no answer")
        return 0.3
    driver("bad", read)
    driver("good", lambda self: 1.0)

    async def run():
        robot, ws = _robot(tmp_path, {"a": {"driver": "bad"}, "b": {"driver": "good"},
                                      "c": {"driver": "not_there"}})
        robot.start()
        await asyncio.sleep(0.06)
        assert {m["header"]["frame_id"] for m in ws.ranges()} == {"b"}
        assert len(ws.notices()) == 2
        assert robot.status_json()["sensors"] == {"a": False, "b": True, "c": False}
        state["broken"] = False
        await asyncio.sleep(0.05)
        assert robot.status_json()["sensors"]["a"] is True
    asyncio.run(run())


@pytest.mark.parametrize("name", [None, "", "../x", "a.b"])
def test_only_sensor_files_can_be_loaded(name):
    with pytest.raises(ValueError):
        drivers.load("sensor", name)


def test_the_template_works_as_a_bumper():
    s = drivers.load("sensor", "example")({"pin": 13})
    assert s.read() == 0           # the fake pin reads 0: pressed
    s._pin.value(1)
    assert s.read() is None


def test_a_sensor_with_units_sends_its_values(tmp_path, driver):
    made = driver("thermo", lambda self: {"temperature": 23.5, "humidity": 40, "bad": "x"})

    async def run():
        robot, ws = _robot(tmp_path, {"room": {"driver": "thermo", "rate": 50}})
        robot.cfg.update({"wifi": {"hostname": "my-mcu"}})
        sys.modules["sensor_thermo"].Sensor.UNITS = {"temperature": "C", "humidity": "%"}
        robot.start()
        await asyncio.sleep(0.03)
        vals = [f["msg"] for f in ws.frames if f.get("topic") == "/sensor_values"]
        assert not ws.ranges() and vals
        assert vals[0] == {"device": "my-mcu", "values": [
            {"name": "room/temperature", "value": 23.5, "unit": "C"},
            {"name": "room/humidity", "value": 40.0, "unit": "%"}]}
        assert made
    asyncio.run(run())


def test_value_sensors_are_not_in_sensor_info(driver):
    import server_link
    driver("thermo", lambda self: {})
    sys.modules["sensor_thermo"].Sensor.UNITS = {"t": "C"}
    driver("tof", lambda self: 1.0)
    cfg = {"sensors": {"room": {"driver": "thermo"}, "front": {"driver": "tof"}, "gone": {"driver": "nope"}}}
    assert server_link.value_sensors(cfg) == ["room"]


# -- batteries -----------------------------------------------------------------
def test_a_battery_is_told_by_its_location_and_a_broken_one_is_a_problem(tmp_path, monkeypatch):
    import batteries
    monkeypatch.setattr(batteries, "_RETRY_S", 0.01)
    state = {"volts": 7.2, "broken": False}

    class Battery:
        def __init__(self, spec):
            if state["broken"]:
                raise OSError("no adc")

        def read(self):
            return state["volts"]
    module = types.ModuleType("battery_fake")
    module.Battery = Battery
    monkeypatch.setitem(sys.modules, "battery_fake", module)

    async def run():
        ws = _Ws()
        robot = Robot(Config(str(tmp_path / "config.json")), servos=None, ws=ws)
        robot.cfg.update({"modes": {"servos": False},
                          "batteries": {"base": {"driver": "fake", "full": 8.4, "empty": 6.0, "rate": 50}}})
        robot.start()
        await asyncio.sleep(0.03)
        got = [f["msg"] for f in ws.frames if f.get("topic") == "/battery_state"]
        assert got[0]["location"] == "base" and got[0]["voltage"] == 7.2
        assert got[0]["percentage"] == pytest.approx(0.5)
        assert robot.status_json()["batteries"] == {"base": True}
        state["broken"] = True
        robot.set_config({"batteries": {"base": {"rate": 40}}})
        await asyncio.sleep(0.03)
        diags = [f["msg"]["status"][0] for f in ws.frames if f.get("topic") == "/diagnostics"]
        assert diags and diags[-1]["level"] == 2 and "battery base" in diags[-1]["name"]
        state["broken"] = False
        await asyncio.sleep(0.05)
        diags = [f["msg"]["status"][0] for f in ws.frames if f.get("topic") == "/diagnostics"]
        assert diags[-1]["level"] == 0
    asyncio.run(run())


def test_percentage_is_not_known_without_full_and_empty():
    import math

    import batteries
    msg = batteries.battery_msg("base", {}, 5.0, 1500)
    assert math.isnan(msg["percentage"]) and msg["header"]["stamp"] == {"sec": 1, "nanosec": 500000000}
