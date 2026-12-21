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
