"""Pure helpers in robot.py: masked Wi-Fi passwords and reboot reasons."""

from config_rules import WIFI_PASSWORD_MASK, reboot_reasons as _reboot_reasons, drop_masked_wifi_password


def test_masked_password_is_dropped_and_other_wifi_keys_kept():
    patch = {"wifi": {"ssid": "home", "password": WIFI_PASSWORD_MASK}, "dc": {"max_linear": 0.2}}
    assert drop_masked_wifi_password(patch) == {"wifi": {"ssid": "home"}, "dc": {"max_linear": 0.2}}
    assert patch["wifi"]["password"] == WIFI_PASSWORD_MASK  # input untouched


def test_wifi_with_only_the_mask_disappears():
    assert drop_masked_wifi_password({"wifi": {"password": WIFI_PASSWORD_MASK}}) == {}


def test_a_real_password_goes_through():
    patch = {"wifi": {"password": "secret"}}
    assert drop_masked_wifi_password(patch) == patch


def test_reboot_reasons():
    assert _reboot_reasons({"dc": {"max_linear": 0.2}}) == []
    assert _reboot_reasons({"wifi": {}, "dc": {"pins": {}}, "encoder": {"left": {}, "x": 1}}) == [
        "wifi", "dc.pins", "encoder.left"]


# ---------------------------------------------------------------------------
# apply_modes: the drive restarts only when its mode changes
# ---------------------------------------------------------------------------
import asyncio  # noqa: E402
import json  # noqa: E402

from config import Config  # noqa: E402
from robot import Robot  # noqa: E402


class _FakeWs:
    def send(self, *_a, **_k):
        pass

    def broadcast(self, *_a, **_k):
        pass


def _robot(tmp_path):
    return Robot(Config(str(tmp_path / "config.json")), servos=None, ws=_FakeWs())


def test_toggling_the_lidar_keeps_the_drive_running(tmp_path):
    async def run():
        r = _robot(tmp_path)
        r.apply_modes({"encoder_drive": True})
        drive, wd, odom = r.drive, r._tasks["drive_wd"], r._tasks["odom"]
        r.drive.set_cmd_vel(0.1, 0.0)
        target = r.drive._target
        r.apply_modes({"encoder_drive": True, "servos": True})    # servos=None: servos skip
        assert r.drive is drive and r._tasks["drive_wd"] is wd and r._tasks["odom"] is odom
        assert r.drive._target == target                           # not stopped
        r.apply_modes({})
    asyncio.run(run())


def test_switching_drive_mode_restarts_the_drive(tmp_path):
    async def run():
        r = _robot(tmp_path)
        r.apply_modes({"encoder_drive": True})
        assert r.drive.closed_loop and "odom" in r._tasks
        r.apply_modes({"dc_drive": True})
        assert not r.drive.closed_loop and "odom" not in r._tasks and "drive_wd" in r._tasks
        r.apply_modes({})
        assert "drive_wd" not in r._tasks
        r.apply_modes({"encoder_drive": True, "dc_drive": True})  # encoder wins
        assert r.drive.closed_loop and "odom" in r._tasks
        r.apply_modes({})
    asyncio.run(run())


# ---------------------------------------------------------------------------
# GET /status: which parts answer
# ---------------------------------------------------------------------------
class _FakeServos:
    def __init__(self, answers):
        self.answers = answers

    def alive(self):
        return self.answers


def test_status_tells_missing_parts_from_unknown_ones(tmp_path):
    async def run():
        r = _robot(tmp_path)
        s = r.status_json()
        assert s["servo_driver"] is False                         # no PCA9685 at start-up
        assert s["lidar"] is None                                 # its mode is off
        assert s["encoders"] == {"left": None, "right": None}
        r.apply_modes({"encoder_drive": True, "lidar": True})
        r.encoders[0]._count = 5
        r.encoders[0].read_and_reset()
        s = r.status_json()
        assert s["lidar"] is False                                # on, but no packets
        assert s["encoders"] == {"left": True, "right": None}     # the right has not turned
        assert s["modes"]["encoder_drive"] is True
        r.servos = _FakeServos(True)
        assert r.status_json()["servo_driver"] is True
        r.servos = _FakeServos(False)                                   # unplugged while running
        assert r.status_json()["servo_driver"] is False
        r.apply_modes({})
    asyncio.run(run())


def test_status_over_http(tmp_path):
    from http_server import ConfigHTTPServer

    sent = []

    class _Writer:
        def write(self, data):
            sent.append(data)

        async def drain(self):
            pass

    async def run():
        await ConfigHTTPServer(_robot(tmp_path))._route(_Writer(), "GET", "/status?x=1", b"")
    asyncio.run(run())
    import json
    assert sent[0].startswith(b"HTTP/1.1 200")
    assert json.loads(sent[1])["servo_driver"] is False


def test_config_schema_over_http(tmp_path):
    from http_server import ConfigHTTPServer

    sent = []

    class _Writer:
        def write(self, data):
            sent.append(data)

        async def drain(self):
            pass

    async def run():
        await ConfigHTTPServer(_robot(tmp_path))._route(_Writer(), "GET", "/config/schema", b"")
    asyncio.run(run())
    import json
    assert sent[0].startswith(b"HTTP/1.1 200")
    parts = json.loads(sent[1])["parts"]
    assert [p["part"] for p in parts][:4] == ["dc", "encoder", "lidar", "servos"]
    assert "tb6612" in parts[0]["drivers"]


def test_http_lets_in_only_pages_of_the_local_network(tmp_path):
    from http_server import ConfigHTTPServer

    async def ask(headers):
        srv = await asyncio.start_server(ConfigHTTPServer(_robot(tmp_path))._handle, "127.0.0.1", 0)
        reader, writer = await asyncio.open_connection(*srv.sockets[0].getsockname())
        writer.write(("GET /status HTTP/1.1\r\n" + "".join(h + "\r\n" for h in headers) + "\r\n").encode())
        got = (await reader.read()).decode()
        writer.close()
        srv.close()
        return got

    async def run():
        assert "Access-Control" not in await ask(["Host: 192.168.1.8"])                # a program
        ok = await ask(["Host: 192.168.1.8", "Origin: http://localhost:5173"])
        assert ok.startswith("HTTP/1.1 200") and "Allow-Origin: http://localhost:5173\r\n" in ok
        for bad in (["Host: 192.168.1.8", "Origin: http://evil.example"],
                    ["Host: 192.168.1.8", "Origin: null"],
                    ["Host: evil.example"],):                                          # DNS rebinding
            got = await ask(bad)
            assert got.startswith("HTTP/1.1 403") and "Access-Control" not in got
    asyncio.run(run())


# ---------------------------------------------------------------------------
# connecting: who and what we are, without the Wi-Fi password
# ---------------------------------------------------------------------------
def test_on_connecting_it_says_who_and_what_it_is(tmp_path):
    class Ws:
        sent = []

        def broadcast(self, text, key=None, must=False):
            self.sent.append(json.loads(text))

    cfg = Config(str(tmp_path / "config.json"))
    cfg.update({"wifi": {"password": "secret"}, "modes": {"encoder_drive": True}})
    r = Robot(cfg, servos=None, ws=Ws())
    r.on_server_connect()
    said = {f["topic"]: f["msg"] for f in Ws.sent if f["op"] == "publish"}
    assert said["/hello"]["client"] == "smabo-mcu" and said["/hello"]["http_port"] == 80
    assert said["/mobile_robot_info"]["measured"] is True
    assert said["/joint_info"]["joints"] and said["/sensor_info"] == {"sensors": []}
    assert "secret" not in json.dumps(Ws.sent)
    assert "wifi" not in json.loads(said["/config"]["data"])


def test_cmd_vel_hands_the_sideways_speed_to_the_drive(tmp_path):
    async def run():
        r = _robot(tmp_path)
        r.apply_modes({"dc_drive": True})
        got = []
        r.drive.set_cmd_vel = lambda *a: got.append(a)
        r._on_publish("/cmd_vel", {"linear": {"x": 0.1, "y": 0.2}, "angular": {"z": 0.3}})
        assert got == [(0.1, 0.3, 0.2)]
        r.apply_modes({})
    asyncio.run(run())


# ---------------------------------------------------------------------------
# /emergency_stop
# ---------------------------------------------------------------------------
def test_the_emergency_stop_stops_the_wheels_and_takes_no_command_until_released(tmp_path):
    async def run():
        r = _robot(tmp_path)
        r.apply_modes({"dc_drive": True})
        r._on_publish("/cmd_vel", {"linear": {"x": 0.1}})
        assert any(w._dir for w in r.drive.wheels)
        r._on_publish("/emergency_stop", {"data": True})
        assert r.stopped and not any(w._dir for w in r.drive.wheels)
        r._on_publish("/cmd_vel", {"linear": {"x": 0.1}})
        assert not any(w._dir for w in r.drive.wheels)
        r._on_publish("/emergency_stop", {"data": False})
        r._on_publish("/cmd_vel", {"linear": {"x": 0.1}})
        assert any(w._dir for w in r.drive.wheels)
        r.apply_modes({})
    asyncio.run(run())
