"""odom.py and the wheel publisher: every base sends its own /odom."""

import asyncio
from math import pi

import pytest

from config import Config
from odom import Odometry, odom_msg
from wheel_publisher import WheelPublisher


def test_driving_straight_sideways_and_turning():
    o = Odometry()
    o.integrate(0.1, 0.0, 0.0, 1.0)
    assert (o.x, o.y) == pytest.approx((0.1, 0.0))
    o.integrate(0.0, 0.1, 0.0, 1.0)                 # sideways: left
    assert (o.x, o.y) == pytest.approx((0.1, 0.1))
    o.integrate(0.0, 0.0, pi / 2, 1.0)
    assert o.theta == pytest.approx(pi / 2)
    o.integrate(0.1, 0.0, 0.0, 1.0)                 # forward is now +y
    assert (o.x, o.y) == pytest.approx((0.1, 0.2))
    assert not o.integrate(1.0, 0.0, 0.0, 0.0)


def test_the_message_has_the_frames_and_the_sideways_speed():
    o = Odometry()
    o.theta = pi
    m = odom_msg({"odom_frame": "o", "base_frame": "b"}, o, 0.1, 0.2, 0.3, 2000)
    assert m["header"]["frame_id"] == "o" and m["child_frame_id"] == "b"
    assert m["twist"]["twist"]["linear"]["y"] == 0.2
    assert m["pose"]["pose"]["orientation"]["w"] == pytest.approx(0.0, abs=1e-9)
    assert len(m["pose"]["covariance"]) == 36


class _Enc:
    def __init__(self, counts):
        self.counts = counts

    def read_and_reset(self):
        return self.counts


class _Side:
    WHEELS = ("fl", "fr", "rl", "rr")
    LATERAL = True

    def body(self, speeds):
        fl, fr, rl, rr = speeds
        return ((fl + fr + rl + rr) / 4, 0.0, (-fl + fr + rl - rr) / 4)


def test_a_four_wheel_base_sends_its_own_odom(tmp_path):
    cfg = Config(str(tmp_path / "config.json"))
    cfg.update({"encoder": {"publish_rate": 100.0}})
    sent, measured = [], []
    pub = WheelPublisher(cfg, [_Enc(10)] * 4, _Side(), lambda *a: measured.append(a))
    assert not pub.two_wheels

    async def run():
        task = asyncio.ensure_future(pub.run(lambda t, m: sent.append((t, m))))
        await asyncio.sleep(0.05)
        task.cancel()
    asyncio.run(run())
    assert sent and {t for t, _ in sent} == {"/odom", "/joint_states"}
    assert len(measured[0]) == 5                    # four wheels and dt
    wheels = [m for t, m in sent if t == "/joint_states"][-1]
    assert wheels["name"] == ["fl_wheel_joint", "fr_wheel_joint", "rl_wheel_joint", "rr_wheel_joint"]
    assert [m for t, m in sent if t == "/odom"][-1]["pose"]["pose"]["position"]["x"] > 0


def test_a_left_and_a_right_wheel_send_odom_and_their_joint_states(tmp_path):
    import drive_diff
    cfg = Config(str(tmp_path / "config.json"))
    cfg.update({"encoder": {"publish_rate": 100.0}})
    sent = []
    # the right wheel turns, the left stands: forward and to the left
    pub = WheelPublisher(cfg, [_Enc(0), _Enc(10)], drive_diff.Kinematics(cfg))

    async def run():
        task = asyncio.ensure_future(pub.run(lambda t, m: sent.append((t, m))))
        await asyncio.sleep(0.05)
        task.cancel()
    asyncio.run(run())
    topics = [t for t, _ in sent]
    assert pub.two_wheels and topics[0] == "/odom" and set(topics) == {"/odom", "/joint_states"}
    odom = sent[-2][1] if topics[-1] == "/joint_states" else sent[-1][1]
    twist = odom["twist"]["twist"]
    wheels = [m for t, m in sent if t == "/joint_states"][-1]
    assert wheels["name"] == ["left_wheel_joint", "right_wheel_joint"]
    r = cfg.get("dc.wheel_radius")
    v_l, v_r = (w * r for w in wheels["velocity"])
    assert v_l == 0 and v_r > 0
    assert twist["linear"]["x"] == pytest.approx((v_l + v_r) / 2)
    assert twist["angular"]["z"] == pytest.approx((v_r - v_l) / cfg.get("dc.wheel_separation"))
    # the angle adds up the turns: the right wheel's is its speed times the time it ran
    assert wheels["position"][0] == 0 and wheels["position"][1] > 0
    assert pub.odom.x > 0 and pub.odom.theta > 0


def _cases():
    import json
    from pathlib import Path
    doc = json.loads((Path(__file__).parent / "odometry_cases.json").read_text())
    return doc["cases"]


@pytest.mark.parametrize("case", _cases(), ids=lambda c: c["name"])
def test_the_same_odom_as_the_server_and_smabo_ros(case):
    """odometry_cases.json (smabo-protocol): the server and smabo-ros integrate the same way."""
    mr = case["mobile_robot"]
    sep = mr.get("wheel_separation", 0.13)
    enc = {k: mr[k] for k in ("odom_frame", "base_frame", "covariance") if k in mr}
    odo = Odometry()
    for (v_l, v_r, dt), want in zip(case["steps"], case["expected"]):
        vx, wz = (v_l + v_r) / 2.0, (v_r - v_l) / sep
        moved = odo.integrate(vx, 0.0, wz, dt)
        if want is None:
            assert not moved
            continue
        assert (odo.x, odo.y, odo.theta) == pytest.approx((want["x"], want["y"], want["theta"]), abs=1e-12)
        m = odom_msg(enc, odo, vx, 0.0, wz, 0)
        assert m["header"]["frame_id"] == want["odom_frame"] and m["child_frame_id"] == want["base_frame"]
        assert m["twist"]["twist"]["linear"]["x"] == pytest.approx(want["vx"])
        assert m["twist"]["twist"]["angular"]["z"] == pytest.approx(want["wz"])
        assert m["pose"]["covariance"] == pytest.approx(want["pose_covariance"])
        assert m["twist"]["covariance"] == pytest.approx(want["twist_covariance"])
