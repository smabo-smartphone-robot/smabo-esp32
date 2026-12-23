"""What the robot says of itself for given settings (robot_info.py)."""

import copy
import json
from math import pi

import pytest

from config import DEFAULTS
from robot_info import joint_info, mobile_robot_info, robot_info, sensor_info


def test_joints_in_rad_with_only_what_moving_one_needs():
    got = joint_info({"modes": {"servos": True}, "servos": {"joints": {
        "neck": {"channel": 3, "min_us": 500, "min_angle": -45, "max_angle": 45, "init_angle": 10,
                 "max_speed": 120, "last_angle": 5},
        "spare": {"max_speed": 0, "enabled": False},
        "bus": {"driver": "bus", "id": 7, "reads_position": True}}}})
    assert got["enabled"] is True and "arms" not in got
    neck, spare, bus = got["joints"]
    assert neck == {"name": "neck", "type": "revolute", "min": pytest.approx(-pi / 4), "max": pytest.approx(pi / 4),
                    "has_home": True, "home": pytest.approx(pi / 18), "has_last": True, "last": pytest.approx(pi / 36),
                    "max_speed": pytest.approx(2 * pi / 3), "enabled": True, "reads_position": False}
    assert spare == {"name": "spare", "type": "revolute", "min": pytest.approx(-pi / 2), "max": pytest.approx(pi / 2),
                     "enabled": False, "reads_position": False}
    assert bus["reads_position"] is True
    assert joint_info({}) == {"enabled": False, "joints": []}


def test_the_arm_is_told_while_all_its_joints_are_there():
    cfg = copy.deepcopy(DEFAULTS)
    arm, = joint_info(cfg)["arms"]
    assert [s.get("joint") for s in arm["steps"]] == ["arm_joint_1", "arm_joint_2", "arm_joint_3", None]
    del cfg["servos"]["joints"]["arm_joint_2"]
    assert "arms" not in joint_info(cfg)


def test_driving():
    cfg = {"modes": {"encoder_drive": True, "dc_drive": False},
           "dc": {"pins": {"pwma": 32}, "max_linear": 0.3, "max_angular": 1.5, "wheel_separation": 0.2, "wheel_radius": 0},
           "encoder": {"cpr": 8, "odom_frame": "odom", "base_frame": "base_link", "covariance": {"pose_xx": 0.01}},
           "body": {"front": 0.1, "back": 0.1, "left": 0.1, "right": 0.1}}
    assert mobile_robot_info(cfg) == {
        "enabled": True, "measured": True, "wheel_joints": ["left_wheel_joint", "right_wheel_joint"],
        "max_linear": 0.3, "max_angular": 1.5, "wheel_separation": 0.2,
        "odom_frame": "odom", "base_frame": "base_link", "covariance": {"pose_xx": 0.01},
        "front": 0.1, "back": 0.1, "left": 0.1, "right": 0.1}
    assert mobile_robot_info(cfg, wheels=("fl", "fr"))["wheel_joints"] == ["fl_wheel_joint", "fr_wheel_joint"]
    assert mobile_robot_info({"modes": {"dc_drive": True}}) == {"enabled": True, "measured": False}
    assert mobile_robot_info({}) == {"enabled": False, "measured": False}


def test_where_the_sensors_sit():
    got = sensor_info({"modes": {"lidar": True}, "lidar": {"frame_id": "laser"}, "sensors": {
        "front": {"driver": "tof", "x": 0.07, "yaw_deg": 90}, "off": {"driver": "tof", "enabled": False}, "bad": 3}})
    assert got["sensors"] == [{"name": "laser", "x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0, "pitch": 0.0},
                              {"name": "front", "x": 0.07, "y": 0.0, "z": 0.0, "yaw": pytest.approx(pi / 2),
                               "pitch": 0.0}]
    assert sensor_info({}) == {"sensors": []}


def test_each_message_stays_small():
    """They go out as one frame each; the classic ESP32 has little memory."""
    for topic, msg in robot_info(DEFAULTS):
        assert len(json.dumps(msg)) < 2500, topic


def test_max_lateral_only_for_a_drive_that_moves_sideways():
    cfg = {"modes": {"dc_drive": True}, "dc": {"max_lateral": 0.2}}
    assert "max_lateral" not in mobile_robot_info(cfg)
    assert mobile_robot_info(cfg, lateral=True)["max_lateral"] == 0.2
    assert "max_lateral" not in mobile_robot_info({"modes": {"dc_drive": True}, "dc": {"max_lateral": 0}}, lateral=True)


def test_height_and_tilt_and_the_sensors_that_are_not_distance():
    cfg = {"sensors": {"floor": {"driver": "tof", "z": 0.05, "pitch_deg": 30},
                       "room": {"driver": "thermo"}}}
    got = sensor_info(cfg, not_distance=("room",))["sensors"]
    assert [s["name"] for s in got] == ["floor"]
    assert got[0]["z"] == 0.05 and got[0]["pitch"] == pytest.approx(pi / 6)


def test_a_car_like_base_tells_its_turning_radius():
    assert "min_turning_radius" not in mobile_robot_info({"dc": {"min_turning_radius": 0.0}})
    assert mobile_robot_info({"dc": {"min_turning_radius": 0.4}})["min_turning_radius"] == 0.4


def test_a_velocity_joint_turns_round_and_round():
    j = joint_info({"servos": {"joints": {"spin": {"mode": "velocity", "max_speed": 180, "min_angle": -90}}}})
    assert j["joints"] == [{"name": "spin", "type": "continuous", "command": "velocity",
                            "enabled": True, "max_speed": pytest.approx(pi)}]
