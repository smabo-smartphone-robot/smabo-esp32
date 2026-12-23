"""Wheel publisher.

Reads encoder deltas at the configured rate, integrates the body speed and
publishes /odom (odom.py): the pose stays right over a reconnect, which a pose
worked out elsewhere from the samples that got through would not. The wheels
go on /joint_states too, as ROS 2's joint_state_broadcaster sends them: each
``<wheel>_wheel_joint`` (robot_info.wheel_joint) with its angle (rad, counted
from boot) and speed (rad/s), for smabo-web's wheel display, the URDF and a
ROS host that integrates itself. A base that is not a left and a right wheel
(``dc.drive``) gets its body speed from the kinematics' ``body()``.
"""

import math

from compat import asyncio, ticks_ms as _ticks_ms, ticks_diff as _ticks_diff
from odom import Odometry, odom_msg
from robot_info import wheel_joint



def trimmed(v_l, v_r, trim):
    """Measured wheel speeds with ``dc.trim`` applied (see config.py).

    trim > 0 (the robot drifts right): the left wheel goes further per encoder
    count than the right one, so its speed reads higher and the right one's
    lower. Speed control then slows the left wheel and speeds up the right.
    """
    return v_l * (1.0 + trim), v_r * (1.0 - trim)


class WheelPublisher:
    """Reads encoders and publishes /odom and the wheels' /joint_states (see above)."""

    def __init__(self, cfg, encoders, kin=None, on_measure=None, on_read=None):
        """``encoders``: one per wheel of the kinematics ``kin`` (in the order
        of its ``WHEELS``); without ``kin``, a left and a right wheel.
        ``on_measure(*speeds, dt)`` gets every sample (wheel speed control);
        ``on_read(error)`` the exception when the encoders cannot be read, else None."""
        self.cfg       = cfg
        self.on_measure = on_measure
        self.on_read = on_read
        self.encoders  = list(encoders)
        self.kin = kin
        # a left and a right wheel: the body speed from the wheel separation
        self.two_wheels = kin is None or (tuple(kin.WHEELS) == ("left", "right")
                                          and not getattr(kin, "LATERAL", False))
        wheels = ("left", "right") if kin is None else tuple(kin.WHEELS)
        self.joints = [wheel_joint(w) for w in wheels]
        self.angles = [0.0] * len(self.joints)     # rad, since boot
        self.odom = Odometry()
        self._last_ms  = _ticks_ms()

    def _meters_per_count(self):
        r   = self.cfg.get("dc.wheel_radius")
        cpr = self.cfg.get("encoder.cpr")
        return (2.0 * math.pi * r) / cpr

    def _body(self, speeds):
        """(vx, vy, wz) from the kinematics' ``body()``: (vx, wz) or, sideways, (vx, wz, vy)."""
        if self.two_wheels:
            v_l, v_r = speeds
            return ((v_l + v_r) / 2.0, 0.0, (v_r - v_l) / self.cfg.get("dc.wheel_separation"))
        b = self.kin.body(speeds)
        return (b[0], b[2] if len(b) > 2 else 0.0, b[1])

    async def run(self, publish):
        """Loop forever, publishing at the configured rate."""
        while True:
            rate = self.cfg.get("encoder.publish_rate")
            await asyncio.sleep(1.0 / rate if rate > 0 else 0.05)
            now       = _ticks_ms()
            actual_dt = _ticks_diff(now, self._last_ms) / 1000.0
            self._last_ms = now
            if actual_dt <= 0:
                continue
            mpc = self._meters_per_count()
            try:
                dist = [e.read_and_reset() * mpc for e in self.encoders]
            except Exception as e:
                # nothing is published: 0 would mean that the wheels stand still
                if self.on_read is not None:
                    self.on_read(e)
                continue
            if self.on_read is not None:
                self.on_read(None)
            speeds = [d / actual_dt for d in dist]
            if self.two_wheels:
                speeds = list(trimmed(speeds[0], speeds[1], self.cfg.get("dc.trim")))
            if self.on_measure is not None:
                self.on_measure(*speeds, actual_dt)
            vx, vy, wz = self._body(speeds)
            self.odom.integrate(vx, vy, wz, actual_dt)
            publish("/odom", odom_msg(self.cfg.get("encoder") or {}, self.odom, vx, vy, wz, now,
                                      lateral=getattr(self.kin, "LATERAL", False)))
            publish("/joint_states", self._joint_states(speeds, actual_dt, now))

    def _joint_states(self, speeds, dt, now_ms):
        """sensor_msgs/JointState of the wheels: angle (rad) and speed (rad/s)."""
        r = self.cfg.get("dc.wheel_radius")
        turn = [v / r for v in speeds]
        for i, w in enumerate(turn):
            self.angles[i] += w * dt
        return {"header": {"stamp": {"sec": now_ms // 1000, "nanosec": (now_ms % 1000) * 1_000_000},
                           "frame_id": ""},
                "name": list(self.joints), "position": list(self.angles), "velocity": turn}
