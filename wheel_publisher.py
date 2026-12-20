"""Wheel velocity publisher.

Reads encoder deltas at the configured rate and publishes /wheel_vels
(left and right wheel speeds in m/s + the actual integration interval dt).
Pose integration (/odom) is done by the server (smabo-app).
"""

import math

try:
    import uasyncio as asyncio
except ImportError:
    import asyncio

try:
    import time
    _ticks_ms   = time.ticks_ms
    _ticks_diff = time.ticks_diff
except AttributeError:
    import time
    _ticks_ms   = lambda: int(time.time() * 1000)
    _ticks_diff = lambda a, b: a - b


def trimmed(v_l, v_r, trim):
    """Measured wheel speeds with ``dc.trim`` applied (see config.py).

    trim > 0 (the robot drifts right): the left wheel goes further per encoder
    count than the right one, so its speed reads higher and the right one's
    lower. Speed control then slows the left wheel and speeds up the right.
    """
    return v_l * (1.0 + trim), v_r * (1.0 - trim)


class WheelPublisher:
    """Reads encoders and publishes /wheel_vels for server-side integration."""

    def __init__(self, cfg, enc_left, enc_right, on_measure=None, on_read=None):
        """``on_measure(left, right, dt)`` gets every sample (wheel speed control);
        ``on_read(error)`` the exception when the encoders cannot be read, else None."""
        self.cfg       = cfg
        self.on_measure = on_measure
        self.on_read = on_read
        self.enc_left  = enc_left
        self.enc_right = enc_right
        self._last_ms  = _ticks_ms()

    def _meters_per_count(self):
        r   = self.cfg.get("dc.wheel_radius")
        cpr = self.cfg.get("encoder.cpr")
        return (2.0 * math.pi * r) / cpr

    async def run(self, publish):
        """Loop forever, publishing ``/wheel_vels`` at the configured rate."""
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
                d_l = self.enc_left.read_and_reset()  * mpc
                d_r = self.enc_right.read_and_reset() * mpc
            except Exception as e:
                # nothing is published: 0 would mean that the wheels stand still
                if self.on_read is not None:
                    self.on_read(e)
                continue
            if self.on_read is not None:
                self.on_read(None)

            v_l, v_r = trimmed(d_l / actual_dt, d_r / actual_dt, self.cfg.get("dc.trim"))
            if self.on_measure is not None:
                self.on_measure(v_l, v_r, actual_dt)
            publish("/wheel_vels", {
                "left":  v_l,
                "right": v_r,
                "dt":    actual_dt,
            })
