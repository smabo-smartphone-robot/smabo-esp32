"""Template for a lidar driver of your own (see drivers.py).

Copy this file to ``lidar_<driver>.py`` (e.g. ``lidar_mine.py``), write the two
parts marked below, send it to the microcontroller and name it in ``config.json``:

    "lidar": {"driver": "mine"}

As it is, it sends a turn in which nothing is seen.
"""

import math
import time

try:
    import uasyncio as asyncio
except ImportError:
    import asyncio


class Lidar:
    # optional: the settings a settings screen shows (config_schema.py), e.g.
    # {"key": "lidar.rx", "type": "pin"}
    SETTINGS = []

    def __init__(self, cfg):
        """``cfg.get("lidar.…")`` reads the settings: put your own keys (pins,
        address ...) in that section."""
        # --- 1. get the lidar ready ---
        self._cfg = cfg
        self._last = None

    async def _turn(self):
        """One turn: the distances in metres, 0.0 where nothing came back, at
        equal angles, counter-clockwise from straight ahead."""
        # --- 2. read one turn (wait with ``await``, so the rest goes on) ---
        await asyncio.sleep_ms(100)
        return [0.0] * 180

    async def run(self, publish):
        """Publish ``/scan`` (sensor_msgs/LaserScan) forever. After an exception
        the driver is started again."""
        get = self._cfg.get
        while True:
            start = time.ticks_ms()
            ranges = await self._turn()
            self._last = time.ticks_ms()
            took = time.ticks_diff(self._last, start) / 1000
            step = 2 * math.pi / len(ranges)
            publish("/scan", {
                "header": {"stamp": {"sec": start // 1000, "nanosec": start % 1000 * 1000000},
                           "frame_id": get("lidar.frame_id")},
                "angle_min": 0.0, "angle_max": step * (len(ranges) - 1), "angle_increment": step,
                "time_increment": took / len(ranges), "scan_time": took,
                "range_min": get("lidar.range_min"), "range_max": get("lidar.range_max"),
                "ranges": ranges, "intensities": []})

    def alive(self):
        """Whether data came lately (GET /status)."""
        return self._last is not None and time.ticks_diff(time.ticks_ms(), self._last) < 2000

    def deinit(self):
        """Optional: release what __init__ took."""
