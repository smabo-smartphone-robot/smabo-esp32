"""Batteries → /battery_state (sensor_msgs/BatteryState).

To add one, no file of smabo changes: a driver ``battery_<driver>.py`` whose
``read()`` returns the voltage (V), and an entry in the settings::

    "batteries": {"base": {"driver": "adc", "pin": 34, "divider": 2.0,
                           "full": 8.4, "empty": 6.0}}

The entry's name is the battery's ``location``, so smabo-web and the LLM tell
it from the others (the phone's is ``phone``). ``percentage`` is worked out
from ``full`` and ``empty`` (V), when both are set. One that fails sends
nothing and is tried again, as sensors.py.
"""

from compat import asyncio, ticks_ms as _ticks_ms

import drivers

_RETRY_S = 5.0
_DEFAULT_RATE = 0.2   # Hz: a battery changes slowly


def battery_msg(name, spec, volts, now_ms):
    """``volts`` (V) as a sensor_msgs/BatteryState; NaN: not known (REP 145 style)."""
    full, empty = spec.get("full"), spec.get("empty")
    pct = float("nan")
    if isinstance(full, (int, float)) and isinstance(empty, (int, float)) and full > empty:
        pct = min(1.0, max(0.0, (volts - empty) / (full - empty)))
    nan = float("nan")
    return {
        "header": {"stamp": {"sec": now_ms // 1000, "nanosec": (now_ms % 1000) * 1000000},
                   "frame_id": name},
        "voltage": float(volts), "temperature": nan, "current": nan, "charge": nan,
        "capacity": nan, "design_capacity": nan, "percentage": pct,
        "power_supply_status": 0, "power_supply_health": 0, "power_supply_technology": 0,
        "present": True, "location": name, "serial_number": "",
    }


class Battery:
    """One entry of the ``batteries`` settings."""

    def __init__(self, name, spec):
        self.name = name
        self.spec = spec
        self.ok = None
        self._driver = None

    def deinit(self):
        driver, self._driver = self._driver, None
        try:
            if hasattr(driver, "deinit"):
                driver.deinit()
        except Exception as e:
            print("battery %s: deinit failed: %s" % (self.name, e))

    async def run(self, publish, problem):
        """Read and publish forever; ``problem(part, e)`` when it fails (None: it works)."""
        part = "battery " + self.name
        while True:
            try:
                if self._driver is None:
                    self._driver = drivers.load("battery", self.spec.get("driver"))(self.spec)
                volts = self._driver.read()
                msg = battery_msg(self.name, self.spec, volts, _ticks_ms())
            except Exception as e:
                self.ok = False
                problem(part, e)
                self.deinit()
                await asyncio.sleep(_RETRY_S)
                continue
            if self.ok is not True:
                problem(part, None)
            self.ok = True
            publish("/battery_state", msg)
            await asyncio.sleep(1.0 / max(0.01, float(self.spec.get("rate", _DEFAULT_RATE))))


def from_config(batteries):
    """The batteries that are turned on."""
    return [Battery(name, spec) for name, spec in (batteries or {}).items()
            if isinstance(spec, dict) and spec.get("driver") and spec.get("enabled", True)]
