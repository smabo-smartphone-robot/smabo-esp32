"""Sensors added by the user: distance sensors → /range (sensor_msgs/Range),
and sensors that measure other things → /sensor_values.

To add a sensor, no file of smabo changes:

  1. copy ``sensor_example.py`` to ``sensor_<driver>.py`` and make ``read()``
     return the distance in metres
  2. name it in the settings, with where it sits on the robot:
     ``"sensors": {"front": {"driver": "<driver>", "x": 0.07}}``

A driver with ``UNITS`` (a dict: value name → unit, e.g. ``{"temperature":
"C"}``) measures other things: its ``read()`` returns a dict of those values,
and they are sent on ``/sensor_values`` as ``<sensor name>/<value name>``. Such
a sensor is not in ``/sensor_info`` and the server does not stop before it.

Each sensor runs in its own task. One that cannot start or fails does not stop
the others or the robot: smabo-web gets a notice, nothing is published for it
(the server then takes it as silent, never as "nothing there"), and it is tried
again.
"""

from compat import asyncio, ticks_ms as _ticks_ms


import drivers

_RETRY_S = 2.0       # after a failure
_DEFAULT_RATE = 10   # Hz; the server ignores readings older than 0.6 s
_MIN_RATE = 5


def range_msg(name, spec, distance, now_ms):
    """``distance`` (m; None = nothing in reach) as a sensor_msgs/Range."""
    far = float(spec.get("max_range", 2.0))
    if distance is not None:
        # None (null in JSON, +Inf in ROS): nothing within reach (REP 117)
        distance = None if distance > far else max(0.0, float(distance))
    return {
        "header": {"stamp": {"sec": now_ms // 1000, "nanosec": (now_ms % 1000) * 1000000},
                   "frame_id": name},
        "radiation_type": int(spec.get("radiation_type", 0)),    # 0 ultrasound, 1 infrared
        "field_of_view": float(spec.get("fov_deg", 0.0)) * 0.017453292519943295,
        "min_range": float(spec.get("min_range", 0.0)),
        "max_range": far,
        "range": distance,
    }


def values_msg(device, name, units, values):
    """A ``read()`` of a sensor with ``UNITS`` as a smabo_interfaces/SensorValues."""
    out = []
    for key, v in (values or {}).items():
        if isinstance(v, (int, float)) and not isinstance(v, bool):
            out.append({"name": "%s/%s" % (name, key), "value": float(v), "unit": str(units.get(key, ""))})
    return {"device": device, "values": out}


class RangeSensor:
    """One entry of the ``sensors`` settings."""

    def __init__(self, name, spec):
        self.name = name
        self.spec = spec
        self.ok = None          # True: it answers, False: it failed, None: not read yet
        self._driver = None

    def deinit(self):
        """Let the driver release its pins."""
        driver, self._driver = self._driver, None
        try:
            if hasattr(driver, "deinit"):
                driver.deinit()
        except Exception as e:
            print("sensor %s: deinit failed: %s" % (self.name, e))

    async def run(self, publish, notice, device="smabo-mcu"):
        """Read and publish forever. ``device``: who measured, on /sensor_values."""
        while True:
            try:
                period = 1.0 / max(_MIN_RATE, float(self.spec.get("rate", _DEFAULT_RATE)))
                if self._driver is None:
                    self._driver = drivers.load("sensor", self.spec.get("driver"))(self.spec)
                distance = self._driver.read()
                if hasattr(distance, "send"):        # ``async def read``
                    distance = await distance
                units = getattr(self._driver, "UNITS", None)
                if units is not None:
                    topic, msg = "/sensor_values", values_msg(device, self.name, units, distance)
                else:
                    topic, msg = "/range", range_msg(self.name, self.spec, distance, _ticks_ms())
            except Exception as e:
                if self.ok is not False:             # once, not on every try
                    print("sensor %s: %r" % (self.name, e))
                    notice("sensor %s does not work: %r" % (self.name, e))
                self.ok = False
                self.deinit()
                await asyncio.sleep(_RETRY_S)
                continue
            self.ok = True
            publish(topic, msg)
            await asyncio.sleep(period)


def from_config(sensors):
    """The sensors that are turned on."""
    return [RangeSensor(name, spec) for name, spec in (sensors or {}).items()
            if isinstance(spec, dict) and spec.get("driver") and spec.get("enabled", True)]
