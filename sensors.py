"""Distance sensors added by the user → /range (sensor_msgs/Range).

To add a sensor, no file of smabo changes:

  1. copy ``sensor_example.py`` to ``sensor_<driver>.py`` and make ``read()``
     return the distance in metres
  2. name it in the settings, with where it sits on the robot:
     ``"sensors": {"front": {"driver": "<driver>", "x": 0.07}}``

Each sensor runs in its own task. One that cannot start or fails does not stop
the others or the robot: smabo-web gets a notice, nothing is published for it
(the server then takes it as silent, never as "nothing there"), and it is tried
again.
"""

try:
    import uasyncio as asyncio
except ImportError:
    import asyncio

try:
    import time
    _ticks_ms = time.ticks_ms
except AttributeError:
    import time
    _ticks_ms = lambda: int(time.time() * 1000)

_RETRY_S = 2.0       # after a failure
_DEFAULT_RATE = 10   # Hz; the server ignores readings older than 0.6 s
_MIN_RATE = 5


def load_driver(name):
    """The ``Sensor`` class of ``sensor_<name>.py``.

    Only files named like that are loaded: the settings can be written over the
    network, and must not be able to import anything else.
    """
    if not name or not all(c.isalpha() or c.isdigit() or c == "_" for c in name):
        raise ValueError("bad driver name %r" % (name,))
    return __import__("sensor_" + name).Sensor


def range_msg(name, spec, distance, now_ms):
    """``distance`` (m; None = nothing in reach) as a sensor_msgs/Range."""
    far = float(spec.get("max_range", 2.0))
    if distance is None or distance > far:
        distance = far                      # at max_range = nothing there
    return {
        "header": {"stamp": {"sec": now_ms // 1000, "nanosec": (now_ms % 1000) * 1000000},
                   "frame_id": name},
        "radiation_type": int(spec.get("radiation_type", 0)),    # 0 ultrasound, 1 infrared
        "field_of_view": float(spec.get("fov_deg", 0.0)) * 0.017453292519943295,
        "min_range": float(spec.get("min_range", 0.0)),
        "max_range": far,
        "range": max(0.0, float(distance)),
    }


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

    async def run(self, publish, notice):
        """Read and publish forever."""
        while True:
            try:
                period = 1.0 / max(_MIN_RATE, float(self.spec.get("rate", _DEFAULT_RATE)))
                if self._driver is None:
                    self._driver = load_driver(self.spec.get("driver"))(self.spec)
                distance = self._driver.read()
                if hasattr(distance, "send"):        # ``async def read``
                    distance = await distance
                msg = range_msg(self.name, self.spec, distance, _ticks_ms())
            except Exception as e:
                if self.ok is not False:             # once, not on every try
                    print("sensor %s: %r" % (self.name, e))
                    notice("sensor %s does not work: %r" % (self.name, e))
                self.ok = False
                self.deinit()
                await asyncio.sleep(_RETRY_S)
                continue
            self.ok = True
            publish("/range", msg)
            await asyncio.sleep(period)


def from_config(sensors):
    """The sensors that are turned on."""
    return [RangeSensor(name, spec) for name, spec in (sensors or {}).items()
            if isinstance(spec, dict) and spec.get("driver") and spec.get("enabled", True)]
