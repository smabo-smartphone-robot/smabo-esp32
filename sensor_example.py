"""Template for a distance sensor of your own (see sensors.py).

Copy this file to ``sensor_<driver>.py`` (e.g. ``sensor_mytof.py``), write the
two parts marked below, send it to the microcontroller and add to ``config.json``:

    "sensors": {"front": {"driver": "mytof", "x": 0.07, "y": 0.0, "yaw_deg": 0}}

As it is, it reads a switch (bumper) between the pin ``"pin"`` and GND.

A sensor that measures something other than a distance (temperature, light
...) sets ``UNITS`` and returns its values from ``read()``; they go to
``/sensor_values``, which smabo-web lists::

    UNITS = {"temperature": "C", "humidity": "%"}

    def read(self):
        return {"temperature": 23.5, "humidity": 41.0}
"""

from machine import Pin


class Sensor:
    # --- 3. (optional) the settings a settings screen shows (config_schema.py);
    # the keys are in this sensor's entry ---
    SETTINGS = [{"key": "pin", "type": "pin", "help": "the switch, to GND"}]

    def __init__(self, spec):
        """``spec`` is this sensor's entry in the settings: put your own keys
        (pins, address ...) there and read them here."""
        # --- 1. get the sensor ready ---
        self._pin = Pin(spec["pin"], Pin.IN, Pin.PULL_UP)

    def read(self):
        """The distance to the nearest thing, in metres.

        None: nothing in reach. 0: touched (a bumper), or no floor (a cliff
        sensor). When the sensor does not answer, raise an exception: never
        return None then, because None means the way is free.

        Return within a few ms: the motors are controlled in between. If you
        have to wait for the sensor, make this ``async def`` and use
        ``await asyncio.sleep_ms(...)``.
        """
        # --- 2. measure ---
        return 0 if self._pin.value() == 0 else None

    def deinit(self):
        """Optional: release what __init__ took."""
