"""Template for a wheel encoder driver of your own (see drivers.py).

Copy this file to ``encoder_<driver>.py`` (e.g. ``encoder_mine.py``), write the
two parts marked below, send it to the microcontroller and name it in ``config.json``:

    "encoder": {"driver": "mine", "cpr": 360,
                "left": {"pulse": 19, "dir": 21}, "right": {"pulse": 22, "dir": 23}}

As it is, it reads an encoder with a pulse pin and a direction pin.

``encoder.cpr`` is the counts per turn of the *wheel*; turning counts into
speeds stays in wheel_publisher.py.
"""

from machine import Pin


class Encoder:
    # optional: the settings a settings screen shows (config_schema.py)
    SETTINGS = [{"key": "encoder.%s.%s" % (side, p), "type": "pin", "reboot": True}
                for side in ("left", "right") for p in ("pulse", "dir")]

    def __init__(self, spec):
        """One wheel. ``spec`` is ``encoder.left`` or ``encoder.right``: put your
        own keys (pins, address ...) there."""
        # --- 1. get the encoder ready ---
        self.moved = False          # optional: has counted since the start (GET /status)
        self._count = 0
        self._dir = Pin(spec["dir"], Pin.IN, Pin.PULL_UP)
        self._pulse = Pin(spec["pulse"], Pin.IN, Pin.PULL_UP)
        self._pulse.irq(trigger=Pin.IRQ_RISING, handler=self._on_pulse)

    def _on_pulse(self, _pin):
        self._count += 1 if self._dir.value() else -1

    def read_and_reset(self):
        """The counts since the last call; positive when the wheel goes forwards.

        When the encoder does not answer, raise an exception: never return 0
        then, because 0 means the wheel stands still.
        """
        # --- 2. tell how far the wheel went ---
        count, self._count = self._count, 0
        if count:
            self.moved = True
        return count
