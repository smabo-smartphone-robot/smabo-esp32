"""Template for a motor driver of your own (see drivers.py).

Copy this file to ``motor_<driver>.py`` (e.g. ``motor_mine.py``), write the two
parts marked below, send it to the microcontroller and name it in ``config.json``:

    "dc": {"driver": "mine", "left_pins": [32, 33], "right_pins": [25, 26]}

As it is, it drives an H-bridge with two PWM inputs per motor and no enable pin.

Speed control, trim, kick-start and the stop when commands end stay in
dc_motors.py. ``dc.invert_left`` / ``dc.invert_right`` turn a motor round.
"""

from machine import PWM, Pin

_DUTY_MAX = 1023


class _Motor:
    def __init__(self, pins, freq):
        self._a, self._b = [PWM(Pin(p), freq=freq, duty=0) for p in pins]

    def drive(self, duty):
        """Turn at ``duty``: -1 (full speed backwards) to 1 (full speed forwards).

        When the motor does not answer, raise an exception: both motors are
        then stopped. Return within a ms or so.
        """
        # --- 2. move the motor ---
        raw = int(abs(duty) * _DUTY_MAX)
        self._a.duty(raw if duty > 0 else 0)
        self._b.duty(raw if duty < 0 else 0)

    def stop(self, brake=False):
        """Stop: hold the motor (``brake``), or let it roll. The same when the
        driver cannot brake."""
        level = _DUTY_MAX if brake else 0
        self._a.duty(level)
        self._b.duty(level)


class Motors:
    # --- 3. (optional) the settings a settings screen shows (config_schema.py) ---
    SETTINGS = [
        {"key": "dc.left_pins", "type": "pins", "help": "two GPIO numbers", "reboot": True},
        {"key": "dc.right_pins", "type": "pins", "help": "two GPIO numbers", "reboot": True},
        {"key": "dc.pwm_freq", "type": "int", "min": 100, "max": 40000, "unit": "Hz"},
    ]

    def __init__(self, dc):
        """``dc`` is the settings section of that name: put your own keys
        (pins, address ...) there and read them here."""
        # --- 1. get the motors ready ---
        self.left = _Motor(dc["left_pins"], dc["pwm_freq"])
        self.right = _Motor(dc["right_pins"], dc["pwm_freq"])
