"""Template for a servo driver of your own (see drivers.py).

Copy this file to ``servo_<driver>.py`` (e.g. ``servo_mine.py``), write the two
parts marked below, send it to the microcontroller and name it in ``config.json``, for all
joints or for some of them (kinds of servos can be mixed):

    "servos": {"driver": "mine"}
    "servos": {"joints": {"head_pan": {"driver": "mine", "pin": 13}}}

As it is, it moves a hobby servo whose signal wire is on the pin ``"pin"``.

The speed limit, the range (``min_angle`` / ``max_angle``) and ``invert`` stay
in servo_controller.py.
"""

from machine import PWM, Pin


class Servos:
    # --- 3. (optional) the settings a settings screen shows (config_schema.py);
    # "per": "joint" ones are in each joint's entry ---
    SETTINGS = [
        {"key": "pin", "per": "joint", "type": "pin"},
        {"key": "min_us", "per": "joint", "type": "int", "min": 300, "max": 3000, "unit": "µs"},
        {"key": "max_us", "per": "joint", "type": "int", "min": 300, "max": 3000, "unit": "µs"},
    ]

    def __init__(self, cfg):
        """Called once at start-up. ``cfg.get("a.b")`` reads any setting, also
        ones of your own (e.g. the pins of a servo bus)."""
        # --- 1. get the bus or the board ready ---
        self._pwm = {}

    def write(self, spec, angle):
        """Move one joint to ``angle`` (degrees). ``spec`` is its entry in
        servos.joints: put your own keys (id, pin ...) there.

        Called up to 50 times a second for each moving joint, so return within
        a ms or so, without waiting until the servo gets there.
        """
        # --- 2. move the servo ---
        pin = spec["pin"]
        if pin not in self._pwm:
            self._pwm[pin] = PWM(Pin(pin), freq=50)
        ratio = (angle - spec["min_angle"]) / (spec["max_angle"] - spec["min_angle"])
        us = spec["min_us"] + ratio * (spec["max_us"] - spec["min_us"])
        self._pwm[pin].duty_u16(int(us * 65535 / 20000))

    def off(self, spec):
        """Let the joint go free."""
        pwm = self._pwm.get(spec["pin"])
        if pwm is not None:
            pwm.duty_u16(0)

    # Optional, only for servos that tell their angle (serial bus servos):
    #
    # def read(self, spec):
    #     """Where the joint is now, in degrees as in write().
    #
    #     Having this method is what tells the server that the angles are
    #     measured. Called for every joint servos.joint_states_rate times a
    #     second: return within 1-2 ms. When the servo does not answer, raise an
    #     exception: never return the angle it was told to go to.
    #     """
    #
    # Optional: whether the servos answer now (GET /status).
    #
    # def alive(self):
    #     return True
