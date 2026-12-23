"""Motor driver: TB6612FNG, or any H-bridge with the same pins.

Only the hardware is here: two direction pins and a PWM pin per motor, and
STBY. What to drive (kinematics, speed control, kick-start, dead-man stop) is
decided in dc_motors.py, which uses:

  Motors(dc)            ``dc`` is the settings section of that name
  .left / .right
      .drive(duty)      signed duty in [-1, 1]; + turns the motor forward
      .stop(brake)      short-brake, or coast
"""

from machine import Pin, PWM

_DUTY_MAX = 1023  # 10-bit duty on ESP32 LEDC


class _Channel:
    """One H-bridge channel: two direction pins plus a PWM speed pin."""

    def __init__(self, in1, in2, pwm_pin, freq):
        self.in1 = Pin(in1, Pin.OUT)
        self.in2 = Pin(in2, Pin.OUT)
        self.pwm = PWM(Pin(pwm_pin), freq=freq)
        self.pwm.duty(0)

    def drive(self, duty):
        raw = min(int(abs(duty) * _DUTY_MAX), _DUTY_MAX)
        if duty > 0:
            self.in1.value(1)
            self.in2.value(0)
        else:
            self.in1.value(0)
            self.in2.value(1)
        self.pwm.duty(raw)

    def stop(self, brake=False):
        # IN1 = IN2 = H shorts the motor whatever PWM is; both low lets it coast
        level = 1 if brake else 0
        self.in1.value(level)
        self.in2.value(level)
        self.pwm.duty(_DUTY_MAX if brake else 0)


class Motors:
    """Both motors of the robot; STBY is raised so that the chip is on."""

    # what a settings screen shows for this driver (config_schema.py)
    SETTINGS = [
        {"key": "dc.pins.%s" % p, "type": "pin", "reboot": True} for p in ("stby", "ain1", "ain2", "pwma", "bin1", "bin2", "pwmb")
    ] + [{"key": "dc.pwm_freq", "type": "int", "min": 100, "max": 40000, "unit": "Hz", "help": "PWM frequency"}]

    def __init__(self, dc):
        p = dc["pins"]
        freq = dc["pwm_freq"]
        self.stby = Pin(p["stby"], Pin.OUT)
        self.stby.value(1)
        self.left = _Channel(p["ain1"], p["ain2"], p["pwma"], freq)
        self.right = _Channel(p["bin1"], p["bin2"], p["pwmb"], freq)
