"""Servo driver: PWM servos on a PCA9685 (I2C).

Only the hardware is here. Trajectories, speed limits, the joint limits and
``invert`` are handled in servo_controller.py, which uses:

  Servos(cfg)           raises OSError / ValueError when the board does not answer
  .write(spec, angle)   move one joint; ``spec`` is its entry in servos.joints,
                        ``angle`` (deg) is already within its limits
  .off(spec)            let the joint go free
  .alive()              whether the board answers now (GET /status)
"""

from machine import I2C, Pin

from pca9685 import PCA9685


class Servos:
    # "per": "joint": in each joint's entry (servos.joints.<name>)
    SETTINGS = [
        {"key": "i2c.sda", "type": "pin", "reboot": True},
        {"key": "i2c.scl", "type": "pin", "reboot": True},
        {"key": "i2c.freq", "type": "int", "min": 10000, "max": 1000000, "unit": "Hz", "reboot": True},
        {"key": "pca9685.address", "type": "int", "min": 0, "max": 127, "help": "I2C address (64 = 0x40)", "reboot": True},
        {"key": "pca9685.freq", "type": "int", "min": 24, "max": 1526, "unit": "Hz", "reboot": True},
        {"key": "channel", "per": "joint", "type": "int", "min": 0, "max": 15},
        {"key": "min_us", "per": "joint", "type": "int", "min": 300, "max": 3000, "unit": "µs"},
        {"key": "max_us", "per": "joint", "type": "int", "min": 300, "max": 3000, "unit": "µs"},
    ]

    def __init__(self, cfg):
        i2c = I2C(0,
                  scl=Pin(cfg.get("i2c.scl")),
                  sda=Pin(cfg.get("i2c.sda")),
                  freq=cfg.get("i2c.freq"))
        self.pca = PCA9685(i2c,
                           address=cfg.get("pca9685.address"),
                           freq=cfg.get("pca9685.freq"))

    def write(self, spec, angle):
        span = spec["max_angle"] - spec["min_angle"]
        ratio = (angle - spec["min_angle"]) / span if span else 0.0
        us = spec["min_us"] + ratio * (spec["max_us"] - spec["min_us"])
        self.pca.set_us(spec["channel"], us)

    def off(self, spec):
        self.pca.off(spec["channel"])

    def alive(self):
        return self.pca.alive()
