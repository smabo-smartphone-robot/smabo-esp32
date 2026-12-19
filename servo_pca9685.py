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
