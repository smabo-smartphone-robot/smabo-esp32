"""Finds the driver of a part by the name in the settings.

Each kind of part has one file per driver, ``<kind>_<name>.py``, with one class:

  kind      class     in the settings                          template
  motor     Motors    dc.driver                (tb6612)        motor_example.py
  servo     Servos    servos.driver, or per joint (pca9685)    servo_example.py
  encoder   Encoder   encoder.driver           (irq)           encoder_example.py
  lidar     Lidar     lidar.driver             (ld06)          lidar_example.py
  sensor    Sensor    sensors.<name>.driver                    sensor_example.py
  battery   Battery   batteries.<name>.driver                  battery_adc.py
  drive     Kinematics dc.drive                (diff)          drive_diff.py

``drive`` is how the base moves (its kinematics), not a chip: only ``diff``
(a left and a right wheel) is supported now.

A part of your own needs a copy of the template and its name in the settings;
no file of smabo changes.
"""

_CLASS = {"motor": "Motors", "servo": "Servos", "encoder": "Encoder",
          "lidar": "Lidar", "sensor": "Sensor", "drive": "Kinematics", "battery": "Battery"}


def load(kind, name):
    """The driver class of ``<kind>_<name>.py``.

    Only files named like that are loaded: the settings can be written over the
    network, and must not be able to import anything else.
    """
    if (not isinstance(name, str) or not name
            or not all(c.isalpha() or c.isdigit() or c == "_" for c in name)):
        raise ValueError("bad driver name %r" % (name,))
    return getattr(__import__(kind + "_" + name), _CLASS[kind])
