"""Battery driver: the voltage through a resistor divider on an ADC pin.

Also the template for a battery of your own (see batteries.py): copy it to
``battery_<driver>.py`` and make ``read()`` return the voltage (V).

    "batteries": {"base": {"driver": "adc", "pin": 34, "divider": 2.0,
                           "full": 8.4, "empty": 6.0}}

``divider``: the battery's voltage over the pin's (e.g. 2.0 for two equal
resistors). The ESP32's ADC reads up to about 3.3 V at 11 dB.
"""

from machine import ADC, Pin


class Battery:
    # the keys are in this battery's entry (config_schema.py)
    SETTINGS = [
        {"key": "pin", "type": "pin", "help": "the divider's middle"},
        {"key": "divider", "type": "float", "min": 1.0, "max": 20.0, "help": "battery V / pin V"},
        {"key": "full", "type": "float", "min": 0.0, "max": 60.0, "unit": "V"},
        {"key": "empty", "type": "float", "min": 0.0, "max": 60.0, "unit": "V"},
    ]

    def __init__(self, spec):
        self._adc = ADC(Pin(spec["pin"]))
        try:
            self._adc.atten(ADC.ATTN_11DB)
        except AttributeError:   # a port without atten()
            pass
        self._divider = float(spec.get("divider", 1.0))

    def read(self):
        """The battery's voltage (V): the mean of a few readings."""
        uv = sum(self._adc.read_uv() for _ in range(8)) / 8
        return uv / 1e6 * self._divider
