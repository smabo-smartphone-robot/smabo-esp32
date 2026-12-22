"""The board the firmware runs on: ``board_<name>.py``, picked by ``sys.platform``.

Only what differs between microcontroller boards lives in a board file: the
default pins (I2C, the motor driver, the encoders, the lidar's UART) and how the
Wi-Fi radio is brought up. Everything else uses MicroPython's common modules
(``machine``, ``network``, ``bluetooth``) and works on any board that has them.

Only the ESP32 is supported now. A new board: copy board_example.py to
``board_<sys.platform>.py`` and set its values; no other file changes. On
desktop Python (the tests) there is no such file, so ESP32's is used.
"""

import sys

try:
    _board = __import__("board_" + sys.platform)
except ImportError:
    _board = __import__("board_esp32")

# What every board file has (board_example.py shows each one).
REQUIRED = ("NAME", "I2C", "DC_PINS", "ENCODER", "LIDAR_UART", "wlan")
_missing = [n for n in REQUIRED if not hasattr(_board, n)]
if _missing:
    raise ImportError("board_%s.py lacks %s" % (getattr(_board, "NAME", sys.platform), ", ".join(_missing)))

NAME = _board.NAME
I2C = _board.I2C
DC_PINS = _board.DC_PINS
ENCODER = _board.ENCODER
LIDAR_UART = _board.LIDAR_UART
wlan = _board.wlan
