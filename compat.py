"""What differs between MicroPython and desktop Python, in one place.

The firmware runs on MicroPython; the tests run the same modules on desktop
Python (tests/conftest.py). Modules take what they need from here, under their
own names, so a test can still replace one module's clock::

    from compat import asyncio, ticks_ms as _ticks_ms
"""

try:
    import uasyncio as asyncio
except ImportError:  # desktop Python
    import asyncio

import time

try:
    ticks_ms = time.ticks_ms
    ticks_diff = time.ticks_diff
except AttributeError:  # desktop Python
    def ticks_ms():
        """Milliseconds from a fixed point (wraps on MicroPython)."""
        return int(time.time() * 1000)

    def ticks_diff(a, b):
        """``a - b`` for two ``ticks_ms`` values."""
        return a - b


def clamp(v, lo, hi):
    """``v`` kept within ``[lo, hi]``."""
    return lo if v < lo else hi if v > hi else v
