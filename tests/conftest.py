"""Run the firmware modules on desktop Python.

MicroPython's ``machine`` module does not exist here, so a fake one records
what the code does to pins and PWM channels. The repository root goes on
``sys.path`` because the firmware imports its modules flat (``import config``).
"""

import sys
import types
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))


class FakePin:
    OUT = 1
    IN = 0
    PULL_UP = 2
    IRQ_RISING = 1
    IRQ_FALLING = 2

    def __init__(self, num, mode=None, pull=None):
        self.num = num
        self.mode = mode
        self.pull = pull
        self._value = 0

    def value(self, v=None):
        if v is None:
            return self._value
        self._value = v

    def irq(self, *args, **kwargs):
        pass


class FakePWM:
    def __init__(self, pin, freq=None, duty=0):
        self.pin = pin
        self.freq = freq
        self._duty = duty

    def duty(self, d=None):
        if d is None:
            return self._duty
        self._duty = d

    duty_u16 = duty


class FakeI2C:
    """One device with byte registers; ``writes`` keeps what was sent to it."""

    def __init__(self, *args, **kwargs):
        self.writes = []
        self.missing = False
        self._reg = 0
        self._regs = {}

    def writeto(self, addr, data):
        if self.missing:
            raise OSError(19)
        self.writes.append((addr, bytes(data)))
        self._reg = data[0]
        for i, b in enumerate(data[1:]):
            self._regs[self._reg + i] = b

    def readfrom(self, addr, n):
        if self.missing:
            raise OSError(19)
        return bytes(self._regs.get(self._reg + i, 0) for i in range(n))


machine = types.ModuleType("machine")
machine.Pin = FakePin
machine.PWM = FakePWM
machine.I2C = FakeI2C
machine.reset = lambda: None
sys.modules.setdefault("machine", machine)


# MicroPython's StreamWriter has aclose(); CPython's has close() + wait_closed().
import asyncio  # noqa: E402

if not hasattr(asyncio.StreamWriter, "aclose"):
    async def _aclose(self):
        self.close()
        try:
            await self.wait_closed()
        except Exception:
            pass
    asyncio.StreamWriter.aclose = _aclose


def defaults_at(path, default=None):
    """The value at a dotted path in config.DEFAULTS, for the fake configs.

    The firmware reads ``cfg.get(path)`` without a fallback (Config always
    merges DEFAULTS), so a fake config falls back to the real defaults too.
    """
    from config import DEFAULTS
    node = DEFAULTS
    for key in path.split("."):
        if not isinstance(node, dict) or key not in node:
            return default
        node = node[key]
    return node
