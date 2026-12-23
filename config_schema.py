"""What can be set for each part, as its driver tells it (``GET /config/schema``).

A driver class may list its own settings in ``SETTINGS``, so that a settings
screen can show them without knowing the driver::

    SETTINGS = [
        {"key": "dc.pwm_freq", "type": "int", "min": 100, "max": 40000, "unit": "Hz"},
        {"key": "dc.pins.stby", "type": "pin", "reboot": True},
    ]

  key      where it is in the settings (dotted). For a servo driver, an item
           with "per": "joint" is relative to each joint's entry
           (``servos.joints.<name>``); for a sensor or battery driver, every
           key is relative to its entry (``sensors.<name>``, ``batteries.<name>``)
  type     int | float | str | bool | pin (a GPIO number; -1: not used) |
           pins (a list of GPIO numbers)
  min/max  for int, float and pin (optional)
  unit     shown next to it (optional)
  help     one line on what it is (optional)
  reboot   true when a change needs a reboot (optional)

Only the drivers in use are loaded; for the others only the file names are
listed. A new driver is used after a reboot, and its settings show then.
"""

import os

import drivers

# part → (kind of driver, where its name is, the driver when none is named)
_PARTS = (
    ("dc", "motor", "dc.driver", "tb6612"),
    ("encoder", "encoder", "encoder.driver", "irq"),
    ("lidar", "lidar", "lidar.driver", "ld06"),
    ("servos", "servo", "servos.driver", "pca9685"),
)


# smabo's own modules whose names look like drivers
_NOT_DRIVERS = ("servo_bank", "servo_controller")


def available(kind, files=None):
    """The drivers of a kind that are on the microcontroller (file names only)."""
    files = os.listdir() if files is None else files
    out = []
    for f in files:
        for ext in (".py", ".mpy"):
            if f.startswith(kind + "_") and f.endswith(ext) and f[:-len(ext)] not in _NOT_DRIVERS:
                name = f[len(kind) + 1:-len(ext)]
                if name and name not in out:
                    out.append(name)
    out.sort()
    return out


def settings_of(kind, name):
    """The ``SETTINGS`` of a driver: a list, or None when it does not load or tells nothing."""
    try:
        items = getattr(drivers.load(kind, name), "SETTINGS", None)
    except Exception:  # a missing or broken file: the screen shows the bare settings
        return None
    return list(items) if isinstance(items, (list, tuple)) else None


def _item(raw, prefix=""):
    if not isinstance(raw, dict) or not isinstance(raw.get("key"), str) or not raw["key"]:
        return None
    item = {k: v for k, v in raw.items() if k != "per"}
    item["key"] = prefix + raw["key"]
    if item.get("type") not in ("int", "float", "str", "bool", "pin", "pins"):
        item["type"] = "str"
    return item


def _part(part, kind, driver_key, name, files, prefix="", joints=None):
    items = settings_of(kind, name)
    out = {"part": part, "kind": kind, "driver_key": driver_key, "driver": name,
           "drivers": available(kind, files), "settings": None}
    if items is None:
        return out
    settings = []
    for raw in items:
        if isinstance(raw, dict) and raw.get("per") == "joint":
            for j in joints or ():
                it = _item(raw, "servos.joints.%s." % j)
                if it:
                    settings.append(it)
        else:
            it = _item(raw, prefix)
            if it:
                settings.append(it)
    out["settings"] = settings
    return out


def schema(cfg, files=None):
    """The parts, each with its driver, the drivers on the microcontroller and
    what the driver in use lets set (``settings``: null when not told)."""
    files = os.listdir() if files is None else files
    parts = []
    joints = cfg.get("servos.joints") or {}
    for part, kind, key, default in _PARTS:
        name = cfg.get(key) or default
        if part == "servos":
            # the joints that use the servos' driver; one that names its own is a part of its own
            mine = [j for j, s in joints.items() if not (isinstance(s, dict) and s.get("driver"))]
            parts.append(_part(part, kind, key, name, files, joints=mine))
            for j, s in joints.items():
                if isinstance(s, dict) and s.get("driver"):
                    parts.append(_part("servos.joints." + j, kind, "servos.joints.%s.driver" % j,
                                       s["driver"], files, joints=[j]))
        else:
            parts.append(_part(part, kind, key, name, files))
    for section, kind in (("sensors", "sensor"), ("batteries", "battery")):
        for n, s in (cfg.get(section) or {}).items():
            if isinstance(s, dict) and s.get("driver"):
                prefix = "%s.%s." % (section, n)
                parts.append(_part(prefix[:-1], kind, prefix + "driver", s["driver"], files, prefix=prefix))
    return {"version": 1, "parts": parts}
