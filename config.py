"""Persistent configuration store.

Settings are kept in RAM and mirrored to ``config.json`` in flash.
Writes are debounced so that frequently-changing values do not wear out
the flash.  Anything reachable over WebSocket should go through here so
that it survives a reboot.
"""

import json

try:
    import uasyncio as asyncio
except ImportError:  # CPython fallback for off-target testing
    import asyncio

try:
    import time
    _ticks_ms = time.ticks_ms
    _ticks_diff = time.ticks_diff
except AttributeError:  # CPython
    import time
    _ticks_ms = lambda: int(time.time() * 1000)
    _ticks_diff = lambda a, b: a - b

_PATH = "config.json"
_DEBOUNCE_MS = 2000  # delay before a changed config is flushed to flash

# ---------------------------------------------------------------------------
# Default configuration.  Every tunable lives here; the JSON file only stores
# the *differences* applied at runtime (a deep-merge happens on load).
# ---------------------------------------------------------------------------


def _servo(channel, lo, hi, init=0, max_speed=120, enabled=True, invert=False):
    """Build a servo spec dict with the standard 500-2500 µs pulse range.

    Parameters
    ----------
    channel : int
        PCA9685 output channel (0-15).
    lo : float
        Minimum angle in degrees.
    hi : float
        Maximum angle in degrees.
    init : float, optional
        Angle commanded at boot (default 0).
    max_speed : float, optional
        Angular speed limit in deg/s; 0 means jump instantly (default 120).
    enabled : bool, optional
        Whether the servo holds its position (True) or is free (False).
    invert : bool, optional
        Mirror the angle around the midpoint before writing PWM (default False).
        Use to make left/right hand servos behave symmetrically when wired in
        opposite orientations.

    Returns
    -------
    dict
        A servo spec with keys ``channel``, ``min_angle``, ``max_angle``,
        ``min_us``, ``max_us``, ``init_angle``, ``max_speed``, ``enabled``,
        ``invert``.
    """
    return {
        "channel": channel,
        "min_angle": lo,
        "max_angle": hi,
        "min_us": 500,
        "max_us": 2500,
        "init_angle": init,
        "max_speed": max_speed,  # deg/s, 0 = jump instantly
        "enabled": enabled,
        "invert": invert,
    }


DEFAULTS = {
    "wifi": {
        "ssid": "your-ssid",
        "password": "your-password",
        "hostname": "esp32-robot",
    },
    # Wi-Fi setup over Bluetooth (improv.py): advertised only while Wi-Fi is
    # down at boot. name defaults to "smabo-" + wifi.hostname.
    "improv": {
        "enabled": True,
        "name": "",
    },
    # The server to connect to: smabo-app (or smabo_hub run on a PC).
    "server": {
        "host": "192.168.1.100",
        "port": 9090,
    },
    # REST API (http_server.py)
    "http": {"port": 80},
    # Classic ESP32 DevKitC: adjacent pads 18/5 on the right header (the
    # 23/22/21/19 run next to it is taken by the wheel encoders).
    "i2c": {"sda": 18, "scl": 5, "freq": 400000},
    "pca9685": {"address": 0x40, "freq": 50},

    # Which subsystems are active. Multiple may run at once, EXCEPT
    # dc_drive and encoder_drive are mutually exclusive (enforced at runtime).
    "modes": {
        "servos": True,
        "dc_drive": False,
        "encoder_drive": False,
        "lidar": False,        # LD06 → /scan (Nav2 sensor source)
    },

    # -----------------------------------------------------------------------
    # Servo subsystem: ALL PCA9685-driven joints (head, hands, arm, extras).
    #
    # random_groups defines which joints fire together.  Joints in the same
    # group move at the same instant (each to its own random angle); groups
    # run on independent timers.  A joint not listed in any group is only
    # reachable via manual /joint_trajectory messages.
    # -----------------------------------------------------------------------
    "servos": {
        "behavior": "manual",   # "manual" | "random"
        # servo_<driver>.py; a joint may name its own with "driver"
        "driver": "pca9685",
        "joints": {
            # ch 0-1: hand (2 servos)
            "left_hand":   _servo(0, -90, 90, 0,   0),
            "right_hand":  _servo(1, -90, 90, 0,   0),
            # ch 2: neck pan only (tilt removed)
            "head_pan":    _servo(2, -90, 90, 0, 120),
            # ch 3-6: arm joints — add/remove to match the number of axes on your robot
            "arm_joint_1": _servo(3, -90, 90, 0,  90),
            "arm_joint_2": _servo(4, -90, 90, 0,  90),
            "arm_joint_3": _servo(5, -90, 90, 0,  90),
            "arm_joint_4": _servo(6, -90, 90, 0,  90),
        },
        "random_groups": [],
        # Rate at which /joint_states is published (required by MoveIt2).
        # Set to 0 to disable.
        "joint_states_rate": 20.0,
    },

    # -----------------------------------------------------------------------
    # The shape of the arm(s), told on /joint_info (robot_info.py) while all of
    # its joints are among the servos: the server's tools can then move the tip.
    # One step per joint from base_link to the tip, as in a URDF: go by "xyz"
    # (m), turn by "rpy" (rad, optional), then turn about "axis" by the joint.
    # These are smabo's (smabo_description/urdf/smabo_arm.xacro); "keep_out" is
    # smabo's body with the phone in front, 5 mm wider: the arm stays out of it.
    # -----------------------------------------------------------------------
    "arms": [{
        "name": "arm",
        "steps": [
            {"xyz": [0.010, 0.0, 0.105], "joint": "arm_joint_1", "axis": [0.0, 0.0, 1.0]},
            {"xyz": [0.0, 0.0, 0.0365], "joint": "arm_joint_2", "axis": [0.0, 1.0, 0.0]},
            {"xyz": [0.0, 0.0, 0.0515], "joint": "arm_joint_3", "axis": [0.0, 1.0, 0.0]},
            {"xyz": [0.0125, 0.0012, 0.06745]},
        ],
        "gripper_joint": "arm_joint_4",
        "gripper_open": 1.5707963, "gripper_closed": -1.5707963,
        "keep_out": [{"min": [-0.06, -0.08, 0.0], "max": [0.067, 0.08, 0.095]}],
    }],

    "dc": {
        "driver": "tb6612",        # motor_<driver>.py; it reads "pins" and "pwm_freq"
        # Default targets the classic (non-S3) ESP32 DevKit. These 7 pads sit
        # in one contiguous run on the left header, so a ribbon of still-joined
        # jumper wires plugs straight across the TB6612FNG control header in the
        # breakout's physical order:
        #   GPIO 32=PWMA, 33=AIN2, 25=AIN1, 26=STBY, 27=BIN1, 14=BIN2, 12=PWMB
        # Input-only pins (34/35/36/39) are avoided since motor outputs need
        # drive capability. For ESP32-S3 boards apply a config.json from
        # configs/ instead.
        "pins": {
            "pwma": 32, "ain2": 33, "ain1": 25,
            "stby": 26,
            "bin1": 27, "bin2": 14, "pwmb": 12,
        },
        "pwm_freq": 1000,
        "max_linear": 0.30,        # m/s mapped to full duty
        "max_angular": 1.50,       # rad/s mapped to full duty
        "wheel_radius": 0.030,     # m
        "wheel_separation": 0.130,  # m (track width, centre to centre of the tyres)
        "min_duty": 0.0,           # floor for any non-zero wheel duty: keeps a turning wheel from stalling (0 = off)
        # Straight-line trim: > 0 when the robot drifts right while driving straight
        # (< 0 when it drifts left); 0.01 = 1 %. Slows the left wheel and speeds up
        # the right one by this fraction. With encoders it scales the measured
        # wheel speeds (a tyre or encoder slightly off), so speed control drives
        # the wheels evenly and /wheel_vels (odometry) follows the real motion;
        # without speed control it scales the drive.
        "trim": 0.0,
        "start_duty": 0.0,         # kick-start duty from rest / on reversing: breaks static friction (0 = off)
        "kick_ms": 150,            # how long the kick-start lasts
        # encoder_drive only: PI wheel speed control from the encoders (dc_drive
        # stays open loop). min_duty / start_duty are not used while it runs.
        "speed_control": True,
        "speed_kp": 2.0,           # duty per m/s of wheel speed error
        "speed_ki": 15.0,          # duty per m of accumulated error
        "speed_i_max": 0.6,        # integrator limit: caps the duty a dead encoder can cause
        "brake": True,             # stop by short-braking the motors (False = coast)
        "invert_left": False,
        "invert_right": False,
        "cmd_timeout": 0.5,        # s; stop motors if no cmd_vel within this
    },

    "encoder": {
        "driver": "irq",           # encoder_<driver>.py; it reads "left" and "right"
        # Classic ESP32 DevKitC: the four GPIOs next to TX/RX on the right
        # header (23, 22, 21, 19), so one ribbon of jumper wires reaches both
        # encoders. For ESP32-S3 apply a config.json from configs/ instead.
        "left": {"a": 19, "b": 21},
        "right": {"a": 22, "b": 23},
        "cpr": 1440,               # encoder counts per *wheel* revolution
        "publish_rate": 20.0,      # Hz for /odom
        "odom_frame": "odom",
        "base_frame": "base_link",
        # Diagonal variances for nav_msgs/Odometry covariance matrices.
        # Non-planar DoF (z, roll, pitch) are fixed at 1e6 (unmeasured).
        "covariance": {
            "pose_xx":   0.001,   # x position variance (m^2)
            "pose_yy":   0.001,   # y position variance (m^2)
            "pose_aa":   0.001,   # yaw variance (rad^2)
            "twist_vv":  0.001,   # linear velocity variance ((m/s)^2)
            "twist_ww":  0.001,   # angular velocity variance ((rad/s)^2)
        },
    },

    # -----------------------------------------------------------------------
    # LD06 lidar (modes.lidar): wired directly to the MCU over UART
    # (lidar TX → MCU RX). Parsed into sensor_msgs/LaserScan and published as
    # /scan (smabo-web shows it; a ROS 2 program outside the phone, such as
    # smabo-ros, can use it for Nav2). Changing the UART pin hot-reloads the
    # subsystem (no reboot). Defaults target the classic ESP32 DevKitC: the
    # adjacent free pads 4/0 on the right header. "tx" is never wired (the LD06
    # only transmits) but is set so the UART does not grab its default TX pin.
    # -----------------------------------------------------------------------
    "lidar": {
        "driver": "ld06",          # lidar_<driver>.py
        "uart": 2,
        "rx": 4,
        "tx": 0,
        "baud": 230400,
        "frame_id": "laser",       # matches smabo_description's lidar frame
        "bins": 360,               # /scan ranges length (1 bin ≈ 1°)
        "range_min": 0.05,
        "range_max": 12.0,
        # turning the lidar's angles into the robot's: ROS angle =
        # (-raw if clockwise else raw) + angle_offset (deg, counter-clockwise
        # positive). LD06/LD19 and YDLIDAR-type lidars measure clockwise.
        # /scan lists the rays in measuring order (a clockwise lidar gives a
        # negative angle_increment), so SLAM can time each ray.
        # If something straight ahead shows up at the left (+90 deg), set -90.
        "clockwise": True,
        "angle_offset": 0.0,
    },

    # -----------------------------------------------------------------------
    # Distance sensors of your own → /range (sensors.py, sensor_example.py).
    # The server stops the LLM's `move` before what they see. name → entry:
    #   "front": {
    #       "driver": "mytof",      # sensor_mytof.py
    #       "x": 0.07, "y": 0.0,    # where it sits: m from base_link, front and left positive
    #       "yaw_deg": 0.0,         # which way it looks, left positive (180 = back)
    #       "max_range": 2.0,       # m
    #       # optional: "fov_deg", "min_range", "rate" (Hz, 5 or more),
    #       # "radiation_type", "enabled", and whatever the driver needs (pins ...)
    #   }
    # Changes apply without a reboot; a new driver file needs one.
    # -----------------------------------------------------------------------
    "sensors": {},
}


def _deep_merge(base, override):
    """Recursively merge ``override`` onto ``base`` without mutating either.

    Parameters
    ----------
    base : dict
        The base mapping whose values are used where not overridden.
    override : dict
        The mapping whose values take precedence; nested dicts are merged
        recursively, and keys present only here are added.

    Returns
    -------
    dict
        A new merged dictionary.
    """
    out = {}
    for k, v in base.items():
        if k in override and isinstance(v, dict) and isinstance(override[k], dict):
            out[k] = _deep_merge(v, override[k])
        elif k in override:
            out[k] = override[k]
        else:
            out[k] = v
    # keys present only in override (e.g. extra arm joints)
    for k, v in override.items():
        if k not in out:
            out[k] = v
    return out


class Config:
    """In-RAM config mirrored to flash, with deep-merge and debounced saves."""

    def __init__(self, path=_PATH):
        """Load ``path`` (if present) merged over the built-in DEFAULTS.

        Parameters
        ----------
        path : str, optional
            Path to the JSON config file in flash (default ``config.json``).
        """
        self._path = path
        self._dirty = False
        self._save_at = None
        self.data = DEFAULTS
        self._load()

    # -- persistence -------------------------------------------------------
    def _load(self):
        """Read the JSON file and deep-merge it over DEFAULTS.

        Falls back to pure DEFAULTS if the file is missing or invalid.

        Returns
        -------
        None
        """
        try:
            with open(self._path) as f:
                stored = json.load(f)
            self.data = _deep_merge(DEFAULTS, stored)
        except (OSError, ValueError):
            self.data = _deep_merge(DEFAULTS, {})

    def _write_now(self):
        """Serialise the live config to flash and clear the dirty flag.

        Returns
        -------
        None
        """
        try:
            with open(self._path, "w") as f:
                json.dump(self.data, f)
            self._dirty = False
        except OSError as e:
            print("config: write failed", e)

    def save_now(self):
        """Flush pending changes to flash immediately (use before reset).

        Returns
        -------
        None
        """
        self._write_now()

    def mark_dirty(self):
        """Flag pending changes and (re)arm the debounce timer for autosave.

        Returns
        -------
        None
        """
        self._dirty = True
        self._save_at = _ticks_ms() + _DEBOUNCE_MS

    async def autosave_task(self):
        """Background loop that flushes pending changes after the debounce.

        Returns
        -------
        None
            Never returns (cancelled or runs for the program lifetime).
        """
        while True:
            await asyncio.sleep_ms(500)
            if self._dirty and self._save_at is not None:
                if _ticks_diff(_ticks_ms(), self._save_at) >= 0:
                    self._write_now()

    # -- dotted-path access ------------------------------------------------
    def get(self, path, default=None):
        """Return the value at a dotted path, or a default if absent.

        Parameters
        ----------
        path : str
            Dotted key path, e.g. ``"dc.pins"``.
        default : object, optional
            Value returned if any segment is missing (default ``None``).

        Returns
        -------
        object
            The value at ``path``, or ``default``.
        """
        node = self.data
        for key in path.split("."):
            if isinstance(node, dict) and key in node:
                node = node[key]
            else:
                return default
        return node

    def update(self, partial):
        """Deep-merge overrides into the live config and schedule a save.

        Parameters
        ----------
        partial : dict
            Nested overrides to merge into the current config.

        Returns
        -------
        None
        """
        self.data = _deep_merge(self.data, partial)
        self.mark_dirty()
