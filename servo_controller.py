"""Generic servo-joint controller.

All joints (head, hands, arm, …) share this one class; the servos themselves
are moved by the servo drivers (servo_bank.py).
Single-point and multi-point JointTrajectory messages are handled uniformly
via load_trajectory() so that MoveIt2 can drive the arm through smooth,
time-respecting motions.

Trajectory execution model
──────────────────────────
load_trajectory() handles both single-point and multi-point JointTrajectory
messages uniformly.  Each point is stored with an absolute wall-clock
deadline (start_ms + time_from_start).  The run() loop advances through the
queue whenever the current time reaches a point's deadline, then updates
_target for the affected joints.  The per-joint max_speed limiter moves
_current smoothly toward _target each tick.

Random motion uses set_angle_deg() which updates _target directly,
bypassing the trajectory queue entirely.

Velocity joints
───────────────
A joint with ``"mode": "velocity"`` (a continuous-rotation servo) has no
position: /joint_command sets its speed (set_velocity). The middle of its pulse
range is "stop", the ends are full speed either way (``max_speed``, deg/s, at
the end). It stops when no command came for 0.5 s, as the wheels do. Such
joints are in ``spinners``, not in ``joints``.

hold() (/emergency_stop) freezes every joint where it is and stops the
velocity joints; nothing moves until release().
"""

import math

from compat import asyncio, ticks_ms as _ticks_ms, ticks_diff as _ticks_diff, clamp as _clamp

_SPIN_TIMEOUT_MS = 500      # a velocity joint stops when no command came for this long


class JointGroup:
    """Drives a named set of servo joints through a servo driver."""

    def __init__(self, servos, joints):
        """Snap every joint to its init_angle and prepare the trajectory queue.

        Parameters
        ----------
        servos : servo_bank.ServoBank
            The servo drivers: ``write(spec, angle)``, ``off(spec)`` and, for
            servos that tell their angle, ``reads(spec)`` and ``read(spec)``.
        joints : dict
            Mapping of joint name to servo spec dict (see ``config._servo``).
        """
        self.servos = servos
        self.spinners = {n: s for n, s in joints.items() if s.get("mode") == "velocity"}
        joints = {n: s for n, s in joints.items() if n not in self.spinners}
        self.joints = joints        # {name: servo_spec_dict}: the joints that have a position
        self._spin_ms = {}          # velocity joint -> when it was last told to turn
        self._held = False          # hold(): nothing moves
        self._target  = {}          # deg — where each joint is heading
        self._current = {}          # deg — last commanded position
        self._traj_queue = []       # [(abs_deadline_ms, {name: deg})]
        self._traj_idx   = 0        # next unprocessed queue entry
        # Transient per-move speed override (deg/s) used by random motion so it
        # can vary speed without touching the configured max_speed. Cleared on
        # the next manual move of that joint.
        self._speed_override = {}
        for name, spec in joints.items():
            init = spec.get("init_angle", 0)
            self._target[name]  = init
            self._current[name] = init
            if spec.get("enabled", True):
                restore = float(spec.get("last_angle", init))
                # a servo that tells its angle stays where it is: it may have
                # been moved by hand, and would jump
                if self._reads(spec):
                    here = self._read(name)
                    if here is not None:
                        restore = here
                self._target[name] = restore
                self._apply(name, restore)
            else:
                self.servos.off(spec)
        for name in self.spinners:
            self._spin(name, 0.0)

    # -- velocity joints ---------------------------------------------------
    def _spin(self, name, frac):
        """Turn a velocity joint at ``frac`` of its full speed (-1 … 1; 0 stops it)."""
        spec = self.spinners[name]
        if not spec.get("enabled", True):
            self.servos.off(spec)
            return
        if spec.get("invert", False):
            frac = -frac
        lo, hi = spec.get("min_angle", -90), spec.get("max_angle", 90)
        self.servos.write(spec, (lo + hi) / 2.0 + _clamp(frac, -1.0, 1.0) * (hi - lo) / 2.0)

    def set_velocity(self, name, rad_s):
        """``/joint_command``: turn a velocity joint at ``rad_s``. Unknown names are ignored."""
        spec = self.spinners.get(name)
        if spec is None or self._held or not isinstance(rad_s, (int, float)):
            return
        full = spec.get("max_speed") or 360.0                   # deg/s at the end of the range
        self._spin(name, rad_s * 180.0 / math.pi / full)
        if rad_s:
            self._spin_ms[name] = _ticks_ms()
        else:
            self._spin_ms.pop(name, None)

    def _stop_idle_spinners(self, now):
        for name, t in list(self._spin_ms.items()):
            if _ticks_diff(now, t) >= _SPIN_TIMEOUT_MS:
                self._spin(name, 0.0)
                del self._spin_ms[name]

    def hold(self):
        """Freeze every joint where it is and stop the velocity joints (/emergency_stop)."""
        self._held = True
        self._traj_queue, self._traj_idx = [], 0
        for name in self._target:
            self._target[name] = self._current[name]
        for name in self.spinners:
            self._spin(name, 0.0)
        self._spin_ms.clear()

    def release(self):
        """Let the joints move again; they stay where they are until told."""
        self._held = False

    # -- low level ---------------------------------------------------------
    def _reads(self, spec):
        return hasattr(self.servos, "reads") and self.servos.reads(spec)

    def _read(self, name):
        """Where the joint really is (deg); None when the servo did not answer."""
        spec = self.joints[name]
        angle = self.servos.read(spec)
        if angle is not None and spec.get("invert", False):
            angle = spec["min_angle"] + spec["max_angle"] - angle
        return angle

    def _apply(self, name, angle_deg):
        """Clamp an angle and send it to the servo.

        Updates the cached current position for the joint.

        Parameters
        ----------
        name : str
            Joint name (must exist in ``self.joints``).
        angle_deg : float
            Desired angle in degrees; clamped to the joint's limits.

        Returns
        -------
        None
        """
        spec  = self.joints[name]
        angle = _clamp(angle_deg, spec["min_angle"], spec["max_angle"])
        # invert: mirror around the midpoint so left/right hand behave symmetrically
        hw    = spec["min_angle"] + spec["max_angle"] - angle if spec.get("invert", False) else angle
        self.servos.write(spec, hw)
        self._current[name] = angle  # store logical angle (pre-inversion)

    # -- single-point API (manual control / random motion) ----------------
    def set_angle_deg(self, name, angle, speed=None):
        """Set a joint's target angle in degrees.

        Unknown joint names are ignored. Disabled joints (``enabled=False``) are
        also ignored so that random motion and vision policies cannot override the
        free state set by ``servos.off()`` in ``__init__``. The follower ramps toward
        the target at ``speed`` (deg/s) when given — a transient override used by
        random motion — otherwise at the joint's configured ``max_speed``. A move
        with an effective speed of 0 is applied immediately. Passing ``speed=None``
        also clears any previous override (so manual moves use the config).

        Parameters
        ----------
        name : str
            Joint name.
        angle : float
            Target angle in degrees; clamped to the joint's limits.
        speed : float, optional
            Per-move speed override in deg/s (default None = use config).

        Returns
        -------
        None
        """
        if name not in self.joints or self._held:
            return
        if not self.joints[name].get("enabled", True):
            return
        self._target[name] = _clamp(
            angle, self.joints[name]["min_angle"], self.joints[name]["max_angle"]
        )
        if speed is None:
            self._speed_override.pop(name, None)
        else:
            self._speed_override[name] = speed
        eff = speed if speed is not None else self.joints[name].get("max_speed", 0)
        if eff <= 0:
            self._apply(name, self._target[name])

    # -- trajectory API (single or multi-point) ----------------------------
    def load_trajectory(self, joint_names, points):
        """Load a JointTrajectory — 1 point or many, handled identically.

        Each point is scheduled at ``ticks_ms() + time_from_start`` and applied
        by :meth:`run` when its deadline passes. A single point with
        ``time_from_start = 0`` is applied on the next tick (≤20 ms), which is
        effectively immediate. Replaces any queued trajectory.

        Parameters
        ----------
        joint_names : list of str
            Joint names corresponding positionally to each point's positions.
        points : list of dict
            JointTrajectory points; each has ``positions`` (radians) and an
            optional ``time_from_start`` with ``sec`` / ``nanosec``.

        Returns
        -------
        None
        """
        if not points or self._held:
            return
        start_ms = _ticks_ms()
        queue = []
        for pt in points:
            tfs   = pt.get("time_from_start") or {}
            t_ms  = int(tfs.get("sec", 0) * 1000
                        + tfs.get("nanosec", 0) // 1_000_000)
            targets = {}
            for name, pos in zip(joint_names, pt.get("positions") or []):
                if name in self.joints:
                    targets[name] = pos * 180.0 / math.pi   # rad → deg
                    self._speed_override.pop(name, None)     # use config speed
            if targets:
                queue.append((start_ms + t_ms, targets))
        self._traj_queue = queue
        self._traj_idx   = 0

    # -- trajectory utilities (used by Robot for angle persistence) -------
    def final_angles(self, joint_names, points):
        """Return clamped angles (deg) for the last trajectory point.

        Used by the orchestrator to persist commanded angles immediately on
        receipt, before the follower task has had a chance to apply them.

        Parameters
        ----------
        joint_names : list of str
            Joint names corresponding positionally to each point's positions.
        points : list of dict
            JointTrajectory points (only the last one is used).

        Returns
        -------
        dict
            ``{name: clamped_deg}`` for enabled joints present in this group.
        """
        if not points:
            return {}
        positions = (points[-1].get("positions")) or []
        out = {}
        for name, pos_rad in zip(joint_names, positions):
            spec = self.joints.get(name)
            if spec and spec.get("enabled", True):
                out[name] = _clamp(
                    pos_rad * 180.0 / math.pi,
                    spec["min_angle"],
                    spec["max_angle"],
                )
        return out

    def inject_current_for_disable(self, joints_patch):
        """Write each joint's current angle into a patch that disables it.

        When a joint is disabled its last commanded angle must be persisted so
        it can be restored on re-enable.  Mutates ``joints_patch`` in place.

        Parameters
        ----------
        joints_patch : dict
            Mapping of joint name to spec-override dict (from a set_config
            payload's ``servos.joints`` subtree).

        Returns
        -------
        None
        """
        for name, jspec in joints_patch.items():
            if isinstance(jspec, dict) and jspec.get("enabled") is False:
                current = self._current.get(name)
                if current is not None:
                    jspec["last_angle"] = current

    # -- state query -------------------------------------------------------
    def get_state(self):
        """Return the angle of every joint, in radians.

        Where the joint is when its servo can tell (left out while it does not
        answer), else where it was last told to be.

        Returns
        -------
        dict
            Mapping of joint name to current angle in radians.
        """
        out = {}
        for n, a in self._current.items():
            if self._reads(self.joints[n]):
                a = self._read(n)
                if a is None:
                    continue
            out[n] = a * math.pi / 180.0
        return out

    # -- async run loop ----------------------------------------------------
    async def run(self, dt=0.02):
        """Run the follower loop: advance the trajectory queue and ramp joints.

        Each tick, points whose deadline has passed update their targets, then
        every joint with a non-zero ``max_speed`` steps toward its target.

        Parameters
        ----------
        dt : float, optional
            Loop period in seconds (default 0.02 = 50 Hz).

        Returns
        -------
        None
            Never returns (cancelled when the servo subsystem restarts).
        """
        while True:
            now = _ticks_ms()
            self._stop_idle_spinners(now)
            if self._held:
                await asyncio.sleep(dt)
                continue

            # Advance through trajectory points whose deadline has passed.
            while self._traj_idx < len(self._traj_queue):
                deadline_ms, targets = self._traj_queue[self._traj_idx]
                if _ticks_diff(now, deadline_ms) >= 0:
                    for name, deg in targets.items():
                        spec = self.joints.get(name)
                        if spec and spec.get("enabled", True):
                            clamped = _clamp(deg, spec["min_angle"], spec["max_angle"])
                            self._target[name] = clamped
                            if spec.get("max_speed", 0) <= 0:
                                self._apply(name, clamped)
                    self._traj_idx += 1
                else:
                    break   # remaining points are still in the future

            # Speed-limited follower: move _current toward _target. A transient
            # override (set by random motion) takes precedence over max_speed.
            for name, spec in self.joints.items():
                if not spec.get("enabled", True):
                    continue
                speed = self._speed_override.get(name, spec.get("max_speed", 0))
                if speed <= 0:
                    continue
                cur  = self._current[name]
                tgt  = self._target[name]
                step = speed * dt
                if abs(tgt - cur) <= step:
                    if cur != tgt:
                        self._apply(name, tgt)
                else:
                    self._apply(name, cur + step if tgt > cur else cur - step)

            await asyncio.sleep(dt)
