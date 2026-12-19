"""Differential drive: from cmd_vel to the duty of each wheel.

Consumes geometry_msgs/Twist (cmd_vel) and applies a dead-man timeout so the
robot stops if commands stop arriving. The motors themselves are driven by the
motor driver (motor_tb6612.py, or the one named in ``dc.driver``).
"""

try:
    import uasyncio as asyncio
except ImportError:
    import asyncio

try:
    import time
    _ticks_ms = time.ticks_ms
    _ticks_diff = time.ticks_diff
except AttributeError:
    import time
    _ticks_ms = lambda: int(time.time() * 1000)
    _ticks_diff = lambda a, b: a - b

import drivers

_COAST = 0.001    # |duty| at or below this coasts the motor (see _Motor.drive)
_HOLD_DUTY = 0.01  # smallest speed-control output: keeps the direction (no brake, no re-kick)
_STOP_SPEED = 1e-4  # m/s; a wheel speed target below this means "stop"


def _clamp(v, lo, hi):
    """Clamp a value to an inclusive range.

    Parameters
    ----------
    v : float
        Value to clamp.
    lo : float
        Lower bound.
    hi : float
        Upper bound.

    Returns
    -------
    float
        ``v`` constrained to ``[lo, hi]``.
    """
    return lo if v < lo else hi if v > hi else v


def _with_min_duty(duty, min_duty):
    """Raise a non-zero duty to at least ``min_duty`` (static-friction floor).

    Low duties (e.g. slow in-place rotation) may not overcome static friction.
    ``dc.min_duty`` lifts any non-zero command to that floor while keeping its
    sign; a duty the motor treats as zero (|duty| <= 0.001, see ``_Motor.drive``)
    stays zero so the robot still stops. 0 disables the floor.

    Parameters
    ----------
    duty : float
        Normalised duty in [-1, 1].
    min_duty : float
        Floor in [0, 1].

    Returns
    -------
    float
        The duty with the floor applied.
    """
    if abs(duty) <= _COAST or min_duty <= 0.0 or abs(duty) >= min_duty:
        return duty
    return min_duty if duty > 0 else -min_duty


class _Motor:
    """One wheel: direction, kick-start and stop, on top of the motor driver."""

    def __init__(self, hw, invert=False):
        """Wrap one motor of the driver.

        Parameters
        ----------
        hw : object
            ``left`` or ``right`` of the driver's ``Motors`` (see
            motor_tb6612.py): ``drive(duty)`` and ``stop(brake)``.
        invert : bool, optional
            If True, flip the sign of every drive command (default False).
        """
        self.hw = hw
        self.invert = invert
        self.error = None                # what the driver raised last (see DiffDrive._check)
        self._dir = 0                    # sign of the last drive, 0 = stopped
        self._kick_from = 0

    def drive(self, value, start_duty=0.0, kick_ms=0, brake=False):
        """Drive the motor at a signed normalised speed.

        Parameters
        ----------
        value : float
            Signed speed in ``[-1.0, 1.0]``; sign selects direction,
            magnitude selects duty. Near-zero stops the motor.
        start_duty : float, optional
            Kick-start: for ``kick_ms`` after the motor starts from rest or
            reverses, the duty is at least this (breaks static friction, which
            needs far more duty than keeping a wheel turning). 0 = off.
        kick_ms : int, optional
            Length of the kick-start.
        brake : bool, optional
            Near-zero short-brakes the motor instead of letting it coast.

        Returns
        -------
        None
        """
        if self.invert:
            value = -value
        if -_COAST <= value <= _COAST:
            self.stop(brake)
            return
        sign = 1 if value > 0 else -1
        now = _ticks_ms()
        if sign != self._dir:            # from rest, or reversing
            self._dir = sign
            self._kick_from = now
        mag = abs(value)
        if start_duty > mag and _ticks_diff(now, self._kick_from) < kick_ms:
            mag = start_duty
        try:
            self.hw.drive(sign * min(mag, 1.0))
        except Exception as e:
            self.error = e

    def stop(self, brake=False):
        """Stop the motor: short-brake, or coast."""
        self._dir = 0
        try:
            self.hw.stop(brake)
        except Exception as e:
            self.error = e


class DiffDrive:
    """Two-wheel differential drive controlled by geometry_msgs/Twist."""

    def __init__(self, cfg):
        """Build both wheels from the ``dc`` config section.

        Parameters
        ----------
        cfg : config.Config
            The shared configuration instance; the ``dc`` section supplies
            the motor driver's settings (pins, PWM frequency) and the inversion flags.
        """
        self.cfg = cfg
        motors = drivers.load("motor", cfg.get("dc.driver") or "tb6612")(cfg.get("dc"))
        self.left = _Motor(motors.left, cfg.get("dc.invert_left"))
        self.right = _Motor(motors.right, cfg.get("dc.invert_right"))
        self._last_cmd_ms = _ticks_ms()
        # Wheel speed control (encoder_drive): target wheel speeds in m/s and
        # the PI integrators, in duty units. See update_speed().
        self.closed_loop = False
        self._target = (0.0, 0.0)
        self._integ = [0.0, 0.0]
        # |integrator| each wheel needed when it last ran: friction learned on
        # the robot, used to start the next run near the right duty
        self._learned = [0.0, 0.0]
        self.on_problem = None      # called with the exception when the motor driver fails, None when it works again
        self._told = False
        self._blind = False         # the encoders failed: see set_feedback()

    def _check(self):
        """A motor that did not take its command stops both, so the robot does
        not go round on the other wheel. The next command tries again."""
        e = self.left.error or self.right.error
        if e is None:
            if self._told:
                self._told = False
                if self.on_problem:
                    self.on_problem(None)
            return
        self.stop()
        self.left.error = self.right.error = None
        if not self._told:
            self._told = True
            if self.on_problem:
                self.on_problem(e)

    def set_feedback(self, ok):
        """Whether the encoders can be read. Under speed control the robot does
        not move without them."""
        if not ok and not self._blind and self._speed_control():
            self.stop()
        self._blind = not ok

    def set_closed_loop(self, on):
        """Switch between open-loop duty mixing and encoder speed control.

        Parameters
        ----------
        on : bool
            True when wheel speeds are measured (encoder_drive) and fed to
            ``update_speed``; also requires ``dc.speed_control`` (default True).

        Returns
        -------
        None
        """
        self.closed_loop = bool(on)
        self._target = (0.0, 0.0)
        self._integ = [0.0, 0.0]

    def _speed_control(self):
        """True if wheel speeds are being regulated from encoder feedback."""
        return self.closed_loop and self.cfg.get("dc.speed_control")

    def _full_duty_speed(self):
        """Wheel speed (m/s) mapped to duty 1.0: ``max_linear + max_angular * sep / 2``."""
        norm = (self.cfg.get("dc.max_linear")
                + self.cfg.get("dc.max_angular") * self.cfg.get("dc.wheel_separation") / 2.0)
        return norm if norm > 0 else 1.0

    def _feedforward(self):
        """Duty per m/s of wheel speed: the open-loop mapping."""
        return 1.0 / self._full_duty_speed()

    def set_cmd_vel(self, linear_x, angular_z):
        """Map a Twist to normalised left/right wheel commands and apply them.

        Also refreshes the dead-man timer so the watchdog keeps the motors
        enabled.

        Parameters
        ----------
        linear_x : float
            Forward velocity command in m/s.
        angular_z : float
            Yaw rate command in rad/s (positive = counter-clockwise).

        Returns
        -------
        None
        """
        sep = self.cfg.get("dc.wheel_separation")
        min_duty = self.cfg.get("dc.min_duty")

        self._last_cmd_ms = _ticks_ms()

        # Differential kinematics for every command, pure spin included, so the
        # robot turns at the commanded rate (Nav2 relies on that). The former
        # pure-spin special case drove |w|/max_angular as duty, which turned
        # ~4x faster than commanded and made Nav2 overshoot and oscillate.
        v_l = linear_x - angular_z * sep / 2.0
        v_r = linear_x + angular_z * sep / 2.0
        if self._speed_control():
            if self._blind:
                return
            self._set_target(v_l, v_r)   # dc.trim is applied to the measured speeds
            self._check()
            return
        trim = self.cfg.get("dc.trim")
        v_l, v_r = v_l * (1.0 - trim), v_r * (1.0 + trim)
        norm = self._full_duty_speed()
        start = self.cfg.get("dc.start_duty")
        kick = int(self.cfg.get("dc.kick_ms"))
        brake = self.cfg.get("dc.brake")
        self.left.drive(_with_min_duty(_clamp(v_l / norm, -1.0, 1.0), min_duty), start, kick, brake)
        self.right.drive(_with_min_duty(_clamp(v_r / norm, -1.0, 1.0), min_duty), start, kick, brake)
        self._check()

    def _set_target(self, v_l, v_r):
        """Set the wheel speed targets (m/s); start or stop the wheels at once.

        A wheel that is stopped, or asked to reverse, starts from the
        feed-forward duty right away instead of waiting for the next encoder
        sample; a zero target brakes it.
        """
        old = self._target
        self._target = (v_l, v_r)
        ff = self._feedforward()
        for i, (motor, v) in enumerate(((self.left, v_l), (self.right, v_r))):
            if abs(v) < _STOP_SPEED:
                self._remember(i)
                motor.stop(self.cfg.get("dc.brake"))
            elif old[i] * v <= 0:            # from rest, or reversing
                self._remember(i)
                self._integ[i] = self._learned[i] if v > 0 else -self._learned[i]
                self._drive(motor, v * ff + self._integ[i])

    def _remember(self, i):
        """Keep the friction the integrator found on the run that just ended."""
        if self._integ[i] != 0.0:
            self._learned[i] = abs(self._integ[i])
        self._integ[i] = 0.0

    def _drive(self, motor, duty):
        """Drive one motor under speed control: no min_duty floor, no kick-start
        (a kick overshoots; the learned integrator starts the wheel instead)."""
        motor.drive(_clamp(duty, -1.0, 1.0), 0.0, 0, self.cfg.get("dc.brake"))

    def update_speed(self, meas_l, meas_r, dt):
        """PI step: correct each wheel's duty from its measured speed.

        duty = ff * target + kp * error + I,   I += ki * error * dt

        ``ff`` is the open-loop mapping (``dc.max_linear``/``max_angular``), so
        the integrator only has to make up for friction and battery voltage. It
        is clamped to ``dc.speed_i_max`` so a dead encoder cannot run a wheel
        at full duty. Called by the wheel publisher after every encoder sample.

        Parameters
        ----------
        meas_l, meas_r : float
            Measured wheel speeds in m/s (+ = forward).
        dt : float
            Seconds since the previous sample.

        Returns
        -------
        None
        """
        if not self._speed_control() or dt <= 0:
            return
        kp = self.cfg.get("dc.speed_kp")
        ki = self.cfg.get("dc.speed_ki")
        i_max = self.cfg.get("dc.speed_i_max")
        ff = self._feedforward()
        for i, (motor, v, m) in enumerate(((self.left, self._target[0], meas_l),
                                           (self.right, self._target[1], meas_r))):
            if abs(v) < _STOP_SPEED:
                continue                      # braked in _set_target / stop
            err = v - m
            # Anti-windup: never let the integrator cancel more than the
            # feed-forward (it would then have to unwind before the wheel moves).
            lo, hi = (-v * ff, i_max) if v > 0 else (-i_max, -v * ff)
            self._integ[i] = _clamp(self._integ[i] + ki * err * dt, lo, hi)
            duty = v * ff + kp * err + self._integ[i]
            # Never drive against the target, and never let the output reach
            # zero: _Motor.drive would brake and then kick-start again next
            # sample, a stop/kick cycle that runs the wheel in bursts.
            sign = 1.0 if v > 0 else -1.0
            if duty * sign < _HOLD_DUTY:
                duty = _HOLD_DUTY * sign
            self._drive(motor, duty)
        self._check()

    def stop(self):
        """Stop both wheels: short-brake by default (``dc.brake``), else coast.

        Braking stops a turning wheel in a fraction of the time coasting takes.

        Returns
        -------
        None
        """
        brake = self.cfg.get("dc.brake")
        self._target = (0.0, 0.0)
        self._remember(0)
        self._remember(1)
        self.left.stop(brake)
        self.right.stop(brake)

    async def watchdog_task(self):
        """Stop the motors whenever no cmd_vel has arrived within the timeout.

        Runs forever, polling every 100 ms; the timeout is read live from
        ``dc.cmd_timeout``.

        Returns
        -------
        None
            Never returns (cancelled by the orchestrator).
        """
        while True:
            timeout_ms = int(self.cfg.get("dc.cmd_timeout") * 1000)
            if _ticks_diff(_ticks_ms(), self._last_cmd_ms) > timeout_ms:
                self.stop()
            await asyncio.sleep_ms(100)
