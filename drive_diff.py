"""Differential drive (a left and a right wheel): how body speed and wheel
speeds turn into each other. The only base supported now.

This file is also the template for a base of your own (see drivers.py): copy
it to ``drive_<name>.py``, write the parts marked ``---`` and name it in
config.json as ``"dc": {"drive": "<name>"}``. dc_motors.py drives one motor per
name in ``WHEELS``, taken from the motor driver's attribute of that name
(motor_tb6612.py has ``left`` and ``right``), so a base with more wheels also
needs a motor driver with as many outputs.

A base that also moves sideways (mecanum or omni wheels) says ``LATERAL =
True`` and takes the sideways speed as a third argument, ``wheels(vx, wz,
vy)``; set ``dc.max_lateral`` (m/s) too, and ``/mobile_robot_info`` tells it,
so smabo-web and the LLM offer sideways moves. A base without ``LATERAL``
(this one) is called with two and ignores ``linear.y`` of ``/cmd_vel``, as
ROS's diff_drive_controller does.

A base that is not a left and a right wheel cannot report ``/wheel_vels``
(left/right only). This firmware has no ``/odom`` of its own for it: such a
base drives with ``dc_drive`` (``measured`` false), unless you add the
odometry yourself with ``body()``.
"""


class Kinematics:
    # --- 1. the wheels, in the order of the speeds below ---
    WHEELS = ("left", "right")
    LATERAL = False    # True: wheels() also takes vy (m/s, + = left)

    def __init__(self, cfg):
        self.cfg = cfg     # read live: the settings can change while it runs

    def wheels(self, vx, wz):
        """Wheel speeds (m/s, + = forward) for a body speed: ``vx`` forward
        (m/s), ``wz`` counter-clockwise (rad/s)."""
        # --- 2. body speed → wheel speeds ---
        half = self.cfg.get("dc.wheel_separation") / 2.0
        return (vx - wz * half, vx + wz * half)

    def body(self, speeds):
        """The body speed ``(vx, wz)`` for measured wheel speeds."""
        # --- 3. wheel speeds → body speed ---
        left, right = speeds
        return ((left + right) / 2.0, (right - left) / self.cfg.get("dc.wheel_separation"))

    def full_speed(self):
        """The wheel speed (m/s) driven at full duty: the fastest any wheel
        turns at ``dc.max_linear`` and ``dc.max_angular`` together."""
        return (self.cfg.get("dc.max_linear")
                + self.cfg.get("dc.max_angular") * self.cfg.get("dc.wheel_separation") / 2.0)

    def trim(self, speeds, trim):
        """Optional: ``dc.trim`` for driving straight (> 0: slow the left wheel,
        speed up the right one). Leave it out if the base has no use for it."""
        left, right = speeds
        return (left * (1.0 - trim), right * (1.0 + trim))
