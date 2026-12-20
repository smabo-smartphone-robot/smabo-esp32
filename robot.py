"""Orchestrator: wires subsystems together and manages which modes are active.

Talking to the server (topics, handshake, frame format) lives in server_link.py;
config / mode arrive over REST (http_server.py) and are applied here.
"""

try:
    import uasyncio as asyncio
except ImportError:
    import asyncio

try:
    import time
    _ticks_ms = time.ticks_ms
except AttributeError:
    import time
    _ticks_ms = lambda: int(time.time() * 1000)

from servo_controller import JointGroup
from random_motion import RandomMotion
from dc_motors import DiffDrive
from wheel_publisher import WheelPublisher
import drivers
import sensors
from server_link import ServerLink

def _reboot_reasons(config_dict, current=None):
    """Find config keys in a patch that require a full hardware reboot.

    Parameters
    ----------
    config_dict : dict
        A ``set_config`` patch (nested overrides).
    current : dict, optional
        The settings now: a driver named again as it is needs no reboot.

    Returns
    -------
    list of str
        Dot-paths needing a reboot (e.g. ``"dc.pins"``); empty if none.
    """
    reasons = []
    for key in ("i2c", "pca9685", "wifi"):
        if key in config_dict:
            reasons.append(key)
    dc = config_dict.get("dc")
    if isinstance(dc, dict) and "pins" in dc:
        reasons.append("dc.pins")
    enc = config_dict.get("encoder")
    if isinstance(enc, dict):
        for side in ("left", "right"):
            if side in enc:
                reasons.append("encoder.%s" % side)
    current = current or {}
    for key in ("dc", "encoder", "servos"):
        if _changes_driver(config_dict.get(key), current.get(key) or {}):
            reasons.append("%s.driver" % key)
    new = config_dict.get("servos")
    new = new.get("joints") if isinstance(new, dict) else None
    if isinstance(new, dict):
        old = (current.get("servos") or {}).get("joints") or {}
        if any(_changes_driver(s, old.get(n) or {}) for n, s in new.items()):
            reasons.append("servos.joints.driver")
    return reasons


def _changes_driver(patch, current):
    return (isinstance(patch, dict) and "driver" in patch
            and patch["driver"] != current.get("driver"))



WIFI_PASSWORD_MASK = "****"


def drop_masked_wifi_password(patch):
    """Return ``patch`` without a ``wifi.password`` equal to the mask.

    ``GET /config`` shows the password as ``"****"``; a client that sends the
    settings back unchanged must not overwrite the real password with it.
    """
    wifi = patch.get("wifi")
    if isinstance(wifi, dict) and wifi.get("password") == WIFI_PASSWORD_MASK:
        wifi = dict(wifi)
        del wifi["password"]
        patch = dict(patch)
        if wifi:
            patch["wifi"] = wifi
        else:
            del patch["wifi"]
    return patch

class Robot:
    """Top-level orchestrator: owns subsystems, tasks, and message dispatch."""

    def __init__(self, config, servos, ws):
        """Store dependencies and initialise empty subsystem/task state.

        Parameters
        ----------
        config : config.Config
            The shared configuration instance.
        servos : servo_bank.ServoBank
            The servo drivers shared by all joints.
        ws : ws_client.WSClient
            The WebSocket client to the server, used to send outbound messages.
        """
        self.cfg = config
        self.servos = servos
        self.ws = ws
        self.link = ServerLink(ws)
        self._protocol_warning = None   # last /server/info mismatch (warn once)

        self.servo_group   = None   # JointGroup for all servos
        self.random_motion = None   # RandomMotion instance
        self.drive         = None   # DiffDrive
        self.encoders      = None
        self.wheel_pub     = None
        self.lidar         = None   # Ld06 → /scan
        self.sensors       = []     # the user's distance sensors → /range
        self._drive_mode   = None   # "encoder" | "dc" | None: what apply_modes last started

        self._tasks = {}
        self._problems = {}         # part -> why it does not work (told on every connect)
        if servos is not None:
            servos.on_problem = lambda name, e: self._problem("servo " + name, e)
            for name, e in getattr(servos, "failed", {}).items():
                if name == "pca9685" and isinstance(e, OSError):
                    print("PCA9685: 未接続のためサーボ機能を無効化します ({})".format(e))
                else:
                    self._problem("servo " + name, e)

    # ------------------------------------------------------------------ #
    # helpers
    # ------------------------------------------------------------------ #
    def publish(self, topic, msg):
        """Publish to the server on the canonical ``topic`` (see server_link.py)."""
        self.link.publish(topic, msg)

    def _notice(self, message):
        """Send a human-readable notice to smabo-web via the server."""
        self.link.notice(message)

    def _problem(self, part, e):
        """A part does not work (``e``): say so, and go on without it. None: it works again."""
        if e is None:
            self._problems.pop(part, None)
            return
        text = "%s does not work: %r" % (part, e)
        if self._problems.get(part) == text:
            return
        self._problems[part] = text
        print(text)
        self._notice(text)

    def _config_for_server(self):
        """The settings, with ``reads_position`` on the joints whose servos tell
        their angle (the server then takes /joint_states as measured)."""
        data = self.cfg.data
        joints = (data.get("servos") or {}).get("joints") or {}
        reads = getattr(self.servos, "reads", None)
        if reads is None or not any(reads(s) for s in joints.values()):
            return data
        data = dict(data)
        data["servos"] = dict(data["servos"])
        data["servos"]["joints"] = {
            n: dict(s, reads_position=True) if reads(s) else s for n, s in joints.items()}
        return data

    def sync_config_to_server(self):
        """Send the config snapshot to the server (its odometry needs the wheel
        geometry / covariance / frame names). Called on every server (re)connect
        and after each REST config/mode change."""
        self.link.send_config(self._config_for_server())

    def on_server_connect(self):
        """WSClient ``on_connect`` hook: advertise, subscribe, send config."""
        self.link.handshake(self._config_for_server(), self.config_url())
        if self._lidar_alive():
            self._problem("lidar driver", None)
        for text in self._problems.values():
            self._notice(text)

    def config_url(self):
        """Our REST base URL (``http://<STA ip>:<http.port>``), or None offline."""
        try:
            import network
            ip = network.WLAN(network.STA_IF).ifconfig()[0]
        except Exception:
            return None
        if not ip or ip == "0.0.0.0":
            return None
        port = self.cfg.get("http.port")
        return "http://%s" % ip if port == 80 else "http://%s:%d" % (ip, port)

    async def announce_config_url_task(self, interval=5.0):
        """Repeat /config_url so a smabo-web that connects later still gets it."""
        while True:
            await asyncio.sleep(interval)
            self.link.send_config_url(self.config_url())

    # ------------------------------------------------------------------ #
    # config / mode REST API (called by http_server.ConfigHTTPServer)
    # ------------------------------------------------------------------ #
    def config_json(self):
        """Return the full live config dict (for ``GET /config``).

        Returns
        -------
        dict
            The current configuration, with ``wifi.password`` replaced by
            ``"****"`` (write-only: never sent back out).
        """
        data = dict(self.cfg.data)
        wifi = data.get("wifi")
        if isinstance(wifi, dict) and "password" in wifi:
            wifi = dict(wifi)
            if wifi["password"]:
                wifi["password"] = WIFI_PASSWORD_MASK
            data["wifi"] = wifi
        return data

    def status_json(self):
        """Which parts answer now (for ``GET /status``).

        True: it answers. False: it should but does not. None: it cannot be
        told (its mode is off, or the wheels have not turned yet). Servos and
        DC motors send nothing back, so they are not listed.

        Returns
        -------
        dict
            ``servo_driver`` (the servo drivers answer), ``lidar`` (its data arrives),
            ``encoders`` (``{"left", "right"}``: have counted since the mode
            was turned on), ``sensors`` (the user's, by name) and ``modes``.
        """
        modes = self.cfg.get("modes") or {}
        enc = self.encoders if modes.get("encoder_drive") else None
        return {
            "servo_driver": self.servos is not None and self.servos.alive(),
            "lidar": self._lidar_alive() if modes.get("lidar") else None,
            "encoders": {
                "left":  True if enc and getattr(enc[0], "moved", False) else None,
                "right": True if enc and getattr(enc[1], "moved", False) else None,
            },
            "sensors": {s.name: s.ok for s in self.sensors},
            "modes": modes,
        }

    def set_config(self, patch):
        """Apply a config patch from REST, then resync server (``POST /config``).

        Parameters
        ----------
        patch : dict
            A ``set_config`` patch (nested overrides).

        Returns
        -------
        None
        """
        patch = drop_masked_wifi_password(patch or {})
        if not patch:
            return
        self._on_set_config(patch)
        self.sync_config_to_server()

    def set_mode(self, partial):
        """Apply a partial mode update from REST, then resync server (``POST /mode``).

        Parameters
        ----------
        partial : dict
            Mode flags to override (unspecified flags keep their value).

        Returns
        -------
        None
        """
        self.apply_modes(self._merged_modes(partial or {}))
        self.sync_config_to_server()

    # ------------------------------------------------------------------ #
    # task lifecycle
    # ------------------------------------------------------------------ #
    def _spawn(self, name, coro):
        """Start a coroutine as a named task, ignoring duplicates.

        Parameters
        ----------
        name : str
            Unique task name; if already present, ``coro`` is not started.
        coro : coroutine
            The coroutine to schedule.

        Returns
        -------
        None
        """
        if name in self._tasks:
            return
        self._tasks[name] = asyncio.create_task(coro)

    def _kill(self, name):
        """Cancel and forget the named task if it exists.

        Parameters
        ----------
        name : str
            The task name to cancel.

        Returns
        -------
        None
        """
        t = self._tasks.pop(name, None)
        if t is not None:
            try:
                t.cancel()
            except Exception:
                pass

    def _kill_prefix(self, prefix):
        """Cancel every task whose name starts with a prefix.

        Parameters
        ----------
        prefix : str
            The task-name prefix to match (e.g. ``"random_"``).

        Returns
        -------
        None
        """
        for name in [k for k in self._tasks if k.startswith(prefix)]:
            self._kill(name)

    # ------------------------------------------------------------------ #
    # servo subsystem (all joints: head, hands, arm, …)
    # ------------------------------------------------------------------ #
    def _teardown_servos(self):
        """Cancel all servo tasks and drop the JointGroup / RandomMotion.

        Returns
        -------
        None
        """
        self._kill("servo_follower")
        self._kill("servo_persist")
        self._kill("joint_states")
        self._kill_prefix("random_")   # one task per group: random_<name>
        self.servo_group   = None
        self.random_motion = None

    def enable_servos(self, on):
        """Start or tear down the servo subsystem.

        When enabled, (re)creates the JointGroup if needed and spawns the
        follower, one task per random group, and the joint_states publisher.

        Parameters
        ----------
        on : bool
            True to start the subsystem, False to tear it down.

        Returns
        -------
        None
        """
        if on:
            joints = self.servos.joints(self.cfg.get("servos.joints")) if self.servos else {}
            if not joints:
                print("サーボ: 使えるサーボドライバーがないためスキップします")
                return
            if self.servo_group is None:
                self.servo_group   = JointGroup(self.servos, joints)
                self.random_motion = RandomMotion(self.servo_group, self.cfg)
            self._spawn("servo_follower", self.servo_group.run())
            self._spawn("servo_persist",  self._persist_angles_task())
            # one independent task per random group
            for g in (self.cfg.get("servos.random_groups") or []):
                gname = g.get("name", "")
                self._spawn("random_%s" % gname,
                            self.random_motion.run_group(gname))
            self._spawn("joint_states", self._joint_states_task())
        else:
            self._teardown_servos()

    # ------------------------------------------------------------------ #
    # drive subsystem
    # ------------------------------------------------------------------ #
    def _teardown_drive(self):
        """Cancel drive/odom tasks, stop the motors and drop all drive objects.

        Returns
        -------
        None
        """
        self._kill("drive_wd")
        self._kill("odom")
        if self.drive is not None:
            self.drive.stop()
        self.drive    = None
        self.encoders  = None
        self.wheel_pub = None

    def enable_drive(self, with_encoder):
        """Start the differential drive, optionally with wheel feedback.

        Creates the DiffDrive (and, if requested, the encoders/wheel publisher)
        on first use and spawns the watchdog (and wheel_vel publisher) tasks.

        Parameters
        ----------
        with_encoder : bool
            If True, also create encoders and publish ``/wheel_vels``.

        Returns
        -------
        bool
            False when a driver does not start: the robot does not drive then.
        """
        part = "motor driver"
        try:
            if self.drive is None:
                self.drive = DiffDrive(self.cfg)
                self.drive.on_problem = lambda e: self._problem("motor driver", e)
            self._problems.pop(part, None)
            part = "encoder driver"
            if with_encoder and self.encoders is None:
                Encoder = drivers.load("encoder", self.cfg.get("encoder.driver") or "irq")
                self.encoders = (Encoder(self.cfg.get("encoder.left")),
                                 Encoder(self.cfg.get("encoder.right")))
                self._problems.pop(part, None)
        except Exception as e:
            self._problem(part, e)
            self._teardown_drive()
            return False
        # encoder_drive regulates wheel speed from the encoders; dc_drive is open loop
        self.drive.set_closed_loop(with_encoder)
        self._spawn("drive_wd", self.drive.watchdog_task())
        if with_encoder:
            if self.wheel_pub is None:
                self.wheel_pub = WheelPublisher(self.cfg, self.encoders[0], self.encoders[1],
                                                self.drive.update_speed, self._encoders_read)
            self._spawn("odom", self.wheel_pub.run(self.publish))
        return True

    def _encoders_read(self, error):
        """WheelPublisher: the encoders could be read, or not (the exception)."""
        if self.drive is not None:
            self.drive.set_feedback(error is None)
        self._problem("encoder driver", error)

    def disable_drive(self):
        """Stop drive tasks and motors but keep the DiffDrive object for reuse.

        Returns
        -------
        None
        """
        self._kill("drive_wd")
        self._kill("odom")
        if self.drive is not None:
            self.drive.stop()

    # ------------------------------------------------------------------ #
    # lidar subsystem (LD06 → /scan)
    # ------------------------------------------------------------------ #
    def _teardown_lidar(self):
        """Cancel the scan task and release the LD06 UART."""
        self._kill("scan")
        self._drop_lidar()

    def _drop_lidar(self):
        lidar, self.lidar = self.lidar, None
        try:
            if hasattr(lidar, "deinit"):
                lidar.deinit()
        except Exception as e:
            print("lidar: deinit failed:", e)

    def _open_lidar(self):
        try:
            self.lidar = drivers.load("lidar", self.cfg.get("lidar.driver") or "ld06")(self.cfg)
        except Exception as e:
            self._problem("lidar driver", e)

    def _lidar_alive(self):
        try:
            return self.lidar is not None and bool(self.lidar.alive())
        except Exception:
            return False

    async def _lidar_task(self):
        """Run the lidar's driver; one that fails is started again."""
        while True:
            if self.lidar is None:
                self._open_lidar()
            if self.lidar is not None:
                try:
                    await self.lidar.run(self.publish)
                except Exception as e:
                    self._problem("lidar driver", e)
                    self._drop_lidar()
            await asyncio.sleep(2)

    def enable_lidar(self, on):
        """Start or tear down the LD06 /scan publisher.

        Parameters
        ----------
        on : bool
            True to open the UART and publish ``/scan``, False to tear down.
        """
        if on:
            if self.lidar is None:
                self._open_lidar()
            self._spawn("scan", self._lidar_task())
        else:
            self._teardown_lidar()

    # ------------------------------------------------------------------ #
    # distance sensors (the "sensors" settings → /range)
    # ------------------------------------------------------------------ #
    def restart_sensors(self):
        """(Re)start the distance sensors named in the settings."""
        self._kill_prefix("range_")
        for s in self.sensors:
            s.deinit()
        self.sensors = sensors.from_config(self.cfg.get("sensors"))
        for s in self.sensors:
            self._spawn("range_" + s.name, s.run(self.publish, self._notice))

    # ------------------------------------------------------------------ #
    # mode management
    # ------------------------------------------------------------------ #
    def apply_modes(self, modes):
        """Enable/disable subsystems to match ``modes`` and persist the result.

        Enforces the dc_drive / encoder_drive exclusivity (encoder wins) and
        writes the resolved modes back to config.

        Parameters
        ----------
        modes : dict
            Desired mode flags (``servos``, ``dc_drive``, ``encoder_drive``);
            mutated in place to apply the exclusivity rule.

        Returns
        -------
        None
        """
        if modes.get("encoder_drive") and modes.get("dc_drive"):
            modes["dc_drive"] = False

        self.enable_servos(modes.get("servos", False))
        self.enable_lidar(modes.get("lidar", False))

        # Restart the drive only when its mode changes, so toggling servos or
        # the lidar does not stop a robot that is driving.
        drive_mode = ("encoder" if modes.get("encoder_drive")
                      else "dc" if modes.get("dc_drive") else None)
        if drive_mode != self._drive_mode:
            self.disable_drive()
            if drive_mode is not None and not self.enable_drive(with_encoder=(drive_mode == "encoder")):
                drive_mode = None            # the next change of modes tries again
            self._drive_mode = drive_mode

        self.cfg.update({"modes": modes})

    def start(self):
        """Apply the persisted modes once at boot.

        Returns
        -------
        None
        """
        self.apply_modes(dict(self.cfg.get("modes")))
        self.restart_sensors()

    # ------------------------------------------------------------------ #
    # config hot-reload
    # ------------------------------------------------------------------ #
    def _reload_subsystems(self, changed_keys):
        """Restart the subsystems affected by changed top-level config keys.

        Only restarts a subsystem if its corresponding mode is active.

        Parameters
        ----------
        changed_keys : list of str
            Top-level config keys that changed (e.g. ``"servos"``, ``"dc"``).

        Returns
        -------
        None
        """
        modes = self.cfg.get("modes")
        for key in changed_keys:
            if key == "servos":
                if modes.get("servos"):
                    self._teardown_servos()
                    self.enable_servos(True)

            elif key == "dc":
                if modes.get("dc_drive") or modes.get("encoder_drive"):
                    self._teardown_drive()
                    self.enable_drive(with_encoder=bool(modes.get("encoder_drive")))

            elif key == "encoder":
                if modes.get("encoder_drive"):
                    self._teardown_drive()
                    self.enable_drive(with_encoder=True)

            elif key == "lidar":
                if modes.get("lidar"):
                    self._teardown_lidar()
                    self.enable_lidar(True)

            elif key == "sensors":
                self.restart_sensors()

    # ------------------------------------------------------------------ #
    # angle persistence (survive power cycle)
    # ------------------------------------------------------------------ #
    async def _persist_angles_task(self, interval=2.0):
        """Periodically snapshot current joint angles into the config as
        ``last_angle`` so they survive a power cycle.

        Writes only when at least one angle has changed by more than 0.5°
        since the previous snapshot to minimise flash wear.

        Parameters
        ----------
        interval : float, optional
            Seconds between snapshots (default 2).

        Returns
        -------
        None
            Never returns (cancelled when the servo subsystem restarts).
        """
        last_saved = {}
        while True:
            await asyncio.sleep(interval)
            if self.servo_group is None:
                continue
            patch = {}
            for name, angle in self.servo_group._current.items():
                spec = self.servo_group.joints.get(name) or {}
                if not spec.get("enabled", True):
                    continue
                if abs(last_saved.get(name, angle + 1.0) - angle) > 0.5:
                    patch[name] = {"last_angle": angle}
                    last_saved[name] = angle
            if patch:
                self.cfg.update({"servos": {"joints": patch}})

    # ------------------------------------------------------------------ #
    # /joint_states publisher (required by MoveIt2)
    # ------------------------------------------------------------------ #
    async def _joint_states_task(self):
        """Publish sensor_msgs/JointState for all servos at the configured rate.

        Idle-polls when the rate is 0 or the servo subsystem is absent.

        Returns
        -------
        None
            Never returns (cancelled when the servo subsystem restarts).
        """
        while True:
            rate = self.cfg.get("servos.joint_states_rate")
            if rate > 0 and self.servo_group is not None:
                state  = self.servo_group.get_state()   # {name: rad}
                now_ms = _ticks_ms()
                stamp  = {"sec": now_ms // 1000,
                           "nanosec": (now_ms % 1000) * 1_000_000}
                self.publish("/joint_states", {
                    "header":   {"stamp": stamp, "frame_id": ""},
                    "name":     list(state.keys()),
                    "position": list(state.values()),
                    "velocity": [0.0] * len(state),
                    "effort":   [0.0] * len(state),
                })
            await asyncio.sleep(1.0 / rate if rate > 0 else 0.05)

    # ------------------------------------------------------------------ #
    # reboot helper
    # ------------------------------------------------------------------ #
    async def _reboot_after(self, ms, reasons):
        """Notify clients, wait so the frame flushes, then hard-reset the MCU.

        Parameters
        ----------
        ms : int
            Delay in milliseconds before resetting (lets the notice flush).
        reasons : list of str
            Config dot-paths that triggered the reboot (for the notice text).

        Returns
        -------
        None
            Does not return on hardware (the board resets).
        """
        self._notice("Rebooting to apply pin/hw changes: " + ", ".join(reasons))
        await asyncio.sleep_ms(ms)
        try:
            import machine
            machine.reset()
        except ImportError:
            print("(off-target) would reboot now:", reasons)

    # ------------------------------------------------------------------ #
    # inbound message handling
    # ------------------------------------------------------------------ #
    def on_message(self, text):
        """Handle one inbound WebSocket frame: only ``publish`` ops are used
        (config and mode come over REST); anything else is ignored."""
        parsed = ServerLink.parse(text)
        if parsed is not None:
            self._on_publish(*parsed)

    def _merged_modes(self, partial):
        """Overlay a partial mode update onto the current modes.

        Parameters
        ----------
        partial : dict
            Mode flags to override (unspecified flags keep their value).

        Returns
        -------
        dict
            A new dict of the merged mode flags.
        """
        modes = dict(self.cfg.get("modes"))
        modes.update(partial)
        return modes

    def _on_set_config(self, config_dict):
        """Persist a config patch, then reboot or hot-reload as appropriate.

        Pin/bus changes save immediately and schedule a reboot; everything
        else triggers a targeted subsystem reload.

        Parameters
        ----------
        config_dict : dict
            The ``set_config`` patch (nested overrides).

        Returns
        -------
        None
        """
        # When a servo is being disabled, inject its current angle as last_angle
        # so it is persisted to flash and restored on the next enable.
        if "servos" in config_dict and self.servo_group is not None:
            joints_patch = (config_dict.get("servos") or {}).get("joints") or {}
            if isinstance(joints_patch, dict):
                self.servo_group.inject_current_for_disable(joints_patch)

        reasons = _reboot_reasons(config_dict, self.cfg.data)

        self.cfg.update(config_dict)
        self.cfg.save_now()  # flush immediately; debounce only applies to angle persist
        if reasons:
            asyncio.create_task(self._reboot_after(500, reasons))
        else:
            self._reload_subsystems(list(config_dict.keys()))

    def _on_publish(self, topic, msg):
        """Route an inbound ``publish`` to the drive or servo subsystem by topic.

        Parameters
        ----------
        topic : str
            The published topic (``/cmd_vel``, ``/joint_trajectory`` or ``/ping``).
        msg : dict
            The ROS message payload for that topic.

        Returns
        -------
        None
        """
        if topic == "/cmd_vel":
            if self.drive is not None:
                lin = (msg.get("linear")  or {}).get("x", 0.0)
                ang = (msg.get("angular") or {}).get("z", 0.0)
                self.drive.set_cmd_vel(lin, ang)

        elif topic == "/joint_trajectory":
            names  = msg.get("joint_names") or []
            points = msg.get("points") or []
            if names and points and self.servo_group is not None:
                self.servo_group.load_trajectory(names, points)
                # Persist the final commanded angle immediately so a power cut
                # within the persist-task window still restores correctly.
                patch = {n: {"last_angle": a}
                         for n, a in self.servo_group.final_angles(names, points).items()}
                if patch:
                    self.cfg.update({"servos": {"joints": patch}})

        elif topic == "/server/info":
            warning = self.link.check_server_info(msg)
            if warning and warning != self._protocol_warning:
                print(warning)
                self.link.notice(warning)       # shown in smabo-web
            self._protocol_warning = warning

        elif topic == "/ping":
            # Application-level echo so smabo-web can measure end-to-end WS
            # reachability (web → server → ESP32 → server → web). Mirror the
            # payload back on /pong unchanged; publish() adds the /esp32 prefix.
            # std_msgs/String shape: {"data": "<token>"} (an opaque token the
            # web side matches to compute the round-trip time).
            self.publish("/pong", {"data": (msg or {}).get("data", "")})
