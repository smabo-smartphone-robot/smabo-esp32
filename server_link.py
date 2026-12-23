"""Messages between smabo-mcu and the server (smabo-app, or smabo_server run on a PC).

The server serves ``ws://<server>:9090`` and takes rosbridge v2.0 JSON frames:

  on connect   advertise the topics below that we publish, subscribe the ones
               we read, then say what we are.
  outbound     {"op":"publish","topic":"<topic>","msg":{...}}
                 /hello              {client, version, protocol, http_port}, once
                                     (http_port: our REST config API)
                 /joint_info, /mobile_robot_info, /sensor_info
                                     what the robot is (robot_info.py)
                 /config             std_msgs/String, our settings minus wifi, for
                                     smabo-web's settings screen
                 /odom               nav_msgs/Odometry, integrated here (odom.py)
                 /joint_states       sensor_msgs/JointState: the servos, and the
                                     wheels (<wheel>_wheel_joint, rad and rad/s)
                 /scan               sensor_msgs/LaserScan
                 /range              sensor_msgs/Range (sensors.py), header.frame_id = its name
                 /sensor_values      smabo_interfaces/SensorValues: sensors that measure
                                     other things (sensors.py)
                 /battery_state      sensor_msgs/BatteryState (batteries.py), location = its name
                 /diagnostics        diagnostic_msgs/DiagnosticArray: a part that does not work
                 /pong               std_msgs/String (echo of /ping)
               {"op":"notice","message":"..."}
  inbound      {"op":"publish","topic":"/cmd_vel" | "/joint_trajectory" | "/joint_command"
                | "/emergency_stop" | "/ping", ...}
               /server/info  {protocol, server, version, ...}: warn if protocol differs

The tables come from smabo-protocol (protocol_gen.py, generated; do not edit
it by hand).

Config and mode themselves are set over REST (http_server.py), not here.
"""

import json

import drivers

# The topic tables and protocol number are generated from smabo-protocol
# (protocol_gen.py); this firmware's version is sent with them on /hello.
from protocol_gen import ADVERTISE, PROTOCOL_VERSION, SUBSCRIBE
from robot_info import robot_info

CLIENT_NAME = "smabo-mcu"
FIRMWARE_VERSION = "0.3.0"



def _drive(config):
    """What the base's drive (``drive_<name>.py``) says: (``LATERAL``, ``WHEELS``)."""
    name = ((config.get("dc") or {}).get("drive")) or "diff"
    try:
        kin = drivers.load("drive", name)
        return bool(getattr(kin, "LATERAL", False)), tuple(getattr(kin, "WHEELS", ("left", "right")))
    except Exception:  # noqa: BLE001 - a missing or broken drive file: two wheels, not sideways
        return False, ("left", "right")

def value_sensors(config):
    """The sensors whose driver measures something other than a distance (it has ``UNITS``)."""
    out = []
    for name, s in ((config.get("sensors") or {}).items()):
        if not (isinstance(s, dict) and s.get("driver")):
            continue
        try:
            if getattr(drivers.load("sensor", s["driver"]), "UNITS", None) is not None:
                out.append(name)
        except Exception:  # noqa: BLE001 - a missing or broken file: taken as a distance sensor
            pass
    return out


class ServerLink:
    """Formats outbound frames for, and parses inbound frames from, the server.

    Parameters
    ----------
    ws : ws_client.WSClient
        The WebSocket client connected to the server.
    """

    def __init__(self, ws):
        self.ws = ws

    def _send(self, frame, must=False):
        self.ws.broadcast(json.dumps(frame), must=must)

    def publish(self, topic, msg, must=False):
        """Publish ``msg`` on ``topic`` (``must``: even when the link is busy).

        ``msg`` is a dict, or already-encoded JSON (bytes / memoryview), which
        is copied into the frame as is: /scan uses this to avoid building a
        large dict and string on the microcontroller's small heap.
        """
        if isinstance(msg, (bytes, bytearray, memoryview)):
            head = '{"op":"publish","topic":"%s","msg":' % topic
            # latest only: a newer one replaces one still waiting to be sent
            self.ws.broadcast((head.encode(), msg, b"}"), key=topic)
            return
        self._send({"op": "publish", "topic": topic, "msg": msg}, must)

    def notice(self, message):
        """Send a human-readable notice (shown in smabo-web)."""
        self._send({"op": "notice", "message": message})

    def send_config(self, config):
        """Say what the robot is, and send the settings for smabo-web.

        Wi-Fi credentials are left out: any program may read this topic.
        """
        lateral, wheels = _drive(config)
        for topic, msg in robot_info(config, lateral, value_sensors(config), wheels):
            self.publish(topic, msg, must=True)
        snapshot = {k: v for k, v in config.items() if k != "wifi"}
        self.publish("/config", {"data": json.dumps(snapshot)}, must=True)

    def handshake(self, config):
        """Run on every (re)connect: advertise, subscribe, say who and what we are."""
        for topic, typ in ADVERTISE:
            self._send({"op": "advertise", "topic": topic, "type": typ}, must=True)
        for topic, typ in SUBSCRIBE:
            self._send({"op": "subscribe", "topic": topic, "type": typ}, must=True)
        self.publish("/hello", {
            "client": CLIENT_NAME, "version": FIRMWARE_VERSION, "protocol": PROTOCOL_VERSION,
            "http_port": (config.get("http") or {}).get("port", 80)}, must=True)
        self.send_config(config)

    def check_server_info(self, msg):
        """``/server/info`` → warning text when the server's protocol differs, else ``None``."""
        info = msg or {}
        protocol = info.get("protocol")
        if protocol is None or protocol == PROTOCOL_VERSION:
            return None
        return ("protocol mismatch: server %s %s speaks %s, smabo-mcu %s speaks %s"
                % (info.get("server"), info.get("version"), protocol,
                   FIRMWARE_VERSION, PROTOCOL_VERSION))

    @staticmethod
    def parse(text):
        """Inbound frame → ``(topic, msg)`` for a publish, else ``None``."""
        try:
            data = json.loads(text)
        except ValueError:
            return None
        if data.get("op") != "publish":
            return None
        return data.get("topic"), data.get("msg") or {}
