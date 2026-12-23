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
                 /wheel_vels         {left, right (m/s), dt (s)}  → server integrates /odom
                 /joint_states       sensor_msgs/JointState
                 /scan               sensor_msgs/LaserScan
                 /range              sensor_msgs/Range (sensors.py), header.frame_id = its name
                 /pong               std_msgs/String (echo of /ping)
               {"op":"notice","message":"..."}
  inbound      {"op":"publish","topic":"/cmd_vel" | "/joint_trajectory" | "/ping", ...}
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



def _moves_sideways(config):
    """The base's drive (``drive_<name>.py``) says ``LATERAL = True``."""
    name = ((config.get("dc") or {}).get("drive")) or "diff"
    try:
        return bool(getattr(drivers.load("drive", name), "LATERAL", False))
    except Exception:  # noqa: BLE001 - a missing or broken drive file: not sideways
        return False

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
        for topic, msg in robot_info(config, _moves_sideways(config)):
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
