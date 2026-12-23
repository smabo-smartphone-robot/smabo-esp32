"""Minimal async HTTP server exposing the config/mode REST API.

smabo-web reaches it through the server's /devices/smabo-mcu/... relay, or
directly, when its page was served on the local network (origin.py; pages of
other sites get 403):

    GET  /config           → full live config (JSON, wifi.password shown as "****")
    POST /config  {patch}  → deep-merge a config patch (may reboot)
    GET  /config/schema    → what each part's driver lets set (config_schema.py)
    POST /mode    {modes}  → enable/disable subsystems
    GET  /status           → which parts answer now (Robot.status_json)

Real-time control (``/cmd_vel``, ``/joint_trajectory``) and telemetry still
flow over the WebSocket via the server (smabo-app).

The I/O style mirrors ws_client.py (manual reads, ``writer.aclose()``) for
MicroPython compatibility.
"""

import json

from compat import asyncio

from origin import origin_allowed

_STATUS = {200: "OK", 204: "No Content", 400: "Bad Request", 403: "Forbidden", 404: "Not Found"}

_CORS = (
    "Access-Control-Allow-Origin: %s\r\n"
    "Access-Control-Allow-Methods: GET, POST, OPTIONS\r\n"
    "Access-Control-Allow-Headers: Content-Type\r\n"
    "Vary: Origin\r\n"
)


class ConfigHTTPServer:
    """Serves the config/mode REST API by delegating to a Robot instance."""

    def __init__(self, robot, port=80):
        """Store the orchestrator and listen port.

        Parameters
        ----------
        robot : robot.Robot
            Provides ``config_json()``, ``set_config()``, ``set_mode()`` and
            ``status_json()``.
        port : int, optional
            TCP port to listen on (default 80).
        """
        self.robot = robot
        self.port = port
        self._server = None

    async def run(self):
        """Bind the listener and keep the task alive (schedule once in amain)."""
        self._server = await asyncio.start_server(self._handle, "0.0.0.0", self.port)
        print("HTTP config API on :%d" % self.port)
        while True:
            await asyncio.sleep(3600)

    # ------------------------------------------------------------------ #
    # connection handling
    # ------------------------------------------------------------------ #
    async def _handle(self, reader, writer):
        """Parse one request, dispatch it, and close the connection."""
        try:
            req_line = await reader.readline()
            if not req_line:
                return
            parts = req_line.decode().split(" ")
            method = parts[0]
            path = parts[1] if len(parts) > 1 else "/"

            length = 0
            host = origin = None
            while True:
                line = await reader.readline()
                if not line or line == b"\r\n":
                    break
                low = line.decode().lower()
                if low.startswith("content-length:"):
                    try:
                        length = int(low.split(":", 1)[1].strip())
                    except ValueError:
                        length = 0
                elif low.startswith("host:"):
                    host = low.split(":", 1)[1].strip()
                elif low.startswith("origin:"):
                    origin = low.split(":", 1)[1].strip()

            if not origin_allowed(host, origin):
                await self._json(writer, 403, {"error": "forbidden"})
                return
            body = await self._read_exact(reader, length) if length else b""
            await self._route(writer, method, path, body, origin)
        except Exception as e:
            print("http error:", e)
        finally:
            try:
                await writer.aclose()
            except Exception:
                pass

    async def _read_exact(self, reader, n):
        buf = b""
        while len(buf) < n:
            chunk = await reader.read(n - len(buf))
            if not chunk:
                break
            buf += chunk
        return buf

    # ------------------------------------------------------------------ #
    # routing
    # ------------------------------------------------------------------ #
    async def _route(self, writer, method, path, body, origin=None):
        cors = _CORS % origin if origin else ""
        if method == "OPTIONS":           # CORS preflight
            await self._send(writer, 204, "", cors=cors)
            return

        if "?" in path:
            path = path.split("?", 1)[0]

        if path == "/config" and method == "GET":
            await self._json(writer, 200, self.robot.config_json(), cors)

        elif path == "/config" and method == "POST":
            patch = self._parse(body)
            if patch is None:
                await self._json(writer, 400, {"error": "bad json"}, cors)
            else:
                self.robot.set_config(patch)
                await self._json(writer, 200, {"ok": True}, cors)

        elif path == "/config/schema" and method == "GET":
            import config_schema  # only when a settings screen asks
            await self._json(writer, 200, config_schema.schema(self.robot.cfg), cors)

        elif path == "/mode" and method == "POST":
            modes = self._parse(body)
            if modes is None:
                await self._json(writer, 400, {"error": "bad json"}, cors)
            else:
                self.robot.set_mode(modes)
                await self._json(writer, 200, {"ok": True}, cors)

        elif path == "/status" and method == "GET":
            await self._json(writer, 200, self.robot.status_json(), cors)

        else:
            await self._json(writer, 404, {"error": "not found"}, cors)

    def _parse(self, body):
        """Return the decoded JSON body, ``{}`` if empty, or None if invalid."""
        if not body:
            return {}
        try:
            return json.loads(body.decode())
        except (ValueError, UnicodeError):
            return None

    # ------------------------------------------------------------------ #
    # responses
    # ------------------------------------------------------------------ #
    async def _json(self, writer, status, obj, cors=""):
        await self._send(writer, status, json.dumps(obj), "application/json", cors)

    async def _send(self, writer, status, payload, ctype="text/plain", cors=""):
        data = payload.encode() if isinstance(payload, str) else payload
        head = (
            "HTTP/1.1 %d %s\r\n"
            "%s"
            "Content-Type: %s\r\n"
            "Content-Length: %d\r\n"
            "Connection: close\r\n"
            "\r\n"
        ) % (status, _STATUS.get(status, "OK"), cors, ctype, len(data))
        writer.write(head.encode())
        if data:
            writer.write(data)
        await writer.drain()
