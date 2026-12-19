"""Entry point.

Boot order:
  1. load persistent config
  2. bring up WiFi (+ keepalive); if it fails, offer Wi-Fi setup over BLE
  3. start the servo driver (I2C + PCA9685)
  4. connect to smabo-app as a WebSocket client
  5. build the Robot orchestrator and enable the configured modes
  6. run the asyncio event loop forever
"""

try:
    import uasyncio as asyncio
except ImportError:
    import asyncio

from config import Config
from servo_pca9685 import Servos
from ws_client import WSClient
from http_server import ConfigHTTPServer
from robot import Robot
import wifi_manager
import improv


async def amain():
    cfg = Config()

    sta = await wifi_manager.connect(cfg)

    # servo driver (shared by all joints)
    try:
        servos = Servos(cfg)
    except (OSError, ValueError) as e:
        print("PCA9685: 未接続のためサーボ機能を無効化します ({})".format(e))
        servos = None

    robot_ref = {}

    def on_message(text):
        return robot_ref["robot"].on_message(text)

    def on_connect():
        # advertise outbound + subscribe inbound topics, then push config for
        # server odometry. (config itself is set over REST.)
        return robot_ref["robot"].on_server_connect()

    # The server serves the rosbridge handshake at "/"; server.path overrides.
    ws_path = cfg.get("server.path") or "/"
    ws = WSClient(
        host=cfg.get("server.host"),
        port=cfg.get("server.port"),
        path=ws_path,
        on_message=on_message,
        on_connect=on_connect,
    )
    robot = Robot(cfg, servos, ws)
    robot_ref["robot"] = robot

    # Wi-Fi down → let smabo-web send new credentials over Bluetooth (Improv)
    improv.start(cfg, sta)

    asyncio.create_task(ws.run())
    asyncio.create_task(ConfigHTTPServer(robot, cfg.get("http.port")).run())
    robot.start()
    asyncio.create_task(robot.announce_config_url_task())

    asyncio.create_task(cfg.autosave_task())
    asyncio.create_task(wifi_manager.keepalive_task(cfg, sta))

    print("Robot ready. Connecting to server at %s:%d …" % (
        cfg.get("server.host"), cfg.get("server.port")))
    while True:
        await asyncio.sleep(3600)


def run():
    try:
        asyncio.run(amain())
    except KeyboardInterrupt:
        pass
    finally:
        asyncio.new_event_loop()


if __name__ == "__main__":
    run()
