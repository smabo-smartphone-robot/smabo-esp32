# smabo-mcu

*English / [日本語](./README.md)*

<p align="center">
  <img src="docs/images/motion.gif" alt="Hands, neck, mobile robot and robot arm" width="880"><br>
  <b>One microcontroller (ESP32 by default) moves the hands, neck, wheels and arm</b>
</p>

> **smabo** is a palm-sized smartphone robot: your phone becomes its face and sensors, and it snaps together like blocks without tools.
> This repository is the microcontroller firmware (MicroPython). The default microcontroller is the ESP32. How to use it: [build guide](https://smabo-smartphone-robot.github.io/en/guides/smabo-mcu/). Other repositories: [smabo-smartphone-robot](https://github.com/smabo-smartphone-robot).

Robot firmware for microcontrollers (MicroPython). The default microcontroller is the ESP32.

It connects to the server (smabo-app on the phone) as a WebSocket client and drives the motors and servos from JSON commands. It integrates the pose and heading from the encoders and sends them on `/odom` (the wheels' angles and speeds go on `/joint_states` too).

Settings (config / mode) are read and written not over WebSocket but through the **REST API** the microcontroller serves (`http_server.py`). smabo-web sends them through the server. Real-time control and telemetry use the WebSocket through the server.

## Where it fits

The orange box is this repository. the microcontroller connects to the server in the phone (smabo-app), drives the motors and servos on its commands and sends sensor values.

```mermaid
flowchart LR
  subgraph phone["📱 phone"]
    app["📱 smabo-app<br/>face, sensors, speech, vision"]
    server["server :9090<br/>(inside the app)"]
  end
  web["🖥️ smabo-web<br/>browser"]
  esp["🔌 smabo-mcu<br/>motors, servos, LiDAR"]
  ext["🤖 extensions (programs on a PC)<br/>smabo-ros etc."]
  app <-->|WebSocket| server
  web <-->|WebSocket| server
  esp <-->|WebSocket| server
  ext <-->|WebSocket| server
  app -.->|"camera (WebRTC)"| web
  classDef here fill:#fde7c8,stroke:#d9822b,stroke-width:3px,color:#222
  class esp here
```


## What it drives

From the left: hands, neck, mobile robot with encoders, robot arm, and navigation (with a LiDAR). How to build and wire them is in the [guides](https://smabo-smartphone-robot.github.io/en/).

![Robots smabo-mcu drives](docs/images/robots.jpg)

## Requirements

- ESP32 (DevKit / S3)
- MicroPython v1.22 or later
- Connected hardware: PCA9685 (servos), TB6612FNG (DC motors)

## Setup

### 1. Flash MicroPython

Download the `.bin` for your board from [micropython.org](https://micropython.org/download/ESP32_GENERIC/) and flash it with `esptool`.

```bash
esptool.py --port /dev/ttyUSB0 erase_flash
esptool.py --port /dev/ttyUSB0 write_flash -z 0x1000 ESP32_GENERIC-*.bin
```

### 2. Create the Wi-Fi settings file

```bash
# choose the template for your board
cp configs/config.esp32-classic.json config.json
# change the SSID and password to match your network
```

Minimal `config.json`:

```json
{
    "wifi": {
        "ssid": "YOUR-SSID",
        "password": "YOUR-PASSWORD"
    },
    "server": {
        "host": "smabo-app.local",
        "port": 9090
    }
}
```

Set `server.host` to the name or IP of the server (the phone running smabo-app). smabo-app answers to the name `smabo-app.local`, so this usually needs no change. Settings you leave out use the DEFAULTS in `config.py`.

### 3. Copy the files

Write the files with `mpremote`, `rshell` or `ampy`.

```bash
# mpremote example (copy all files at once)
mpremote connect /dev/ttyUSB0 cp config.json :
mpremote connect /dev/ttyUSB0 cp *.py :
```

### 4. Check that it starts

```bash
mpremote connect /dev/ttyUSB0 repl
# Ctrl+D for a soft reset → check the Wi-Fi and server connections in the serial log
```

### Setting Wi-Fi over Bluetooth (Improv)

If it cannot join Wi-Fi at startup, the microcontroller advertises over Bluetooth under its hostname (with `smabo-` in front when it does not start with it; `smabo-mcu` by default) and waits. Press **Find smabo-mcu** under "smabo-mcu Wi-Fi setup over Bluetooth" in smabo-web's settings (or the smabo-mcu template) and send the SSID and password. The microcontroller tries to connect; if it succeeds, it saves them to `config.json` and returns the URL of its settings API. smabo-web sets that URL as the microcontroller host.

- It is the BLE version of [Improv Wi-Fi](https://www.improv-wifi.com/ble/), so other Improv tools can set it up too.
- The browser must be Chrome or Edge, with the page opened over `https://` or `http://localhost` (a Web Bluetooth restriction).
- Bluetooth is on only while Wi-Fi is not connected. It stops 10 seconds after setup. A microcontroller that is connected cannot have its Wi-Fi changed over Bluetooth (use the settings API or `config.json`).
- While it is not on Wi-Fi, anyone nearby can send it Wi-Fi settings. If that is a concern, turn it off with `"improv": {"enabled": false}`.

## Modules

| File | Role |
|------|------|
| `main.py` | Entry point, asyncio event loop |
| `config.py` | Persistent settings (RAM + config.json, debounced saving) |
| `config_rules.py` | Rules about the settings (which changes need a reboot, the Wi-Fi password is never sent back) |
| `board.py`・`board_esp32.py`・`board_example.py` | What differs between microcontroller boards (default pins, bringing up the Wi-Fi radio). `sys.platform` picks `board_<name>.py`. `board_example.py` is the template for adding another microcontroller |
| `compat.py` | What differs between MicroPython and desktop Python (the tests): asyncio and the clock, and small shared helpers |
| `wifi_manager.py` | Wi-Fi connection and reconnection |
| `improv.py` | Bluetooth setup when Wi-Fi is not connected (Improv Wi-Fi) |
| `ws_client.py` | RFC 6455 WebSocket client (connects and reconnects to the server; no external libraries) |
| `http_server.py` | REST API server for config/mode |
| `config_schema.py` | What `GET /config/schema` returns (for each part, the drivers there are and the settings of the one in use) |
| `robot.py` | Orchestrator (starting and stopping subsystems, modes, handling received commands) |
| `tasks.py` | Named asyncio tasks (start once, stop by name) |
| `server_link.py` | Talking to the server (advertise / subscribe, publish, parsing received frames) |
| `robot_info.py` | Settings → what the robot is, in the common form (`/joint_info`, `/mobile_robot_info`, `/sensor_info`) |
| `protocol_gen.py` | Topic table and protocol number (generated by smabo-protocol's `gen.py`; do not edit) |
| `servo_controller.py` | JointGroup (shared by all servos: trajectories, speed and angle limits) |
| `servo_pca9685.py` | Servo driver: angle → PCA9685 pulse |
| `pca9685.py` | The PCA9685 chip itself (I2C) |
| `random_motion.py` | Random motion per group |
| `dc_motors.py` | Wheeled drive (cmd_vel, wheel speed control, dead-man stop) |
| `drive_diff.py` | Kinematics of a left and a right wheel (body speed ↔ wheel speeds); the only base supported now; it ignores the sideways speed |
| `motor_tb6612.py` | Motor driver: duty → TB6612 pins |
| `encoder_irq.py` | Encoder driver: counting with GPIO interrupts |
| `wheel_publisher.py` | Encoders → the integrated `/odom` and the wheels' `/joint_states` (angles and speeds) |
| `odom.py` | Integrates the body speed into the pose and heading (`/odom`) |
| `lidar_ld06.py` | LD06 LiDAR (UART direct) → `/scan` (sensor_msgs/LaserScan). Sensor input for Nav2 |
| `drivers.py` | Loads the driver of a part by the name in the settings ([Using other motors, servos, encoders or lidars](#using-other-motors-servos-encoders-or-lidars)) |
| `servo_bank.py` | Brings the servo drivers in use together (each joint can have its own) |
| `motor_example.py`, `servo_example.py`, `encoder_example.py`, `lidar_example.py` | Templates for motor, servo, encoder and lidar drivers |
| `sensors.py` | Distance sensors you add → `/range` (sensor_msgs/Range) ([Adding a sensor](#adding-a-sensor)) |
| `sensor_example.py` | Template for a distance sensor driver (with an example that sends values other than distances) |
| `batteries.py` | Battery voltage → `/battery_state` ([Adding a battery](#adding-a-battery)) |
| `battery_adc.py` | Battery driver: reads a divided voltage with the ADC. Also the template for other batteries |

How the files fit together:

```mermaid
flowchart TB
  main["main.py"] --> wifi["wifi_manager.py"]
  main -.->|"when Wi-Fi fails"| improv["improv.py<br/>Bluetooth"]
  main --> http["http_server.py<br/>REST :80"]
  main --> robot["robot.py"]
  http --> cfg["config.py<br/>config.json"]
  robot --> link["server_link.py"] --> ws["ws_client.py"] <-->|WebSocket| srv["server (smabo-app)"]
  robot --> servo["servo_controller.py"] --> bank["servo_bank.py"] --> sdrv["servo_pca9685.py"] --> pca["pca9685.py<br/>servos"]
  robot --> rnd["random_motion.py"]
  robot --> dc["dc_motors.py"] --> mdrv["motor_tb6612.py<br/>DC motors"]
  robot --> enc["encoder_irq.py"]
  robot --> wheel["wheel_publisher.py<br/>/odom・the wheels' /joint_states"]
  robot --> lidar["lidar_ld06.py<br/>/scan"]
  robot --> sens["sensors.py<br/>/range"] --> drv["sensor_NAME.py<br/>the sensor you add"]
```


## Settings templates

`configs/` has samples for each board.

| File | Board |
|------|-------|
| `config.esp32-classic.json` | ESP32 DevKit (standard 38-pin) |
| `config.esp32s3-devkitc1.json` | ESP32-S3 DevKitC-1 |

## Protocol

At startup it connects as a client to the server (`ws://<server-host>:<port>`, set by `server` in `config.json`) and exchanges JSON. The format is compatible with rosbridge v2.0.

On every connection it **advertises** the topics it sends and **subscribes** to the topics it receives, then sends its name and version, what the robot is (joints, driving, distance sensors) and a config snapshot. The server takes whoever tells what the robot is for a device of the robot. The implementation is `server_link.py`.

Main topics:

| Direction | Topic | Contents |
|-----------|-------|----------|
| In | `/cmd_vel` | Velocity command |
| In | `/joint_trajectory` | Servo trajectory command |
| In | `/ping` | Connectivity check (the received `data` is returned as is on `/pong`) |
| In | `/joint_command` | Speeds for servos moved by their speed (360° servos) |
| In | `/emergency_stop` | true stops the wheels and servos and takes no commands until false |
| Out | `/pong` | Answer to `/ping` (for smabo-web's WebSocket check) |
| Out | `/odom` | Pose and heading (integrated on the ESP32, so it carries on over a Wi-Fi reconnect) |
| Out | `/joint_states` | Joint angles. The wheels (`<wheel name>_wheel_joint`) with their angle (rad) and speed (rad/s), for smabo-web's wheel view and smabo-ros's `odom_source:=ros` |
| Out | `/scan` | LD06 LiDAR scans (when `modes.lidar` is on). Sensor input for Nav2 |
| Out | `/range` | What the distance sensors you added read (one message per sensor) |
| Out | `/sensor_values` | Values other than distances from sensors you added (a temperature, say) |
| Out | `/battery_state` | Battery voltage and charge (`location` is the name in the settings) |
| Out | `/diagnostics` | Problems with parts (a driver that does not work, say). Level 0 is sent once fixed |
| Out | `/joint_info`, `/mobile_robot_info`, `/sensor_info` | What the robot is: joints, driving, distance sensors. Made from the settings, sent on connecting and when they change (`robot_info.py`) |
| Out | `/config` | Config snapshot (JSON in a std_msgs/String's data, without Wi-Fi settings). Tells smabo-web's settings screen that something changed |

### Settings REST API

config / mode live on the microcontroller's HTTP server (default `:80`). smabo-web reads and writes them through the server's
`/devices/smabo-mcu/…`. A page opened on the local network can also call it directly; pages of other sites get 403 (`origin.py`).
There is no pairing or password: anyone on the same Wi-Fi can change the settings.

![the microcontroller settings in smabo-web's Config tab](docs/images/config_en.webp)

| Method | Path | What it does |
|--------|------|--------------|
| `GET`  | `/config` | Returns the whole current config as JSON |
| `POST` | `/config` | Deep-merges a config patch (restarts when pins/buses/Wi-Fi change) |
| `GET`  | `/config/schema` | For each part, the drivers there are (files on the microcontroller) and the settings of the one in use (`SETTINGS`). smabo-web's Config tab builds its fields from it |
| `GET`  | `/status` | Which parts are connected (servo board, LiDAR, encoders, the sensors you added); `null` when it cannot be told |
| `POST` | `/mode`   | Enables/disables subsystems (servos / dc_drive / encoder_drive / lidar) |

The microcontroller sends its config on `/config` to the server when it connects and when config/mode change
(not passed on to the web, but programs outside the phone receive it).

## ROS 2

the microcontroller does not connect to the ROS 2 side (such as [smabo-ros](https://github.com/smabo-smartphone-robot/smabo-ros): Nav2 + MoveIt 2) directly.
The ROS 2 side connects to the server (smabo-app) as a program outside the phone and receives the microcontroller's `/scan`, `/odom`, `/joint_states` and so on.
Nothing on the microcontroller needs changing.

### LD06 LiDAR (`modes.lidar`)

Connect the LD06 LiDAR straight to the microcontroller's UART (LiDAR TX → MCU RX) to publish `/scan`.
With `modes.lidar` on, `lidar_ld06.py` reads the UART and publishes a
`sensor_msgs/LaserScan` every revolution (input for Nav2's costmaps / SLAM).

| `lidar` setting | Default | Description |
|---|---|---|
| `uart` / `rx` / `tx` | `2` / `4` / `0` | UART number, RX pin, TX (not wired; give a free pin so the UART does not use its default TX pin) |
| `baud` | `230400` | The LD06's baud rate |
| `frame_id` | `laser` | Frame of `/scan` (matches the LiDAR frame in smabo_description) |
| `bins` | `360` | Length of the `ranges` array (1 bin ≈ 1°) |
| `range_min` / `range_max` | `0.05` / `12.0` | Valid range (m) |

Turn it on over REST (`POST /mode {"lidar": true}`) or with `modes.lidar` in `config.json`.
Changing the UART pins hot-reloads without a restart.

`ranges` are in the order the LiDAR measured them (from the start of a revolution, raw angle 0), and `header.stamp` is
the time the revolution started. Ray i was measured at `stamp + i * time_increment`;
SLAM (Cartographer) uses this to correct the skew of scans taken while moving. For a clockwise LiDAR
(`clockwise`) `angle_increment` is negative (as the LaserScan spec says).

### Wheel speed control (`modes.encoder_drive`)

In `encoder_drive`, a PI controller per wheel corrects the duty so the wheel speed measured by the encoders matches
the speed commanded by `cmd_vel` (at the same 20 Hz as `/odom`).
`dc_drive` (no encoders) is open loop: it only converts the command to a duty.

- The feedforward is the same conversion as open loop (`max_linear` / `max_angular`). The integral term makes up for friction and battery voltage.
- The open-loop `min_duty` (duty floor) and `start_duty` / `kick_ms` (start kick) are not used.
  A kick overshoots and causes sudden turns, so instead it starts from the value the integral term found on the previous run.
- The integral term is capped by `speed_i_max`, so a disconnected encoder does not leave the motor running at full duty.

| `dc` setting | Default | Description |
|---|---|---|
| `speed_control` | `true` | `false` returns to open loop even in `encoder_drive` |
| `speed_kp` | `2.0` | Proportional gain (duty / (m/s)) |
| `speed_ki` | `15.0` | Integral gain (duty / m) |
| `speed_i_max` | `0.6` | Cap on the integral term (duty) |

TT gear motors cannot turn continuously at very low speed (wheel 10 rpm or less), so near that speed
they alternate between turning and stopping, averaging out to the commanded speed.

## Using other motors, servos, encoders or lidars

Parts other than smabo's own need one file and a setting. No other file of smabo, nor the server, changes.
Speed control, the stop when commands end, trajectories, angle ranges and speed limits work the same with any part.

| Part | Standard | Setting | Template → your file |
|---|---|---|---|
| Motors | `tb6612` (TB6612FNG) | `dc.driver` | `motor_example.py` → `motor_<name>.py` |
| Servos | `pca9685` (PCA9685) | `servos.driver`, or `servos.joints.<joint>.driver` for one joint | `servo_example.py` → `servo_<name>.py` |
| Encoders | `irq` (A/B read by GPIO) | `encoder.driver` | `encoder_example.py` → `encoder_<name>.py` |
| Lidar | `ld06` (LD06 / LD19 / YDLIDAR type) | `lidar.driver` | `lidar_example.py` → `lidar_<name>.py` |

1. Copy the template and write the two parts marked `---` for your hardware.
2. Put its name in `config.json`. Values your driver needs, such as pins or an address, go in the same place.

```json
"dc": {"driver": "mine", "left_pins": [32, 33], "right_pins": [25, 26]}
```

3. Send the files and restart.

```bash
mpremote connect /dev/ttyUSB0 cp motor_mine.py config.json :
mpremote connect /dev/ttyUSB0 reset
```

- Without `driver` the standard part is used.
- When a driver does not work, only that part is left out and smabo-web gets a notice. If one motor fails, both stop. If the encoders cannot be read under speed control, the robot stops driving.
- `lidar.driver` can be changed without a restart (a newly sent file needs one). Changing any other `driver` with `POST /config` restarts the microcontroller by itself.

Write `SETTINGS` in the driver's class, and smabo-web's Config tab shows them as that part's fields (`GET /config/schema`). Without it, write the settings in `config.json`.

```python
SETTINGS = [
    {"key": "dc.left_pins", "type": "pins", "help": "two GPIO numbers", "reboot": True},
    {"key": "dc.pwm_freq", "type": "int", "min": 100, "max": 40000, "unit": "Hz"},
]
```

- `key` is where it is in the settings; `type` is one of `int`, `float`, `str`, `bool`, `pin`, `pins`. `min`, `max`, `unit` and `help` may be left out.
- An item with `"reboot": True` restarts the microcontroller when changed (pins, buses: what is read only at start-up).
- For an item of each joint (a PCA9685 channel, for example), add `"per": "joint"` and write the name inside the joint as `key` (e.g. `"key": "channel"`).

**Servos that tell their angle** (serial bus servos, for example): write `read()` in the driver, and the real angle is sent on `/joint_states` and used by the server (`reads_position` in `/joint_info` becomes `true`).
At start-up such a joint stays where it is instead of going to the last commanded angle. While the angle cannot be read, the joint is left out of `/joint_states`.
Servos on the PCA9685 send no angle back, so the commanded angle is reported.

## Changing the base

Only a left and a right wheel (differential drive, `drive_diff.py`) is supported now. How body speed and wheel speeds turn into each other (the kinematics) can be added with one file and a setting, like the other parts.

1. Copy `drive_diff.py` to `drive_<name>.py` and fill in the three places marked `---` (the wheels, body speed → wheel speeds, wheel speeds → body speed).
2. Write `"dc": {"drive": "<name>"}` in `config.json`. Changing it reboots.

- Each wheel has its own motor. The motor driver needs an output named like each of `WHEELS` (`motor_tb6612.py` has `left` and `right`).
- A base that also moves sideways (mecanum or omni wheels) writes `LATERAL = True` in its class and takes the sideways speed too, `wheels(vx, wz, vy)` (`vy` in m/s, left positive). With `dc.max_lateral` (m/s) set, `/mobile_robot_info` tells it as `max_lateral`, and smabo-web and the LLM offer sideways moves.
- A base without `LATERAL` (such as `drive_diff.py`) is called with `wheels(vx, wz)` as before and ignores `linear.y` of `/cmd_vel`, as ROS's diff_drive_controller does.
- A base that is not a left and a right wheel works too: give an encoder per wheel as `encoder.<wheel name>`, and `body()` works out the body speed and the ESP32 integrates it and sends `/odom` (as for left and right wheels), like ROS 2's mecanum_drive_controller. The wheels go on `/joint_states` as `<wheel name>_wheel_joint`.
- A base that cannot turn on the spot, like a car, writes `dc.min_turning_radius` (the radius of the smallest circle it can turn in, m). It is told on `/mobile_robot_info`, and the LLM's `turn` and smabo-web's turning on the spot go away.
- Only the left-and-right-wheel base is tested.

## Adding another microcontroller

Only the ESP32 is supported now. Another microcontroller with MicroPython and Wi-Fi (such as a Raspberry Pi Pico W) can be added with one file.
Only the default pins and how the Wi-Fi radio comes up differ between boards. Motors, servos and the server link use MicroPython's common `machine` and `network`.

1. Run `import sys; print(sys.platform)` on the board to get its name (`rp2` on a Pico W).
2. Copy `board_example.py` to `board_<name>.py` and fill in the three places marked `---` (name, pins, Wi-Fi).
3. Send it with the other files. `board.py` picks it by that name.

- If a name is missing, startup stops and says which one.
- On a board without Bluetooth, Wi-Fi setup over Bluetooth (Improv) is skipped. Without native code, `fastpath.py` falls back to plain Python.
- Only the ESP32 is tested.

## Adding a sensor

Ultrasonic, ToF and infrared distance sensors, bumpers, and cliff sensors that tell a missing floor can be added with one file and a setting. Nothing else in smabo, and nothing in the server, changes.
With one, the LLM's `move` stops before obstacles, and the readings appear in `get_distances` and in smabo-web's Sensors tab.

1. Copy `sensor_example.py` to `sensor_<name>.py` (e.g. `sensor_mytof.py`) and make `read()` return the distance in metres.

   | `read()` gives | Meaning |
   |---|---|
   | a number | distance to the nearest thing (m) |
   | `None` | nothing in reach |
   | `0` | touched (a bumper), no floor (a cliff sensor) |
   | raises an exception | the sensor does not answer. Do not return `None` then: it means nothing is there |

   Return within a few ms (motor control waits meanwhile). For a sensor you have to wait for, use `async def read` and `await asyncio.sleep_ms(...)`.

2. In `config.json`, put the sensor's name, driver and place under `sensors`.

```json
"sensors": {
    "front": {"driver": "mytof", "x": 0.07, "y": 0.0, "yaw_deg": 0, "max_range": 2.0}
}
```

3. Copy the files and restart.

```bash
mpremote connect /dev/ttyUSB0 cp sensor_mytof.py config.json :
mpremote connect /dev/ttyUSB0 reset
```

4. Check that readings arrive: "Distance sensors /range" in smabo-web's Sensors tab, or `sensors` in `GET /status`.

| Setting | Default | Description |
|---|---|---|
| `driver` | (required) | the name part of `sensor_<driver>.py` |
| `x` / `y` | `0` | where it sits (m) from the centre of the wheeled body (`base_link`), front and left positive. The body's front edge is at about `x` = `0.07` |
| `yaw_deg` | `0` | which way it looks (degrees), counter-clockwise positive: `90` is left, `180` is back |
| `max_range` | `2.0` | the farthest it measures (m); `null` is sent when `read()` gives `None` or more than this |
| `min_range` / `fov_deg` / `radiation_type` | `0` | the nearest it measures (m) / how wide it looks (degrees) / `0` ultrasound, `1` infrared |
| `rate` | `10` | readings per second (5 or more) |
| `enabled` | `true` | `false` turns it off |

- Values your driver needs, such as pins or an address, go in the same place (read them as `spec["pin"]`).
- The `sensors` settings can also be changed with `POST /config`, without a restart.
- Choose pins that the motors, encoders, I2C and LiDAR do not use.
- When a sensor raises an exception, nothing is sent for it (the server does not take that as "nothing there"). smabo-web is told and it is tried again every 2 seconds. The other sensors and the robot keep working.
- A sensor on something other than smabo-mcu (such as a Raspberry Pi) works too: see [smabo-protocol's README](https://github.com/smabo-smartphone-robot/smabo-protocol/blob/main/README_en.md#distance-sensors-stopping-before-obstacles).
- If the LiDAR is not at the centre, set `lidar.x` and `lidar.y`; if you changed the body's size, set `"body": {"front", "back", "left", "right"}` (m from `base_link` to each edge), so that it stops at the right place.
- The server decides to stop, so the readings and the stop command are late by the time they take over Wi-Fi. A bumper stops the robot after it has touched.
- A sensor tilted down or up writes `z` (height above the floor, m) and `pitch_deg` (the angle, positive downward). The server does not take a reading of the floor's distance or more as an obstacle. The LiDAR's height goes in `lidar.z`.

**Values other than distances** (temperature, humidity, colour, …): write `UNITS` (value name → unit) in the driver's class and make `read()` return a dict of values. They are sent on `/sensor_values` as `<sensor name>/<value name>` and show in smabo-web's "Sensors" tab and the LLM's `get_status`. `sensor_example.py` has an example.

```python
UNITS = {"temperature": "C", "humidity": "%"}
```

## Adding a battery

A battery's voltage can be read with one file and the settings. `battery_adc.py` reads a voltage divided by resistors on an ADC pin.

```json
"batteries": {
    "base": {"driver": "adc", "pin": 34, "divider": 2.0, "full": 8.4, "empty": 6.0}
}
```

- The name (e.g. `base`) becomes the `location` of `/battery_state`. `phone` is taken by the phone's battery, so do not use it.
- The charge is worked out from `full` and `empty` (V). Without them only the voltage is sent. `rate` (readings per second, default 0.2) can be set too.
- For another battery (a fuel gauge IC, say), copy `battery_adc.py` to `battery_<name>.py` and make `read()` return the voltage (V).
- Only the unit tests check it. The voltage circuit has not been tried on a real board.

## Stopping (`/emergency_stop`)

When `/emergency_stop` turns true, the wheels stop and the servos hold their angles. Until it turns false, `/cmd_vel`, `/joint_trajectory` and `/joint_command` are not taken. The stop button in smabo-web's header sends it.
This is a stop in software, not a safety device. It does not arrive when Wi-Fi drops. Where people could be hurt, fit a hardware emergency stop that cuts the power.

## 360° servos

For a servo that keeps turning, write `"mode": "velocity"` and `max_speed` (the speed at the end pulse, degrees per second) in the joint's settings. In `/joint_info` its type becomes `continuous` and its `command` `velocity`, and it turns at the speed of `/joint_command`. The middle of the pulse range is stop. It stops when no command has come for 0.5 seconds. The LLM moves it with `spin_joint`, smabo-web with the "Turn" buttons in the "Servo" tab.

## Tests

Without a microcontroller, you can check the motor calculations, settings reads/writes and stop timers with Python on a PC. The `machine` module is replaced by a fake in `tests/conftest.py`.

```bash
pip install pytest ruff
python -m pytest tests
ruff check .        # lint (rules in ruff.toml)
```

## Versions and compatibility

Combine smabo repositories that speak the same protocol number; their version numbers need not match. The rule is in
[smabo-protocol's README](https://github.com/smabo-smartphone-robot/smabo-protocol/blob/main/README_en.md#versions-and-compatibility).
