# smabo-mcu

*[English](./README_en.md) / 日本語*

<p align="center">
  <img src="docs/images/motion.gif" alt="ハンド・首振り・移動ロボット・ロボットアーム" width="880"><br>
  <b>マイコン 1 つ（既定は ESP32）で、ハンド・首振り・走行・アームを動かす</b>
</p>

> **smabo（スマボ）** は、手のひらサイズのスマホロボット（スマートフォンロボット）です。手持ちのスマホが顔とセンサーになり、工具なしでブロックのように組み立てられます。
> このリポジトリは smabo のマイコン用ファームウェア（MicroPython）です。既定のマイコンは ESP32 です。使い方は [製作ガイド](https://smabo-smartphone-robot.github.io/guides/smabo-mcu/)、ほかのリポジトリは [smabo-smartphone-robot](https://github.com/smabo-smartphone-robot) を見てください。
>
> *smabo is a palm-sized smartphone robot: your phone becomes its face and sensors, and it snaps together without tools. This repository is the microcontroller firmware, ESP32 by default (MicroPython). Guides: [smabo-smartphone-robot.github.io](https://smabo-smartphone-robot.github.io/)*

マイコン用ロボットファームウェア（MicroPython製）。既定のマイコンは ESP32 です。

サーバー（スマホの smabo-app）へWebSocketクライアントとして接続し、JSON命令を受け取って走行・サーボを制御します。エンコーダのホイール速度を送信し、オドメトリの積分はサーバー側で行います。

設定（config / mode）は WebSocket ではなく、マイコンが公開する **REST API** で読み書きします（`http_server.py`）。smabo-web はサーバーを通して送ります。リアルタイム制御・テレメトリはサーバー経由の WebSocket です。



## 全体の中での位置

オレンジの枠がこのリポジトリです。マイコンはスマホ（smabo-app）のサーバーにつなぎ、指令を受けてモータとサーボを動かし、センサーの値を送ります。

```mermaid
flowchart LR
  subgraph phone["📱 スマホ"]
    app["📱 smabo-app<br/>顔・センサー・音声認識・画像処理"]
    server["サーバー :9090<br/>（アプリの中）"]
  end
  web["🖥️ smabo-web<br/>ブラウザ"]
  esp["🔌 smabo-mcu<br/>モータ・サーボ・LiDAR"]
  ext["🤖 機能拡張（PC のプログラム）<br/>smabo-ros など"]
  app <-->|WebSocket| server
  web <-->|WebSocket| server
  esp <-->|WebSocket| server
  ext <-->|WebSocket| server
  app -.->|"カメラ映像（WebRTC）"| web
  classDef here fill:#fde7c8,stroke:#d9822b,stroke-width:3px,color:#222
  class esp here
```


## 動かせるもの

左から、ハンド・首振り・エンコーダ付きの移動ロボット・ロボットアーム・ナビゲーション（LiDAR 付き）です。組み立て方と配線は [製作ガイド](https://smabo-smartphone-robot.github.io/) にあります。

![smabo-mcu で動かすロボット](docs/images/robots.jpg)

## 動作環境

- ESP32（DevKit / S3）
- MicroPython v1.22 以降
- 接続機器: PCA9685（サーボ）、TB6612FNG（DCモータ）


## セットアップ

### 1. MicroPython を書き込む

[micropython.org](https://micropython.org/download/ESP32_GENERIC/) から対象ボードの `.bin` を取得し、`esptool` でフラッシュします。

```bash
esptool.py --port /dev/ttyUSB0 erase_flash
esptool.py --port /dev/ttyUSB0 write_flash -z 0x1000 ESP32_GENERIC-*.bin
```

### 2. WiFi設定ファイルを作成する


```bash
# ボードに合わせてテンプレートを選択
cp configs/config.esp32-classic.json config.json
# SSID と password を自分の環境に合わせて書き換える
```

`config.json` の最小構成:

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

`server.host` にはサーバー（smabo-app を動かすスマホ）の名前か IP を指定します。smabo-app は `smabo-app.local` という名前で見つかるようにしているので、ふつうはこのままで構いません。他の設定は省略すると `config.py` の DEFAULTS が使われます。

### 3. ファイルを転送する

`mpremote` または `rshell` / `ampy` でファイルを書き込みます。

```bash
# mpremote の例（全ファイルを一括転送）
mpremote connect /dev/ttyUSB0 cp config.json :
mpremote connect /dev/ttyUSB0 cp *.py :
```

### 4. 起動確認

```bash
mpremote connect /dev/ttyUSB0 repl
# Ctrl+D でソフトリセット → シリアルログで WiFi 接続とサーバーへの接続を確認
```


### Wi-Fi を Bluetooth で設定する（Improv）

起動時に Wi-Fi へつながらないと、マイコンは Bluetooth でホスト名（`smabo-` で始まらないときは前に `smabo-` を付けた名前。既定は `smabo-mcu`）を出して待ちます。smabo-web の設定画面（または smabo-mcu のテンプレート）にある「Bluetooth でマイコンの Wi-Fi を設定」で **マイコンを探す** を押し、SSID とパスワードを送ると、マイコンがつないでみて、成功したら `config.json` に保存し、設定 API の URL を返します。smabo-web はその URL をマイコンのホストに設定します。

- [Improv Wi-Fi](https://www.improv-wifi.com/ble/) の BLE 版なので、他の Improv 対応ツールからも設定できます。
- ブラウザは Chrome か Edge で、ページを `https://` か `http://localhost` で開いたときだけ使えます（Web Bluetooth の制限）。
- Bluetooth を出すのは Wi-Fi につながらないときだけです。設定が済むと 10 秒後に止めます。つながっているマイコンの Wi-Fi は Bluetooth からは変えられません（設定 API か `config.json` で変えます）。
- Wi-Fi につながらない間は、近くの誰でも Wi-Fi 設定を送れます。気になる場合は `"improv": {"enabled": false}` で止めます。

## モジュール構成

| ファイル | 役割 |
|---------|------|
| `main.py` | 起動エントリ・asyncio イベントループ |
| `config.py` | 永続設定（RAM + config.json、デバウンス保存） |
| `config_rules.py` | 設定の決まり（再起動が要る変更か、Wi-Fi のパスワードを返さない） |
| `board.py`・`board_esp32.py`・`board_example.py` | マイコンのボードごとの違い（既定のピン・Wi-Fi の電波の設定）。`sys.platform` で `board_<名前>.py` を選ぶ。`board_example.py` はほかのマイコンを足すときのひな形 |
| `compat.py` | MicroPython と PC の Python（テスト）の違い（asyncio・時刻）と、共通の小さな関数 |
| `wifi_manager.py` | WiFi 接続・自動再接続 |
| `improv.py` | Wi-Fi につながらないときの Bluetooth 設定（Improv Wi-Fi） |
| `ws_client.py` | RFC 6455 WebSocket クライアント（サーバーへ接続・自動再接続、外部ライブラリ不要） |
| `http_server.py` | config/mode の REST API サーバ |
| `config_schema.py` | `GET /config/schema` の中身（部品ごとの、使えるドライバーと、今のドライバーの設定の項目） |
| `robot.py` | オーケストレータ（サブシステムの起動停止・モード管理・受信指令の処理） |
| `tasks.py` | 名前付きの asyncio のタスク（起動・名前での停止） |
| `server_link.py` | サーバーとの通信（advertise / subscribe・publish・受信フレームの解釈） |
| `robot_info.py` | 設定 → 関節・走行・距離センサーの共通の情報（`/joint_info`・`/mobile_robot_info`・`/sensor_info`） |
| `protocol_gen.py` | トピック表とプロトコル番号（smabo-protocol の `gen.py` が生成。手で直さない） |
| `servo_controller.py` | JointGroup（全サーボ共通。軌道・速さの上限・角度の範囲） |
| `servo_pca9685.py` | サーボのドライバー: 角度 → PCA9685 のパルス |
| `pca9685.py` | PCA9685 のチップの制御（I2C） |
| `random_motion.py` | グループ単位のランダム動作 |
| `dc_motors.py` | 車輪の走行（cmd_vel受信・車輪速度制御・デッドマン停止） |
| `drive_diff.py` | 差動 2 輪の運動学（体の速度 ↔ 左右の車輪の速度）。今対応している台車はこれだけ。横の速さは無視する |
| `motor_tb6612.py` | モーターのドライバー: デューティ → TB6612 のピン |
| `encoder_irq.py` | エンコーダのドライバー: GPIO割り込みによるカウント |
| `wheel_publisher.py` | エンコーダ → ホイール速度（/wheel_vels）送信 |
| `lidar_ld06.py` | LD06 ライダ（UART直結）→ `/scan`（sensor_msgs/LaserScan）送信。Nav2 のセンサ入力 |
| `drivers.py` | 設定に書いた名前の部品のドライバーを読み込む（[モーター・サーボ・エンコーダー・LiDAR を変える](#モーターサーボエンコーダーlidar-を変える)） |
| `servo_bank.py` | 使うサーボのドライバーをまとめる（関節ごとに別のドライバーも使える） |
| `motor_example.py`・`servo_example.py`・`encoder_example.py`・`lidar_example.py` | モーター・サーボ・エンコーダー・LiDAR のドライバーのひな形 |
| `sensors.py` | 自分で足した距離センサー → `/range`（sensor_msgs/Range）送信（[センサーを足す](#センサーを足す)） |
| `sensor_example.py` | 距離センサーのドライバーのひな形 |


ファイルどうしのつながりは次のとおりです。

```mermaid
flowchart TB
  main["main.py"] --> wifi["wifi_manager.py"]
  main -.->|"Wi-Fi につながらないとき"| improv["improv.py<br/>Bluetooth"]
  main --> http["http_server.py<br/>REST :80"]
  main --> robot["robot.py"]
  http --> cfg["config.py<br/>config.json"]
  robot --> link["server_link.py"] --> ws["ws_client.py"] <-->|WebSocket| srv["サーバー（smabo-app）"]
  robot --> servo["servo_controller.py"] --> bank["servo_bank.py"] --> sdrv["servo_pca9685.py"] --> pca["pca9685.py<br/>サーボ"]
  robot --> rnd["random_motion.py"]
  robot --> dc["dc_motors.py"] --> mdrv["motor_tb6612.py<br/>DCモータ"]
  robot --> enc["encoder_irq.py"]
  robot --> wheel["wheel_publisher.py<br/>/wheel_vels"]
  robot --> lidar["lidar_ld06.py<br/>/scan"]
  robot --> sens["sensors.py<br/>/range"] --> drv["sensor_〇〇.py<br/>自分で足すセンサー"]
```


## 設定テンプレート

`configs/` に各ボード向けのサンプルがあります。

| ファイル | 対象ボード |
|---------|-----------|
| `config.esp32-classic.json` | ESP32 DevKit（38ピン標準） |
| `config.esp32s3-devkitc1.json` | ESP32-S3 DevKitC-1 |


## 通信プロトコル

起動時にサーバー（`ws://<server-host>:<port>`、接続先は `config.json` の `server` で指定）へクライアントとして接続し、JSON送受信します。フォーマットはrosbridgeの v2.0 互換。

接続のたびに、送信トピックを **advertise**、受信トピックを **subscribe** してから、名前・版と、ロボットの情報（関節・走行・距離センサー）、config スナップショットを送ります。サーバーは、ロボットの情報を送ったものをロボットの機器として扱います。実装は `server_link.py` です。

主なトピック:

| 方向 | トピック | 内容 |
|------|---------|------|
| 受信 | `/cmd_vel` | 走行速度指令 |
| 受信 | `/joint_trajectory` | サーボ軌道指令 |
| 受信 | `/ping` | 疎通確認（受信した `data` をそのまま `/pong` で返す） |
| 送信 | `/pong` | `/ping` への応答（smabo-web の WebSocket 疎通確認用） |
| 送信 | `/wheel_vels` | ホイール速度（left/right m/s, dt）。オドメトリ積分はサーバー側 |
| 送信 | `/joint_states` | 関節角度 |
| 送信 | `/scan` | LD06 ライダのスキャン（`modes.lidar` 有効時）。smabo-web の表示と、外部の ROS 2 のプログラム（Nav2 など）のセンサ入力 |
| 送信 | `/range` | 自分で足した距離センサーの値（センサーごと） |
| 送信 | `/joint_info`・`/mobile_robot_info`・`/sensor_info` | 関節・走行・距離センサーの情報。設定から作り、つないだときと設定が変わったときに送る（`robot_info.py`） |
| 送信 | `/config` | config スナップショット（std_msgs/String の data に JSON。Wi-Fi 設定は除く）。smabo-web の設定画面が、変わったことを知るために使う |

### 設定 REST API

config / mode はマイコンの HTTP サーバ（既定 `:80`）にあります。smabo-web はサーバーの
`/devices/smabo-mcu/…` を通して読み書きします。LAN の中で開いたページからは、直接呼ぶこともできます。
ほかのサイトのページから呼ぶと 403 を返します（`origin.py`）。
ペアリングやパスワードはないので、同じ Wi-Fi の誰でも設定を変えられます。

![smabo-web の「設定」タブのマイコンの設定](docs/images/config_ja.webp)

| メソッド | パス | 内容 |
|----------|------|------|
| `GET`  | `/config` | 現在の全 config を JSON で返す |
| `POST` | `/config` | config パッチを deep-merge（ピン/バス/WiFi 変更時は再起動） |
| `GET`  | `/config/schema` | 部品ごとの、使えるドライバー（マイコンの中のファイル）と、今のドライバーの設定の項目（`SETTINGS`）。smabo-web の設定画面が欄を作るのに使う |
| `GET`  | `/status` | 部品の接続状態（サーボの基板・LiDAR・エンコーダー・自分で足したセンサー）。確かめられないものは `null` |
| `POST` | `/mode`   | サブシステムの有効/無効（servos / dc_drive / encoder_drive / lidar） |

サーバーのオドメトリ積分は車輪ジオメトリ・共分散・frame 名を必要とするため、
マイコンはサーバーへの接続時および config/mode 変更時に、config を `/config` で
サーバーに送ります（odom の同期用。web へは流れず、外部のプログラムには届きます）。


## ROS 2 との連携

マイコンは、ROS 2 の側（例: [smabo-ros](https://github.com/smabo-smartphone-robot/smabo-ros)。Nav2 + MoveIt 2）にも直接はつなぎません。
ROS 2 の側が外部のプログラムとしてサーバー（smabo-app）につなぎ、マイコンの `/scan`・`/wheel_vels`・`/joint_states` などを受け取ります。
マイコンの設定を変える必要はありません。

### LD06 ライダ（`modes.lidar`）

LD06 ライダをマイコンの UART に直結（ライダ TX → MCU RX）し、`/scan` を配信します。
`modes.lidar` を有効にすると `lidar_ld06.py` が UART を読み取り、1回転ごとに
`sensor_msgs/LaserScan` を publish します（Nav2 のコストマップ／SLAM の入力）。

| `lidar` 設定 | 既定 | 説明 |
|---|---|---|
| `uart` / `rx` / `tx` | `2` / `4` / `0` | UART 番号・RX ピン・TX（配線しない。UART が既定の TX ピンを使わないよう空きピンを指定） |
| `baud` | `230400` | LD06 のボーレート |
| `frame_id` | `laser` | `/scan` の frame（smabo_description のライダ frame と一致） |
| `bins` | `360` | `ranges` 配列長（1 bin ≈ 1°） |
| `range_min` / `range_max` | `0.05` / `12.0` | 有効距離 (m) |

有効化は REST（`POST /mode {"lidar": true}`）か `config.json` の `modes.lidar`。
UART ピン変更は再起動せずホットリロードします。

`ranges` はライダが測った順（1回転の始まり＝生角度 0 から）に並び、`header.stamp` は
1回転の始まりの時刻です。i 番目の光線は `stamp + i * time_increment` に測ったもので、
SLAM（Cartographer）は回転中のスキャンの歪みをこれで補正します。時計回りのライダ
（`clockwise`）では `angle_increment` が負になります（LaserScan の仕様どおり）。

### 車輪速度制御（`modes.encoder_drive`）

`encoder_drive` では、エンコーダで測った車輪速度が `cmd_vel` の指令速度に合うよう、
車輪ごとに PI 制御で duty を補正します（`/wheel_vels` と同じ 20 Hz 周期）。
`dc_drive`（エンコーダなし）は、指令を duty に換算するだけの開ループです。

- フィードフォワードは開ループと同じ換算（`max_linear` / `max_angular`）。摩擦や電池電圧の分を積分項が補います。
- 開ループ用の `min_duty`（duty の下限）と `start_duty` / `kick_ms`（起動キック）は使いません。
  キックは行き過ぎて急回転を起こすため、代わりに前回の走行で積分項が求めた値から起動します。
- 積分項は `speed_i_max` で頭打ちにし、エンコーダが外れても全開で回り続けないようにしています。

| `dc` 設定 | 既定 | 説明 |
|---|---|---|
| `speed_control` | `true` | `false` で `encoder_drive` でも開ループに戻す |
| `speed_kp` | `2.0` | 比例ゲイン（duty / (m/s)） |
| `speed_ki` | `15.0` | 積分ゲイン（duty / m） |
| `speed_i_max` | `0.6` | 積分項の上限（duty） |

TT ギアモータは極低速（車輪 10 rpm 以下）で連続回転できないため、その付近では
回る・止まるを繰り返しながら平均で指令速度になります。

## モーター・サーボ・エンコーダー・LiDAR を変える

smabo の標準と違う部品も、ファイル 1 つと設定だけで使えます。smabo のほかのファイルやサーバーは変えません。
速度制御、指令がとぎれたときの停止、軌道、角度の範囲、速さの上限は、どの部品でも同じように働きます。

| 部品 | 標準 | 設定 | ひな形 → 自分のファイル |
|---|---|---|---|
| モーター | `tb6612`（TB6612FNG） | `dc.driver` | `motor_example.py` → `motor_<名前>.py` |
| サーボ | `pca9685`（PCA9685） | `servos.driver`、関節ごとなら `servos.joints.<関節>.driver` | `servo_example.py` → `servo_<名前>.py` |
| エンコーダー | `irq`（A/B 相を GPIO で読む） | `encoder.driver` | `encoder_example.py` → `encoder_<名前>.py` |
| LiDAR | `ld06`（LD06 / LD19 / YDLIDAR 系） | `lidar.driver` | `lidar_example.py` → `lidar_<名前>.py` |

1. ひな形をコピーし、`---` の印がある 2 か所を自分の部品に合わせて書きます。
2. `config.json` に名前を書きます。ピンやアドレスなど、ドライバーが使う値も同じ所に書けます。

```json
"dc": {"driver": "mine", "left_pins": [32, 33], "right_pins": [25, 26]}
```

3. ファイルを送って再起動します。

```bash
mpremote connect /dev/ttyUSB0 cp motor_mine.py config.json :
mpremote connect /dev/ttyUSB0 reset
```

- `driver` を書かなければ標準の部品を使います。
- ドライバーが動かないときは、その部品だけを止めて smabo-web に知らせます。モーターは、片方でも動かなければ両方を止めます。速度制御で走っているときにエンコーダーが読めなくなったら、走るのを止めます。
- `lidar.driver` は再起動なしで変えられます（新しいファイルを送ったときは再起動が要ります）。ほかの `driver` を `POST /config` で変えると、自動で再起動します。

ドライバーのクラスに `SETTINGS` を書くと、smabo-web の設定画面に、その部品の欄として出ます（`GET /config/schema`）。書かなければ、設定は `config.json` に書きます。

```python
SETTINGS = [
    {"key": "dc.left_pins", "type": "pins", "help": "two GPIO numbers", "reboot": True},
    {"key": "dc.pwm_freq", "type": "int", "min": 100, "max": 40000, "unit": "Hz"},
]
```

- `key` は設定の中の場所、`type` は `int`・`float`・`str`・`bool`・`pin`・`pins` のどれかです。`min`・`max`・`unit`・`help` は書かなくてもかまいません。
- `"reboot": True` の項目は、変えると再起動します（ピンやバスなど、起動したときにだけ読むもの）。
- 関節ごとの項目（PCA9685 のチャンネルなど）は、`"per": "joint"` を付けて関節の中の名前を `key` に書きます（例: `"key": "channel"`）。

**角度を読めるサーボ**（シリアルバスサーボなど）は、ドライバーに `read()` を書くと、実際の角度が `/joint_states` に出て、サーバーもその角度を使います（`/joint_info` の `reads_position` が `true` になります）。
起動したときは、最後の指令の角度へ動かず、今の角度で止まります。角度が読めないときは、その関節を `/joint_states` に出しません。
PCA9685 のサーボは角度を返さないので、指令した角度が出ます。

## 台車を変える

今対応している台車は、左右 2 輪（差動 2 輪、`drive_diff.py`）だけです。体の速度と車輪の速度の計算（運動学）は、ほかの部品と同じく、ファイル 1 つと設定で足せる形にしてあります。

1. `drive_diff.py` を `drive_<名前>.py` にコピーし、`---` の印がある 3 か所（車輪の名前・体の速度 → 車輪の速度・車輪の速度 → 体の速度）を書きます。
2. `config.json` に `"dc": {"drive": "<名前>"}` と書きます。変えると再起動します。

- 車輪 1 つにモーター 1 つを使います。モーターのドライバーには、`WHEELS` の名前と同じ出力が要ります（`motor_tb6612.py` は `left` と `right`）。
- 横にも動ける台車（メカナムホイール・オムニホイール）は、クラスに `LATERAL = True` と書き、`wheels(vx, wz, vy)` で横の速さ `vy`（m/s、左が正）も受け取ります。設定の `dc.max_lateral`（m/s）も書くと、`/mobile_robot_info` の `max_lateral` で知らせ、smabo-web と LLM が横の操作を出します。
- `LATERAL` のない台車（`drive_diff.py` など）は、今までどおり `wheels(vx, wz)` で呼ばれ、`/cmd_vel` の横の速さ（`linear.y`）を無視します。ROS の diff_drive_controller と同じです。
- 左右 2 輪でない台車は `/wheel_vels`（左右だけ）を送れません。このファームウェアには、その台車の `/odom` を作る処理はありません。`dc_drive`（動いた量を測らない）で走るか、`body()` を使って自分で `/odom` を送ります。
- 確かめているのは左右 2 輪だけです。

## ほかのマイコンを足す

今対応しているマイコンは ESP32 だけです。MicroPython と Wi-Fi が使えるほかのマイコン（例: Raspberry Pi Pico W）は、ファイル 1 つで足せる形にしてあります。
マイコンによって違うのは、ピンの初期値と Wi-Fi の電波の立ち上げ方だけです。モーター・サーボ・通信などは、MicroPython に共通の `machine`・`network` を使います。

1. マイコンで `import sys; print(sys.platform)` を実行し、名前を調べます（Pico W なら `rp2`）。
2. `board_example.py` を `board_<名前>.py` にコピーし、`---` の印がある 3 か所（名前・ピン・Wi-Fi）を書きます。
3. ほかのファイルと一緒に送ります。`board.py` が名前で選びます。

- 足りない名前があると、起動したときに、どの名前が足りないかを表示して止まります。
- Bluetooth がないマイコンでは、Bluetooth での Wi-Fi 設定（Improv）を飛ばします。速い計算（`fastpath.py`）が使えないときは、普通の Python で動きます。
- 確かめているのは ESP32 だけです。

## センサーを足す

超音波・ToF・赤外線の距離センサーや、バンパー、床がないことを知らせる段差センサーを、ファイル 1 つと設定だけで足せます。smabo のほかのファイルやサーバーは変えません。
足すと、LLM の `move` が障害物の手前で止まるようになり、`get_distances` と smabo-web の「センサー」タブに値が出ます。

1. `sensor_example.py` を `sensor_<名前>.py` にコピーし（例: `sensor_mytof.py`）、`read()` が距離を m で返すように書きます。

   | `read()` の結果 | 意味 |
   |---|---|
   | 数値 | いちばん近い物までの距離 (m) |
   | `None` | 範囲内に何もない |
   | `0` | 当たっている（バンパー）、床がない（段差センサー） |
   | 例外を出す | センサーが答えない。`None` は「何もない」の意味になるので、返さないでください |

   数 ms で返してください（その間、モーターの制御が待たされます）。待ち時間が要るセンサーでは、`async def read` にして `await asyncio.sleep_ms(...)` を使います。

2. `config.json` の `sensors` に、センサーの名前・ドライバー・取り付け位置を書きます。

```json
"sensors": {
    "front": {"driver": "mytof", "x": 0.07, "y": 0.0, "yaw_deg": 0, "max_range": 2.0}
}
```

3. ファイルを送って再起動します。

```bash
mpremote connect /dev/ttyUSB0 cp sensor_mytof.py config.json :
mpremote connect /dev/ttyUSB0 reset
```

4. smabo-web の「センサー」タブの「距離センサー /range」か、`GET /status` の `sensors` で、値が来ているか確かめます。

| 設定 | 既定 | 説明 |
|---|---|---|
| `driver` | （必須） | `sensor_<driver>.py` の名前の部分 |
| `x` / `y` | `0` | 取り付け位置 (m)。車輪の付いた本体の中心（`base_link`）から、前と左が正。本体の前の端は `x` が約 `0.07` |
| `yaw_deg` | `0` | 向き（度）。左回りが正で、`90` は左、`180` は後ろ |
| `max_range` | `2.0` | 測れるいちばん遠い距離 (m)。`read()` が `None` のときや、これより遠いときは `null` を送る |
| `min_range` / `fov_deg` / `radiation_type` | `0` | 測れるいちばん近い距離 (m) / 広がりの角度（度） / 超音波は `0`、赤外線は `1` |
| `rate` | `10` | 1 秒に測る回数（5 以上） |
| `enabled` | `true` | `false` で止める |

- ピンやアドレスなど、ドライバーが使う値も同じ所に書けます（`read()` の側では `spec["pin"]` のように読む）。
- `sensors` の設定だけなら、`POST /config` でも変えられます（再起動は要りません）。
- ピンは、モーター・エンコーダー・I2C・LiDAR と重ならないものを選んでください。
- センサーが例外を出すと、その値は送りません（サーバーは「何もない」とは扱いません）。smabo-web に知らせて、2 秒ごとにやり直します。ほかのセンサーとロボットは動き続けます。
- smabo-mcu 以外（Raspberry Pi など）につないだセンサーも使えます。[smabo-protocol の README](https://github.com/smabo-smartphone-robot/smabo-protocol#距離センサー障害物の手前で止まる) を見てください。
- LiDAR を中心以外に付けたときは `lidar.x`・`lidar.y` に位置を、本体の大きさを変えたときは `"body": {"front", "back", "left", "right"}`（`base_link` から端まで、m）を書くと、止まる位置が合います。
- 止める判断はサーバーがするので、センサーの値と停止の指令が Wi-Fi を通る分だけ遅れます。バンパーは、当たってから止まります。

## テスト

マイコンがなくても、PC の Python でモーターの計算・設定の読み書き・停止タイマーを確かめられます。`machine` モジュールは `tests/conftest.py` の偽物に置き換わります。

```bash
pip install pytest ruff
python -m pytest tests
ruff check .        # 書き方の検査（決まりは ruff.toml）
```

## バージョンと互換性

ほかの smabo リポジトリとは、プロトコル番号が同じものどうしで組み合わせます。版の番号がそろっている必要はありません。決まりは
[smabo-protocol の README](https://github.com/smabo-smartphone-robot/smabo-protocol#バージョンと互換性) にあります。
