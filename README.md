# smabo-esp32

*[English](./README_en.md) / 日本語*

> **smabo（スマボ）** は、手のひらサイズのスマホロボット（スマートフォンロボット）です。手持ちのスマホが顔とセンサーになり、工具なしでブロックのように組み立てられます。
> このリポジトリは smabo の ESP32 ファームウェア（MicroPython）です。使い方は [製作ガイド](https://smabo-smartphone-robot.github.io/guides/smabo-esp32/)、ほかのリポジトリは [smabo-smartphone-robot](https://github.com/smabo-smartphone-robot) を見てください。
>
> *smabo is a palm-sized smartphone robot: your phone becomes its face and sensors, and it snaps together without tools. This repository is the ESP32 firmware (MicroPython). Guides: [smabo-smartphone-robot.github.io](https://smabo-smartphone-robot.github.io/)*

ESP32用ロボットファームウェア（MicroPython製）。

サーバー（スマホの smabo-app）へWebSocketクライアントとして接続し、JSON命令を受け取って走行・サーボを制御します。エンコーダのホイール速度を送信し、オドメトリの積分はサーバー側で行います。

設定（config / mode）は WebSocket ではなく、ESP32 が公開する **REST API** で読み書きします（`http_server.py`）。smabo-web はサーバーを通して送ります。リアルタイム制御・テレメトリはサーバー経由の WebSocket です。



## 全体の中での位置

オレンジの枠がこのリポジトリです。ESP32 はスマホ（smabo-app）のサーバーにつなぎ、指令を受けてモータとサーボを動かし、センサーの値を送ります。

```mermaid
flowchart LR
  subgraph phone["📱 スマホ"]
    app["📱 smabo-app<br/>顔・センサー・音声認識・画像処理"]
    hub["サーバー :9090<br/>（アプリの中）"]
  end
  web["🖥️ smabo-web<br/>ブラウザ"]
  esp["🔌 smabo-esp32<br/>モータ・サーボ・LiDAR"]
  ext["🤖 機能拡張（PC のプログラム）<br/>smabo-ros など"]
  app <-->|WebSocket| hub
  web <-->|WebSocket| hub
  esp <-->|WebSocket| hub
  ext <-->|WebSocket| hub
  app -.->|"カメラ映像（WebRTC）"| web
  classDef here fill:#fde7c8,stroke:#d9822b,stroke-width:3px,color:#222
  class esp here
```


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

プロトコル 1 の版では、この設定の名前は `brain` でした。古い `config.json` の `brain` は、起動時に `server` として読み込みます。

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

起動時に Wi-Fi へつながらないと、ESP32 は Bluetooth で `smabo-<hostname>` という名前を出して待ちます。smabo-web の設定画面（または smabo-esp32 のテンプレート）にある「ESP32 Wi-Fi setup over Bluetooth」で **Find ESP32** を押し、SSID とパスワードを送ると、ESP32 がつないでみて、成功したら `config.json` に保存し、設定 API の URL を返します。smabo-web はその URL を ESP32 のホストに設定します。

- [Improv Wi-Fi](https://www.improv-wifi.com/ble/) の BLE 版なので、他の Improv 対応ツールからも設定できます。
- ブラウザは Chrome か Edge で、ページを `https://` か `http://localhost` で開いたときだけ使えます（Web Bluetooth の制限）。
- Bluetooth を出すのは Wi-Fi につながらないときだけです。設定が済むと 10 秒後に止めます。つながっている ESP32 の Wi-Fi は Bluetooth からは変えられません（設定 API か `config.json` で変えます）。
- Wi-Fi につながらない間は、近くの誰でも Wi-Fi 設定を送れます。気になる場合は `"improv": {"enabled": false}` で止めます。

## モジュール構成

| ファイル | 役割 |
|---------|------|
| `main.py` | 起動エントリ・asyncio イベントループ |
| `config.py` | 永続設定（RAM + config.json、デバウンス保存） |
| `wifi_manager.py` | WiFi 接続・自動再接続 |
| `improv.py` | Wi-Fi につながらないときの Bluetooth 設定（Improv Wi-Fi） |
| `ws_client.py` | RFC 6455 WebSocket クライアント（サーバーへ接続・自動再接続、外部ライブラリ不要） |
| `http_server.py` | config/mode の REST API サーバ |
| `robot.py` | オーケストレータ（サブシステムの起動停止・モード管理・受信指令の処理） |
| `server_link.py` | サーバーとの通信（advertise / subscribe・publish・受信フレームの解釈） |
| `protocol_gen.py` | トピック表とプロトコル番号（smabo-protocol の `gen.py` が生成。手で直さない） |
| `pca9685.py` | PCA9685 PWM ドライバ（サーボ用 I2C） |
| `servo_controller.py` | JointGroup（全サーボ共通） |
| `random_motion.py` | グループ単位のランダム動作 |
| `dc_motors.py` | TB6612 差動駆動（cmd_vel受信・車輪速度制御・デッドマン停止） |
| `encoder.py` | GPIO割り込みによるエンコーダカウント |
| `wheel_publisher.py` | エンコーダ → ホイール速度（/wheel_vel）送信 |
| `lidar_ld06.py` | LD06 ライダ（UART直結）→ `/scan`（sensor_msgs/LaserScan）送信。Nav2 のセンサ入力 |


ファイルどうしのつながりは次のとおりです。

```mermaid
flowchart TB
  main["main.py"] --> wifi["wifi_manager.py"]
  main -.->|"Wi-Fi につながらないとき"| improv["improv.py<br/>Bluetooth"]
  main --> http["http_server.py<br/>REST :80"]
  main --> robot["robot.py"]
  http --> cfg["config.py<br/>config.json"]
  robot --> link["server_link.py"] --> ws["ws_client.py"] <-->|WebSocket| srv["サーバー（smabo-app）"]
  robot --> servo["servo_controller.py"] --> pca["pca9685.py<br/>サーボ"]
  robot --> rnd["random_motion.py"]
  robot --> dc["dc_motors.py<br/>DCモータ"]
  robot --> enc["encoder.py"]
  robot --> wheel["wheel_publisher.py<br/>/wheel_vel"]
  robot --> lidar["lidar_ld06.py<br/>/scan"]
```


## 設定テンプレート

`configs/` に各ボード向けのサンプルがあります。

| ファイル | 対象ボード |
|---------|-----------|
| `config.esp32-classic.json` | ESP32 DevKit（38ピン標準） |
| `config.esp32s3-devkitc1.json` | ESP32-S3 DevKitC-1 |


## 通信プロトコル

起動時にサーバー（`ws://<server-host>:<port>/`、接続先は `config.json` の `server` で指定）へクライアントとして接続し、JSON送受信します。フォーマットはrosbridgeの v2.0 互換。

接続のたびに、送信トピックを **advertise**、受信トピックを **subscribe** してから config スナップショットを送ります。送信トピックには送信元 prefix `/esp32` が付き、サーバーが剥がします。実装は `server_link.py` です。

主なトピック:

| 方向 | トピック | 内容 |
|------|---------|------|
| 受信 | `/cmd_vel` | 走行速度指令 |
| 受信 | `/servo/command` | サーボ軌道指令 |
| 受信 | `/ping` | 疎通確認（受信した `data` をそのまま `/pong` で返す） |
| 送信 | `/pong` | `/ping` への応答（smabo-web の WebSocket 疎通確認用） |
| 送信 | `/wheel_vel` | ホイール速度（left/right m/s, dt）。オドメトリ積分はサーバー側 |
| 送信 | `/joint_states` | 関節角度 |
| 送信 | `/scan` | LD06 ライダのスキャン（`modes.lidar` 有効時）。smabo-web の表示と、外部の ROS 2 のプログラム（Nav2 など）のセンサ入力 |
| 送信 | `/config` | config スナップショット（std_msgs/String の data に JSON。Wi-Fi 設定は除く）。サーバーのオドメトリ同期用（下記参照） |

### 設定 REST API

config / mode は ESP32 の HTTP サーバ（既定 `:80`）にあります。smabo-web はサーバーの
`/devices/esp32/…` を通して読み書きします。ブラウザから直接呼べるよう、CORS はすべて許可しています。
ペアリングやパスワードはないので、同じ Wi-Fi の誰でも設定を変えられます。

| メソッド | パス | 内容 |
|----------|------|------|
| `GET`  | `/config` | 現在の全 config を JSON で返す |
| `POST` | `/config` | config パッチを deep-merge（ピン/バス/WiFi 変更時は再起動） |
| `POST` | `/mode`   | サブシステムの有効/無効（servos / dc_drive / encoder_drive / lidar） |

サーバーのオドメトリ積分は車輪ジオメトリ・共分散・frame 名を必要とするため、
ESP32 はサーバーへの接続時および config/mode 変更時に、config を `/esp32/config` で
サーバーに送ります（odom の同期用。web へは流れず、外部のプログラムには届きます）。


## ROS 2 との連携

ESP32 は、ROS 2 の側（例: [smabo-ros](https://github.com/smabo-smartphone-robot/smabo-ros)。Nav2 + MoveIt 2）にも直接はつなぎません。
ROS 2 の側が外部のプログラムとしてサーバー（smabo-app）につなぎ、ESP32 の `/scan`・`/wheel_vel`・`/joint_states` などを受け取ります。
ESP32 の設定を変える必要はありません。古い `config.json` に残っている `rosbridge` の設定は無視されます。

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
車輪ごとに PI 制御で duty を補正します（`/wheel_vel` と同じ 20 Hz 周期）。
`dc_drive`（エンコーダなし）は従来どおり指令を duty に換算するだけの開ループです。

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

## テスト

ESP32 がなくても、PC の Python でモーターの計算・設定の読み書き・停止タイマーを確かめられます。`machine` モジュールは `tests/conftest.py` の偽物に置き換わります。

```bash
pip install pytest
python -m pytest tests
```

## バージョンと互換性

ほかの smabo リポジトリとは、同じ minor 番号（`0.2.x` など）どうしで組み合わせます。プロトコル番号の対応表は
[smabo-protocol の README](https://github.com/smabo-smartphone-robot/smabo-protocol#バージョンと互換性) にあります。
