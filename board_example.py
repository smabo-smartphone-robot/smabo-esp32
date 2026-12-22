"""Template for a board of your own (a microcontroller other than the ESP32).

Only the ESP32 is supported and tested. To try another board that runs
MicroPython with Wi-Fi (e.g. a Raspberry Pi Pico W), copy this file to
``board_<sys.platform>.py`` (``import sys; print(sys.platform)`` on the board:
"rp2" on a Pico W), set the values marked below, and send it with the others.
board.py picks it by that name; no other file changes.

Everything else (motors, servos, encoders, the lidar, the server link, REST)
uses MicroPython's common modules (machine, network, bluetooth). Without
bluetooth, Wi-Fi setup over Bluetooth (Improv) is skipped. Without native code,
fastpath.py falls back to plain Python.

The settings (config.json) can change every pin; these are only the defaults.
"""

# --- 1. the board's name (shown in logs) ---
NAME = "example"

# --- 2. the default pins (GPIO numbers of this board) ---
I2C = {"sda": 4, "scl": 5, "freq": 400000}
DC_PINS = {
    "pwma": 6, "ain2": 7, "ain1": 8,
    "stby": 9,
    "bin1": 10, "bin2": 11, "pwmb": 12,
}
ENCODER = {"left": {"a": 13, "b": 14}, "right": {"a": 15, "b": 16}}
LIDAR_UART = {"uart": 1, "rx": 17, "tx": 18}


def wlan(hostname):
    """The station interface, switched on, named ``hostname`` (for mDNS / DHCP)."""
    import network
    # --- 3. bring the Wi-Fi radio up (this is the common MicroPython way) ---
    try:
        network.hostname(hostname)
    except Exception:
        pass
    sta = network.WLAN(network.STA_IF)
    sta.active(True)
    return sta
