"""ESP32 (the classic ESP32 DevKitC): default pins and the Wi-Fi radio.

The settings (config.json) can change every pin; these are only the defaults.
For the ESP32-S3 DevKitC-1, apply configs/config.esp32s3-devkitc1.json.
"""

NAME = "mcu"

# Adjacent pads 18/5 on the right header (the 23/22/21/19 run next to it is
# taken by the wheel encoders).
I2C = {"sda": 18, "scl": 5, "freq": 400000}

# TB6612FNG. These 7 pads sit in one run on the left header, so a ribbon of
# still-joined jumper wires plugs straight across the TB6612FNG control header
# in the breakout's order. Input-only pins (34/35/36/39) are avoided since motor
# outputs need drive capability.
DC_PINS = {
    "pwma": 32, "ain2": 33, "ain1": 25,
    "stby": 26,
    "bin1": 27, "bin2": 14, "pwmb": 12,
}

# The four GPIOs next to TX/RX on the right header (23, 22, 21, 19), so one
# ribbon of jumper wires reaches both encoders.
ENCODER = {"left": {"a": 19, "b": 21}, "right": {"a": 22, "b": 23}}

# The adjacent free pads 4/0 on the right header. "tx" is never wired (the LD06
# only transmits) but is set so the UART does not grab its default TX pin.
LIDAR_UART = {"uart": 2, "rx": 4, "tx": 0}


def wlan(hostname):
    """The station interface, switched on, named ``hostname`` (for mDNS / DHCP)."""
    import network
    # network.hostname must be set before active()
    try:
        network.hostname(hostname)
    except Exception:
        pass
    sta = network.WLAN(network.STA_IF)
    sta.active(True)
    try:
        sta.config(dhcp_hostname=hostname)
    except Exception:
        pass
    # Wi-Fi power saving delays every ACK by up to a beacon interval, which
    # caps TCP to a few KB/s: too slow for /scan. Keep the radio awake.
    try:
        sta.config(pm=sta.PM_NONE)
    except Exception:
        pass
    return sta
