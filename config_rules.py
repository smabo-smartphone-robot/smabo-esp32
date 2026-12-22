"""Rules about the settings that do not need the running robot: which changes
need a reboot, and keeping the Wi-Fi password write-only."""


def reboot_reasons(config_dict, current=None):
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
    if isinstance(dc, dict) and "drive" in dc and dc["drive"] != (current or {}).get("dc", {}).get("drive"):
        reasons.append("dc.drive")
    enc = config_dict.get("encoder")
    if isinstance(enc, dict):
        for side in ("left", "right"):
            if side in enc:
                reasons.append("encoder.%s" % side)
    current = current or {}
    for key in ("dc", "encoder", "servos"):
        if changes_driver(config_dict.get(key), current.get(key) or {}):
            reasons.append("%s.driver" % key)
    new = config_dict.get("servos")
    new = new.get("joints") if isinstance(new, dict) else None
    if isinstance(new, dict):
        old = (current.get("servos") or {}).get("joints") or {}
        if any(changes_driver(s, old.get(n) or {}) for n, s in new.items()):
            reasons.append("servos.joints.driver")
    return reasons


def changes_driver(patch, current):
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
