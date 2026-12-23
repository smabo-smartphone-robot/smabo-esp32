"""The kinematics (drive_diff.py) and how the drive and the settings use it."""

import config_rules
import drivers
from config import Config


def _diff(cfg=None):
    return drivers.load("drive", "diff")(cfg or Config())


def test_diff_is_a_left_and_a_right_wheel():
    assert _diff().WHEELS == ("left", "right")


def test_wheels_and_body_turn_into_each_other():
    k = _diff()
    vx, wz = k.body(k.wheels(0.12, 0.8))
    assert abs(vx - 0.12) < 1e-9 and abs(wz - 0.8) < 1e-9


def test_full_speed_is_the_fastest_wheel_at_both_limits():
    cfg = Config()
    k = _diff(cfg)
    assert abs(k.full_speed() - max(abs(v) for v in k.wheels(cfg.get("dc.max_linear"),
                                                              cfg.get("dc.max_angular")))) < 1e-9


def test_a_drive_name_must_be_a_plain_name():
    for bad in ("../x", "diff.py", "", None):
        try:
            drivers.load("drive", bad)
        except ValueError:
            continue
        raise AssertionError(bad)


def test_changing_the_drive_needs_a_reboot():
    assert "dc.drive" in config_rules.reboot_reasons({"dc": {"drive": "mine"}}, {"dc": {"drive": "diff"}})
    assert "dc.drive" not in config_rules.reboot_reasons({"dc": {"drive": "diff"}}, {"dc": {"drive": "diff"}})


def test_diff_does_not_move_sideways():
    assert _diff().LATERAL is False


def test_the_info_tells_sideways_only_for_a_drive_that_says_so(tmp_path, monkeypatch):
    import server_link
    assert server_link._drive({"dc": {"drive": "diff"}}) == (False, ("left", "right"))
    assert server_link._drive({"dc": {"drive": "nosuchdrive"}}) == (False, ("left", "right"))
    (tmp_path / "drive_side.py").write_text("class Kinematics:\n    LATERAL = True\n    WHEELS = ('fl', 'fr', 'rl', 'rr')\n")
    monkeypatch.syspath_prepend(str(tmp_path))
    assert server_link._drive({"dc": {"drive": "side"}}) == (True, ("fl", "fr", "rl", "rr"))
