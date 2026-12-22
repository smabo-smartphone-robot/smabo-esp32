"""board.py and the board files: every board has the same names, and the template is complete."""

import importlib
import sys

import board
import board_esp32
import board_example


def test_desktop_python_uses_the_mcu_board():
    assert board.NAME == "mcu"


def test_the_template_has_everything_a_board_needs():
    for name in board.REQUIRED:
        assert hasattr(board_example, name), name
        assert hasattr(board_esp32, name), name


def test_the_template_has_the_same_pin_names_as_the_mcu():
    assert board_example.DC_PINS.keys() == board_esp32.DC_PINS.keys()
    assert board_example.I2C.keys() == board_esp32.I2C.keys()
    assert board_example.ENCODER["left"].keys() == board_esp32.ENCODER["left"].keys()
    assert board_example.LIDAR_UART.keys() == board_esp32.LIDAR_UART.keys()


def test_a_board_named_by_sys_platform_is_picked(monkeypatch):
    monkeypatch.setattr(sys, "platform", "example")
    try:
        assert importlib.reload(board).NAME == "example"
    finally:
        monkeypatch.undo()
        importlib.reload(board)
