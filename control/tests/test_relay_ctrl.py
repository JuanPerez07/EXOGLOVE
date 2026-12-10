"""
Tests for the gpiochip lookup in relay_ctrl.py: the relay and the button must use the
gpiochip of the 40-pin header whatever number the kernel gives it (gpiochip15 on the Pi 5
with recent kernels), and fail with a clear message instead of falling back to RPi.GPIO.

relay_ctrl is loaded from its file with fake gpiozero modules, because the other tests
replace the whole module with a stub (hardware_fakes.install_hardware_stubs).
"""
import importlib.util
import struct
import sys
import types
from pathlib import Path
from unittest import mock

import pytest

RELAY_CTRL = Path(__file__).resolve().parents[1] / "relay_ctrl.py"


@pytest.fixture
def relay_ctrl(monkeypatch):
    """Real relay_ctrl module with gpiozero replaced by mocks."""
    gpiozero = types.ModuleType("gpiozero")
    gpiozero.Button = mock.MagicMock(name="Button")
    gpiozero.OutputDevice = mock.MagicMock(name="OutputDevice")
    lgpio_pins = types.ModuleType("gpiozero.pins.lgpio")
    lgpio_pins.LGPIOFactory = mock.MagicMock(name="LGPIOFactory")
    for name, module in {"gpiozero": gpiozero, "gpiozero.pins": types.ModuleType("gpiozero.pins"),
                         "gpiozero.pins.lgpio": lgpio_pins}.items():
        monkeypatch.setitem(sys.modules, name, module)
    monkeypatch.delenv("EXOGLOVE_GPIOCHIP", raising=False)
    monkeypatch.delenv("GPIOZERO_PIN_FACTORY", raising=False)

    spec = importlib.util.spec_from_file_location("relay_ctrl_under_test", RELAY_CTRL)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    module.LGPIOFactory = lgpio_pins.LGPIOFactory
    return module


# gpiodetect output of the Pi 5 where gpiozero's default (gpiochip4 / gpiochip0) failed
PI5_CHIPS = {11: "gpio-brcmstb@107d517c00", 12: "gpio-brcmstb@107d517c20",
             13: "gpio-brcmstb@107d508500", 14: "gpio-brcmstb@107d508520", 15: "pinctrl-rp1"}


def fake_chips(monkeypatch, relay_ctrl, chips):
    """/dev/gpiochipN devices with the given labels (None = permission denied)."""
    monkeypatch.setattr(relay_ctrl.glob, "glob", lambda pattern: [f"/dev/gpiochip{n}" for n in chips])

    def label(path):
        value = chips[int(path.rsplit("gpiochip", 1)[1])]
        if value is None:
            raise PermissionError(13, "Permission denied")
        return value
    monkeypatch.setattr(relay_ctrl, "gpiochip_label", label)


def test_chipinfo_ioctl_matches_the_kernel_header(relay_ctrl):
    # _IOR(0xB4, 0x01, struct gpiochip_info) from linux/gpio.h
    assert relay_ctrl.GPIO_GET_CHIPINFO_IOCTL == 0x8044B401


def test_label_is_read_from_the_chipinfo_ioctl(relay_ctrl, monkeypatch, tmp_path):
    device = tmp_path / "gpiochip15"
    device.write_bytes(b"")
    info = struct.pack("32s32sI", b"gpiochip15", b"pinctrl-rp1", 54)
    ioctl = mock.Mock(return_value=info)
    monkeypatch.setitem(sys.modules, "fcntl", types.SimpleNamespace(ioctl=ioctl))

    assert relay_ctrl.gpiochip_label(str(device)) == "pinctrl-rp1"
    assert ioctl.call_args.args[1] == relay_ctrl.GPIO_GET_CHIPINFO_IOCTL


def test_header_chip_is_found_by_label_whatever_its_number(relay_ctrl, monkeypatch):
    fake_chips(monkeypatch, relay_ctrl, PI5_CHIPS)
    assert relay_ctrl.find_header_gpiochip() == 15


def test_older_pi_header_chip_is_found(relay_ctrl, monkeypatch):
    fake_chips(monkeypatch, relay_ctrl, {0: "pinctrl-bcm2711", 1: "raspberrypi-exp-gpio"})
    assert relay_ctrl.find_header_gpiochip() == 0


def test_environment_variable_forces_the_chip(relay_ctrl, monkeypatch):
    fake_chips(monkeypatch, relay_ctrl, PI5_CHIPS)
    monkeypatch.setenv("EXOGLOVE_GPIOCHIP", "4")
    assert relay_ctrl.find_header_gpiochip() == 4


def test_relay_and_button_use_the_lgpio_factory_of_the_header_chip(relay_ctrl, monkeypatch):
    fake_chips(monkeypatch, relay_ctrl, PI5_CHIPS)
    relay = relay_ctrl.RelayControl()

    relay_ctrl.LGPIOFactory.assert_called_once_with(chip=15)
    factory = relay_ctrl.LGPIOFactory.return_value
    assert relay_ctrl.OutputDevice.call_args.kwargs["pin_factory"] is factory
    assert relay_ctrl.Button.call_args.kwargs["pin_factory"] is factory
    assert relay.is_ON


def test_missing_header_chip_fails_with_the_chips_found(relay_ctrl, monkeypatch):
    fake_chips(monkeypatch, relay_ctrl, {0: None, 1: "gpio-brcmstb@107d517c00"})
    with pytest.raises(RuntimeError, match=r"gpiochip0 \[<Permission denied>\].*EXOGLOVE_GPIOCHIP"):
        relay_ctrl.RelayControl()
    relay_ctrl.OutputDevice.assert_not_called()  # no silent fallback to RPi.GPIO


def test_lgpio_open_error_is_reported_with_the_chip(relay_ctrl, monkeypatch):
    fake_chips(monkeypatch, relay_ctrl, PI5_CHIPS)
    relay_ctrl.LGPIOFactory.side_effect = OSError("can not open gpiochip")
    with pytest.raises(RuntimeError, match="/dev/gpiochip15.*can not open gpiochip"):
        relay_ctrl.RelayControl()


def test_gpiozero_pin_factory_variable_keeps_gpiozero_choice(relay_ctrl, monkeypatch):
    monkeypatch.setenv("GPIOZERO_PIN_FACTORY", "mock")
    relay_ctrl.RelayControl()
    assert relay_ctrl.OutputDevice.call_args.kwargs["pin_factory"] is None
