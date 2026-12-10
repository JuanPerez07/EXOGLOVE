"""
Tests for the gpiochip lookup in relay_ctrl.py: the relay and the button must use the
gpiochip of the 40-pin header whatever number the kernel gives it (gpiochip15 on the Pi 5
with recent kernels), and fail with a clear message instead of falling back to RPi.GPIO.

relay_ctrl is loaded from its file with fake gpiozero modules, because the other tests
replace the whole module with a stub (hardware_fakes.install_hardware_stubs).
"""
import importlib.util
import os
import struct
import sys
import types
from pathlib import Path
from unittest import mock

import pytest

RELAY_CTRL = Path(__file__).resolve().parents[1] / "relay_ctrl.py"


class FakeLgpio(types.ModuleType):
    """lgpio whose gpiochip_open only succeeds for the chips that exist."""
    class error(Exception):
        pass

    def __init__(self):
        super().__init__("lgpio")
        self.existing_chips = {15}
        self.opened = []

    def gpiochip_open(self, chip):
        if chip not in self.existing_chips:
            raise self.error("can not open gpiochip")
        self.opened.append(chip)
        return chip << 16


def fake_gpiozero_lgpio(lgpio):
    """gpiozero.pins.lgpio of Raspberry Pi OS (python3-gpiozero): ignores the chip argument."""
    module = types.ModuleType("gpiozero.pins.lgpio")

    class LocalPiFactory:
        def __init__(self):
            self.local_setup_done = True

    class LGPIOPin:
        pass

    class LGPIOFactory(LocalPiFactory):
        def __init__(self, chip=None):
            super().__init__()
            chip = 4 if os.path.exists("/dev/gpiochip4") else 0  # chip argument ignored
            self._handle = lgpio.gpiochip_open(chip)
            self._chip = chip
            self.pin_class = LGPIOPin

        @property
        def chip(self):
            return self._chip

    module.LGPIOFactory, module.LGPIOPin = LGPIOFactory, LGPIOPin
    return module


@pytest.fixture
def relay_ctrl(monkeypatch):
    """Real relay_ctrl module with gpiozero and lgpio replaced by fakes."""
    gpiozero = types.ModuleType("gpiozero")
    gpiozero.Button = mock.MagicMock(name="Button")
    gpiozero.OutputDevice = mock.MagicMock(name="OutputDevice")
    lgpio = FakeLgpio()
    lgpio_pins = fake_gpiozero_lgpio(lgpio)
    for name, module in {"gpiozero": gpiozero, "gpiozero.pins": types.ModuleType("gpiozero.pins"),
                         "gpiozero.pins.lgpio": lgpio_pins, "lgpio": lgpio}.items():
        monkeypatch.setitem(sys.modules, name, module)
    monkeypatch.delenv("EXOGLOVE_GPIOCHIP", raising=False)
    monkeypatch.delenv("GPIOZERO_PIN_FACTORY", raising=False)
    monkeypatch.delenv("LG_WD", raising=False)

    spec = importlib.util.spec_from_file_location("relay_ctrl_under_test", RELAY_CTRL)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    module.lgpio, module.LGPIOFactory = lgpio, lgpio_pins.LGPIOFactory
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
    # Raspberry Pi OS' LGPIOFactory ignores chip=15 and opens gpiochip0, which does not
    # exist on that Pi: the service failed with "can not open gpiochip"
    fake_chips(monkeypatch, relay_ctrl, PI5_CHIPS)
    relay = relay_ctrl.RelayControl()

    factory = relay_ctrl.OutputDevice.call_args.kwargs["pin_factory"]
    assert isinstance(factory, relay_ctrl.LGPIOFactory)
    assert factory.chip == 15 and relay_ctrl.lgpio.opened == [15]
    assert factory.local_setup_done and factory.pin_class.__name__ == "LGPIOPin"
    assert relay_ctrl.Button.call_args.kwargs["pin_factory"] is factory
    assert relay.is_ON


def test_missing_header_chip_fails_with_the_chips_found(relay_ctrl, monkeypatch):
    fake_chips(monkeypatch, relay_ctrl, {0: None, 1: "gpio-brcmstb@107d517c00"})
    with pytest.raises(RuntimeError, match=r"gpiochip0 \[<Permission denied>\].*EXOGLOVE_GPIOCHIP"):
        relay_ctrl.RelayControl()
    relay_ctrl.OutputDevice.assert_not_called()  # no silent fallback to RPi.GPIO


def test_lgpio_open_error_is_reported_with_the_chip(relay_ctrl, monkeypatch):
    fake_chips(monkeypatch, relay_ctrl, PI5_CHIPS)
    relay_ctrl.lgpio.existing_chips = set()
    monkeypatch.setattr(relay_ctrl.os, "open", mock.Mock(side_effect=PermissionError(13, "Permission denied")))
    with pytest.raises(RuntimeError, match=r"/dev/gpiochip15.*can not open gpiochip "
                                           r"\(O_RDWR open: Permission denied; uid=\d+ gid=\d+ groups="):
        relay_ctrl.RelayControl()


def test_gpiozero_pin_factory_variable_keeps_gpiozero_choice(relay_ctrl, monkeypatch):
    monkeypatch.setenv("GPIOZERO_PIN_FACTORY", "mock")
    relay_ctrl.RelayControl()
    assert relay_ctrl.OutputDevice.call_args.kwargs["pin_factory"] is None


def test_lgpio_is_imported_with_a_private_writable_workdir(relay_ctrl, monkeypatch, tmp_path):
    # lgpio creates its .lgd-nfyN FIFO in $LG_WD on import and chdirs the process there;
    # the service working directory (/opt/exoglove/current/control) is not writable
    monkeypatch.setattr(relay_ctrl.tempfile, "gettempdir", lambda: str(tmp_path))
    service_dir = tmp_path / "control"
    service_dir.mkdir()
    monkeypatch.chdir(service_dir)

    def fake_lgpio_import(name):
        workdir = os.environ["LG_WD"]
        (Path(workdir) / ".lgd-nfy0").write_bytes(b"")
        os.chdir(workdir)
        return types.ModuleType(name)
    monkeypatch.setattr(relay_ctrl.importlib, "import_module", fake_lgpio_import)

    relay_ctrl.import_lgpio()

    workdir = Path(os.environ["LG_WD"])
    assert workdir.parent == tmp_path and workdir.name.startswith("exoglove-lgpio-")
    assert (workdir / ".lgd-nfy0").exists()
    assert os.stat(workdir).st_mode & 0o777 == 0o700
    assert Path.cwd() == service_dir  # working directory restored


def test_lg_wd_already_set_is_respected(relay_ctrl, monkeypatch, tmp_path):
    monkeypatch.setenv("LG_WD", str(tmp_path))
    monkeypatch.setattr(relay_ctrl.importlib, "import_module", lambda name: types.ModuleType(name))
    relay_ctrl.import_lgpio()
    assert os.environ["LG_WD"] == str(tmp_path)


def test_lgpio_load_error_is_reported_with_its_workdir(relay_ctrl, monkeypatch):
    fake_chips(monkeypatch, relay_ctrl, PI5_CHIPS)
    monkeypatch.setenv("LG_WD", "/read-only")
    error = FileNotFoundError(2, "No such file or directory", ".lgd-nfy-3")
    monkeypatch.setattr(relay_ctrl.importlib, "import_module", mock.Mock(side_effect=error))
    with pytest.raises(RuntimeError, match=r"cannot load lgpio \(LG_WD=/read-only\).*lgd-nfy-3"):
        relay_ctrl.RelayControl()
