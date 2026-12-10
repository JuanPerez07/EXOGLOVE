#!/usr/bin/env python3
"""
Relay class to control using gpiozero on Raspberry Pi.
Supports active-low relay modules (most common).
"""
import glob
import importlib
import os
import re
import struct
import tempfile

from gpiozero import Button, OutputDevice
from signal import pause

# Labels of the gpiochip that drives the 40-pin header (Pi 5: RP1; Pi 4 and older: SoC).
HEADER_CHIP_LABELS = ("pinctrl-rp1", "pinctrl-bcm2712", "pinctrl-bcm2711", "pinctrl-bcm2835")

# Linux GPIO uAPI: struct gpiochip_info {char name[32]; char label[32]; __u32 lines;}
_CHIPINFO_FORMAT = "32s32sI"
GPIO_GET_CHIPINFO_IOCTL = (2 << 30) | (struct.calcsize(_CHIPINFO_FORMAT) << 16) | (0xB4 << 8) | 0x01


def gpiochip_label(path):
    """Label of a /dev/gpiochipN device, read with the kernel ioctl (same as gpiodetect)."""
    import fcntl
    with open(path, "rb", buffering=0) as dev:
        info = fcntl.ioctl(dev.fileno(), GPIO_GET_CHIPINFO_IOCTL, bytes(struct.calcsize(_CHIPINFO_FORMAT)))
    return struct.unpack(_CHIPINFO_FORMAT, info)[1].split(b"\0", 1)[0].decode()


def list_gpiochips():
    """[(chip number, label or error text)] of every /dev/gpiochipN, sorted by number."""
    chips = []
    for path in glob.glob("/dev/gpiochip*"):
        match = re.search(r"gpiochip(\d+)$", path)
        if not match:
            continue
        try:
            label = gpiochip_label(path)
        except OSError as e:
            label = f"<{e.strerror or e}>"
        chips.append((int(match.group(1)), label))
    return sorted(chips)


def find_header_gpiochip():
    """Number of the gpiochip that drives the 40-pin header, or None.

    gpiozero only tries /dev/gpiochip4 (Pi 5) and /dev/gpiochip0, but the kernel can
    number the chips differently (e.g. gpiochip11..15), so look for it by its label.
    The EXOGLOVE_GPIOCHIP environment variable forces a chip number.
    """
    forced = os.environ.get("EXOGLOVE_GPIOCHIP", "").strip()
    if forced:
        return int(forced)
    for chip, label in list_gpiochips():
        if label in HEADER_CHIP_LABELS:
            return chip
    return None


def lgpio_workdir():
    """Private, writable directory for lgpio's notification FIFOs (.lgd-nfyN)."""
    path = os.path.join(tempfile.gettempdir(), f"exoglove-lgpio-{os.getuid()}")
    os.makedirs(path, mode=0o700, exist_ok=True)
    return path


def import_lgpio():
    """Import lgpio so that it works from a read-only working directory.

    On import, lgpio creates a FIFO (.lgd-nfyN) in $LG_WD, or in the current directory
    if LG_WD is not set, and chdirs the whole process there. The service runs in
    /opt/exoglove/current/control, which the app user cannot write, so the import failed
    with "No such file or directory: '.lgd-nfy-3'". Point LG_WD to a private writable
    directory and restore the working directory afterwards.
    """
    os.environ.setdefault("LG_WD", lgpio_workdir())
    cwd = os.getcwd()
    try:
        return importlib.import_module("lgpio")
    finally:
        os.chdir(cwd)


def gpiochip_open_diagnostics(chip):
    """Why lgpio could not open /dev/gpiochipN: it hides the errno, so retry the same open.

    lgpio opens the device with O_RDWR and only reports "can not open gpiochip".
    """
    path = f"/dev/gpiochip{chip}"
    try:
        os.close(os.open(path, os.O_RDWR | os.O_CLOEXEC))
        result = "O_RDWR open OK now"
    except OSError as e:
        result = f"O_RDWR open: {e.strerror or e}"
    groups = ",".join(str(g) for g in os.getgroups())
    return f"{result}; uid={os.getuid()} gid={os.getgid()} groups={groups}"


def header_lgpio_factory(chip):
    """gpiozero LGPIOFactory that really uses /dev/gpiochip<chip>.

    The gpiozero of Raspberry Pi OS (python3-gpiozero, used by the service because its
    virtual environment has --system-site-packages) ignores the chip argument and only
    tries gpiochip4 or gpiochip0. The PyPI version honours it. Open the chip here, as
    LGPIOFactory.__init__ does, so both versions use the header chip.
    """
    import lgpio
    from gpiozero.pins.lgpio import LGPIOFactory, LGPIOPin

    class HeaderChipLGPIOFactory(LGPIOFactory):
        def __init__(self, chip):
            super(LGPIOFactory, self).__init__()  # LocalPiFactory setup, skipping the chip choice
            self._handle = lgpio.gpiochip_open(chip)
            self._chip = chip
            self.pin_class = LGPIOPin

    return HeaderChipLGPIOFactory(chip)


def default_pin_factory():
    """lgpio factory bound to the header gpiochip.

    Returns None (gpiozero's own choice) only when GPIOZERO_PIN_FACTORY is set, e.g. the
    mock factory for development. Otherwise it raises a clear error instead of letting
    gpiozero fall back to RPi.GPIO, which does not work on the Pi 5.
    """
    if os.environ.get("GPIOZERO_PIN_FACTORY"):
        return None
    chip = find_header_gpiochip()
    if chip is None:
        found = ", ".join(f"gpiochip{n} [{label}]" for n, label in list_gpiochips()) or "none"
        raise RuntimeError(f"no gpiochip for the 40-pin header (found: {found}); "
                           "set EXOGLOVE_GPIOCHIP=<n> (see gpiodetect)")
    try:
        import_lgpio()
        from gpiozero.pins.lgpio import LGPIOFactory  # noqa: F401 (checks that it exists)
    except ImportError as e:
        raise RuntimeError(f"lgpio not available ({e}): install python3-lgpio and create the "
                           "virtual environment with --system-site-packages") from e
    except Exception as e:
        raise RuntimeError(f"cannot load lgpio (LG_WD={os.environ.get('LG_WD')}): {e}") from e
    try:
        factory = header_lgpio_factory(chip)
    except Exception as e:
        raise RuntimeError(f"cannot open /dev/gpiochip{chip} with lgpio: {e} "
                           f"({gpiochip_open_diagnostics(chip)})") from e
    print(f"Relay and button on /dev/gpiochip{chip}")
    return factory


class RelayControl:
    # PINOUT CONFIG
    BUTTON_PIN = 17 # switched to gpio 17 as gpio 3 is SCL in I2C bus by default 
    RELAY_PIN = 4
    
    # constructor: relay works low-active and initially is OFF
    def __init__ (self, active_high=False, initial_st=False):
        self.is_ON = not initial_st
        self.active_high = active_high
        
        # create the relay and button obj on the gpiochip of the 40-pin header
        factory = default_pin_factory()
        self.relay = OutputDevice(self.RELAY_PIN, active_high=self.active_high, initial_value=initial_st,
                                  pin_factory=factory)
        self.button = Button(self.BUTTON_PIN, pull_up=True, pin_factory=factory)

        # event assignment
        self.button.when_pressed = self.button_pressed
        # update status of relay
        self.toggle()
    
    def toggle(self):
        self.relay.on() if self.is_ON else self.relay.off()

    def button_pressed(self):
        self.is_ON = not self.is_ON
        self.toggle() # update relay 
    
    def set(self, st):
        self.is_ON = st
        self.toggle()    
    
    # main loop event
    def run (self):
        pause()
