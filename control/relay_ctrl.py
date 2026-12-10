#!/usr/bin/env python3
"""
Relay class to control using gpiozero on Raspberry Pi.
Supports active-low relay modules (most common).
"""
import glob
import os
import re

from gpiozero import Button, OutputDevice
from signal import pause

# Labels of the gpiochip that drives the 40-pin header (Pi 5: RP1; Pi 4 and older: SoC).
HEADER_CHIP_LABELS = ("pinctrl-rp1", "pinctrl-bcm2712", "pinctrl-bcm2711", "pinctrl-bcm2835")


def find_header_gpiochip():
    """Return the number of the gpiochip that drives the 40-pin header, or None.

    gpiozero only tries /dev/gpiochip4 (Pi 5) and /dev/gpiochip0, but the kernel can
    number the chips differently (e.g. gpiochip11..15), so look for it by its label.
    The EXOGLOVE_GPIOCHIP environment variable forces a chip number.
    """
    forced = os.environ.get("EXOGLOVE_GPIOCHIP")
    if forced:
        return int(forced)
    try:
        import lgpio
    except ImportError:
        return None
    chips = sorted(int(re.search(r"(\d+)$", path).group(1)) for path in glob.glob("/dev/gpiochip*"))
    for chip in chips:
        try:
            handle = lgpio.gpiochip_open(chip)
        except lgpio.error:
            continue
        try:
            label = lgpio.gpio_get_chip_info(handle)[3]
        finally:
            lgpio.gpiochip_close(handle)
        if label in HEADER_CHIP_LABELS:
            return chip
    return None


def default_pin_factory():
    """lgpio factory bound to the header gpiochip; None lets gpiozero pick its default."""
    chip = find_header_gpiochip()
    if chip is None:
        return None
    from gpiozero.pins.lgpio import LGPIOFactory
    return LGPIOFactory(chip=chip)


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