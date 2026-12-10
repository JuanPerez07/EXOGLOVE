"""
Test doubles for the Exoglove hardware, shared by control/tests and frontend/tests.

install_hardware_stubs() registers stub modules for the hardware-only packages
(odrive, bluezero, gpiozero via relay_ctrl) so exoglove_core can be imported on any
machine; call it before importing exoglove_core. FakeDrive replaces the ODrive board;
FakeDrive.disconnect() imitates a board that disappears (USB unplugged or power cut).
"""
import sys
import types
from unittest import mock

# ODrive state values used by the controller (odrive.enums)
IDLE, FULL_CALIB, CLOSED_LOOP = 1, 3, 8


class DeviceLostException(Exception):
    """Same name and message as odrive.DeviceLostException (odrive 0.6.x)."""

    def __init__(self, serial_number="206535805748"):
        super().__init__(f"Device {serial_number} disconnected")


class LostObject:
    """Any attribute read or write of a disconnected board raises DeviceLostException."""

    def __getattr__(self, name):
        raise DeviceLostException()

    def __setattr__(self, name, value):
        raise DeviceLostException()


def install_hardware_stubs():
    """Registers stub modules for the hardware-only packages imported by exoglove_core."""
    enums = types.ModuleType("odrive.enums")
    enums.AXIS_STATE_IDLE = IDLE
    enums.AXIS_STATE_FULL_CALIBRATION_SEQUENCE = FULL_CALIB
    enums.AXIS_STATE_CLOSED_LOOP_CONTROL = CLOSED_LOOP
    enums.__all__ = ["AXIS_STATE_IDLE", "AXIS_STATE_FULL_CALIBRATION_SEQUENCE", "AXIS_STATE_CLOSED_LOOP_CONTROL"]
    odrive = types.ModuleType("odrive")
    odrive.enums = enums
    odrive.find_any = mock.Mock(side_effect=RuntimeError("no ODrive in tests"))
    odrive.DeviceLostException = DeviceLostException

    bluezero = types.ModuleType("bluezero")
    for name in ("peripheral", "adapter", "device"):
        setattr(bluezero, name, mock.MagicMock(name=f"bluezero.{name}"))

    relay_ctrl = types.ModuleType("relay_ctrl")
    relay_ctrl.RelayControl = mock.MagicMock(name="RelayControl")

    stubs = {"odrive": odrive, "odrive.enums": enums, "bluezero": bluezero, "relay_ctrl": relay_ctrl}
    for name, module in stubs.items():
        sys.modules.setdefault(name, module)  # keep a stub already installed by another test module


class FakeAxis:
    """ODrive axis: records every requested state and fails the calibration if not wired."""

    def __init__(self, name):
        self.name = name
        self.wired = True
        self.lost = False
        self.states = []
        self.motor = types.SimpleNamespace(config=types.SimpleNamespace(), error=0)
        self.encoder = types.SimpleNamespace(config=types.SimpleNamespace(), error=0)
        self.controller = types.SimpleNamespace(config=types.SimpleNamespace(), error=0, input_vel=0.0)

    @property
    def requested_state(self):
        if self.lost:
            raise DeviceLostException()
        return self.states[-1] if self.states else IDLE

    @requested_state.setter
    def requested_state(self, state):
        if self.lost:
            raise DeviceLostException()
        self.states.append(state)
        if state == FULL_CALIB and not self.wired:
            self.encoder.error = 0x2  # what the calibration reports with the motor unplugged

    def disconnect(self):
        self.lost = True
        self.motor = self.encoder = self.controller = LostObject()

    def __repr__(self):
        return f"FakeAxis({self.name})"


class FakeDrive:
    def __init__(self):
        self.axis0 = FakeAxis("M0")
        self.axis1 = FakeAxis("M1")
        self.config = types.SimpleNamespace()
        self.clear_errors_calls = 0
        self.lost = False
        self.voltage = 24.0

    @property
    def vbus_voltage(self):
        if self.lost:
            raise DeviceLostException()
        return self.voltage

    def disconnect(self):
        """The board disappears: every later access to it raises DeviceLostException."""
        self.lost = True
        self.config = LostObject()
        for axis in (self.axis0, self.axis1):
            axis.disconnect()

    def clear_errors(self):
        if self.lost:
            raise DeviceLostException()
        self.clear_errors_calls += 1
        for axis in (self.axis0, self.axis1):
            axis.motor.error = axis.encoder.error = axis.controller.error = 0


class EventRecorder:
    """Listener of ExogloveController that keeps every event."""

    def __init__(self):
        self.events = []

    def __call__(self, event):
        self.events.append(event)

    def statuses(self):
        return [e["status"] for e in self.events if "status" in e]

    def has(self, key):
        return any(key in e for e in self.events)

    def clear(self):
        self.events.clear()


def make_controller(core, monkeypatch, relay=None):
    """ExogloveController with instant calibration and a mock relay (not started)."""
    monkeypatch.setattr(core, "CALIB_TIME", 0)
    monkeypatch.setattr(core, "IDLE_SETTLE_TIME", 0)
    relay = relay or mock.Mock(name="relay")
    return core.ExogloveController(relay_factory=lambda: relay)


def calibrate(controller, drive=None):
    """Runs the start-up calibration with the default mapping on a FakeDrive."""
    drive = drive or FakeDrive()
    controller.my_drive = drive
    controller.configure_odrive(drive)
    return drive
