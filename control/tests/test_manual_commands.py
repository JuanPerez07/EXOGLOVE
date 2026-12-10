"""
Tests of the commands simulated from the interfaces (ExogloveController.send_manual_command):
they move the motors exactly as the BLE master does, follow the role after a motor
swap, stop with "0000" or the watchdog, and coexist with the master: its idle messages
do not stop a held command and its real commands always win.
"""
import threading
import time

import pytest

from hardware_fakes import EventRecorder, FakeDrive, calibrate, install_hardware_stubs, make_controller

install_hardware_stubs()
import exoglove_core as core  # noqa: E402

from conftest import wait_until  # noqa: E402


@pytest.fixture
def events():
    return EventRecorder()


@pytest.fixture
def controller(monkeypatch, events):
    ctrl = make_controller(core, monkeypatch)
    ctrl.add_listener(events)
    yield ctrl
    ctrl.shutdown_event.set()


@pytest.fixture
def drive():
    return FakeDrive()


@pytest.fixture
def ready(controller, drive):
    calibrate(controller, drive)
    return controller


def ble(controller, msg):
    controller.rx_handler(msg.encode(), {})


def velocities(drive):
    return drive.axis0.controller.input_vel, drive.axis1.controller.input_vel


@pytest.mark.parametrize("code, expected", [
    ("0001", (15.0, 0.0)),   # SUP -> wrist (M0)
    ("0010", (-15.0, 0.0)),  # PRN
    ("0100", (0.0, 1.0)),    # OPN -> hand (M1)
    ("1000", (0.0, -1.0)),   # CLS
])
def test_manual_command_moves_like_the_ble_master(ready, drive, code, expected):
    assert ready.send_manual_command(code) is True
    assert velocities(drive) == expected
    assert (ready.last_msg, ready.last_msg_source) == (code, "UI")
    state = ready.snapshot()
    assert (state["last_ble_msg"], state["last_msg_source"]) == (code, "UI")


def test_stop_command_stops_both_motors(ready, drive):
    ready.send_manual_command("0001")
    assert ready.send_manual_command("0000") is True
    assert velocities(drive) == (0.0, 0.0)


def test_manual_command_uses_the_current_setpoint(ready, drive):
    ready.set_setpoint(core.ROLE_WRIST, 7.5)
    ready.send_manual_command("0001")
    assert drive.axis0.controller.input_vel == 7.5


def test_manual_command_follows_the_role_after_the_swap(ready, drive):
    ready.motor_swap_task()
    ready.send_manual_command("0001")  # wrist now on M1
    assert velocities(drive) == (0.0, 15.0)
    ready.send_manual_command("0100")  # hand now on M0
    assert velocities(drive) == (1.0, 0.0)


@pytest.mark.parametrize("code", ["", "0011", "1111", "abcd", "00001"])
def test_unknown_commands_are_rejected(ready, drive, code):
    with pytest.raises(ValueError):
        ready.send_manual_command(code)
    assert velocities(drive) == (0.0, 0.0)


def test_manual_command_of_a_role_without_motor_is_refused(controller, drive):
    drive.axis1.wired = False  # hand calibration fails
    calibrate(controller, drive)
    assert controller.send_manual_command("0100") is False
    assert drive.axis1.controller.input_vel == 0.0
    assert controller.send_manual_command("0001") is True  # the wrist works
    wrist, hand = controller.snapshot()["roles"]
    assert (wrist["manual_available"], hand["manual_available"]) == (True, False)


def test_manual_commands_need_a_calibrated_odrive(controller):
    assert controller.send_manual_command("0001") is False
    assert controller.send_manual_command("0000") is True  # stop is always accepted
    assert [r["manual_available"] for r in controller.snapshot()["roles"]] == [False, False]


def test_snapshot_lists_the_buttons_of_the_physical_interface(controller):
    wrist, hand = controller.snapshot()["roles"]
    assert [(c["code"], c["label"]) for c in wrist["commands"]] == [("0010", "PRN"), ("0001", "SUP")]
    assert [(c["code"], c["label"]) for c in hand["commands"]] == [("0100", "OPN"), ("1000", "CLS")]
    assert wrist["commands"][0]["name"] == "Pronation"


# --- coexistence with the BLE master ----------------------------------------------
def test_idle_messages_of_the_master_do_not_stop_a_held_command(ready, drive):
    ready.send_manual_command("0001")
    ble(ready, "0000")  # master with ENABLE on and no button pressed (every 250 ms)
    assert drive.axis0.controller.input_vel == 15.0
    assert ready.last_msg_source == "UI"


def test_idle_messages_of_the_master_apply_again_after_the_release(ready, drive):
    ready.send_manual_command("0001")
    ready.send_manual_command("0000")  # button released
    ready.send_manual_command("0000")
    ble(ready, "0000")
    assert ready.last_msg_source == "BLE"


def test_a_real_command_of_the_master_wins(ready, drive):
    ready.send_manual_command("0001")
    ble(ready, "1000")  # physical CLS pressed
    assert velocities(drive) == (0.0, -1.0)
    assert ready.send_manual_command("0001") is False  # refused while the master commands
    assert velocities(drive) == (0.0, -1.0)
    assert [r["manual_available"] for r in ready.snapshot()["roles"]] == [False, False]


def test_manual_commands_are_accepted_again_after_the_master_goes_quiet(ready, drive, monkeypatch):
    monkeypatch.setattr(core, "WATCHDOG_THRES", 0.05)
    ble(ready, "1000")
    time.sleep(0.08)
    assert ready.send_manual_command("0001") is True
    assert drive.axis0.controller.input_vel == 15.0


# --- watchdog ---------------------------------------------------------------------
def test_watchdog_stops_a_command_that_is_not_repeated(ready, drive, monkeypatch):
    monkeypatch.setattr(core, "WATCHDOG_THRES", 0.05)
    threading.Thread(target=ready.watchdog_task, daemon=True).start()
    ready.send_manual_command("0001")
    assert wait_until(lambda: drive.axis0.controller.input_vel == 0.0)


def test_after_the_watchdog_the_same_command_moves_again(ready, drive, monkeypatch):
    """The watchdog forgets the last command, so a repeated one is applied again."""
    monkeypatch.setattr(core, "WATCHDOG_THRES", 0.05)
    threading.Thread(target=ready.watchdog_task, daemon=True).start()
    ready.send_manual_command("0001")
    assert wait_until(lambda: drive.axis0.controller.input_vel == 0.0)
    ready.send_manual_command("0001")
    assert drive.axis0.controller.input_vel == 15.0


def test_held_command_repeated_faster_than_the_watchdog_keeps_moving(ready, drive, monkeypatch):
    monkeypatch.setattr(core, "WATCHDOG_THRES", 0.15)
    threading.Thread(target=ready.watchdog_task, daemon=True).start()
    deadline = time.monotonic() + 0.6
    while time.monotonic() < deadline:
        ready.send_manual_command("0100")
        assert drive.axis1.controller.input_vel == 1.0
        time.sleep(0.03)
