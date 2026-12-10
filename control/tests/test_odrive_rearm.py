"""
Tests of the ODrive loss detection and re-arm in exoglove_core.ExogloveController (no
GUI): when the board disappears (USB unplugged or power cut) the roles are detached and
marked DISCONNECTED and the relay cuts the power; the re-arm power cycles the board
through the relay, reconnects it and re-runs the full calibration, keeping the motor
mapping, so the normal cycle (BLE commands, swap) goes on.

The ODrive board is replaced by FakeDrive (FakeDrive.disconnect() imitates the loss) and
the hardware-only packages by stub modules (hardware_fakes.py).
"""
import threading

import pytest

from hardware_fakes import (CLOSED_LOOP, FULL_CALIB, IDLE, DeviceLostException, EventRecorder, FakeDrive,
                            calibrate, install_hardware_stubs, make_controller)

install_hardware_stubs()
import exoglove_core as core  # noqa: E402

from conftest import wait_until  # noqa: E402


@pytest.fixture
def events():
    return EventRecorder()


@pytest.fixture
def controller(monkeypatch, events):
    monkeypatch.setattr(core, "RELAY_OFF_TIME", 0)
    monkeypatch.setattr(core, "ODRIVE_POLL_PERIOD", 0.01)
    ctrl = make_controller(core, monkeypatch)
    ctrl.add_listener(events)
    yield ctrl
    ctrl.shutdown_event.set()


@pytest.fixture
def drive():
    return FakeDrive()


@pytest.fixture
def ready(controller, drive, events):
    """Controller after the start-up calibration with the default mapping (Wrist->M0, Hand->M1)."""
    calibrate(controller, drive)
    controller.relay.reset_mock()
    events.clear()
    return controller


class FindAny:
    """Replacement of odrive.find_any returning the given boards in order (None: timeout)."""

    def __init__(self, *drives):
        self.drives = list(drives)
        self.calls = []

    def __call__(self, **kwargs):
        self.calls.append(kwargs)
        drive = self.drives.pop(0)
        if drive is None:
            raise TimeoutError
        return drive


def send(controller, msg):
    controller.last_msg = None  # every command is new for the BLE handler
    controller.rx_handler(msg.encode(), {})


def run_monitor(controller):
    thread = threading.Thread(target=controller.odrive_monitor_task, name="ODriveMonitor", daemon=True)
    thread.start()
    return thread


# --- loss detection ---------------------------------------------------------------
def test_is_device_lost_recognises_the_odrive_errors():
    assert core.is_device_lost(DeviceLostException())
    assert core.is_device_lost(core.ODriveDisconnected("x"))
    assert not core.is_device_lost(RuntimeError("calibration error"))


def test_monitor_detects_the_loss_cuts_the_power_and_detaches_the_roles(ready, drive, events):
    run_monitor(ready)
    drive.disconnect()
    assert wait_until(lambda: ready.my_drive is None)
    assert ready.m1 is None and ready.m2 is None
    assert ready.odrive_lost.is_set()
    assert ready.motor_status == {core.ROLE_WRIST: "DISCONNECTED", core.ROLE_HAND: "DISCONNECTED"}
    ready.relay.set.assert_called_once_with(False)
    assert {"odrive_connected": False} in events.events
    assert any(s.startswith("ODrive disconnected (Device 206535805748 disconnected): power cut for safety")
               for s in events.statuses())
    state = ready.snapshot()
    assert state["odrive_connected"] is False and state["odrive_lost"] is True
    assert state["swap_available"] is False and state["rearm_available"] is True


def test_monitor_tolerates_isolated_read_errors(ready, drive, monkeypatch):
    calls = {"n": 0}

    class Flaky(FakeDrive):
        @property
        def vbus_voltage(self):
            calls["n"] += 1
            if calls["n"] == 1:
                raise OSError("USB timeout")
            return 24.0

    flaky = Flaky()
    ready.my_drive = flaky
    run_monitor(ready)
    assert wait_until(lambda: calls["n"] > 3)
    assert ready.my_drive is flaky  # one failed read is not a loss


def test_repeated_read_errors_are_a_loss(ready, monkeypatch):
    class Broken(FakeDrive):
        @property
        def vbus_voltage(self):
            raise OSError("USB timeout")

    ready.my_drive = Broken()
    run_monitor(ready)
    assert wait_until(lambda: ready.my_drive is None)
    ready.relay.set.assert_called_once_with(False)


def test_the_loss_is_handled_once(ready, drive, events):
    assert ready.handle_odrive_lost(drive, DeviceLostException()) is True
    assert ready.handle_odrive_lost(drive, DeviceLostException()) is False
    ready.relay.set.assert_called_once_with(False)
    assert sum(s.startswith("ODrive disconnected") for s in events.statuses()) == 1


def test_ble_commands_after_the_loss_do_not_break_the_server(ready, drive):
    drive.disconnect()
    send(ready, "0001")  # the motor write fails: loss detected, no exception to bluezero
    assert ready.my_drive is None
    assert ready.last_msg == "0001"
    send(ready, "0100")  # roles detached: nothing is commanded
    assert ready.motor_status[core.ROLE_HAND] == "DISCONNECTED"


def test_watchdog_survives_the_loss(ready, drive, monkeypatch):
    monkeypatch.setattr(core, "WATCHDOG_THRES", 0.0)
    send(ready, "0001")
    drive.disconnect()
    thread = threading.Thread(target=ready.watchdog_task, daemon=True)
    thread.start()
    assert wait_until(lambda: ready.my_drive is None)
    assert thread.is_alive()


def test_loss_during_the_swap_calibration_aborts_it(ready, drive, events, monkeypatch):
    original = ready.configure_role

    def configure_and_unplug(my_drive, config, role):
        if role == core.ROLE_HAND:
            drive.disconnect()
            ready.handle_odrive_lost(drive, DeviceLostException())  # as the monitor would
        original(my_drive, config, role)

    monkeypatch.setattr(ready, "configure_role", configure_and_unplug)
    ready.motor_swap_task()
    statuses = events.statuses()
    assert any(s.startswith("Error swapping motors: ODrive disconnected while calibrating Hand") for s in statuses)
    assert statuses[-1] == f"ODrive disconnected: {core.REARM_HINT}"
    assert ready.motor_status[core.ROLE_HAND] == "DISCONNECTED"  # not overwritten with ERROR
    assert not ready.calibrating.is_set()
    assert ready.rearm_available is True and ready.swap_available is False


def test_loss_while_waiting_for_the_calibration_is_noticed_at_once(ready, drive, monkeypatch):
    """The calibration wait (CALIB_TIME) ends as soon as the board is lost."""
    monkeypatch.setattr(core, "CALIB_TIME", 30)
    swap = threading.Thread(target=ready.motor_swap_task, daemon=True)
    swap.start()
    assert wait_until(lambda: ready.motor_status[core.ROLE_WRIST] == "CALIBRATING")
    drive.disconnect()
    ready.handle_odrive_lost(drive, DeviceLostException())
    swap.join(2)
    assert not swap.is_alive()


# --- re-arm -----------------------------------------------------------------------
def test_rearm_power_cycles_reconnects_and_recalibrates(ready, drive, events, monkeypatch):
    drive.disconnect()
    ready.handle_odrive_lost(drive, DeviceLostException())
    ready.relay.reset_mock()
    new_drive = FakeDrive()
    find_any = FindAny(new_drive)
    monkeypatch.setattr(core.odrive, "find_any", find_any)

    ready.rearm_task()
    assert [c.args for c in ready.relay.set.call_args_list] == [(False,), (True,)]
    assert find_any.calls == [{"timeout": core.ODRIVE_FIND_TIMEOUT}]
    assert ready.my_drive is new_drive
    assert not ready.odrive_lost.is_set()
    assert ready.m1 is new_drive.axis0 and ready.m2 is new_drive.axis1
    assert new_drive.axis0.states == new_drive.axis1.states == [FULL_CALIB, CLOSED_LOOP]
    assert ready.motor_status == {core.ROLE_WRIST: "OK", core.ROLE_HAND: "OK"}
    assert "ODrive re-armed & calibrated -> Wrist (M0), Hand (M1)" in events.statuses()
    assert events.events[-1] == {"calibration_done": True}
    assert ready.swap_available is True and ready.rearm_available is True


def test_after_the_rearm_ble_commands_drive_the_new_board(ready, drive, monkeypatch):
    drive.disconnect()
    ready.handle_odrive_lost(drive, DeviceLostException())
    new_drive = FakeDrive()
    monkeypatch.setattr(core.odrive, "find_any", FindAny(new_drive))
    ready.rearm_task()
    send(ready, "0001")
    assert new_drive.axis0.controller.input_vel == 15.0
    send(ready, "1000")
    assert new_drive.axis1.controller.input_vel == -1.0


def test_rearm_keeps_the_swapped_mapping_and_the_calibration_of_each_motor(ready, monkeypatch):
    ready.motor_swap_task()
    ready.handle_odrive_lost(ready.my_drive, DeviceLostException())
    new_drive = FakeDrive()
    monkeypatch.setattr(core.odrive, "find_any", FindAny(new_drive))
    ready.rearm_task()
    assert ready.motors_swapped is True
    assert ready.m1 is new_drive.axis1 and ready.m2 is new_drive.axis0
    cfg = core.json.loads(core.ODRIVE_CONFIG_PATH.read_text())
    # control follows the role, calibration stays with the physical motor
    assert new_drive.axis1.controller.config.control_mode == cfg["axis0"]["controller"]["config"]["control_mode"]
    assert new_drive.axis0.controller.config.control_mode == cfg["axis1"]["controller"]["config"]["control_mode"]
    for key, value in cfg["axis1"]["motor"]["config"].items():
        assert getattr(new_drive.axis1.motor.config, key) == value


def test_rearm_with_the_board_still_connected_idles_it_first(ready, drive, events, monkeypatch):
    drive.axis0.controller.input_vel = 5.0
    new_drive = FakeDrive()
    monkeypatch.setattr(core.odrive, "find_any", FindAny(new_drive))
    ready.rearm_task()
    assert drive.axis0.states[-1] == IDLE and drive.axis1.states[-1] == IDLE
    assert drive.axis0.controller.input_vel == 0.0
    assert ready.my_drive is new_drive
    assert {"odrive_connected": False} in events.events
    assert {"odrive_connected": True} in events.events


def test_rearm_when_the_board_does_not_come_back(ready, drive, events, monkeypatch):
    ready.handle_odrive_lost(drive, DeviceLostException())
    monkeypatch.setattr(core.odrive, "find_any", FindAny(None))
    ready.rearm_task()
    statuses = events.statuses()
    assert any(s.startswith("Error re-arming ODrive: ODrive not found after") for s in statuses)
    assert statuses[-1] == f"ODrive not ready: {core.REARM_HINT}"
    assert ready.my_drive is None
    assert ready.rearm_available is True  # it can be retried
    assert ready.rearming is False


def test_rearm_without_relay_still_searches_the_board(monkeypatch, events):
    monkeypatch.setattr(core, "RELAY_OFF_TIME", 0)

    def broken_relay():
        raise RuntimeError("no gpiochip")

    monkeypatch.setattr(core, "CALIB_TIME", 0)
    ctrl = core.ExogloveController(relay_factory=broken_relay)
    ctrl.add_listener(events)
    new_drive = FakeDrive()
    monkeypatch.setattr(core.odrive, "find_any", FindAny(new_drive))
    ctrl.rearm_task()
    assert "WARNING: RELAY not avalaible -> power the ODrive manually" in events.statuses()
    assert ctrl.my_drive is new_drive
    ctrl.shutdown_event.set()


def test_rearm_request_runs_in_background_and_only_once(ready, drive, monkeypatch):
    release = threading.Event()
    new_drive = FakeDrive()

    def slow_find(**kwargs):
        assert release.wait(5), "test did not release the search"
        return new_drive

    monkeypatch.setattr(core.odrive, "find_any", slow_find)
    assert ready.request_rearm() is True
    assert ready.calibrating.is_set() and ready.rearming is True
    assert ready.snapshot()["rearming"] is True
    assert ready.rearm_available is False and ready.swap_available is False
    assert ready.request_rearm() is False      # second click ignored
    assert ready.request_motor_swap() is False  # no swap while re-arming
    threads = [t for t in threading.enumerate() if t.name == "ODriveRearm"]
    assert len(threads) == 1
    release.set()
    threads[0].join(5)
    assert ready.my_drive is new_drive
    assert ready.rearm_available is True


def test_rearm_request_during_a_calibration_is_refused(ready, events):
    ready.calibrating.set()
    assert ready.request_rearm() is False
    assert "Re-arm not available: calibration in progress" in events.statuses()


def test_the_relay_is_never_powered_after_the_shutdown(ready):
    ready.shutdown()
    ready.relay.reset_mock()
    assert ready.set_relay(True) is False
    ready.relay.set.assert_not_called()
    assert ready.request_rearm() is False


def test_shutdown_during_the_power_cycle_keeps_the_board_off(ready, monkeypatch):
    monkeypatch.setattr(core, "RELAY_OFF_TIME", 5)
    monkeypatch.setattr(core.odrive, "find_any", FindAny(FakeDrive()))
    thread = threading.Thread(target=ready.rearm_task, daemon=True)
    thread.start()
    assert wait_until(lambda: ready.relay.set.call_count >= 1)
    ready.shutdown()
    thread.join(2)
    assert not thread.is_alive()
    assert ready.relay.set.call_args_list[-1].args == (False,)
    assert all(c.args == (False,) for c in ready.relay.set.call_args_list)


def test_shutdown_with_the_board_lost_does_not_fail(ready, drive):
    drive.disconnect()
    ready.shutdown()
    ready.relay.set.assert_called_with(False)


# --- start-up ---------------------------------------------------------------------
def test_startup_without_odrive_offers_the_rearm(controller, events, monkeypatch):
    monkeypatch.setattr(core.odrive, "find_any", FindAny(None))
    controller.background_worker()
    statuses = events.statuses()
    assert any(s.startswith("Error ODrive: ODrive not found after") for s in statuses)
    assert f"ODrive not ready: {core.REARM_HINT}" in statuses
    assert {"odrive_connected": False} in events.events
    assert controller.rearm_available is True and controller.swap_available is False
    assert any(t.name == "ODriveMonitor" for t in threading.enumerate())  # monitor + BLE still started
