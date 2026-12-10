"""
Tests of the motor swap in exoglove_core.ExogloveController (no GUI): the wrist and
hand control roles keep their own control config (controller block of
odrive_config.json), setpoint and BLE commands, and the physical motor (M0 = axis0,
M1 = axis1) each role runs on can be exchanged, re-running the full calibration
sequence. The calibration config (motor and encoder blocks) stays with the physical
motor: axisN always gets the one of the axisN block.

The ODrive board is replaced by FakeDrive and the hardware-only packages by stub
modules (hardware_fakes.py), so the suite runs without the real hardware.
"""
import json
import threading

import pytest

from hardware_fakes import (CLOSED_LOOP, FULL_CALIB, IDLE, EventRecorder, FakeDrive, calibrate,
                            install_hardware_stubs, make_controller)

install_hardware_stubs()
import exoglove_core as core  # noqa: E402

ODRIVE_CONFIG = json.loads(core.ODRIVE_CONFIG_PATH.read_text())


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
def ready(controller, drive, events):
    """Controller after the start-up calibration with the default mapping (Wrist->M0, Hand->M1)."""
    calibrate(controller, drive)
    events.clear()
    return controller


def send(controller, msg):
    controller.last_msg = None  # every command is new for the BLE handler
    controller.rx_handler(msg.encode(), {})


def assert_axis_config(axis, axis_key, role_key, config=ODRIVE_CONFIG):
    """The axis carries the calibration (motor/encoder) config of its own block (axis_key)
    and the controller config of the role it runs (role_key)."""
    calib = config[axis_key]
    for key, value in calib["motor"]["config"].items():
        assert getattr(axis.motor.config, key) == value, key
    for key, value in calib["encoder"]["config"].items():
        if key != "pre_calibrated":
            assert getattr(axis.encoder.config, key) == value, key
    ctrl = config[role_key]["controller"]["config"]
    assert axis.controller.config.pos_gain == ctrl["kp"]
    assert axis.controller.config.vel_gain == ctrl["kv"]
    assert axis.controller.config.vel_integrator_gain == ctrl["ki"]
    assert axis.controller.config.control_mode == ctrl["control_mode"]
    assert axis.controller.config.input_mode == ctrl["input_mode"]
    assert axis.encoder.config.pre_calibrated is True


def assert_role_config(axis, role_key):
    """Default mapping: the axis carries the whole block of the role (same key)."""
    assert_axis_config(axis, role_key, role_key)


# --- default mapping --------------------------------------------------------------
def test_default_mapping_is_wrist_on_m0_and_hand_on_m1(controller):
    assert controller.motors_swapped is False
    assert controller.physical_axis(core.ROLE_WRIST) == 0
    assert controller.physical_axis(core.ROLE_HAND) == 1
    assert controller.role_label(core.ROLE_WRIST) == "Wrist (M0)"
    assert controller.role_label(core.ROLE_HAND) == "Hand (M1)"


def test_swap_not_available_until_the_first_calibration_ends(controller, drive):
    assert controller.swap_available is False  # no ODrive yet
    controller.my_drive = drive
    controller.calibrating.set()
    assert controller.swap_available is False  # start-up calibration running
    controller.calibrating.clear()
    assert controller.swap_available is True


def test_startup_calibration_applies_each_role_config_to_its_default_motor(ready, drive):
    assert_role_config(drive.axis0, "axis0")
    assert_role_config(drive.axis1, "axis1")
    assert drive.axis0.states == [FULL_CALIB, CLOSED_LOOP]
    assert drive.axis1.states == [FULL_CALIB, CLOSED_LOOP]
    assert ready.m1 is drive.axis0
    assert ready.m2 is drive.axis1
    assert ready.motor_status == {core.ROLE_WRIST: "OK", core.ROLE_HAND: "OK"}


def test_startup_worker_enables_the_swap_after_calibrating(controller, drive, events, monkeypatch):
    monkeypatch.setattr(core.odrive, "find_any", lambda **kwargs: drive)
    monkeypatch.setattr(core, "adapter", None)  # stop the worker before the BLE server
    controller.background_worker()
    assert controller.my_drive is drive
    assert controller.swap_available is True
    assert events.has("calibration_done")
    assert "ODrive connected & calibrated" in events.statuses()


def test_startup_without_odrive_keeps_the_swap_unavailable(controller, events, monkeypatch):
    monkeypatch.setattr(core.odrive, "find_any", lambda **kwargs: (_ for _ in ()).throw(RuntimeError("USB")))
    controller.background_worker()
    assert controller.swap_available is False
    assert not events.has("calibration_done")
    assert "Error ODrive: USB" in events.statuses()


@pytest.mark.parametrize("msg, axis_name, expected", [
    ("0001", "axis0", 15.0),   # supination -> wrist velocity setpoint
    ("0010", "axis0", -15.0),  # pronation
    ("0100", "axis1", 1.0),    # flexion -> hand setpoint
    ("1000", "axis1", -1.0),   # extension
])
def test_ble_commands_reach_the_default_motor(ready, drive, msg, axis_name, expected):
    send(ready, msg)
    assert getattr(drive, axis_name).controller.input_vel == expected
    other = drive.axis1 if axis_name == "axis0" else drive.axis0
    assert other.controller.input_vel == 0.0


def test_unknown_ble_command_stops_both_motors(ready, drive):
    send(ready, "0001")
    send(ready, "0000")
    assert drive.axis0.controller.input_vel == drive.axis1.controller.input_vel == 0.0


# --- swap -------------------------------------------------------------------------
def test_swap_moves_each_role_control_to_the_other_motor(ready, drive):
    ready.motor_swap_task()
    assert ready.motors_swapped is True
    assert_axis_config(drive.axis1, "axis1", "axis0")  # M1 calibration + wrist control
    assert_axis_config(drive.axis0, "axis0", "axis1")  # M0 calibration + hand control
    assert ready.m1 is drive.axis1
    assert ready.m2 is drive.axis0


def test_swap_idles_both_motors_and_reruns_the_full_calibration(ready, drive):
    drive.axis0.controller.input_vel = 5.0
    drive.axis1.controller.input_vel = -2.0
    ready.motor_swap_task()
    for axis in (drive.axis0, drive.axis1):
        assert axis.states == [FULL_CALIB, CLOSED_LOOP,        # start-up
                               IDLE, FULL_CALIB, CLOSED_LOOP]  # swap
        assert axis.controller.input_vel == 0.0
    assert drive.clear_errors_calls == 1


def test_swap_notifies_mapping_status_and_end_of_calibration(ready, events):
    ready.motor_swap_task()
    assert events.has("mapping_changed")
    assert events.events[-1] == {"calibration_done": True}
    assert "Motors swapped -> Wrist (M1), Hand (M0)" in events.statuses()
    assert ready.role_label(core.ROLE_WRIST) == "Wrist (M1)"
    assert ready.role_label(core.ROLE_HAND) == "Hand (M0)"
    assert ready.motor_status == {core.ROLE_WRIST: "OK", core.ROLE_HAND: "OK"}
    assert ready.swap_available is True


@pytest.mark.parametrize("msg, axis_name, expected", [
    ("0001", "axis1", 15.0),   # wrist commands now drive M1
    ("0010", "axis1", -15.0),
    ("0100", "axis0", 1.0),    # hand commands now drive M0
    ("1000", "axis0", -1.0),
])
def test_ble_commands_follow_the_role_after_swap(ready, drive, msg, axis_name, expected):
    ready.motor_swap_task()
    send(ready, msg)
    assert getattr(drive, axis_name).controller.input_vel == expected
    other = drive.axis1 if axis_name == "axis0" else drive.axis0
    assert other.controller.input_vel == 0.0


def test_setpoints_keep_their_role_after_swap(ready, drive):
    ready.motor_swap_task()
    ready.set_setpoint(core.ROLE_WRIST, 7.5)
    ready.set_setpoint(core.ROLE_HAND, 3.0)
    send(ready, "0001")
    assert drive.axis1.controller.input_vel == 7.5
    send(ready, "0100")
    assert drive.axis0.controller.input_vel == 3.0


def test_swapping_twice_restores_the_default_mapping(ready, drive):
    ready.motor_swap_task()
    ready.motor_swap_task()
    assert ready.motors_swapped is False
    assert_role_config(drive.axis0, "axis0")
    assert_role_config(drive.axis1, "axis1")
    assert ready.m1 is drive.axis0 and ready.m2 is drive.axis1


def test_calibration_params_stay_with_the_physical_motor(controller, drive, tmp_path, monkeypatch):
    """With a different calibration per motor, the swap only moves the controller config."""
    config = json.loads(json.dumps(ODRIVE_CONFIG))
    config["axis0"]["motor"]["config"]["calibration_current"] = 5.0
    config["axis1"]["motor"]["config"]["calibration_current"] = 7.5
    config["axis0"]["motor"]["config"]["resistance_calib_max_voltage"] = 2.0
    config["axis1"]["motor"]["config"]["resistance_calib_max_voltage"] = 3.0
    config["axis0"]["encoder"]["config"]["calib_scan_distance"] = 150
    config["axis1"]["encoder"]["config"]["calib_scan_distance"] = 200
    path = tmp_path / "odrive_config.json"
    path.write_text(json.dumps(config))
    monkeypatch.setattr(core, "ODRIVE_CONFIG_PATH", path)

    calibrate(controller, drive)
    assert_axis_config(drive.axis0, "axis0", "axis0", config)
    assert_axis_config(drive.axis1, "axis1", "axis1", config)

    controller.motor_swap_task()
    assert drive.axis0.motor.config.calibration_current == 5.0   # still the M0 calibration
    assert drive.axis1.motor.config.calibration_current == 7.5   # still the M1 calibration
    assert drive.axis1.encoder.config.calib_scan_distance == 200
    assert drive.axis1.controller.config.control_mode == config["axis0"]["controller"]["config"]["control_mode"]
    assert drive.axis0.controller.config.control_mode == config["axis1"]["controller"]["config"]["control_mode"]
    assert_axis_config(drive.axis0, "axis0", "axis1", config)
    assert_axis_config(drive.axis1, "axis1", "axis0", config)

    controller.motor_swap_task()  # back to the default mapping
    assert_axis_config(drive.axis0, "axis0", "axis0", config)
    assert_axis_config(drive.axis1, "axis1", "axis1", config)


# --- single motor wired -----------------------------------------------------------
def test_single_motor_wired_runs_the_swapped_role(controller, drive, events):
    """Only M0 wired: by default the wrist works; after the swap M0 runs the hand."""
    drive.axis1.wired = False
    calibrate(controller, drive)
    assert controller.m1 is drive.axis0 and controller.m2 is None
    assert controller.motor_status == {core.ROLE_WRIST: "OK", core.ROLE_HAND: "ERROR"}

    events.clear()
    controller.motor_swap_task()
    assert controller.m1 is None             # wrist on the unplugged M1
    assert controller.m2 is drive.axis0      # hand on the wired M0
    assert controller.motor_status == {core.ROLE_WRIST: "ERROR", core.ROLE_HAND: "OK"}
    assert any(s.startswith("Error Wrist (M1): Wrist (M1) calibration error") for s in events.statuses())
    assert_axis_config(drive.axis0, "axis0", "axis1")  # M0 calibration + hand control

    send(controller, "0100")  # flexion drives M0 under the hand config
    assert drive.axis0.controller.input_vel == 1.0
    send(controller, "0001")  # wrist command is ignored: its motor is not calibrated
    assert drive.axis1.controller.input_vel == 0.0


def test_ble_commands_during_swap_do_not_move_any_motor(ready, drive, monkeypatch):
    """While recalibrating, the roles are detached from the motors."""
    seen = {}
    original = ready.configure_odrive

    def configure_and_probe(my_drive):
        send(ready, "0001")
        send(ready, "0100")
        seen["velocities"] = (drive.axis0.controller.input_vel, drive.axis1.controller.input_vel)
        seen["motors"] = (ready.m1, ready.m2)
        original(my_drive)

    monkeypatch.setattr(ready, "configure_odrive", configure_and_probe)
    ready.motor_swap_task()
    assert seen["velocities"] == (0.0, 0.0)
    assert seen["motors"] == (None, None)


# --- swap requests ----------------------------------------------------------------
def test_swap_request_without_odrive_is_refused(controller, events):
    assert controller.request_motor_swap() is False
    assert "Motor swap not available: ODrive not connected" in events.statuses()
    assert controller.motors_swapped is False
    assert not controller.calibrating.is_set()


def test_swap_request_during_calibration_is_refused(ready, events):
    ready.calibrating.set()
    assert ready.request_motor_swap() is False
    assert "Motor swap not available: calibration in progress" in events.statuses()
    assert ready.motors_swapped is False


def test_swap_request_runs_in_background_and_only_once(ready, events, monkeypatch):
    release = threading.Event()
    original = ready.configure_odrive

    def slow_configure(my_drive):
        assert release.wait(5), "test did not release the calibration"
        original(my_drive)

    monkeypatch.setattr(ready, "configure_odrive", slow_configure)
    assert ready.request_motor_swap() is True  # returns immediately: front-ends are not blocked
    assert ready.calibrating.is_set()
    assert ready.swap_available is False

    assert ready.request_motor_swap() is False  # a second click while calibrating is ignored
    swap_threads = [t for t in threading.enumerate() if t.name == "MotorSwap"]
    assert len(swap_threads) == 1
    release.set()
    swap_threads[0].join(5)
    assert not swap_threads[0].is_alive()

    assert not ready.calibrating.is_set()
    assert ready.motors_swapped is True  # swapped exactly once
    assert ready.swap_available is True


def test_swap_error_is_reported_and_unlocks_the_swap(ready, events, monkeypatch):
    def broken_configure(my_drive):
        raise OSError("odrive_config.json not found")

    monkeypatch.setattr(ready, "configure_odrive", broken_configure)
    ready.motor_swap_task()
    assert "Error swapping motors: odrive_config.json not found" in events.statuses()
    assert events.events[-1] == {"calibration_done": True}
    assert not ready.calibrating.is_set()
    assert ready.swap_available is True


# --- shutdown ---------------------------------------------------------------------
def test_shutdown_mid_swap_idles_both_physical_motors_and_cuts_power(ready, drive):
    ready.m1 = ready.m2 = None  # roles detached, as during a swap calibration
    drive.axis0.states.append(FULL_CALIB)
    drive.axis1.states.append(FULL_CALIB)
    ready.shutdown()
    assert drive.axis0.requested_state == IDLE
    assert drive.axis1.requested_state == IDLE
    ready.relay.set.assert_called_once_with(False)
    ready.shutdown()  # idempotent: window close + SIGTERM
    ready.relay.set.assert_called_once_with(False)
