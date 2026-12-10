"""
Tests of exoglove_core.ExogloveController apart from the motor swap: setpoints,
state snapshot used by the front-ends, EMG recording, cloud ingestion, watchdog,
listeners and relay handling. No GUI and no hardware (hardware_fakes.py).
"""
import json
import threading
import time
from unittest import mock

import pytest

from hardware_fakes import EventRecorder, calibrate, install_hardware_stubs, make_controller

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


# --- setpoints --------------------------------------------------------------------
def test_default_setpoints():
    assert core.ROLE_SETPOINT[core.ROLE_WRIST]["default"] == 15.0
    assert core.ROLE_SETPOINT[core.ROLE_HAND]["default"] == 1.0


def test_setpoints_start_at_their_defaults(controller):
    assert controller.get_setpoint(core.ROLE_WRIST) == 15.0
    assert controller.get_setpoint(core.ROLE_HAND) == 1.0


@pytest.mark.parametrize("role, value, expected", [
    (core.ROLE_WRIST, 7.25, 7.25),
    (core.ROLE_WRIST, 25.0, 20.0),  # clamped to the slider range
    (core.ROLE_WRIST, -3.0, 0.0),
    (core.ROLE_HAND, 2.5, 2.5),
    (core.ROLE_HAND, 6.0, 5.0),
    (core.ROLE_HAND, "3", 3.0),      # numeric strings accepted
])
def test_set_setpoint_clamps_to_the_role_range(controller, role, value, expected):
    assert controller.set_setpoint(role, value) == expected
    assert controller.get_setpoint(role) == expected


def test_concurrent_setpoint_updates_are_consistent(controller):
    def writer(value):
        for _ in range(200):
            controller.set_setpoint(core.ROLE_WRIST, value)

    threads = [threading.Thread(target=writer, args=(v,)) for v in (2.0, 4.0, 6.0)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    assert controller.get_setpoint(core.ROLE_WRIST) in (2.0, 4.0, 6.0)


# --- state snapshot ---------------------------------------------------------------
def test_snapshot_is_json_serializable_and_complete(controller):
    state = json.loads(json.dumps(controller.snapshot()))
    assert set(state) >= {"status", "log", "roles", "motors_swapped", "odrive_connected", "odrive_lost",
                          "calibrating", "rearming", "swap_available", "rearm_available", "emg", "ingest",
                          "last_ble_msg"}
    wrist, hand = state["roles"]
    assert (wrist["role"], wrist["motor"], wrist["mode"], wrist["unit"]) == ("wrist", "M0", "velocity", "rev/s")
    assert (hand["role"], hand["motor"], hand["mode"], hand["unit"]) == ("hand", "M1", "position", "rev")
    assert wrist["status"] == hand["status"] == "INITIALIZING"
    assert wrist["color"] == "yellow"
    assert state["odrive_connected"] is False and state["swap_available"] is False


def test_snapshot_follows_the_motor_swap(controller):
    calibrate(controller)
    controller.motor_swap_task()
    state = controller.snapshot()
    assert state["motors_swapped"] is True
    assert [(r["role"], r["motor"], r["label"]) for r in state["roles"]] == [
        ("wrist", "M1", "Wrist (M1)"), ("hand", "M0", "Hand (M0)")]
    assert all(r["status"] == "OK" and r["color"] == "green" for r in state["roles"])


def test_status_log_keeps_the_latest_messages(controller):
    for i in range(core.STATUS_LOG_SIZE + 10):
        controller.update_status(f"message {i}")
    state = controller.snapshot()
    assert state["status"] == f"message {core.STATUS_LOG_SIZE + 9}"
    assert len(state["log"]) == core.STATUS_LOG_SIZE
    assert state["log"][-1]["text"] == state["status"]
    assert state["log"][0]["text"] == "message 10"


# --- listeners and relay ----------------------------------------------------------
def test_listener_errors_do_not_break_the_controller(controller, events):
    controller.add_listener(mock.Mock(side_effect=RuntimeError("broken GUI")))
    controller.update_status("still working")
    assert "still working" in events.statuses()


def test_missing_relay_is_reported_and_shutdown_still_works(monkeypatch):
    def no_relay():
        raise RuntimeError("not a Raspberry Pi")

    monkeypatch.setattr(core, "CALIB_TIME", 0)
    ctrl = core.ExogloveController(relay_factory=no_relay)
    assert ctrl.relay is None
    assert ctrl.status == "WARNING: RELAY not avalaible -> power supply may be off"
    ctrl.shutdown()


# --- BLE and watchdog -------------------------------------------------------------
def test_repeated_ble_command_is_sent_once(controller):
    drive = calibrate(controller)
    controller.rx_handler(b"0001", {})
    drive.axis0.controller.input_vel = 0.0  # e.g. the watchdog stopped it
    controller.rx_handler(b"0001", {})       # same command again: not re-sent
    assert drive.axis0.controller.input_vel == 0.0
    assert controller.snapshot()["last_ble_msg"] == "0001"


def test_watchdog_stops_the_motors_without_ble_messages(controller, monkeypatch):
    drive = calibrate(controller)
    controller.rx_handler(b"0001", {})
    assert drive.axis0.controller.input_vel == 15.0
    controller.last_msg_time = time.time() - core.WATCHDOG_THRES - 1
    watchdog = threading.Thread(target=controller.watchdog_task, daemon=True)
    watchdog.start()
    assert wait_until(lambda: drive.axis0.controller.input_vel == 0.0)
    controller.shutdown_event.set()
    watchdog.join(2)


# --- EMG recording and cloud ingestion --------------------------------------------
class FakeRegister:
    def __init__(self, fail_start=False):
        self.is_recording = False
        self.fail_start = fail_start
        self.release_stop = threading.Event()
        self.release_stop.set()

    def start(self, session_name="exoglove"):
        if self.fail_start:
            raise OSError("Noraxon not reachable")
        self.is_recording = True

    def stop(self):
        self.release_stop.wait(5)
        self.is_recording = False


def test_emg_recording_start_and_stop(controller, events):
    controller.emg_register = FakeRegister()
    assert controller.start_emg_recording() is True
    assert controller.snapshot()["emg"] == {"recording": True, "stopping": False}
    assert controller.stop_emg_recording() is True
    assert wait_until(lambda: events.has("emg_stopped"))
    assert controller.snapshot()["emg"] == {"recording": False, "stopping": False}


def test_emg_start_error_is_reported(controller, events):
    controller.emg_register = FakeRegister(fail_start=True)
    assert controller.start_emg_recording() is False
    assert "Error EMG recording: Noraxon not reachable" in events.statuses()


def test_emg_stop_twice_or_without_recording_is_ignored(controller):
    register = controller.emg_register = FakeRegister()
    assert controller.stop_emg_recording() is False  # nothing recording
    controller.start_emg_recording()
    register.release_stop.clear()
    assert controller.stop_emg_recording() is True
    assert controller.snapshot()["emg"]["stopping"] is True
    assert controller.stop_emg_recording() is False  # already stopping
    register.release_stop.set()
    assert wait_until(lambda: not controller.emg_stopping)


def test_cloud_ingest_runs_once_at_a_time(controller, events):
    release = threading.Event()
    controller.cloud_ingest = mock.Mock(ingest_all=mock.Mock(side_effect=lambda: release.wait(5)))
    assert controller.start_cloud_ingest() is True
    assert controller.snapshot()["ingest"]["running"] is True
    assert controller.start_cloud_ingest() is False
    release.set()
    assert wait_until(lambda: events.has("ingest_done"))
    assert controller.snapshot()["ingest"]["running"] is False
    controller.cloud_ingest.ingest_all.assert_called_once()


def test_cloud_ingest_error_is_reported(controller, events):
    controller.cloud_ingest = mock.Mock(ingest_all=mock.Mock(side_effect=RuntimeError("Supabase down")))
    controller.start_cloud_ingest()
    assert wait_until(lambda: events.has("ingest_done"))
    assert "Error cloud ingest: Supabase down" in events.statuses()


def test_shutdown_saves_the_emg_session(controller):
    register = controller.emg_register = FakeRegister()
    controller.start_emg_recording()
    controller.shutdown()
    assert register.is_recording is False
    controller.relay.set.assert_called_once_with(False)
