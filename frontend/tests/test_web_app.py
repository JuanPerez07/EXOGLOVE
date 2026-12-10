"""
Tests of the web supervision interface (frontend/app.py) with the Flask test client
over a real ExogloveController and a fake ODrive (control/tests/hardware_fakes.py).
"""
import sys
import threading
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "control" / "tests"))  # hardware_fakes
sys.path.insert(0, str(REPO / "frontend"))

from hardware_fakes import (DeviceLostException, EventRecorder, FakeDrive, calibrate,  # noqa: E402
                            install_hardware_stubs, make_controller)

install_hardware_stubs()
import app as web  # noqa: E402  (frontend/app.py)
import exoglove_core as core  # noqa: E402


@pytest.fixture
def controller(monkeypatch):
    ctrl = make_controller(core, monkeypatch)
    yield ctrl
    ctrl.shutdown_event.set()


@pytest.fixture
def client(controller):
    application = web.create_app(controller)
    application.testing = True
    return application.test_client()


def wait_swap(controller):
    for t in [t for t in threading.enumerate() if t.name == "MotorSwap"]:
        t.join(5)


# --- page and state ---------------------------------------------------------------
def test_index_page_is_served_with_its_assets(client):
    page = client.get("/")
    assert page.status_code == 200
    html = page.get_data(as_text=True)
    assert "Exoglove ODrive Controller" in html
    assert 'id="swap-btn"' in html
    assert client.get("/static/app.js").status_code == 200
    assert client.get("/static/style.css").status_code == 200


def test_health_endpoint(client, controller):
    assert client.get("/health").get_json() == {"ok": True, "odrive_connected": False, "odrive_lost": False,
                                               "calibrating": False}
    calibrate(controller)
    assert client.get("/health").get_json()["odrive_connected"] is True


def test_state_endpoint_returns_the_controller_snapshot(client):
    state = client.get("/api/state").get_json()
    assert [r["label"] for r in state["roles"]] == ["Wrist (M0)", "Hand (M1)"]
    assert state["swap_available"] is False


# --- setpoints --------------------------------------------------------------------
def test_setpoint_is_applied_and_clamped(client, controller):
    response = client.post("/api/setpoint", json={"role": "wrist", "value": 12.5})
    assert response.status_code == 200
    assert controller.get_setpoint(core.ROLE_WRIST) == 12.5
    assert response.get_json()["state"]["roles"][0]["setpoint"] == 12.5
    client.post("/api/setpoint", json={"role": "hand", "value": 99})
    assert controller.get_setpoint(core.ROLE_HAND) == 5.0


@pytest.mark.parametrize("body", [
    {"role": "elbow", "value": 1},
    {"role": "wrist"},
    {"role": "wrist", "value": "fast"},
    {"role": "wrist", "value": float("nan")},
    {},
])
def test_invalid_setpoint_is_rejected(client, controller, body):
    assert client.post("/api/setpoint", json=body).status_code == 400
    assert controller.get_setpoint(core.ROLE_WRIST) == 15.0


def test_posts_without_json_are_rejected(client, controller):
    """A plain HTML form from another web site cannot trigger actions."""
    calibrate(controller)
    response = client.post("/api/swap", data={"x": "1"})
    assert response.status_code == 415
    assert controller.motors_swapped is False


# --- motor swap -------------------------------------------------------------------
def test_swap_without_odrive_answers_conflict(client):
    response = client.post("/api/swap", json={})
    assert response.status_code == 409
    assert response.get_json()["state"]["status"] == "Motor swap not available: ODrive not connected"


def test_swap_through_the_api_exchanges_the_motors(client, controller):
    drive = calibrate(controller)
    response = client.post("/api/swap", json={})
    assert response.status_code == 200 and response.get_json()["ok"] is True
    wait_swap(controller)
    state = client.get("/api/state").get_json()
    assert state["motors_swapped"] is True
    assert [(r["role"], r["motor"]) for r in state["roles"]] == [("wrist", "M1"), ("hand", "M0")]
    assert state["swap_available"] is True
    assert controller.m1 is drive.axis1 and controller.m2 is drive.axis0


def test_swap_during_calibration_answers_conflict(client, controller):
    calibrate(controller)
    controller.calibrating.set()
    assert client.post("/api/swap", json={}).status_code == 409
    assert controller.motors_swapped is False


# --- ODrive re-arm ----------------------------------------------------------------
def test_rearm_after_a_loss_reconnects_through_the_api(client, controller, monkeypatch):
    monkeypatch.setattr(core, "RELAY_OFF_TIME", 0)
    drive = calibrate(controller)
    controller.handle_odrive_lost(drive, DeviceLostException())
    state = client.get("/api/state").get_json()
    assert state["odrive_connected"] is False and state["odrive_lost"] is True
    assert state["rearm_available"] is True and state["swap_available"] is False
    assert client.get("/health").get_json()["odrive_lost"] is True

    new_drive = FakeDrive()
    monkeypatch.setattr(core.odrive, "find_any", lambda **kwargs: new_drive)
    response = client.post("/api/rearm", json={})
    assert response.status_code == 200 and response.get_json()["ok"] is True
    for t in [t for t in threading.enumerate() if t.name == "ODriveRearm"]:
        t.join(5)
    state = client.get("/api/state").get_json()
    assert state["odrive_connected"] is True and state["odrive_lost"] is False
    assert state["rearming"] is False and state["swap_available"] is True
    assert [r["status"] for r in state["roles"]] == ["OK", "OK"]
    assert controller.m1 is new_drive.axis0


def test_rearm_during_calibration_answers_conflict(client, controller):
    controller.calibrating.set()
    response = client.post("/api/rearm", json={})
    assert response.status_code == 409
    assert response.get_json()["state"]["status"] == "Re-arm not available: calibration in progress"


def test_page_has_the_rearm_button(client):
    page = client.get("/").get_data(as_text=True)
    assert 'id="rearm-btn"' in page


# --- manual commands (simulated BLE master) -----------------------------------------
def test_command_through_the_api_moves_the_motor(client, controller):
    drive = calibrate(controller)
    response = client.post("/api/command", json={"command": "0010"})
    assert response.status_code == 200 and response.get_json()["ok"] is True
    assert drive.axis0.controller.input_vel == -15.0
    assert response.get_json()["state"]["last_msg_source"] == "UI"
    assert client.post("/api/command", json={"command": "0000"}).status_code == 200
    assert drive.axis0.controller.input_vel == 0.0


@pytest.mark.parametrize("body", [{}, {"command": "0011"}, {"command": 1}, {"command": None}])
def test_invalid_command_is_rejected(client, controller, body):
    drive = calibrate(controller)
    assert client.post("/api/command", json=body).status_code == 400
    assert drive.axis0.controller.input_vel == drive.axis1.controller.input_vel == 0.0


def test_command_without_calibrated_motor_answers_conflict(client):
    assert client.post("/api/command", json={"command": "0100"}).status_code == 409
    assert client.post("/api/command", json={"command": "0000"}).status_code == 200


def test_page_has_the_command_buttons_and_the_repeat_period(client):
    page = client.get("/").get_data(as_text=True)
    assert 'id="stop-btn"' in page and 'class="manual-buttons"' in page
    assert f"window.EXOGLOVE_REPEAT_MS = {web.MANUAL_REPEAT_MS}" in page
    # a held button must be resent well before the watchdog of the controller fires
    assert web.MANUAL_REPEAT_MS / 1000 < core.WATCHDOG_THRES / 2


# --- EMG and cloud ----------------------------------------------------------------
def test_emg_and_ingest_actions_call_the_controller(client, controller, monkeypatch):
    calls = []
    monkeypatch.setattr(controller, "start_emg_recording", lambda: calls.append("start") or True)
    monkeypatch.setattr(controller, "stop_emg_recording", lambda: calls.append("stop") or False)
    monkeypatch.setattr(controller, "start_cloud_ingest", lambda: calls.append("ingest") or True)
    assert client.post("/api/emg/start", json={}).status_code == 200
    assert client.post("/api/emg/stop", json={}).status_code == 409  # nothing to stop
    assert client.post("/api/ingest", json={}).status_code == 200
    assert calls == ["start", "stop", "ingest"]


# --- command line -----------------------------------------------------------------
def test_listens_on_localhost_by_default():
    args = web.parse_args([])
    assert (args.host, args.port) == ("127.0.0.1", 8000)


def test_tunnel_command_uses_the_session_user_and_host():
    assert web.tunnel_command(8000, user="pi", host="rpi5-exoglove") == \
        "ssh -L 8000:localhost:8000 pi@rpi5-exoglove.local"
    assert web.tunnel_command(9000, user="pi", host="exo.lab.net") == \
        "ssh -L 9000:localhost:9000 pi@exo.lab.net"
