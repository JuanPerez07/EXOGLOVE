"""
Tests of the Tkinter front-end (slave_ctrl_interface.ExogloveApp) over the
controller: labels follow the motor swap, buttons follow the controller state and
sliders reach the controller. Needs a display (CI uses xvfb-run).
"""
import gc
import os

import pytest

from hardware_fakes import DeviceLostException, calibrate, install_hardware_stubs, make_controller

tk = pytest.importorskip("tkinter")
install_hardware_stubs()
import exoglove_core as core  # noqa: E402
import slave_ctrl_interface as sci  # noqa: E402


@pytest.fixture
def root():
    try:
        window = tk.Tk()
    except tk.TclError as e:
        if os.environ.get("CI"):
            raise  # never skip silently in CI: the workflow must provide a display
        pytest.skip(f"no display available for Tk: {e}")
    window.withdraw()
    yield window
    try:
        window.destroy()
    except tk.TclError:
        pass  # already destroyed by on_closing()
    # Free the Tk variables now, in the main thread: if the garbage collector ran
    # later from another thread (e.g. a Noraxon recording thread) Tk would raise.
    gc.collect()


@pytest.fixture
def controller(monkeypatch):
    ctrl = make_controller(core, monkeypatch)
    yield ctrl
    ctrl.shutdown_event.set()


@pytest.fixture
def app(root, controller):
    return sci.ExogloveApp(root, controller=controller, start=False)


def pump(app):
    """Processes the pending controller events, as the Tk loop would."""
    app.process_gui_queue()


def texts(app):
    return (app.indicator_label_axis0.cget("text"), app.indicator_label_axis1.cget("text"),
            app.title_label_axis0.cget("text"), app.title_label_axis1.cget("text"))


def test_initial_labels_show_the_default_mapping(app):
    wrist_ind, hand_ind, wrist_title, hand_title = texts(app)
    assert (wrist_ind, hand_ind) == ("Wrist (M0):", "Hand (M1):")
    assert wrist_title == "Wrist (M0) - Dynamic velocity setpoint {0 - 20} rev/s:"
    assert hand_title == "Hand (M1) - Dynamic position setpoint {0 - 5} rev:"
    assert str(app.swap_button.cget("state")) == tk.DISABLED


def test_swap_updates_labels_indicators_and_button(app, controller):
    calibrate(controller)
    controller.motor_swap_task()
    pump(app)
    wrist_ind, hand_ind, wrist_title, hand_title = texts(app)
    assert (wrist_ind, hand_ind) == ("Wrist (M1):", "Hand (M0):")
    assert wrist_title.startswith("Wrist (M1) - Dynamic velocity setpoint")
    assert hand_title.startswith("Hand (M0) - Dynamic position setpoint")
    assert app.axis0_status == app.axis1_status == "OK"
    assert app.status_label.cget("text") == "Status: Motors swapped -> Wrist (M1), Hand (M0)"
    assert str(app.swap_button.cget("state")) == tk.NORMAL


def test_swap_button_requests_the_swap_and_blocks_itself(app, controller, monkeypatch):
    calibrate(controller)
    requested = []
    monkeypatch.setattr(controller, "request_motor_swap", lambda: requested.append(True) or True)
    app.swap_button.config(state=tk.NORMAL)
    app.request_motor_swap()
    assert requested == [True]
    assert str(app.swap_button.cget("state")) == tk.DISABLED


def test_rearm_button_is_disabled_while_calibrating_and_after_a_loss_enabled(app, controller):
    controller.calibrating.set()
    app.refresh_buttons()
    assert str(app.rearm_button.cget("state")) == tk.DISABLED
    controller.calibrating.clear()
    drive = calibrate(controller)
    controller.handle_odrive_lost(drive, DeviceLostException())
    pump(app)
    assert str(app.rearm_button.cget("state")) == tk.NORMAL
    assert str(app.swap_button.cget("state")) == tk.DISABLED  # no board, no swap
    assert app.axis0_status == app.axis1_status == "DISCONNECTED"
    assert app.status_label.cget("text").startswith("Status: ODrive disconnected")


def test_rearm_button_requests_the_rearm_and_blocks_both_buttons(app, controller, monkeypatch):
    requested = []
    monkeypatch.setattr(controller, "request_rearm", lambda: requested.append(True) or True)
    app.rearm_button.config(state=tk.NORMAL)
    app.swap_button.config(state=tk.NORMAL)
    app.request_rearm(confirm=False)
    assert requested == [True]
    assert str(app.rearm_button.cget("state")) == tk.DISABLED
    assert str(app.swap_button.cget("state")) == tk.DISABLED


def test_rearm_button_asks_for_confirmation(app, controller, monkeypatch):
    requested = []
    monkeypatch.setattr(controller, "request_rearm", lambda: requested.append(True) or True)
    monkeypatch.setattr(sci.messagebox, "askokcancel", lambda *a, **k: False)
    app.request_rearm()
    assert requested == []


def test_command_buttons_follow_the_calibration(app, controller):
    assert all(str(button.cget("state")) == tk.DISABLED for button, _ in app.manual_buttons.values())
    calibrate(controller)
    pump(app)
    assert all(str(button.cget("state")) == tk.NORMAL for button, _ in app.manual_buttons.values())
    assert [app.manual_buttons[c][0].cget("text").split()[0] for c in ("0010", "0001", "0100", "1000")] == \
        ["PRN", "SUP", "OPN", "CLS"]


def test_holding_a_command_button_repeats_it_and_the_release_stops(app, controller):
    drive = calibrate(controller)
    pump(app)
    sent = []
    original = controller.send_manual_command
    controller.send_manual_command = lambda code: sent.append(code) or original(code)
    app.manual_press("0001")
    assert drive.axis0.controller.input_vel == 15.0
    app._repeat_manual_command()  # as the Tk timer would, every MANUAL_REPEAT_MS
    app.manual_press("0100")      # a second button while one is held is ignored
    app.manual_release()
    assert sent == ["0001", "0001", "0000"]
    assert drive.axis0.controller.input_vel == 0.0
    app.manual_release()          # nothing held: nothing sent
    assert sent == ["0001", "0001", "0000"]


def test_disabled_command_button_sends_nothing(app, controller):
    app.manual_press("0001")  # no calibrated motor: button disabled
    assert app._held_command is None
    assert controller.last_msg is None


def test_losing_the_motor_releases_the_held_command(app, controller):
    drive = calibrate(controller)
    pump(app)
    app.manual_press("0001")
    controller.handle_odrive_lost(drive, DeviceLostException())
    pump(app)
    assert app._held_command is None
    assert str(app.manual_buttons["0001"][0].cget("state")) == tk.DISABLED


def test_stop_button_sends_the_stop_command(app, controller):
    drive = calibrate(controller)
    pump(app)
    app.manual_press("1000")
    assert drive.axis1.controller.input_vel == -1.0
    app.manual_stop()
    assert drive.axis1.controller.input_vel == 0.0
    assert controller.last_msg == "0000"


def test_sliders_reach_the_controller(app, controller):
    app.dynamic_setpoint_axis0.set(12.5)
    app.dynamic_setpoint_axis1.set(2.0)
    assert controller.get_setpoint(core.ROLE_WRIST) == 12.5
    assert controller.get_setpoint(core.ROLE_HAND) == 2.0


def test_emg_buttons_follow_the_recording(app, controller, monkeypatch):
    monkeypatch.setattr(controller, "start_emg_recording", lambda: True)
    app.start_emg_recording()
    assert str(app.start_emg_button.cget("state")) == tk.DISABLED
    assert str(app.stop_emg_button.cget("state")) == tk.NORMAL
    monkeypatch.setattr(controller, "stop_emg_recording", lambda: True)
    app.stop_emg_recording()
    assert str(app.stop_emg_button.cget("state")) == tk.DISABLED
    controller._emit({"emg_stopped": True})
    pump(app)
    assert str(app.start_emg_button.cget("state")) == tk.NORMAL


def test_closing_the_window_shuts_the_controller_down(app, controller):
    drive = calibrate(controller)
    app.on_closing()
    assert controller.shutdown_event.is_set()
    assert drive.axis0.requested_state == drive.axis1.requested_state == 1  # IDLE
    controller.relay.set.assert_called_once_with(False)
