"""
Tkinter supervision interface of the Exoglove.

Only the GUI lives here: the control logic (ODrive, motor swap, BLE, watchdog, EMG
register, cloud ingestion and safe shutdown) is in exoglove_core.ExogloveController.
The window needs a display: the Pi screen or X11 forwarding (`ssh -Y`). For a Pi
without monitor use the web interface instead (frontend/app.py).
"""
import argparse
import queue
import signal
import tkinter as tk
from tkinter import messagebox, ttk

from exoglove_core import (ExogloveController, MOTOR_STATUS, ROLE_WRIST, ROLE_HAND, ROLE_SETPOINT,
                           ROLE_PANEL_BUTTONS, BLE_COMMANDS, STOP_COMMAND,
                           NORAXON_DEFAULT_IP, NORAXON_DEFAULT_PORT)

INTERFACE_SIZE = "1600x1000"
SP_BAR_LENGTH = 800
SCALE = 0.40
# --- NEW: Global variable for font sizes ---
FONT_SIZE = {
    "status": 12, #*SCALE),
    "title": 25, #*SCALE),
    "sp_value": 15
}
GUI_POLL_MS = 100  # period of the event queue processing
MANUAL_REPEAT_MS = 200  # resend period of a held command button (< exoglove_core.WATCHDOG_THRES)
# -----------------------------------------------------------------------------
# Main Application Class
# -----------------------------------------------------------------------------
class ExogloveApp:
    def __init__(self, root, noraxon_ip=NORAXON_DEFAULT_IP, noraxon_port=NORAXON_DEFAULT_PORT,
                 controller=None, start=True):
        self.root = root
        self.root.title("Exoglove ODrive Controller")
        self.root.geometry(INTERFACE_SIZE)

        # --- Control logic (no GUI) ---
        self.controller = controller or ExogloveController(noraxon_ip, noraxon_port)
        # Controller events arrive from its threads: hand them over to the Tk thread
        self.message_queue = queue.Queue()
        self.controller.add_listener(self.message_queue.put)

        # Dynamic setpoints for each role (sliders)
        self.dynamic_setpoint_axis0 = tk.DoubleVar(value=self.controller.get_setpoint(ROLE_WRIST))
        self.dynamic_setpoint_axis1 = tk.DoubleVar(value=self.controller.get_setpoint(ROLE_HAND))

        # Motor status indicators
        self.axis0_status = self.controller.motor_status[ROLE_WRIST]
        self.axis1_status = self.controller.motor_status[ROLE_HAND]
        self.axis0_indicator = None
        self.axis1_indicator = None

        # Manual commands (simulated BLE master): code -> (button, role) and the held one
        self.manual_buttons = {}
        self._held_command = None
        self._held_job = None

        # --- Build the GUI ---
        self._build_gui()
        # Any change of a slider variable (user or code) reaches the controller
        self.dynamic_setpoint_axis0.trace_add("write", lambda *_: self._push_setpoint(ROLE_WRIST))
        self.dynamic_setpoint_axis1.trace_add("write", lambda *_: self._push_setpoint(ROLE_HAND))
        self.status_label.config(text=f"Status: {self.controller.status}")

        # --- Start background tasks ---
        if start:
            self.controller.start()

        # --- Start the GUI queue processor ---
        self.process_gui_queue()

        # --- Handle window closing ---
        self.root.protocol("WM_DELETE_WINDOW", self.on_closing)

    def _build_gui(self):
        """Creates all the Tkinter widgets."""
        main_frame = ttk.Frame(self.root, padding="10")
        main_frame.pack(fill=tk.BOTH, expand=True)

        # Status Label
        self.status_label = ttk.Label(main_frame, text="Status: Initializing...", font=("Arial", FONT_SIZE["status"]), wraplength=500)
        self.status_label.pack(pady=10, anchor='w')

        # Motor indicators frame
        indicators_frame = ttk.Frame(main_frame)
        indicators_frame.pack(pady=10, anchor='w')

        # Wrist role indicator
        self.indicator_label_axis0 = ttk.Label(indicators_frame, text=self.controller.role_label(ROLE_WRIST) + ":", font=("Arial", 10))
        self.indicator_label_axis0.pack(side=tk.LEFT, padx=5)
        self.axis0_indicator = tk.Canvas(indicators_frame, width=30, height=30, bg="gray", highlightthickness=0)
        self.axis0_indicator.pack(side=tk.LEFT, padx=5)
        self.axis0_indicator.create_oval(5, 5, 25, 25, fill=MOTOR_STATUS["INITIALIZING"], outline="black", width=2)

        # Hand role indicator
        self.indicator_label_axis1 = ttk.Label(indicators_frame, text=self.controller.role_label(ROLE_HAND) + ":", font=("Arial", 10))
        self.indicator_label_axis1.pack(side=tk.LEFT, padx=20)
        self.axis1_indicator = tk.Canvas(indicators_frame, width=30, height=30, bg="gray", highlightthickness=0)
        self.axis1_indicator.pack(side=tk.LEFT, padx=5)
        self.axis1_indicator.create_oval(5, 5, 25, 25, fill=MOTOR_STATUS["INITIALIZING"], outline="black", width=2)

        # Motor swap: exchanges which physical motor runs each role (re-runs the full calibration)
        self.swap_button = ttk.Button(indicators_frame, text="Swap motors (M0 <-> M1)", command=self.request_motor_swap,
                                      state=tk.NORMAL if self.controller.swap_available else tk.DISABLED)
        self.swap_button.pack(side=tk.LEFT, padx=(40, 5))

        # ODrive re-arm: relay power cycle, reconnection and full calibration (after a USB
        # disconnection or a power cut)
        self.rearm_button = ttk.Button(indicators_frame, text="Re-arm ODrive", command=self.request_rearm,
                                       state=tk.NORMAL if self.controller.rearm_available else tk.DISABLED)
        self.rearm_button.pack(side=tk.LEFT, padx=5)

        # Stop of the manual commands (same as releasing a held command button)
        self.stop_button = ttk.Button(indicators_frame, text="STOP (0000)", command=self.manual_stop)
        self.stop_button.pack(side=tk.LEFT, padx=(40, 5))

        # ========== Wrist role Setpoint Slider ==========
        self.title_label_axis0 = ttk.Label(main_frame, text=self._slider_title(ROLE_WRIST), font=("Arial", FONT_SIZE["title"]))
        self.title_label_axis0.pack(pady=(20, 0))
        slider_axis0 = ttk.Scale(
            main_frame,
            from_=ROLE_SETPOINT[ROLE_WRIST]["min"],
            to=ROLE_SETPOINT[ROLE_WRIST]["max"],
            orient="horizontal",
            length=SP_BAR_LENGTH,
            variable=self.dynamic_setpoint_axis0,
            command=self.update_setpoint_label_axis0
        )
        slider_axis0.pack(pady=10)

        # Setpoint Value Label for Axis0
        self.value_label_axis0 = ttk.Label(main_frame, text=f"Current value = {self.dynamic_setpoint_axis0.get():.2f}", font=("Arial", FONT_SIZE["sp_value"]))
        self.value_label_axis0.pack(pady=5)
        self._build_manual_buttons(main_frame, ROLE_WRIST)

        # ========== Hand role Setpoint Slider ==========
        self.title_label_axis1 = ttk.Label(main_frame, text=self._slider_title(ROLE_HAND), font=("Arial", FONT_SIZE["title"]))
        self.title_label_axis1.pack(pady=(20, 0))
        slider_axis1 = ttk.Scale(
            main_frame,
            from_=ROLE_SETPOINT[ROLE_HAND]["min"],
            to=ROLE_SETPOINT[ROLE_HAND]["max"],
            orient="horizontal",
            length=SP_BAR_LENGTH,
            variable=self.dynamic_setpoint_axis1,
            command=self.update_setpoint_label_axis1
        )
        slider_axis1.pack(pady=10)

        # Setpoint Value Label for Axis1
        self.value_label_axis1 = ttk.Label(main_frame, text=f"Current value = {self.dynamic_setpoint_axis1.get():.2f}", font=("Arial", FONT_SIZE["sp_value"]))
        self.value_label_axis1.pack(pady=5)
        self._build_manual_buttons(main_frame, ROLE_HAND)

        # ========== Noraxon EMG register ==========
        emg_frame = ttk.Frame(main_frame)
        emg_frame.pack(pady=(30, 0))
        self.start_emg_button = ttk.Button(emg_frame, text="Start EMG recording", command=self.start_emg_recording)
        self.start_emg_button.pack(side=tk.LEFT, padx=10)
        self.stop_emg_button = ttk.Button(emg_frame, text="Finish EMG recording", command=self.stop_emg_recording, state=tk.DISABLED)
        self.stop_emg_button.pack(side=tk.LEFT, padx=10)
        self.ingest_button = ttk.Button(emg_frame, text="Ingesta cloud", command=self.start_cloud_ingest)
        self.ingest_button.pack(side=tk.LEFT, padx=10)

    # ---------------------------------------------------------------------
    # Role <-> motor mapping
    # ---------------------------------------------------------------------
    def _slider_title(self, role):
        sp = ROLE_SETPOINT[role]
        return (f"{self.controller.role_label(role)} - Dynamic {sp['mode']} setpoint "
                f"{{{sp['min']:g} - {sp['max']:g}}} {sp['unit']}:")

    def refresh_role_labels(self):
        """Updates every GUI label that shows the role -> motor mapping (GUI thread only)."""
        self.indicator_label_axis0.config(text=self.controller.role_label(ROLE_WRIST) + ":")
        self.indicator_label_axis1.config(text=self.controller.role_label(ROLE_HAND) + ":")
        self.title_label_axis0.config(text=self._slider_title(ROLE_WRIST))
        self.title_label_axis1.config(text=self._slider_title(ROLE_HAND))

    def request_motor_swap(self):
        """Swap button callback: exchanges the motors and re-runs the full calibration sequence."""
        if self.controller.request_motor_swap():
            self.swap_button.config(state=tk.DISABLED)

    def request_rearm(self, confirm=True):
        """Re-arm button callback: power cycles the ODrive and re-runs the full calibration."""
        if confirm and not messagebox.askokcancel(
                "Re-arm ODrive",
                "The relay will cut the ODrive power for a few seconds and power it again; then the board "
                "is reconnected and the full calibration of both motors runs again.\n\n"
                "Check first that the cause of the cut (e.g. motor vibration) is solved and the glove is "
                "in a safe position.", parent=self.root):
            return
        if self.controller.request_rearm():
            self.rearm_button.config(state=tk.DISABLED)
            self.swap_button.config(state=tk.DISABLED)

    def refresh_buttons(self):
        """Enables the swap / re-arm buttons from the controller state (GUI thread only)."""
        self.swap_button.config(state=tk.NORMAL if self.controller.swap_available else tk.DISABLED)
        self.rearm_button.config(state=tk.NORMAL if self.controller.rearm_available else tk.DISABLED)
        self.refresh_manual_buttons()

    # ---------------------------------------------------------------------
    # Manual commands: simulate the buttons of the physical interface (BLE master)
    # ---------------------------------------------------------------------
    def _build_manual_buttons(self, parent, role):
        """Hold-to-move buttons of a role, with the labels of the physical interface."""
        frame = ttk.Frame(parent)
        frame.pack(pady=(0, 5))
        ttk.Label(frame, text="Hold to move:").pack(side=tk.LEFT, padx=5)
        for code, label in ROLE_PANEL_BUTTONS[role]:
            button = ttk.Button(frame, text=f"{label} ({code}) - {BLE_COMMANDS[code][2]}", state=tk.DISABLED)
            button.pack(side=tk.LEFT, padx=5)
            # press/release instead of command: Tk delivers the release to the pressed button
            # even if the pointer has left it
            button.bind("<ButtonPress-1>", lambda event, c=code: self.manual_press(c))
            button.bind("<ButtonRelease-1>", lambda event: self.manual_release())
            self.manual_buttons[code] = (button, role)

    def refresh_manual_buttons(self):
        """Enables the command buttons of the roles attached to a calibrated motor."""
        for code, (button, role) in self.manual_buttons.items():
            available = self.controller.role_motor(role) is not None
            button.config(state=tk.NORMAL if available else tk.DISABLED)
            if not available and self._held_command == code:
                self.manual_release()

    def manual_press(self, code):
        """A command button was pressed: send its command and repeat it while held."""
        button, _ = self.manual_buttons[code]
        if button.instate([tk.DISABLED]) or self._held_command is not None:
            return
        self._held_command = code
        self._repeat_manual_command()

    def _repeat_manual_command(self):
        # faster than the watchdog of the controller, which stops the motors without commands
        if self._held_command is None:
            return
        self.controller.send_manual_command(self._held_command)
        self._held_job = self.root.after(MANUAL_REPEAT_MS, self._repeat_manual_command)

    def manual_release(self):
        """The held command button was released: stop repeating and stop the motors."""
        if self._held_command is None:
            return
        self._held_command = None
        if self._held_job is not None:
            self.root.after_cancel(self._held_job)
            self._held_job = None
        self.controller.send_manual_command(STOP_COMMAND)

    def manual_stop(self):
        """STOP button: same as the master with no button pressed ("0000")."""
        self.manual_release()
        self.controller.send_manual_command(STOP_COMMAND)

    # ---------------------------------------------------------------------
    # Noraxon EMG register & cloud ingestion
    # ---------------------------------------------------------------------
    def start_emg_recording(self):
        """Starts storing the Noraxon EMG stream into a new NDJSON session."""
        if self.controller.start_emg_recording():
            self.start_emg_button.config(state=tk.DISABLED)
            self.stop_emg_button.config(state=tk.NORMAL)

    def stop_emg_recording(self):
        """Finishes the EMG recording without blocking the GUI while the recording thread ends."""
        self.stop_emg_button.config(state=tk.DISABLED)
        if not self.controller.stop_emg_recording():
            self.start_emg_button.config(state=tk.NORMAL)

    def start_cloud_ingest(self):
        """Uploads every saved NDJSON session to Supabase without blocking the GUI."""
        if self.controller.start_cloud_ingest():
            self.ingest_button.config(state=tk.DISABLED)

    # ---------------------------------------------------------------------
    # Setpoints and indicators
    # ---------------------------------------------------------------------
    def _push_setpoint(self, role):
        var = self.dynamic_setpoint_axis0 if role == ROLE_WRIST else self.dynamic_setpoint_axis1
        try:
            self.controller.set_setpoint(role, var.get())
        except (tk.TclError, ValueError):
            pass  # not a number (yet)

    def update_setpoint_label_axis0(self, val):
        """Updates the text label for the wrist slider."""
        self.value_label_axis0.config(text=f"Current value = {self.dynamic_setpoint_axis0.get():.2f}")

    def update_setpoint_label_axis1(self, val):
        """Updates the text label for the hand slider."""
        self.value_label_axis1.config(text=f"Current value = {self.dynamic_setpoint_axis1.get():.2f}")

    def update_motor_indicator(self, axis_num, status):
        """Updates the indicator color of a role (0 = wrist, 1 = hand)."""
        color = MOTOR_STATUS.get(status, "gray")
        if axis_num == 0:
            self.axis0_status = status
            self.axis0_indicator.delete("all")
            self.axis0_indicator.create_oval(5, 5, 25, 25, fill=color, outline="black", width=2)
        elif axis_num == 1:
            self.axis1_status = status
            self.axis1_indicator.delete("all")
            self.axis1_indicator.create_oval(5, 5, 25, 25, fill=color, outline="black", width=2)

    def handle_event(self, message):
        """Applies one controller event to the widgets (GUI thread only)."""
        if 'status' in message:
            self.status_label.config(text=f"Status: {message['status']}")
        if 'axis0_status' in message:
            self.update_motor_indicator(0, message['axis0_status'])
        if 'axis1_status' in message:
            self.update_motor_indicator(1, message['axis1_status'])
        if 'axis0_status' in message or 'axis1_status' in message:
            self.refresh_manual_buttons()
        if 'ingest_done' in message:
            self.ingest_button.config(state=tk.NORMAL)
        if 'emg_stopped' in message:
            self.start_emg_button.config(state=tk.NORMAL)
        if 'mapping_changed' in message:
            self.refresh_role_labels()
        if 'calibration_done' in message or 'odrive_connected' in message:
            self.refresh_buttons()

    def process_gui_queue(self):
        """Processes the pending controller events to update the GUI safely."""
        try:
            while True:
                self.handle_event(self.message_queue.get_nowait())
        except queue.Empty:
            pass
        finally:
            self.root.after(GUI_POLL_MS, self.process_gui_queue)

    def on_closing(self):
        """Handles graceful shutdown when the window is closed."""
        self.manual_release()
        self.controller.shutdown()
        self.root.destroy()

# -----------------------------------------------------------------------------
# Main execution block
# -----------------------------------------------------------------------------
def parse_args():
    parser = argparse.ArgumentParser(description="Exoglove ODrive controller with Noraxon EMG recording")
    parser.add_argument("--noraxon-ip", default=NORAXON_DEFAULT_IP,
                        help=f"IP of the PC running Noraxon MR4 (default: {NORAXON_DEFAULT_IP})")
    parser.add_argument("--noraxon-port", type=int, default=NORAXON_DEFAULT_PORT,
                        help=f"Port of the Noraxon MR4 stream (default: {NORAXON_DEFAULT_PORT})")
    return parser.parse_args()

if __name__ == "__main__":
    args = parse_args()
    root = tk.Tk()
    app = ExogloveApp(root, noraxon_ip=args.noraxon_ip, noraxon_port=args.noraxon_port)
    # systemd (restart on deploy) sends SIGTERM: run the same safe shutdown as closing the window
    # (motors to IDLE, EMG session saved, relay off) inside the Tk thread
    signal.signal(signal.SIGTERM, lambda signum, frame: root.after(0, app.on_closing))
    root.mainloop()
