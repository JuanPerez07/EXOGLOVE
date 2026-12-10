"""
Exoglove control logic, independent of any user interface.

ExogloveController owns the ODrive board (configuration, calibration, the motor swap,
the detection of its loss and the re-arm through the relay), the BLE server that receives the commands of the master (NanoESP32_BLE), the
watchdog, the Noraxon EMG register, the cloud ingestion and the safe shutdown.

Front-ends only call its public methods and read its state:
  - control/slave_ctrl_interface.py: Tkinter window (local display or `ssh -Y`).
  - frontend/app.py: web interface (browser, e.g. through an SSH tunnel).

Every method is thread-safe. State changes are notified to the listeners registered
with add_listener() as small dicts (same keys the Tk GUI already used):
  {'status': text}            status line
  {'axis0_status': status}    wrist role indicator (INITIALIZING/CALIBRATING/ERROR/OK)
  {'axis1_status': status}    hand role indicator
  {'mapping_changed': True}   role <-> motor mapping changed (motor swap)
  {'calibration_done': True}  a calibration sequence ended (swap/re-arm available again)
  {'odrive_connected': bool}  the ODrive board was found (True) or lost/not found (False)
  {'emg_stopped': True}       EMG recording saved
  {'ingest_done': True}       cloud ingestion finished
Listeners run in the thread that produced the event: GUIs must hand them over to
their own thread (Tk: queue + root.after). snapshot() returns the whole state at once.
"""
import json
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import odrive
from odrive.enums import *  # noqa: F401,F403 (AXIS_STATE_*)
from bluezero import peripheral, adapter
from relay_ctrl import RelayControl  # to supply power to the ODrive board
from noraxon_register import NoraxonRegister, NORAXON_DEFAULT_IP, NORAXON_DEFAULT_PORT  # EMG recording
from supabase_trigger import SupabaseIngest  # cloud ingestion of the saved EMG sessions

# --- Configuration Constants ---
MASTER_NAME = 'NanoESP32_BLE'
UART_SERVICE_UUID = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
RX_CHAR_UUID = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
TX_CHAR_UUID = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

ODRIVE_CONFIG_PATH = Path(__file__).resolve().with_name("odrive_config.json")

CALIB_TIME = 32  # secs
IDLE_SETTLE_TIME = 0.5  # secs the axes are left in IDLE before a new calibration
FREQ = 0.25  # secs
WATCHDOG_THRES = FREQ + 0.5
STATUS_LOG_SIZE = 50  # status messages kept for the front-ends

# --- ODrive connection monitor and re-arm ---
ODRIVE_FIND_TIMEOUT = 30.0  # secs waiting for the board to appear on USB (start-up and re-arm)
ODRIVE_POLL_PERIOD = 0.5  # secs between connection checks (read of vbus_voltage)
ODRIVE_LOST_FAILURES = 3  # consecutive failed checks (not a "device lost" error) to give it up as lost
RELAY_OFF_TIME = 3.0  # secs the board stays without power during a re-arm (reset + capacitors discharge)

# Motor status constants (status -> indicator color)
MOTOR_STATUS = {
    "INITIALIZING": "yellow",
    "CALIBRATING": "yellow",
    "ERROR": "red",
    "DISCONNECTED": "red",
    "OK": "green"
}

# Control roles. Each role keeps its own control config (controller block of
# odrive_config.json), setpoint and BLE commands; only the physical motor (M0 = axis0,
# M1 = axis1) it runs on can be swapped. By default the wrist role runs on M0 and the
# hand on M1. The calibration of a motor (motor and encoder blocks) belongs to the
# physical motor, so it never moves with the role: axisN always gets the motor/encoder
# config of the axisN block.
ROLE_WRIST = 0
ROLE_HAND = 1
ROLES = (ROLE_WRIST, ROLE_HAND)
ROLE_NAME = {ROLE_WRIST: "Wrist", ROLE_HAND: "Hand"}
ROLE_KEY = {ROLE_WRIST: "wrist", ROLE_HAND: "hand"}  # role id used by the web API
ROLE_CONFIG_KEY = {ROLE_WRIST: "axis0", ROLE_HAND: "axis1"}
ROLE_SETPOINT = {  # slider of each role: default, range, unit and control mode
    ROLE_WRIST: {"default": 15.0, "min": 0.0, "max": 20.0, "unit": "rev/s", "mode": "velocity"},
    ROLE_HAND: {"default": 1.0, "min": 0.0, "max": 5.0, "unit": "rev", "mode": "position"},
}
# BLE command -> (role, direction)
BLE_COMMANDS = {
    "0001": (ROLE_WRIST, +1, "Supination"),
    "0010": (ROLE_WRIST, -1, "Pronation"),
    "0100": (ROLE_HAND, +1, "Flexion"),
    "1000": (ROLE_HAND, -1, "Extension"),
}
STOP_COMMAND = "0000"  # no button pressed: both motors stopped
# Buttons of the physical interface (master_com.ino, left to right after ENABLE) per role:
# (command, OLED label). The interfaces offer the same ones to simulate the master.
ROLE_PANEL_BUTTONS = {
    ROLE_WRIST: (("0010", "PRN"), ("0001", "SUP")),
    ROLE_HAND: (("0100", "OPN"), ("1000", "CLS")),
}

REARM_HINT = "press 'Re-arm ODrive' to power it again and recalibrate"


class ODriveDisconnected(RuntimeError):
    """The ODrive board disappeared (USB unplugged or power cut) during an operation."""


def is_device_lost(error):
    """True if the error means that the ODrive is gone: DeviceLostException of the odrive
    package (0.6.x, "Device <serial> disconnected") or ObjectLostError of fibre (0.5.x)."""
    lost_types = tuple(t for t in (getattr(odrive, "DeviceLostException", None),) if isinstance(t, type))
    return (isinstance(error, (ODriveDisconnected,) + lost_types)
            or type(error).__name__ in ("DeviceLostException", "ObjectLostError"))


class ExogloveController:
    def __init__(self, noraxon_ip=NORAXON_DEFAULT_IP, noraxon_port=NORAXON_DEFAULT_PORT,
                 relay_factory=RelayControl):
        self.shutdown_event = threading.Event()
        self._listeners = []
        self._state_lock = threading.Lock()  # status line, log and indicators
        self.status = "Initializing..."
        self.status_log = deque(maxlen=STATUS_LOG_SIZE)
        self.motor_status = {role: "INITIALIZING" for role in ROLES}

        # --- Relay control obj ---
        try:
            self.relay = relay_factory()
        except Exception as e:
            print(f"Relay not working due to exception {e}")
            self.update_status(f"Relay error: {e}")
            self.update_status("WARNING: RELAY not avalaible -> power supply may be off")
            self.relay = None

        self._relay_lock = threading.Lock()  # a re-arm never powers the board after the shutdown

        # --- ODrive ---
        self.my_drive = None
        self.m1 = None  # ODrive axis running the wrist role (axis0 by default)
        self.m2 = None  # ODrive axis running the hand role (axis1 by default)
        self._drive_lock = threading.Lock()  # connection / loss of the board
        self.odrive_lost = threading.Event()  # set when the board disappears, cleared on reconnection
        self.rearming = False  # re-arm sequence running (relay power cycle + reconnection)

        # --- Motor swap (role <-> physical motor mapping) ---
        self.motors_swapped = False  # False: Wrist->M0, Hand->M1 | True: Wrist->M1, Hand->M0
        self.calibrating = threading.Event()  # set while a calibration sequence (or re-arm) is running
        self._request_lock = threading.Lock()  # swap / re-arm requests of several front-ends

        # --- Setpoints (one per role) ---
        self.setpoint_lock = threading.Lock()
        self._setpoints = {role: ROLE_SETPOINT[role]["default"] for role in ROLES}

        # --- BLE ---
        self.last_msg = None
        self.last_msg_source = None  # "BLE" (master) or "UI" (simulated from an interface)
        self.last_msg_time = time.time()
        self._command_lock = threading.Lock()  # BLE thread and interface threads
        self._manual_until = 0.0  # an interface holds a simulated command until this time
        self._ble_active_until = 0.0  # the master sent a real command: simulated ones refused

        # --- Noraxon EMG register & cloud ingestion ---
        self.emg_register = NoraxonRegister(noraxon_ip, noraxon_port, status_callback=self.update_status)
        self.cloud_ingest = SupabaseIngest(status_callback=self.update_status)
        self.emg_stopping = False
        self.ingest_running = False

        self._worker = None

    # ---------------------------------------------------------------------
    # Events and state
    # ---------------------------------------------------------------------
    def add_listener(self, callback):
        """Registers callback(event_dict) for every state change."""
        self._listeners.append(callback)

    def _emit(self, event):
        for callback in list(self._listeners):
            try:
                callback(event)
            except Exception as e:
                print(f"Listener error: {e}")

    def update_status(self, text):
        """Sets the status line (also used as status_callback of the EMG register/ingest)."""
        with self._state_lock:
            self.status = text
            self.status_log.append((datetime.now().strftime("%H:%M:%S"), text))
        self._emit({'status': text})

    def update_motor_status(self, role, status):
        """Updates the indicator of a role (not of a physical motor)."""
        with self._state_lock:
            self.motor_status[role] = status
        self._emit({f'axis{role}_status': status})

    def physical_axis(self, role):
        """Returns the ODrive axis index (0 = M0, 1 = M1) currently running the given role."""
        return 1 - role if self.motors_swapped else role

    def role_label(self, role):
        return f"{ROLE_NAME[role]} (M{self.physical_axis(role)})"

    @property
    def swap_available(self):
        return self.my_drive is not None and not self.calibrating.is_set()

    @property
    def rearm_available(self):
        """The re-arm works with or without a connected board, but not during a calibration."""
        return not self.calibrating.is_set() and not self.shutdown_event.is_set()

    def snapshot(self):
        """Whole state as plain data (JSON serializable) for the front-ends."""
        with self._state_lock:
            status = self.status
            log = [{"time": t, "text": text} for t, text in self.status_log]
            motor_status = dict(self.motor_status)
        with self.setpoint_lock:
            setpoints = dict(self._setpoints)
        roles = []
        for role in ROLES:
            sp = ROLE_SETPOINT[role]
            roles.append({
                "role": ROLE_KEY[role],
                "name": ROLE_NAME[role],
                "motor": f"M{self.physical_axis(role)}",
                "label": self.role_label(role),
                "status": motor_status[role],
                "color": MOTOR_STATUS.get(motor_status[role], "gray"),
                "setpoint": setpoints[role],
                "min": sp["min"],
                "max": sp["max"],
                "unit": sp["unit"],
                "mode": sp["mode"],
                "commands": [{"code": code, "label": label, "name": BLE_COMMANDS[code][2]}
                             for code, label in ROLE_PANEL_BUTTONS[role]],
                "manual_available": self.manual_available(role),
            })
        return {
            "status": status,
            "log": log,
            "roles": roles,
            "motors_swapped": self.motors_swapped,
            "odrive_connected": self.my_drive is not None,
            "odrive_lost": self.odrive_lost.is_set(),
            "calibrating": self.calibrating.is_set(),
            "rearming": self.rearming,
            "swap_available": self.swap_available,
            "rearm_available": self.rearm_available,
            "emg": {"recording": self.emg_register.is_recording, "stopping": self.emg_stopping},
            "ingest": {"running": self.ingest_running},
            "last_ble_msg": self.last_msg,
            "last_msg_source": self.last_msg_source,
        }

    # ---------------------------------------------------------------------
    # Setpoints
    # ---------------------------------------------------------------------
    def get_setpoint(self, role):
        with self.setpoint_lock:
            return self._setpoints[role]

    def set_setpoint(self, role, value):
        """Sets the setpoint of a role, clamped to its range. Returns the value applied."""
        sp = ROLE_SETPOINT[role]
        value = min(max(float(value), sp["min"]), sp["max"])
        with self.setpoint_lock:
            self._setpoints[role] = value
        return value

    # ---------------------------------------------------------------------
    # Start-up: ODrive, connection monitor, watchdog and BLE server
    # ---------------------------------------------------------------------
    def start(self):
        """Starts the background worker (ODrive set-up, watchdog and BLE server)."""
        self._worker = threading.Thread(target=self.background_worker, name="ExogloveWorker", daemon=True)
        self._worker.start()

    def background_worker(self):
        """Runs all blocking operations: ODrive setup, connection monitor, watchdog and BLE server.
        Without ODrive the BLE server starts anyway, so a later re-arm resumes the normal cycle."""
        self.calibrating.set()
        try:
            self.update_status("Searching for ODrive board...")
            self.connect_and_configure()
            self.update_status("ODrive connected & calibrated")
        except Exception as e:
            self.update_status(f"Error ODrive: {e}")
            self.update_status(f"ODrive not ready: {REARM_HINT}")
        finally:
            self.calibrating.clear()
            if self.my_drive is not None:
                self._emit({'calibration_done': True})  # swap available
            else:
                self._emit({'odrive_connected': False})  # re-arm available

        # Start the connection monitor and the watchdog
        threading.Thread(target=self.odrive_monitor_task, name="ODriveMonitor", daemon=True).start()
        threading.Thread(target=self.watchdog_task, name="Watchdog", daemon=True).start()

        try:
            adapter_address = list(adapter.Adapter.available())[0].address
            ble_device = peripheral.Peripheral(adapter_address, local_name=MASTER_NAME)

            ble_device.add_service(srv_id=1, uuid=UART_SERVICE_UUID, primary=True)
            ble_device.add_characteristic(
                srv_id=1, chr_id=1, uuid=RX_CHAR_UUID,
                value=[], notifying=False, flags=['write'],
                write_callback=self.rx_handler
            )
            ble_device.add_characteristic(
                srv_id=1, chr_id=2, uuid=TX_CHAR_UUID,
                value=[], notifying=False, flags=['notify']
            )

            self.update_status("Awaiting master device pairing...")
            ble_device.publish()
        except IndexError:
            self.update_status("Error: No Bluetooth adapter found.")
        except Exception as e:
            self.update_status(f"Error BLE: {e}")

    def connect_and_configure(self):
        """Waits for the ODrive on USB, attaches it and runs the configuration and calibration
        of both roles. Raises if the board does not appear or disappears meanwhile."""
        try:
            drive = odrive.find_any(timeout=ODRIVE_FIND_TIMEOUT)
        except TimeoutError:
            drive = None
        if drive is None:
            raise RuntimeError(f"ODrive not found after {ODRIVE_FIND_TIMEOUT:g} s (USB cable / power supply?)")
        if self.shutdown_event.is_set():
            raise RuntimeError("application closing")
        with self._drive_lock:
            self.my_drive = drive
            self.odrive_lost.clear()
        self._emit({'odrive_connected': True})
        try:
            self.configure_odrive(drive)
        except Exception as e:
            self.on_drive_error(drive, e)
            raise

    def configure_odrive(self, my_drive):
        """Loads config, calibrates, and sets up both roles sequentially on their mapped motors."""
        with open(ODRIVE_CONFIG_PATH, "r") as json_file:
            config = json.load(json_file)

        my_drive.config.dc_max_negative_current = -2.0
        my_drive.config.enable_brake_resistor = False

        for role in ROLES:
            self.configure_role(my_drive, config, role)

    def configure_role(self, my_drive, config, role):
        """Applies the config to the axis mapped to the role and runs the full calibration.
        The calibration parameters (motor and encoder blocks) come from the block of the
        physical axis (axisN -> axisN), because they describe the motor wired to it; the
        control parameters (controller block) come from the block of the role, so the role
        keeps its control when its motor is swapped. Raises ODriveDisconnected if the board
        disappears; any other error leaves the role in ERROR."""
        label = self.role_label(role)
        axis_idx = self.physical_axis(role)
        try:
            self.update_motor_status(role, "INITIALIZING")
            axis = getattr(my_drive, f"axis{axis_idx}")
            calib_cfg = config[f"axis{axis_idx}"]  # physical motor M<axis_idx>
            role_cfg = config[ROLE_CONFIG_KEY[role]]  # control role

            # Apply motor calibration config of the physical motor
            for key, value in calib_cfg["motor"]["config"].items():
                setattr(axis.motor.config, key, value)

            # Apply encoder calibration config of the physical motor
            for key, value in calib_cfg["encoder"]["config"].items():
                setattr(axis.encoder.config, key, value)
            axis.encoder.config.pre_calibrated = True

            # Apply controller config of the role
            ctrl_cfg = role_cfg["controller"]["config"]
            axis.controller.config.pos_gain = ctrl_cfg["kp"]
            axis.controller.config.vel_gain = ctrl_cfg["kv"]
            axis.controller.config.vel_integrator_gain = ctrl_cfg["ki"]
            axis.controller.config.vel_limit = ctrl_cfg["vel_limit"]
            axis.controller.config.control_mode = ctrl_cfg["control_mode"]
            axis.controller.config.input_mode = ctrl_cfg["input_mode"]
            if ctrl_cfg["control_mode"] == 2:  # Velocity control mode
                axis.controller.config.vel_ramp_rate = ctrl_cfg["vel_ramp_rate"]

            # Full calibration sequence (aborted as soon as the board is lost)
            self.update_status(f"Calibrating {label}...")
            self.update_motor_status(role, "CALIBRATING")
            axis.requested_state = AXIS_STATE_FULL_CALIBRATION_SEQUENCE
            if self.odrive_lost.wait(CALIB_TIME):
                raise ODriveDisconnected(f"ODrive disconnected while calibrating {label}")

            if axis.motor.error != 0 or axis.encoder.error != 0 or axis.controller.error != 0:
                raise RuntimeError(f"{label} calibration error! Motor: {axis.motor.error}, Encoder: {axis.encoder.error}, Controller: {axis.controller.error}")

            axis.requested_state = AXIS_STATE_CLOSED_LOOP_CONTROL
            if self.odrive_lost.is_set():
                raise ODriveDisconnected(f"ODrive disconnected while calibrating {label}")
            # Attach the motor to the role only once it is calibrated and in closed loop
            if role == ROLE_WRIST:
                self.m1 = axis
            else:
                self.m2 = axis
            self.update_motor_status(role, "OK")
            self.update_status(f"{label} calibrated successfully")

        except Exception as e:
            if self.odrive_lost.is_set() or is_device_lost(e):
                self.on_drive_error(my_drive, e)
                self.update_motor_status(role, "DISCONNECTED")  # it may have set INITIALIZING after the loss
                raise ODriveDisconnected(f"ODrive disconnected while calibrating {label}") from e
            self.update_motor_status(role, "ERROR")
            self.update_status(f"Error {label}: {e}")

    # ---------------------------------------------------------------------
    # ODrive disconnection (USB unplugged / power cut) and re-arm
    # ---------------------------------------------------------------------
    def odrive_monitor_task(self):
        """Background task that detects the loss of the ODrive board (USB unplugged or power
        cut) by reading vbus_voltage every ODRIVE_POLL_PERIOD seconds."""
        failures = 0
        while not self.shutdown_event.is_set():
            drive = self.my_drive
            if drive is None:
                failures = 0
            else:
                try:
                    drive.vbus_voltage  # any property read fails once the board is gone
                    failures = 0
                except Exception as e:
                    failures += 1
                    if is_device_lost(e) or failures >= ODRIVE_LOST_FAILURES:
                        self.handle_odrive_lost(drive, e)
                        failures = 0
                    else:
                        print(f"ODrive check failed ({failures}/{ODRIVE_LOST_FAILURES}): {e}")
            self.shutdown_event.wait(ODRIVE_POLL_PERIOD)

    def on_drive_error(self, drive, error):
        """Errors of any access to the board: a "device lost" error runs the loss handling."""
        if is_device_lost(error):
            self.handle_odrive_lost(drive, error)
        else:
            print(f"ODrive error: {error}")

    def handle_odrive_lost(self, drive, error=None):
        """The board disappeared: detach the roles, mark them DISCONNECTED and cut the power
        with the relay (without USB the ODrive keeps its last command). Only the first call
        for a given board acts. Returns True if it acted."""
        with self._drive_lock:
            if drive is None or drive is not self.my_drive:
                return False  # already handled, or an old board
            self.my_drive = None
            self.m1 = None  # rx_handler / watchdog stop commanding the motors
            self.m2 = None
            self.odrive_lost.set()  # aborts a calibration in progress
        for role in ROLES:
            self.update_motor_status(role, "DISCONNECTED")
        self.set_relay(False)
        reason = f" ({error})" if error else ""
        self.update_status(f"ODrive disconnected{reason}: power cut for safety, {REARM_HINT}")
        self._emit({'odrive_connected': False})
        return True

    def set_relay(self, on):
        """Switches the ODrive power supply. Never powers it once the shutdown has started.
        Returns False if the relay is not available or the command was refused."""
        with self._relay_lock:
            if self.relay is None or (on and self.shutdown_event.is_set()):
                return False
            try:
                self.relay.set(on)
            except Exception as e:
                self.update_status(f"Relay error: {e}")
                return False
            return True

    def request_rearm(self):
        """Re-arms the ODrive in background: power cycle with the relay, reconnection and full
        calibration of both roles (keeping the current motor mapping). Returns True if started."""
        with self._request_lock:  # two front-ends may click at the same time
            if self.shutdown_event.is_set():
                return False
            if self.calibrating.is_set():
                self.update_status("Re-arm not available: calibration in progress")
                return False
            self.calibrating.set()
            self.rearming = True
        threading.Thread(target=self.rearm_task, name="ODriveRearm", daemon=True).start()
        return True

    def rearm_task(self):
        """Stops and releases the current board (if any), power cycles it through the relay,
        waits for it on USB and re-runs the configuration and calibration of both roles."""
        self.calibrating.set()
        self.rearming = True
        try:
            self.update_status("Re-arming ODrive...")
            with self._drive_lock:
                old_drive, self.my_drive = self.my_drive, None
            if old_drive is not None:
                self.stop_and_idle_motors(old_drive)
                self._emit({'odrive_connected': False})
            for role in ROLES:
                self.update_motor_status(role, "INITIALIZING")

            if self.relay is None:
                self.update_status("WARNING: RELAY not avalaible -> power the ODrive manually")
            else:
                self.update_status(f"Power cycle of the ODrive (relay off {RELAY_OFF_TIME:g} s)...")
                self.set_relay(False)
                if self.shutdown_event.wait(RELAY_OFF_TIME) or not self.set_relay(True):
                    raise RuntimeError("relay could not power the ODrive again")

            self.update_status("Searching for ODrive board...")
            self.connect_and_configure()
            self.update_status(
                f"ODrive re-armed & calibrated -> {self.role_label(ROLE_WRIST)}, {self.role_label(ROLE_HAND)}"
            )
        except Exception as e:
            self.update_status(f"Error re-arming ODrive: {e}")
            if self.my_drive is None and not self.shutdown_event.is_set():
                self.update_status(f"ODrive not ready: {REARM_HINT}")
        finally:
            self.rearming = False
            self.calibrating.clear()
            self._emit({'calibration_done': True})

    # ---------------------------------------------------------------------
    # Motor swap (role <-> physical motor)
    # ---------------------------------------------------------------------
    def request_motor_swap(self):
        """Exchanges the motors and re-runs the full calibration sequence in background.
        Returns True if the swap was started, False (with a status message) otherwise."""
        with self._request_lock:  # two front-ends may click at the same time
            if self.my_drive is None:
                self.update_status("Motor swap not available: ODrive not connected")
                return False
            if self.calibrating.is_set():
                self.update_status("Motor swap not available: calibration in progress")
                return False
            self.calibrating.set()
        threading.Thread(target=self.motor_swap_task, name="MotorSwap", daemon=True).start()
        return True

    def motor_swap_task(self):
        """Stops both motors, swaps the mapping and recalibrates from scratch."""
        self.calibrating.set()
        drive = self.my_drive
        try:
            if drive is None:
                raise ODriveDisconnected("ODrive not connected")
            self.stop_and_idle_motors(drive)
            self.motors_swapped = not self.motors_swapped
            self._emit({'mapping_changed': True})
            try:
                drive.clear_errors()  # previous errors would block the new calibration
            except Exception as e:
                if is_device_lost(e):
                    raise
                print(f"Could not clear ODrive errors: {e}")
            self.configure_odrive(drive)
            self.update_status(
                f"Motors swapped -> {self.role_label(ROLE_WRIST)}, {self.role_label(ROLE_HAND)}"
            )
        except Exception as e:
            self.update_status(f"Error swapping motors: {e}")
            if is_device_lost(e) or self.odrive_lost.is_set():
                self.on_drive_error(drive, e)
                self.update_status(f"ODrive disconnected: {REARM_HINT}")
        finally:
            self.calibrating.clear()
            self._emit({'calibration_done': True})

    def stop_and_idle_motors(self, drive=None):
        """Detaches both roles from their motors, zeroes the commands and sets both axes IDLE."""
        drive = drive if drive is not None else self.my_drive
        self.m1 = None  # rx_handler / watchdog stop commanding the motors from now on
        self.m2 = None
        if drive is None:
            return
        for axis_idx in (0, 1):
            try:
                axis = getattr(drive, f"axis{axis_idx}")
                axis.controller.input_vel = 0.0
                axis.requested_state = AXIS_STATE_IDLE
            except Exception as e:
                print(f"Could not set M{axis_idx} to idle: {e}")
        time.sleep(IDLE_SETTLE_TIME)

    # ---------------------------------------------------------------------
    # Motor commands (BLE master and simulated from the interfaces) and watchdog
    # ---------------------------------------------------------------------
    def rx_handler(self, value, options):
        """Callback for BLE messages. Runs in the BLE thread.
        While a command simulated from an interface is being held, the idle messages of the
        master ("0000", sent every 250 ms while ENABLE is on) are ignored; a real command of
        the master (a pressed button) always wins and blocks the simulated ones for a while."""
        msg = bytes(value).decode("utf-8").strip()
        now = time.time()
        with self._command_lock:
            if msg in BLE_COMMANDS:
                self._manual_until = 0.0  # the physical interface takes over
                self._ble_active_until = now + WATCHDOG_THRES
            elif now < self._manual_until:
                return  # idle message of the master while an interface holds a command
            self._apply_command(msg, "BLE")

    def send_manual_command(self, msg):
        """Simulates a command of the master from an interface (same codes as BLE: "0001"
        supination, "0010" pronation, "0100" open, "1000" close, "0000" stop).
        The interface must repeat it faster than WATCHDOG_THRES while the button is held
        (the watchdog stops the motors otherwise) and send "0000" on release.
        Raises ValueError for an unknown code. Returns False (motors untouched) when the
        role of the command is not attached to a calibrated motor or while the master is
        sending a real command; "0000" is always applied."""
        if msg != STOP_COMMAND and msg not in BLE_COMMANDS:
            raise ValueError(f"unknown command {msg!r}")
        now = time.time()
        with self._command_lock:
            if msg == STOP_COMMAND:
                self._manual_until = 0.0
            else:
                role = BLE_COMMANDS[msg][0]
                if self.role_motor(role) is None or now < self._ble_active_until:
                    return False
                self._manual_until = now + WATCHDOG_THRES
            self._apply_command(msg, "UI")
        return True

    def role_motor(self, role):
        """ODrive axis attached to the role, or None while it is not calibrated / detached."""
        return self.m1 if role == ROLE_WRIST else self.m2

    def manual_available(self, role):
        """A simulated command of the role would move its motor now."""
        return self.role_motor(role) is not None and time.time() >= self._ble_active_until

    def _apply_command(self, msg, source):
        """Applies a 4-char command to the motors (caller holds _command_lock)."""
        new_vel = {ROLE_WRIST: 0.0, ROLE_HAND: 0.0}
        command = BLE_COMMANDS.get(msg)
        if command:
            role, direction, name = command
            new_vel[role] = direction * self.get_setpoint(role)
            if self.last_msg != msg:
                print(f'>>> [{source}] {name} cmd sent! (vel = {new_vel[role]:.2f})')
        elif self.last_msg != msg:
            print(f'>>> [{source}] Motor stopped!')

        drive = self.my_drive
        m1, m2 = self.m1, self.m2  # snapshot: a motor swap may detach them concurrently
        try:
            if m1 and self.last_msg != msg:
                m1.controller.input_vel = new_vel[ROLE_WRIST]

            if m2 and self.last_msg != msg:
                m2.controller.input_vel = new_vel[ROLE_HAND]
        except Exception as e:
            self.on_drive_error(drive, e)  # board lost: the BLE server keeps running

        self.last_msg = msg
        self.last_msg_source = source
        self.last_msg_time = time.time()

    def watchdog_task(self):
        """Background task to stop the motors if no command (BLE or interface) is received."""
        while not self.shutdown_event.is_set():
            if self.last_msg_time is not None:
                elapsed = time.time() - self.last_msg_time
                if elapsed > WATCHDOG_THRES:
                    with self._command_lock:
                        drive = self.my_drive
                        m1, m2 = self.m1, self.m2  # snapshot: a motor swap may detach them concurrently
                        try:
                            if m1 and m1.controller.input_vel != 0.0:
                                m1.controller.input_vel = 0.0
                                print(f"⏱️ WATCHDOG activated -> {self.role_label(ROLE_WRIST)} stopped")
                            if m2 and m2.controller.input_vel != 0.0:
                                m2.controller.input_vel = 0.0
                                print(f"⏱️ WATCHDOG activated -> {self.role_label(ROLE_HAND)} stopped")
                        except Exception as e:
                            self.on_drive_error(drive, e)  # the watchdog must survive a lost board
                        self.last_msg_time = None
                        self.last_msg = None  # the same command, if it comes again, moves the motor again
            time.sleep(0.1)

    # ---------------------------------------------------------------------
    # Noraxon EMG register & cloud ingestion
    # ---------------------------------------------------------------------
    def start_emg_recording(self):
        """Starts storing the Noraxon EMG stream into a new NDJSON session. Returns True if started."""
        try:
            self.emg_register.start()
        except Exception as e:
            self.update_status(f"Error EMG recording: {e}")
            return False
        return True

    def stop_emg_recording(self):
        """Finishes the EMG recording in background (waits for the recording thread and saves
        the session under ndjson/). Returns False if there is nothing to stop."""
        if self.emg_stopping or not self.emg_register.is_recording:
            return False
        self.emg_stopping = True
        threading.Thread(target=self._emg_stop_task, name="NoraxonStop", daemon=True).start()
        return True

    def _emg_stop_task(self):
        try:
            self.emg_register.stop()
        except Exception as e:
            self.update_status(f"Error saving EMG recording: {e}")
        finally:
            self.emg_stopping = False
            self._emit({'emg_stopped': True})

    def start_cloud_ingest(self):
        """Uploads every saved NDJSON session to Supabase in background. Returns False if running."""
        if self.ingest_running:
            return False
        self.ingest_running = True
        threading.Thread(target=self._cloud_ingest_task, name="CloudIngest", daemon=True).start()
        return True

    def _cloud_ingest_task(self):
        try:
            self.cloud_ingest.ingest_all()
        except Exception as e:
            self.update_status(f"Error cloud ingest: {e}")
        finally:
            self.ingest_running = False
            self._emit({'ingest_done': True})

    # ---------------------------------------------------------------------
    # Shutdown
    # ---------------------------------------------------------------------
    def shutdown(self):
        """Safe shutdown: both motors IDLE, EMG session saved and relay (power) off."""
        if self.shutdown_event.is_set():
            return
        print("Closing application...")
        self.shutdown_event.set()
        # Idle both physical axes (also covers a motor that is still calibrating after a swap)
        axes = [self.m1, self.m2]
        drive = self.my_drive
        if drive is not None:
            try:
                axes = [getattr(drive, "axis0", None), getattr(drive, "axis1", None)]
            except Exception as e:  # board already gone (USB unplugged / power cut)
                print(f"ODrive not reachable on shutdown: {e}")
        for idx, axis in enumerate(axes):
            if axis is None:
                continue
            try:
                axis.requested_state = AXIS_STATE_IDLE
            except Exception as e:
                print(f"Could not set axis{idx} to idle: {e}")
        if self.emg_register.is_recording:
            try:
                self.emg_register.stop()  # keep the EMG session already recorded
            except Exception as e:
                print(f"Could not save EMG recording: {e}")
        # turn off power (under the relay lock: a re-arm in progress can no longer power it)
        with self._relay_lock:
            if self.relay is not None:
                try:
                    self.relay.set(False)
                except Exception as e:
                    print(f"Could not turn off the relay: {e}")
