"""
Exoglove control logic, independent of any user interface.

ExogloveController owns the ODrive board (configuration, calibration and the motor
swap), the BLE server that receives the commands of the master (NanoESP32_BLE), the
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
  {'calibration_done': True}  a calibration sequence ended (swap available again)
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

# Motor status constants (status -> indicator color)
MOTOR_STATUS = {
    "INITIALIZING": "yellow",
    "CALIBRATING": "yellow",
    "ERROR": "red",
    "OK": "green"
}

# Control roles. Each role keeps its own config block (odrive_config.json), setpoint
# and BLE commands; only the physical motor (M0 = axis0, M1 = axis1) it runs on can be
# swapped. By default the wrist role runs on M0 and the hand on M1.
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

        # --- ODrive ---
        self.my_drive = None
        self.m1 = None  # ODrive axis running the wrist role (axis0 by default)
        self.m2 = None  # ODrive axis running the hand role (axis1 by default)

        # --- Motor swap (role <-> physical motor mapping) ---
        self.motors_swapped = False  # False: Wrist->M0, Hand->M1 | True: Wrist->M1, Hand->M0
        self.calibrating = threading.Event()  # set while a calibration sequence is running
        self._swap_request_lock = threading.Lock()

        # --- Setpoints (one per role) ---
        self.setpoint_lock = threading.Lock()
        self._setpoints = {role: ROLE_SETPOINT[role]["default"] for role in ROLES}

        # --- BLE ---
        self.last_msg = None
        self.last_msg_time = time.time()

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
            })
        return {
            "status": status,
            "log": log,
            "roles": roles,
            "motors_swapped": self.motors_swapped,
            "odrive_connected": self.my_drive is not None,
            "calibrating": self.calibrating.is_set(),
            "swap_available": self.swap_available,
            "emg": {"recording": self.emg_register.is_recording, "stopping": self.emg_stopping},
            "ingest": {"running": self.ingest_running},
            "last_ble_msg": self.last_msg,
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
    # Start-up: ODrive, watchdog and BLE server
    # ---------------------------------------------------------------------
    def start(self):
        """Starts the background worker (ODrive set-up, watchdog and BLE server)."""
        self._worker = threading.Thread(target=self.background_worker, name="ExogloveWorker", daemon=True)
        self._worker.start()

    def background_worker(self):
        """Runs all blocking operations: ODrive setup, watchdog, and BLE server."""
        self.calibrating.set()
        try:
            self.update_status("Searching for ODrive board...")
            self.my_drive = odrive.find_any()
            self.configure_odrive(self.my_drive)
            self.update_status("ODrive connected & calibrated")
        except Exception as e:
            self.update_status(f"Error ODrive: {e}")
            return
        finally:
            self.calibrating.clear()
            if self.my_drive is not None:
                self._emit({'calibration_done': True})  # swap available

        # Start the watchdog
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

    def configure_odrive(self, my_drive):
        """Loads config, calibrates, and sets up both roles sequentially on their mapped motors."""
        with open(ODRIVE_CONFIG_PATH, "r") as json_file:
            config = json.load(json_file)

        my_drive.config.dc_max_negative_current = -2.0
        my_drive.config.enable_brake_resistor = False

        for role in ROLES:
            self.configure_role(my_drive, config, role)

    def configure_role(self, my_drive, config, role):
        """Applies the role config (motor/encoder/controller) to its mapped axis and runs the
        full calibration sequence. The role keeps its config even when its motor is swapped."""
        label = self.role_label(role)
        try:
            self.update_motor_status(role, "INITIALIZING")
            axis = getattr(my_drive, f"axis{self.physical_axis(role)}")
            role_cfg = config[ROLE_CONFIG_KEY[role]]

            # Apply motor config
            for key, value in role_cfg["motor"]["config"].items():
                setattr(axis.motor.config, key, value)

            # Apply encoder config
            for key, value in role_cfg["encoder"]["config"].items():
                setattr(axis.encoder.config, key, value)
            axis.encoder.config.pre_calibrated = True

            # Apply controller config
            ctrl_cfg = role_cfg["controller"]["config"]
            axis.controller.config.pos_gain = ctrl_cfg["kp"]
            axis.controller.config.vel_gain = ctrl_cfg["kv"]
            axis.controller.config.vel_integrator_gain = ctrl_cfg["ki"]
            axis.controller.config.vel_limit = ctrl_cfg["vel_limit"]
            axis.controller.config.control_mode = ctrl_cfg["control_mode"]
            axis.controller.config.input_mode = ctrl_cfg["input_mode"]
            if ctrl_cfg["control_mode"] == 2:  # Velocity control mode
                axis.controller.config.vel_ramp_rate = ctrl_cfg["vel_ramp_rate"]

            # Full calibration sequence
            self.update_status(f"Calibrating {label}...")
            self.update_motor_status(role, "CALIBRATING")
            axis.requested_state = AXIS_STATE_FULL_CALIBRATION_SEQUENCE
            time.sleep(CALIB_TIME)

            if axis.motor.error != 0 or axis.encoder.error != 0 or axis.controller.error != 0:
                raise RuntimeError(f"{label} calibration error! Motor: {axis.motor.error}, Encoder: {axis.encoder.error}, Controller: {axis.controller.error}")

            axis.requested_state = AXIS_STATE_CLOSED_LOOP_CONTROL
            # Attach the motor to the role only once it is calibrated and in closed loop
            if role == ROLE_WRIST:
                self.m1 = axis
            else:
                self.m2 = axis
            self.update_motor_status(role, "OK")
            self.update_status(f"{label} calibrated successfully")

        except Exception as e:
            self.update_motor_status(role, "ERROR")
            self.update_status(f"Error {label}: {e}")

    # ---------------------------------------------------------------------
    # Motor swap (role <-> physical motor)
    # ---------------------------------------------------------------------
    def request_motor_swap(self):
        """Exchanges the motors and re-runs the full calibration sequence in background.
        Returns True if the swap was started, False (with a status message) otherwise."""
        with self._swap_request_lock:  # two front-ends may click at the same time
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
        try:
            self.stop_and_idle_motors()
            self.motors_swapped = not self.motors_swapped
            self._emit({'mapping_changed': True})
            try:
                self.my_drive.clear_errors()  # previous errors would block the new calibration
            except Exception as e:
                print(f"Could not clear ODrive errors: {e}")
            self.configure_odrive(self.my_drive)
            self.update_status(
                f"Motors swapped -> {self.role_label(ROLE_WRIST)}, {self.role_label(ROLE_HAND)}"
            )
        except Exception as e:
            self.update_status(f"Error swapping motors: {e}")
        finally:
            self.calibrating.clear()
            self._emit({'calibration_done': True})

    def stop_and_idle_motors(self):
        """Detaches both roles from their motors, zeroes the commands and sets both axes IDLE."""
        self.m1 = None  # rx_handler / watchdog stop commanding the motors from now on
        self.m2 = None
        for axis_idx in (0, 1):
            try:
                axis = getattr(self.my_drive, f"axis{axis_idx}")
                axis.controller.input_vel = 0.0
                axis.requested_state = AXIS_STATE_IDLE
            except Exception as e:
                print(f"Could not set M{axis_idx} to idle: {e}")
        time.sleep(IDLE_SETTLE_TIME)

    # ---------------------------------------------------------------------
    # BLE commands and watchdog
    # ---------------------------------------------------------------------
    def rx_handler(self, value, options):
        """Callback for BLE messages. Runs in the BLE thread."""
        msg = bytes(value).decode("utf-8").strip()

        new_vel = {ROLE_WRIST: 0.0, ROLE_HAND: 0.0}
        command = BLE_COMMANDS.get(msg)
        if command:
            role, direction, name = command
            new_vel[role] = direction * self.get_setpoint(role)
            print(f'>>> {name} cmd sent! (vel = {new_vel[role]:.2f})')
        else:
            print('>>> Motor stopped!')

        m1, m2 = self.m1, self.m2  # snapshot: a motor swap may detach them concurrently
        if m1 and self.last_msg != msg:
            m1.controller.input_vel = new_vel[ROLE_WRIST]

        if m2 and self.last_msg != msg:
            m2.controller.input_vel = new_vel[ROLE_HAND]

        self.last_msg = msg
        self.last_msg_time = time.time()

    def watchdog_task(self):
        """Background task to stop the motors if no BLE messages are received."""
        while not self.shutdown_event.is_set():
            if self.last_msg_time is not None:
                elapsed = time.time() - self.last_msg_time
                if elapsed > WATCHDOG_THRES:
                    m1, m2 = self.m1, self.m2  # snapshot: a motor swap may detach them concurrently
                    if m1 and m1.controller.input_vel != 0.0:
                        m1.controller.input_vel = 0.0
                        print(f"⏱️ WATCHDOG activated -> {self.role_label(ROLE_WRIST)} stopped")
                    if m2 and m2.controller.input_vel != 0.0:
                        m2.controller.input_vel = 0.0
                        print(f"⏱️ WATCHDOG activated -> {self.role_label(ROLE_HAND)} stopped")
                    self.last_msg_time = None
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
        if self.my_drive is not None:
            axes = [getattr(self.my_drive, "axis0", None), getattr(self.my_drive, "axis1", None)]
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
        if self.relay is not None:
            try:
                self.relay.set(False)  # turn off power
            except Exception as e:
                print(f"Could not turn off the relay: {e}")
