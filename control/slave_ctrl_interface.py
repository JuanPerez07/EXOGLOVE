import time
import json
import argparse
import threading
import queue
import tkinter as tk
from tkinter import ttk

import odrive
from odrive.enums import *
from bluezero import peripheral, adapter, device
from relay_ctrl import RelayControl # to supply power to the ODrive board
from noraxon_register import NoraxonRegister, NORAXON_DEFAULT_IP, NORAXON_DEFAULT_PORT # EMG recording
from supabase_trigger import SupabaseIngest # cloud ingestion of the saved EMG sessions
# --- Configuration Constants ---
MASTER_NAME = 'NanoESP32_BLE'
UART_SERVICE_UUID = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
RX_CHAR_UUID = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
TX_CHAR_UUID = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

CALIB_TIME = 32 # secs
FREQ = 0.25  # secs
WATCHDOG_THRES = FREQ + 0.5

INTERFACE_SIZE = "1600x1000"
SP_BAR_LENGTH = 800
SCALE = 0.40
# --- NEW: Global variable for font sizes ---
FONT_SIZE = {
    "status": 12, #*SCALE),
    "title": 25, #*SCALE),
    "sp_value": 15
}

# Motor status constants
MOTOR_STATUS = {
    "INITIALIZING": "yellow",
    "CALIBRATING": "yellow",
    "ERROR": "red",
    "OK": "green"
}

# Control roles. Each role keeps its own config block (odrive_config.json), setpoint
# slider and BLE commands; only the physical motor (M0 = axis0, M1 = axis1) it runs on
# can be swapped from the GUI. By default the wrist role runs on M0 and the hand on M1.
ROLE_WRIST = 0
ROLE_HAND = 1
ROLE_NAME = {ROLE_WRIST: "Wrist", ROLE_HAND: "Hand"}
ROLE_CONFIG_KEY = {ROLE_WRIST: "axis0", ROLE_HAND: "axis1"}
# -----------------------------------------------------------------------------
# Main Application Class
# -----------------------------------------------------------------------------
class ExogloveApp:
    def __init__(self, root, noraxon_ip=NORAXON_DEFAULT_IP, noraxon_port=NORAXON_DEFAULT_PORT):
        self.root = root
        self.root.title("Exoglove ODrive Controller")
        self.root.geometry(INTERFACE_SIZE)
        
        # --- Threading and Communication (Initialize FIRST) ---
        self.shutdown_event = threading.Event()
        self.message_queue = queue.Queue() # For communication from background thread to GUI
        
        # --- Relay control obj ---
        try:
            self.relay = RelayControl()
        except Exception as e:
            print(f"Relay not working due to exception {e}")
            self.update_gui_status("WARNING: RELAY not avalaible -> power supply may be off")
            self.relay = None
        # --- Shared State Variables ---
        self.m1 = None  # ODrive axis running the wrist role (axis0 by default)
        self.m2 = None  # ODrive axis running the hand role (axis1 by default)
        self.my_drive = None

        # --- Motor swap (role <-> physical motor mapping) ---
        self.motors_swapped = False  # False: Wrist->M0, Hand->M1 | True: Wrist->M1, Hand->M0
        self.calibrating = threading.Event()  # set while a calibration sequence is running

        self.last_msg = None
        self.last_msg_time = time.time()
        
        # Dynamic setpoints for each motor
        self.dynamic_setpoint_axis0 = tk.DoubleVar(value=15.0)  # Wrist actuation
        self.dynamic_setpoint_axis1 = tk.DoubleVar(value=1.0)   # Hand actuation
        self.setpoint_lock = threading.Lock()  # Lock for thread-safe access to setpoints
        
        # Motor status indicators
        self.axis0_status = "INITIALIZING"
        self.axis1_status = "INITIALIZING"
        self.axis0_indicator = None
        self.axis1_indicator = None

        # --- Noraxon EMG register & cloud ingestion ---
        self.emg_register = NoraxonRegister(noraxon_ip, noraxon_port, status_callback=self.update_gui_status)
        self.cloud_ingest = SupabaseIngest(status_callback=self.update_gui_status)

        # --- Build the GUI ---
        self._build_gui()

        # --- Start background tasks ---
        self.background_thread = threading.Thread(target=self.background_worker)
        self.background_thread.daemon = True
        self.background_thread.start()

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
        self.indicator_label_axis0 = ttk.Label(indicators_frame, text=self._role_label(ROLE_WRIST) + ":", font=("Arial", 10))
        self.indicator_label_axis0.pack(side=tk.LEFT, padx=5)
        self.axis0_indicator = tk.Canvas(indicators_frame, width=30, height=30, bg="gray", highlightthickness=0)
        self.axis0_indicator.pack(side=tk.LEFT, padx=5)
        self.axis0_indicator.create_oval(5, 5, 25, 25, fill=MOTOR_STATUS["INITIALIZING"], outline="black", width=2)

        # Hand role indicator
        self.indicator_label_axis1 = ttk.Label(indicators_frame, text=self._role_label(ROLE_HAND) + ":", font=("Arial", 10))
        self.indicator_label_axis1.pack(side=tk.LEFT, padx=20)
        self.axis1_indicator = tk.Canvas(indicators_frame, width=30, height=30, bg="gray", highlightthickness=0)
        self.axis1_indicator.pack(side=tk.LEFT, padx=5)
        self.axis1_indicator.create_oval(5, 5, 25, 25, fill=MOTOR_STATUS["INITIALIZING"], outline="black", width=2)

        # Motor swap: exchanges which physical motor runs each role (re-runs the full calibration)
        self.swap_button = ttk.Button(indicators_frame, text="Swap motors (M0 <-> M1)", command=self.request_motor_swap, state=tk.DISABLED)
        self.swap_button.pack(side=tk.LEFT, padx=(40, 5))

        # ========== Wrist role Setpoint Slider ==========
        self.title_label_axis0 = ttk.Label(main_frame, text=self._slider_title(ROLE_WRIST), font=("Arial", FONT_SIZE["title"]))
        self.title_label_axis0.pack(pady=(20, 0))
        slider_axis0 = ttk.Scale(
            main_frame,
            from_=0.0,
            to=20,
            orient="horizontal",
            length=SP_BAR_LENGTH,
            variable=self.dynamic_setpoint_axis0,
            command=self.update_setpoint_label_axis0
        )
        slider_axis0.pack(pady=10)

        # Setpoint Value Label for Axis0
        self.value_label_axis0 = ttk.Label(main_frame, text=f"Current value = {self.dynamic_setpoint_axis0.get():.2f}", font=("Arial", FONT_SIZE["sp_value"]))
        self.value_label_axis0.pack(pady=5)

        # ========== Hand role Setpoint Slider ==========
        self.title_label_axis1 = ttk.Label(main_frame, text=self._slider_title(ROLE_HAND), font=("Arial", FONT_SIZE["title"]))
        self.title_label_axis1.pack(pady=(20, 0))
        slider_axis1 = ttk.Scale(
            main_frame,
            from_=0.0,
            to=5,
            orient="horizontal",
            length=SP_BAR_LENGTH,
            variable=self.dynamic_setpoint_axis1,
            command=self.update_setpoint_label_axis1
        )
        slider_axis1.pack(pady=10)

        # Setpoint Value Label for Axis1
        self.value_label_axis1 = ttk.Label(main_frame, text=f"Current value = {self.dynamic_setpoint_axis1.get():.2f}", font=("Arial", FONT_SIZE["sp_value"]))
        self.value_label_axis1.pack(pady=5)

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
    # Motor swap (role <-> physical motor)
    # ---------------------------------------------------------------------
    def physical_axis(self, role):
        """Returns the ODrive axis index (0 = M0, 1 = M1) currently running the given role."""
        return 1 - role if self.motors_swapped else role

    def _role_label(self, role):
        return f"{ROLE_NAME[role]} (M{self.physical_axis(role)})"

    def _slider_title(self, role):
        if role == ROLE_WRIST:
            return f"{self._role_label(role)} - Dynamic velocity setpoint {{0 - 20}} rev/s:"
        return f"{self._role_label(role)} - Dynamic position setpoint {{0 - 5}} rev:"

    def refresh_role_labels(self):
        """Updates every GUI label that shows the role -> motor mapping (GUI thread only)."""
        self.indicator_label_axis0.config(text=self._role_label(ROLE_WRIST) + ":")
        self.indicator_label_axis1.config(text=self._role_label(ROLE_HAND) + ":")
        self.title_label_axis0.config(text=self._slider_title(ROLE_WRIST))
        self.title_label_axis1.config(text=self._slider_title(ROLE_HAND))

    def request_motor_swap(self):
        """Swap button callback: exchanges the motors and re-runs the full calibration sequence."""
        if self.my_drive is None:
            self.update_gui_status("Motor swap not available: ODrive not connected")
            return
        if self.calibrating.is_set():
            self.update_gui_status("Motor swap not available: calibration in progress")
            return
        self.calibrating.set()
        self.swap_button.config(state=tk.DISABLED)
        threading.Thread(target=self.motor_swap_task, name="MotorSwap", daemon=True).start()

    def motor_swap_task(self):
        """Background task: stops both motors, swaps the mapping and recalibrates from scratch."""
        try:
            self.stop_and_idle_motors()
            self.motors_swapped = not self.motors_swapped
            self.message_queue.put({'mapping_changed': True})
            try:
                self.my_drive.clear_errors()  # previous errors would block the new calibration
            except Exception as e:
                print(f"Could not clear ODrive errors: {e}")
            self.configure_odrive(self.my_drive)
            self.update_gui_status(
                f"Motors swapped -> {self._role_label(ROLE_WRIST)}, {self._role_label(ROLE_HAND)}"
            )
        except Exception as e:
            self.update_gui_status(f"Error swapping motors: {e}")
        finally:
            self.calibrating.clear()
            self.message_queue.put({'calibration_done': True})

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
        time.sleep(0.5)

    def start_emg_recording(self):
        """Starts storing the Noraxon EMG stream into a new NDJSON session."""
        try:
            self.emg_register.start()
        except Exception as e:
            self.update_gui_status(f"Error EMG recording: {e}")
            return
        self.start_emg_button.config(state=tk.DISABLED)
        self.stop_emg_button.config(state=tk.NORMAL)

    def stop_emg_recording(self):
        """Finishes the EMG recording without blocking the GUI while the recording thread ends."""
        self.stop_emg_button.config(state=tk.DISABLED)
        threading.Thread(target=self.emg_stop_task, name="NoraxonStop", daemon=True).start()

    def emg_stop_task(self):
        """Background task: waits for the recording thread and saves the session under ndjson/."""
        try:
            self.emg_register.stop()
        except Exception as e:
            self.update_gui_status(f"Error saving EMG recording: {e}")
        finally:
            self.message_queue.put({'emg_stopped': True})

    def start_cloud_ingest(self):
        """Uploads every saved NDJSON session to Supabase without blocking the GUI."""
        self.ingest_button.config(state=tk.DISABLED)
        threading.Thread(target=self.cloud_ingest_task, name="CloudIngest", daemon=True).start()

    def cloud_ingest_task(self):
        """Background task for the cloud ingestion."""
        try:
            self.cloud_ingest.ingest_all()
        except Exception as e:
            self.update_gui_status(f"Error cloud ingest: {e}")
        finally:
            self.message_queue.put({'ingest_done': True})

    def update_setpoint_label_axis0(self, val):
        """Updates the text label for axis0 slider."""
        with self.setpoint_lock:
            current_value = self.dynamic_setpoint_axis0.get()
        self.value_label_axis0.config(text=f"Current value = {current_value:.2f}")
    
    def update_setpoint_label_axis1(self, val):
        """Updates the text label for axis1 slider."""
        with self.setpoint_lock:
            current_value = self.dynamic_setpoint_axis1.get()
        self.value_label_axis1.config(text=f"Current value = {current_value:.2f}")
    
    def update_motor_indicator(self, axis_num, status):
        """Updates the motor status indicator color."""
        color = MOTOR_STATUS.get(status, "gray")
        if axis_num == 0:
            self.axis0_status = status
            self.axis0_indicator.delete("all")
            self.axis0_indicator.create_oval(5, 5, 25, 25, fill=color, outline="black", width=2)
        elif axis_num == 1:
            self.axis1_status = status
            self.axis1_indicator.delete("all")
            self.axis1_indicator.create_oval(5, 5, 25, 25, fill=color, outline="black", width=2)

    def process_gui_queue(self):
        """Processes messages from the background thread to update the GUI safely."""
        try:
            message = self.message_queue.get_nowait()
            if 'status' in message:
                self.status_label.config(text=f"Status: {message['status']}")
            if 'axis0_status' in message:
                self.update_motor_indicator(0, message['axis0_status'])
            if 'axis1_status' in message:
                self.update_motor_indicator(1, message['axis1_status'])
            if 'ingest_done' in message:
                self.ingest_button.config(state=tk.NORMAL)
            if 'emg_stopped' in message:
                self.start_emg_button.config(state=tk.NORMAL)
            if 'mapping_changed' in message:
                self.refresh_role_labels()
            if 'calibration_done' in message:
                self.swap_button.config(state=tk.NORMAL)
        except queue.Empty:
            pass
        finally:
            self.root.after(100, self.process_gui_queue)

    def background_worker(self):
        """
        Runs all blocking operations: ODrive setup, watchdog, and BLE server.
        """
        self.calibrating.set()
        try:
            self.update_gui_status("Searching for ODrive board...")
            self.my_drive = odrive.find_any()
            self.configure_odrive(self.my_drive)
            self.update_gui_status("ODrive connected & calibrated")
        except Exception as e:
            self.update_gui_status(f"Error ODrive: {e}")
            return
        finally:
            self.calibrating.clear()
            if self.my_drive is not None:
                self.message_queue.put({'calibration_done': True})  # enables the swap button

        # Start the watchdog
        watchdog_thread = threading.Thread(target=self.watchdog_task, daemon=True)
        watchdog_thread.start()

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
            
            self.update_gui_status("Awaiting master device pairing...")
            ble_device.publish()
        except IndexError:
            self.update_gui_status("Error: No Bluetooth adapter found.")
        except Exception as e:
            self.update_gui_status(f"Error BLE: {e}")

    def update_gui_status(self, text):
        """Helper to send a status update to the GUI thread."""
        self.message_queue.put({'status': text})
    
    def update_motor_status_msg(self, axis_num, status):
        """Helper to send a motor status update to the GUI thread.
        axis_num is the role slot (0 = wrist indicator, 1 = hand indicator), not the physical motor."""
        if axis_num == 0:
            self.message_queue.put({'axis0_status': status})
        elif axis_num == 1:
            self.message_queue.put({'axis1_status': status})

    def configure_odrive(self, my_drive):
        """Loads config, calibrates, and sets up both roles sequentially on their mapped motors."""
        with open("odrive_config.json", "r") as json_file:
            config = json.load(json_file)
        
        my_drive.config.dc_max_negative_current = -2.0
        my_drive.config.enable_brake_resistor = False
        
        for role in (ROLE_WRIST, ROLE_HAND):
            self.configure_role(my_drive, config, role)

    def configure_role(self, my_drive, config, role):
        """Applies the role config (motor/encoder/controller) to its mapped axis and runs the
        full calibration sequence. The role keeps its config even when its motor is swapped."""
        label = self._role_label(role)
        try:
            self.update_motor_status_msg(role, "INITIALIZING")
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
            self.update_gui_status(f"Calibrating {label}...")
            self.update_motor_status_msg(role, "CALIBRATING")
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
            self.update_motor_status_msg(role, "OK")
            self.update_gui_status(f"{label} calibrated successfully")
            
        except Exception as e:
            self.update_motor_status_msg(role, "ERROR")
            self.update_gui_status(f"Error {label}: {e}")

    def rx_handler(self, value, options):
        """Callback for BLE messages. Runs in the BLE thread."""
        msg = value.decode("utf-8").strip()
        #print(f"--> Received: {msg}") # Translated from Spanish

        with self.setpoint_lock:
            setpoint_axis0 = self.dynamic_setpoint_axis0.get()
            setpoint_axis1 = self.dynamic_setpoint_axis1.get()

        new_vel_axis0 = 0.0
        new_vel_axis1 = 0.0
        
        if msg == "0001":
            new_vel_axis0 = setpoint_axis0
            print(f'>>> Supination cmd sent! (vel = {setpoint_axis0:.2f})')
        elif msg == "0010":
            new_vel_axis0 = -setpoint_axis0
            print(f'>>> Pronation cmd sent! (vel = {-setpoint_axis0:.2f})')
        elif msg == "0100":
            new_vel_axis1 = setpoint_axis1
            print(f'>>> Flexion cmd sent! (vel = {setpoint_axis1:.2f})')
        elif msg == "1000":
            new_vel_axis1 = -setpoint_axis1
            print(f'>>> Extension cmd sent! (vel = {-setpoint_axis1:.2f})')
        else:
            print('>>> Motor stopped!')
            new_vel_axis0 = 0.0
            new_vel_axis1 = 0.0

        m1, m2 = self.m1, self.m2  # snapshot: a motor swap may detach them concurrently
        if m1 and self.last_msg != msg:
            m1.controller.input_vel = new_vel_axis0
        
        if m2 and self.last_msg != msg:
            m2.controller.input_vel = new_vel_axis1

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
                        print(f"⏱️ WATCHDOG activated -> {self._role_label(ROLE_WRIST)} stopped")
                    if m2 and m2.controller.input_vel != 0.0:
                        m2.controller.input_vel = 0.0
                        print(f"⏱️ WATCHDOG activated -> {self._role_label(ROLE_HAND)} stopped")
                    self.last_msg_time = None 
            time.sleep(0.1)

    def on_closing(self):
        """Handles graceful shutdown when the window is closed."""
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
                self.emg_register.stop() # keep the EMG session already recorded
            except Exception as e:
                print(f"Could not save EMG recording: {e}")
        if self.relay is not None:
            self.relay.set(False) # turn off power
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
    root.mainloop()
