"""
Web supervision interface of the Exoglove (same features as the Tkinter window,
control/slave_ctrl_interface.py), for a Raspberry Pi without monitor.

The control logic is control/exoglove_core.ExogloveController; this module only
serves the page (templates/, static/) and a small JSON API over it.

Run it on the Pi (it listens on localhost only by default):

    cd /path/to/EXOGLOVE
    python frontend/app.py [--noraxon-ip 192.168.1.50]

and open it from the laptop through an SSH tunnel:

    ssh -L 8000:localhost:8000 <user>@rpi5-exoglove.local
    # browser -> http://localhost:8000

The app runs under the user of that SSH session (<user>): it needs the same access
to the ODrive (USB), Bluetooth and GPIO as the Tkinter window. On start it prints
the exact tunnel command for the current user and host.

The API has no authentication and drives the motors: use --host 0.0.0.0 (any
device of the network) only on a trusted network.

API (POST bodies are JSON, Content-Type: application/json):
    GET  /                     page
    GET  /health               {"ok": true, "odrive_connected": ..., "odrive_lost": ..., "calibrating": ...}
    GET  /api/state            whole state (ExogloveController.snapshot())
    POST /api/setpoint         {"role": "wrist"|"hand", "value": float}
    POST /api/swap             exchange the motors (full recalibration)
    POST /api/rearm            re-arm the ODrive: relay power cycle, reconnection, full calibration
    POST /api/command          {"command": "0001"|"0010"|"0100"|"1000"|"0000"} simulate a command of
                               the BLE master (repeat it every MANUAL_REPEAT_MS while held, "0000" on release)
    POST /api/emg/start        start the Noraxon EMG recording
    POST /api/emg/stop         finish and save the EMG recording
    POST /api/ingest           upload the saved sessions to the cloud
Every POST answers {"ok": bool, "state": {...}}; 409 when the action is not possible now.
"""
import argparse
import getpass
import signal
import socket
import sys
from pathlib import Path

CONTROL_DIR = Path(__file__).resolve().parents[1] / "control"
sys.path.insert(0, str(CONTROL_DIR))

from flask import Flask, jsonify, render_template, request  # noqa: E402

import exoglove_core as core  # noqa: E402

DEFAULT_HOST = "127.0.0.1"  # reachable through `ssh -L`, not from the network
DEFAULT_PORT = 8000
STATE_POLL_MS = 500  # refresh period of the page
MANUAL_REPEAT_MS = 200  # resend period of a held command button (< core.WATCHDOG_THRES)

ROLE_BY_KEY = {key: role for role, key in core.ROLE_KEY.items()}


def create_app(controller):
    """Flask application serving the interface of the given ExogloveController."""
    app = Flask(__name__)
    app.config["CONTROLLER"] = controller

    def answer(ok, status=409):
        return jsonify({"ok": ok, "state": controller.snapshot()}), (200 if ok else status)

    @app.before_request
    def require_json_posts():
        # Only JSON bodies: a plain HTML form of another web site cannot trigger actions
        if request.method == "POST" and not request.is_json:
            return jsonify({"ok": False, "error": "Content-Type must be application/json"}), 415

    @app.get("/")
    def index():
        return render_template("index.html", poll_ms=STATE_POLL_MS, repeat_ms=MANUAL_REPEAT_MS)

    @app.get("/health")
    def health():
        return jsonify({
            "ok": True,
            "odrive_connected": controller.my_drive is not None,
            "odrive_lost": controller.odrive_lost.is_set(),
            "calibrating": controller.calibrating.is_set(),
        })

    @app.get("/api/state")
    def state():
        return jsonify(controller.snapshot())

    @app.post("/api/setpoint")
    def setpoint():
        body = request.get_json(silent=True) or {}
        role = ROLE_BY_KEY.get(body.get("role"))
        try:
            value = float(body.get("value"))
        except (TypeError, ValueError):
            value = None
        if role is None or value is None or value != value:  # value != value: NaN
            return jsonify({"ok": False, "error": "expected {\"role\": \"wrist\"|\"hand\", \"value\": number}"}), 400
        controller.set_setpoint(role, value)
        return answer(True)

    @app.post("/api/swap")
    def swap():
        return answer(controller.request_motor_swap())

    @app.post("/api/rearm")
    def rearm():
        return answer(controller.request_rearm())

    @app.post("/api/command")
    def command():
        body = request.get_json(silent=True) or {}
        try:
            ok = controller.send_manual_command(str(body.get("command", "")))
        except ValueError:
            return jsonify({"ok": False, "error": "expected {\"command\": \"0001\"|\"0010\"|\"0100\"|\"1000\"|\"0000\"}"}), 400
        return answer(ok)

    @app.post("/api/emg/start")
    def emg_start():
        return answer(controller.start_emg_recording())

    @app.post("/api/emg/stop")
    def emg_stop():
        return answer(controller.stop_emg_recording())

    @app.post("/api/ingest")
    def ingest():
        return answer(controller.start_cloud_ingest())

    return app


def tunnel_command(port, user=None, host=None):
    """SSH tunnel command for the user running the app on this host (the SSH session user)."""
    user = user or getpass.getuser()
    host = host or socket.gethostname()
    if "." not in host:
        host += ".local"  # mDNS name of the Pi in the local network (e.g. rpi5-exoglove.local)
    return f"ssh -L {port}:localhost:{port} {user}@{host}"


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description="Exoglove web supervision interface")
    parser.add_argument("--host", default=DEFAULT_HOST,
                        help=f"address to listen on (default: {DEFAULT_HOST}, use an SSH tunnel; "
                             "0.0.0.0 exposes the motor control to the whole network)")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT, help=f"HTTP port (default: {DEFAULT_PORT})")
    parser.add_argument("--noraxon-ip", default=core.NORAXON_DEFAULT_IP,
                        help=f"IP of the PC running Noraxon MR4 (default: {core.NORAXON_DEFAULT_IP})")
    parser.add_argument("--noraxon-port", type=int, default=core.NORAXON_DEFAULT_PORT,
                        help=f"Port of the Noraxon MR4 stream (default: {core.NORAXON_DEFAULT_PORT})")
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    controller = core.ExogloveController(args.noraxon_ip, args.noraxon_port)

    def stop(signum, frame):
        # systemd stop / Ctrl+C: motors IDLE, EMG session saved, relay off
        controller.shutdown()
        sys.exit(0)

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)

    controller.start()
    if args.host in ("127.0.0.1", "localhost"):
        print(f"Exoglove web interface on http://localhost:{args.port} (this machine only).\n"
              f"From your laptop: {tunnel_command(args.port)}\n"
              f"and open http://localhost:{args.port}")
    else:
        print(f"WARNING: motor control exposed without authentication on http://{args.host}:{args.port}")
    try:
        create_app(controller).run(host=args.host, port=args.port, threaded=True, use_reloader=False)
    finally:
        controller.shutdown()


if __name__ == "__main__":
    main()
