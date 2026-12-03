"""
Shared fixtures for the NoraxonRegister tests.

FakeNoraxon is a local HTTP server that imitates the Noraxon MR4 stream
(GET /samples -> {"channels": [...]}), so the register can be tested end to
end without the real hardware. Run from the repository root with:

    conda activate exoglove
    pip install -r control/tests/requirements.txt
    python -m pytest control/tests

If ROS is sourced in the shell, its PYTHONPATH makes pytest load the ROS
launch_testing plugin, which fails on import. Disable plugin autoload then:

    PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest control/tests
"""
import json
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # control/

import noraxon_register as nr  # noqa: E402

NUM_SENSORS = 5  # the stream carries more sensors than the register records


def wait_until(predicate, timeout=3.0, interval=0.01):
    """Polls predicate() until it is truthy or timeout expires. Returns its last value."""
    deadline = time.monotonic() + timeout
    while True:
        result = predicate()
        if result or time.monotonic() >= deadline:
            return result
        time.sleep(interval)


def read_ndjson(path):
    """Parses an NDJSON file into a list of dicts (fails on any invalid line)."""
    with open(path, encoding="utf-8") as f:
        return [json.loads(line) for line in f if line.strip()]


def make_channels(first_index, count, sensors=range(NUM_SENSORS), imu_samples=4):
    """
    Builds a Noraxon payload: for every sensor, its EMG channel (values equal to the
    source sample index, so data can be checked) plus its 9 IMU channels.
    """
    channels = []
    for sensor in sensors:
        channels.append({
            "index": sensor * nr.CHANNELS_PER_SENSOR,
            "sampleindex": first_index,
            "samples": [float(first_index + k) for k in range(count)],
        })
        for axis in range(1, nr.CHANNELS_PER_SENSOR):
            channels.append({
                "index": sensor * nr.CHANNELS_PER_SENSOR + axis,
                "sampleindex": first_index // 10,
                "samples": [-999.0] * imu_samples,
            })
    return {"channels": channels}


class StreamGenerator:
    """
    Default MR4 behaviour: each request returns `new` fresh samples per sensor and
    re-sends the last `overlap` ones, as the real buffer does.
    """

    def __init__(self, new=40, overlap=10, start=0):
        self.new = new
        self.overlap = overlap
        self.cursor = start

    def __call__(self, request_number):
        first = max(0, self.cursor - self.overlap)
        count = self.cursor + self.new - first
        self.cursor += self.new
        return 200, json.dumps(make_channels(first, count)).encode()


class FakeNoraxon:
    """
    Local HTTP server imitating Noraxon MR4. `responder(request_number)` returns
    (status_code, body_bytes); it can be swapped at any time from a test. A
    responder may also return None to sleep `delay` seconds before answering.
    """

    def __init__(self):
        self.responder = StreamGenerator()
        self.requests = 0
        self.delay = 0.0
        self._lock = threading.Lock()
        fake = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_GET(self):
                with fake._lock:
                    fake.requests += 1
                    number = fake.requests
                    responder = fake.responder
                    delay = fake.delay
                if delay:
                    time.sleep(delay)
                status, body = responder(number)
                try:
                    self.send_response(status)
                    self.send_header("Content-Type", "application/json")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                except (BrokenPipeError, ConnectionResetError):
                    pass  # client gave up (e.g. timeout test)

        self.server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.server.daemon_threads = True
        self.ip, self.port = self.server.server_address
        self._thread = threading.Thread(target=self.server.serve_forever, kwargs={"poll_interval": 0.02},
                                        daemon=True)
        self._thread.start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()


class StatusRecorder:
    """Thread-safe status_callback that keeps every message."""

    def __init__(self):
        self.messages = []
        self._lock = threading.Lock()

    def __call__(self, message):
        with self._lock:
            self.messages.append(message)

    def count(self, text):
        with self._lock:
            return sum(text in m for m in self.messages)

    def wait_for(self, text, timeout=3.0):
        return wait_until(lambda: self.count(text) > 0, timeout)


@pytest.fixture(autouse=True)
def fast_timing(monkeypatch):
    """Shortens the polling intervals so the suite runs in a few seconds."""
    monkeypatch.setattr(nr, "POLL_INTERVAL", 0.005)
    monkeypatch.setattr(nr, "ERROR_RETRY_INTERVAL", 0.05)
    monkeypatch.setattr(nr, "FLUSH_INTERVAL", 0.05)


@pytest.fixture
def noraxon():
    server = FakeNoraxon()
    yield server
    server.close()


@pytest.fixture
def status():
    return StatusRecorder()


@pytest.fixture
def make_register(tmp_path, status):
    """Factory for registers writing into tmp_path; stops any still recording at teardown."""
    created = []

    def factory(ip="127.0.0.1", port=nr.NORAXON_DEFAULT_PORT, **kwargs):
        kwargs.setdefault("output_dir", tmp_path)
        kwargs.setdefault("status_callback", status)
        register = nr.NoraxonRegister(ip, port, **kwargs)
        created.append(register)
        return register

    yield factory
    for register in created:
        if register.is_recording:
            register.stop()


@pytest.fixture
def closed_port():
    """A local port with nothing listening on it."""
    server = ThreadingHTTPServer(("127.0.0.1", 0), BaseHTTPRequestHandler)
    port = server.server_address[1]
    server.server_close()
    return port
