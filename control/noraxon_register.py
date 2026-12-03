"""
Noraxon EMG register for the Exoglove slave interface.

Python port of the EMG path of the NEURO-TEX C# gateway
(NoraxonGateway.FetchAsync -> NoraxonScalarBatchExtractor ->
NoraxonSessionRecorder.WriteEmgBatchAsync): the Noraxon MR4 stream is polled
over HTTP in a dedicated thread and every EMG sample is stored as an
'emg_raw_batch' (schema v3) NDJSON record, one independent JSON object per line.

Cloud upload of the saved sessions lives in supabase_trigger.py.
See NoraxonRegister.md for the full documentation.
"""
import json
import re
import threading
import time
from datetime import datetime, timezone
from decimal import Decimal, ROUND_HALF_UP
from pathlib import Path

import requests

# --- Noraxon stream configuration (must match the active MR4 measurement) ---
NORAXON_DEFAULT_IP = "127.0.0.1"
NORAXON_DEFAULT_PORT = 9220
NORAXON_SAMPLES_PATH = "/samples"
EMG_FREQUENCY_HZ = 2000.0
EMG_UNITS = "uV"  # Noraxon delivers microvolts
CHANNELS_PER_SENSOR = 10  # relative channel 0 = EMG, 1..9 = IMU axes
EMG_SENSORS = {  # sensorIndex -> location (physicalSensorId = sensorIndex + 1)
    0: "EDC",  # extensor digitorum: finger extension (opening), dorsal forearm
    1: "FDS",  # flexor digitorum superficialis: finger flexion (closing), palmar forearm
}
ARM_SIDE = "RT"  # Exoglove prototype is for the right hand

EMG_RAW_SCHEMA_VERSION = 3
MAX_EMG_SAMPLES_PER_RECORD = 4000
POLL_INTERVAL = 0.02  # secs
ERROR_RETRY_INTERVAL = 0.5  # secs
HTTP_TIMEOUT = 2.0  # secs
FLUSH_INTERVAL = 1.0  # secs

NDJSON_DIR = Path(__file__).resolve().parent / "ndjson"
PART_SUFFIX = ".part"  # session file while recording; renamed to .ndjson when finished


def sample_index_to_us(source_sample_index, frequency_hz=EMG_FREQUENCY_HZ):
    """Canonical source clock (NoraxonSampleClock.ToMicroseconds): sample index -> microseconds."""
    microseconds = Decimal(source_sample_index) * 1_000_000 / Decimal(repr(frequency_hz))
    return int(microseconds.quantize(Decimal(1), rounding=ROUND_HALF_UP))


def _sanitize_file_name(value):
    """Replaces characters that are not valid in a file name."""
    value = re.sub(r'[<>:"/\\|?*\x00-\x1f]', "_", value or "").strip()
    return value or "session"


def _is_int(value):
    """True for JSON integers (bool is excluded although it subclasses int)."""
    return isinstance(value, int) and not isinstance(value, bool)


class NoraxonRegister:
    """
    Records the Noraxon EMG channels between start() and stop().

    Polling, parsing and file writing run in a dedicated thread ("NoraxonRegister"),
    so the caller (Tkinter, BLE, watchdog...) is never blocked by the HTTP stream.
    While recording, records are streamed to ndjson/<sessionId>.ndjson.part so
    memory stays bounded at 2 kHz; stop() closes the file and renames it to
    ndjson/<sessionId>.ndjson.
    """

    def __init__(self, ip=NORAXON_DEFAULT_IP, port=NORAXON_DEFAULT_PORT, status_callback=None,
                 output_dir=NDJSON_DIR, emg_sensors=None, side=ARM_SIDE):
        self.ip = ip
        self.port = int(port)
        self.url = f"http://{ip}:{self.port}{NORAXON_SAMPLES_PATH}"
        self.output_dir = Path(output_dir)
        self.emg_sensors = dict(EMG_SENSORS if emg_sensors is None else emg_sensors)
        self.side = side
        self.status_callback = status_callback or print

        self.session_id = None
        self.batch_records = 0
        self.emg_samples = 0

        self._lock = threading.Lock()  # serialises start()/stop() from different threads
        self._stop_event = threading.Event()
        self._thread = None
        self._file = None
        self._part_path = None
        self._last_source_index = {}  # sensorIndex -> last stored source sample index

    @property
    def is_recording(self):
        return self._thread is not None

    def start(self, session_name="exoglove"):
        """Opens a new session file and starts polling Noraxon in its own thread. Non-blocking."""
        with self._lock:
            if self.is_recording:
                raise RuntimeError("EMG recording already in progress")

            started_utc = datetime.now(timezone.utc)
            self.session_id = (f"{started_utc:%Y-%m-%d_%H-%M-%S}-{started_utc.microsecond // 1000:03d}"
                               f"_{_sanitize_file_name(session_name)}")
            self.output_dir.mkdir(parents=True, exist_ok=True)
            self._part_path = self.output_dir / f"{self.session_id}.ndjson{PART_SUFFIX}"
            self._file = open(self._part_path, "x", encoding="utf-8")

            self.batch_records = 0
            self.emg_samples = 0
            self._last_source_index = {}
            self._stop_event.clear()
            self._thread = threading.Thread(target=self._poll_loop, name="NoraxonRegister", daemon=True)
            self._thread.start()
        self.status_callback(f"EMG recording started ({self.session_id}) from {self.url}")
        return self.session_id

    def stop(self):
        """
        Stops polling and saves the session as ndjson/<sessionId>.ndjson. Returns its path,
        or None if nothing was recorded. Waits for the recording thread (up to HTTP_TIMEOUT),
        so GUIs should call it from a worker thread.
        """
        with self._lock:
            if not self.is_recording:
                return None

            self._stop_event.set()
            self._thread.join()
            self._thread = None
            self._file.close()
            self._file = None

            if self.batch_records == 0:
                self._part_path.unlink()
                self.status_callback("EMG recording finished: no EMG data received, nothing saved")
                return None

            final_path = self._part_path.with_suffix("")  # drops PART_SUFFIX
            self._part_path.rename(final_path)
        self.status_callback(f"EMG recording saved: {final_path.name} "
                             f"({self.batch_records} batches, {self.emg_samples} samples)")
        return final_path

    def _poll_loop(self):
        """Polls the Noraxon HTTP stream until stop() is requested. Runs in the recording thread."""
        http = requests.Session()
        receiving = None
        last_flush = time.monotonic()
        try:
            while not self._stop_event.is_set():
                try:
                    channels = self._fetch(http)
                except (requests.RequestException, ValueError) as e:
                    if receiving is not False:
                        self.status_callback(f"WARNING: Noraxon not reachable at {self.url} ({e})")
                        receiving = False
                    self._stop_event.wait(ERROR_RETRY_INTERVAL)
                    continue

                if receiving is not True:
                    self.status_callback(f"Recording Noraxon EMG ({self.session_id})")
                    receiving = True

                receipt_timestamp_us = time.time_ns() // 1000
                self._process_channels(channels, receipt_timestamp_us)

                if time.monotonic() - last_flush >= FLUSH_INTERVAL:
                    self._file.flush()
                    last_flush = time.monotonic()

                self._stop_event.wait(POLL_INTERVAL)
        except OSError as e:
            self.status_callback(f"Error EMG recording stopped writing: {e}")
        finally:
            http.close()

    def _fetch(self, http):
        """Fetches one batch of Noraxon data: {"channels": [{"index", "sampleindex", "samples"}]}."""
        response = http.get(self.url, timeout=HTTP_TIMEOUT)
        response.raise_for_status()
        payload = response.json()
        if not isinstance(payload, dict):
            raise ValueError("unexpected Noraxon payload: expected a JSON object")
        channels = payload.get("channels") or []
        if not isinstance(channels, list):
            raise ValueError("unexpected Noraxon payload: 'channels' is not a list")
        return channels

    def _process_channels(self, channels, receipt_timestamp_us):
        """Keeps only the EMG channels of the configured sensors and writes them as batches."""
        for channel in channels:
            if not isinstance(channel, dict):
                continue
            samples = channel.get("samples")
            channel_index = channel.get("index")
            first_index = channel.get("sampleindex", 0)
            if (not samples or not isinstance(samples, list)
                    or not _is_int(channel_index) or not _is_int(first_index)):
                continue  # malformed or empty channel

            sensor_index, relative_index = divmod(channel_index, CHANNELS_PER_SENSOR)
            if relative_index != 0 or sensor_index not in self.emg_sensors:
                continue

            # Drop samples already stored (overlapping fragments), as NoraxonScalarBatchExtractor
            last_stored = self._last_source_index.get(sensor_index)
            if last_stored is not None and first_index <= last_stored:
                skip = last_stored - first_index + 1
                if skip >= len(samples):
                    continue
                samples = samples[skip:]
                first_index += skip
            self._last_source_index[sensor_index] = first_index + len(samples) - 1

            for offset in range(0, len(samples), MAX_EMG_SAMPLES_PER_RECORD):
                chunk = samples[offset:offset + MAX_EMG_SAMPLES_PER_RECORD]
                record = self._build_emg_record(sensor_index, first_index + offset, chunk,
                                                receipt_timestamp_us)
                self._file.write(json.dumps(record, separators=(",", ":")) + "\n")
                self.batch_records += 1
                self.emg_samples += len(chunk)

    def _build_emg_record(self, sensor_index, first_source_sample_index, samples, receipt_timestamp_us):
        """Builds one 'emg_raw_batch' v3 record (same template as NoraxonSessionRecorder)."""
        last_source_sample_index = first_source_sample_index + len(samples) - 1
        return {
            "schemaVersion": EMG_RAW_SCHEMA_VERSION,
            "recordType": "emg_raw_batch",
            "sessionId": self.session_id,
            "sensorIndex": sensor_index,
            "physicalSensorId": sensor_index + 1,
            "side": self.side,
            "location": self.emg_sensors[sensor_index],
            "firstSourceSampleIndex": first_source_sample_index,
            "lastSourceSampleIndex": last_source_sample_index,
            "firstSampleTimeUs": sample_index_to_us(first_source_sample_index),
            "lastSampleTimeUs": sample_index_to_us(last_source_sample_index),
            "receiptTimestampUnixUs": receipt_timestamp_us,
            "sampleFrequencyHz": EMG_FREQUENCY_HZ,
            "sampleCount": len(samples),
            "units": EMG_UNITS,
            "calibration": None,  # MVC windows are not handled by this register
            "samples": samples,
        }
