"""
End-to-end tests of NoraxonRegister against a fake Noraxon MR4 HTTP server:
session lifecycle, dedicated recording thread, network failures, malformed data,
disk errors and concurrent start()/stop() calls.
"""
import json
import re
import threading
import time

import pytest

import noraxon_register as nr
from conftest import StreamGenerator, make_channels, read_ndjson, wait_until

SESSION_ID_RE = re.compile(r"^\d{4}-\d{2}-\d{2}_\d{2}-\d{2}-\d{2}-\d{3}_.+$")


def record_for(register, noraxon, min_requests=5):
    """Starts a session and waits until Noraxon has been polled a few times."""
    register.start("test")
    start_requests = noraxon.requests
    assert wait_until(lambda: noraxon.requests >= start_requests + min_requests), "register not polling"


def assert_contiguous_per_sensor(records):
    by_sensor = {}
    for r in records:
        assert r["sampleCount"] == len(r["samples"]) == \
            r["lastSourceSampleIndex"] - r["firstSourceSampleIndex"] + 1
        by_sensor.setdefault(r["sensorIndex"], []).extend(
            range(r["firstSourceSampleIndex"], r["lastSourceSampleIndex"] + 1))
    for sensor, indices in by_sensor.items():
        assert indices == list(range(indices[0], indices[0] + len(indices))), \
            f"gap or duplicate in sensor {sensor}"
    return by_sensor


# --- session lifecycle --------------------------------------------------------------
def test_full_session_is_saved_as_valid_ndjson(make_register, noraxon, status, tmp_path):
    register = make_register(noraxon.ip, noraxon.port)
    session_id = register.start("P1_C3")
    assert SESSION_ID_RE.match(session_id) and session_id.endswith("_P1_C3")
    assert wait_until(lambda: register.batch_records >= 20)

    assert [p.name for p in tmp_path.iterdir()] == [f"{session_id}.ndjson.part"]
    path = register.stop()

    assert path == tmp_path / f"{session_id}.ndjson"
    assert [p.name for p in tmp_path.iterdir()] == [path.name]  # .part is gone
    records = read_ndjson(path)
    assert len(records) == register.batch_records
    assert sum(r["sampleCount"] for r in records) == register.emg_samples
    assert {r["sessionId"] for r in records} == {session_id}
    by_sensor = assert_contiguous_per_sensor(records)
    assert set(by_sensor) == {0, 1}
    assert {r["location"] for r in records} == {"EDC", "FDS"}
    assert all(r["samples"][0] == float(r["firstSourceSampleIndex"]) for r in records)
    assert not register.is_recording
    assert status.count("EMG recording saved") == 1


def test_receipt_timestamps_are_wall_clock_and_monotonic(make_register, noraxon):
    register = make_register(noraxon.ip, noraxon.port)
    before_us = time.time_ns() // 1000
    record_for(register, noraxon)
    after_us = time.time_ns() // 1000
    path = register.stop()
    for sensor in (0, 1):
        stamps = [r["receiptTimestampUnixUs"] for r in read_ndjson(path) if r["sensorIndex"] == sensor]
        assert stamps == sorted(stamps)
        assert before_us <= stamps[0] and stamps[-1] <= after_us + 1_000_000


def test_session_name_is_sanitized_in_file_name(make_register, noraxon, tmp_path):
    register = make_register(noraxon.ip, noraxon.port)
    session_id = register.start("P1/C3:..\\x")
    assert "/" not in session_id and "\\" not in session_id and ":" not in session_id
    assert wait_until(lambda: register.batch_records > 0)
    path = register.stop()
    assert path.parent == tmp_path


def test_output_dir_is_created_if_missing(make_register, noraxon, tmp_path):
    output_dir = tmp_path / "nested" / "ndjson"
    register = make_register(noraxon.ip, noraxon.port, output_dir=output_dir)
    record_for(register, noraxon)
    assert register.stop().parent == output_dir


def test_stop_without_start_returns_none(make_register):
    assert make_register().stop() is None


def test_start_twice_raises_and_keeps_first_session(make_register, noraxon, tmp_path):
    register = make_register(noraxon.ip, noraxon.port)
    session_id = register.start("first")
    with pytest.raises(RuntimeError):
        register.start("second")
    assert register.session_id == session_id
    assert len(list(tmp_path.iterdir())) == 1
    assert wait_until(lambda: register.batch_records > 0)
    assert register.stop().name == f"{session_id}.ndjson"


def test_consecutive_sessions_are_independent(make_register, noraxon):
    register = make_register(noraxon.ip, noraxon.port)
    record_for(register, noraxon)
    first = register.stop()
    first_records = register.batch_records

    time.sleep(0.002)  # session ids have millisecond resolution
    noraxon.responder = StreamGenerator(start=0)  # MR4 restarted: indices go back to 0
    record_for(register, noraxon)
    second = register.stop()

    assert first != second and first.exists() and second.exists()
    assert register.batch_records == len(read_ndjson(second))  # counters reset
    assert register.batch_records != 0 and first_records == len(read_ndjson(first))
    second_records = read_ndjson(second)
    assert {r["sessionId"] for r in second_records} == {second.name[:-len(".ndjson")]}
    # dedup state was reset: the restarted stream is recorded from index 0 again
    assert min(r["firstSourceSampleIndex"] for r in second_records) == 0


def test_data_is_flushed_to_disk_while_recording(make_register, noraxon, tmp_path):
    register = make_register(noraxon.ip, noraxon.port)
    session_id = register.start()
    part = tmp_path / f"{session_id}.ndjson.part"
    assert wait_until(lambda: part.stat().st_size > 0), "nothing flushed before stop()"
    with open(part, encoding="utf-8") as f:
        complete_lines = f.read().split("\n")[:-1]  # last one may be partial
    assert complete_lines and all(json.loads(line)["recordType"] == "emg_raw_batch"
                                  for line in complete_lines)
    register.stop()


# --- threading ----------------------------------------------------------------------
def test_recording_runs_in_its_own_daemon_thread(make_register, noraxon):
    register = make_register(noraxon.ip, noraxon.port)
    register.start()
    threads = [t for t in threading.enumerate() if t.name == "NoraxonRegister"]
    assert len(threads) == 1
    assert threads[0].daemon and threads[0] is not threading.current_thread()
    register.stop()
    assert not threads[0].is_alive()
    assert not any(t.name == "NoraxonRegister" for t in threading.enumerate())


def test_start_does_not_block_on_a_slow_noraxon(make_register, noraxon):
    noraxon.delay = 1.0
    register = make_register(noraxon.ip, noraxon.port)
    t0 = time.monotonic()
    register.start()
    assert time.monotonic() - t0 < 0.2
    assert register.is_recording


def test_status_callback_is_called_from_the_recording_thread(make_register, noraxon):
    callers = []
    register = make_register(noraxon.ip, noraxon.port,
                             status_callback=lambda m: callers.append(threading.current_thread().name))
    register.start()
    assert wait_until(lambda: "NoraxonRegister" in callers)
    register.stop()
    assert threading.current_thread().name in callers  # "started" is reported by the caller


def test_stop_is_bounded_by_http_timeout_when_noraxon_hangs(make_register, noraxon, monkeypatch):
    monkeypatch.setattr(nr, "HTTP_TIMEOUT", 0.3)
    register = make_register(noraxon.ip, noraxon.port)
    record_for(register, noraxon, min_requests=2)
    noraxon.delay = 5.0  # Noraxon stops answering mid-session
    time.sleep(0.1)
    t0 = time.monotonic()
    path = register.stop()
    assert time.monotonic() - t0 < 1.0
    assert path is not None and read_ndjson(path)


def test_concurrent_stops_save_the_session_exactly_once(make_register, noraxon):
    register = make_register(noraxon.ip, noraxon.port)
    record_for(register, noraxon)
    results, errors = [], []
    barrier = threading.Barrier(5)

    def stopper():
        barrier.wait()
        try:
            results.append(register.stop())
        except Exception as e:  # noqa: BLE001
            errors.append(e)

    threads = [threading.Thread(target=stopper) for _ in range(5)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    assert errors == []
    saved = [r for r in results if r is not None]
    assert len(saved) == 1 and saved[0].exists()


def test_concurrent_starts_open_a_single_session(make_register, noraxon, tmp_path):
    register = make_register(noraxon.ip, noraxon.port)
    started, refused = [], []
    barrier = threading.Barrier(5)

    def starter(i):
        barrier.wait()
        try:
            started.append(register.start(f"s{i}"))
        except RuntimeError:
            refused.append(i)

    threads = [threading.Thread(target=starter, args=(i,)) for i in range(5)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    assert len(started) == 1 and len(refused) == 4
    assert len(list(tmp_path.iterdir())) == 1
    register.stop()


# --- network failures ---------------------------------------------------------------
def test_unreachable_noraxon_warns_once_and_saves_nothing(make_register, closed_port, status, tmp_path):
    register = make_register("127.0.0.1", closed_port)
    register.start()
    time.sleep(0.4)  # several retries
    assert register.is_recording  # keeps trying until the user stops
    assert status.count("WARNING: Noraxon not reachable") == 1
    assert register.stop() is None
    assert list(tmp_path.iterdir()) == []
    assert status.count("no EMG data received") == 1


def test_recovers_when_noraxon_becomes_available(make_register, noraxon, status):
    stream = StreamGenerator()
    noraxon.responder = lambda n: (503, b"busy") if n <= 3 else stream(n)
    register = make_register(noraxon.ip, noraxon.port)
    register.start()
    assert status.wait_for("WARNING: Noraxon not reachable")
    assert status.wait_for("Recording Noraxon EMG")
    assert wait_until(lambda: register.batch_records > 0)
    path = register.stop()
    assert_contiguous_per_sensor(read_ndjson(path))
    assert status.count("WARNING") == 1


def test_warns_once_per_outage_and_reports_each_recovery(make_register, noraxon, status):
    stream = StreamGenerator()
    noraxon.responder = lambda n: (500, b"") if 5 <= n <= 7 or 12 <= n <= 14 else stream(n)
    register = make_register(noraxon.ip, noraxon.port)
    register.start()
    assert wait_until(lambda: noraxon.requests > 18)
    path = register.stop()
    assert status.count("WARNING: Noraxon not reachable") == 2
    assert status.count("Recording Noraxon EMG") == 3  # initial + 2 recoveries
    assert_contiguous_per_sensor(read_ndjson(path))


@pytest.mark.parametrize("body", [
    b"",
    b"not json",
    b'{"channels": [',
    b"[1, 2, 3]",
    b'"text"',
    b"null",
    b'{"channels": {"index": 0}}',
    b'{"channels": "x"}',
    b'{"channels": [null, 5, "x", {"index": "0", "samples": [1]}]}',
    b'{"channels": [{"index": 0, "sampleindex": 0, "samples": "abc"}]}',
])
def test_malformed_responses_do_not_kill_the_recording_thread(make_register, noraxon, body):
    stream = StreamGenerator()
    noraxon.responder = lambda n: (200, body) if n % 2 else stream(n)  # bad, good, bad, good...
    register = make_register(noraxon.ip, noraxon.port)
    register.start()
    assert wait_until(lambda: noraxon.requests >= 10)
    assert register._thread.is_alive()
    path = register.stop()
    records = read_ndjson(path)
    assert records
    assert_contiguous_per_sensor(records)


def test_empty_channel_list_records_nothing(make_register, noraxon):
    noraxon.responder = lambda n: (200, b'{"channels": []}')
    register = make_register(noraxon.ip, noraxon.port)
    record_for(register, noraxon)
    assert register.stop() is None


def test_stream_without_configured_sensors_records_nothing(make_register, noraxon):
    noraxon.responder = lambda n: (200, json.dumps(make_channels(n * 10, 10, sensors=[2, 3])).encode())
    register = make_register(noraxon.ip, noraxon.port)
    record_for(register, noraxon)
    assert register.stop() is None


# --- disk errors ---------------------------------------------------------------------
class FailingFile:
    """Wraps the session file and makes every write fail (e.g. disk full)."""

    def __init__(self, real):
        self.real = real

    def write(self, data):
        raise OSError(28, "No space left on device")

    def flush(self):
        self.real.flush()

    def close(self):
        self.real.close()


def test_disk_error_stops_writing_reports_and_keeps_saved_data(make_register, noraxon, status):
    register = make_register(noraxon.ip, noraxon.port)
    register.start()
    assert wait_until(lambda: register.batch_records > 5)
    register._file = FailingFile(register._file)

    assert status.wait_for("stopped writing")
    assert wait_until(lambda: not register._thread.is_alive())
    path = register.stop()  # must not raise
    assert path is not None
    records = read_ndjson(path)
    assert records and len(records) == register.batch_records
    assert_contiguous_per_sensor(records)
    assert not register.is_recording


def test_existing_session_file_is_never_overwritten(make_register, noraxon, tmp_path, monkeypatch):
    class FixedDatetime:
        @staticmethod
        def now(tz=None):
            from datetime import datetime
            return datetime(2026, 12, 3, 10, 0, 0, 123000, tzinfo=tz)

    monkeypatch.setattr(nr, "datetime", FixedDatetime)
    existing = tmp_path / "2026-12-03_10-00-00-123_dup.ndjson.part"
    existing.write_text("previous data\n")
    register = make_register(noraxon.ip, noraxon.port)
    with pytest.raises(FileExistsError):
        register.start("dup")
    assert existing.read_text() == "previous data\n"
    assert not register.is_recording
