"""
Unit tests of NoraxonRegister without network or threads: sample clock, file names,
constructor, channel filtering, overlap deduplication, chunking and the
'emg_raw_batch' v3 template.
"""
import io
import json

import pytest

import noraxon_register as nr
from conftest import make_channels

TEMPLATE_FIELDS = [  # NoraxonSessionRecorder.WriteEmgBatchAsync, in order
    "schemaVersion", "recordType", "sessionId", "sensorIndex", "physicalSensorId", "side",
    "location", "firstSourceSampleIndex", "lastSourceSampleIndex", "firstSampleTimeUs",
    "lastSampleTimeUs", "receiptTimestampUnixUs", "sampleFrequencyHz", "sampleCount", "units",
    "calibration", "samples",
]
RECEIPT_US = 1_796_000_000_000_000


@pytest.fixture
def offline(tmp_path):
    """Register with an in-memory session file, to call _process_channels directly."""
    register = nr.NoraxonRegister(output_dir=tmp_path, status_callback=lambda m: None)
    register.session_id = "2026-12-03_10-00-00-000_unit"
    register._file = io.StringIO()
    return register


def records_of(register):
    return [json.loads(line) for line in register._file.getvalue().splitlines()]


def emg(index, sampleindex, samples):
    return {"index": index, "sampleindex": sampleindex, "samples": samples}


# --- sample clock -----------------------------------------------------------------
@pytest.mark.parametrize("index, expected_us", [
    (0, 0),
    (1, 500),
    (3, 1500),
    (2000, 1_000_000),
    (7_200_000, 3_600_000_000),  # one hour at 2 kHz, no float drift
])
def test_sample_index_to_us_at_2khz(index, expected_us):
    assert nr.sample_index_to_us(index) == expected_us


@pytest.mark.parametrize("index, frequency, expected_us", [
    (1, 3.0, 333_333),        # .33 -> down
    (2, 3.0, 666_667),        # .67 -> up
    (1, 2_000_000.0, 1),      # .5  -> away from zero
    (-1, 2_000_000.0, -1),    # -.5 -> away from zero (C# MidpointRounding.AwayFromZero)
    (3, 1926.0, 1558),        # non-integer period
])
def test_sample_index_to_us_rounds_half_away_from_zero(index, frequency, expected_us):
    assert nr.sample_index_to_us(index, frequency) == expected_us


# --- file names -------------------------------------------------------------------
@pytest.mark.parametrize("name, expected", [
    ("P1_C3", "P1_C3"),
    ("P1/C3:test", "P1_C3_test"),
    ('a<b>c"d|e?f*g\\h', "a_b_c_d_e_f_g_h"),
    ("tab\tname", "tab_name"),
    ("  padded  ", "padded"),
    ("", "session"),
    (None, "session"),
])
def test_sanitize_file_name(name, expected):
    assert nr._sanitize_file_name(name) == expected


# --- constructor ------------------------------------------------------------------
def test_constructor_defaults(tmp_path):
    register = nr.NoraxonRegister(output_dir=tmp_path)
    assert register.url == "http://127.0.0.1:9220/samples"
    assert register.emg_sensors == {0: "EDC", 1: "FDS"}
    assert register.side == "RT"
    assert not register.is_recording


def test_constructor_builds_url_from_ip_and_port(tmp_path):
    register = nr.NoraxonRegister("192.168.1.50", "9221", output_dir=tmp_path)
    assert register.port == 9221
    assert register.url == "http://192.168.1.50:9221/samples"


def test_constructor_copies_sensor_map(tmp_path):
    sensors = {0: "EDC"}
    register = nr.NoraxonRegister(output_dir=tmp_path, emg_sensors=sensors)
    sensors[1] = "FDS"
    assert register.emg_sensors == {0: "EDC"}


def test_constructor_rejects_invalid_port(tmp_path):
    with pytest.raises(ValueError):
        nr.NoraxonRegister("127.0.0.1", "not-a-port", output_dir=tmp_path)


# --- channel filtering ------------------------------------------------------------
def test_keeps_only_emg_channels_of_configured_sensors(offline):
    offline._process_channels(make_channels(0, 40)["channels"], RECEIPT_US)
    records = records_of(offline)
    assert {(r["sensorIndex"], r["location"]) for r in records} == {(0, "EDC"), (1, "FDS")}
    assert all(r["samples"] == [float(i) for i in range(40)] for r in records)  # no IMU data


def test_custom_sensor_map_and_side(tmp_path):
    register = nr.NoraxonRegister(output_dir=tmp_path, emg_sensors={4: "BICEPS BR."}, side="LT")
    register.session_id = "s"
    register._file = io.StringIO()
    register._process_channels(make_channels(0, 10)["channels"], RECEIPT_US)
    (record,) = records_of(register)
    assert (record["sensorIndex"], record["physicalSensorId"]) == (4, 5)
    assert (record["location"], record["side"]) == ("BICEPS BR.", "LT")


@pytest.mark.parametrize("channel", [
    None,
    42,
    "channel",
    [],
    {},
    {"index": 0, "sampleindex": 0},                                   # no samples
    {"index": 0, "sampleindex": 0, "samples": []},                    # empty samples
    {"index": 0, "sampleindex": 0, "samples": None},
    {"index": 0, "sampleindex": 0, "samples": "1,2,3"},               # not a list
    {"index": 0, "sampleindex": 0, "samples": {"0": 1.0}},
    {"sampleindex": 0, "samples": [1.0]},                             # no index
    {"index": "0", "sampleindex": 0, "samples": [1.0]},               # index as text
    {"index": 0.0, "sampleindex": 0, "samples": [1.0]},               # index as float
    {"index": True, "sampleindex": 0, "samples": [1.0]},              # bool is not an index
    {"index": None, "sampleindex": 0, "samples": [1.0]},
    {"index": 0, "sampleindex": "10", "samples": [1.0]},              # sampleindex as text
    {"index": 0, "sampleindex": None, "samples": [1.0]},
    {"index": -10, "sampleindex": 0, "samples": [1.0]},               # negative sensor
    {"index": 20, "sampleindex": 0, "samples": [1.0]},                # sensor not configured
    {"index": 1, "sampleindex": 0, "samples": [1.0]},                 # IMU channel
])
def test_malformed_or_ignored_channels_are_skipped_without_error(offline, channel):
    offline._process_channels([channel, emg(10, 0, [1.0, 2.0])], RECEIPT_US)
    records = records_of(offline)
    assert [(r["sensorIndex"], r["samples"]) for r in records] == [(1, [1.0, 2.0])]


def test_missing_sampleindex_defaults_to_zero(offline):
    offline._process_channels([{"index": 0, "samples": [5.0]}], RECEIPT_US)
    (record,) = records_of(offline)
    assert record["firstSourceSampleIndex"] == 0


# --- overlap deduplication ----------------------------------------------------------
def test_partial_overlap_is_trimmed(offline):
    offline._process_channels([emg(0, 0, [0.0, 1.0, 2.0, 3.0])], RECEIPT_US)
    offline._process_channels([emg(0, 2, [2.0, 3.0, 4.0, 5.0])], RECEIPT_US)
    first, second = records_of(offline)
    assert second["firstSourceSampleIndex"] == 4
    assert second["samples"] == [4.0, 5.0]
    assert offline.emg_samples == 6


def test_fully_repeated_fragment_is_dropped(offline):
    offline._process_channels([emg(0, 0, [0.0, 1.0, 2.0, 3.0])], RECEIPT_US)
    offline._process_channels([emg(0, 1, [1.0, 2.0])], RECEIPT_US)
    offline._process_channels([emg(0, 0, [0.0, 1.0, 2.0, 3.0])], RECEIPT_US)
    assert len(records_of(offline)) == 1
    assert offline.emg_samples == 4


def test_older_fragment_after_newer_one_is_dropped(offline):
    offline._process_channels([emg(0, 100, [100.0])], RECEIPT_US)
    offline._process_channels([emg(0, 50, [50.0, 51.0])], RECEIPT_US)
    assert [r["firstSourceSampleIndex"] for r in records_of(offline)] == [100]


def test_gap_is_kept_as_reported_by_noraxon(offline):
    offline._process_channels([emg(0, 0, [0.0, 1.0])], RECEIPT_US)
    offline._process_channels([emg(0, 10, [10.0, 11.0])], RECEIPT_US)  # samples 2..9 lost
    second = records_of(offline)[1]
    assert (second["firstSourceSampleIndex"], second["firstSampleTimeUs"]) == (10, 5000)


def test_deduplication_is_per_sensor(offline):
    offline._process_channels([emg(0, 0, [0.0, 1.0, 2.0])], RECEIPT_US)
    offline._process_channels([emg(10, 0, [0.0, 1.0, 2.0])], RECEIPT_US)  # sensor 1, same indices
    assert [r["sensorIndex"] for r in records_of(offline)] == [0, 1]


def test_overlapping_stream_is_contiguous_without_duplicates(offline):
    cursor = 0
    for _ in range(50):
        first = max(0, cursor - 15)
        offline._process_channels(make_channels(first, cursor + 37 - first)["channels"], RECEIPT_US)
        cursor += 37
    for sensor in (0, 1):
        indices = [i for r in records_of(offline) if r["sensorIndex"] == sensor
                   for i in range(r["firstSourceSampleIndex"], r["lastSourceSampleIndex"] + 1)]
        samples = [s for r in records_of(offline) if r["sensorIndex"] == sensor for s in r["samples"]]
        assert indices == list(range(cursor))
        assert samples == [float(i) for i in indices]


# --- chunking ---------------------------------------------------------------------
@pytest.mark.parametrize("count, expected_sizes", [
    (1, [1]),
    (4000, [4000]),
    (4001, [4000, 1]),
    (9000, [4000, 4000, 1000]),
])
def test_fragments_are_split_into_records_of_at_most_4000_samples(offline, count, expected_sizes):
    offline._process_channels([emg(0, 100, [float(100 + k) for k in range(count)])], RECEIPT_US)
    records = records_of(offline)
    assert [r["sampleCount"] for r in records] == expected_sizes
    assert [r["firstSourceSampleIndex"] for r in records] == \
        [100 + 4000 * k for k in range(len(expected_sizes))]
    for r in records:
        assert r["samples"][0] == float(r["firstSourceSampleIndex"])
        assert r["samples"][-1] == float(r["lastSourceSampleIndex"])
    assert offline.batch_records == len(expected_sizes)
    assert offline.emg_samples == count


# --- template -----------------------------------------------------------------------
def test_record_follows_emg_raw_batch_v3_template(offline):
    offline._process_channels([emg(10, 3, [1.5, -2.25, 0.0])], RECEIPT_US)
    (record,) = records_of(offline)
    assert list(record) == TEMPLATE_FIELDS
    assert record == {
        "schemaVersion": 3,
        "recordType": "emg_raw_batch",
        "sessionId": "2026-12-03_10-00-00-000_unit",
        "sensorIndex": 1,
        "physicalSensorId": 2,
        "side": "RT",
        "location": "FDS",
        "firstSourceSampleIndex": 3,
        "lastSourceSampleIndex": 5,
        "firstSampleTimeUs": 1500,
        "lastSampleTimeUs": 2500,
        "receiptTimestampUnixUs": RECEIPT_US,
        "sampleFrequencyHz": 2000.0,
        "sampleCount": 3,
        "units": "uV",
        "calibration": None,
        "samples": [1.5, -2.25, 0.0],
    }


def test_each_record_is_one_compact_json_line(offline):
    offline._process_channels(make_channels(0, 20)["channels"], RECEIPT_US)
    lines = offline._file.getvalue().split("\n")
    assert lines[-1] == ""  # file ends with a newline
    for line in lines[:-1]:
        assert ": " not in line and ", " not in line
        json.loads(line)


# --- payload validation (_fetch) -----------------------------------------------------
class FakeResponse:
    def __init__(self, payload):
        self._payload = payload

    def raise_for_status(self):
        pass

    def json(self):
        return self._payload


class FakeHttp:
    def __init__(self, payload):
        self.payload = payload

    def get(self, url, timeout):
        return FakeResponse(self.payload)


@pytest.mark.parametrize("payload", [[], [{"index": 0}], "text", 3, None, {"channels": {"0": []}},
                                     {"channels": "x"}])
def test_fetch_rejects_unexpected_payloads_with_value_error(offline, payload):
    with pytest.raises(ValueError):
        offline._fetch(FakeHttp(payload))


@pytest.mark.parametrize("payload, expected", [
    ({"channels": [{"index": 0}]}, [{"index": 0}]),
    ({"channels": []}, []),
    ({"channels": None}, []),
    ({}, []),
])
def test_fetch_accepts_valid_payloads(offline, payload, expected):
    assert offline._fetch(FakeHttp(payload)) == expected
