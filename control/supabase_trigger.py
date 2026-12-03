"""
Supabase cloud ingestion of the EMG sessions saved by NoraxonRegister.

Uploads every finished ndjson/*.ndjson session to Supabase (PostgREST) in batches,
authenticated with the anon / publishable key and with least privilege (INSERT only).
"""
import base64
import json
import os
import re
import shutil
from pathlib import Path

import requests

from noraxon_register import NDJSON_DIR

# --- Supabase ingestion configuration ---
SUPABASE_URL = os.environ.get("SUPABASE_URL", "")
SUPABASE_ANON_KEY = os.environ.get("SUPABASE_ANON_KEY", "")
SUPABASE_EMG_TABLE = os.environ.get("SUPABASE_EMG_TABLE", "emg_raw_batch")
SUPABASE_CONFLICT_COLUMNS = "session_id,sensor_index,first_source_sample_index"
INGEST_BATCH_ROWS = 50  # rows per request (~4000 samples each)
INGEST_TIMEOUT = 30.0  # secs


class SupabaseIngest:
    """
    Uploads every finished ndjson/*.ndjson session to Supabase (PostgREST) in batches.

    Least privilege:
      - Only the anon / publishable key is accepted; service_role and secret keys are refused.
      - Rows are posted with 'Prefer: resolution=ignore-duplicates,return=minimal', i.e.
        INSERT ... ON CONFLICT DO NOTHING without reading rows back, so the anon role only
        needs the INSERT privilege and re-sending a file is idempotent.
      - Expected database side, once the schema is defined:
            unique (session_id, sensor_index, first_source_sample_index)
            revoke all on public.emg_raw_batch from anon;
            grant insert on public.emg_raw_batch to anon;
            alter table public.emg_raw_batch enable row level security;
            create policy anon_insert_emg on public.emg_raw_batch for insert to anon with check (true);

    Record keys are sent as snake_case columns (firstSourceSampleIndex -> first_source_sample_index).
    Uploaded files are moved to ndjson/uploaded/ so they are not sent twice.
    """

    def __init__(self, status_callback=None, url=SUPABASE_URL, anon_key=SUPABASE_ANON_KEY,
                 table=SUPABASE_EMG_TABLE, ndjson_dir=NDJSON_DIR, batch_rows=INGEST_BATCH_ROWS):
        self.url = url.rstrip("/")
        self.anon_key = anon_key
        self.table = table
        self.ndjson_dir = Path(ndjson_dir)
        self.uploaded_dir = self.ndjson_dir / "uploaded"
        self.batch_rows = batch_rows
        self.status_callback = status_callback or print

    @property
    def is_configured(self):
        return bool(self.url and self.anon_key)

    def pending_files(self):
        """Finished sessions not uploaded yet (files still being recorded end in .part)."""
        return sorted(self.ndjson_dir.glob("*.ndjson"))

    def ingest_all(self):
        """Uploads all pending files. Blocking: call it from a worker thread. Returns (files, rows)."""
        if not self.is_configured:
            raise RuntimeError("Supabase not configured: set SUPABASE_URL and SUPABASE_ANON_KEY")
        _assert_anon_key(self.anon_key)

        files = self.pending_files()
        if not files:
            self.status_callback("Cloud ingest: no NDJSON files pending")
            return 0, 0

        self.uploaded_dir.mkdir(parents=True, exist_ok=True)
        uploaded_files = 0
        uploaded_rows = 0
        with requests.Session() as http:
            http.headers.update(self._auth_headers())
            for i, path in enumerate(files, start=1):
                self.status_callback(f"Cloud ingest {i}/{len(files)}: {path.name}...")
                try:
                    uploaded_rows += self._ingest_file(http, path)
                    shutil.move(str(path), str(self.uploaded_dir / path.name))
                    uploaded_files += 1
                except (requests.RequestException, OSError, ValueError) as e:
                    self.status_callback(f"Error cloud ingest {path.name}: {e}")

        self.status_callback(f"Cloud ingest finished: {uploaded_files}/{len(files)} files, "
                             f"{uploaded_rows} rows")
        return uploaded_files, uploaded_rows

    def _auth_headers(self):
        headers = {
            "apikey": self.anon_key,
            "Content-Type": "application/json",
            "Prefer": "resolution=ignore-duplicates,return=minimal",
        }
        if self.anon_key.count(".") == 2:  # legacy JWT anon key also goes as bearer
            headers["Authorization"] = f"Bearer {self.anon_key}"
        return headers

    def _ingest_file(self, http, path):
        """Posts one NDJSON file in batches of batch_rows. Returns the number of rows sent."""
        sent = 0
        batch = []
        with open(path, encoding="utf-8") as f:
            for line in f:
                if not line.strip():
                    continue
                batch.append(_to_row(json.loads(line)))
                if len(batch) >= self.batch_rows:
                    self._post(http, batch)
                    sent += len(batch)
                    batch = []
        if batch:
            self._post(http, batch)
            sent += len(batch)
        return sent

    def _post(self, http, rows):
        response = http.post(f"{self.url}/rest/v1/{self.table}",
                             params={"on_conflict": SUPABASE_CONFLICT_COLUMNS},
                             json=rows, timeout=INGEST_TIMEOUT)
        if not response.ok:
            raise requests.HTTPError(f"HTTP {response.status_code}: {response.text[:200]}",
                                     response=response)


def _to_row(record):
    """Maps an NDJSON record (camelCase) to a table row (snake_case)."""
    return {re.sub(r"(?<!^)(?=[A-Z])", "_", key).lower(): value for key, value in record.items()}


def _assert_anon_key(key):
    """Refuses privileged keys: only the anon (legacy JWT) or publishable key may be used."""
    if key.startswith("sb_publishable_"):
        return
    if key.startswith("sb_secret_"):
        raise ValueError("Supabase secret key refused: use the anon/publishable key")
    try:
        payload = key.split(".")[1]
        payload += "=" * (-len(payload) % 4)
        role = json.loads(base64.urlsafe_b64decode(payload)).get("role")
    except (IndexError, ValueError) as e:
        raise ValueError("Unrecognised Supabase key format") from e
    if role != "anon":
        raise ValueError(f"Supabase key with role '{role}' refused: use the anon key")
