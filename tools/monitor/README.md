# Monitor uploader

Ships an installation's JSONL rows (usage events, ops heartbeats and alarms) to a monitoring service, so
someone hears about it when a wall freezes, loses a sensor or stops being used. Python standard library
only, so it runs next to any installation that has Python 3. It never runs inside the application it
watches.

## How it works

- **Producers write, the uploader ships.** The applications append JSONL rows to local files, and those
  files are the offline buffer. The uploader reads them with a byte cursor per file and picks up from the
  cursor after any outage.
- **One envelope per row (schema 1):** `schema`, `id`, `ts`, `instance`, `kind` (`usage`, `ops` or
  `alarm`), `event` and `data`. A row without an `id` gets one from its file name and byte offset, which is
  what makes a resend harmless. A `ts` without an offset gets the machine's. Flat watchdog rows from
  `telemetry-*.jsonl` files are folded into `ops` / `heartbeat`.
- **Delivery:** `POST` as NDJSON (`application/x-ndjson`) with `Authorization: Bearer <token>`. Usage and
  ops rows go in batches, every five minutes by default. Alarms go at once, each as its own POST. A 2xx
  moves the cursor on. A 400 or 422 puts the batch in a local quarantine file and moves on. A 401 or 403
  pauses for ten minutes. A 5xx or no connection retries with backoff.
- **A fail-closed whitelist:** only the event types and data fields named in the catalogue (`CATALOGUE` in
  `uploader.py`, extendable per site) leave the machine. The catalogue holds counters, durations, states
  and item ids, never anything about a visitor.

The defaults point at the Synthense monitoring service, which accepts only sites with a token it issued.

## Configuration

`monitor.json`, next to the installation's profile or watchdog:

```json
{
  "site": "my-installation",
  "token_credential": "MyInstallation-Telemetry",
  "endpoint": "https://monitor.example.org/ingest/v1/events",
  "health": "https://monitor.example.org/ingest/v1/health",
  "dirs": ["telemetry"],
  "batch_seconds": 300,
  "retention_days": 30,
  "catalogue": { "usage": { "my_event": ["counter"] } }
}
```

- `token_credential` names a Windows Credential Manager entry that holds the token, which keeps it out of
  files. `token` takes the token itself, for machines without one.
- `dirs` are the folders with the JSONL files, relative to `monitor.json`.
- `retention_days` deletes local JSONL files older than that.
- `direct_kinds` (default `["alarm"]`) lists the kinds that go out per event. Add `"usage"` for a live view.
- `books_meta` names a list of the installation's books (title, publisher and DOI per index). It is
  uploaded, compacted, whenever it changes.

## Run and test

```
python tools/monitor/uploader.py --config <dir>/monitor.json
python tools/monitor/uploader.py --config <dir>/monitor.json --once --dry-run
python tools/monitor/ingest_stub.py --port 8765 --token demo --store <dir>
python -m unittest tools/monitor/test_uploader.py
```

The second line shows what would go out without sending it. The third is a local stand-in for the
service, for testing end to end.
