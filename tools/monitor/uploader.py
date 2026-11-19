"""Monitor uploader: ships an installation's JSONL rows — usage events, ops heartbeats and alarms —
to the Monitor ingest, following the telemetry ingest contract (schema 1, see README.md next to
this file). Python standard library only, so it runs on every machine that has Python 3.

    python tools/monitor/uploader.py --config <dir>/monitor.json [--once] [--dry-run]

The local JSONL files ARE the offline buffer: the uploader tails them, keeps a byte cursor per
file, batches usage/ops rows every `batch_seconds`, sends every alarm at once as its own POST,
and resumes from the cursor after any outage. It never runs inside the application it watches.
Rows that are not in the catalogue (event type AND data fields) do not leave the machine —
fail-closed.
"""
from __future__ import annotations

import argparse
import ctypes
import ctypes.wintypes as wt
import glob
import hashlib
import json
import os
import re
import socket
import sys
import time
import urllib.error
import urllib.request
from datetime import datetime, timezone

SCHEMA = 1

# The catalogue = the whitelist (spec §3 + the CollectionKit additions, see the contract doc).
# kind -> event -> allowed data fields. Anything else is dropped before it leaves the machine.
CATALOGUE: dict[str, dict[str, list[str]]] = {
    "usage": {
        "book_select": ["book_id", "faculty", "source", "inst"], "like_toggle": ["book_id", "state"],
        "oa_explain_open": ["book_id"], "oa_explain_close": ["book_id", "dur_s", "via"],
        "faculty_choice": ["faculty"], "filter_use": ["filter"],
        # OPEN Stack, instructie 09-09-2026 §2: presence/sessions, book close, scan screen, takeaway
        "presence_start": ["state"], "presence_end": ["dur_s", "sessions"],
        "book_close": ["book_id", "dur_s", "max_page_frac", "scrubs", "via"],
        "book_screen_open": ["book_id"], "takeaway_visit": ["book_id"],
        # CollectionKit Explorer
        "item_select": ["item", "via"], "item_showcase": ["item", "via"], "thread_select": ["thread"],
        "portal": ["to"], "portal_return": ["from"], "swipe": ["dir", "via"],
        "session_start": ["via", "state"], "session_end": ["dur_s", "selects", "max_state", "books", "likes"],
        # the radar funnel (docs/beeldengeluid-human-joystick.md): passer-by, walker, guide tile, look-back
        "pass": ["max_prox"], "joystick": ["px", "mode"], "guide_tile": ["item"], "landing": ["after_s"],
    },
    "ops": {
        "heartbeat": ["frame", "fps", "hb_age_s", "handles", "ws_mb", "private_mb", "gpu_mb", "status", "uptime_s",
                      "items", "stage", "wall", "mem_mb", "thumbs", "hires", "osc_age_s", "touch", "fsm_state", "fsm_manual",
                      "fps_min", "frame_ms_max",
                      # CollectionKit lidar touch service
                      "scan_hz", "points", "crc_err", "reconnects", "pointers", "touches", "align", "roi_static", "ref", "ref_mm"],
        "gpus": ["gpus"],
    },
    "alarm": {
        "freeze": ["instance", "hb_age_s"], "handle_warn": ["instance", "handles"],
        "handle_restart": ["instance", "handles"], "crash_relaunch": ["instance"],
        "nightly_restart": [], "emergency_reboot": ["count", "window_s"], "lidar_dead": ["instance", "port"],
        "gpu_guard": ["instance", "gpu_mb", "limit_mb"], "fsm_manual": ["instance", "dur_s", "fsm_state"],
        # CollectionKit kiosk
        "explorer_exit": ["instance", "code", "uptime_s"], "explorer_crash": ["instance", "type"],
        "sensor_dead": ["instance", "what"], "lidar_blocked": ["instance", "surface", "what", "returns"],
        "lidar_moved": ["instance", "what", "touch_mm", "rot_deg", "dx_mm", "dy_mm"],
    },
}

DEFAULTS = {
    "endpoint": "https://monitor.synthense.nl/ingest/v1/events",
    "health": "https://monitor.synthense.nl/ingest/v1/health",
    "batch_seconds": 300,
    "max_events_per_post": 1000,
    "max_body_bytes": 1_000_000,
    "timeout_seconds": 10,
    "retention_days": 30,
    "token": "",
    "token_credential": "",     # a Windows Credential Manager target that holds the token
    "catalogue": {},            # additions/overrides merged into CATALOGUE
    "direct_kinds": ["alarm"],  # kinds that go out per event, at once; add "usage" for a live view
    "books_meta": "",           # path of books_meta.json (or books.json); empty = the wall's own
                                #   %LOCALAPPDATA%/CollectionExplorer/OpenBooksData/books.json when present
}

BOOKS_META_DEFAULT = os.path.join(os.environ.get("LOCALAPPDATA", ""), "CollectionExplorer", "OpenBooksData", "books.json")

_TZ_RE = re.compile(r"(Z|[+-]\d\d:?\d\d)$")


# ── config & token ─────────────────────────────────────────────────────────────────────────────
def read_credential(target: str) -> str:
    """Password of a Windows Credential Manager generic credential (CredReadW), UTF-16 blob."""
    class CREDENTIAL(ctypes.Structure):
        _fields_ = [("Flags", wt.DWORD), ("Type", wt.DWORD), ("TargetName", wt.LPWSTR), ("Comment", wt.LPWSTR),
                    ("LastWritten", wt.FILETIME), ("CredentialBlobSize", wt.DWORD),
                    ("CredentialBlob", ctypes.POINTER(ctypes.c_byte)), ("Persist", wt.DWORD),
                    ("AttributeCount", wt.DWORD), ("Attributes", ctypes.c_void_p),
                    ("TargetAlias", wt.LPWSTR), ("UserName", wt.LPWSTR)]
    advapi = ctypes.windll.advapi32
    pcred = ctypes.POINTER(CREDENTIAL)()
    if not advapi.CredReadW(target, 1, 0, ctypes.byref(pcred)):   # CRED_TYPE_GENERIC = 1
        raise SystemExit(f"credential '{target}' not found in Windows Credential Manager")
    try:
        blob = ctypes.string_at(pcred.contents.CredentialBlob, pcred.contents.CredentialBlobSize)
        return blob.decode("utf-16-le").strip()
    finally:
        advapi.CredFree(pcred)


def load_config(path: str) -> dict:
    cfg = dict(DEFAULTS)
    with open(path, encoding="utf-8") as f:
        cfg.update(json.load(f))
    if not cfg.get("dirs"):
        raise SystemExit("monitor.json: 'dirs' is required")
    base = os.path.dirname(os.path.abspath(path))
    cfg["dirs"] = [d if os.path.isabs(d) else os.path.normpath(os.path.join(base, d)) for d in cfg["dirs"]]
    cfg["state_dir"] = cfg.get("state_dir") or os.path.join(base, "monitor-state")
    cfg["site"] = cfg.get("site") or socket.gethostname()
    cfg["instance_default"] = cfg.get("instance_default") or "app"
    if not cfg["token"] and cfg["token_credential"]:
        cfg["token"] = read_credential(cfg["token_credential"])
    # merge catalogue additions
    cat = {k: dict(v) for k, v in CATALOGUE.items()}
    for kind, events in (cfg.get("catalogue") or {}).items():
        cat.setdefault(kind, {}).update(events)
    cfg["catalogue"] = cat
    cfg["_config_path"] = os.path.abspath(path)
    cfg["direct_kinds"] = list(cfg.get("direct_kinds") or ["alarm"])
    return cfg


# ── envelope ───────────────────────────────────────────────────────────────────────────────────
def with_offset(ts: str) -> str | None:
    """RFC 3339 with offset. A bare local timestamp (the watchdog's `iso`) gets the machine's
    offset for that moment; a bare date-time without seconds is refused."""
    if not ts:
        return None
    ts = ts.strip().replace(" ", "T", 1)
    if _TZ_RE.search(ts):
        return ts
    try:
        local = datetime.fromisoformat(ts)
    except ValueError:
        return None
    return local.astimezone().isoformat(timespec="seconds")


def file_date(filename: str) -> str:
    m = re.search(r"(\d{8})", os.path.basename(filename))
    if m:
        return m.group(1)
    return datetime.fromtimestamp(os.path.getmtime(filename)).strftime("%Y%m%d")


def to_envelope(raw: dict, filename: str, offset: int, cfg: dict) -> dict | None:
    """Raw JSONL row -> spec envelope, whitelisted. None = not allowed out (or unusable)."""
    base = os.path.basename(filename).lower()
    if raw.get("schema") == SCHEMA and raw.get("kind") and raw.get("event"):
        kind, event = str(raw["kind"]), str(raw["event"])
        instance = str(raw.get("instance") or cfg["instance_default"])
        data = raw.get("data") or {}
    elif base.startswith("telemetry"):                      # the TD watchdog's flat ops rows
        name = str(raw.get("name") or "")
        if not name:
            return None
        instance, kind = ("watchdog", "ops") if name == "_gpus" else (name, "ops")
        event = "gpus" if name == "_gpus" else "heartbeat"
        data = {k: v for k, v in raw.items() if k not in ("iso", "ts", "name")}
    else:
        return None
    allowed = cfg["catalogue"].get(kind, {}).get(event)
    if allowed is None:
        return None                                          # fail-closed: unknown event type
    ts = with_offset(str(raw.get("ts") or raw.get("iso") or ""))
    if ts is None:
        return None
    return {
        "schema": SCHEMA,
        "id": str(raw.get("id") or f"{os.path.splitext(os.path.basename(filename))[0]}-{offset}"),
        "ts": ts,
        "instance": instance,
        "kind": kind,
        "event": event,
        "data": {k: v for k, v in data.items() if k in allowed},
    }


# ── cursors & files ────────────────────────────────────────────────────────────────────────────
class Cursors:
    def __init__(self, state_dir: str, persist: bool = True) -> None:
        os.makedirs(state_dir, exist_ok=True)
        self.persist = persist              # a dry run must not consume the buffer
        self.path = os.path.join(state_dir, "upload-cursors.json")
        try:
            with open(self.path, encoding="utf-8") as f:
                self.offsets: dict[str, int] = json.load(f)
        except (OSError, ValueError):
            self.offsets = {}

    def get(self, filename: str) -> int:
        return int(self.offsets.get(os.path.abspath(filename), 0))

    def set(self, filename: str, offset: int) -> None:
        self.offsets[os.path.abspath(filename)] = offset

    def forget(self, filename: str) -> None:
        self.offsets.pop(os.path.abspath(filename), None)

    def save(self) -> None:
        if not self.persist:
            return
        tmp = self.path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(self.offsets, f)
        os.replace(tmp, self.path)


def read_new_lines(filename: str, start: int) -> list[tuple[int, int, dict | None]]:
    """(line_start, line_end, row) for every COMPLETE new line after `start`; a corrupt line
    yields row None (skipped, cursor moves past it); a partial last line waits for the writer."""
    out: list[tuple[int, int, dict | None]] = []
    with open(filename, "rb") as f:
        f.seek(0, 2)
        if f.tell() < start:
            start = 0                                        # truncated/rotated: start over
        f.seek(start)
        pos = start
        while True:
            line = f.readline()
            if not line or not line.endswith(b"\n"):
                break
            begin, pos = pos, pos + len(line)
            text = line.decode("utf-8", "replace").strip()
            if not text:
                continue
            try:
                out.append((begin, pos, json.loads(text)))
            except ValueError:
                out.append((begin, pos, None))
    return out


def files_in(cfg: dict) -> list[str]:
    found: list[str] = []
    for d in cfg["dirs"]:
        found += glob.glob(os.path.join(d, "*.jsonl"))
    return sorted(found)


def prune(cfg: dict, cursors: Cursors) -> None:
    cutoff = time.time() - cfg["retention_days"] * 86400
    for filename in files_in(cfg):
        try:
            if os.path.getmtime(filename) < cutoff:
                os.remove(filename)
                cursors.forget(filename)
        except OSError:
            pass


# ── transport ──────────────────────────────────────────────────────────────────────────────────
class Ingest:
    """One POST per call; the return value tells the cycle what to do with the cursor."""
    OK, RETRY, DROP, AUTH = "ok", "retry", "drop", "auth"

    def __init__(self, cfg: dict, dry_run: bool = False) -> None:
        self.cfg, self.dry_run = cfg, dry_run
        self.last_failure = 0.0
        self.auth_failed_at = 0.0

    def healthy(self) -> bool:
        if not self.cfg.get("health"):
            return True
        try:
            with urllib.request.urlopen(self.cfg["health"], timeout=self.cfg["timeout_seconds"]) as r:
                return 200 <= r.status < 300
        except Exception:
            return False

    def post(self, rows: list[dict]) -> str:
        body = "\n".join(json.dumps(r, ensure_ascii=False) for r in rows).encode("utf-8") + b"\n"
        if self.dry_run:
            print(f"[dry-run] POST {len(rows)} events ({len(body)} bytes): " + ", ".join(f"{r['kind']}/{r['event']}" for r in rows[:6]))
            return self.OK
        if self.auth_failed_at and time.time() - self.auth_failed_at < 600:
            return self.AUTH                                 # don't hammer with a bad token
        if self.last_failure and time.time() - self.last_failure < 60 and not self.healthy():
            return self.RETRY
        req = urllib.request.Request(self.cfg["endpoint"], data=body, method="POST",
                                     headers={"Content-Type": "application/x-ndjson",
                                              "Authorization": f"Bearer {self.cfg['token']}",
                                              "User-Agent": "collectionkit-monitor-uploader/1.0"})
        try:
            with urllib.request.urlopen(req, timeout=self.cfg["timeout_seconds"]) as resp:
                self.last_failure = 0.0
                return self.OK if 200 <= resp.status < 300 else self.RETRY
        except urllib.error.HTTPError as e:
            if e.code in (400, 422):
                print(f"ingest refused the batch ({e.code}): quarantined, cursor moves on")
                return self.DROP
            if e.code in (401, 403):
                self.auth_failed_at = time.time()
                print(f"ingest auth failed ({e.code}): token needs renewing — pausing 10 min")
                return self.AUTH
            self.last_failure = time.time()
            print(f"ingest error {e.code}: will retry")
            return self.RETRY
        except (urllib.error.URLError, OSError, ValueError) as e:
            self.last_failure = time.time()
            print(f"ingest unreachable: {e}")
            return self.RETRY


def quarantine(cfg: dict, rows: list[dict]) -> None:
    path = os.path.join(cfg["state_dir"], f"quarantine-{datetime.now():%Y%m%d}.ndjson")
    with open(path, "a", encoding="utf-8") as f:
        for r in rows:
            f.write(json.dumps(r, ensure_ascii=False) + "\n")


def split_batches(rows: list[dict], cfg: dict) -> list[list[dict]]:
    batches: list[list[dict]] = []
    batch: list[dict] = []
    size = 0
    for r in rows:
        n = len(json.dumps(r, ensure_ascii=False)) + 1
        if batch and (len(batch) >= cfg["max_events_per_post"] or size + n > cfg["max_body_bytes"]):
            batches.append(batch); batch, size = [], 0
        batch.append(r); size += n
    if batch:
        batches.append(batch)
    return batches


# ── one cycle ──────────────────────────────────────────────────────────────────────────────────
def cycle(cfg: dict, cursors: Cursors, ingest: Ingest) -> tuple[int, int]:
    """Per file, in order: alarms go out at once (own POST), everything else as batches after
    them. A failed POST leaves the cursor before the first unsent row. Returns (sent, pending)."""
    sent = pending = 0
    for filename in files_in(cfg):
        start = cursors.get(filename)
        lines = read_new_lines(filename, start)
        if not lines:
            continue
        # group into runs: [alarm] | [batch of non-alarms], keeping file order
        runs: list[tuple[str, list[dict], int]] = []          # (kind, rows, end_offset)
        batch: list[dict] = []
        batch_end = start
        for begin, end, raw in lines:
            env = to_envelope(raw, filename, begin, cfg) if raw is not None else None
            if env is None:
                batch_end = end                              # consumed silently
                if batch:
                    runs.append(("batch", batch, batch_end)); batch = []
                else:
                    runs.append(("skip", [], batch_end))
                continue
            if env["kind"] in cfg["direct_kinds"]:
                if batch:
                    runs.append(("batch", batch, begin)); batch = []
                runs.append(("alarm", [env], end))
                batch_end = end
            else:
                batch.append(env); batch_end = end
        if batch:
            runs.append(("batch", batch, batch_end))
        stopped = False
        for kind, rows, end_offset in runs:
            if stopped:
                pending += len(rows); continue
            if kind == "skip":
                cursors.set(filename, end_offset); continue
            for part in split_batches(rows, cfg):
                outcome = ingest.post(part)
                if outcome == Ingest.OK:
                    sent += len(part)
                elif outcome == Ingest.DROP:
                    quarantine(cfg, part)
                else:
                    pending += len(part); stopped = True; break
            if not stopped:
                cursors.set(filename, end_offset)
        cursors.save()
    return sent, pending


def compact_books(raw: bytes) -> bytes:
    """A books.json array (index = book_id, keys Title/Publisher/Doi/...) becomes the small
    {book_id: {title, faculty, publisher, doi}} the ingest wants; anything else passes as is."""
    try:
        doc = json.loads(raw.decode("utf-8-sig"))
    except ValueError:
        return raw
    if not isinstance(doc, list):
        return raw
    def pick(b: dict, *names: str) -> str:
        for n in names:
            v = b.get(n)
            if isinstance(v, (str, int, float)) and str(v) != "":
                return str(v)
        return ""
    out = {str(i): {"title": pick(b, "title", "Title"), "faculty": pick(b, "faculty", "Faculty"),
                    "publisher": pick(b, "publisher", "Publisher"), "doi": pick(b, "doi", "Doi")}
           for i, b in enumerate(doc) if isinstance(b, dict)}
    return json.dumps(out, ensure_ascii=False).encode("utf-8")


def upload_books_meta(cfg: dict, ingest: "Ingest") -> None:
    """POST the site's book list (title/faculty per book_id) when the file changed since the last
    upload; the digest of the last accepted upload lives next to the cursors."""
    path = cfg.get("books_meta") or BOOKS_META_DEFAULT
    path = path if os.path.isabs(path) else os.path.join(os.path.dirname(os.path.abspath(cfg["_config_path"])), path)
    if not os.path.exists(path):
        return
    data = compact_books(open(path, "rb").read())
    digest = hashlib.sha1(data).hexdigest()
    marker = os.path.join(cfg["state_dir"], "books_meta.sha1")
    if os.path.exists(marker) and open(marker, encoding="utf-8").read().strip() == digest:
        return
    if ingest.dry_run:
        print(f"[dry-run] books_meta {path} ({len(data)} bytes)")
        return
    url = cfg["endpoint"].rsplit("/", 1)[0] + "/books_meta"
    req = urllib.request.Request(url, data=data, method="POST",
                                 headers={"Content-Type": "application/json", "Authorization": "Bearer " + cfg["token"]})
    try:
        with urllib.request.urlopen(req, timeout=cfg["timeout_seconds"] * 3) as r:
            if 200 <= r.status < 300:
                os.makedirs(cfg["state_dir"], exist_ok=True)
                open(marker, "w", encoding="utf-8").write(digest)
                print(f"{datetime.now():%H:%M:%S} books_meta uploaded ({len(data)} bytes)")
    except urllib.error.HTTPError as e:
        print(f"books_meta: HTTP {e.code}")
    except (urllib.error.URLError, OSError) as e:
        print(f"books_meta: {e}")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", required=True)
    ap.add_argument("--once", action="store_true", help="one pass, then exit")
    ap.add_argument("--dry-run", action="store_true", help="print instead of POST")
    args = ap.parse_args()
    cfg = load_config(args.config)
    cursors = Cursors(cfg["state_dir"], persist=not args.dry_run)
    ingest = Ingest(cfg, args.dry_run)
    print(f"uploader: site {cfg['site']} -> {cfg['endpoint']} every {cfg['batch_seconds']} s; dirs {cfg['dirs']}")
    last_prune = 0.0
    backoff = 30
    while True:
        upload_books_meta(cfg, ingest)
        sent, pending = cycle(cfg, cursors, ingest)
        if sent or pending:
            print(f"{datetime.now():%H:%M:%S} sent {sent}" + (f", {pending} pending" if pending else ""))
        if time.time() - last_prune > 3600:
            prune(cfg, cursors); last_prune = time.time()
        if args.once:
            break
        if pending:
            time.sleep(backoff); backoff = min(backoff * 2, cfg["batch_seconds"])
        else:
            backoff = 30
            time.sleep(cfg["batch_seconds"])


if __name__ == "__main__":
    main()
