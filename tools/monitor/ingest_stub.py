"""A stand-in for the Monitor ingest, for testing the uploader end to end without the service:
accepts NDJSON on POST /ingest/v1/events with a Bearer token, deduplicates on `id`, appends
accepted events to <store>/ingest-YYYYMMDD.ndjson and prints alarms loudly. GET
/ingest/v1/health answers 200. `fail_status` (settable from tests) makes every POST fail.

    python tools/monitor/ingest_stub.py --port 8765 --token demo --store <dir>
"""
from __future__ import annotations

import argparse
import json
import os
import threading
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer


class Handler(BaseHTTPRequestHandler):
    token = "demo"
    store = "."
    fail_status: int | None = None
    seen: set[str] = set()
    received: list[dict] = []
    posts: list[list[dict]] = []
    lock = threading.Lock()

    def log_message(self, fmt, *args):     # quiet
        pass

    def do_GET(self):
        if self.path.startswith("/ingest/v1/health"):
            self.send_response(200); self.end_headers(); self.wfile.write(b"ok")
        else:
            self.send_response(404); self.end_headers()

    def do_POST(self):
        if not self.path.startswith("/ingest/v1/events"):
            self.send_response(404); self.end_headers(); return
        if self.headers.get("Authorization") != f"Bearer {Handler.token}":
            self.send_response(401); self.end_headers(); return
        if Handler.fail_status:
            self.send_response(Handler.fail_status); self.end_headers(); return
        length = int(self.headers.get("Content-Length", "0"))
        body = self.rfile.read(length).decode("utf-8", "replace")
        events = []
        for line in body.splitlines():
            if not line.strip():
                continue
            try:
                e = json.loads(line)
            except ValueError:
                self.send_response(400); self.end_headers(); return
            if e.get("schema") != 1 or not all(k in e for k in ("id", "ts", "instance", "kind", "event", "data")):
                self.send_response(422); self.end_headers(); return
            events.append(e)
        with Handler.lock:
            fresh = [e for e in events if e["id"] not in Handler.seen]
            Handler.seen.update(e["id"] for e in fresh)
            Handler.received.extend(fresh)
            Handler.posts.append(events)
            if fresh:
                path = os.path.join(Handler.store, f"ingest-{datetime.now():%Y%m%d}.ndjson")
                with open(path, "a", encoding="utf-8") as f:
                    for e in fresh:
                        f.write(json.dumps(e, ensure_ascii=False) + "\n")
        for e in fresh:
            if e["kind"] == "alarm":
                print(f"ALARM {e['ts']} {e['instance']} {e['event']} {e['data']}", flush=True)
        self.send_response(202)
        self.send_header("Content-Type", "application/json")
        self.end_headers()
        self.wfile.write(json.dumps({"accepted": len(fresh), "duplicates": len(events) - len(fresh)}).encode())


def serve(port: int, token: str, store: str) -> ThreadingHTTPServer:
    Handler.token, Handler.store = token, store
    os.makedirs(store, exist_ok=True)
    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--token", default="demo")
    ap.add_argument("--store", default="ingest-store")
    args = ap.parse_args()
    server = serve(args.port, args.token, args.store)
    print(f"ingest stub on http://127.0.0.1:{args.port}/ingest/v1/events (token {args.token}) -> {args.store}")
    try:
        threading.Event().wait()
    except KeyboardInterrupt:
        server.shutdown()


if __name__ == "__main__":
    main()
