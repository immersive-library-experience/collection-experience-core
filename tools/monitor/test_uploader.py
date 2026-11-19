"""Uploader tests against the in-process ingest stub.    python -m unittest tools/monitor/test_uploader.py"""
from __future__ import annotations

import json
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ingest_stub  # noqa: E402
import uploader  # noqa: E402

PORT = 8799


def env(ts, instance, kind, event, data):
    return {"schema": 1, "ts": ts, "instance": instance, "kind": kind, "event": event, "data": data}


class UploaderTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.store = tempfile.mkdtemp()
        cls.server = ingest_stub.serve(PORT, "t0k", cls.store)

    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown()

    def setUp(self):
        ingest_stub.Handler.fail_status = None
        ingest_stub.Handler.seen.clear(); ingest_stub.Handler.received.clear(); ingest_stub.Handler.posts.clear()
        self.dir = tempfile.mkdtemp()
        self.cfg = uploader.load_config(self.write_config())

    def write_config(self):
        path = os.path.join(self.dir, "monitor.json")
        json.dump({"site": "test", "token": "t0k", "dirs": ["logs"],
                   "endpoint": f"http://127.0.0.1:{PORT}/ingest/v1/events",
                   "health": f"http://127.0.0.1:{PORT}/ingest/v1/health"}, open(path, "w"))
        os.makedirs(os.path.join(self.dir, "logs"), exist_ok=True)
        return path

    def append(self, name, rows, partial=None):
        with open(os.path.join(self.dir, "logs", name), "a", encoding="utf-8") as f:
            for r in rows:
                f.write(json.dumps(r) + "\n")
            if partial is not None:
                f.write(json.dumps(partial))      # no newline: the writer is mid-append

    def run_cycle(self):
        cursors = uploader.Cursors(self.cfg["state_dir"])
        return uploader.cycle(self.cfg, cursors, uploader.Ingest(self.cfg))

    # ── envelope ──────────────────────────────────────────────────────────────────────────────
    def test_watchdog_heartbeat_becomes_ops_envelope_with_offset_and_id(self):
        raw = {"iso": "2026-08-23T23:59:42", "name": "lidarman", "status": "ok", "hb_age_s": 2.0, "frame": 359932,
               "fps": 59.8, "handles": 2573, "uptime_s": 6034, "pid": 6664, "ws_mb": 2193, "private_mb": 4684, "gpu_mb": 1721}
        e = uploader.to_envelope(raw, "telemetry-20260823.jsonl", 4711, self.cfg)
        self.assertEqual((e["kind"], e["event"], e["instance"]), ("ops", "heartbeat", "lidarman"))
        self.assertEqual(e["id"], "telemetry-20260823-4711")        # file stem + offset: unique per file
        self.assertRegex(e["ts"], r"^2026-08-23T23:59:42[+-]\d\d:\d\d$")
        self.assertNotIn("pid", e["data"])                    # not in the catalogue
        self.assertEqual(e["data"]["fps"], 59.8)

    def test_unknown_event_and_unknown_fields_are_dropped_fail_closed(self):
        self.assertIsNone(uploader.to_envelope(env("2026-09-04T10:00:00+02:00", "x", "usage", "visitor_face", {"name": "?"}),
                                               "usage-x-20260904.jsonl", 0, self.cfg))
        e = uploader.to_envelope(env("2026-09-04T10:00:00+02:00", "explorer", "usage", "item_select",
                                     {"item": "werk:nachtwacht", "via": "touch", "ip": "10.0.0.1"}),
                                 "usage-explorer-20260904.jsonl", 0, self.cfg)
        self.assertEqual(e["data"], {"item": "werk:nachtwacht", "via": "touch"})

    def test_ids_of_usage_and_heartbeat_rows_at_the_same_offset_differ(self):
        u = uploader.to_envelope(env("2026-09-06T13:00:00+02:00", "explorer", "usage", "item_select", {"item": "a", "via": "touch"}),
                                 "usage-explorer-20260906.jsonl", 0, self.cfg)
        h = uploader.to_envelope(env("2026-09-06T13:00:00+02:00", "explorer", "ops", "heartbeat", {"fps": 15}),
                                 "telemetry-explorer-20260906.jsonl", 0, self.cfg)
        a = uploader.to_envelope(env("2026-09-06T13:00:00+02:00", "explorer", "alarm", "explorer_crash", {"instance": "explorer", "type": "NullReferenceException"}),
                                 "alarms-20260906.jsonl", 0, self.cfg)
        self.assertEqual(len({u["id"], h["id"], a["id"]}), 3)

    def test_bare_timestamp_without_seconds_is_refused(self):
        self.assertIsNone(uploader.to_envelope(env("12:40", "x", "usage", "item_select", {}), "usage-x-20260904.jsonl", 0, self.cfg))

    # ── delivery ──────────────────────────────────────────────────────────────────────────────
    def test_batches_then_resumes_from_cursor_and_leaves_a_partial_line(self):
        self.append("usage-explorer-20260904.jsonl",
                    [env("2026-09-04T10:00:01+02:00", "explorer", "usage", "item_select", {"item": "a", "via": "touch"}),
                     env("2026-09-04T10:00:02+02:00", "explorer", "usage", "item_select", {"item": "b", "via": "hand"})])
        self.assertEqual(self.run_cycle(), (2, 0))
        self.append("usage-explorer-20260904.jsonl",
                    [env("2026-09-04T10:00:03+02:00", "explorer", "usage", "portal", {"to": "beeldengeluid"})],
                    partial=env("2026-09-04T10:00:04+02:00", "explorer", "usage", "swipe", {"dir": 1, "via": "hand"}))
        self.assertEqual(self.run_cycle(), (1, 0))            # the partial line waits
        with open(os.path.join(self.dir, "logs", "usage-explorer-20260904.jsonl"), "a") as f:
            f.write("\n")
        self.assertEqual(self.run_cycle(), (1, 0))
        self.assertEqual([e["event"] for e in ingest_stub.Handler.received], ["item_select", "item_select", "portal", "swipe"])

    def test_alarm_goes_out_on_its_own_post_in_file_order(self):
        self.append("alarms-20260904.jsonl", [
            env("2026-09-04T10:00:01+02:00", "watchdog", "ops", "heartbeat", {"fps": 60}),
            env("2026-09-04T10:00:02+02:00", "watchdog", "alarm", "freeze", {"instance": "pageflipper", "hb_age_s": 47}),
            env("2026-09-04T10:00:03+02:00", "watchdog", "ops", "heartbeat", {"fps": 59}),
        ])
        self.assertEqual(self.run_cycle(), (3, 0))
        posts = [[e["kind"] for e in p] for p in ingest_stub.Handler.posts]
        self.assertEqual(posts, [["ops"], ["alarm"], ["ops"]])

    def test_outage_keeps_the_cursor_and_a_resend_is_deduplicated(self):
        self.append("usage-explorer-20260904.jsonl",
                    [env("2026-09-04T10:00:01+02:00", "explorer", "usage", "item_select", {"item": "a", "via": "touch"})])
        ingest_stub.Handler.fail_status = 503
        self.assertEqual(self.run_cycle(), (0, 1))
        ingest_stub.Handler.fail_status = None
        self.assertEqual(self.run_cycle(), (1, 0))
        self.assertEqual(self.run_cycle(), (0, 0))            # nothing new
        # the same file re-read from offset 0 (a lost cursor) is not double-counted by the ingest
        cursors = uploader.Cursors(self.cfg["state_dir"]); cursors.offsets.clear(); cursors.save()
        self.assertEqual(self.run_cycle(), (1, 0))
        self.assertEqual(len(ingest_stub.Handler.received), 1)

    def test_bad_batch_is_quarantined_and_the_stream_moves_on(self):
        self.append("usage-explorer-20260904.jsonl",
                    [env("2026-09-04T10:00:01+02:00", "explorer", "usage", "item_select", {"item": "a", "via": "touch"})])
        ingest_stub.Handler.fail_status = 422
        self.assertEqual(self.run_cycle(), (0, 0))
        self.assertTrue(any(n.startswith("quarantine-") for n in os.listdir(self.cfg["state_dir"])))
        ingest_stub.Handler.fail_status = None
        self.assertEqual(self.run_cycle(), (0, 0))            # cursor moved past it

    def test_direct_kinds_send_usage_per_event(self):
        self.cfg["direct_kinds"] = ["alarm", "usage"]
        self.append("usage-explorer-20260904.jsonl",
                    [env("2026-09-04T10:00:01+02:00", "explorer", "usage", "item_select", {"item": "a", "via": "touch"}),
                     env("2026-09-04T10:00:02+02:00", "explorer", "usage", "item_select", {"item": "b", "via": "touch"})])
        self.assertEqual(self.run_cycle(), (2, 0))
        self.assertEqual([len(p) for p in ingest_stub.Handler.posts], [1, 1])

    def test_new_wall_events_pass_the_whitelist(self):
        e = uploader.to_envelope(env("2026-09-09T10:00:00+02:00", "lidarman", "usage", "session_end",
                                     {"dur_s": 90, "max_state": 300, "books": 1, "likes": 0, "ip": "x"}),
                                 "usage-lidarman-20260909.jsonl", 0, self.cfg)
        self.assertEqual(e["data"], {"dur_s": 90, "max_state": 300, "books": 1, "likes": 0})
        e = uploader.to_envelope(env("2026-09-09T10:00:00+02:00", "pageflipper", "usage", "book_select",
                                     {"book_id": 3, "source": "faculty_tile", "faculty": "AE"}),
                                 "usage-pageflipper-20260909.jsonl", 0, self.cfg)
        self.assertEqual(e["data"]["source"], "faculty_tile")

    def test_books_json_is_compacted_for_the_upload(self):
        raw = json.dumps([{"Title": "Eye, Memory, Hand", "Publisher": "University of Groningen Press", "Doi": "https://doi.org/x", "Abstract": "long"},
                          {"Title": "Second", "Publisher": "TU Delft OPEN"}]).encode("utf-8")
        out = json.loads(uploader.compact_books(raw))
        self.assertEqual(out["0"]["title"], "Eye, Memory, Hand")
        self.assertEqual(out["1"]["publisher"], "TU Delft OPEN")
        self.assertNotIn("Abstract", json.dumps(out))
        e = uploader.to_envelope(env("2026-09-09T20:00:00+02:00", "lidarman", "usage", "presence_end", {"dur_s": 12, "sessions": 1}),
                                 "usage-lidarman-20260909.jsonl", 0, self.cfg)
        self.assertEqual(e["data"], {"dur_s": 12, "sessions": 1})
        e = uploader.to_envelope(env("2026-09-09T20:00:00+02:00", "pageflipper", "usage", "book_close",
                                     {"book_id": 3, "dur_s": 40, "max_page_frac": 0.5, "scrubs": 2, "via": "left"}),
                                 "usage-pageflipper-20260909.jsonl", 0, self.cfg)
        self.assertEqual(e["data"]["via"], "left")

    def test_exit_and_manual_fields_pass_the_whitelist(self):
        e = uploader.to_envelope(env("2026-09-09T20:00:00+02:00", "pageflipper", "usage", "oa_explain_close", {"book_id": 3, "dur_s": 12, "via": "back"}),
                                 "usage-pageflipper-20260909.jsonl", 0, self.cfg)
        self.assertEqual(e["data"]["via"], "back")
        e = uploader.to_envelope(env("2026-09-09T20:00:00+02:00", "lidarman", "ops", "heartbeat", {"fps": 60, "fsm_state": 200, "fsm_manual": True}),
                                 "telemetry-20260909.jsonl", 0, self.cfg)
        self.assertEqual(e["data"]["fsm_manual"], True)
        e = uploader.to_envelope(env("2026-09-09T20:00:00+02:00", "watchdog", "alarm", "fsm_manual", {"instance": "lidarman", "dur_s": 300, "fsm_state": 200}),
                                 "telemetry-20260909.jsonl", 0, self.cfg)
        self.assertEqual(e["data"]["dur_s"], 300)

    def test_the_lidar_heartbeat_passes_the_whitelist(self):
        data = {"status": "streaming", "scan_hz": 14.8, "points": 2174, "crc_err": 0, "reconnects": 0, "pointers": 1,
                "touches": 12, "uptime_s": 60, "mem_mb": 48, "handles": 310, "serial": "not whitelisted"}
        e = uploader.to_envelope(env("2026-09-17T14:00:00+02:00", "lidar", "ops", "heartbeat", data),
                                 "telemetry-lidar-20260917.jsonl", 0, self.cfg)
        self.assertEqual(e["data"]["scan_hz"], 14.8)
        self.assertEqual(e["data"]["touches"], 12)
        self.assertNotIn("serial", e["data"])
        e = uploader.to_envelope(env("2026-09-17T14:00:00+02:00", "lidar", "ops", "heartbeat", {"align": "surface", "roi_static": 190}),
                                 "telemetry-lidar-20260917.jsonl", 0, self.cfg)
        self.assertEqual(e["data"], {"align": "surface", "roi_static": 190})
        e = uploader.to_envelope(env("2026-09-17T14:00:00+02:00", "lidar", "alarm", "lidar_blocked",
                                     {"instance": "lidar", "surface": "scherm", "what": "surface", "returns": 190}),
                                 "alarms-20260917.jsonl", 0, self.cfg)
        self.assertEqual(e["data"]["what"], "surface")
        e = uploader.to_envelope(env("2026-09-17T14:00:00+02:00", "lidar", "alarm", "lidar_moved",
                                     {"instance": "lidar", "what": "moved", "touch_mm": 34, "rot_deg": 1.1, "dx_mm": 4, "dy_mm": -2}),
                                 "alarms-20260917.jsonl", 0, self.cfg)
        self.assertEqual(e["data"]["touch_mm"], 34)
        e = uploader.to_envelope(env("2026-09-17T14:00:00+02:00", "lidar", "ops", "heartbeat", {"ref": "ok", "ref_mm": 2}),
                                 "telemetry-lidar-20260917.jsonl", 0, self.cfg)
        self.assertEqual(e["data"], {"ref": "ok", "ref_mm": 2})

    def test_dry_run_does_not_consume_the_buffer(self):
        self.append("usage-explorer-20260904.jsonl",
                    [env("2026-09-04T10:00:01+02:00", "explorer", "usage", "item_select", {"item": "a", "via": "touch"})])
        dry = uploader.Cursors(self.cfg["state_dir"], persist=False)
        self.assertEqual(uploader.cycle(self.cfg, dry, uploader.Ingest(self.cfg, dry_run=True)), (1, 0))
        self.assertEqual(self.run_cycle(), (1, 0))            # the real run still sends it

    def test_wrong_token_pauses_instead_of_hammering(self):
        self.cfg["token"] = "wrong"
        self.append("usage-explorer-20260904.jsonl",
                    [env("2026-09-04T10:00:01+02:00", "explorer", "usage", "item_select", {"item": "a", "via": "touch"})])
        ingest = uploader.Ingest(self.cfg)
        cursors = uploader.Cursors(self.cfg["state_dir"])
        self.assertEqual(uploader.cycle(self.cfg, cursors, ingest), (0, 1))
        self.assertTrue(ingest.auth_failed_at > 0)


if __name__ == "__main__":
    unittest.main()
