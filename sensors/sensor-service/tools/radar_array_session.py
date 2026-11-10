"""Guided recording of a radar-array set-up: the laptop screen tells you, in big letters, what to do
next; a presenter (PageUp/PageDown/Tab/Enter, any wireless keyboard) drives it from where you stand,
so nobody walks to the laptop between steps. The labels come from the steps, not from key presses.

    python tools/radar_array_session.py --setup 2 --ports A=COM8,B=COM9,C=COM10
    python tools/radar_array_session.py --setup 0 --ports A=COM8            # reference: one radar

Keys (presenter or keyboard):
    PageDown (or space)  "ik sta klaar": start the countdown of the step shown; when the step is done, go on
    PageUp   (or p)      do the step shown again (during the countdown or right after the tick); the take is discarded
    Tab      (or n)      skip the step shown
    Enter                pause / resume the countdown
    Esc / q              stop the session (what is recorded stays)
The rows of a step are kept in memory until you go on to the next step (PageDown after the tick), so a
redo leaves no trace of the earlier take. Between steps the radars keep recording with an empty label.
When the last step is done the analysis runs by itself and the plot's path is shown. Same CSV as
tools/radar_array_record.py; set-ups in tools/radar_array_plans.py.
Rehearsal without radars: --ports A=sim,B=sim,C=sim (a pretend visitor walks about).
"""
from __future__ import annotations

import argparse
import csv
import queue
import subprocess
import sys
import time
from collections import deque
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from collectionkit_sensors.ld2450 import LD2450Reader  # noqa: E402
from collectionkit_sensors.radar_array import parse_poses, pick_consistent, to_world  # noqa: E402
import radar_array_plans as plans  # noqa: E402

import tkinter as tk  # noqa: E402
import math  # noqa: E402
import threading  # noqa: E402
from dataclasses import replace  # noqa: E402
import numpy as np  # noqa: E402


class SimReader:
    """Stands in for an LD2450 when the port is 'sim': one pretend visitor wandering slowly, 11 frames/s."""
    def __init__(self, port: str, on_frame=None, seed: int = 0):
        from collectionkit_sensors.ld2450 import Target
        self._on, self._stop, self._seed, self._Target = on_frame, threading.Event(), seed, Target
        threading.Thread(target=self._loop, daemon=True).start()
    def _loop(self):
        import random
        rnd = random.Random(self._seed); t0 = time.perf_counter()
        while not self._stop.is_set():
            t = time.perf_counter() - t0
            x = 0.8 * math.sin(t / 9.0) + rnd.gauss(0, 0.03); y = 2.0 + 0.5 * math.sin(t / 13.0) + rnd.gauss(0, 0.02)
            slots = [self._Target(x=x, y=y, speed=0.0, resolution=360), None, None]
            if self._on:
                self._on(slots, time.perf_counter())
            time.sleep(1 / 11)
    def firmware_version(self): return "sim"
    def query_target_mode(self): return "multi"
    def close(self): self._stop.set()

BG, FG, DIM, OK, WARN, ACC = "#12080c", "#f5f3f0", "#8a7f84", "#4bd37a", "#ff2e7a", "#34d9ff"
RADAR_COL = {"A": "#4aa3ff", "B": "#ffa040", "C": "#b07cff", "D": "#ffe14a"}


def primary(slots, last):
    found = [(i, t) for i, t in enumerate(slots) if t is not None]
    if not found:
        return None
    if last is None:
        return min(found, key=lambda it: it[1].distance)
    return min(found, key=lambda it: (it[1].x - last[0]) ** 2 + (it[1].y - last[1]) ** 2)


class Session:
    def __init__(self, key: str, setup: dict, ports: dict[str, str], out: Path, note: str, analyse: bool,
                 flip: frozenset = frozenset()):
        self.key, self.setup, self.ports, self.out, self.note, self.analyse = key, setup, ports, out, note, analyse
        self.flip = flip
        self.poses = parse_poses(plans.radars_arg(setup, ports))
        self.names = [q.name for q in self.poses]
        self.steps = plans.steps(setup)
        self.step = 0
        self.state = "idle"                 # idle (waiting for PageDown) | running | paused | done
        self.remaining = 0.0
        self.tick_at = 0.0
        self.buffer: list[list] = []        # rows of the running step
        self.rows: queue.Queue = queue.Queue()
        self.last = {n: None for n in self.names}
        self.recent = {n: deque(maxlen=60) for n in self.names}
        self.frames = {n: 0 for n in self.names}
        self.rate = {n: deque(maxlen=40) for n in self.names}
        self.readers = {}
        self.latest = {n: (0.0, []) for n in self.names}      # newest frame per radar: (time, [(x, y) own frame])
        self.fused, self.fused_t = None, -1e9                  # the point where the chosen ranges meet
        self.draw_t = 0.0
        for q in self.poses:
            def on_frame(slots, ts, name=q.name):
                if name in self.flip:                          # mounted upside down: its right is our left
                    slots = [None if t is None else replace(t, x=-t.x) for t in slots]
                self.rows.put((name, ts, slots))
            port, _, baud = q.port.partition("@")             # COM21@9600: a radar left at another baud rate
            self.readers[q.name] = (SimReader(port, on_frame=on_frame, seed=ord(q.name)) if port.lower() == "sim"
                                    else LD2450Reader(port, baud=int(baud or 256000), on_frame=on_frame))
        time.sleep(0.6)
        self.info = {q.name: f"{self.readers[q.name].firmware_version()} {self.readers[q.name].query_target_mode()}" for q in self.poses}
        out.parent.mkdir(parents=True, exist_ok=True)
        self.fh = out.open("w", newline="", encoding="utf-8")
        self.fh.write(f"# radars={plans.radars_arg(setup, ports)} single=False note=opstelling {key}: {setup['title']} {note}\n")
        self.w = csv.writer(self.fh)
        self.w.writerow(["t", "radar", "frame", "slot", "x", "y", "speed", "res", "wx", "wy", "primary", "label"])
        self.t0 = time.perf_counter()
        self.finished: set[int] = set()

        self.root = tk.Tk()
        self.root.title(f"Radarproef, opstelling {key}")
        self.root.configure(bg=BG)
        self.root.attributes("-fullscreen", True)
        sw, sh = self.root.winfo_screenwidth(), self.root.winfo_screenheight()
        outer = tk.Frame(self.root, bg=BG); outer.pack(fill="both", expand=True, padx=40, pady=24)
        self.cw, self.ch = int(sw * 0.40), int(sh - 60)
        self.canvas = tk.Canvas(outer, width=self.cw, height=self.ch, bg=BG, highlightthickness=0)
        self.canvas.pack(side="right", fill="y")
        f = tk.Frame(outer, bg=BG); f.pack(side="left", fill="both", expand=True, padx=(0, 20))
        self.setup_view()
        self.l_head = tk.Label(f, text="", font=("Segoe UI", 22), fg=DIM, bg=BG, anchor="w", justify="left"); self.l_head.pack(fill="x")
        self.l_step = tk.Label(f, text="", font=("Segoe UI", 30, "bold"), fg=ACC, bg=BG, anchor="w", justify="left"); self.l_step.pack(fill="x", pady=(18, 6))
        self.l_text = tk.Label(f, text="", font=("Segoe UI", 44, "bold"), fg=FG, bg=BG, anchor="w", justify="left", wraplength=int(sw * 0.52)); self.l_text.pack(fill="x")
        self.l_count = tk.Label(f, text="", font=("Segoe UI", 150, "bold"), fg=OK, bg=BG); self.l_count.pack(pady=10)
        self.l_next = tk.Label(f, text="", font=("Segoe UI", 26), fg=DIM, bg=BG, anchor="w", justify="left", wraplength=int(sw * 0.52)); self.l_next.pack(fill="x")
        self.l_live = tk.Label(f, text="", font=("Consolas", 20), fg=DIM, bg=BG, anchor="w", justify="left"); self.l_live.pack(side="bottom", fill="x")
        self.l_keys = tk.Label(f, text="PageDown = ik sta klaar / verder   ·   PageUp = deze stap opnieuw   ·   Tab = overslaan   ·   Enter = pauze   ·   Esc = stop",
                               font=("Segoe UI", 16), fg=DIM, bg=BG, anchor="w"); self.l_keys.pack(side="bottom", fill="x", pady=(0, 8))
        for keysym in ("<Next>", "<space>"):
            self.root.bind(keysym, lambda e: self.on_next())
        for keysym in ("<Prior>", "<p>"):
            self.root.bind(keysym, lambda e: self.on_redo())
        for keysym in ("<Tab>", "<n>"):
            self.root.bind(keysym, lambda e: self.on_skip())
        self.root.bind("<Return>", lambda e: self.on_pause())
        for keysym in ("<Escape>", "<q>"):
            self.root.bind(keysym, lambda e: self.stop())
        self.show()
        self.root.after(50, self.pump)

    # ── keys ─────────────────────────────────────────────────────────────────
    def on_next(self):
        if self.state == "idle":
            if self.steps[self.step]["seconds"] == 0:      # the check step: just move on
                self.finished.add(self.step); self.advance()
            else:
                self.state, self.remaining, self.tick_at = "running", float(self.steps[self.step]["seconds"]), time.perf_counter()
                self.buffer = []
        elif self.state == "done":
            self.commit(); self.advance()                    # the take is accepted: to disk, on to the next step
        self.show()

    def on_redo(self):
        if self.state in ("running", "paused", "done"):
            self.buffer = []; self.state = "idle"            # discard the take, wait for PageDown
        self.show()

    def commit(self):
        for row in self.buffer:
            self.w.writerow(row)
        self.buffer = []
        self.finished.add(self.step)
        self.fh.flush()

    def on_skip(self):
        if self.state in ("running", "paused"):
            self.buffer = []
        self.state = "idle"
        self.advance()
        self.show()

    def on_pause(self):
        if self.state == "running":
            self.state = "paused"
        elif self.state == "paused":
            self.state, self.tick_at = "running", time.perf_counter()
        self.show()

    def advance(self):
        if self.step + 1 < len(self.steps):
            self.step += 1; self.state = "idle"
        else:
            self.finish()

    # ── data ─────────────────────────────────────────────────────────────────
    def pump(self):
        if self.fh.closed:                                   # finish() ran: the file and radars are closed
            return
        now = time.perf_counter()
        if self.state == "running":
            self.remaining -= now - self.tick_at; self.tick_at = now
            if self.remaining <= 0:
                self.state = "done"                          # the take stays in memory until PageDown accepts it
        label = self.steps[self.step]["label"] if self.state in ("running", "paused") else ""
        batch = []
        try:
            while True:
                batch.append(self.rows.get_nowait())
        except queue.Empty:
            pass
        for name, ts, slots in batch:
            self.latest[name] = (ts, [(tg.x, tg.y) for tg in slots if tg is not None])
        if batch:
            self.update_fused(now)
        for name, ts, slots in batch:
            pose = self.poses[self.names.index(name)]
            self.frames[name] += 1; self.rate[name].append(ts)
            t = ts - self.t0
            pick = self.choose(pose, slots)
            out_rows = []
            if pick is None:
                out_rows.append([f"{t:.3f}", name, self.frames[name], -1, "", "", "", "", "", "", 0, label])
                self.last[name] = None if self.frames[name] % 30 == 0 else self.last[name]
            else:
                self.last[name] = (pick[1].x, pick[1].y)
            for i, tg in enumerate(slots):
                if tg is None:
                    continue
                wx, wy = to_world(tg.x, tg.y, pose)
                is_primary = int(pick is not None and i == pick[0])
                out_rows.append([f"{t:.3f}", name, self.frames[name], i, f"{tg.x:.3f}", f"{tg.y:.3f}", f"{tg.speed:.2f}",
                                 tg.resolution, f"{float(wx):.3f}", f"{float(wy):.3f}", is_primary, label])
                if is_primary:
                    self.recent[name].append((t, float(wx), float(wy)))
            if self.state in ("running", "paused"):
                self.buffer.extend(out_rows)
            elif self.state == "idle":
                for row in out_rows:
                    self.w.writerow(row)             # between steps: kept, unlabelled; after a tick: dropped until PageDown
        if now - self.draw_t > 0.1:
            self.draw_t = now; self.draw()
        if self.state == "running" and self.silent(now):
            self.state = "paused"; self.show()               # a radar went quiet: hold the take, don't record a gap
        if int(now * 2) != int((now - 0.05) * 2):
            self.fh.flush(); self.show_live()
        if self.state == "running":
            self.l_count.config(text=f"{max(0, int(self.remaining + 0.999))}")
        self.root.after(50, self.pump)

    def update_fused(self, now: float):
        """Which target of each radar is the person: the one whose ranges meet (ra.pick_consistent)."""
        if len(self.poses) < 2:
            return
        cands = [self.latest[n][1] if now - self.latest[n][0] < 0.3 else [] for n in self.names]
        prev = self.fused if now - self.fused_t < 1.0 else None
        _, point = pick_consistent(cands, self.poses, None if prev is None else np.array(prev))
        if point is not None:
            self.fused, self.fused_t = (float(point[0]), float(point[1])), now

    def choose(self, pose, slots):
        """The slot of this frame that is the person: the target whose range matches the distance from
        this radar to the fused point; without a recent fused point, the old continuity rule."""
        found = [(i, t) for i, t in enumerate(slots) if t is not None]
        if found and self.fused is not None and time.perf_counter() - self.fused_t < 1.0:
            want = math.hypot(self.fused[0] - pose.x, self.fused[1] - pose.y)
            i, t = min(found, key=lambda it: abs(math.hypot(it[1].x, it[1].y) - want))
            if abs(math.hypot(t.x, t.y) - want) < 0.4:
                return i, t
        return primary(slots, self.last[pose.name])

    # -- floor plan ------------------------------------------------------------
    def setup_view(self):
        xs = [q.x for q in self.poses] + [m[0] for m in self.setup["markers"].values()]
        ys = [q.y for q in self.poses] + [m[1] for m in self.setup["markers"].values()]
        self.vx0, self.vx1 = min(xs) - 1.5, max(xs) + 1.5
        self.vy0, self.vy1 = min(ys) - 0.6, max(max(ys) + 1.2, 4.0)
        self.scale = min((self.cw - 20) / (self.vx1 - self.vx0), (self.ch - 60) / (self.vy1 - self.vy0))

    def px(self, x, y):
        x = min(max(x, self.vx0), self.vx1); y = min(max(y, self.vy0), self.vy1)   # off the plan: on its edge
        return 10 + (x - self.vx0) * self.scale, 50 + (self.vy1 - y) * self.scale

    def draw(self):
        """Live top view: every target of every radar, the chosen one, its range arc and the fused point,
        so a radar that follows a reflection or goes quiet shows at once and the take can be redone."""
        c, now = self.canvas, time.perf_counter()
        c.delete("all")
        c.create_text(10, 4, anchor="nw", fill=DIM, font=("Segoe UI", 12), width=self.cw - 20,
                      text="stip = gekozen doel · rondje = ander doel · boog = gemeten afstand · wit = positie uit de afstanden")
        for gx in range(math.ceil(self.vx0), math.floor(self.vx1) + 1):
            c.create_line(*self.px(gx, self.vy0), *self.px(gx, self.vy1), fill="#2a1d22")
        for gy in range(math.ceil(self.vy0), math.floor(self.vy1) + 1):
            c.create_line(*self.px(self.vx0, gy), *self.px(self.vx1, gy), fill="#2a1d22")
            c.create_text(*self.px(self.vx0, gy), anchor="sw", text=f" {gy} m", fill=DIM, font=("Segoe UI", 11))
        cur = self.steps[self.step]["label"]
        for n, (mx, my) in self.setup["markers"].items():
            X, Y = self.px(mx, my); here = cur == f"p{n}"; r = 14 if here else 8
            col = ACC if here else DIM
            c.create_line(X - r, Y, X + r, Y, fill=col, width=3 if here else 1); c.create_line(X, Y - r, X, Y + r, fill=col, width=3 if here else 1)
            c.create_text(X + r + 3, Y - r, anchor="w", text=str(n), fill=col, font=("Segoe UI", 14, "bold" if here else "normal"))
        for q in self.poses:
            col = RADAR_COL.get(q.name, FG); X, Y = self.px(q.x, q.y)
            ts, cands = self.latest[q.name]
            fresh = now - ts < 0.5
            chosen = self.recent[q.name][-1] if self.recent[q.name] and (now - self.t0) - self.recent[q.name][-1][0] < 0.5 else None
            for (x, y) in (cands if fresh else []):
                wx, wy = to_world(x, y, q); P = self.px(float(wx), float(wy))
                c.create_oval(P[0] - 7, P[1] - 7, P[0] + 7, P[1] + 7, outline=col, width=2)
            if chosen is not None:
                _, wx, wy = chosen; P = self.px(wx, wy); rr = math.hypot(wx - q.x, wy - q.y) * self.scale
                c.create_line(X, Y, *P, fill=col, dash=(3, 4))
                c.create_arc(X - rr, Y - rr, X + rr, Y + rr, start=q.yaw_deg + 20, extent=140, style="arc", outline=col)
                c.create_oval(P[0] - 9, P[1] - 9, P[0] + 9, P[1] + 9, fill=col, outline="")
            c.create_rectangle(X - 11, Y - 11, X + 11, Y + 11, fill=col if fresh else BG, outline=col, width=2)
            c.create_text(X, Y + 22, text=q.name + ("" if fresh else " GEEN DATA"), fill=col if fresh else WARN, font=("Segoe UI", 15, "bold"))
        if self.fused is not None and now - self.fused_t < 0.5:
            P = self.px(*self.fused)
            c.create_oval(P[0] - 13, P[1] - 13, P[0] + 13, P[1] + 13, outline=FG, width=3)
            c.create_oval(P[0] - 5, P[1] - 5, P[0] + 5, P[1] + 5, fill=FG, outline="")

    def silent(self, now: float) -> list[str]:
        """Radars without a frame in the last second (the rate window keeps old timestamps, so check the newest)."""
        return [n for n in self.names if not self.rate[n] or now - self.rate[n][-1] > 1.0]

    # ── screen ───────────────────────────────────────────────────────────────
    def show(self):
        s = self.steps[self.step]
        self.l_head.config(text=f"Opstelling {self.key}: {self.setup['title']}   ·   stap {self.step + 1} van {len(self.steps)}   ·   {self.out.name}")
        self.l_step.config(text={"": "CONTROLE", "walk": "LOPEN", "stand": "STILSTAAN (zonder markering)"}.get(s["label"], f"MARKERING {s['label'][1:]}"))
        self.l_text.config(text=s["text"])
        if self.state == "idle":
            self.l_count.config(text="▶", fg=ACC)
            self.l_next.config(text="Druk PageDown zodra je klaarstaat; de teller loopt dan af." if s["seconds"] else "")
        elif self.state == "running":
            self.l_count.config(fg=OK)
            self.l_next.config(text="Bezig met opnemen… blijf zo. (Enter = pauze, PageUp = opnieuw)")
        elif self.state == "paused":
            self.l_count.config(fg=WARN)
            quiet = self.silent(time.perf_counter())
            self.l_next.config(text=f"PAUZE: radar {', '.join(quiet)} geeft geen data. Controleer kabel/hub, dan Enter = verder." if quiet else "PAUZE. Enter = verder.")
        elif self.state == "done":
            self.l_count.config(text="✓", fg=OK)
            nxt = self.steps[self.step + 1]["text"].split("\n")[0] if self.step + 1 < len(self.steps) else "Dit was de laatste stap: PageDown sluit af en start de analyse."
            self.l_next.config(text=f"Klaar. PageDown = goed zo, verder (PageUp = bewogen? opnieuw).\nVolgende: {nxt}")

    def show_live(self):
        t = time.perf_counter() - self.t0
        quiet = self.silent(time.perf_counter())
        parts = []
        for q in self.poses:
            r = self.rate[q.name]
            hz = (len(r) - 1) / (r[-1] - r[0]) if len(r) > 5 and r[-1] > r[0] and q.name not in quiet else 0.0
            fresh = self.recent[q.name] and t - self.recent[q.name][-1][0] < 0.5
            pos = f"x {self.recent[q.name][-1][1]:+.2f}  y {self.recent[q.name][-1][2]:.2f}" if fresh else "  geen doel        "
            state = "OK " if hz > 8 else "GEEN DATA"
            parts.append(f"radar {q.name} {q.port:6s} {hz:4.1f}/s {state}  {pos}")
        self.l_live.config(text="\n".join(parts), fg=OK if all("OK" in p for p in parts) else WARN)

    # ── end ──────────────────────────────────────────────────────────────────
    def finish(self):
        self.state = "done"
        self.fh.flush(); self.fh.close()
        self.root.unbind("<Prior>"); self.root.unbind("<Tab>"); self.root.unbind("<Return>")
        for r in self.readers.values():
            r.close()
        msg = f"Opname klaar: {self.out}"
        if self.analyse:
            cmd = [sys.executable, str(Path(__file__).with_name("radar_array_analyse.py")), str(self.out), "--truth", plans.truth_arg(self.setup), "--align"]
            res = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8")
            tail = "\n".join(res.stdout.strip().split("\n")[-6:])
            msg += f"\n\nAnalyse:\n{tail}\n\nVolledige uitvoer: {self.out.with_suffix('.txt')}"
            self.out.with_suffix(".txt").write_text(res.stdout + res.stderr, encoding="utf-8")
        self.l_step.config(text="KLAAR"); self.l_text.config(text=msg, font=("Consolas", 20)); self.l_count.config(text="")
        self.l_next.config(text="Dit venster sluit over 60 s vanzelf (of eerder met Esc / PageDown). Volgende opstelling: verzet de radars en start het volgende commando.")
        self.root.bind("<Next>", lambda e: self.stop())
        self.root.after(60000, self.stop)

    def stop(self):
        if not self.fh.closed:
            if self.state == "done":
                self.commit()                            # a take that ticked off is kept
            self.fh.flush(); self.fh.close()
            for r in self.readers.values():
                try: r.close()
                except Exception: pass
        self.root.destroy()


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--setup", required=True, choices=plans.ORDER, help="which set-up of docs/proef-radars-opstelling-2026-09.md")
    ap.add_argument("--ports", required=True, help="A=COM8,B=COM9,C=COM10 (only the radars the set-up uses); COM8@9600 for another baud rate")
    ap.add_argument("--out", default=None)
    ap.add_argument("--note", default="")
    ap.add_argument("--no-analyse", action="store_true")
    ap.add_argument("--flip", default="", help="radars mounted upside down, e.g. B or B,C: their x is mirrored")
    ap.add_argument("--spacing", type=float, default=None, help="set-up 1 with another distance between the radars (m), e.g. 0.78")
    a = ap.parse_args()
    ports = dict(p.split("=") for p in a.ports.split(","))
    setup = plans.SETUPS[a.setup]
    if a.spacing:
        setup = plans.with_spacing(setup, a.spacing)
    missing = [n for n in setup["radars"] if n not in ports]
    if missing:
        sys.exit(f"opstelling {a.setup} gebruikt radar {', '.join(missing)}: geef de poort met --ports (A=COM8,B=COM9,C=COM10)")
    out = Path(a.out) if a.out else Path(__file__).resolve().parent.parent / "recordings" / time.strftime(f"array_opstelling{a.setup}_%Y%m%d_%H%M%S.csv")
    flip = frozenset(n.strip() for n in a.flip.split(",") if n.strip())
    note = a.note + (f" flip={','.join(sorted(flip))}" if flip else "")
    s = Session(a.setup, setup, ports, out, note, not a.no_analyse, flip)
    s.root.mainloop()


if __name__ == "__main__":
    main()
