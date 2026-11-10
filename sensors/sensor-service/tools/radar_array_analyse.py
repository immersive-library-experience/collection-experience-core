"""Analyse a recording of tools/radar_array_record.py: what do two or three radars, placed apart or
crossed, buy against the drift of one?

    python tools/radar_array_analyse.py recordings/array_<time>.csv [--truth "1:0,2;2:1,2;3:2,2"] [--align]

Per labelled standing spot, for x (sideways) and y (forward): the spread of every radar, split into
`wander` (the slow drift: spread of the 1-second means) and `fast`; then three fusions: the plain
average, the RADIAL fusion (every radar trusted along its line of sight, distrusted across it: this is
what a crossed radar adds) and the position from the ranges alone (multilateration: what radars
metres apart add); how the radars' errors move together (rho); and with --truth the offset from the
taped markers. --align first estimates each radar's yaw error from the walking parts (laid over
radar A) and corrects it. A PNG with the top view and x over time lands next to the CSV.
"""
from __future__ import annotations

import argparse
import csv
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from collectionkit_sensors import radar_array as ra  # noqa: E402
from collectionkit_sensors import radar_pair as rp  # noqa: E402


def load(path: Path):
    meta, rows = {}, []
    with path.open(encoding="utf-8") as fh:
        first = fh.readline()
        if first.startswith("#"):
            for part in first[1:].split():
                if "=" in part:
                    k, v = part.split("=", 1); meta[k] = v
        else:
            fh.seek(0)
        for r in csv.DictReader(fh):
            rows.append(r)
    return meta, rows


def series(rows, radar):
    """Time series of the radar's primary target in its own frame, plus every frame time."""
    t, x, y, frames_t = [], [], [], []
    seen = set()
    for r in rows:
        if r["radar"] != radar:
            continue
        if r["frame"] not in seen:
            seen.add(r["frame"]); frames_t.append(float(r["t"]))
        if r["primary"] == "1":
            t.append(float(r["t"])); x.append(float(r["x"])); y.append(float(r["y"]))
    return np.array(t), np.array(x), np.array(y), np.array(frames_t)


def picked_on_grid(rows, poses, grid, keep):
    """Choose every radar's target again, on the grid, with ra.pick_consistent (the ranges of the
    chosen targets must meet in one point) instead of the recorder's choice, which stuck to whatever
    target came first. Only where `keep` is true (the labelled parts: it is a search per sample).
    Returns per radar (x, y) in its own frame on the grid, NaN where it has no chosen target."""
    frames = {q.name: {} for q in poses}
    for r in rows:
        if r["radar"] in frames and r["slot"] != "-1" and r["x"]:
            frames[r["radar"]].setdefault(int(r["frame"]), [float(r["t"]), []])[1].append((float(r["x"]), float(r["y"])))
        elif r["radar"] in frames:
            frames[r["radar"]].setdefault(int(r["frame"]), [float(r["t"]), []])
    tl = {n: (np.array([v[0] for v in f.values()]), [v[1] for v in f.values()]) for n, f in frames.items()}
    for n, (t, c) in tl.items():
        order = np.argsort(t); tl[n] = (t[order], [c[i] for i in order])
    out = {q.name: np.full((len(grid), 2), np.nan) for q in poses}
    prev, prev_t = None, -1e9
    for k in np.flatnonzero(keep):
        g = grid[k]; cands = []
        for q in poses:
            t, c = tl[q.name]
            i = np.searchsorted(t, g, side="right") - 1
            cands.append(c[i] if i >= 0 and g - t[i] < 0.25 else [])
        choice, point = ra.pick_consistent(cands, poses, prev if g - prev_t < 1.0 else None)
        for q, cs, j in zip(poses, cands, choice):
            if j is not None:
                out[q.name][k] = cs[j]
        if point is not None:
            prev, prev_t = point, g
    return out


def labels_on(rows, grid):
    t = np.array([float(r["t"]) for r in rows]); lab = [r["label"] for r in rows]
    idx = np.clip(np.searchsorted(t, grid), 0, len(t) - 1)
    out = np.array([lab[i] for i in idx], dtype=object)
    changes = np.flatnonzero(out[1:] != out[:-1]) + 1
    for c in changes:                                   # the second around a key press belongs to neither label
        out[max(0, c - 10): c + 10] = ""
    return out.astype(str)


def line(name, d, unit=100.0):
    return (f"    {name:<24s} spreiding {d['std'] * unit:5.1f}   wander {d['wander'] * unit:5.1f}   snel {d['fast'] * unit:5.1f}   "
            f"top-top {d['p2p'] * unit:5.1f} cm   aanwezig {d['present'] * 100:3.0f}%")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv")
    ap.add_argument("--truth", default="", help='floor markers in metres, floor plan: "1:x,y;2:x,y"')
    ap.add_argument("--align", action="store_true", help="estimate each radar's yaw error from the walking parts and correct it")
    ap.add_argument("--poses", default=None, help="override the radars' poses from the header: 'A:x,y,yaw;B:x,y,yaw;...' (after a wrong order or spacing)")
    ap.add_argument("--sigma-range", type=float, default=0.03, help="assumed range noise (m) for the radial fusion")
    ap.add_argument("--sigma-bearing", type=float, default=4.0, help="assumed bearing noise (deg) for the radial fusion")
    ap.add_argument("--pick", choices=["consistent", "recorded"], default="consistent",
                    help="consistent (default): choose every radar's target again so that the ranges meet; recorded: the recorder's choice")
    ap.add_argument("--no-plot", action="store_true")
    a = ap.parse_args()
    path = Path(a.csv)
    meta, rows = load(path)
    if not rows:
        sys.exit("empty recording")
    poses = ra.parse_poses(meta["radars"])
    if a.poses:
        given = {}
        for part in filter(None, a.poses.split(";")):
            name, _, nums = part.partition(":"); v = [float(c) for c in nums.split(",")] + [0.0, 0.0]
            given[name.strip()] = v
        poses = [ra.Pose(q.name, q.port, *given[q.name][:3]) if q.name in given else q for q in poses]
        print("  poses overridden:", "; ".join(f"{q.name} ({q.x:g},{q.y:g}) yaw {q.yaw_deg:+g}" for q in poses))
    names = [q.name for q in poses]
    t_all = np.array([float(r["t"]) for r in rows])
    grid = np.arange(t_all.min(), t_all.max(), 0.1)
    lab = labels_on(rows, grid)
    truth = {}
    for part in filter(None, a.truth.split(";")):
        k, v = part.split(":"); truth["p" + k.strip()] = tuple(float(c) for c in v.split(","))

    own = {}
    for q in poses:
        t, x, y, ft = series(rows, q.name)
        own[q.name] = {"x": rp.resample(t, x, grid), "y": rp.resample(t, y, grid), "ft": ft}
    if a.pick == "consistent":
        picked = picked_on_grid(rows, poses, grid, lab != "")
        for q in poses:
            own[q.name]["x"], own[q.name]["y"] = picked[q.name][:, 0], picked[q.name][:, 1]
    print(f"{path.name}: {grid[-1] - grid[0]:.0f} s, {len(poses)} radars, {meta.get('note', '')}")
    print(f"  doelkeuze: {'opnieuw gekozen, de afstanden moeten in een punt samenvallen (alleen gelabelde stukken)' if a.pick == 'consistent' else 'zoals opgenomen'}")
    for q in poses:
        ft = own[q.name]["ft"]
        hz = (len(ft) - 1) / (ft[-1] - ft[0]) if len(ft) > 1 else 0.0
        extra = sum(1 for r in rows if r["radar"] == q.name and r["primary"] == "0" and r["slot"] != "-1")
        print(f"  radar {q.name} ({q.port}) at ({q.x:.2f}, {q.y:.2f}) yaw {q.yaw_deg:+.0f}: {hz:.1f} frames/s, doel aanwezig "
              f"{np.mean(~np.isnan(own[q.name]['x'])) * 100:.0f}%, {extra} extra doelen in {len(ft)} frames ({extra / max(len(ft), 1):.2f} per frame)")

    # world positions per radar; optional yaw alignment on the walking parts, against radar A
    def world_of(q, yaw_extra=0.0):
        qq = ra.Pose(q.name, q.port, q.x, q.y, q.yaw_deg + yaw_extra)
        return ra.to_world(own[q.name]["x"], own[q.name]["y"], qq)
    corr = {q.name: 0.0 for q in poses}
    if a.align:
        walk = lab == "walk"
        ax_, ay_ = world_of(poses[0])
        for q in poses[1:]:
            wx, wy = world_of(q)
            # yaw that lays this radar's walk (about its own position) over A's walk; only the samples
            # where both radars plausibly see the same person: further than 1 m from both, and the two
            # ranges to the person agreeing within 40 cm (a radar locked on a nearby object drops out)
            ra_ = np.hypot(ax_ - q.x, ay_ - q.y); rq = np.hypot(wx - q.x, wy - q.y)
            m = walk & ~np.isnan(wx) & ~np.isnan(ax_) & (own[q.name]["y"] > 1.0) & (own[poses[0].name]["y"] > 1.0) & (np.abs(ra_ - rq) < 0.4)
            if m.sum() >= 20:
                d = ra.yaw_from_walk(wx[m] - q.x, wy[m] - q.y, ax_[m] - q.x, ay_[m] - q.y)
                if abs(d) <= 35:
                    corr[q.name] = d
                    print(f"  uitlijning: radar {q.name} {d:+.1f} graden gedraaid t.o.v. A (op {m.sum() / 10:.0f} s bruikbaar lopen) -> gecorrigeerd")
                else:
                    print(f"  uitlijning: radar {q.name} zou {d:+.1f} graden zijn: ongeloofwaardig, NIET gecorrigeerd (staat de radar wel op de opgegeven plek?)")
            else:
                print(f"  uitlijning: te weinig bruikbare loopdata voor radar {q.name} ({m.sum() / 10:.0f} s)")
    W = np.array([np.c_[world_of(q, corr[q.name])] for q in poses])        # n_radars x n x 2
    R = np.array([np.hypot(own[q.name]["x"], own[q.name]["y"]) for q in poses])

    found = [k for k in dict.fromkeys(lab) if k.startswith("p") or k == "stand"]
    summary = []
    for k in found:
        m = lab == k
        if m.sum() < 30:
            continue
        tt = grid[m]
        mean = ra.fuse_mean(W[:, m])
        radial = ra.fuse_radial(W[:, m], poses, a.sigma_range, a.sigma_bearing)
        ranges = ra.fuse_ranges(R[:, m], poses, start=mean)
        centre = np.nanmean(mean, axis=0)
        gain = ra.range_gain(poses, centre) if not np.isnan(centre).any() else float("nan")
        print(f"\n[{k}]  {m.sum() / 10:.0f} s, rond ({centre[0]:.2f}, {centre[1]:.2f}); rekgetal van de afstanden hier {gain:.1f}")
        for axis, col in (("x", 0), ("y", 1)):
            print(f"  {axis} ({'zijwaarts' if axis == 'x' else 'voorwaarts'}):")
            d = {q.name: rp.describe(tt, W[i, m, col]) for i, q in enumerate(poses)}
            for q in poses:
                print(line(f"radar {q.name}", d[q.name]))
            dm, dr, dg = rp.describe(tt, mean[:, col]), rp.describe(tt, radial[:, col]), rp.describe(tt, ranges[:, col])
            print(line("gemiddelde", dm)); print(line("radiaal gewogen", dr)); print(line("alleen afstanden", dg))
            best = max(min(v["std"] for v in d.values()), 1e-4)   # a frozen target has zero spread
            pairs = []
            for i in range(len(poses)):
                for j in range(i + 1, len(poses)):
                    pairs.append(f"{names[i]}{names[j]} {rp.correlation(W[i, m, col], W[j, m, col]):+.2f}")
            print(f"    fouten bewegen samen (rho): {'  '.join(pairs)};  gemiddelde x{dm['std'] / best:.2f}, radiaal x{dr['std'] / best:.2f}, afstanden x{dg['std'] / best:.2f} van de beste radar")
            if axis == "x":
                summary.append((k, best, dm["std"], dr["std"], dg["std"], min(v["wander"] for v in d.values()), dm["wander"], dr["wander"]))
        if k in truth:
            for i, q in enumerate(poses):
                print(f"    radar {q.name} naast de markering: x {(np.nanmean(W[i, m, 0]) - truth[k][0]) * 100:+.0f} cm, y {(np.nanmean(W[i, m, 1]) - truth[k][1]) * 100:+.0f} cm")
            for nm, v in (("gemiddelde", mean), ("radiaal", radial), ("afstanden", ranges)):
                print(f"    {nm} naast de markering: x {(np.nanmean(v[:, 0]) - truth[k][0]) * 100:+.0f} cm, y {(np.nanmean(v[:, 1]) - truth[k][1]) * 100:+.0f} cm")

    m = lab == "walk"
    if m.sum() >= 50:
        print(f"\n[walk]  {m.sum() / 10:.0f} s: jitter van x rond de eigen 1-seconde-trend")
        def jitter(v):
            v = np.asarray(v, dtype=float); out = np.full(len(v), np.nan)
            for i in range(len(v)):
                w = v[max(0, i - 5): i + 6]
                if np.isnan(v[i]) or np.isnan(w).sum() > 3:
                    continue
                c = np.arange(len(w))[~np.isnan(w)]
                out[i] = v[i] - np.polyval(np.polyfit(c, w[~np.isnan(w)], 1), min(i, 5))
            return float(np.nanstd(out))
        for i, q in enumerate(poses):
            print(f"    radar {q.name}: {jitter(W[i, m, 0]) * 100:.1f} cm")
        print(f"    gemiddelde: {jitter(ra.fuse_mean(W[:, m])[:, 0]) * 100:.1f} cm   radiaal: {jitter(ra.fuse_radial(W[:, m], poses, a.sigma_range, a.sigma_bearing)[:, 0]) * 100:.1f} cm")

    if summary:
        arr = np.array([r[1:] for r in summary], dtype=float)
        mn = np.nanmean(arr, axis=0)
        print(f"\nOVER {len(summary)} PLEKKEN, zijwaarts: beste radar {mn[0] * 100:.1f} / gemiddelde {mn[1] * 100:.1f} / radiaal {mn[2] * 100:.1f} / afstanden {mn[3] * 100:.1f} cm;"
              f" wander beste radar {mn[4] * 100:.1f} / gemiddelde {mn[5] * 100:.1f} / radiaal {mn[6] * 100:.1f} cm")
        print("  Lezen: een wander van een fusie ruim onder de beste radar = die opstelling helpt tegen het driften;"
              " rho dicht bij +1 = de radars driften samen en middelen helpt niet, maar een gekruiste radar kan dan nog wel helpen.")

    if not a.no_plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14, 6))
        colours = ["#1f77b4", "#ff7f0e", "#2ca02c", "#9467bd"]
        still = np.isin(lab, found)
        for i, q in enumerate(poses):
            ax1.scatter(W[i, still, 0], W[i, still, 1], s=4, alpha=0.35, color=colours[i % 4], label=f"radar {q.name}")
            ax2.plot(grid[still], W[i, still, 0], ".", ms=2, color=colours[i % 4], label=f"radar {q.name}")
            ax1.plot(q.x, q.y, "s", color=colours[i % 4], ms=9)
            d = ra.look_direction(q); ax1.annotate("", xy=(q.x + 0.4 * d[0], q.y + 0.4 * d[1]), xytext=(q.x, q.y), arrowprops=dict(arrowstyle="->", color=colours[i % 4]))
        radial = ra.fuse_radial(W, poses, a.sigma_range, a.sigma_bearing)
        ax1.scatter(radial[still, 0], radial[still, 1], s=4, alpha=0.5, color="black", label="radiaal gewogen")
        ax2.plot(grid[still], radial[still, 0], ".", ms=2, color="black", label="radiaal gewogen")
        for k, (x, y) in truth.items():
            ax1.plot(x, y, "r+", ms=14, mew=2); ax1.annotate(k, (x, y), textcoords="offset points", xytext=(6, 6), color="red")
        ax1.set_aspect("equal"); ax1.set_xlabel("x zijwaarts (m)"); ax1.set_ylabel("y voorwaarts (m)"); ax1.set_title("bovenaanzicht, stilstaan (vierkant = radar, pijl = kijkrichting)"); ax1.legend(markerscale=3)
        ax1.grid(alpha=0.3); ax2.grid(alpha=0.3)
        ax2.set_xlabel("tijd (s)"); ax2.set_ylabel("x zijwaarts (m)"); ax2.set_title("zijwaartse positie tijdens stilstaan")
        out = path.with_suffix(".png"); fig.tight_layout(); fig.savefig(out, dpi=140)
        print(f"\nplot: {out}")


if __name__ == "__main__":
    main()
