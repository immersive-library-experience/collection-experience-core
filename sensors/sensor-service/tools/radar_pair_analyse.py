"""Analyse a recording of tools/radar_pair_record.py: what does the second radar buy?

    python tools/radar_pair_analyse.py recordings/pair_20260922_101500.csv [--truth "1:-1.0,1.5;2:0,1.5;3:1.0,1.5"]

Per labelled standing spot it prints, for x (sideways) and y (distance): the spread of radar A, of B, of
their plain average and of the inverse-variance average, split into `wander` (the slow drift you see on
screen: spread of the 1-second means) and `fast` (what smoothing removes anyway); how strongly the two
radars' errors move together (rho) and what averaging can therefore give at best; the range-only
position; and with --truth the offset from the taped floor markers. For walking it compares the jitter
around the 1-second trend. A PNG with the top view and x over time lands next to the CSV.
"""
from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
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
    """Time series of the radar's primary target, plus the time of every frame (for drop-outs)."""
    t, x, y, rng, frames_t = [], [], [], [], []
    seen = set()
    for r in rows:
        if r["radar"] != radar:
            continue
        key = r["frame"]
        if key not in seen:
            seen.add(key); frames_t.append(float(r["t"]))
        if r["primary"] == "1":
            t.append(float(r["t"])); x.append(float(r["wx"])); y.append(float(r["wy"]))
            rng.append((float(r["x"]) ** 2 + float(r["y"]) ** 2) ** 0.5)
    return np.array(t), np.array(x), np.array(y), np.array(rng), np.array(frames_t)


def labels_on(rows, grid):
    t = np.array([float(r["t"]) for r in rows]); lab = [r["label"] for r in rows]
    idx = np.clip(np.searchsorted(t, grid), 0, len(t) - 1)
    out = np.array([lab[i] for i in idx], dtype=object)
    # the second around a key press belongs to neither label: you were still walking to the spot
    changes = np.flatnonzero(out[1:] != out[:-1]) + 1
    for c in changes:
        out[max(0, c - 10): c + 10] = ""
    return out.astype(str)


def line(name, d, unit=100.0):
    return (f"    {name:<22s} spread {d['std'] * unit:5.1f}   wander {d['wander'] * unit:5.1f}   fast {d['fast'] * unit:5.1f}   "
            f"peak-peak {d['p2p'] * unit:5.1f} cm   present {d['present'] * 100:3.0f}%")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv")
    ap.add_argument("--truth", default="", help='floor markers in metres, world frame: "1:x,y;2:x,y"')
    ap.add_argument("--no-align", action="store_true", help="do not lay B over A with the fitted rotation/shift before fusing")
    ap.add_argument("--no-plot", action="store_true")
    a = ap.parse_args()
    path = Path(a.csv)
    meta, rows = load(path)
    if not rows:
        sys.exit("empty recording")
    baseline = float(meta.get("baseline", 0.35))
    radars = sorted({r["radar"] for r in rows})
    t_all = np.array([float(r["t"]) for r in rows])
    grid = np.arange(t_all.min(), t_all.max(), 0.1)
    lab = labels_on(rows, grid)
    truth = {}
    for part in filter(None, a.truth.split(";")):
        k, v = part.split(":"); truth["p" + k.strip()] = tuple(float(c) for c in v.split(","))

    s = {n: series(rows, n) for n in radars}
    g = {n: {"x": rp.resample(s[n][0], s[n][1], grid), "y": rp.resample(s[n][0], s[n][2], grid),
             "r": rp.resample(s[n][0], s[n][3], grid)} for n in radars}
    print(f"{path.name}: {grid[-1] - grid[0]:.0f} s, baseline {baseline:.2f} m, {meta.get('note', '')}")
    for n in radars:
        ft = s[n][4]
        hz = (len(ft) - 1) / (ft[-1] - ft[0]) if len(ft) > 1 else 0.0
        extra = sum(1 for r in rows if r["radar"] == n and r["primary"] == "0" and r["slot"] != "-1")
        print(f"  radar {n}: {hz:.1f} frames/s, target present {np.mean(~np.isnan(g[n]['x'])) * 100:.0f}% of the time, "
              f"{extra} extra targets in {len(ft)} frames ({extra / max(len(ft), 1):.2f} per frame)")

    pair = len(radars) == 2
    if pair:
        rot, tx, ty, rms = rp.rigid_fit(np.c_[g["B"]["x"], g["B"]["y"]], np.c_[g["A"]["x"], g["A"]["y"]])
        print(f"  B laid over A: rotate {rot:+.1f} deg, shift x {tx * 100:+.0f} cm, y {ty * 100:+.0f} cm, remaining rms {rms * 100:.0f} cm"
              "   (a mounting difference, or each radar seeing another part of the body)")
        if not a.no_align and not np.isnan(rms):
            bx, by = rp.to_world(g["B"]["x"], g["B"]["y"], 0.0, rot)
            g["B"]["x"], g["B"]["y"] = bx + tx, by + ty

    found = [k for k in dict.fromkeys(lab) if k.startswith("p") or k == "stand"]
    summary = []
    for k in found:
        m = lab == k
        if m.sum() < 30:
            continue
        tt = grid[m]
        print(f"\n[{k}]  {m.sum() / 10:.0f} s")
        for axis in ("x", "y"):
            print(f"  {axis} ({'sideways' if axis == 'x' else 'distance'}):")
            d = {n: rp.describe(tt, g[n][axis][m]) for n in radars}
            for n in radars:
                print(line(f"radar {n}", d[n]))
            if pair:
                av = rp.fuse_mean(g["A"][axis][m], g["B"][axis][m])
                wv = rp.fuse_weighted(g["A"][axis][m], g["B"][axis][m], d["A"]["std"] ** 2, d["B"]["std"] ** 2)
                da, dw = rp.describe(tt, av), rp.describe(tt, wv)
                print(line("average", da)); print(line("weighted average", dw))
                rho = rp.correlation(g["A"][axis][m], g["B"][axis][m])
                best = min(d["A"]["std"], d["B"]["std"])
                print(f"    errors move together: rho {rho:+.2f} -> averaging can reach x{rp.expected_gain(rho):.2f} of one radar; "
                      f"measured x{da['std'] / best:.2f} against the better radar, x{da['wander'] / min(d['A']['wander'], d['B']['wander']):.2f} on the wander")
                if axis == "x":
                    summary.append((k, d["A"]["std"], d["B"]["std"], da["std"], d["A"]["wander"], d["B"]["wander"], da["wander"], rho))
        if pair:
            trx, _ = rp.trilaterate(g["A"]["r"][m], g["B"]["r"][m], baseline)
            print(line("x from ranges only", rp.describe(tt, trx)))
        if k in truth:
            for n in radars:
                print(f"    radar {n} off the marker by x {(np.nanmean(g[n]['x'][m]) - truth[k][0]) * 100:+.0f} cm, y {(np.nanmean(g[n]['y'][m]) - truth[k][1]) * 100:+.0f} cm")

    m = lab == "walk"
    if m.sum() >= 50:
        print(f"\n[walk]  {m.sum() / 10:.0f} s: jitter of x around its own 1-second trend")
        def jitter(v):
            v = np.asarray(v, dtype=float); out = np.full(len(v), np.nan)
            for i in range(len(v)):
                w = v[max(0, i - 5): i + 6]
                if np.isnan(v[i]) or np.isnan(w).sum() > 3:
                    continue
                c = np.arange(len(w))[~np.isnan(w)]
                out[i] = v[i] - np.polyval(np.polyfit(c, w[~np.isnan(w)], 1), min(i, 5))
            return float(np.nanstd(out))
        for n in radars:
            print(f"    radar {n}: {jitter(g[n]['x'][m]) * 100:.1f} cm")
        if pair:
            print(f"    average: {jitter(rp.fuse_mean(g['A']['x'][m], g['B']['x'][m])) * 100:.1f} cm")

    if pair and summary:
        arr = np.array([r[1:] for r in summary], dtype=float)
        mean = np.nanmean(arr, axis=0)
        print(f"\nOVER {len(summary)} SPOTS, sideways: spread A {mean[0] * 100:.1f} / B {mean[1] * 100:.1f} / average {mean[2] * 100:.1f} cm;"
              f" wander A {mean[3] * 100:.1f} / B {mean[4] * 100:.1f} / average {mean[5] * 100:.1f} cm; rho {mean[6]:+.2f}")
        print("  Reading it: a wander of the average well below both radars means the second radar helps against drift;"
              " rho near +1 means both drift together (same cause: the body, the room) and averaging cannot help.")

    if not a.no_plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 5.5))
        colours = {"A": "#1f77b4", "B": "#ff7f0e"}
        still = np.isin(lab, found)
        for n in radars:
            ax1.scatter(g[n]["x"][still], g[n]["y"][still], s=4, alpha=0.35, color=colours[n], label=f"radar {n}")
            ax2.plot(grid[still], g[n]["x"][still], ".", ms=2, color=colours[n], label=f"radar {n}")
        if pair:
            av = rp.fuse_mean(g["A"]["x"], g["B"]["x"]); avy = rp.fuse_mean(g["A"]["y"], g["B"]["y"])
            ax1.scatter(av[still], avy[still], s=4, alpha=0.5, color="black", label="average")
            ax2.plot(grid[still], av[still], ".", ms=2, color="black", label="average")
        for k, (x, y) in truth.items():
            ax1.plot(x, y, "r+", ms=14, mew=2); ax1.annotate(k, (x, y), textcoords="offset points", xytext=(6, 6), color="red")
        ax1.set_aspect("equal"); ax1.set_xlabel("x sideways (m)"); ax1.set_ylabel("y distance (m)"); ax1.set_title("top view, standing spots"); ax1.legend(markerscale=3)
        ax1.grid(alpha=0.3); ax2.grid(alpha=0.3)
        ax2.set_xlabel("time (s)"); ax2.set_ylabel("x sideways (m)"); ax2.set_title("sideways position while standing still")
        out = path.with_suffix(".png"); fig.tight_layout(); fig.savefig(out, dpi=140)
        print(f"\nplot: {out}")


if __name__ == "__main__":
    main()
