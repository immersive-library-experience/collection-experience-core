"""The set-ups of the radar-array trial (docs/proef-radars-opstelling-2026-09.md), in one place: where
the radars stand, where the floor markers are, and the steps of the measurement. The guided recorder
(tools/radar_array_session.py) runs them; this file also draws the floor plans for the protocol:

    python tools/radar_array_plans.py --figures ../../docs/proef-radars     # one PNG per set-up + the yaw example
    python tools/radar_array_plans.py --list                                 # set-ups, poses, markers, commands

Floor plan: x to the right, y forward, as seen from behind radar A; radar A at the origin looking
along +y. yaw 0 = looking along +y, +90 = turned to its left (looking along -x).
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

WALK_S = 40          # seconds of walking in front of the radars (for the yaw alignment)
STAND_S = 12         # seconds standing still on a marker: ~10 one-second means once the edges are cut,
                     # enough for the wander (the slow drift the 1-s means show); 20 s bought nothing

# radars: letter -> (x, y, yaw); markers: number -> (x, y); note: what the set-up is for
SETUPS = {
    "0": dict(
        title="Referentie: alleen radar A",
        radars={"A": (0.0, 0.0, 0.0)},
        markers={1: (0.0, 1.5), 2: (0.0, 2.5), 3: (1.0, 2.0), 4: (0.0, 4.0)},
        connected="Alleen radar A aan de USB. Radar B en C: USB-stekker eruit (geen stroom, dus geen zender).",
        why="De maat waar alles tegen wordt afgezet: wat doet een radar in zijn eentje op deze plekken.",
    ),
    "0b": dict(
        title="Referentie met storing: radar A opgenomen, B en C zenden mee",
        radars={"A": (0.0, 0.0, 0.0)},
        markers={1: (0.0, 1.5), 2: (0.0, 2.5), 3: (1.0, 2.0), 4: (0.0, 4.0)},
        connected="Radar A aan de USB en opgenomen. Radar B en C ook aan de USB (ze krijgen stroom en zenden), "
                  "maar staan niet in het commando: ze worden niet opgenomen. Zet B en C op 1 m links en rechts van A.",
        why="Zelfde plekken als 0: is de ruis van A anders als er twee zenders naast staan (zelfde 24 GHz-band)?",
    ),
    "2r": dict(
        title="Twee radars op een rij, 1 m tussenruimte (alleen afstanden, zoals de service)",
        radars={"A": (0.0, 0.0, 0.0), "B": (1.0, 0.0, 0.0)},
        markers={1: (0.5, 1.5), 2: (0.5, 2.5), 3: (0.5, 4.0), 4: (0.0, 2.0), 5: (1.0, 2.0), 6: (0.5, 6.0)},
        connected="Twee radars aan de USB, links = A, rechts = B, even hoog, evenwijdig gericht.",
        why="De opstelling van --radar-array: hoe goed zijn de afstanden alleen, en waar zitten spookdoelen?",
    ),
    "hoek": dict(
        title="Hoektest: een radar, stilstaan tegenover wiegen, 1 m links en rechts op 2 m",
        radars={"A": (0.0, 0.0, 0.0)},
        markers={1: (-1.0, 2.0), 2: (-1.0, 2.0), 3: (1.0, 2.0), 4: (1.0, 2.0)},
        connected="Alleen de radar die je test aan de USB; geef hem op als A.",
        why="23-09: stilstaand gaf de radar +4 graden waar +27 hoort, lopend wel tot +33. Ligt het aan het stilstaan?",
        steps=[("p1", 20, "Sta STIL 1 m links, 2 m voor de radar (markering 1), 20 s."),
               ("p2", 20, "Zelfde plek: wieg langzaam heen en weer, voeten op hun plek, 20 s."),
               ("p3", 20, "Sta STIL 1 m rechts, 2 m voor de radar (markering 3), 20 s."),
               ("p4", 20, "Zelfde plek: wieg langzaam heen en weer, voeten op hun plek, 20 s.")],
    ),
    "1": dict(
        title="Rij: A, B, C naast elkaar, 1 m tussenruimte, alle drie dezelfde kant op",
        radars={"A": (0.0, 0.0, 0.0), "B": (1.0, 0.0, 0.0), "C": (2.0, 0.0, 0.0)},
        markers={1: (1.0, 1.5), 2: (1.0, 2.5), 3: (1.0, 4.0), 4: (0.0, 2.0), 5: (2.0, 2.0), 6: (1.0, 6.0)},
        connected="Alle drie aan de USB en opgenomen. Op een rechte tapelijn, 1,00 m hart op hart, even hoog, evenwijdig gericht.",
        why="Drijven drie radars onafhankelijk (middelen helpt) of samen (niet)? En staan ze ver genoeg uit elkaar "
            "om de positie uit de afstanden alleen te halen?",
    ),
    "2": dict(
        title="Kruis: A en B 2 m uit elkaar, C er haaks op",
        radars={"A": (0.0, 0.0, 0.0), "B": (2.0, 0.0, 0.0), "C": (3.5, 2.0, 90.0)},
        markers={1: (1.0, 1.5), 2: (1.0, 2.5), 3: (1.0, 3.5), 4: (0.0, 2.0), 5: (2.0, 2.0), 6: (1.0, 5.0)},
        connected="Alle drie aan de USB en opgenomen. A en B op de tapelijn, 2,00 m hart op hart, langs +y. "
                  "C rechts, 3,50 m rechts van A en 2,00 m naar voren, een kwartslag naar links gedraaid: hij kijkt "
                  "naar de plekken tussen A en B (langs -x).",
        why="De haakse radar meet met zijn nauwkeurige afstandsas precies de zijwaartse positie die A en B slecht meten.",
    ),
    "3": dict(
        title="Etalage-geometrie: A en B tegen de 'ruit', C aan het eind van de ruit kijkt langs het glas",
        radars={"A": (0.0, 0.0, 0.0), "B": (2.0, 0.0, 0.0), "C": (4.0, 0.3, 90.0)},
        markers={1: (1.0, 0.5), 2: (1.0, 1.0), 3: (1.0, 1.5), 4: (1.0, 2.5), 5: (0.0, 1.0), 6: (2.0, 1.0), 7: (0.0, 2.5), 8: (2.0, 2.5)},
        connected="De tapelijn is de ruit. A en B ertegenaan, 2,00 m uit elkaar, kijkend de 'straat' op (+y). C aan het "
                  "rechter uiteinde van de ruit, 4,00 m rechts van A en 0,30 m voor de lijn, een kwartslag naar links "
                  "gedraaid: hij kijkt langs de ruit (langs -x).",
        why="Dit is de opstelling voor de etalage: een radar aan het eind van de pui die langs het glas kijkt; zijn "
            "afstand tot de bezoeker is dan de plek langs de ruit. Plekken op 0,5 tot 2,5 m voor het glas.",
    ),
    "4": dict(
        title="Twee personen in het kruis: een staat stil op 2, de ander loopt erlangs",
        radars={"A": (0.0, 0.0, 0.0), "B": (2.0, 0.0, 0.0), "C": (3.5, 2.0, 90.0)},
        markers={2: (1.0, 2.5)},
        connected="Als opstelling 2, niets verzetten.",
        why="Blijven de radars bij de stilstaande persoon als er iemand langsloopt, of springen ze over?",
        two_persons=True,
    ),
    "5": dict(
        title="Afstandsladder in het kruis: 1 tot 6 m recht voor het midden",
        radars={"A": (0.0, 0.0, 0.0), "B": (2.0, 0.0, 0.0), "C": (3.5, 2.0, 90.0)},
        markers={1: (1.0, 1.0), 2: (1.0, 2.0), 3: (1.0, 3.0), 4: (1.0, 4.0), 5: (1.0, 5.0), 6: (1.0, 6.0)},
        connected="Als opstelling 2, niets verzetten.",
        why="De hoekfout groeit met de afstand, de afstandsfout niet: waar neemt de haakse radar het over?",
    ),
}

ORDER = ["0", "0b", "1", "2", "3", "4", "5", "2r", "hoek"]


def with_spacing(setup: dict, spacing: float) -> dict:
    """The same set-up with the radars (a row along x, 1 m apart in the plan) at another spacing; the
    markers scale with it, so 'the middle' stays the middle."""
    k = spacing / 1.0
    out = dict(setup)
    out["radars"] = {n: (x * k, y, yaw) for n, (x, y, yaw) in setup["radars"].items()}
    out["markers"] = {n: (x * k, y) for n, (x, y) in setup["markers"].items()}
    out["title"] = setup["title"].replace("1 m tussenruimte", f"{spacing:g} m tussenruimte")
    return out


def radars_arg(setup: dict, ports: dict[str, str]) -> str:
    """The --radars value for a set-up, with the laptop's ports filled in."""
    return ";".join(f"{ports[name]}:{x:g},{y:g},{yaw:g}" for name, (x, y, yaw) in setup["radars"].items())


def truth_arg(setup: dict) -> str:
    return ";".join(f"{n}:{x:g},{y:g}" for n, (x, y) in sorted(setup["markers"].items()))


def steps(setup: dict) -> list[dict]:
    """The measurement as a list of timed steps; the label of each step is what the analysis groups on."""
    out = [dict(label="", seconds=0, text="Controleer de radars: alle regels onderin moeten groen zijn en bewegen.\n"
                                            "Sta zelf NIET in beeld. Klaar? PageDown.")]
    if setup.get("steps"):                              # a set-up with its own steps (the angle test)
        return out + [dict(label=lab, seconds=sec, text=txt) for lab, sec, txt in setup["steps"]]
    if setup.get("two_persons"):
        out.append(dict(label="walk", seconds=WALK_S, text=f"Persoon 1 loopt alleen {WALK_S} s heen en weer voor alle radars,\nop 1 tot 3 m. Persoon 2 buiten beeld."))
        out.append(dict(label="p2", seconds=45, text="Persoon 1 staat STIL op markering 2 (45 s).\nPersoon 2 loopt langzaam heen en weer erlangs, op 1 m ervoor en erachter."))
        out.append(dict(label="stand", seconds=20, text="Persoon 1 blijft op markering 2; persoon 2 gaat ernaast staan\nop 60 cm, ook stil, 20 s."))
        return out
    out.append(dict(label="walk", seconds=WALK_S, text=f"Loop {WALK_S} s rustig heen en weer voor alle radars langs,\nop 1 tot 3 m afstand. Niet stilstaan."))
    for n, (x, y) in sorted(setup["markers"].items()):
        out.append(dict(label=f"p{n}", seconds=STAND_S,
                        text=f"Ga op markering {n} staan (x = {x:g} m, y = {y:g} m).\nSta ontspannen, gezicht naar radar A, {STAND_S} s stil."))
    return out


def figure(key: str, setup: dict, out: Path, ports: dict[str, str] | None = None) -> Path:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import math
    ports = ports or {"A": "COM8", "B": "COM9", "C": "COM10"}
    colours = {"A": "#1f77b4", "B": "#ff7f0e", "C": "#2ca02c"}
    fig, ax = plt.subplots(figsize=(8.5, 7.2), dpi=130)
    xs = [x for x, _, _ in setup["radars"].values()] + [x for x, _ in setup["markers"].values()]
    ys = [y for _, y, _ in setup["radars"].values()] + [y for _, y in setup["markers"].values()]
    if key == "3":
        ax.plot([-0.5, 4.5], [0, 0], color="#7bb8d6", lw=6, alpha=0.6); ax.text(-0.45, -0.22, "de 'ruit' (tapelijn)", color="#2a6f97", fontsize=9)
    else:
        ax.plot([min(xs) - 0.5, max(xs) + 0.5], [0, 0], color="#bbb", lw=3, alpha=0.6); ax.text(min(xs) - 0.45, -0.22, "tapelijn", color="#888", fontsize=9)
    for name, (x, y, yaw) in setup["radars"].items():
        c = colours[name]
        ax.plot(x, y, "s", ms=14, color=c)
        a = math.radians(yaw); dx, dy = -math.sin(a), math.cos(a)
        ax.annotate("", xy=(x + 0.9 * dx, y + 0.9 * dy), xytext=(x, y), arrowprops=dict(arrowstyle="-|>", color=c, lw=2))
        wedge = plt.matplotlib.patches.Wedge((x, y), 3.0, 90 - yaw - 60, 90 - yaw + 60, color=c, alpha=0.06)
        ax.add_patch(wedge)
        ax.text(x + 0.12, y - 0.32, f"{name} ({ports[name]})\n({x:g}, {y:g}) yaw {yaw:+g}°", color=c, fontsize=9, va="top")
    for n, (x, y) in sorted(setup["markers"].items()):
        ax.plot(x, y, "x", ms=13, mew=2.5, color="#c0392b")
        ax.text(x + 0.08, y + 0.08, f"{n}", color="#c0392b", fontsize=12, fontweight="bold")
    ax.annotate("", xy=(1.2, 0.0), xytext=(0.0, 0.0), arrowprops=dict(arrowstyle="->", color="#555")); ax.text(1.25, 0.02, "+x", color="#555")
    ax.annotate("", xy=(0.0, 1.2), xytext=(0.0, 0.0), arrowprops=dict(arrowstyle="->", color="#555")); ax.text(0.05, 1.25, "+y", color="#555")
    ax.set_xlim(min(xs) - 1.0, max(xs) + 1.6); ax.set_ylim(-0.8, max(ys) + 1.0)
    ax.set_aspect("equal"); ax.grid(alpha=0.25); ax.set_xlabel("x (m) — naar rechts, gezien van achter radar A"); ax.set_ylabel("y (m) — naar voren")
    ax.set_title(f"Opstelling {key}: {setup['title']}", fontsize=10.5, loc="left")
    ax.text(0.01, 0.01, f'--radars "{radars_arg(setup, ports)}"\n--truth "{truth_arg(setup)}"', transform=ax.transAxes, fontsize=8, family="monospace",
            va="bottom", bbox=dict(boxstyle="round", fc="#f7f7f7", ec="#ccc"))
    fig.tight_layout(); out.mkdir(parents=True, exist_ok=True)
    p = out / f"opstelling-{key}.png"; fig.savefig(p); plt.close(fig)
    return p


def yaw_figure(out: Path) -> Path:
    """What yaw means: the same radar C at (3.5, 2) drawn at 0, +90 and -90 degrees, with the command."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import math
    fig, axes = plt.subplots(1, 3, figsize=(12, 4.6), dpi=130)
    for ax, yaw, words in zip(axes, (0, 90, -90), ("kijkt langs +y (rechtdoor, zoals A)", "naar LINKS gedraaid: kijkt langs -x\n(naar A en B toe)", "naar RECHTS gedraaid: kijkt langs +x\n(van A en B af)")):
        ax.plot([0, 2], [0, 0], "s", ms=11, color="#1f77b4"); ax.text(0.1, -0.35, "A", color="#1f77b4"); ax.text(2.1, -0.35, "B", color="#1f77b4")
        for x in (0, 2):
            ax.annotate("", xy=(x, 0.8), xytext=(x, 0), arrowprops=dict(arrowstyle="-|>", color="#1f77b4", lw=1.5))
        x, y = 3.5, 2.0
        ax.plot(x, y, "s", ms=13, color="#2ca02c")
        a = math.radians(yaw); dx, dy = -math.sin(a), math.cos(a)
        ax.annotate("", xy=(x + 1.0 * dx, y + 1.0 * dy), xytext=(x, y), arrowprops=dict(arrowstyle="-|>", color="#2ca02c", lw=2.5))
        ax.add_patch(plt.matplotlib.patches.Wedge((x, y), 2.5, 90 - yaw - 60, 90 - yaw + 60, color="#2ca02c", alpha=0.08))
        ax.text(x + 0.15, y - 0.4, f"C op (3.5, 2)\nyaw {yaw:+d}°", color="#2ca02c", fontsize=9, va="top")
        ax.set_title(f"yaw {yaw:+d}: {words}", fontsize=9)
        ax.set_xlim(-0.8, 5.2); ax.set_ylim(-0.9, 4.2); ax.set_aspect("equal"); ax.grid(alpha=0.25)
        ax.text(0.02, 0.02, f'"COM8:0,0,0;COM9:2,0,0;COM10:3.5,2,{yaw:d}"', transform=ax.transAxes, fontsize=8, family="monospace",
                bbox=dict(boxstyle="round", fc="#f7f7f7", ec="#ccc"))
    fig.suptitle("De derde radar onder een hoek: yaw is de draaiing, + = naar links (tegen de klok in, van boven gezien)", fontsize=10)
    fig.tight_layout(); out.mkdir(parents=True, exist_ok=True)
    p = out / "yaw-voorbeeld.png"; fig.savefig(p); plt.close(fig)
    return p


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--figures", default=None, help="directory for the floor-plan PNGs")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--ports", default="A=COM8,B=COM9,C=COM10")
    a = ap.parse_args()
    ports = dict(p.split("=") for p in a.ports.split(","))
    if a.list or not a.figures:
        for key in ORDER:
            s = SETUPS[key]
            print(f"[{key}] {s['title']}\n    --radars \"{radars_arg(s, ports)}\"\n    --truth \"{truth_arg(s)}\"\n    stappen: {len(steps(s))}")
    if a.figures:
        out = Path(a.figures)
        for key in ORDER:
            print("figuur:", figure(key, SETUPS[key], out, ports))
        print("figuur:", yaw_figure(out))


if __name__ == "__main__":
    main()
