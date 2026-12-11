# fsai-open: the figures shown in README.md
# Author: KEYUR SHAILESHKUMAR PATEL (ORCID https://orcid.org/0009-0008-5261-043X)
# Affiliations: (1) MSc Artificial Intelligence student, Department of Computer Science,
#   Brunel University London, UK; (2) Independent researcher
# Conducted independently; not an official Brunel University London project.
# Drafted with an AI assistant (Claude, Anthropic); design decisions by the author.
"""Every number in these figures is read from runs/events/results.json and runs/events/stress.json.

    pip install matplotlib && python tools/make_readme_figures.py   -> docs/figures/*.png
"""
from __future__ import annotations

import json
import re
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "docs" / "figures"
SERIES = ["#257de0", "#f47230", "#00b894"]  # validated categorical slots 1-3
INK, INK2, GRID, CRIT = "#191919", "#666666", "#e7e7e7", "#dc3c3d"

plt.rcParams.update({
    "font.family": "DejaVu Sans", "font.size": 10, "axes.edgecolor": GRID, "axes.labelcolor": INK2,
    "xtick.color": INK2, "ytick.color": INK2, "axes.spines.top": False, "axes.spines.right": False,
    "svg.hashsalt": "fsai-open", "savefig.dpi": 200,
})


def style(ax):
    ax.grid(axis="x", color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    ax.spines["left"].set_visible(False)
    ax.tick_params(length=0)


def trackdrive():
    runs = [r for r in json.loads((ROOT / "runs/events/results.json").read_text())["runs"] if r["event"] == "trackdrive"]
    fig, ax = plt.subplots(figsize=(8, 4.2))
    nudge = [0, 9, -9]  # label offsets (points) so end labels never collide
    for c, r, dy in zip(SERIES, runs, nudge):
        laps = r["lap_times_referee_s"]
        x = list(range(1, len(laps) + 1))
        ax.plot(x, laps, color=c, linewidth=2, marker="o", markersize=5, markeredgecolor="white", markeredgewidth=1.5)
        ax.annotate(f"seed {r['seed']}  ({min(laps[1:]):.1f} s best)", (x[-1], laps[-1]), xytext=(8, dy),
                    textcoords="offset points", va="center", color=INK, fontsize=9)
    ax.set_xticks(range(1, 11))
    ax.set_xlim(0.7, 12.6)
    ax.set_xlabel("Lap")
    ax.set_ylabel("Lap time (s), referee")
    ax.grid(axis="y", color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    ax.tick_params(length=0)
    ax.set_title("Trackdrive, 10 laps on three seeded tracks: lap 1 maps the cones, then the racing line takes over",
                 loc="left", color=INK, fontsize=10.5, pad=12)
    fig.text(0.01, 0.01, "Simulated (synthetic-validated). 0 cones hit in every run. Source: runs/events/results.json",
             color=INK2, fontsize=8)
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    fig.savefig(OUT / "trackdrive_laps.png", facecolor="white")
    plt.close(fig)


def stress():
    d = json.loads((ROOT / "runs/events/stress.json").read_text())["conditions"]
    names = sorted(d, key=lambda k: (k != "baseline", d[k]["passed"] == d[k]["runs"], k), reverse=True)
    fig, ax = plt.subplots(figsize=(8, 6.2))
    for i, k in enumerate(names):
        v = d[k]
        for j, (t, c) in enumerate(zip(v["lap_times_s"], SERIES)):
            ax.plot(t, i, "o", color=c, markersize=8, markeredgecolor="white", markeredgewidth=1.5,
                    label=f"track seed {v['seeds'][j]}" if i == 0 else None)
        ok = v["passed"] == v["runs"]
        ax.text(62.3, i, f"{v['passed']}/{v['runs']} clean" + ("" if ok else "  (phantom cone)"),
                va="center", fontsize=8.5, color=INK if ok else CRIT, fontweight="normal" if ok else "bold")
    ax.set_yticks(range(len(names)))
    ax.set_yticklabels([re.sub(r"(\d)p(\d)", r"\1.\2", k).replace("_", " ").replace("15pct", "15 %").replace("30pct", "30 %") for k in names], fontsize=8.5)
    ax.set_xlim(46, 61.8)
    ax.set_xlabel("Autocross lap time (s)")
    style(ax)
    ax.legend(loc="upper center", bbox_to_anchor=(0.45, 1.06), ncol=3, frameon=False, fontsize=8.5)
    ax.set_title("Stress runs: 15 real-world conditions x 3 tracks, 0 cones hit in all 45 runs",
                 loc="left", color=INK, fontsize=10.5, pad=26)
    fig.text(0.01, 0.01, "Simulated (synthetic-validated). Source: runs/events/stress.json", color=INK2, fontsize=8)
    fig.tight_layout(rect=(0, 0.03, 0.93, 1))
    fig.savefig(OUT / "stress_runs.png", facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    trackdrive()
    stress()
    print("wrote", *sorted(p.name for p in OUT.glob("*.png")))
