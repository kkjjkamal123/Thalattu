#!/usr/bin/env python3
"""Compare how different people rock the same cradle, from phyphox recordings.

Record each person with the phyphox app ("Gyroscope" or "Acceleration"), export as CSV
(comma, decimal point), then:

    python3 tools/compare_swings.py Aunt=aunt.csv Amma=amma.csv Me=me.csv

Prints swing period, strength and wind-down per person, and writes swings.svg
(raw swing + strength of every swing) to put on the Hackster page. Standard library only.
"""
import csv
import math
import statistics
import sys
from pathlib import Path

HYST = 0.05  # same noise band as the firmware's CycleDetector


def load(path):
    """Return (times, values) for the axis that swings the most."""
    with open(path, newline="", encoding="utf-8-sig") as f:
        rows = list(csv.reader(f))
    header, data = rows[0], [r for r in rows[1:] if r]
    cols = [i for i, h in enumerate(header) if i > 0 and "abs" not in h.lower()]
    if not cols:
        raise ValueError(f"{path}: no sensor columns in header {header}")
    t = [float(r[0]) for r in data]
    best = max(cols, key=lambda i: statistics.pvariance([float(r[i]) for r in data]))
    v = [float(r[best]) for r in data]
    mean = statistics.fmean(v)
    return t, [x - mean for x in v], header[best]


def cycles(t, v):
    """(period_s, peak) for each full swing, split at upward zero crossings like the firmware."""
    out, sign, started, last, peak = [], 0, False, 0.0, 0.0
    for ti, x in zip(t, v):
        peak = max(peak, abs(x))
        if x < -HYST:
            sign = -1
        elif x > HYST:
            if sign == -1:
                if started:
                    out.append((ti - last, peak))
                started, last, peak = True, ti, 0.0
            sign = 1
    return out


def summary(cyc):
    periods = [p for p, _ in cyc]
    peaks = [a for _, a in cyc]
    top = max(peaks)
    tail = statistics.fmean(peaks[-3:])
    return {
        "swings": len(cyc),
        "period_s": statistics.fmean(periods),
        "period_sd": statistics.pstdev(periods),
        "peak": top,
        "winddown_pct": 100 * (1 - tail / top),
    }


def polyline(xs, ys, x0, y0, w, h, xmax, ymin, ymax, color):
    pts = " ".join(
        f"{x0 + w * x / xmax:.1f},{y0 + h * (1 - (y - ymin) / ((ymax - ymin) or 1)):.1f}"
        for x, y in zip(xs, ys) if x <= xmax)
    return f'<polyline fill="none" stroke="{color}" stroke-width="1.5" points="{pts}"/>'


def svg(people, out):
    colors = ["#d1495b", "#2e86ab", "#3b8f3b", "#8e5ea2", "#e8871e"]
    w, h, pad, row = 560, 90, 110, 110
    height = row * len(people) + 60
    parts = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{w + 2 * pad + 240}" height="{height}" '
             'font-family="sans-serif" font-size="12">',
             '<rect width="100%" height="100%" fill="white"/>',
             f'<text x="{pad}" y="20" font-size="14">Same cradle, different hands: '
             'raw swing (first 30 s) and strength of every swing</text>']
    vmax = max(max(abs(x) for x in p["v"]) for p in people)
    amax = max(p["s"]["peak"] for p in people)
    for k, p in enumerate(people):
        y0, c = 40 + k * row, colors[k % len(colors)]
        t0 = p["t"][0]
        parts.append(f'<text x="10" y="{y0 + h / 2}" fill="{c}">{p["name"]}</text>')
        parts.append(polyline([x - t0 for x in p["t"]], p["v"], pad, y0, w, h, 30, -vmax, vmax, c))
        amps = [a for _, a in p["c"]]
        parts.append(polyline(list(range(len(amps))), amps, pad + w + 30, y0, 200, h,
                              max(len(a["c"]) for a in people), 0, amax, c))
    parts.append("</svg>")
    Path(out).write_text("\n".join(parts))


def main(args):
    if not args:
        sys.exit(__doc__)
    people = []
    for a in args:
        name, _, path = a.rpartition("=")
        t, v, axis = load(path)
        c = cycles(t, v)
        if len(c) < 3:
            sys.exit(f"{path}: found only {len(c)} swings on '{axis}'. Record at least 30 s of rocking.")
        people.append({"name": name or Path(path).stem, "t": t, "v": v, "c": c, "s": summary(c), "axis": axis})
    print(f"{'person':<12}{'swings':>7}{'period (s)':>14}{'strength':>10}{'wind-down':>11}")
    for p in people:
        s = p["s"]
        print(f"{p['name']:<12}{s['swings']:>7}{s['period_s']:>9.2f} ±{s['period_sd']:.2f}"
              f"{s['peak']:>10.2f}{s['winddown_pct']:>10.0f}%")
    svg(people, "swings.svg")
    print("wrote swings.svg")


if __name__ == "__main__":
    main(sys.argv[1:])
