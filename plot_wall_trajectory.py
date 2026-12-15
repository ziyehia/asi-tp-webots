#!/usr/bin/env python3
"""Regenerate the Question 2 trajectory figure from the recorded corner trials."""

import csv
from pathlib import Path


ROOT = Path(__file__).resolve().parent
DATA = ROOT / "webots/data/wall_follow/final"
FINAL_COLOR = "#0067a8"
BASELINE_COLOR = "#b34400"


def read_path(filename, duration):
    with (DATA / filename).open(newline="") as stream:
        return [
            (float(row["x_m"]), float(row["y_m"]))
            for row in csv.DictReader(stream)
            if float(row["time_s"]) <= duration
        ]


def panel(left, title, x_min, y_min, span, ticks, final, baseline):
    top, size = 34, 196

    def x(value):
        return left + size * (value - x_min) / span

    def y(value):
        return top + size * (1 - (value - y_min) / span)

    parts = [
        f'<text x="{left}" y="20" font-weight="bold">{title}</text>',
        f'<defs><clipPath id="panel{left}"><rect x="{left}" y="{top}" width="{size}" height="{size}"/></clipPath></defs>',
    ]
    for fraction in ticks:
        px, py = left + fraction * size, top + (1 - fraction) * size
        parts += [
            f'<path d="M {px} {top} v {size} M {left} {py} h {size}" stroke="#e0e5e9"/>',
            f'<text x="{px}" y="246" text-anchor="middle">{x_min + fraction * span:g}</text>',
            f'<text x="{left - 7}" y="{py + 4}" text-anchor="end">{y_min + fraction * span:g}</text>',
        ]
    parts += [
        f'<text x="{left + size / 2}" y="264" text-anchor="middle">x (m)</text>',
        f'<text transform="translate({left - 48} {top + size / 2}) rotate(-90)" text-anchor="middle">y (m)</text>',
        f'<g clip-path="url(#panel{left})" fill="none">',
        f'<rect x="{x(-.5):.2f}" y="{y(.5):.2f}" width="{size / span:.2f}" height="{size / span:.2f}" stroke="#414b54"/>',
    ]
    for path, color, dash in [(final, FINAL_COLOR, ""), (baseline, BASELINE_COLOR, 'stroke-dasharray="4 3"')]:
        points = " ".join(f"{x(a):.2f},{y(b):.2f}" for a, b in path)
        parts.append(f'<polyline points="{points}" stroke="{color}" stroke-width="2.2" {dash}/>')
    start_x, start_y = final[0]
    parts += [
        f'<circle cx="{x(start_x):.2f}" cy="{y(start_y):.2f}" r="3.5" fill="#222" stroke="#fff"/>',
        "</g>",
    ]
    return "\n".join(parts)


def main():
    final = read_path("too-close.csv", 90)
    baseline = read_path("heading-only-corner.csv", 20)
    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="552" height="300" viewBox="0 0 552 300" role="img">',
        '<title>Wall-following trajectory and first corner</title>',
        '<rect width="100%" height="100%" fill="white"/>',
        '<g font-family="sans-serif" font-size="12" fill="#202830">',
        panel(56, "Full arena", -.5, -.5, 1, [0, .25, .5, .75, 1], final, baseline),
        panel(334, "First corner", .28, -.52, .24, [0, .25, .5, .75, 1], read_path("too-close.csv", 25), baseline),
        f'<path d="M 57 284 h 20" stroke="{FINAL_COLOR}" stroke-width="2.2"/>',
        '<text x="83" y="288">First corner matrix</text>',
        f'<path d="M 192 284 h 20" stroke="{BASELINE_COLOR}" stroke-width="2.2" stroke-dasharray="4 3"/>',
        '<text x="218" y="288">Heading only</text>',
        '<circle cx="345" cy="284" r="3.5" fill="#222"/>',
        '<text x="355" y="288">Start, moving right</text>',
        '</g></svg>',
    ]
    (ROOT / "img/wall_follow_trajectory.svg").write_text("\n".join(svg) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
