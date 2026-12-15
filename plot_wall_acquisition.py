#!/usr/bin/env python3
"""Regenerate the centre-start and stepped-perimeter figure from Webots CSVs."""

import csv
from pathlib import Path


ROOT = Path(__file__).resolve().parent
DATA = ROOT / "webots/data/wall_follow/acquisition"
SQUARE = [(-.5, -.5), (.5, -.5), (.5, .5), (-.5, .5)]
STEPPED = [
    (-.78, -.78), (-.40, -.78), (-.40, -.40), (.78, -.40), (.78, .28),
    (.37, .28), (.37, .80), (-.42, .80), (-.42, .09), (-.78, .09)
]


def read_path(filename, seconds):
    with (DATA / filename).open(newline="") as stream:
        return [
            (float(row["x_m"]), float(row["y_m"]))
            for row in csv.DictReader(stream)
            if float(row["time_s"]) <= seconds
        ]


def panel(left, title, half_size, walls, traces):
    top, size = 38, 250

    def x(value):
        return left + size * (value + half_size) / (2 * half_size)

    def y(value):
        return top + size * (half_size - value) / (2 * half_size)

    def points(path):
        return " ".join(f"{x(a):.2f},{y(b):.2f}" for a, b in path)

    parts = [f'<text x="{left}" y="22" font-size="15" font-weight="bold">{title}</text>']
    tick = .25 if half_size < .7 else .4
    for value in [-2 * tick, -tick, 0, tick, 2 * tick]:
        parts += [
            f'<path d="M {x(value)} {top} v {size} M {left} {y(value)} h {size}" stroke="#e0e5e9"/>',
            f'<text x="{x(value)}" y="306" text-anchor="middle">{value:g}</text>',
            f'<text x="{left - 7}" y="{y(value) + 4}" text-anchor="end">{value:g}</text>',
        ]
    parts += [
        f'<text x="{left + size / 2}" y="326" text-anchor="middle">x (m)</text>',
        f'<text transform="translate({left - 41} {top + size / 2}) rotate(-90)" text-anchor="middle">y (m)</text>',
        f'<polygon points="{points(walls)}" fill="none" stroke="#414b54" stroke-width="2"/>',
    ]
    for path, color, dash in traces:
        parts.append(f'<polyline points="{points(path)}" fill="none" stroke="{color}" stroke-width="2.1" {dash}/>')
    start_x, start_y = traces[0][0][0]
    parts.append(f'<circle cx="{x(start_x):.2f}" cy="{y(start_y):.2f}" r="4" fill="#222" stroke="#fff"/>')
    return "\n".join(parts)


def main():
    before = read_path("previous-centre.csv", 70)
    square = read_path("square-centre.csv", 70)
    stepped = read_path("stepped-east.csv", 175)
    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="650" height="364" viewBox="0 0 650 364" role="img">',
        '<title>Wall acquisition from the centre and a complete stepped perimeter</title>',
        '<rect width="100%" height="100%" fill="white"/>',
        '<g font-family="sans-serif" font-size="13" fill="#202830">',
        panel(51, "Square arena, first 70 s", .57, SQUARE,
              [(square, "#0067a8", ""), (before, "#b34400", 'stroke-dasharray="5 3"')]),
        panel(373, "Stepped arena, first 175 s", .86, STEPPED, [(stepped, "#0067a8", "")]),
        '<path d="M 52 347 h 22" stroke="#0067a8" stroke-width="2.1"/>',
        '<text x="81" y="352">Revised matrix</text>',
        '<path d="M 248 347 h 22" stroke="#b34400" stroke-width="2.1" stroke-dasharray="5 3"/>',
        '<text x="277" y="352">Previous corner matrix</text>',
        '<circle cx="488" cy="347" r="4" fill="#222"/>',
        '<text x="500" y="352">Start, facing right</text>',
        '</g></svg>',
    ]
    (ROOT / "img/wall_follow_acquisition.svg").write_text("\n".join(svg) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
