#!/usr/bin/env python3
"""Plot body clearance from the recorded poses around one stepped-arena corner."""

import csv
from math import cos, hypot, sin
from pathlib import Path
import re


ROOT = Path(__file__).resolve().parent
WORLD = ROOT / "webots/worlds/wall_follow_stepped.wbt"
LOG = ROOT / "webots/data/wall_follow/acquisition/stepped-north.csv"
BODY_RADIUS_M = 0.037
START, END = 364, 376


def read_wall_boxes():
    walls = []
    for wall in re.split(r'name "wall \d+"', WORLD.read_text())[1:]:
        x, y, _ = map(float, re.search(r"translation ([^\n]+)", wall)[1].split())
        angle = float(re.search(r"rotation 0 0 1 (\S+)", wall)[1])
        length, thickness, _ = map(float, re.search(r"Box \{ size ([^}]+)", wall)[1].split())
        walls.append((x, y, cos(angle), sin(angle), length / 2, thickness / 2))
    if not walls:
        raise ValueError(f"No wall boxes found in {WORLD}")
    return walls


def distance_to_wall(x, y, wall):
    cx, cy, c, s, half_length, half_thickness = wall
    dx, dy = x - cx, y - cy
    along = abs(c * dx + s * dy)
    across = abs(-s * dx + c * dy)
    return hypot(max(0, along - half_length), max(0, across - half_thickness))


def main():
    walls = read_wall_boxes()
    samples = []
    with LOG.open(newline="") as stream:
        for row in csv.DictReader(stream):
            time = float(row["time_s"])
            if START <= time <= END:
                x, y = float(row["x_m"]), float(row["y_m"])
                distance = min(distance_to_wall(x, y, wall) for wall in walls)
                samples.append((time, 1000 * (distance - BODY_RADIUS_M)))

    minimum_time, minimum = min(samples, key=lambda sample: sample[1])
    left, top, width, height = 76, 35, 548, 210

    def x(time):
        return left + width * (time - START) / (END - START)

    def y(clearance):
        return top + height * (30 - clearance) / 32

    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="650" height="300" viewBox="0 0 650 300" role="img">',
        '<title>Estimated wall clearance at a stepped-arena corner</title>',
        '<rect width="100%" height="100%" fill="white"/>',
        '<g font-family="sans-serif" font-size="13" fill="#202830">',
        '<text x="76" y="21" font-size="15" font-weight="bold">Right turn around the lower step</text>',
        '<text x="350" y="290" text-anchor="middle">Simulation time (s)</text>',
        '<text transform="translate(21 140) rotate(-90)" text-anchor="middle">Estimated clearance (mm)</text>',
    ]
    for time in range(START, END + 1, 2):
        svg += [
            f'<path d="M {x(time)} {top} v {height}" stroke="#e0e5e9"/>',
            f'<text x="{x(time)}" y="265" text-anchor="middle">{time}</text>',
        ]
    for value in range(0, 31, 5):
        style = 'stroke="#65717c" stroke-dasharray="4 3"' if value == 0 else 'stroke="#e0e5e9"'
        svg += [
            f'<path d="M {left} {y(value)} h {width}" {style}/>',
            f'<text x="{left - 8}" y="{y(value) + 4}" text-anchor="end">{value}</text>',
        ]
    points = " ".join(f"{x(time):.2f},{y(value):.2f}" for time, value in samples)
    svg += [
        f'<polyline points="{points}" fill="none" stroke="#0067a8" stroke-width="2.4"/>',
        f'<circle cx="{x(minimum_time):.2f}" cy="{y(minimum):.2f}" r="4" fill="#b34400" stroke="white"/>',
        f'<path d="M {x(minimum_time):.2f} {y(minimum) - 6:.2f} V {y(8):.2f}" stroke="#b34400"/>',
        f'<text x="{x(minimum_time) + 7:.2f}" y="{y(8):.2f}">Minimum near zero</text>',
        '</g></svg>',
    ]
    (ROOT / "img/wall_follow_corner_clearance.svg").write_text("\n".join(svg) + "\n", encoding="utf-8")
    print(f"Minimum estimated clearance: {minimum:.2f} mm at {minimum_time:.3f} s")


if __name__ == "__main__":
    main()
