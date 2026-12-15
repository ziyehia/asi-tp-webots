#!/usr/bin/env python3
import argparse
import csv
from math import ceil
from pathlib import Path
from xml.sax.saxutils import escape


def read_trial(path):
    with path.open(newline="") as stream:
        rows = csv.DictReader(stream)
        return [
            (float(row["time_s"]), float(row["ps2"]) - float(row["target"]))
            for row in rows
        ]


def plot_offset_comparison(trials, duration):
    """Draw each starting distance on the same scales in its own panel."""
    panels = [
        ("1 cm too close", trials["too-close"], trials["too-close-heading"]),
        ("1 cm too far", trials["too-far"], trials["too-far-heading"]),
    ]
    left, width, height = 76, 550, 170
    limit = max(50, 50 * ceil(max(abs(error) for samples in trials.values() for _, error in samples) / 50))

    def x(time):
        return left + width * time / duration

    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="650" height="510" viewBox="0 0 650 510" role="img">',
        '<title>Effect of heading correction for close and far starts</title>',
        '<rect width="100%" height="100%" fill="white"/>',
        '<g font-family="sans-serif" font-size="14" fill="#202830">',
        '<text x="76" y="23">ps2 − setpoint (raw units)</text>',
        '<path d="M 76 48 h 30" stroke="#b34400" stroke-width="2.2" stroke-dasharray="6 4"/>',
        '<text x="113" y="53">Distance only</text>',
        '<path d="M 270 48 h 30" stroke="#0067a8" stroke-width="2.2"/>',
        '<text x="307" y="53">With heading correction</text>',
    ]
    for (title, baseline, corrected), top in zip(panels, (87, 292)):
        def y(error):
            return top + height * (1 - error / limit) / 2

        svg.append(f'<text x="{left}" y="{top - 8}" font-weight="bold">{title}</text>')
        for error in (-limit, -limit / 2, 0, limit / 2, limit):
            stroke = "#89939c" if error == 0 else "#e0e5e9"
            svg += [
                f'<path d="M {left} {y(error)} h {width}" stroke="{stroke}"/>',
                f'<text x="{left - 8}" y="{y(error) + 5}" text-anchor="end">{error:g}</text>',
            ]
        for step in range(6):
            time = duration * step / 5
            svg.append(f'<path d="M {x(time)} {top} v {height}" stroke="#e0e5e9"/>')
            if top == 292:
                svg.append(f'<text x="{x(time)}" y="481" text-anchor="middle">{time:g}</text>')
        for samples, color, dash in [(baseline, "#b34400", 'stroke-dasharray="6 4"'), (corrected, "#0067a8", "")]:
            points = " ".join(f"{x(time):.2f},{y(error):.2f}" for time, error in samples)
            svg.append(f'<polyline points="{points}" fill="none" stroke="{color}" stroke-width="2.2" {dash}/>')

    svg.extend(['<text x="351" y="503" text-anchor="middle">Simulation time (s)</text>', '</g></svg>'])
    return "\n".join(svg)


def main():
    parser = argparse.ArgumentParser(description="Plot the difference between ps2 and its setpoint.")
    parser.add_argument("trials", type=Path, nargs="+", help="CSV logs recorded in Webots")
    parser.add_argument("--duration", type=float, help="Show only the first N seconds")
    parser.add_argument("--split-offsets", action="store_true", help="Compare close and far starts in separate panels")
    parser.add_argument("-o", "--output", type=Path, default=Path("wall_follow.svg"))
    args = parser.parse_args()

    trials = []
    for path in args.trials:
        try:
            samples = read_trial(path)
        except (OSError, KeyError, ValueError) as error:
            parser.error(f"{path}: {error}")
        if args.duration is not None:
            samples = [(time, error) for time, error in samples if time <= args.duration]
        if not samples:
            parser.error(f"{path} contains no samples in the selected time range")
        label = {
            "wall_follow": "At the target distance",
            "too-close": "1 cm too close",
            "too-far": "1 cm too far",
            "too-close-heading": "1 cm too close with heading correction",
            "too-far-heading": "1 cm too far with heading correction",
        }.get(path.stem, path.stem)
        trials.append((label, samples))

    left, top, width, height = 88, 24, 648, 300
    last_sample_time = max(t for _, samples in trials for t, _ in samples)
    max_time = args.duration if args.duration is not None else max(0.064, last_sample_time)
    if args.split_offsets:
        by_stem = {path.stem: samples for path, (_, samples) in zip(args.trials, trials)}
        if set(by_stem) != {"too-close", "too-far", "too-close-heading", "too-far-heading"}:
            parser.error("--split-offsets needs the four close/far trial logs with and without heading correction")
        args.output.write_text(plot_offset_comparison(by_stem, max_time), encoding="utf-8")
        return
    max_error = max(1.0, max(abs(error) for _, samples in trials for _, error in samples))
    canvas_height = 405 + 22 * len(trials)

    def x(time):
        return left + width * time / max_time

    def y(error):
        return top + height * (1 - error / max_error) / 2

    svg = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="760" height="{canvas_height}">',
        '<rect width="100%" height="100%" fill="white"/>',
        '<g font-family="sans-serif" font-size="13" fill="#222">',
        f'<text x="{left + width / 2}" y="373" text-anchor="middle">Simulation time (s)</text>',
        '<text transform="translate(20 174) rotate(-90)" text-anchor="middle">'
        'ps2 − setpoint (raw units)</text>',
    ]
    for step in range(5):
        time = max_time * step / 4
        error = max_error * (step - 2) / 2
        vertical = x(time)
        horizontal = y(error)
        svg.append(f'<path d="M {vertical:.2f} {top} v {height}" stroke="#ddd"/>')
        grid_style = 'stroke="#555" stroke-dasharray="5 4"' if step == 2 else 'stroke="#ddd"'
        svg.append(f'<path d="M {left} {horizontal:.2f} h {width}" {grid_style}/>')
        svg.append(f'<text x="{vertical:.2f}" y="346" text-anchor="middle">{time:.2f}</text>')
        svg.append(f'<text x="{left - 8}" y="{horizontal + 4:.2f}" text-anchor="end">{error:.1f}</text>')

    colors = ("#0067a8", "#b34400", "#357438", "#84469e")
    for index, (label, samples) in enumerate(trials):
        color = colors[index % len(colors)]
        points = " ".join(f"{x(time):.2f},{y(error):.2f}" for time, error in samples)
        svg.append(f'<polyline points="{points}" fill="none" stroke="{color}" stroke-width="1.8"/>')
        if len(samples) == 1:
            time, error = samples[0]
            svg.append(f'<circle cx="{x(time):.2f}" cy="{y(error):.2f}" r="2" fill="{color}"/>')
        svg.append(f'<text x="{left}" y="{399 + 22 * index}" fill="{color}">{escape(label)}</text>')

    svg.append("</g></svg>")
    args.output.write_text("\n".join(svg), encoding="utf-8")


if __name__ == "__main__":
    main()
