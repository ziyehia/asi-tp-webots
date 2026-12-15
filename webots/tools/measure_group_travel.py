"""Measure group travel in a collective-following pose CSV."""
import argparse
import csv
from itertools import combinations
from math import dist, pi, remainder, tau
from pathlib import Path


def summarize(path):
    with path.open(newline="") as stream:
        samples = [list(map(float, row)) for row in list(csv.reader(stream))[1:]]
    step = samples[1][0] - samples[0][0]
    poses = [[row[i:i + 3] for i in range(1, len(row), 3)] for row in samples]
    centres = [tuple(sum(p[i] for p in group) / len(group) for i in (0, 1)) for group in poses]
    pair_gaps = [[dist(a[:2], b[:2]) for a, b in combinations(group, 2)] for group in poses]
    compact = [max(gaps) <= 0.45 for gaps in pair_gaps]
    longest_compact = longest_shared = compact_run = shared_run = 0

    # Eight 64 ms samples make the 0.512 s window used in the report.
    window = 8
    for i, group in enumerate(poses):
        aligned = all(abs(remainder(a[2] - b[2], tau)) <= pi / 9
                      for a, b in combinations(group, 2))
        moving = i >= window and all(dist(a[:2], b[:2]) >= 0.006
                                     for a, b in zip(group, poses[i - window]))
        compact_run = compact_run + 1 if compact[i] else 0
        shared_run = shared_run + 1 if compact[i] and aligned and moving else 0
        longest_compact = max(longest_compact, compact_run)
        longest_shared = max(longest_shared, shared_run)

    compact_travel = sum(dist(centres[i - window], centres[i])
                         for i in range(window, len(centres), window)
                         if all(compact[i - window:i + 1]))
    close_pair_time = step * sum(gap < 0.08 for sample in pair_gaps for gap in sample)
    print(f"{path.name:30s} {longest_compact * step:8.2f} {longest_shared * step:8.2f} "
          f"{compact_travel:8.2f} {close_pair_time:10.2f}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("poses", nargs="+", type=Path)
    args = parser.parse_args()
    print(f"{'Trial':30s} {'Close s':>8s} {'Shared s':>8s} {'Travel m':>8s} {'<8cm pair-s':>10s}")
    for path in args.poses:
        summarize(path)


if __name__ == "__main__":
    main()
