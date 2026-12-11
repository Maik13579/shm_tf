#!/usr/bin/env python3
# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof
# Plot lookup latency from benchmark CSV files.

"""Plot benchmark median latency against capacity from CSV output."""
import argparse
import csv

import matplotlib.pyplot as plt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv', nargs='+')
    parser.add_argument('--workload', default='recent')
    parser.add_argument('--output', default='comparison.png')
    args = parser.parse_args()
    series = {}
    for filename in args.csv:
        with open(filename, newline='') as file:
            for row in csv.DictReader(file):
                if row['workload'] == args.workload:
                    x = int(row.get('capacity', row.get('points', 1)))
                    series.setdefault(row['backend'], []).append((x, float(row['median_ns'])))
    if not series:
        parser.error(f'No rows for {args.workload!r}')
    for backend, points in sorted(series.items()):
        x, y = zip(*sorted(points))
        plt.plot(x, y, '.-', label=backend)
    plt.xlabel('History capacity or batch size')
    plt.ylabel('Median latency (ns)')
    plt.xscale('log', base=2)
    plt.yscale('log')
    plt.legend()
    plt.tight_layout()
    plt.savefig(args.output, dpi=160)


if __name__ == '__main__':
    main()
