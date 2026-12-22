#!/usr/bin/env python3
"""Judge the flights in metrics_out.txt against Fig. 5(a) and Fig. 6 of the paper."""
import sys

import numpy as np

# Medians of the Agile-Autonomy boxes in Fig. 5(a), per traversability interval.
BINS = [(3.0, 7.0, 0.23), (7.0, 8.5, 0.38), (8.5, 10.0, 0.60), (10.0, 11.0, 0.62), (11.0, 13.0, 0.65)]
PAPER_AGV = 3.1


def expected(trav):
    for low, high, rate in BINS:
        if low <= trav < high:
            return rate
    return BINS[0][2] if trav < BINS[0][0] else BINS[-1][2]


def main():
    trials = int(sys.argv[2])
    planned = int(sys.argv[3])
    # columns: d_min d_trav traversability RGS path_excess AGV proc_time collisions energy rel_end_distance
    data = np.loadtxt(sys.argv[1], ndmin=2)
    n_maps = len(data) // trials
    wins = (data[:, 9] == 0) & (data[:, 7] == 0)
    reached = data[:, 9] == 0
    refs = []
    for i in range(n_maps):
        sel = slice(i * trials, (i + 1) * trials)
        refs.append(expected(data[sel][0, 2]))
        print("[map] %2d traversability %5.2f RGS %4.2f success %d/%d (paper bin median %.2f) goal reached %d collisions %s"
              % (i, data[sel][0, 2], data[sel][0, 3], wins[sel].sum(), trials, refs[-1],
                 reached[sel].sum(), data[sel][:, 7].astype(int).tolist()))
    rate, ref = wins.mean(), float(np.mean(refs))
    ok = wins & np.isfinite(data[:, 0])
    agv = data[ok, 5].mean() if ok.any() else float("nan")
    print("[demo] trials %d of %d, success rate %.3f (paper, same traversability: %.3f), goal reached at all %.3f"
          % (len(data), planned, rate, ref, reached.mean()))
    if ok.any():
        print("[demo] successful trials: goal velocity %.2f m/s (paper about %.1f), path optimality %.3f (paper 0.02..0.08)"
              % (agv, PAPER_AGV, data[ok, 4].mean()))
    print("[demo] processing time %.2f ms (paper 0.7..2.8 ms), mean progress %.2f (1 - relative end distance)"
          % (1000 * data[:, 6].mean(), 1 - data[:, 9].mean()))
    good = len(data) == planned and abs(rate - ref) <= 0.15 and abs(agv - PAPER_AGV) <= 0.15 * PAPER_AGV
    print("[demo] agile RESULT: %s" % ("PASS" if good else "FAIL"))
    return 0 if good else 2


if __name__ == "__main__":
    sys.exit(main())
