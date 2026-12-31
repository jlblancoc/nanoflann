#!/usr/bin/env python3
"""Compare the output of run_demo.sh with Sec. VI-B of the nanoflann paper.

Usage: check_results.py <results dir>
The limits were chosen by us before the first run. The timing limits depend on
the machine and on its load. The exit code is 1 if any check fails.
"""
import os
import sys

FAILED = {"exactness": [], "naive recall": [], "timing": []}
# Table II (N = 1e6): naive recall, allowed difference, speed-up over brute force.
TABLE2 = {"SO2": (1.0, 0.005, 1399), "S2": (1.0, 0, 493), "SO3": (0.50, 0.04, 27.6),
          "SE3": (0.49, 0.04, 54.7), "SO3xSO3": (0.26, 0.04, 8.7)}

SPACES = [*TABLE2, "SE2", "T2", "R3xS2"]
INDEXES = ("R3_sync", "SE3_sync", "R3_async", "SE3_async")


def largest_size(tab):
    """Largest data set of the run (MAX_N)."""
    return max([int(key[2]) for key in tab if key[0] == "table2"], default=1000)


def expected(tab):
    """Exactness results that a complete run writes."""
    largest = largest_size(tab)
    sizes = [10**k for k in range(3, 10) if 10**k <= largest]
    keys = [("table2", space, str(n), "recall_ours") for space in SPACES for n in sizes]
    if largest >= 10000:
        keys += [("table2", space, "10000", "recall8_ours") for space in SPACES]
    keys += [("seam", "SO2", str(n), "recall_ours_min") for n in sizes if n != 10000]
    keys += [("signs", "SO3", "100000", f"recall_ours_{mode}")
             for mode in ("random", "canonical", "continuous")]
    keys += [("bound", "SO3", "100000", "recall_loose")]
    return keys


def load(folder):
    tab = {}
    for name in ("exact.csv", "churn.csv"):
        with open(os.path.join(folder, name), encoding="ascii") as handle:
            for line in handle:
                cell = line.strip().split(",")
                if cell[0] != "test":
                    tab[tuple(cell[:4])] = float(cell[4])
    return tab


def check(group, name, value, low, high, paper):
    if value is None:
        print(f"  FAIL no result for {name}")
        FAILED[group].append(f"no {name}")
        return
    good = low <= value <= high
    print(f"  {'ok  ' if good else 'FAIL'} {name}: {value:.4g} "
          f"(paper {paper}, allowed {low:.4g} to {high:.4g})")
    if not good:
        FAILED[group].append(name)


def main():
    tab = load(sys.argv[1])

    print("Exactness: queries answered as by the exhaustive search")
    ours = {}
    for (test, space, _, metric), value in tab.items():
        if metric.startswith(("recall_ours", "recall8_ours", "recall_loose", "recall5", "live_count")):
            ours.setdefault(f"{test} {space}", []).append(value)
    missing = [" ".join(key) for key in expected(tab) if key not in tab]
    churn = {(key[1], key[3]) for key in tab if key[0] == "churn"}
    missing += [f"churn {space} {metric}" for space in INDEXES
                for metric in ("recall5", "live_count_ok") if (space, metric) not in churn]
    for name in missing:
        print(f"  FAIL no result for {name}")
        FAILED["exactness"].append(f"no {name}")
    for name, values in ours.items():
        check("exactness", f"{name} ({len(values)} values, lowest)", min(values), 1, 1, 1)

    print("Euclidean tree on the raw coordinates (naive recall)")
    full = largest_size(tab) >= 1000000
    if full:
        for space, (recall, tol, _) in TABLE2.items():
            value = tab.get(("table2", space, "1000000", "recall_naive"))
            check("naive recall", f"{space} N=1000000", value, recall - tol, min(1, recall + tol), recall)
    for test, space, size, _ in expected(tab):
        if test == "seam":
            value = tab.get((test, space, size, "recall_naive_mean"))
            check("naive recall", f"SO2 near the seam N={size}, mean", value, 0.94, 0.99, "0.97/0.99/0.88")
    sign = {k[3]: v for k, v in tab.items() if k[0] in ("signs", "bound")}
    check("naive recall", "SO3 random signs", sign.get("recall_naive_random"), 0.45, 0.53, 0.49)
    check("naive recall", "SO3 canonical signs", sign.get("recall_naive_canonical"), 0.97, 1, 0.99)

    print("Timing")
    if full:
        for space, (_, _, speedup) in TABLE2.items():
            value = tab.get(("table2", space, "1000000", "speedup"))
            check("timing", f"speed-up over brute force {space}", value, speedup / 2, speedup * 2, speedup)
    else:
        print("       Table II not compared (needs MAX_N=1000000)")
    times = [sign.get(f"t_us_{mode}") for mode in ("random", "canonical", "continuous")]
    ratio = None if None in times else max(times) / min(times)
    check("timing", "slowest / fastest sign convention", ratio, 1, 1.25, "< 1.06")
    check("timing", "without / with the block bound", sign.get("ratio_loose_block"), 15, 60, 30)

    for group, names in FAILED.items():
        print(f"[demo] {group}: {'FAIL (' + '; '.join(names) + ')' if names else 'PASS'}")
    failed = any(FAILED.values())
    print(f"[demo] RESULT: {'FAIL' if failed else 'PASS'}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
