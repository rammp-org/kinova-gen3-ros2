#!/usr/bin/env python3
"""Summarise a driver --rt-csv file: cycle/jitter percentiles and flag counts."""

import argparse
import csv
import json
import math

FLAGS = {"overruns": 1, "fault": 2, "comm_timeout": 4, "contact": 8}


def _pct(sorted_ns, p):
    # nearest-rank percentile, in microseconds
    return sorted_ns[max(math.ceil(round(p / 100 * len(sorted_ns), 9)) - 1, 0)] / 1000


def _summary(values):
    values.sort()
    if not values:
        return {"count": 0}
    return {
        "count": len(values),
        "p50": round(_pct(values, 50), 1),
        "p99": round(_pct(values, 99), 1),
        "p99.9": round(_pct(values, 99.9), 1),
        "max": round(values[-1] / 1000, 1),
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("csv_path")
    ap.add_argument(
        "--skip-s", type=float, default=0, help="drop the first N seconds (1 kHz rows)"
    )
    ap.add_argument("--json", action="store_true", help="print one JSON object")
    args = ap.parse_args()

    skip = int(args.skip_s * 1000)
    cycle, jitter = [], []
    counts = dict.fromkeys(FLAGS, 0)
    with open(args.csv_path, newline="") as f:
        for i, row in enumerate(csv.DictReader(f)):
            if i < skip:
                continue
            cycle.append(int(row["cycle_ns"]))
            jitter.append(int(row["wake_jitter_ns"]))
            fl = int(row["flags"])
            for name, bit in FLAGS.items():
                counts[name] += bool(fl & bit)

    result = {"cycle_us": _summary(cycle), "wake_jitter_us": _summary(jitter), **counts}
    if args.json:
        print(json.dumps(result))
        return
    for key, label in (("cycle_us", "cycle_ns"), ("wake_jitter_us", "wake_jitter_ns")):
        s = result[key]
        if s["count"]:
            print(
                f"{label}: n={s['count']} p50={s['p50']:.1f} p99={s['p99']:.1f} "
                f"p99.9={s['p99.9']:.1f} max={s['max']:.1f} (us)"
            )
        else:
            print(f"{label}: no rows")
    print(", ".join(f"{k}: {v}" for k, v in counts.items()))


if __name__ == "__main__":
    main()
