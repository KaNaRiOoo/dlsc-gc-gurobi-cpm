#!/usr/bin/env python3
"""Collect Monte Carlo raw rows into summary and comparison tables."""

import argparse
import csv
import math
from collections import defaultdict
from pathlib import Path


METRIC_COLUMNS = {
    "smoothness": "smoothness",
    "latency": "latency",
    "energy": "energy",
    "flight_time": "flight_time",
    "total_distance": "total_distance",
    "mapf_time": "mapf_time",
    "planning_time_per_agent": "planning_time_per_agent",
    "safety_ratio_agent": "safety_ratio_agent",
    "safety_ratio_obstacle": "safety_ratio_obstacle",
}


def package_root():
    return Path(__file__).resolve().parents[1]


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--mc-dir",
        type=Path,
        default=package_root() / "log" / "mc",
        help="Directory containing results_raw.csv. Defaults to log/mc.",
    )
    return parser.parse_args()


def to_float(value):
    try:
        number = float(value)
    except (TypeError, ValueError):
        return math.nan
    return number if math.isfinite(number) else math.nan


def mean(values):
    values = [value for value in values if math.isfinite(value)]
    if not values:
        return math.nan
    return sum(values) / len(values)


def read_raw(raw_path):
    if not raw_path.exists():
        raise FileNotFoundError(f"Missing raw results: {raw_path}")
    with raw_path.open() as raw_file:
        return list(csv.DictReader(raw_file))


def write_summary(rows, summary_path):
    grouped = defaultdict(list)
    for row in rows:
        scenario = row.get("scenario") or "unknown"
        priority_model = row.get("priority_model") or "distance"
        grouped[(scenario, priority_model)].append(row)

    summary_rows = []
    for (scenario, model), group_rows in sorted(grouped.items()):
        successes = [row for row in group_rows if row.get("success") in ("1", "true", "True")]
        out = {
            "scenario": scenario,
            "priority_model": model,
            "trials": len(group_rows),
            "successes": len(successes),
            "success_rate": len(successes) / len(group_rows) if group_rows else math.nan,
        }
        metric_source = successes if successes else group_rows
        for metric, raw_column in METRIC_COLUMNS.items():
            out[f"mean_{metric}"] = mean(
                to_float(row.get(raw_column)) for row in metric_source
            )
        summary_rows.append(out)

    summary_path.parent.mkdir(parents=True, exist_ok=True)
    with summary_path.open("w", newline="") as summary_file:
        fieldnames = [
            "scenario",
            "priority_model",
            "trials",
            "successes",
            "success_rate",
        ] + [f"mean_{metric}" for metric in METRIC_COLUMNS]
        writer = csv.DictWriter(summary_file, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(summary_rows)
    return summary_rows


def write_comparison(summary_rows, comparison_path):
    by_key = {(row["scenario"], row["priority_model"]): row for row in summary_rows}
    comparison_rows = []
    scenarios = sorted({row["scenario"] for row in summary_rows})
    metric_columns = {"success_rate": "success_rate"}
    metric_columns.update(
        {metric: f"mean_{metric}" for metric in METRIC_COLUMNS}
    )
    for scenario in scenarios:
        distance = by_key.get((scenario, "distance"))
        cpm = by_key.get((scenario, "cpm"))
        if not distance or not cpm:
            continue
        for metric, column in metric_columns.items():
            distance_value = to_float(distance.get(column))
            cpm_value = to_float(cpm.get(column))
            if math.isfinite(distance_value) and abs(distance_value) > 1e-12 and math.isfinite(cpm_value):
                change = (cpm_value - distance_value) / distance_value * 100.0
            else:
                change = math.nan
            comparison_rows.append(
                {
                    "metric": metric,
                    "scenario": scenario,
                    "distance": distance_value,
                    "cpm": cpm_value,
                    "change_percent": change,
                }
            )

    with comparison_path.open("w", newline="") as comparison_file:
        fieldnames = ["metric", "scenario", "distance", "cpm", "change_percent"]
        writer = csv.DictWriter(comparison_file, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(comparison_rows)


def main():
    args = parse_args()
    mc_dir = args.mc_dir
    rows = read_raw(mc_dir / "results_raw.csv")
    summary_rows = write_summary(rows, mc_dir / "summary.csv")
    write_comparison(summary_rows, mc_dir / "comparison.csv")
    print(f"wrote {mc_dir / 'summary.csv'}")
    print(f"wrote {mc_dir / 'comparison.csv'}")


if __name__ == "__main__":
    main()
