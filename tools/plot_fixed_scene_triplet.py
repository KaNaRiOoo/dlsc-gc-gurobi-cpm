#!/usr/bin/env python3
"""Plot fixed MC scenes with distance and CPM stacked by scene."""

import argparse
import csv
import math
from pathlib import Path

import matplotlib.pyplot as plt

from plot_random_closed_seed import draw_case


plt.rcParams.update(
    {
        "font.size": 9,
        "axes.titlesize": 11,
        "axes.labelsize": 9,
        "xtick.labelsize": 8,
        "ytick.labelsize": 8,
        "figure.titlesize": 14,
    }
)

DEFAULT_ROOT = Path("/home/ka/catkin_ws/src/dlsc_gc_planner/log/mc")
DEFAULT_SELECTION = {
    "deadend_trap": 13,
    "junction_deadlock": 9,
    "asymmetric_corridor": 5,
}
SCENE_TITLES = {
    "deadend_trap": "Dead-end Trap",
    "junction_deadlock": "Four-way Junction",
    "asymmetric_corridor": "Asymmetric Corridor",
}
OLD_HEADER = [
    "scenario",
    "seed",
    "priority_model",
    "status",
    "success",
    "return_code",
    "flight_time",
    "total_distance",
    "mapf_time",
    "planning_time_per_agent",
    "safety_ratio_agent",
    "safety_ratio_obstacle",
    "smoothness",
    "latency",
    "energy",
    "timeout",
    "infeasible",
    "result_file",
    "world_file",
    "mission_file",
]
NEW_HEADER = [
    "scenario",
    "seed",
    "priority_model",
    "status",
    "success",
    "collision",
    "deadlock",
    "return_code",
    "flight_time",
    "total_distance",
    "mapf_time",
    "planning_time_per_agent",
    "safety_ratio_agent",
    "safety_ratio_obstacle",
    "minimum_clearance",
    "smoothness",
    "latency",
    "energy",
    "timeout",
    "infeasible",
    "result_file",
    "world_file",
    "mission_file",
]


def read_raw_results(path):
    rows = []
    with path.open(newline="") as raw_file:
        for raw in csv.reader(raw_file):
            if not raw or raw[0] == "scenario":
                continue
            header = NEW_HEADER if len(raw) == len(NEW_HEADER) else OLD_HEADER
            rows.append(dict(zip(header, raw)))
    return rows


def latest_result_map(rows):
    results = {}
    for row in rows:
        try:
            seed = int(row["seed"])
        except (KeyError, ValueError):
            continue
        results[(row["scenario"], seed, row["priority_model"])] = row
    return results


def finite_float(value):
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(number) or abs(number) >= 1e8:
        return None
    return number


def label_for(row):
    status = row.get("status", "unknown")
    flight_time = finite_float(row.get("flight_time"))
    if status == "success" and flight_time is not None:
        return f"{status}, {flight_time:.2f} s"
    return status


def compact_label_for(row):
    status = row.get("status", "unknown")
    flight_time = finite_float(row.get("flight_time"))
    if status == "success" and flight_time is not None:
        return f"success, {flight_time:.2f}s"
    return status


def parse_selection(values):
    selection = dict(DEFAULT_SELECTION)
    for value in values or []:
        if "=" not in value:
            raise ValueError(f"selection must be SCENARIO=SEED, got {value!r}")
        scenario, seed = value.split("=", 1)
        if scenario not in DEFAULT_SELECTION:
            raise ValueError(f"unknown scenario {scenario!r}")
        selection[scenario] = int(seed)
    return selection


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=DEFAULT_ROOT)
    parser.add_argument(
        "--select",
        action="append",
        help="Override a selected case, e.g. --select junction_deadlock=9",
    )
    parser.add_argument(
        "--out",
        type=Path,
        default=Path("fixed_three_scene_distance_cpm_comparison"),
    )
    parser.add_argument("--no-labels", action="store_true")
    parser.add_argument("--no-metrics", action="store_true")
    parser.add_argument("--failed-finals-only", action="store_true")
    args = parser.parse_args()

    results = latest_result_map(read_raw_results(args.root / "results_raw.csv"))
    selection = parse_selection(args.select)
    scenarios = ["deadend_trap", "junction_deadlock", "asymmetric_corridor"]

    fig, axes = plt.subplots(2, 3, figsize=(13.8, 7.4))

    for col, scenario in enumerate(scenarios):
        seed = selection[scenario]
        scene_title = f"{SCENE_TITLES[scenario]} (seed {seed:03d})"
        for row, model in enumerate(("distance", "cpm")):
            result = results[(scenario, seed, model)]
            title = "Distance priority" if model == "distance" else "CPM priority"
            run_dir = args.root / "runs" / scenario / model / f"seed_{seed:03d}"
            draw_case(
                axes[row, col],
                title,
                Path(result.get("world_file") or run_dir / "world.csv"),
                Path(result.get("mission_file") or run_dir / "mission.json"),
                Path(result.get("result_file") or run_dir / "trajectory.csv"),
                result=result,
                show_labels=not args.no_labels,
                show_metrics=not args.no_metrics,
                failed_finals_only=args.failed_finals_only,
                hide_unreached_trajectories=scenario == "deadend_trap" and model == "distance",
            )
            row_label = "Distance" if model == "distance" else "CPM"
            axes[row, col].set_title(
                f"{SCENE_TITLES[scenario]} (seed {seed:03d})\n"
                f"{row_label}: {compact_label_for(result)}",
                color="#2ca02c" if result.get("status") == "success" else "#d62728",
                weight="bold",
                fontsize=11,
            )

    fig.subplots_adjust(
        left=0.055,
        right=0.99,
        bottom=0.065,
        top=0.94,
        wspace=0.22,
        hspace=0.34,
    )

    png_path = args.out.with_suffix(".png")
    pdf_path = args.out.with_suffix(".pdf")
    fig.savefig(png_path, dpi=300, bbox_inches="tight")
    fig.savefig(pdf_path, bbox_inches="tight")
    print(f"saved {png_path}")
    print(f"saved {pdf_path}")
    print("selected cases:")
    for scenario in scenarios:
        seed = selection[scenario]
        distance = results[(scenario, seed, "distance")]
        cpm = results[(scenario, seed, "cpm")]
        print(
            f"  {scenario} seed {seed:03d}: "
            f"distance={label_for(distance)}, cpm={label_for(cpm)}"
        )


if __name__ == "__main__":
    main()
