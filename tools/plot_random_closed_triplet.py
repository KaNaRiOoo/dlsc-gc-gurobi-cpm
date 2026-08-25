#!/usr/bin/env python3
"""Plot three random closed maze scenes with distance/CPM stacked by scene."""

import argparse
from pathlib import Path

import matplotlib.pyplot as plt

from plot_random_closed_seed import DEFAULT_ROOT, draw_case, read_results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=DEFAULT_ROOT)
    parser.add_argument("--seeds", type=int, nargs=3, default=[7, 12, 14])
    parser.add_argument(
        "--out",
        type=Path,
        default=Path("random_closed_three_scene_distance_cpm_comparison"),
    )
    parser.add_argument("--no-labels", action="store_true")
    parser.add_argument("--no-metrics", action="store_true")
    parser.add_argument("--failed-finals-only", action="store_true")
    args = parser.parse_args()

    results = {seed: read_results(args.root, seed) for seed in args.seeds}
    fig, axes = plt.subplots(
        2,
        3,
        figsize=(15.6, 8.8),
        constrained_layout=True,
    )

    for col, seed in enumerate(args.seeds):
        seed_dir = f"seed_{seed:03d}"
        distance = args.root / "distance" / seed_dir
        cpm = args.root / "cpm" / seed_dir
        scene_title = f"Scene {col + 1} (seed {seed:03d})"

        draw_case(
            axes[0, col],
            f"{scene_title}: Distance-based priority",
            distance / "world.csv",
            distance / "mission.json",
            distance / "trajectory.csv",
            result=results[seed].get("distance", {}),
            show_labels=not args.no_labels,
            show_metrics=not args.no_metrics,
            failed_finals_only=args.failed_finals_only,
        )
        draw_case(
            axes[1, col],
            f"{scene_title}: CPM-based priority",
            cpm / "world.csv",
            cpm / "mission.json",
            cpm / "trajectory.csv",
            result=results[seed].get("cpm", {}),
            show_labels=not args.no_labels,
            show_metrics=not args.no_metrics,
            failed_finals_only=args.failed_finals_only,
        )

    fig.suptitle(
        "Distance Priority Failures vs CPM Priority Successes",
        fontsize=16,
        weight="bold",
    )

    png_path = args.out.with_suffix(".png")
    pdf_path = args.out.with_suffix(".pdf")
    fig.savefig(png_path, dpi=300, bbox_inches="tight")
    fig.savefig(pdf_path, bbox_inches="tight")
    print(f"saved {png_path}")
    print(f"saved {pdf_path}")


if __name__ == "__main__":
    main()
