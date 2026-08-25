#!/usr/bin/env python3
"""Plot one random closed maze seed with Fig. 12-like extruded wall styling."""

import argparse
from pathlib import Path

import matplotlib.pyplot as plt

from plot_random_closed_seed import DEFAULT_ROOT, read_results
from plot_random_closed_triplet_fig12_style import draw_case_fig12


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=DEFAULT_ROOT)
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument(
        "--out",
        type=Path,
        default=Path("random_closed_seed007_comparison_fig12_style"),
    )
    parser.add_argument("--no-labels", action="store_true")
    parser.add_argument("--no-metrics", action="store_true")
    parser.add_argument("--failed-finals-only", action="store_true")
    args = parser.parse_args()

    seed_dir = f"seed_{args.seed:03d}"
    distance = args.root / "distance" / seed_dir
    cpm = args.root / "cpm" / seed_dir
    results = read_results(args.root, args.seed)

    fig, axes = plt.subplots(1, 2, figsize=(11.0, 5.2))
    draw_case_fig12(
        axes[0],
        f"Seed {args.seed:03d}: Distance",
        distance / "world.csv",
        distance / "mission.json",
        distance / "trajectory.csv",
        result=results.get("distance", {}),
        show_labels=not args.no_labels,
        show_metrics=not args.no_metrics,
        show_title=False,
        failed_finals_only=args.failed_finals_only,
    )
    draw_case_fig12(
        axes[1],
        f"Seed {args.seed:03d}: CPM",
        cpm / "world.csv",
        cpm / "mission.json",
        cpm / "trajectory.csv",
        result=results.get("cpm", {}),
        show_labels=not args.no_labels,
        show_metrics=not args.no_metrics,
        show_title=False,
        failed_finals_only=args.failed_finals_only,
    )

    fig.subplots_adjust(left=0.06, right=0.985, bottom=0.1, top=0.94, wspace=0.16)

    png_path = args.out.with_suffix(".png")
    pdf_path = args.out.with_suffix(".pdf")
    fig.savefig(png_path, dpi=300, bbox_inches="tight")
    fig.savefig(pdf_path, bbox_inches="tight")
    print(f"saved {png_path}")
    print(f"saved {pdf_path}")


if __name__ == "__main__":
    main()
