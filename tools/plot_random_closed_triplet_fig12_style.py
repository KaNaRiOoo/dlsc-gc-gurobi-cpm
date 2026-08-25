#!/usr/bin/env python3
"""Plot random closed maze comparisons as metric 2D grid maps."""

import argparse
import math
from pathlib import Path

import matplotlib.patheffects as pe
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle

from plot_random_closed_seed import (
    DEFAULT_UAV_RADIUS,
    DEFAULT_ROOT,
    draw_grid_walls,
    draw_goal_star,
    draw_uav_disk,
    display_xy,
    finite_float,
    infer_grid_origin,
    plot_bounds_for,
    read_mission,
    read_results,
    read_trajectories,
    read_world,
    setup_metric_grid,
)


def add_poly(ax, points, facecolor, edgecolor="none", linewidth=0.0, alpha=1.0, zorder=0):
    ax.add_patch(
        Polygon(
            points,
            closed=True,
            facecolor=facecolor,
            edgecolor=edgecolor,
            linewidth=linewidth,
            alpha=alpha,
            zorder=zorder,
            joinstyle="miter",
        )
    )


def draw_extruded_walls(ax, walls, height_dx=0.18, height_dy=-0.20):
    """Draw 2.5D wall prisms whose top faces stay aligned with the map."""
    ordered = sorted(walls, key=lambda item: (item[1], item[0]), reverse=True)

    for x, y, w, h in ordered:
        sx = height_dx * 1.25
        sy = height_dy * 1.25
        ax.add_patch(
            Rectangle(
                (x + sx, y + sy),
                w,
                h,
                facecolor="#555555",
                edgecolor="none",
                alpha=0.09,
                zorder=0.05,
            )
        )

    for x, y, w, h in ordered:
        dx, dy = height_dx, height_dy
        right_face = [
            (x + w, y),
            (x + w + dx, y + dy),
            (x + w + dx, y + h + dy),
            (x + w, y + h),
        ]
        front_face = [
            (x, y),
            (x + w, y),
            (x + w + dx, y + dy),
            (x + dx, y + dy),
        ]
        add_poly(ax, right_face, "#9a9a9a", edgecolor="#858585", linewidth=0.16, zorder=0.35)
        add_poly(ax, front_face, "#b1b1b1", edgecolor="#969696", linewidth=0.16, zorder=0.4)

    for x, y, w, h in ordered:
        ax.add_patch(
            Rectangle(
                (x, y),
                w,
                h,
                facecolor="#d8d8d8",
                edgecolor="#b4b4b4",
                linewidth=0.18,
                zorder=0.7,
            )
        )
        ax.add_patch(
            Rectangle(
                (x + 0.035, y + h - 0.055),
                max(0.0, w - 0.07),
                min(0.035, h * 0.3),
                facecolor="white",
                edgecolor="none",
                alpha=0.24,
                zorder=0.8,
            )
        )


def draw_case_fig12(
    ax,
    title,
    world_path,
    mission_path,
    trajectory_path,
    result=None,
    show_labels=True,
    show_metrics=True,
    show_title=True,
    failed_finals_only=False,
    goal_tolerance=0.45,
):
    walls = read_world(world_path)
    bounds, agents = read_mission(mission_path)
    trajectories = read_trajectories(trajectory_path)
    bounds = plot_bounds_for(walls, agents, trajectories)

    setup_metric_grid(ax, bounds, grid_origin=infer_grid_origin(walls))
    draw_grid_walls(ax, walls)

    colors = plt.get_cmap("tab10")
    for agent_id, points in sorted(trajectories.items()):
        if len(points) < 2:
            continue
        xs = [display_xy(p[0], p[1])[0] for p in points]
        ys = [display_xy(p[0], p[1])[1] for p in points]
        color = colors(agent_id % 10)
        ax.plot(
            xs,
            ys,
            color=color,
            linewidth=2.1,
            alpha=0.96,
            zorder=3,
            path_effects=[pe.Stroke(linewidth=3.4, foreground="white", alpha=0.45), pe.Normal()],
        )

    text_effect = [pe.withStroke(linewidth=2.8, foreground="white")]
    unreached = 0
    for idx, agent in enumerate(agents):
        color = colors(idx % 10)
        sx, sy = agent["start"][:2]
        gx, gy = agent["goal"][:2]
        display_sx, display_sy = display_xy(sx, sy)
        display_gx, display_gy = display_xy(gx, gy)
        radius = float(agent.get("_radius", DEFAULT_UAV_RADIUS))
        points = trajectories.get(idx, [])
        final = points[-1] if points else (sx, sy)
        display_final = display_xy(final[0], final[1])
        reached = math.hypot(final[0] - gx, final[1] - gy) <= goal_tolerance
        if not reached:
            unreached += 1

        draw_uav_disk(ax, display_sx, display_sy, radius, color, zorder=6)
        draw_goal_star(ax, display_gx, display_gy, color, zorder=7)
        if not reached and ((not failed_finals_only) or (not reached)):
            draw_uav_disk(
                ax,
                display_final[0],
                display_final[1],
                radius,
                "#d62728" if not reached else color,
                marker="x",
                zorder=8,
            )
        if not reached:
            ax.plot(
                [display_final[0], display_gx],
                [display_final[1], display_gy],
                color="#d62728",
                linestyle="--",
                linewidth=1.0,
                alpha=0.9,
                zorder=5,
            )
        if show_labels:
            ax.text(
                display_sx + 0.15,
                display_sy + 0.15,
                f"S{idx + 1}",
                fontsize=7.5,
                weight="bold",
                color="black",
                path_effects=text_effect,
                zorder=9,
            )
            ax.text(
                display_gx + 0.15,
                display_gy + 0.15,
                f"G{idx + 1}",
                fontsize=7.5,
                weight="bold",
                color="black",
                path_effects=text_effect,
                zorder=9,
            )
            if not reached:
                ax.text(
                    display_final[0] + 0.12,
                    display_final[1] - 0.22,
                    f"F{idx + 1}",
                    fontsize=7.5,
                    weight="bold",
                    color="#d62728",
                    path_effects=text_effect,
                    zorder=9,
                )

    status = result.get("status", "unknown") if result else "unknown"
    flight_time = finite_float(result.get("flight_time")) if result else None
    total_distance = finite_float(result.get("total_distance")) if result else None
    status_color = "#2ca02c" if status == "success" else "#d62728"
    if show_title:
        ax.set_title(f"{title}\n{status}", color=status_color, weight="bold", fontsize=12)
    if show_metrics:
        metric_lines = [f"unreached UAVs: {unreached}"]
        metric_lines.append(
            f"flight time: {flight_time:.2f} s"
            if flight_time is not None
            else "flight time: not completed"
        )
        if total_distance is not None:
            metric_lines.append(f"path length: {total_distance:.1f} m")
        ax.text(
            0.02,
            0.98,
            "\n".join(metric_lines),
            transform=ax.transAxes,
            va="top",
            ha="left",
            fontsize=8.0,
            bbox=dict(facecolor="white", edgecolor="#999999", alpha=0.88, boxstyle="round,pad=0.24"),
            zorder=10,
        )



def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=DEFAULT_ROOT)
    parser.add_argument("--seeds", type=int, nargs=3, default=[7, 12, 14])
    parser.add_argument(
        "--out",
        type=Path,
        default=Path("random_closed_three_scene_distance_cpm_comparison_fig12_style"),
    )
    parser.add_argument("--no-labels", action="store_true")
    parser.add_argument("--no-metrics", action="store_true")
    parser.add_argument("--failed-finals-only", action="store_true")
    args = parser.parse_args()

    results = {seed: read_results(args.root, seed) for seed in args.seeds}
    fig, axes = plt.subplots(2, 3, figsize=(15.6, 8.8))

    for col, seed in enumerate(args.seeds):
        seed_dir = f"seed_{seed:03d}"
        distance = args.root / "distance" / seed_dir
        cpm = args.root / "cpm" / seed_dir
        scene_title = f"Scene {col + 1} (seed {seed:03d})"

        draw_case_fig12(
            axes[0, col],
            f"{scene_title}: Distance",
            distance / "world.csv",
            distance / "mission.json",
            distance / "trajectory.csv",
            result=results[seed].get("distance", {}),
            show_labels=not args.no_labels,
            show_metrics=not args.no_metrics,
            failed_finals_only=args.failed_finals_only,
        )
        draw_case_fig12(
            axes[1, col],
            f"{scene_title}: CPM",
            cpm / "world.csv",
            cpm / "mission.json",
            cpm / "trajectory.csv",
            result=results[seed].get("cpm", {}),
            show_labels=not args.no_labels,
            show_metrics=not args.no_metrics,
            failed_finals_only=args.failed_finals_only,
        )

    fig.suptitle(
        "Randomized Closed Maze Trajectory Comparisons",
        fontsize=15,
        weight="bold",
    )
    fig.subplots_adjust(left=0.055, right=0.985, bottom=0.065, top=0.9, wspace=0.16, hspace=0.32)

    png_path = args.out.with_suffix(".png")
    pdf_path = args.out.with_suffix(".pdf")
    fig.savefig(png_path, dpi=300, bbox_inches="tight")
    fig.savefig(pdf_path, bbox_inches="tight")
    print(f"saved {png_path}")
    print(f"saved {pdf_path}")


if __name__ == "__main__":
    main()
