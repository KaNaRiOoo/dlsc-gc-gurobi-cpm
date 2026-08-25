#!/usr/bin/env python3
"""Render random closed maze distance/CPM comparisons in a 3D perspective view."""

import argparse
import csv
import json
import math
from pathlib import Path

import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from plot_random_closed_seed import DEFAULT_ROOT, FIELDS_PER_AGENT, finite_float, read_results


WALL_COLOR = "#8a8a8a"
FLOOR_COLOR = "#f7f7f7"
FAILED_COLOR = "#d62728"


def read_world_boxes(path, display_height=None):
    boxes = []
    with open(path, newline="") as world_file:
        for row in csv.reader(world_file):
            if not row:
                continue
            cx, cy, cz, sx, sy, sz = [float(value) for value in row[:6]]
            if display_height is not None:
                cz = display_height / 2.0
                sz = display_height
            boxes.append(
                (
                    cx - sx / 2.0,
                    cx + sx / 2.0,
                    cy - sy / 2.0,
                    cy + sy / 2.0,
                    cz - sz / 2.0,
                    cz + sz / 2.0,
                )
            )
    return boxes


def read_mission(path):
    with open(path) as mission_file:
        mission = json.load(mission_file)
    return mission["world"][0]["dimension"], mission["agents"]


def read_trajectories_3d(path):
    trajectories = {}
    with open(path, newline="") as trajectory_file:
        reader = csv.reader(trajectory_file)
        header = next(reader)
        agent_count = len(header) // FIELDS_PER_AGENT
        for row in reader:
            if not row:
                continue
            for agent_idx in range(agent_count):
                offset = agent_idx * FIELDS_PER_AGENT
                try:
                    agent_id = int(float(row[offset]))
                    x = float(row[offset + 2])
                    y = float(row[offset + 3])
                    z = float(row[offset + 4])
                except (ValueError, IndexError):
                    continue
                trajectories.setdefault(agent_id, []).append((x, y, z))
    return trajectories


def cuboid_faces(box):
    x0, x1, y0, y1, z0, z1 = box
    vertices = [
        (x0, y0, z0),
        (x1, y0, z0),
        (x1, y1, z0),
        (x0, y1, z0),
        (x0, y0, z1),
        (x1, y0, z1),
        (x1, y1, z1),
        (x0, y1, z1),
    ]
    return [
        [vertices[i] for i in (0, 1, 2, 3)],
        [vertices[i] for i in (4, 5, 6, 7)],
        [vertices[i] for i in (0, 1, 5, 4)],
        [vertices[i] for i in (1, 2, 6, 5)],
        [vertices[i] for i in (2, 3, 7, 6)],
        [vertices[i] for i in (3, 0, 4, 7)],
    ]


def draw_floor(ax, bounds):
    x0, y0, _z0, x1, y1, _z1 = bounds
    floor = [[(x0, y0, 0.0), (x1, y0, 0.0), (x1, y1, 0.0), (x0, y1, 0.0)]]
    ax.add_collection3d(
        Poly3DCollection(
            floor,
            facecolors=FLOOR_COLOR,
            edgecolors="#dddddd",
            linewidths=0.25,
            alpha=0.95,
            zorder=0,
        )
    )


def draw_walls(ax, boxes):
    faces = []
    for box in boxes:
        faces.extend(cuboid_faces(box))
    ax.add_collection3d(
        Poly3DCollection(
            faces,
            facecolors=WALL_COLOR,
            edgecolors="#777777",
            linewidths=0.08,
            alpha=0.34,
            zorder=1,
        )
    )


def distance_2d(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def draw_case_3d(
    ax,
    title,
    world_path,
    mission_path,
    trajectory_path,
    result=None,
    show_metrics=True,
    show_failed_finals=True,
    wall_height=0.8,
    path_height=1.05,
    goal_tolerance=0.45,
):
    boxes = read_world_boxes(world_path, display_height=wall_height)
    bounds, agents = read_mission(mission_path)
    trajectories = read_trajectories_3d(trajectory_path)

    draw_floor(ax, bounds)
    draw_walls(ax, boxes)

    colors = plt.get_cmap("tab10")
    for agent_id, points in sorted(trajectories.items()):
        if len(points) < 2:
            continue
        xs = [point[0] for point in points]
        ys = [point[1] for point in points]
        zs = [path_height for _point in points]
        ax.plot(
            xs,
            ys,
            zs,
            color=colors(agent_id % 10),
            linewidth=2.1,
            alpha=0.96,
            zorder=5,
        )

    unreached = 0
    for idx, agent in enumerate(agents):
        color = colors(idx % 10)
        sx, sy, _sz = agent["start"][:3]
        gx, gy, _gz = agent["goal"][:3]
        sz = path_height
        gz = path_height
        points = trajectories.get(idx, [])
        final_xy = points[-1] if points else (sx, sy, sz)
        final = (final_xy[0], final_xy[1], path_height)
        reached = distance_2d(final, (gx, gy, gz)) <= goal_tolerance
        if not reached:
            unreached += 1

        ax.scatter(
            [sx],
            [sy],
            [sz],
            marker="o",
            s=58,
            color=color,
            edgecolor="black",
            linewidth=0.5,
            depthshade=True,
            zorder=7,
        )
        ax.scatter(
            [gx],
            [gy],
            [gz],
            marker="*",
            s=105,
            color=color,
            edgecolor="black",
            linewidth=0.5,
            depthshade=True,
            zorder=8,
        )
        if show_failed_finals and not reached:
            ax.scatter(
                [final[0]],
                [final[1]],
                [final[2]],
                marker="X",
                s=78,
                color=FAILED_COLOR,
                edgecolor="black",
                linewidth=0.5,
                depthshade=True,
                zorder=9,
            )
            ax.plot(
                [final[0], gx],
                [final[1], gy],
                [final[2], gz],
                color=FAILED_COLOR,
                linestyle="--",
                linewidth=1.1,
                alpha=0.85,
                zorder=6,
            )

    status = result.get("status", "unknown") if result else "unknown"
    flight_time = finite_float(result.get("flight_time")) if result else None
    total_distance = finite_float(result.get("total_distance")) if result else None
    status_color = "#2ca02c" if status == "success" else FAILED_COLOR
    ax.set_title(f"{title}\n{status}", color=status_color, weight="bold", fontsize=10)

    if show_metrics:
        metric_lines = [f"unreached: {unreached}"]
        if flight_time is None:
            metric_lines.append("time: not completed")
        else:
            metric_lines.append(f"time: {flight_time:.2f} s")
        if total_distance is not None:
            metric_lines.append(f"length: {total_distance:.1f} m")
        ax.text2D(
            0.03,
            0.95,
            "\n".join(metric_lines),
            transform=ax.transAxes,
            va="top",
            ha="left",
            fontsize=7.8,
            bbox=dict(facecolor="white", edgecolor="#999999", alpha=0.86, boxstyle="round,pad=0.22"),
            zorder=10,
        )

    x0, y0, _z0, x1, y1, z1 = bounds
    ax.set_xlim(x0, x1)
    ax.set_ylim(y0, y1)
    z_max = max(path_height + 0.35, wall_height + 0.45)
    ax.set_zlim(0.0, z_max)
    ax.set_xlabel("x (m)", labelpad=-2)
    ax.set_ylabel("y (m)", labelpad=-2)
    ax.set_zlabel("z (m)", labelpad=-5)
    ax.view_init(elev=34, azim=-62)
    if hasattr(ax, "set_box_aspect"):
        ax.set_box_aspect((x1 - x0, y1 - y0, z_max * 2.2))
    ax.grid(True, color="#eeeeee", linewidth=0.35)
    ax.xaxis.pane.set_facecolor((1, 1, 1, 0.0))
    ax.yaxis.pane.set_facecolor((1, 1, 1, 0.0))
    ax.zaxis.pane.set_facecolor((1, 1, 1, 0.0))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=DEFAULT_ROOT)
    parser.add_argument("--seeds", type=int, nargs=3, default=[7, 12, 14])
    parser.add_argument(
        "--out",
        type=Path,
        default=Path("random_closed_three_scene_distance_cpm_comparison_3d"),
    )
    parser.add_argument("--no-metrics", action="store_true")
    parser.add_argument("--hide-failed-finals", action="store_true")
    args = parser.parse_args()

    results = {seed: read_results(args.root, seed) for seed in args.seeds}
    fig = plt.figure(figsize=(15.6, 8.8))
    axes = [
        [fig.add_subplot(2, 3, row * 3 + col + 1, projection="3d") for col in range(3)]
        for row in range(2)
    ]

    for col, seed in enumerate(args.seeds):
        seed_dir = f"seed_{seed:03d}"
        distance = args.root / "distance" / seed_dir
        cpm = args.root / "cpm" / seed_dir
        scene_title = f"Scene {col + 1} (seed {seed:03d})"

        draw_case_3d(
            axes[0][col],
            f"{scene_title}: Distance",
            distance / "world.csv",
            distance / "mission.json",
            distance / "trajectory.csv",
            result=results[seed].get("distance", {}),
            show_metrics=not args.no_metrics,
            show_failed_finals=not args.hide_failed_finals,
        )
        draw_case_3d(
            axes[1][col],
            f"{scene_title}: CPM",
            cpm / "world.csv",
            cpm / "mission.json",
            cpm / "trajectory.csv",
            result=results[seed].get("cpm", {}),
            show_metrics=not args.no_metrics,
            show_failed_finals=not args.hide_failed_finals,
        )

    fig.suptitle(
        "3D Perspective Trajectory Comparisons in Randomized Closed Mazes",
        fontsize=15,
        weight="bold",
    )
    fig.subplots_adjust(left=0.02, right=0.985, bottom=0.02, top=0.9, wspace=0.03, hspace=0.16)

    png_path = args.out.with_suffix(".png")
    pdf_path = args.out.with_suffix(".pdf")
    fig.savefig(png_path, dpi=300, bbox_inches="tight")
    fig.savefig(pdf_path, bbox_inches="tight")
    print(f"saved {png_path}")
    print(f"saved {pdf_path}")


if __name__ == "__main__":
    main()
