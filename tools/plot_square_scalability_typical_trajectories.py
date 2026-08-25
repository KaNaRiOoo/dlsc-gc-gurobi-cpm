#!/usr/bin/env python3
"""Plot representative CPM trajectories for the 10-60 agent scalability batch."""

import argparse
import csv
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.patheffects as pe
import matplotlib.pyplot as plt

from plot_random_closed_seed import (
    DEFAULT_UAV_RADIUS,
    display_xy,
    draw_grid_walls,
    draw_goal_star,
    draw_uav_disk,
    infer_grid_origin,
    plot_bounds_for,
    read_mission,
    read_trajectories,
    read_world,
    setup_metric_grid,
)


REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MC_DIR = (
    REPO_ROOT
    / "dlsc_gc_gurobi"
    / "dlsc_gc_planner"
    / "log"
    / "square_scalability_maze_mc"
    / "20260518_212544"
)
DEFAULT_OUT = (
    REPO_ROOT
    / "square_scalability_360_report"
    / "figures"
    / "square_scalability_cpm_typical_trajectories"
)
AGENT_COUNTS = (10, 20, 30, 40, 50, 60)


def finite_float(value):
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(number) or number >= 1e8:
        return None
    return number


def median(values):
    values = sorted(value for value in values if value is not None)
    if not values:
        return None
    mid = len(values) // 2
    if len(values) % 2:
        return values[mid]
    return (values[mid - 1] + values[mid]) / 2.0


def value_span(values):
    values = [value for value in values if value is not None]
    if not values:
        return 1.0
    return max(max(values) - min(values), 1e-9)


def resolve_path(path_value, base_dir):
    path = Path(path_value)
    if path.is_absolute():
        return path
    base_candidate = base_dir / path
    if base_candidate.exists():
        return base_candidate
    return REPO_ROOT / path


def is_success(row):
    return row.get("priority_model") == "cpm" and row.get("status") == "success" and row.get("success") == "1"


def load_cpm_rows(raw_path):
    with raw_path.open(newline="") as raw_file:
        rows = [row for row in csv.DictReader(raw_file) if row.get("priority_model") == "cpm"]
    for row in rows:
        row["seed_int"] = int(row["seed"])
        row["agents_int"] = int(row["agents"])
        row["flight_time_float"] = finite_float(row.get("flight_time"))
        row["total_distance_float"] = finite_float(row.get("total_distance"))
        row["energy_float"] = finite_float(row.get("energy"))
    return rows


def completion_score(row, base_dir, goal_tolerance=0.45):
    mission_path = resolve_path(row["mission_file"], base_dir)
    trajectory_path = resolve_path(row["result_file"], base_dir)
    if not mission_path.exists() or not trajectory_path.exists():
        return math.inf, math.inf, 0

    _bounds, agents = read_mission(mission_path)
    trajectories = read_trajectories(trajectory_path)
    remaining = []
    for idx, agent in enumerate(agents):
        goal_x, goal_y = agent["goal"][:2]
        points = trajectories.get(idx, [])
        final = points[-1] if points else tuple(agent["start"][:2])
        remaining.append(math.hypot(final[0] - goal_x, final[1] - goal_y))

    unreached = sum(value > goal_tolerance for value in remaining)
    mean_remaining = sum(remaining) / len(remaining) if remaining else math.inf
    trajectory_points = sum(len(points) for points in trajectories.values())
    return unreached, mean_remaining, -trajectory_points


def choose_representative(rows, agents, base_dir):
    group = [row for row in rows if row["agents_int"] == agents]
    successes = [row for row in group if is_success(row)]
    if successes:
        flight_times = [row["flight_time_float"] for row in successes]
        distances = [row["total_distance_float"] for row in successes]
        target_flight = median(flight_times)
        target_distance = median(distances)
        flight_span = value_span(flight_times)
        distance_span = value_span(distances)

        def typical_score(row):
            return (
                abs(row["flight_time_float"] - target_flight) / flight_span
                + abs(row["total_distance_float"] - target_distance) / distance_span,
                row["seed_int"],
            )

        picked = min(successes, key=typical_score)
        picked["selection_note"] = "successful median-like case"
        return picked

    candidates = [row for row in group if row.get("result_file") and row.get("mission_file")]
    picked = min(
        candidates,
        key=lambda row: (*completion_score(row, base_dir), row["seed_int"]),
    )
    unreached, mean_remaining, _points = completion_score(picked, base_dir)
    picked["selection_note"] = f"no successful CPM run; closest timeout ({unreached} unreached, mean gap {mean_remaining:.2f} m)"
    return picked


def draw_case(ax, row, base_dir):
    world_path = resolve_path(row["world_file"], base_dir)
    mission_path = resolve_path(row["mission_file"], base_dir)
    trajectory_path = resolve_path(row["result_file"], base_dir)

    walls = read_world(world_path)
    bounds, agents = read_mission(mission_path)
    trajectories = read_trajectories(trajectory_path)
    bounds = plot_bounds_for(walls, agents, trajectories)

    setup_metric_grid(ax, bounds, grid_origin=infer_grid_origin(walls))
    draw_grid_walls(ax, walls)

    agent_count = len(agents)
    colors = plt.get_cmap("tab20")
    line_width = max(0.65, 2.0 - agent_count * 0.022)
    line_alpha = 0.92 if agent_count <= 30 else 0.70
    marker_scale = max(0.42, 1.0 - agent_count * 0.008)

    for agent_id, points in sorted(trajectories.items()):
        if len(points) < 2:
            continue
        xs = [display_xy(point[0], point[1])[0] for point in points]
        ys = [display_xy(point[0], point[1])[1] for point in points]
        ax.plot(
            xs,
            ys,
            color=colors(agent_id % 20),
            linewidth=line_width,
            alpha=line_alpha,
            zorder=3,
            path_effects=[pe.Stroke(linewidth=line_width + 1.0, foreground="white", alpha=0.20), pe.Normal()],
        )

    unreached = 0
    for idx, agent in enumerate(agents):
        color = colors(idx % 20)
        start_x, start_y = display_xy(*agent["start"][:2])
        goal_x, goal_y = display_xy(*agent["goal"][:2])
        radius = float(agent.get("_radius", DEFAULT_UAV_RADIUS)) * marker_scale
        points = trajectories.get(idx, [])
        final = points[-1] if points else agent["start"][:2]
        reached = math.hypot(final[0] - agent["goal"][0], final[1] - agent["goal"][1]) <= 0.45

        draw_uav_disk(ax, start_x, start_y, radius, color, zorder=6)
        draw_goal_star(ax, goal_x, goal_y, color, zorder=7)
        if not reached:
            unreached += 1
            final_x, final_y = display_xy(*final[:2])
            ax.scatter(
                final_x,
                final_y,
                marker="x",
                s=56 * marker_scale,
                color="#d62728",
                linewidth=1.25,
                zorder=8,
            )

    status = row["status"]
    status_color = "#20843a" if status == "success" else "#b22222"
    title = f"{row['agents']} agents | seed {int(row['seed']):03d} | {status}"
    ax.set_title(title, color=status_color, fontsize=10.5, weight="bold", pad=7)
    ax.set_xlabel("")
    ax.set_ylabel("")

    flight_time = row["flight_time_float"]
    total_distance = row["total_distance_float"]
    energy = row["energy_float"]
    info = [f"reached: {agent_count - unreached}/{agent_count}"]
    if status == "success" and flight_time is not None:
        info.append(f"time: {flight_time:.1f} s")
    if status == "success" and total_distance is not None:
        info.append(f"length: {total_distance:.0f} m")
    if status == "success" and energy is not None:
        info.append(f"energy: {energy:.0f}")
    ax.text(
        0.02,
        0.98,
        "\n".join(info),
        transform=ax.transAxes,
        va="top",
        ha="left",
        fontsize=7.7,
        bbox=dict(facecolor="white", edgecolor="#9a9a9a", alpha=0.88, boxstyle="round,pad=0.22"),
        zorder=20,
    )


def write_selection_csv(path, selected):
    path.parent.mkdir(parents=True, exist_ok=True)
    fields = (
        "agents",
        "seed",
        "status",
        "success",
        "flight_time",
        "total_distance",
        "energy",
        "selection_note",
        "result_file",
    )
    with path.open("w", newline="") as out_file:
        writer = csv.DictWriter(out_file, fieldnames=fields)
        writer.writeheader()
        for row in selected:
            out_row = {field: row.get(field, "") for field in fields}
            if row.get("status") != "success":
                for metric in ("flight_time", "total_distance", "energy"):
                    out_row[metric] = ""
            writer.writerow(out_row)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mc-dir", type=Path, default=DEFAULT_MC_DIR)
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT)
    args = parser.parse_args()

    raw_path = args.mc_dir / "results_raw.csv"
    rows = load_cpm_rows(raw_path)
    selected = [choose_representative(rows, agents, args.mc_dir) for agents in AGENT_COUNTS]

    fig, axes = plt.subplots(2, 3, figsize=(16.0, 10.2), constrained_layout=False)
    for ax, row in zip(axes.ravel(), selected):
        draw_case(ax, row, args.mc_dir)

    fig.suptitle(
        "Representative CPM Trajectories from the 360 Square-Scalability Trials",
        fontsize=14.5,
        weight="bold",
        y=0.985,
    )
    fig.subplots_adjust(left=0.035, right=0.985, bottom=0.04, top=0.93, wspace=0.16, hspace=0.25)

    args.out.parent.mkdir(parents=True, exist_ok=True)
    png_path = args.out.with_suffix(".png")
    pdf_path = args.out.with_suffix(".pdf")
    fig.savefig(png_path, dpi=300, bbox_inches="tight")
    fig.savefig(pdf_path, bbox_inches="tight")
    write_selection_csv(args.out.with_name(args.out.name + "_selection.csv"), selected)

    for row in selected:
        print(
            f"{row['agents']} agents: seed {int(row['seed']):03d}, "
            f"{row['status']}, {row['selection_note']}"
        )
    print(f"saved {png_path}")
    print(f"saved {pdf_path}")


if __name__ == "__main__":
    main()
