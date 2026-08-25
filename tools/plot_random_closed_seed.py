#!/usr/bin/env python3
"""Plot distance vs CPM trajectories for one random closed special maze seed."""

import argparse
import csv
import json
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.patheffects as pe
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle


FIELDS_PER_AGENT = 12
DEFAULT_ROOT = Path(
    "/home/ka/catkin_ws/src/dlsc_gc_planner/log/"
    "random_closed_special_maze_mc/20260514_042211/runs"
)
CELL_SIZE = 0.5
DEFAULT_UAV_RADIUS = 0.15
PLOT_PADDING_CELLS = 0
DISPLAY_OFFSET = CELL_SIZE / 2.0


def read_world(path):
    walls = []
    with open(path, newline="") as f:
        for row in csv.reader(f):
            if not row:
                continue
            cx, cy, _cz, sx, sy, _sz = [float(v) for v in row[:6]]
            walls.append(
                (
                    cx - sx / 2.0 + DISPLAY_OFFSET,
                    cy - sy / 2.0 + DISPLAY_OFFSET,
                    sx,
                    sy,
                )
            )
    return walls


def read_mission(path):
    with open(path) as f:
        mission = json.load(f)
    bounds = mission["world"][0]["dimension"]
    agents = mission["agents"]
    quadrotors = mission.get("quadrotors", {})
    default_radius = quadrotors.get("default", {}).get("radius", DEFAULT_UAV_RADIUS)
    for agent in agents:
        quadrotor_type = agent.get("type", "default")
        agent["_radius"] = quadrotors.get(quadrotor_type, {}).get("radius", default_radius)
    return bounds, agents


def read_trajectories(path):
    trajectories = {}
    with open(path, newline="") as f:
        reader = csv.reader(f)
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
                except (ValueError, IndexError):
                    continue
                trajectories.setdefault(agent_id, []).append((x, y))
    return trajectories


def read_results(root, seed):
    path = root.parent / "results_raw.csv"
    if not path.exists():
        return {}
    results = {}
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            if int(row["seed"]) == seed:
                results[row["priority_model"]] = row
    return results


def finite_float(value):
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(number) or number >= 1e8:
        return None
    return number


def iter_wall_cells(walls, cell_size=CELL_SIZE):
    for x, y, w, h in walls:
        nx = max(1, int(round(w / cell_size)))
        ny = max(1, int(round(h / cell_size)))
        for ix in range(nx):
            for iy in range(ny):
                yield (
                    round(x + ix * cell_size, 10),
                    round(y + iy * cell_size, 10),
                    cell_size,
                    cell_size,
                )


def infer_grid_origin(walls, cell_size=CELL_SIZE):
    if not walls:
        return 0.0, 0.0
    return (
        round(min(x for x, _y, _w, _h in walls), 10),
        round(min(y for _x, y, _w, _h in walls), 10),
    )


def frange(start, stop, step):
    values = []
    cur = start
    while cur <= stop + 1e-9:
        values.append(round(cur, 10))
        cur += step
    return values


def snap_floor(value, origin, cell_size=CELL_SIZE):
    return origin + math.floor((value - origin) / cell_size + 1e-9) * cell_size


def snap_ceil(value, origin, cell_size=CELL_SIZE):
    return origin + math.ceil((value - origin) / cell_size - 1e-9) * cell_size


def display_xy(x, y):
    return x + DISPLAY_OFFSET, y + DISPLAY_OFFSET


def plot_bounds_for(walls, agents, trajectories, cell_size=CELL_SIZE):
    grid_origin = infer_grid_origin(walls, cell_size)
    x_origin, y_origin = grid_origin
    xs = []
    ys = []
    for x, y, w, h in walls:
        xs.extend((x, x + w))
        ys.extend((y, y + h))
    for agent in agents:
        sx, sy = agent["start"][:2]
        gx, gy = agent["goal"][:2]
        sx, sy = display_xy(sx, sy)
        gx, gy = display_xy(gx, gy)
        radius = float(agent.get("_radius", DEFAULT_UAV_RADIUS))
        xs.extend((sx - radius, sx + radius, gx - radius, gx + radius))
        ys.extend((sy - radius, sy + radius, gy - radius, gy + radius))
    for points in trajectories.values():
        for x, y in points:
            x, y = display_xy(x, y)
            xs.append(x)
            ys.append(y)

    pad = PLOT_PADDING_CELLS * cell_size
    return [
        snap_floor(min(xs) - pad, x_origin, cell_size),
        snap_floor(min(ys) - pad, y_origin, cell_size),
        0.0,
        snap_ceil(max(xs) + pad, x_origin, cell_size),
        snap_ceil(max(ys) + pad, y_origin, cell_size),
        0.0,
    ]


def setup_metric_grid(ax, bounds, cell_size=CELL_SIZE, grid_origin=None):
    ax.set_xlim(bounds[0], bounds[3])
    ax.set_ylim(bounds[1], bounds[4])
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")

    if grid_origin is None:
        grid_origin = (0.0, 0.0)
    x_origin, y_origin = grid_origin
    x_min = snap_floor(bounds[0], x_origin, cell_size)
    x_max = snap_ceil(bounds[3], x_origin, cell_size)
    y_min = snap_floor(bounds[1], y_origin, cell_size)
    y_max = snap_ceil(bounds[4], y_origin, cell_size)

    ax.set_xticks(frange(x_min, x_max, 2.0))
    ax.set_yticks(frange(y_min, y_max, 2.0))
    ax.set_xticks(frange(x_min, x_max, cell_size), minor=True)
    ax.set_yticks(frange(y_min, y_max, cell_size), minor=True)
    ax.grid(which="minor", color="#d7d7d7", linewidth=0.35, zorder=0)
    ax.grid(which="major", color="#a8a8a8", linewidth=0.55, zorder=0)
    ax.tick_params(which="minor", length=0)
    ax.set_facecolor("#fbfbfb")


def draw_grid_walls(ax, walls, cell_size=CELL_SIZE):
    for x, y, w, h in iter_wall_cells(walls, cell_size):
        ax.add_patch(
            Rectangle(
                (x, y),
                w,
                h,
                facecolor="#d0d0d0",
                edgecolor="#8f8f8f",
                linewidth=0.22,
                zorder=1,
            )
        )


def draw_uav_disk(
    ax,
    x,
    y,
    radius,
    color,
    marker=None,
    zorder=6,
    fill=True,
    linestyle="-",
):
    ax.add_patch(
        Circle(
            (x, y),
            radius,
            facecolor=color if fill else "white",
            edgecolor="black",
            linewidth=0.55,
            alpha=0.95 if fill else 1.0,
            linestyle=linestyle,
            zorder=zorder,
        )
    )
    if marker is not None:
        ax.scatter(
            x,
            y,
            marker=marker,
            s=20,
            color="white",
            edgecolor="black",
            linewidth=0.35,
            zorder=zorder + 1,
        )


def draw_goal_star(ax, x, y, color, zorder=6, size=130):
    ax.scatter(
        x,
        y,
        marker="*",
        s=size,
        color=color,
        edgecolor="black",
        linewidth=0.55,
        zorder=zorder,
    )


def boxes_intersect(a, b, padding=0.025):
    return not (
        a[2] + padding < b[0]
        or b[2] + padding < a[0]
        or a[3] + padding < b[1]
        or b[3] + padding < a[1]
    )


def marker_box(x, y, radius):
    return (x - radius, y - radius, x + radius, y + radius)


def label_box(x, y, text, fontsize):
    width = max(0.26, 0.035 * fontsize * len(text))
    height = max(0.20, 0.060 * fontsize)
    return (x, y, x + width, y + height)


def place_label(ax, text, x, y, fontsize, color, preferred_offset, occupied):
    x_min, x_max = ax.get_xlim()
    y_min, y_max = ax.get_ylim()
    dx, dy = preferred_offset
    candidates = [
        (dx, dy),
        (dx, -dy - 0.18),
        (-dx - 0.48, dy),
        (-dx - 0.48, -dy - 0.18),
        (0.08, 0.36),
        (0.08, -0.48),
        (0.34, 0.02),
        (-0.62, 0.02),
        (0.28, 0.34),
        (-0.70, 0.34),
        (0.28, -0.50),
        (-0.70, -0.50),
    ]

    best_position = None
    best_box = None
    best_score = math.inf
    for offset_x, offset_y in candidates:
        label_x = x + offset_x
        label_y = y + offset_y
        box = label_box(label_x, label_y, text, fontsize)
        out_of_bounds = (
            max(0.0, x_min - box[0])
            + max(0.0, box[2] - x_max)
            + max(0.0, y_min - box[1])
            + max(0.0, box[3] - y_max)
        )
        overlaps = sum(1 for item in occupied if boxes_intersect(box, item))
        score = overlaps * 100.0 + out_of_bounds * 10.0 + abs(offset_x) + abs(offset_y)
        if score < best_score:
            best_score = score
            best_position = (label_x, label_y)
            best_box = box
        if overlaps == 0 and out_of_bounds == 0.0:
            break

    text_effect = [pe.withStroke(linewidth=2.0, foreground="white")]
    ax.text(
        best_position[0],
        best_position[1],
        text,
        fontsize=fontsize,
        weight="bold",
        color=color,
        ha="left",
        va="bottom",
        path_effects=text_effect,
        zorder=9,
    )
    occupied.append(best_box)


def draw_case(
    ax,
    title,
    world_path,
    mission_path,
    trajectory_path,
    result=None,
    show_labels=True,
    show_metrics=True,
    failed_finals_only=False,
    hide_unreached_trajectories=False,
    hidden_trajectory_agent_ids=None,
    goal_tolerance=0.45,
    label_fontsize=7.5,
    label_offset=(0.16, 0.16),
    final_label_offset=(0.12, -0.22),
    goal_marker_size=130,
):
    walls = read_world(world_path)
    bounds, agents = read_mission(mission_path)
    trajectories = read_trajectories(trajectory_path)
    bounds = plot_bounds_for(walls, agents, trajectories)

    setup_metric_grid(ax, bounds, grid_origin=infer_grid_origin(walls))
    draw_grid_walls(ax, walls)

    hidden_trajectory_agent_ids = set(hidden_trajectory_agent_ids or [])
    colors = plt.get_cmap("tab10")
    for agent_id, points in sorted(trajectories.items()):
        if len(points) < 2:
            continue
        if agent_id in hidden_trajectory_agent_ids:
            continue
        if hide_unreached_trajectories and 0 <= agent_id < len(agents):
            gx, gy = agents[agent_id]["goal"][:2]
            final = points[-1]
            if math.hypot(final[0] - gx, final[1] - gy) > goal_tolerance:
                continue
        xs = [display_xy(p[0], p[1])[0] for p in points]
        ys = [display_xy(p[0], p[1])[1] for p in points]
        color = colors(agent_id % 10)
        ax.plot(xs, ys, color=color, linewidth=1.9, alpha=0.92, zorder=2)

    labels_to_place = []
    occupied_label_areas = []
    if show_metrics:
        x_min, x_max = ax.get_xlim()
        y_min, y_max = ax.get_ylim()
        occupied_label_areas.append(
            (
                x_min + 0.02 * (x_max - x_min),
                y_max - 1.75,
                x_min + 0.35 * (x_max - x_min),
                y_max - 0.05,
            )
        )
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
        remaining = math.hypot(final[0] - gx, final[1] - gy)
        reached = remaining <= goal_tolerance
        draw_uav_disk(ax, display_sx, display_sy, radius, color, zorder=5)
        draw_goal_star(ax, display_gx, display_gy, color, zorder=6, size=goal_marker_size)
        occupied_label_areas.append(marker_box(display_sx, display_sy, radius + 0.04))
        occupied_label_areas.append(marker_box(display_gx, display_gy, radius + 0.18))
        if not reached and ((not failed_finals_only) or (not reached)):
            draw_uav_disk(
                ax,
                display_final[0],
                display_final[1],
                radius,
                "#d62728" if not reached else color,
                marker="x",
                zorder=7,
            )
            occupied_label_areas.append(marker_box(display_final[0], display_final[1], radius + 0.06))
        if not reached:
            ax.plot(
                [display_final[0], display_gx],
                [display_final[1], display_gy],
                color="#d62728",
                linestyle="--",
                linewidth=1.0,
                alpha=0.9,
                zorder=4,
            )
        if show_labels:
            labels_to_place.append((f"S{idx + 1}", display_sx, display_sy, "black", label_offset))
            labels_to_place.append((f"G{idx + 1}", display_gx, display_gy, "black", label_offset))
            if not reached:
                labels_to_place.append(
                    (
                        f"F{idx + 1}",
                        display_final[0],
                        display_final[1],
                        "#d62728",
                        final_label_offset,
                    )
                )

    for text, x, y, color, preferred_offset in labels_to_place:
        place_label(ax, text, x, y, label_fontsize, color, preferred_offset, occupied_label_areas)

    unreached = 0
    for idx, agent in enumerate(agents):
        points = trajectories.get(idx, [])
        if not points:
            unreached += 1
            continue
        gx, gy = agent["goal"][:2]
        if math.hypot(points[-1][0] - gx, points[-1][1] - gy) > goal_tolerance:
            unreached += 1

    status = result.get("status", "unknown") if result else "unknown"
    flight_time = finite_float(result.get("flight_time")) if result else None
    total_distance = finite_float(result.get("total_distance")) if result else None
    status_color = "#2ca02c" if status == "success" else "#d62728"
    ax.set_title(f"{title} ({status})", color=status_color, weight="bold")
    if show_metrics:
        metric_lines = [f"unreached UAVs: {unreached}"]
        metric_lines.append(
            f"flight time: {flight_time:.2f} s" if flight_time is not None else "flight time: not completed"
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
            fontsize=8.5,
            bbox=dict(facecolor="white", edgecolor="#999999", alpha=0.88, boxstyle="round,pad=0.25"),
            zorder=10,
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=DEFAULT_ROOT)
    parser.add_argument("--seed", type=int, default=14)
    parser.add_argument("--out", type=Path, default=Path("random_closed_seed014_comparison"))
    parser.add_argument("--no-labels", action="store_true")
    parser.add_argument("--no-metrics", action="store_true")
    parser.add_argument("--failed-finals-only", action="store_true")
    parser.add_argument("--label-fontsize", type=float, default=7.5)
    parser.add_argument("--label-dx", type=float, default=0.16)
    parser.add_argument("--label-dy", type=float, default=0.16)
    parser.add_argument("--final-label-dx", type=float, default=0.12)
    parser.add_argument("--final-label-dy", type=float, default=-0.22)
    parser.add_argument("--goal-marker-size", type=float, default=130.0)
    args = parser.parse_args()

    seed_dir = f"seed_{args.seed:03d}"
    distance = args.root / "distance" / seed_dir
    cpm = args.root / "cpm" / seed_dir
    results = read_results(args.root, args.seed)

    fig, axes = plt.subplots(1, 2, figsize=(10.5, 4.6), constrained_layout=True)
    draw_case(
        axes[0],
        "Distance-based priority",
        distance / "world.csv",
        distance / "mission.json",
        distance / "trajectory.csv",
        result=results.get("distance", {}),
        show_labels=not args.no_labels,
        show_metrics=not args.no_metrics,
        failed_finals_only=args.failed_finals_only,
        label_fontsize=args.label_fontsize,
        label_offset=(args.label_dx, args.label_dy),
        final_label_offset=(args.final_label_dx, args.final_label_dy),
        goal_marker_size=args.goal_marker_size,
    )
    draw_case(
        axes[1],
        "CPM-based priority",
        cpm / "world.csv",
        cpm / "mission.json",
        cpm / "trajectory.csv",
        result=results.get("cpm", {}),
        show_labels=not args.no_labels,
        show_metrics=not args.no_metrics,
        failed_finals_only=args.failed_finals_only,
        label_fontsize=args.label_fontsize,
        label_offset=(args.label_dx, args.label_dy),
        final_label_offset=(args.final_label_dx, args.final_label_dy),
        goal_marker_size=args.goal_marker_size,
    )

    png_path = args.out.with_suffix(".png")
    pdf_path = args.out.with_suffix(".pdf")
    fig.savefig(png_path, dpi=300, bbox_inches="tight")
    fig.savefig(pdf_path, bbox_inches="tight")
    print(f"saved {png_path}")
    print(f"saved {pdf_path}")


if __name__ == "__main__":
    main()
