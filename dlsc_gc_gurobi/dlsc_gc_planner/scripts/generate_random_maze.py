#!/usr/bin/env python3
"""Generate a random box-obstacle maze CSV for dlsc_gc_planner."""

import argparse
import json
import math
import random
from pathlib import Path


def parse_args():
    parser = argparse.ArgumentParser(
        description="Generate a random dlsc_gc_planner maze CSV."
    )
    parser.add_argument("--output", required=True, help="Output CSV path.")
    parser.add_argument(
        "--mission",
        help="Mission JSON file or mission directory used to infer bounds and portal rows.",
    )
    parser.add_argument(
        "--seed",
        type=int,
        default=None,
        help="Random seed. Negative values mean use system randomness.",
    )
    parser.add_argument("--grid-resolution", type=float, default=0.5)
    parser.add_argument("--open-ratio", type=float, default=0.48)
    parser.add_argument("--min-x", type=float)
    parser.add_argument("--max-x", type=float)
    parser.add_argument("--min-y", type=float)
    parser.add_argument("--max-y", type=float)
    parser.add_argument("--center-z", type=float, default=1.25)
    parser.add_argument("--wall-height", type=float, default=2.5)
    return parser.parse_args()


def first_mission_file(path_text):
    if not path_text:
        return None

    path = Path(path_text)
    if path.is_file():
        return path

    if path.is_dir():
        missions = sorted(path.rglob("*.json"))
        if missions:
            return missions[0]

    return None


def read_mission(path_text):
    path = first_mission_file(path_text)
    if path is None:
        return None

    with path.open() as mission_file:
        return json.load(mission_file)


def round_up_to_grid(value, resolution):
    return math.ceil((value - 1e-9) / resolution) * resolution


def round_down_to_grid(value, resolution):
    return math.floor((value + 1e-9) / resolution) * resolution


def infer_bounds(mission, resolution, args):
    provided = [args.min_x, args.max_x, args.min_y, args.max_y]
    if all(value is not None for value in provided):
        return args.min_x, args.max_x, args.min_y, args.max_y

    if not mission:
        return 0.0, 4.0, 0.0, 4.0

    world = mission["world"][0]["dimension"]
    agents = mission.get("agents", [])
    xs = []
    for agent in agents:
        xs.append(float(agent["start"][0]))
        xs.append(float(agent["goal"][0]))

    if xs:
        left_agent_x = min(xs)
        right_agent_x = max(xs)
        min_x = round_up_to_grid(left_agent_x + 2.0 * resolution, resolution)
        max_x = round_down_to_grid(right_agent_x - 2.0 * resolution, resolution)
    else:
        min_x = round_up_to_grid(float(world[0]) + 0.5 * resolution, resolution)
        max_x = round_down_to_grid(float(world[3]) - 0.5 * resolution, resolution)

    min_y = round_up_to_grid(float(world[1]) + 0.5 * resolution, resolution)
    max_y = round_down_to_grid(float(world[4]) - 0.5 * resolution, resolution)

    return (
        args.min_x if args.min_x is not None else min_x,
        args.max_x if args.max_x is not None else max_x,
        args.min_y if args.min_y is not None else min_y,
        args.max_y if args.max_y is not None else max_y,
    )


def centers(min_value, max_value, resolution):
    count = int(round((max_value - min_value) / resolution)) + 1
    return [min_value + idx * resolution for idx in range(count)]


def portal_rows(mission, y_centers, resolution):
    if not mission:
        return set(range(max(0, len(y_centers) // 2 - 1), min(len(y_centers), len(y_centers) // 2 + 2)))

    rows = set()
    for agent in mission.get("agents", []):
        for key in ("start", "goal"):
            y = float(agent[key][1])
            row = int(round((y - y_centers[0]) / resolution))
            if 0 <= row < len(y_centers):
                rows.add(row)

    if rows:
        return rows

    mid = len(y_centers) // 2
    return set(range(max(0, mid - 1), min(len(y_centers), mid + 2)))


def neighbors(cell, width, height):
    x, y = cell
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        nx = x + dx
        ny = y + dy
        if 0 <= nx < width and 0 <= ny < height:
            yield nx, ny


def carve_biased_path(rng, opened, width, height, start_row, goal_row):
    current = (0, start_row)
    goal = (width - 1, goal_row)
    opened.add(current)

    guard = width * height * 8
    while current != goal and guard > 0:
        guard -= 1
        x, y = current
        candidates = []

        if x < goal[0]:
            candidates.extend([(x + 1, y)] * 5)
        if y < goal[1]:
            candidates.extend([(x, y + 1)] * 3)
        if y > goal[1]:
            candidates.extend([(x, y - 1)] * 3)

        for cand in neighbors(current, width, height):
            candidates.append(cand)

        current = rng.choice(candidates)
        opened.add(current)


def generate_grid(width, height, portals, open_ratio, rng):
    opened = set()
    min_portal = min(portals)
    max_portal = max(portals)
    left_goal_row = rng.choice(sorted(portals))
    right_goal_row = rng.choice(sorted(portals))

    for row in range(min_portal, max_portal + 1):
        opened.add((0, row))
        opened.add((width - 1, row))

    carve_biased_path(rng, opened, width, height, left_goal_row, right_goal_row)

    target_open = max(len(opened), int(round(width * height * open_ratio)))
    frontier = {candidate for cell in opened for candidate in neighbors(cell, width, height)}
    frontier.difference_update(opened)

    while len(opened) < target_open and frontier:
        cell = rng.choice(tuple(frontier))
        frontier.remove(cell)
        opened.add(cell)
        for candidate in neighbors(cell, width, height):
            if candidate not in opened:
                frontier.add(candidate)

    return opened


def fmt(value):
    return f"{value:.6f}".rstrip("0").rstrip(".")


def main():
    args = parse_args()
    if args.grid_resolution <= 0.0:
        raise ValueError("--grid-resolution must be positive")
    if not 0.05 <= args.open_ratio <= 0.95:
        raise ValueError("--open-ratio must be between 0.05 and 0.95")

    rng = random.Random()
    if args.seed is not None and args.seed >= 0:
        rng.seed(args.seed)

    mission = read_mission(args.mission)
    min_x, max_x, min_y, max_y = infer_bounds(mission, args.grid_resolution, args)
    x_centers = centers(min_x, max_x, args.grid_resolution)
    y_centers = centers(min_y, max_y, args.grid_resolution)

    if len(x_centers) < 3 or len(y_centers) < 3:
        raise ValueError("Maze bounds are too small for the chosen grid resolution")

    portals = portal_rows(mission, y_centers, args.grid_resolution)
    opened = generate_grid(
        len(x_centers), len(y_centers), portals, args.open_ratio, rng
    )

    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("w") as csv_file:
        for x_idx, x in enumerate(x_centers):
            for y_idx, y in enumerate(y_centers):
                if (x_idx, y_idx) in opened:
                    continue
                row = [
                    x,
                    y,
                    args.center_z,
                    args.grid_resolution,
                    args.grid_resolution,
                    args.wall_height,
                ]
                csv_file.write(",".join(fmt(value) for value in row))
                csv_file.write("\n")

    obstacle_count = len(x_centers) * len(y_centers) - len(opened)
    print(
        f"[random_maze] wrote {output} with {obstacle_count} obstacles "
        f"({len(opened)} free cells)"
    )


if __name__ == "__main__":
    main()
