#!/usr/bin/env python3
"""Generate a closed random maze with selected single-file passages."""

import argparse
import json
import random
from collections import deque
from pathlib import Path


QUADROTORS = {
    "crazyflie": {
        "max_vel": [1.0, 1.0, 1.0],
        "max_acc": [2.0, 2.0, 2.0],
        "radius": 0.15,
        "nominal_velocity": 1.0,
        "downwash": 2.0,
    },
    "default": {
        "max_vel": [1.0, 1.0, 1.0],
        "max_acc": [2.0, 2.0, 2.0],
        "radius": 0.15,
        "nominal_velocity": 1.0,
        "downwash": 2.0,
    },
}


def parse_args():
    parser = argparse.ArgumentParser(
        description="Generate a closed maze CSV and mission JSON for dlsc_gc_planner."
    )
    parser.add_argument("--world-output", required=True, help="Output world CSV path.")
    parser.add_argument("--mission-output", required=True, help="Output mission JSON path.")
    parser.add_argument(
        "--seed",
        type=int,
        default=-1,
        help="Random seed. Negative values mean use system randomness.",
    )
    parser.add_argument("--cols", type=int, default=12, help="Maze room columns.")
    parser.add_argument("--rows", type=int, default=10, help="Maze room rows.")
    parser.add_argument("--agents", type=int, default=10)
    parser.add_argument("--cell-size", type=float, default=0.5)
    parser.add_argument(
        "--wide-ratio",
        type=float,
        default=0.14,
        help=(
            "Fraction of closed-maze corridor cells to widen. Cells not selected "
            "stay one-grid-cell wide, which is single-file for the default agent radius."
        ),
    )
    parser.add_argument(
        "--extra-wide-ratio",
        type=float,
        default=0.01,
        help="Fraction of corridor cells to turn into small wider passing pockets.",
    )
    parser.add_argument(
        "--extra-open-ratio",
        type=float,
        default=0.03,
        help="Fraction of extra internal walls to open after building the maze.",
    )
    parser.add_argument(
        "--min-goal-distance",
        type=int,
        default=18,
        help="Minimum fine-grid path distance between each start and goal.",
    )
    parser.add_argument(
        "--min-spawn-separation",
        type=int,
        default=4,
        help="Minimum Manhattan distance between selected start cells.",
    )
    parser.add_argument("--agent-z", type=float, default=1.0)
    parser.add_argument("--wall-center-z", type=float, default=1.25)
    parser.add_argument("--wall-height", type=float, default=2.5)
    return parser.parse_args()


def fmt(value):
    return f"{value:.6f}".rstrip("0").rstrip(".")


def room_to_grid(room):
    col, row = room
    return 2 * col + 1, 2 * row + 1


def room_neighbors(room, cols, rows):
    col, row = room
    for dc, dr in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        nc = col + dc
        nr = row + dr
        if 0 <= nc < cols and 0 <= nr < rows:
            yield nc, nr


def grid_neighbors(cell, width, height):
    x, y = cell
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        nx = x + dx
        ny = y + dy
        if 0 <= nx < width and 0 <= ny < height:
            yield nx, ny


def carve_maze(cols, rows, rng):
    width = 2 * cols + 1
    height = 2 * rows + 1
    opened = set()
    visited = set()

    start = (rng.randrange(cols), rng.randrange(rows))
    visited.add(start)
    opened.add(room_to_grid(start))
    stack = [start]

    while stack:
        room = stack[-1]
        candidates = [
            neighbor
            for neighbor in room_neighbors(room, cols, rows)
            if neighbor not in visited
        ]
        if not candidates:
            stack.pop()
            continue

        nxt = rng.choice(candidates)
        visited.add(nxt)
        room_cell = room_to_grid(room)
        next_cell = room_to_grid(nxt)
        wall_cell = ((room_cell[0] + next_cell[0]) // 2, (room_cell[1] + next_cell[1]) // 2)
        opened.add(wall_cell)
        opened.add(next_cell)
        stack.append(nxt)

    return opened, width, height


def add_extra_openings(opened, width, height, ratio, rng):
    if ratio <= 0.0:
        return

    candidates = []
    for y in range(1, height - 1):
        for x in range(1, width - 1):
            if (x, y) in opened:
                continue
            horizontal = (x - 1, y) in opened and (x + 1, y) in opened
            vertical = (x, y - 1) in opened and (x, y + 1) in opened
            if horizontal or vertical:
                candidates.append((x, y))

    rng.shuffle(candidates)
    extra_count = int(round(len(candidates) * ratio))
    for cell in candidates[:extra_count]:
        opened.add(cell)


def inside_inner_grid(cell, width, height):
    x, y = cell
    return 1 <= x < width - 1 and 1 <= y < height - 1


def manhattan(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def corridor_orientation(cell, opened):
    x, y = cell
    left = (x - 1, y) in opened
    right = (x + 1, y) in opened
    down = (x, y - 1) in opened
    up = (x, y + 1) in opened
    horizontal = int(left) + int(right)
    vertical = int(down) + int(up)

    if horizontal > vertical:
        return "horizontal"
    if vertical > horizontal:
        return "vertical"
    if x % 2 == 0 and y % 2 == 1:
        return "horizontal"
    if x % 2 == 1 and y % 2 == 0:
        return "vertical"
    return None


def side_offsets(orientation):
    if orientation == "horizontal":
        return ((0, -1), (0, 1))
    if orientation == "vertical":
        return ((-1, 0), (1, 0))
    return ()


def maybe_open_side_cell(opened, base_opened, cell, width, height):
    if not inside_inner_grid(cell, width, height) or cell in base_opened:
        return False
    base_neighbors = sum(1 for neighbor in grid_neighbors(cell, width, height) if neighbor in base_opened)
    if not 1 <= base_neighbors <= 2:
        return False
    opened.add(cell)
    return True


def maybe_open_extra_cell(opened, base_opened, cell, width, height):
    if not inside_inner_grid(cell, width, height) or cell in base_opened or cell in opened:
        return False
    if any(neighbor in base_opened for neighbor in grid_neighbors(cell, width, height)):
        return False
    if not any(neighbor in opened for neighbor in grid_neighbors(cell, width, height)):
        return False
    opened.add(cell)
    return True


def add_mixed_width_passages(base_opened, width, height, wide_ratio, extra_wide_ratio, rng):
    opened = set(base_opened)
    candidates = [
        cell
        for cell in base_opened
        if corridor_orientation(cell, base_opened) is not None
    ]
    rng.shuffle(candidates)

    wide_count = int(round(len(candidates) * wide_ratio))
    wide_cells = candidates[:wide_count]
    for x, y in wide_cells:
        orientation = corridor_orientation((x, y), base_opened)
        for dx, dy in side_offsets(orientation):
            maybe_open_side_cell(opened, base_opened, (x + dx, y + dy), width, height)

    extra_count = int(round(len(candidates) * extra_wide_ratio))
    extra_wide_cells = candidates[wide_count:wide_count + extra_count]
    for x, y in extra_wide_cells:
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            first = (x + dx, y + dy)
            if maybe_open_side_cell(opened, base_opened, first, width, height):
                second = (x + 2 * dx, y + 2 * dy)
                maybe_open_extra_cell(opened, base_opened, second, width, height)

    return opened


def bfs_distances(start, opened, width, height):
    distances = {start: 0}
    queue = deque([start])
    while queue:
        cell = queue.popleft()
        for nxt in grid_neighbors(cell, width, height):
            if nxt not in opened or nxt in distances:
                continue
            distances[nxt] = distances[cell] + 1
            queue.append(nxt)
    return distances


def choose_agent_pairs(
    room_cells,
    opened,
    width,
    height,
    agent_count,
    min_distance,
    min_spawn_separation,
    rng,
):
    if agent_count * 2 > len(room_cells):
        raise ValueError("Too many agents for the number of maze rooms")

    rng.shuffle(room_cells)
    distance_cache = {}
    pairs_by_distance = []
    for start in room_cells:
        distance_cache[start] = bfs_distances(start, opened, width, height)
        for goal in room_cells:
            if start == goal:
                continue
            distance = distance_cache[start].get(goal)
            if distance is not None:
                pairs_by_distance.append((distance, start, goal))

    if not pairs_by_distance:
        raise ValueError("Generated maze has no connected start/goal pairs")

    selected = []
    reserved = set()
    start_cells = []
    required_distance = min_distance

    while len(selected) < agent_count:
        rng.shuffle(pairs_by_distance)
        candidates = [
            (start, goal, distance)
            for distance, start, goal in pairs_by_distance
            if distance >= required_distance
            and start not in reserved
            and goal not in reserved
            and all(manhattan(start, other) >= min_spawn_separation for other in start_cells)
        ]
        if not candidates:
            required_distance -= 1
            if required_distance < 1:
                raise ValueError("Could not place all agents on connected unique starts/goals")
            continue

        start, goal, distance = rng.choice(candidates)
        selected.append((start, goal, distance))
        reserved.add(start)
        reserved.add(goal)
        start_cells.append(start)

    return selected, required_distance


def world_coord(cell, cell_size):
    return [round(cell[0] * cell_size, 6), round(cell[1] * cell_size, 6)]


def write_world_csv(path, opened, width, height, cell_size, wall_center_z, wall_height):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w") as world_file:
        for y in range(height):
            x = 0
            while x < width:
                if (x, y) in opened:
                    x += 1
                    continue

                start_x = x
                while x + 1 < width and (x + 1, y) not in opened:
                    x += 1
                end_x = x

                center_x = 0.5 * (start_x + end_x) * cell_size
                center_y = y * cell_size
                size_x = (end_x - start_x + 1) * cell_size
                row = [
                    center_x,
                    center_y,
                    wall_center_z,
                    size_x,
                    cell_size,
                    wall_height,
                ]
                world_file.write(",".join(fmt(value) for value in row))
                world_file.write("\n")
                x += 1


def write_mission_json(path, pairs, width, height, cell_size, agent_z, wall_height):
    path.parent.mkdir(parents=True, exist_ok=True)
    agents = []
    for idx, (start_cell, goal_cell, _) in enumerate(pairs, start=1):
        start_xy = world_coord(start_cell, cell_size)
        goal_xy = world_coord(goal_cell, cell_size)
        agents.append(
            {
                "type": "crazyflie",
                "cid": idx,
                "start": [start_xy[0], start_xy[1], agent_z],
                "goal": [goal_xy[0], goal_xy[1], agent_z],
            }
        )

    mission = {
        "quadrotors": QUADROTORS,
        "world": [
            {
                "dimension": [
                    -cell_size,
                    -cell_size,
                    0.0,
                    width * cell_size,
                    height * cell_size,
                    wall_height,
                ]
            }
        ],
        "agents": agents,
        "obstacles": [],
    }

    with path.open("w") as mission_file:
        json.dump(mission, mission_file, indent=2)
        mission_file.write("\n")


def main():
    args = parse_args()
    if args.cols < 2 or args.rows < 2:
        raise ValueError("--cols and --rows must be at least 2")
    if args.agents < 1:
        raise ValueError("--agents must be positive")
    if args.cell_size <= 0.0:
        raise ValueError("--cell-size must be positive")
    if not 0.0 <= args.wide_ratio <= 1.0:
        raise ValueError("--wide-ratio must be between 0 and 1")
    if not 0.0 <= args.extra_wide_ratio <= 1.0:
        raise ValueError("--extra-wide-ratio must be between 0 and 1")
    if not 0.0 <= args.extra_open_ratio <= 1.0:
        raise ValueError("--extra-open-ratio must be between 0 and 1")
    if args.min_spawn_separation < 0:
        raise ValueError("--min-spawn-separation must be non-negative")

    rng = random.Random()
    if args.seed >= 0:
        rng.seed(args.seed)

    base_opened, width, height = carve_maze(args.cols, args.rows, rng)
    add_extra_openings(base_opened, width, height, args.extra_open_ratio, rng)
    opened = add_mixed_width_passages(
        base_opened,
        width,
        height,
        args.wide_ratio,
        args.extra_wide_ratio,
        rng,
    )
    room_cells = [room_to_grid((col, row)) for row in range(args.rows) for col in range(args.cols)]
    pairs, actual_min_distance = choose_agent_pairs(
        room_cells,
        base_opened,
        width,
        height,
        args.agents,
        args.min_goal_distance,
        args.min_spawn_separation,
        rng,
    )

    world_output = Path(args.world_output)
    mission_output = Path(args.mission_output)
    write_world_csv(
        world_output,
        opened,
        width,
        height,
        args.cell_size,
        args.wall_center_z,
        args.wall_height,
    )
    write_mission_json(
        mission_output,
        pairs,
        width,
        height,
        args.cell_size,
        args.agent_z,
        args.wall_height,
    )

    wall_cells = width * height - len(opened)
    widened_cells = len(opened) - len(base_opened)
    min_pair_distance = min(distance for _, _, distance in pairs)
    print(
        "[random_closed_special_maze] wrote "
        f"{world_output} ({wall_cells} wall cells compressed to CSV) and "
        f"{mission_output} ({args.agents} agents, min path {min_pair_distance}, "
        f"requested min {actual_min_distance}, widened cells {widened_cells})"
    )


if __name__ == "__main__":
    main()
