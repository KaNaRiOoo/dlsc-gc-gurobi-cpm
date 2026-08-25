#!/usr/bin/env python3
"""Generate a closed large maze world and a connected random-agent mission."""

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
        "--extra-open-ratio",
        type=float,
        default=0.08,
        help="Fraction of extra internal walls to open after building the maze.",
    )
    parser.add_argument(
        "--min-goal-distance",
        type=int,
        default=18,
        help="Minimum fine-grid path distance between each start and goal.",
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


def choose_agent_pairs(room_cells, opened, width, height, agent_count, min_distance, rng):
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
    required_distance = min_distance

    while len(selected) < agent_count:
        rng.shuffle(pairs_by_distance)
        candidates = [
            (start, goal, distance)
            for distance, start, goal in pairs_by_distance
            if distance >= required_distance
            and start not in reserved
            and goal not in reserved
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
    if not 0.0 <= args.extra_open_ratio <= 1.0:
        raise ValueError("--extra-open-ratio must be between 0 and 1")

    rng = random.Random()
    if args.seed >= 0:
        rng.seed(args.seed)

    opened, width, height = carve_maze(args.cols, args.rows, rng)
    add_extra_openings(opened, width, height, args.extra_open_ratio, rng)
    room_cells = [room_to_grid((col, row)) for row in range(args.rows) for col in range(args.cols)]
    pairs, actual_min_distance = choose_agent_pairs(
        room_cells,
        opened,
        width,
        height,
        args.agents,
        args.min_goal_distance,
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
    min_pair_distance = min(distance for _, _, distance in pairs)
    print(
        "[closed_large_maze] wrote "
        f"{world_output} ({wall_cells} wall cells compressed to CSV) and "
        f"{mission_output} ({args.agents} agents, min path {min_pair_distance}, "
        f"requested min {actual_min_distance})"
    )


if __name__ == "__main__":
    main()
