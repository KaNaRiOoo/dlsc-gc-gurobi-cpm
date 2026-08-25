#!/usr/bin/env python3
"""Generate Monte Carlo deadlock-resolution scenarios for dlsc_gc_planner."""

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


SCENARIOS = ("asymmetric_corridor", "junction_deadlock", "deadend_trap")


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", choices=SCENARIOS, required=True)
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--agents", type=int, default=4)
    parser.add_argument("--world-output", required=True)
    parser.add_argument("--mission-output", required=True)
    parser.add_argument("--width", type=int, default=36)
    parser.add_argument("--height", type=int, default=24)
    parser.add_argument("--cell-size", type=float, default=0.5)
    parser.add_argument("--agent-z", type=float, default=1.0)
    parser.add_argument("--wall-center-z", type=float, default=1.25)
    parser.add_argument("--wall-height", type=float, default=2.5)
    return parser.parse_args()


def clamp(value, low, high):
    return max(low, min(high, value))


def add_rect(free, x0, y0, x1, y1, width, height):
    x0 = clamp(x0, 1, width - 2)
    x1 = clamp(x1, 1, width - 2)
    y0 = clamp(y0, 1, height - 2)
    y1 = clamp(y1, 1, height - 2)
    for y in range(min(y0, y1), max(y0, y1) + 1):
        for x in range(min(x0, x1), max(x0, x1) + 1):
            free.add((x, y))


def center(cell, cell_size, z):
    x, y = cell
    return [round(x * cell_size, 6), round(y * cell_size, 6), z]


def neighbors(cell, width, height):
    x, y = cell
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        nxt = (x + dx, y + dy)
        if 0 <= nxt[0] < width and 0 <= nxt[1] < height:
            yield nxt


def bfs(free, start, goal, width, height):
    if start not in free or goal not in free:
        return None
    parent = {start: None}
    queue = deque([start])
    while queue:
        cell = queue.popleft()
        if cell == goal:
            path = []
            while cell is not None:
                path.append(cell)
                cell = parent[cell]
            return list(reversed(path))
        for nxt in neighbors(cell, width, height):
            if nxt not in free or nxt in parent:
                continue
            parent[nxt] = cell
            queue.append(nxt)
    return None


def reachable_from(free, start, width, height):
    visited = set()
    queue = deque([start])
    if start not in free:
        return visited
    visited.add(start)
    while queue:
        cell = queue.popleft()
        for nxt in neighbors(cell, width, height):
            if nxt in free and nxt not in visited:
                visited.add(nxt)
                queue.append(nxt)
    return visited


def jitter(cell, rng, free):
    x, y = cell
    if cell in free:
        return cell
    candidates = [(x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)]
    rng.shuffle(candidates)
    for cand in candidates:
        if cand in free:
            return cand
    return cell


def build_asymmetric_corridor(width, height, rng):
    free = set()
    y = rng.randint(height // 2 - 3, height // 2 + 3)
    add_rect(free, 1, y - 1, 3, y + 1, width, height)
    add_rect(free, width - 4, y - 1, width - 2, y + 1, width, height)
    add_rect(free, 3, y, width - 4, y, width, height)

    pocket_x0 = rng.randint(6, 9)
    pocket_x1 = pocket_x0 + rng.randint(2, 3)
    pocket_y0 = min(height - 2, y + 2)
    pocket_y1 = min(height - 2, pocket_y0 + rng.randint(2, 3))
    connector_x = (pocket_x0 + pocket_x1) // 2
    add_rect(free, connector_x, y, connector_x, pocket_y0, width, height)
    add_rect(free, pocket_x0, pocket_y0, pocket_x1, pocket_y1, width, height)

    # A tiny one-cell notch keeps the corridor asymmetric without widening the main lane.
    notch_x = rng.randint(width - 10, width - 6)
    add_rect(free, notch_x, y - 2, notch_x, y - 1, width, height)
    pass_x0 = rng.randint(width - 14, width - 11)
    pass_x1 = pass_x0 + 2
    pass_y0 = max(1, y - 4)
    pass_y1 = max(1, y - 3)
    pass_x = (pass_x0 + pass_x1) // 2
    add_rect(free, pass_x, pass_y1, pass_x, y, width, height)
    add_rect(free, pass_x0, pass_y0, pass_x1, pass_y1, width, height)

    pairs = [
        ((2, y - 1), (width - 3, y + 1)),
        ((2, y + 1), (width - 3, y)),
        ((width - 3, y - 1), (2, y)),
        ((width - 2, y + 1), (3, y + 1)),
        ((width - 3, y - 1), (2, y - 1)),
        ((width - 2, y + 1), (pocket_x0 + 1, pocket_y1 - 1)),
    ]
    return free, pairs


def build_junction_deadlock(width, height, rng):
    free = set()
    cx = rng.randint(width // 2 - 3, width // 2 + 3)
    cy = rng.randint(height // 2 - 3, height // 2 + 3)
    add_rect(free, cx - 1, 1, cx + 1, 3, width, height)
    add_rect(free, cx - 1, height - 4, cx + 1, height - 2, width, height)
    add_rect(free, 1, cy - 1, 3, cy + 1, width, height)
    add_rect(free, width - 4, cy - 1, width - 2, cy + 1, width, height)
    add_rect(free, cx, 3, cx, height - 4, width, height)
    add_rect(free, 3, cy, width - 4, cy, width, height)

    # Small side pockets vary the topology but the cross-shaped main lanes stay single-file.
    if rng.random() < 0.7:
        add_rect(free, cx + 1, cy + 1, cx + 2, cy + 2, width, height)
    if rng.random() < 0.5:
        add_rect(free, cx - 2, cy - 2, cx - 1, cy - 1, width, height)

    pairs = [
        ((cx - 1, 2), (cx + 1, height - 3)),
        ((cx + 1, height - 3), (cx - 1, 2)),
        ((2, cy - 1), (width - 3, cy + 1)),
        ((width - 3, cy + 1), (2, cy - 1)),
        ((cx + 1, 2), (width - 3, cy - 1)),
        ((cx - 1, height - 3), (2, cy + 1)),
    ]
    return free, pairs


def build_deadend_trap(width, height, rng):
    free = set()
    y = rng.randint(height // 2 - 2, height // 2 + 2)
    corridor_end = 1
    corridor_exit = width // 2 - 2
    room_x0 = corridor_exit
    room_y0 = max(2, y - 5)
    room_y1 = min(height - 2, y + 5)

    # Hammer shape: a one-cell-wide dead-end corridor on the left and a wide room on the right.
    add_rect(free, corridor_end, y, corridor_exit, y, width, height)
    add_rect(free, room_x0, room_y0, width - 2, room_y1, width, height)

    right_goal_cells = [
        (x, yy)
        for x in range(room_x0 + 4, width - 2)
        for yy in range(room_y0 + 1, room_y1)
        if yy != y
    ]
    rng.shuffle(right_goal_cells)
    right_start_cells = [
        (x, yy)
        for x in range(room_x0 + 1, width - 2)
        for yy in range(room_y0 + 1, room_y1)
        if (x, yy) not in right_goal_cells[:2]
    ]
    rng.shuffle(right_start_cells)

    pairs = [
        # Two agents start near the blind end of the left corridor and go to random room goals.
        ((3, y), right_goal_cells[0]),
        ((4, y), right_goal_cells[1]),
        # Two agents start at random positions in the open room and go to the blind end.
        (right_start_cells[0], (1, y)),
        (right_start_cells[1], (2, y)),
        # Fallback candidates for larger agent counts.
        (right_start_cells[2], (5, y)),
        (right_start_cells[3], (6, y)),
    ]
    return free, pairs


def build_scenario(name, width, height, rng):
    if name == "asymmetric_corridor":
        return build_asymmetric_corridor(width, height, rng)
    if name == "junction_deadlock":
        return build_junction_deadlock(width, height, rng)
    if name == "deadend_trap":
        return build_deadend_trap(width, height, rng)
    raise ValueError(name)


def choose_pairs(free, preferred_pairs, agent_count, width, height, rng):
    pairs = []
    used = set()
    for start, goal in preferred_pairs:
        start = jitter(start, rng, free)
        goal = jitter(goal, rng, free)
        if start == goal or start in used or goal in used:
            continue
        if bfs(free, start, goal, width, height) is None:
            continue
        pairs.append((start, goal))
        used.add(start)
        used.add(goal)
        if len(pairs) >= agent_count:
            return pairs

    reachable = list(reachable_from(free, next(iter(free)), width, height))
    rng.shuffle(reachable)
    for start in reachable:
        if start in used:
            continue
        far_goals = sorted(
            (cell for cell in reachable if cell not in used and cell != start),
            key=lambda cell: abs(cell[0] - start[0]) + abs(cell[1] - start[1]),
            reverse=True,
        )
        for goal in far_goals[:12]:
            if bfs(free, start, goal, width, height) is None:
                continue
            pairs.append((start, goal))
            used.add(start)
            used.add(goal)
            break
        if len(pairs) >= agent_count:
            return pairs

    raise RuntimeError(f"Could not place {agent_count} connected start/goal pairs")


def write_world(path, free, width, height, cell_size, center_z, wall_height):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w") as world_file:
        for y in range(height):
            x = 0
            while x < width:
                if (x, y) in free:
                    x += 1
                    continue
                start_x = x
                while x + 1 < width and (x + 1, y) not in free:
                    x += 1
                end_x = x
                center_x = 0.5 * (start_x + end_x) * cell_size
                center_y = y * cell_size
                size_x = (end_x - start_x + 1) * cell_size
                row = [center_x, center_y, center_z, size_x, cell_size, wall_height]
                world_file.write(",".join(format_number(value) for value in row))
                world_file.write("\n")
                x += 1


def format_number(value):
    return f"{value:.6f}".rstrip("0").rstrip(".")


def write_mission(path, pairs, width, height, cell_size, agent_z, wall_height):
    path.parent.mkdir(parents=True, exist_ok=True)
    agents = []
    for idx, (start, goal) in enumerate(pairs, start=1):
        agents.append(
            {
                "type": "crazyflie",
                "cid": idx,
                "start": center(start, cell_size, agent_z),
                "goal": center(goal, cell_size, agent_z),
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
                    width * cell_size + cell_size,
                    height * cell_size + cell_size,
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


def generate(args):
    rng = random.Random(args.seed)
    last_error = None
    for attempt in range(100):
        try:
            free, preferred_pairs = build_scenario(args.scenario, args.width, args.height, rng)
            pairs = choose_pairs(free, preferred_pairs, args.agents, args.width, args.height, rng)
            for start, goal in pairs:
                if bfs(free, start, goal, args.width, args.height) is None:
                    raise RuntimeError(f"unreachable pair {start}->{goal}")
            return free, pairs
        except RuntimeError as exc:
            last_error = exc
            rng.seed(args.seed + attempt + 1)
    raise RuntimeError(f"failed to generate connected scenario: {last_error}")


def main():
    args = parse_args()
    if args.agents < 1:
        raise ValueError("--agents must be positive")
    if args.width < 12 or args.height < 12:
        raise ValueError("--width and --height must be at least 12")
    if args.cell_size <= 0:
        raise ValueError("--cell-size must be positive")

    free, pairs = generate(args)
    world_output = Path(args.world_output)
    mission_output = Path(args.mission_output)
    write_world(world_output, free, args.width, args.height, args.cell_size,
                args.wall_center_z, args.wall_height)
    write_mission(mission_output, pairs, args.width, args.height, args.cell_size,
                  args.agent_z, args.wall_height)
    print(
        f"{args.scenario},seed={args.seed},agents={len(pairs)},"
        f"world={world_output},mission={mission_output}"
    )


if __name__ == "__main__":
    main()
