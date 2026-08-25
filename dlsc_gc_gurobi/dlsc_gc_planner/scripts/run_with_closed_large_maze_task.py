#!/usr/bin/env python3
"""Generate the closed large maze task, then exec the ROS node from roslaunch."""

import argparse
import os
import subprocess
import sys
from pathlib import Path


def parse_args():
    parser = argparse.ArgumentParser(
        description="roslaunch prefix for closed large maze task generation."
    )
    parser.add_argument("--generator", required=True)
    parser.add_argument("--world-output", required=True)
    parser.add_argument("--mission-output", required=True)
    parser.add_argument("--seed", default="-1")
    parser.add_argument("--cols", default="12")
    parser.add_argument("--rows", default="10")
    parser.add_argument("--agents", default="10")
    parser.add_argument("--cell-size", default="0.5")
    parser.add_argument("--extra-open-ratio", default="0.08")
    parser.add_argument("--min-goal-distance", default="18")
    parser.add_argument("--agent-z", default="1.0")
    parser.add_argument("--wall-center-z", default="1.25")
    parser.add_argument("--wall-height", default="2.5")
    parser.add_argument("command", nargs=argparse.REMAINDER)
    args = parser.parse_args()

    if args.command and args.command[0] == "--":
        args.command = args.command[1:]
    if not args.command:
        parser.error("missing command to exec after '--'")

    return args


def main():
    args = parse_args()
    generator = Path(args.generator)
    cmd = [
        sys.executable,
        str(generator),
        "--world-output",
        args.world_output,
        "--mission-output",
        args.mission_output,
        "--seed",
        args.seed,
        "--cols",
        args.cols,
        "--rows",
        args.rows,
        "--agents",
        args.agents,
        "--cell-size",
        args.cell_size,
        "--extra-open-ratio",
        args.extra_open_ratio,
        "--min-goal-distance",
        args.min_goal_distance,
        "--agent-z",
        args.agent_z,
        "--wall-center-z",
        args.wall_center_z,
        "--wall-height",
        args.wall_height,
    ]

    subprocess.run(cmd, check=True)
    sys.stdout.flush()
    sys.stderr.flush()
    os.execvp(args.command[0], args.command)


if __name__ == "__main__":
    main()
