#!/usr/bin/env python3
"""Generate a random maze, then exec the ROS node passed by roslaunch."""

import argparse
import os
import subprocess
import sys
from pathlib import Path


def parse_args():
    parser = argparse.ArgumentParser(
        description="roslaunch prefix that generates a random maze before node start."
    )
    parser.add_argument("--generator", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--mission")
    parser.add_argument("--seed", default="-1")
    parser.add_argument("--grid-resolution", default="0.5")
    parser.add_argument("--open-ratio", default="0.48")
    parser.add_argument("--min-x")
    parser.add_argument("--max-x")
    parser.add_argument("--min-y")
    parser.add_argument("--max-y")
    parser.add_argument("--center-z", default="1.25")
    parser.add_argument("--wall-height", default="2.5")
    parser.add_argument("command", nargs=argparse.REMAINDER)
    args = parser.parse_args()

    if args.command and args.command[0] == "--":
        args.command = args.command[1:]
    if not args.command:
        parser.error("missing command to exec after '--'")

    return args


def add_optional(cmd, name, value):
    if value is not None and value != "":
        cmd.extend([name, value])


def main():
    args = parse_args()
    generator = Path(args.generator)
    cmd = [
        sys.executable,
        str(generator),
        "--output",
        args.output,
        "--seed",
        args.seed,
        "--grid-resolution",
        args.grid_resolution,
        "--open-ratio",
        args.open_ratio,
        "--center-z",
        args.center_z,
        "--wall-height",
        args.wall_height,
    ]
    add_optional(cmd, "--mission", args.mission)
    add_optional(cmd, "--min-x", args.min_x)
    add_optional(cmd, "--max-x", args.max_x)
    add_optional(cmd, "--min-y", args.min_y)
    add_optional(cmd, "--max-y", args.max_y)

    subprocess.run(cmd, check=True)
    sys.stdout.flush()
    sys.stderr.flush()
    os.execvp(args.command[0], args.command)


if __name__ == "__main__":
    main()
