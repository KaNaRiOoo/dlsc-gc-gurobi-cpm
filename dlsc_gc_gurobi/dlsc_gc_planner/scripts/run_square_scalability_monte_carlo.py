#!/usr/bin/env python3
"""Run the 20x20 square-maze scalability Monte Carlo batch.

Default batch:
  6 agent counts (10, 20, 30, 40, 50, 60)
  x 2 priority models (distance, cpm)
  x 30 seeds
  = 360 trials
"""

import sys
from datetime import datetime

import run_random_closed_special_maze_monte_carlo as random_closed_mc


def main():
    pkg = random_closed_mc.package_root()
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    default_output_dir = pkg / "log" / "square_scalability_maze_mc" / timestamp

    defaults = [
        "--agent-counts",
        "10,20,30,40,50,60",
        "--trials",
        "30",
        "--timeout",
        "300",
        "--maze-cols",
        "19",
        "--maze-rows",
        "19",
        "--cell-size",
        str(20.0 / 39.0),
        "--wide-ratio",
        "0.20",
        "--extra-wide-ratio",
        "0.03",
        "--extra-open-ratio",
        "0.05",
        "--min-goal-distance",
        "34",
        "--min-spawn-separation",
        "3",
        "--scenario-template",
        "square_scalability_maze_{agents}agents",
        "--mission-file",
        "square_scalability_maze/current.json",
        "--world-file",
        "square_scalability_maze/current.csv",
        "--launch-file",
        "simulation_square_scalability_maze.launch",
        "--output-dir",
        str(default_output_dir),
    ]

    random_closed_mc.main(defaults + sys.argv[1:])


if __name__ == "__main__":
    main()
