#!/usr/bin/env bash
set -eo pipefail

cd /home/ka/Desktop/srtp/dlsc_gc_gurobi_cpm
source /home/ka/Desktop/srtp/dlsc_gc_gurobi/devel/setup.bash
export ROS_PACKAGE_PATH="$PWD/dlsc_gc_gurobi:${ROS_PACKAGE_PATH:-}"

OUT="dlsc_gc_gurobi/dlsc_gc_planner/log/square_scalability_maze_mc/20260518_212544"

python3 dlsc_gc_gurobi/dlsc_gc_planner/scripts/run_square_scalability_monte_carlo.py \
  --output-dir "$OUT" \
  --timeout 300 \
  --agent-counts 40 \
  --priority-model distance \
  --seed-start 2 \
  --trials 29

python3 dlsc_gc_gurobi/dlsc_gc_planner/scripts/run_square_scalability_monte_carlo.py \
  --output-dir "$OUT" \
  --timeout 300 \
  --agent-counts 40 \
  --priority-model cpm \
  --seed-start 1 \
  --trials 30

python3 dlsc_gc_gurobi/dlsc_gc_planner/scripts/run_square_scalability_monte_carlo.py \
  --output-dir "$OUT" \
  --timeout 300 \
  --agent-counts 50,60 \
  --seed-start 1 \
  --trials 30
