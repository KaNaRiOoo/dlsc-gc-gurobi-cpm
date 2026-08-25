#!/usr/bin/env python3
"""Run Monte Carlo trials for the random closed special maze task."""

import argparse
import csv
import math
import os
import shlex
import shutil
import signal
import subprocess
import sys
import time
from collections import defaultdict
from datetime import datetime
from pathlib import Path


SCENARIO = "random_closed_special_maze"
PRIORITY_MODEL_CHOICES = ["distance", "cpm"]
DEFAULT_PRIORITY_MODELS = ["distance", "cpm"]
RAW_HEADER = [
    "scenario",
    "seed",
    "priority_model",
    "status",
    "success",
    "return_code",
    "timeout",
    "agents",
    "maze_cols",
    "maze_rows",
    "cell_size",
    "wide_ratio",
    "extra_wide_ratio",
    "extra_open_ratio",
    "min_goal_distance",
    "min_spawn_separation",
    "flight_time",
    "total_distance",
    "mapf_time",
    "planning_time_per_agent",
    "latency",
    "safety_ratio_agent",
    "safety_ratio_obstacle",
    "smoothness",
    "energy",
    "result_file",
    "world_file",
    "mission_file",
]


SUMMARY_HEADER = [
    "scenario",
    "priority_model",
    "trials",
    "successes",
    "success_rate",
    "mean_flight_time",
    "mean_total_distance",
    "mean_mapf_time",
    "mean_planning_time_per_agent",
    "mean_latency",
    "mean_safety_ratio_agent",
    "mean_safety_ratio_obstacle",
    "mean_smoothness",
    "mean_energy",
]


COMPARISON_HEADER = ["metric", "scenario", "distance", "cpm", "change_percent"]

COMPARISON_METRICS = {
    "success_rate": "success_rate",
    "flight_time": "mean_flight_time",
    "total_distance": "mean_total_distance",
    "mapf_time": "mean_mapf_time",
    "planning_time_per_agent": "mean_planning_time_per_agent",
    "latency": "mean_latency",
    "safety_ratio_agent": "mean_safety_ratio_agent",
    "safety_ratio_obstacle": "mean_safety_ratio_obstacle",
    "smoothness": "mean_smoothness",
    "energy": "mean_energy",
}


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trials", type=int, default=30)
    parser.add_argument("--seed-start", type=int, default=1)
    parser.add_argument("--timeout", type=float, default=900.0)
    parser.add_argument("--agents", type=int, default=10)
    parser.add_argument(
        "--agent-counts",
        help=(
            "Comma-separated agent counts to run in one batch, for example "
            "10,20,30. If omitted, --agents is used."
        ),
    )
    parser.add_argument("--maze-cols", type=int, default=18)
    parser.add_argument("--maze-rows", type=int, default=14)
    parser.add_argument("--cell-size", type=float, default=0.5)
    parser.add_argument("--wide-ratio", type=float, default=0.14)
    parser.add_argument("--extra-wide-ratio", type=float, default=0.01)
    parser.add_argument("--extra-open-ratio", type=float, default=0.03)
    parser.add_argument("--min-goal-distance", type=int, default=36)
    parser.add_argument("--min-spawn-separation", type=int, default=4)
    parser.add_argument("--rviz", action="store_true")
    parser.add_argument("--priority-model", choices=PRIORITY_MODEL_CHOICES, action="append")
    parser.add_argument(
        "--scenario-template",
        default=SCENARIO,
        help=(
            "Scenario label written to result CSVs. May include {agents}; if "
            "--agent-counts has multiple values and this is left as the default, "
            "the agent count is appended automatically."
        ),
    )
    parser.add_argument(
        "--mission-file",
        default=f"{SCENARIO}/current.json",
        help="Mission path relative to dlsc_gc_planner/missions.",
    )
    parser.add_argument(
        "--world-file",
        default=f"{SCENARIO}/current.csv",
        help="World CSV path relative to dlsc_gc_planner/world.",
    )
    parser.add_argument(
        "--launch-file",
        default="simulation_random_closed_special_maze.launch",
        help="Launch file in dlsc_gc_planner/launch used for each trial.",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        help=(
            "Directory for Monte Carlo artifacts. Defaults to "
            "log/random_closed_special_maze_mc/<timestamp>."
        ),
    )
    return parser.parse_args(argv)


def parse_agent_counts(args):
    if not args.agent_counts:
        return [args.agents]

    counts = []
    for item in args.agent_counts.split(","):
        item = item.strip()
        if not item:
            continue
        counts.append(int(item))
    if not counts:
        raise ValueError("--agent-counts must contain at least one integer")
    if any(count < 1 for count in counts):
        raise ValueError("--agent-counts values must be positive")
    return counts


def scenario_label(args, agents, multiple_agent_counts):
    if "{agents}" in args.scenario_template:
        return args.scenario_template.format(agents=agents)
    if multiple_agent_counts and args.scenario_template == SCENARIO:
        return f"{SCENARIO}_{agents}agents"
    return args.scenario_template


def package_root():
    return Path(__file__).resolve().parents[1]


def setup_bash_candidates(pkg):
    for root in (pkg.parent, pkg.parents[1]):
        yield root / "devel" / "setup.bash"


def find_setup_bash(pkg):
    for setup_bash in setup_bash_candidates(pkg):
        if setup_bash.exists():
            return setup_bash
    return None


def file_snapshot(pattern):
    snapshot = {}
    for path in pattern.parent.glob(pattern.name):
        if not path.is_file():
            continue
        stat = path.stat()
        snapshot[path] = (stat.st_mtime_ns, stat.st_size)
    return snapshot


def latest_changed_file(pattern, before_snapshot):
    candidates = []
    for path in pattern.parent.glob(pattern.name):
        if not path.is_file():
            continue
        stat = path.stat()
        stamp = (stat.st_mtime_ns, stat.st_size)
        if before_snapshot.get(path) != stamp:
            candidates.append((stat.st_mtime_ns, path))
    if not candidates:
        return None
    return max(candidates)[1]


def read_summary_rows(summary_path):
    if not summary_path.exists():
        return []
    with summary_path.open() as summary_file:
        return list(csv.DictReader(summary_file))


def as_float(row, key, default=math.nan):
    try:
        return float(row.get(key, default))
    except (TypeError, ValueError):
        return default


def median_dt(times):
    deltas = [b - a for a, b in zip(times, times[1:]) if b > a]
    if not deltas:
        return 0.0
    deltas.sort()
    return deltas[len(deltas) // 2]


def norm_sq(vec):
    return sum(value * value for value in vec)


def parse_result_metrics(result_path):
    if result_path is None or not result_path.exists():
        return {"smoothness": math.nan, "energy": math.nan}

    positions = defaultdict(list)
    accelerations = defaultdict(list)
    times = defaultdict(list)

    with result_path.open() as result_file:
        reader = csv.reader(result_file)
        try:
            header = next(reader)
        except StopIteration:
            return {"smoothness": math.nan, "energy": math.nan}

        chunk_size = 12 if "vx" in header[:12] else 6
        for row in reader:
            if not row:
                continue
            for offset in range(0, len(row), chunk_size):
                chunk = row[offset:offset + chunk_size]
                if len(chunk) < 5 or chunk[0] == "":
                    continue
                try:
                    agent_id = int(float(chunk[0]))
                    t = float(chunk[1])
                    p = (float(chunk[2]), float(chunk[3]), float(chunk[4]))
                except ValueError:
                    continue

                positions[agent_id].append(p)
                times[agent_id].append(t)
                if chunk_size >= 11:
                    try:
                        accelerations[agent_id].append(
                            (float(chunk[8]), float(chunk[9]), float(chunk[10]))
                        )
                    except ValueError:
                        pass

    energy_total = 0.0
    smooth_total = 0.0
    smooth_count = 0
    for agent_id, pts in positions.items():
        if len(pts) < 3:
            continue
        dt = median_dt(times[agent_id])
        if dt <= 0:
            continue

        accs = accelerations.get(agent_id)
        if accs and len(accs) == len(pts):
            for acc in accs:
                energy_total += norm_sq(acc) * dt
        else:
            for i in range(1, len(pts) - 1):
                acc = tuple(
                    (pts[i + 1][k] - 2 * pts[i][k] + pts[i - 1][k]) / (dt * dt)
                    for k in range(3)
                )
                energy_total += norm_sq(acc) * dt

        if len(pts) >= 4:
            for i in range(1, len(pts) - 2):
                jerk = tuple(
                    (
                        pts[i + 2][k]
                        - 3 * pts[i + 1][k]
                        + 3 * pts[i][k]
                        - pts[i - 1][k]
                    )
                    / (dt ** 3)
                    for k in range(3)
                )
                smooth_total += norm_sq(jerk) * dt
                smooth_count += 1

    return {
        "smoothness": smooth_total / smooth_count if smooth_count else math.nan,
        "energy": energy_total,
    }


def write_csv_row(path, header, row):
    path.parent.mkdir(parents=True, exist_ok=True)
    write_header = not path.exists() or path.stat().st_size == 0
    with path.open("a", newline="") as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=header)
        if write_header:
            writer.writeheader()
        writer.writerow(row)


def log_contains(path, patterns):
    if not path.exists():
        return False
    try:
        text = path.read_text(errors="ignore")
    except OSError:
        return False
    return any(pattern in text for pattern in patterns)


def stop_process_group(process):
    if process.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(process.pid), signal.SIGTERM)
    except ProcessLookupError:
        return
    try:
        process.wait(timeout=8)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(os.getpgid(process.pid), signal.SIGKILL)
        except ProcessLookupError:
            return
        process.wait()


def mean(values):
    finite_values = [value for value in values if math.isfinite(value)]
    if not finite_values:
        return math.nan
    return sum(finite_values) / len(finite_values)


def is_success(row):
    return row.get("success") in ("1", "true", "True")


def summary_for_rows(rows, scenario, priority_model):
    successes = [row for row in rows if is_success(row)]
    metric_rows = successes if successes else rows
    return {
        "scenario": scenario,
        "priority_model": priority_model,
        "trials": len(rows),
        "successes": len(successes),
        "success_rate": len(successes) / len(rows) if rows else math.nan,
        "mean_flight_time": mean(as_float(row, "flight_time") for row in metric_rows),
        "mean_total_distance": mean(as_float(row, "total_distance") for row in metric_rows),
        "mean_mapf_time": mean(as_float(row, "mapf_time") for row in metric_rows),
        "mean_planning_time_per_agent": mean(
            as_float(row, "planning_time_per_agent") for row in metric_rows
        ),
        "mean_latency": mean(as_float(row, "latency") for row in metric_rows),
        "mean_safety_ratio_agent": mean(
            as_float(row, "safety_ratio_agent") for row in metric_rows
        ),
        "mean_safety_ratio_obstacle": mean(
            as_float(row, "safety_ratio_obstacle") for row in metric_rows
        ),
        "mean_smoothness": mean(as_float(row, "smoothness") for row in metric_rows),
        "mean_energy": mean(as_float(row, "energy") for row in metric_rows),
    }


def write_aggregate_summary(raw_path, summary_path):
    if not raw_path.exists():
        return []
    with raw_path.open() as raw_file:
        rows = list(csv.DictReader(raw_file))

    grouped = defaultdict(list)
    for row in rows:
        grouped[(row.get("scenario", SCENARIO), row.get("priority_model", "distance"))].append(row)

    with summary_path.open("w", newline="") as summary_file:
        writer = csv.DictWriter(summary_file, fieldnames=SUMMARY_HEADER)
        writer.writeheader()
        summary_rows = []
        for (scenario, priority_model), group_rows in sorted(grouped.items()):
            summary = summary_for_rows(group_rows, scenario, priority_model)
            writer.writerow(summary)
            summary_rows.append(summary)
    return summary_rows


def write_comparison(summary_rows, comparison_path):
    by_key = {
        (row["scenario"], row["priority_model"]): row
        for row in summary_rows
    }
    comparison_rows = []
    scenarios = sorted({row["scenario"] for row in summary_rows})
    for scenario in scenarios:
        distance = by_key.get((scenario, "distance"))
        cpm = by_key.get((scenario, "cpm"))
        if not distance or not cpm:
            continue

        for metric, column in COMPARISON_METRICS.items():
            distance_value = as_float(distance, column)
            cpm_value = as_float(cpm, column)
            if math.isfinite(distance_value) and abs(distance_value) > 1e-12 and math.isfinite(cpm_value):
                change = (cpm_value - distance_value) / distance_value * 100.0
            else:
                change = math.nan
            comparison_rows.append(
                {
                    "metric": metric,
                    "scenario": scenario,
                    "distance": distance_value,
                    "cpm": cpm_value,
                    "change_percent": change,
                }
            )

    with comparison_path.open("w", newline="") as comparison_file:
        writer = csv.DictWriter(comparison_file, fieldnames=COMPARISON_HEADER)
        writer.writeheader()
        writer.writerows(comparison_rows)


def run_command(cmd, log_file, timeout, summary_path=None, summary_count_before=None):
    timed_out = False
    stopped_after_summary = False
    process_died = False
    with log_file.open("w") as out:
        process = subprocess.Popen(cmd, stdout=out, stderr=subprocess.STDOUT, preexec_fn=os.setsid)
        start_time = time.monotonic()
        try:
            while True:
                return_code = process.poll()
                if return_code is not None:
                    break

                if (
                    summary_path is not None
                    and summary_count_before is not None
                    and len(read_summary_rows(summary_path)) > summary_count_before
                ):
                    stopped_after_summary = True
                    stop_process_group(process)
                    return_code = process.returncode
                    break

                if log_contains(log_file, ["process has died", "exit code -11"]):
                    process_died = True
                    stop_process_group(process)
                    return_code = process.returncode
                    break

                if time.monotonic() - start_time >= timeout:
                    raise subprocess.TimeoutExpired(cmd, timeout)

                time.sleep(0.5)
        except subprocess.TimeoutExpired:
            timed_out = True
            stop_process_group(process)
            return_code = process.returncode
        except KeyboardInterrupt:
            try:
                os.killpg(os.getpgid(process.pid), signal.SIGTERM)
                process.wait(timeout=8)
            except ProcessLookupError:
                pass
            except subprocess.TimeoutExpired:
                os.killpg(os.getpgid(process.pid), signal.SIGKILL)
                process.wait()
            raise
    if not process_died:
        process_died = log_contains(log_file, ["process has died", "exit code -11"])
    return return_code, timed_out, stopped_after_summary, process_died


def roslaunch_command(pkg, seed, priority_model, args):
    current_package_root = str(pkg.parent)
    current_ros_package_path = os.environ.get("ROS_PACKAGE_PATH", "")
    if current_ros_package_path:
        os.environ["ROS_PACKAGE_PATH"] = (
            current_package_root + os.pathsep + current_ros_package_path
        )
    else:
        os.environ["ROS_PACKAGE_PATH"] = current_package_root

    ros_args = [
        "roslaunch",
        "dlsc_gc_planner",
        args.launch_file,
        f"seed:={seed}",
        f"rviz:={'true' if args.rviz else 'false'}",
        f"log_vis:={'true' if args.rviz else 'false'}",
        "save_result_csv:=true",
        f"agents:={args.agents}",
        f"maze_cols:={args.maze_cols}",
        f"maze_rows:={args.maze_rows}",
        f"cell_size:={args.cell_size}",
        f"wide_ratio:={args.wide_ratio}",
        f"extra_wide_ratio:={args.extra_wide_ratio}",
        f"extra_open_ratio:={args.extra_open_ratio}",
        f"min_goal_distance:={args.min_goal_distance}",
        f"min_spawn_separation:={args.min_spawn_separation}",
        f"mission_file:={args.mission_file}",
        f"world_file:={args.world_file}",
        f"priority_model:={priority_model}",
    ]

    setup_bash = find_setup_bash(pkg)
    if setup_bash is not None:
        command = "source " + shlex.quote(str(setup_bash)) + " && "
        command += "export ROS_PACKAGE_PATH="
        command += shlex.quote(current_package_root)
        command += ":$ROS_PACKAGE_PATH && exec "
        command += " ".join(shlex.quote(part) for part in ros_args)
        return ["bash", "-lc", command]

    return ros_args


def copy_if_exists(src, dst):
    if src.exists():
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)
        return dst
    return None


def run_one(args, seed, priority_model, output_dir, scenario, nested_runs=False):
    pkg = package_root()
    log_dir = pkg / "log"
    if nested_runs:
        run_dir = output_dir / "runs" / scenario / priority_model / f"seed_{seed:03d}"
    else:
        run_dir = output_dir / "runs" / priority_model / f"seed_{seed:03d}"
    run_dir.mkdir(parents=True, exist_ok=True)

    summary_path = log_dir / f"summary_DLSCGC_{args.agents}agents.csv"
    summary_count_before = len(read_summary_rows(summary_path))
    result_snapshot = file_snapshot(log_dir / "result_*.csv")

    cmd = roslaunch_command(pkg, seed, priority_model, args)
    return_code, timed_out, stopped_after_summary, process_died = run_command(
        cmd,
        run_dir / "roslaunch.log",
        args.timeout,
        summary_path,
        summary_count_before,
    )

    result_path = latest_changed_file(log_dir / "result_*.csv", result_snapshot)
    summary_rows = read_summary_rows(summary_path)
    new_summary_rows = summary_rows[summary_count_before:]
    summary = new_summary_rows[-1] if new_summary_rows else {}
    metrics = parse_result_metrics(result_path)
    flight_time = as_float(summary, "total_flight_time")
    success = (
        not timed_out
        and (return_code == 0 or stopped_after_summary)
        and math.isfinite(flight_time)
        and flight_time < 1e8
    )

    if timed_out:
        status = "timeout"
    elif stopped_after_summary and success:
        status = "success"
    elif stopped_after_summary:
        status = "failed"
    elif process_died:
        status = "crash"
    elif return_code != 0:
        status = "crash"
    elif success:
        status = "success"
    else:
        status = "failed"

    copied_result = None
    if result_path and result_path.exists():
        copied_result = copy_if_exists(result_path, run_dir / "trajectory.csv")

    copied_world = copy_if_exists(
        pkg / "world" / args.world_file,
        run_dir / "world.csv",
    )
    copied_mission = copy_if_exists(
        pkg / "missions" / args.mission_file,
        run_dir / "mission.json",
    )
    copy_if_exists(summary_path, run_dir / "summary_all.csv")

    return {
        "scenario": scenario,
        "seed": seed,
        "priority_model": priority_model,
        "status": status,
        "success": int(success),
        "return_code": return_code,
        "timeout": int(timed_out),
        "agents": args.agents,
        "maze_cols": args.maze_cols,
        "maze_rows": args.maze_rows,
        "cell_size": args.cell_size,
        "wide_ratio": args.wide_ratio,
        "extra_wide_ratio": args.extra_wide_ratio,
        "extra_open_ratio": args.extra_open_ratio,
        "min_goal_distance": args.min_goal_distance,
        "min_spawn_separation": args.min_spawn_separation,
        "flight_time": flight_time,
        "total_distance": as_float(summary, "total_flight_distance"),
        "mapf_time": as_float(summary, "mapf_time_average"),
        "planning_time_per_agent": as_float(summary, "planning_time_average"),
        "latency": as_float(summary, "planning_time_average"),
        "safety_ratio_agent": as_float(summary, "safety_ratio_agent"),
        "safety_ratio_obstacle": as_float(summary, "safety_ratio_obs"),
        "smoothness": metrics["smoothness"],
        "energy": metrics["energy"],
        "result_file": str(copied_result) if copied_result else "",
        "world_file": str(copied_world) if copied_world else "",
        "mission_file": str(copied_mission) if copied_mission else "",
    }


def main(argv=None):
    args = parse_args(argv)
    pkg = package_root()
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    output_dir = args.output_dir or pkg / "log" / "random_closed_special_maze_mc" / timestamp
    raw_path = output_dir / "results_raw.csv"
    summary_path = output_dir / "summary.csv"
    comparison_path = output_dir / "comparison.csv"

    agent_counts = parse_agent_counts(args)
    multiple_agent_counts = len(agent_counts) > 1
    seeds = range(args.seed_start, args.seed_start + args.trials)
    priority_models = args.priority_model or DEFAULT_PRIORITY_MODELS
    try:
        for agents in agent_counts:
            args.agents = agents
            scenario = scenario_label(args, agents, multiple_agent_counts)
            for priority_model in priority_models:
                for seed in seeds:
                    row = run_one(
                        args,
                        seed,
                        priority_model,
                        output_dir,
                        scenario,
                        nested_runs=multiple_agent_counts,
                    )
                    write_csv_row(raw_path, RAW_HEADER, row)
                    summary_rows = write_aggregate_summary(raw_path, summary_path)
                    write_comparison(summary_rows, comparison_path)
                    print(
                        f"scenario={scenario} model={priority_model} seed={seed} "
                        f"status={row['status']} success={row['success']} "
                        f"flight_time={row['flight_time']}"
                    )
    except KeyboardInterrupt:
        print("\ninterrupted by user; current roslaunch was stopped")
        print(f"partial raw results: {raw_path}")
        if summary_path.exists():
            print(f"partial summary: {summary_path}")
        if comparison_path.exists():
            print(f"partial comparison: {comparison_path}")
        sys.exit(130)

    print(f"raw results: {raw_path}")
    print(f"summary: {summary_path}")
    print(f"comparison: {comparison_path}")


if __name__ == "__main__":
    main()
