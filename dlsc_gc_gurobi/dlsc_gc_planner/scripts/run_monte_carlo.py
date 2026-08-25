#!/usr/bin/env python3
"""Run Monte Carlo comparisons for distance priority vs CPM."""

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
from pathlib import Path


SCENARIOS = ["asymmetric_corridor", "junction_deadlock", "deadend_trap"]
PRIORITY_MODELS = ["distance", "cpm"]
RAW_HEADER = [
    "scenario",
    "seed",
    "priority_model",
    "status",
    "success",
    "return_code",
    "flight_time",
    "total_distance",
    "mapf_time",
    "planning_time_per_agent",
    "safety_ratio_agent",
    "safety_ratio_obstacle",
    "smoothness",
    "latency",
    "energy",
    "timeout",
    "infeasible",
    "result_file",
    "world_file",
    "mission_file",
]


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trials", type=int, default=30)
    parser.add_argument("--seed-start", type=int, default=1)
    parser.add_argument("--timeout", type=float, default=300.0)
    parser.add_argument("--agents", type=int, default=4)
    parser.add_argument("--width", type=int, default=36)
    parser.add_argument("--height", type=int, default=24)
    parser.add_argument("--cell-size", type=float, default=0.5)
    parser.add_argument("--no-rviz", action="store_true")
    parser.add_argument("--scenario", choices=SCENARIOS, action="append")
    parser.add_argument("--priority-model", choices=PRIORITY_MODELS, action="append")
    return parser.parse_args()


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
    if summary_path is None or not summary_path.exists():
        return []
    with summary_path.open() as summary_file:
        return list(csv.DictReader(summary_file))


def as_float(row, key, default=math.nan):
    try:
        return float(row.get(key, default))
    except (TypeError, ValueError):
        return default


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
                        accelerations[agent_id].append((float(chunk[8]), float(chunk[9]), float(chunk[10])))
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
                acc = tuple((pts[i + 1][k] - 2 * pts[i][k] + pts[i - 1][k]) / (dt * dt) for k in range(3))
                energy_total += norm_sq(acc) * dt

        if len(pts) >= 4:
            for i in range(1, len(pts) - 2):
                jerk = tuple(
                    (pts[i + 2][k] - 3 * pts[i + 1][k] + 3 * pts[i][k] - pts[i - 1][k]) / (dt ** 3)
                    for k in range(3)
                )
                smooth_total += norm_sq(jerk) * dt
                smooth_count += 1

    return {
        "smoothness": smooth_total / smooth_count if smooth_count else math.nan,
        "energy": energy_total,
    }


def median_dt(times):
    deltas = [b - a for a, b in zip(times, times[1:]) if b > a]
    if not deltas:
        return 0.0
    deltas.sort()
    return deltas[len(deltas) // 2]


def norm_sq(vec):
    return sum(value * value for value in vec)


def write_raw_row(raw_path, row):
    raw_path.parent.mkdir(parents=True, exist_ok=True)
    write_header = not raw_path.exists() or raw_path.stat().st_size == 0
    with raw_path.open("a", newline="") as raw_file:
        writer = csv.DictWriter(raw_file, fieldnames=RAW_HEADER)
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


def roslaunch_command(pkg, scenario, seed, priority_model, args):
    ros_args = [
        "roslaunch",
        "dlsc_gc_planner",
        "mc_single.launch",
        f"scenario:={scenario}",
        f"seed:={seed}",
        f"priority_model:={priority_model}",
        f"agents:={args.agents}",
        f"width:={args.width}",
        f"height:={args.height}",
        f"cell_size:={args.cell_size}",
        f"rviz:={'false' if args.no_rviz else 'true'}",
    ]

    setup_bash = find_setup_bash(pkg)
    if setup_bash is not None:
        command = "source " + shlex.quote(str(setup_bash)) + " && exec "
        command += " ".join(shlex.quote(part) for part in ros_args)
        return ["bash", "-lc", command]

    return ros_args


def copy_if_exists(src, dst):
    if src.exists():
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)
        return dst
    return None


def run_one(args, scenario, seed, priority_model):
    pkg = package_root()
    log_dir = pkg / "log"
    mc_dir = log_dir / "mc"
    run_dir = mc_dir / "runs" / scenario / priority_model / f"seed_{seed:03d}"
    run_dir.mkdir(parents=True, exist_ok=True)

    summary_path = log_dir / f"summary_DLSCGC_{args.agents}agents.csv"
    summary_count_before = len(read_summary_rows(summary_path))
    result_snapshot = file_snapshot(log_dir / "result_*.csv")
    cmd = roslaunch_command(pkg, scenario, seed, priority_model, args)
    log_file = run_dir / "roslaunch.log"
    return_code, timed_out, stopped_after_summary, process_died = run_command(
        cmd,
        log_file,
        args.timeout,
        summary_path,
        summary_count_before,
    )

    result_path = latest_changed_file(log_dir / "result_*.csv", result_snapshot)
    copied_result = None
    if result_path and result_path.exists():
        copied_result = copy_if_exists(result_path, run_dir / "trajectory.csv")
    copied_world = copy_if_exists(
        pkg / "world" / "mc" / scenario / f"seed_{seed}.csv",
        run_dir / "world.csv",
    )
    copied_mission = copy_if_exists(
        pkg / "missions" / "mc" / scenario / f"seed_{seed}.json",
        run_dir / "mission.json",
    )
    copy_if_exists(summary_path, run_dir / "summary_all.csv")

    summary_rows = read_summary_rows(summary_path)
    new_summary_rows = summary_rows[summary_count_before:]
    summary = new_summary_rows[-1] if new_summary_rows else {}
    metrics = parse_result_metrics(result_path)
    flight_time = as_float(summary, "total_flight_time")
    success = (not timed_out) and math.isfinite(flight_time) and flight_time < 1e8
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

    row = {
        "scenario": scenario,
        "seed": seed,
        "priority_model": priority_model,
        "status": status,
        "success": int(success),
        "return_code": return_code,
        "flight_time": flight_time,
        "total_distance": as_float(summary, "total_flight_distance"),
        "mapf_time": as_float(summary, "mapf_time_average"),
        "planning_time_per_agent": as_float(summary, "planning_time_average"),
        "safety_ratio_agent": as_float(summary, "safety_ratio_agent"),
        "safety_ratio_obstacle": as_float(summary, "safety_ratio_obs"),
        "smoothness": metrics["smoothness"],
        "latency": as_float(summary, "planning_time_average"),
        "energy": metrics["energy"],
        "timeout": int(status == "timeout"),
        "infeasible": 0,
        "result_file": str(copied_result) if copied_result else "",
        "world_file": str(copied_world) if copied_world else "",
        "mission_file": str(copied_mission) if copied_mission else "",
    }
    write_raw_row(mc_dir / "results_raw.csv", row)
    return row


def main():
    args = parse_args()
    scenarios = args.scenario or SCENARIOS
    priority_models = args.priority_model or PRIORITY_MODELS
    seeds = range(args.seed_start, args.seed_start + args.trials)

    try:
        for scenario in scenarios:
            for priority_model in priority_models:
                for seed in seeds:
                    row = run_one(args, scenario, seed, priority_model)
                    print(
                        f"{row['scenario']} seed={row['seed']} model={row['priority_model']} "
                        f"status={row['status']} flight_time={row['flight_time']}"
                    )
    except KeyboardInterrupt:
        print("\ninterrupted by user; current roslaunch was stopped")
        print(f"partial raw results: {package_root() / 'log' / 'mc' / 'results_raw.csv'}")
        sys.exit(130)


if __name__ == "__main__":
    main()
