#!/usr/bin/env python3
"""Create an Excel and figure report for the 360 square-scalability trials."""

import argparse
import csv
import math
import shutil
import zipfile
from collections import Counter, defaultdict
from datetime import datetime, timezone
from pathlib import Path
from xml.sax.saxutils import escape

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MC_DIR = (
    REPO_ROOT
    / "dlsc_gc_gurobi"
    / "dlsc_gc_planner"
    / "log"
    / "square_scalability_maze_mc"
    / "20260518_212544"
)
DEFAULT_OUT_DIR = REPO_ROOT / "square_scalability_360_report"

MODELS = ("distance", "cpm")
MODEL_LABELS = {"distance": "Distance", "cpm": "CPM"}
STATUS_COLUMNS = ("success", "timeout", "failed")
SUMMARY_METRICS = (
    ("success_rate", "Success rate", "higher", "percent"),
    ("mean_flight_time", "Mean flight time", "lower", "number"),
    ("mean_total_distance", "Mean total distance", "lower", "number"),
    ("mean_mapf_time", "Mean MAPF time", "lower", "number"),
    ("mean_planning_time_per_agent", "Mean planning time per agent", "lower", "number"),
    ("mean_latency", "Mean latency", "lower", "number"),
    ("mean_safety_ratio_agent", "Mean agent safety ratio", "higher", "number"),
    ("mean_safety_ratio_obstacle", "Mean obstacle safety ratio", "higher", "number"),
    ("mean_smoothness", "Mean smoothness", "lower", "number"),
    ("mean_energy", "Mean energy", "lower", "number"),
)
RAW_METRICS = (
    "flight_time",
    "total_distance",
    "mapf_time",
    "planning_time_per_agent",
    "latency",
    "safety_ratio_agent",
    "safety_ratio_obstacle",
    "smoothness",
    "energy",
)
RAW_NUMERIC_COLUMNS = {
    "seed",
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
}
RAW_COLUMNS = (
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
)
ENRICHED_COLUMNS = RAW_COLUMNS + (
    "success_flag",
    "failure_flag",
    "group_trials",
    "group_successes",
    "group_success_rate",
    "group_timeout_rate",
    "group_failed_rate",
    "status_count_in_group",
    "status_rate_in_group",
)


def to_float(value):
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def mean(values):
    finite = [value for value in values if value is not None]
    return sum(finite) / len(finite) if finite else None


def median(values):
    finite = sorted(value for value in values if value is not None)
    if not finite:
        return None
    mid = len(finite) // 2
    if len(finite) % 2:
        return finite[mid]
    return (finite[mid - 1] + finite[mid]) / 2.0


def percentile(values, fraction):
    finite = sorted(value for value in values if value is not None)
    if not finite:
        return None
    if len(finite) == 1:
        return finite[0]
    pos = (len(finite) - 1) * fraction
    lo = math.floor(pos)
    hi = math.ceil(pos)
    if lo == hi:
        return finite[int(pos)]
    return finite[lo] + (finite[hi] - finite[lo]) * (pos - lo)


def stdev(values):
    finite = [value for value in values if value is not None]
    if len(finite) < 2:
        return None
    avg = sum(finite) / len(finite)
    variance = sum((value - avg) ** 2 for value in finite) / (len(finite) - 1)
    return math.sqrt(variance)


def finite_stats(values):
    finite = [value for value in values if value is not None]
    return {
        "finite_count": len(finite),
        "missing_count": 0,
        "mean": mean(finite),
        "median": median(finite),
        "std_dev": stdev(finite),
        "min": min(finite) if finite else None,
        "p25": percentile(finite, 0.25),
        "p75": percentile(finite, 0.75),
        "max": max(finite) if finite else None,
        "sum": sum(finite) if finite else None,
    }


def raw_value(row, column):
    if column not in RAW_NUMERIC_COLUMNS:
        return row.get(column)
    if column in {"seed", "success", "return_code", "timeout", "agents", "maze_cols", "maze_rows", "min_goal_distance", "min_spawn_separation"}:
        try:
            return int(float(row.get(column)))
        except (TypeError, ValueError):
            return None
    return to_float(row.get(column))


def read_rows(raw_path):
    with raw_path.open(newline="") as raw_file:
        rows = list(csv.DictReader(raw_file))
    for row in rows:
        row["seed"] = int(row["seed"])
        row["agents"] = int(row["agents"])
    return rows


def is_success(row):
    return row.get("success") in ("1", "true", "True", 1) and row.get("status") == "success"


def summarize(rows):
    grouped = defaultdict(list)
    for row in rows:
        grouped[(row["agents"], row["priority_model"])].append(row)

    summary = []
    for agents in sorted({row["agents"] for row in rows}):
        for model in MODELS:
            items = grouped[(agents, model)]
            statuses = Counter(row["status"] for row in items)
            successes = [row for row in items if is_success(row)]
            metric_source = successes if successes else items
            record = {
                "agents": agents,
                "priority_model": model,
                "trials": len(items),
                "successes": len(successes),
                "success_rate": len(successes) / len(items) if items else None,
            }
            for status in STATUS_COLUMNS:
                record[f"{status}_count"] = statuses.get(status, 0)
            for metric in RAW_METRICS:
                record[f"mean_{metric}"] = mean(to_float(row.get(metric)) for row in metric_source)
            summary.append(record)
    return summary


def compare(summary):
    by_key = {(row["agents"], row["priority_model"]): row for row in summary}
    rows = []
    for agents in sorted({row["agents"] for row in summary}):
        distance = by_key[(agents, "distance")]
        cpm = by_key[(agents, "cpm")]
        for key, label, direction, kind in SUMMARY_METRICS:
            base = distance.get(key)
            proposed = cpm.get(key)
            if base is None or proposed is None or abs(base) < 1e-12:
                change = None
                improvement = None
            else:
                change = (proposed - base) / abs(base)
                improvement = change if direction == "higher" else -change
            rows.append(
                {
                    "agents": agents,
                    "metric": label,
                    "distance": base,
                    "cpm": proposed,
                    "cpm_minus_distance_percent": change,
                    "cpm_improvement_percent": improvement,
                    "better_when": direction,
                    "kind": kind,
                }
            )
    return rows


def enrich_raw_rows(rows, summary):
    summary_by_key = {(row["agents"], row["priority_model"]): row for row in summary}
    enriched = []
    for row in rows:
        group = summary_by_key[(row["agents"], row["priority_model"])]
        status_count = group.get(f"{row['status']}_count", 0)
        out = {column: raw_value(row, column) for column in RAW_COLUMNS}
        out.update(
            {
                "success_flag": 1 if is_success(row) else 0,
                "failure_flag": 0 if is_success(row) else 1,
                "group_trials": group["trials"],
                "group_successes": group["successes"],
                "group_success_rate": group["success_rate"],
                "group_timeout_rate": group["timeout_count"] / group["trials"] if group["trials"] else None,
                "group_failed_rate": group["failed_count"] / group["trials"] if group["trials"] else None,
                "status_count_in_group": status_count,
                "status_rate_in_group": status_count / group["trials"] if group["trials"] else None,
            }
        )
        enriched.append(out)
    return enriched


def original_raw_rows(rows):
    return [{column: raw_value(row, column) for column in RAW_COLUMNS} for row in rows]


def status_rows(summary):
    rows = []
    for row in summary:
        trials = row["trials"]
        out = {
            "agents": row["agents"],
            "priority_model": row["priority_model"],
            "trials": trials,
        }
        for status in STATUS_COLUMNS:
            count = row[f"{status}_count"]
            out[f"{status}_count"] = count
            out[f"{status}_rate"] = count / trials if trials else None
        rows.append(out)
    return rows


def success_matrix(summary):
    by_key = {(row["agents"], row["priority_model"]): row for row in summary}
    rows = []
    for agents in sorted({row["agents"] for row in summary}):
        distance = by_key[(agents, "distance")]
        cpm = by_key[(agents, "cpm")]
        distance_rate = distance["success_rate"]
        cpm_rate = cpm["success_rate"]
        if distance_rate and distance_rate != 0:
            relative = (cpm_rate - distance_rate) / distance_rate
        else:
            relative = None
        rows.append(
            {
                "agents": agents,
                "distance_successes": distance["successes"],
                "distance_trials": distance["trials"],
                "distance_success_rate": distance_rate,
                "cpm_successes": cpm["successes"],
                "cpm_trials": cpm["trials"],
                "cpm_success_rate": cpm_rate,
                "cpm_minus_distance_rate": cpm_rate - distance_rate,
                "cpm_relative_change": relative,
            }
        )
    return rows


def paired_seed_rows(rows):
    by_key = {(row["agents"], row["seed"], row["priority_model"]): row for row in rows}
    paired = []
    for agents in sorted({row["agents"] for row in rows}):
        for seed in sorted({row["seed"] for row in rows if row["agents"] == agents}):
            distance = by_key.get((agents, seed, "distance"))
            cpm = by_key.get((agents, seed, "cpm"))
            if not distance or not cpm:
                continue
            out = {
                "agents": agents,
                "seed": seed,
                "distance_status": distance["status"],
                "cpm_status": cpm["status"],
                "distance_success": 1 if is_success(distance) else 0,
                "cpm_success": 1 if is_success(cpm) else 0,
                "success_delta": (1 if is_success(cpm) else 0) - (1 if is_success(distance) else 0),
            }
            for metric in RAW_METRICS:
                base = to_float(distance.get(metric))
                proposed = to_float(cpm.get(metric))
                diff = None if base is None or proposed is None else proposed - base
                if base is None or proposed is None or abs(base) < 1e-12:
                    rel = None
                else:
                    rel = diff / abs(base)
                out[f"distance_{metric}"] = base
                out[f"cpm_{metric}"] = proposed
                out[f"diff_{metric}"] = diff
                out[f"relative_change_{metric}"] = rel
            paired.append(out)
    return paired


def metric_stat_rows(rows):
    scopes = [
        ("all_by_agent_model", rows, ("agents", "priority_model")),
        ("success_by_agent_model", [row for row in rows if is_success(row)], ("agents", "priority_model")),
        ("by_agent_model_status", rows, ("agents", "priority_model", "status")),
    ]
    output = []
    for scope, scope_rows, dimensions in scopes:
        grouped = defaultdict(list)
        for row in scope_rows:
            grouped[tuple(row[dimension] for dimension in dimensions)].append(row)
        for key, group_rows in sorted(grouped.items()):
            context = dict(zip(dimensions, key))
            for metric in RAW_METRICS:
                values = [to_float(row.get(metric)) for row in group_rows]
                stats = finite_stats(values)
                stats["missing_count"] = len(values) - stats["finite_count"]
                output.append(
                    {
                        "scope": scope,
                        "agents": context.get("agents", ""),
                        "priority_model": context.get("priority_model", ""),
                        "status": context.get("status", ""),
                        "metric": metric,
                        "rows": len(group_rows),
                        **stats,
                    }
                )
    return output


def failure_rows(rows):
    out = []
    for row in rows:
        if is_success(row):
            continue
        record = {column: raw_value(row, column) for column in RAW_COLUMNS}
        record["success_flag"] = 0
        record["failure_type"] = row["status"]
        out.append(record)
    return out


def data_dictionary_rows():
    descriptions = {
        "scenario": "Scenario name; here it encodes the agent count.",
        "seed": "Monte Carlo seed number.",
        "priority_model": "Priority strategy: distance baseline or CPM method.",
        "status": "Trial status reported by the runner: success, timeout, or failed.",
        "success": "Raw success flag from the runner.",
        "return_code": "Process return code; -9 is timeout termination in this batch.",
        "timeout": "Raw timeout flag from the runner.",
        "agents": "Number of agents in the trial.",
        "maze_cols": "Generated maze column count.",
        "maze_rows": "Generated maze row count.",
        "cell_size": "Cell size used by the square maze generator.",
        "wide_ratio": "Wide-corridor ratio used by the generator.",
        "extra_wide_ratio": "Extra-wide-corridor ratio used by the generator.",
        "extra_open_ratio": "Extra-open-cell ratio used by the generator.",
        "min_goal_distance": "Minimum start-goal distance constraint.",
        "min_spawn_separation": "Minimum separation between spawned agents.",
        "flight_time": "Total flight time; finite for successful runs.",
        "total_distance": "Total trajectory distance; finite for successful runs.",
        "mapf_time": "MAPF computation time; finite for successful runs.",
        "planning_time_per_agent": "Mean planning time per agent; finite for successful runs.",
        "latency": "Latency metric from planner output.",
        "safety_ratio_agent": "Agent-agent safety ratio; higher is safer.",
        "safety_ratio_obstacle": "Obstacle safety ratio; 1e9 means no finite obstacle constraint value was reported.",
        "smoothness": "Trajectory smoothness metric.",
        "energy": "Trajectory energy metric.",
        "result_file": "Trajectory CSV path for the trial.",
        "world_file": "World CSV path for the trial.",
        "mission_file": "Mission JSON path for the trial.",
        "success_flag": "Computed strict success flag: raw success is true and status is success.",
        "failure_flag": "Computed inverse of success_flag.",
        "group_trials": "Number of trials in the same agents + priority_model group.",
        "group_successes": "Number of successful trials in the same group.",
        "group_success_rate": "Group success rate.",
        "group_timeout_rate": "Group timeout rate.",
        "group_failed_rate": "Group failed rate.",
        "status_count_in_group": "Count of this row's status inside its group.",
        "status_rate_in_group": "Rate of this row's status inside its group.",
    }
    rows = []
    for column in ENRICHED_COLUMNS:
        rows.append(
            {
                "column": column,
                "type": "number" if column in RAW_NUMERIC_COLUMNS or column.endswith("_rate") or column.endswith("_flag") or column.endswith("_trials") or column.endswith("_successes") or column.endswith("_count") else "text",
                "description": descriptions.get(column, ""),
            }
        )
    rows.extend(
        [
            {
                "column": "Metric stats",
                "type": "sheet",
                "description": "Descriptive statistics include rows, finite_count, missing_count, mean, median, std_dev, min, p25, p75, max, and sum.",
            },
            {
                "column": "Paired seeds",
                "type": "sheet",
                "description": "Compares distance and CPM for the same agents + seed pair. diff means CPM minus Distance.",
            },
        ]
    )
    return rows


def write_csv(path, rows, fieldnames):
    with path.open("w", newline="") as out_file:
        writer = csv.DictWriter(out_file, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def plot_metric(summary, out_dir, metric, title, ylabel, percent=False):
    by_model = defaultdict(dict)
    for row in summary:
        by_model[row["priority_model"]][row["agents"]] = row.get(metric)
    agents = sorted({row["agents"] for row in summary})
    fig, ax = plt.subplots(figsize=(8.5, 5.0), dpi=160)
    for model, color, marker in (
        ("distance", "#4C78A8", "o"),
        ("cpm", "#F58518", "s"),
    ):
        values = [by_model[model].get(agent) for agent in agents]
        if percent:
            values = [value * 100.0 if value is not None else math.nan for value in values]
        ax.plot(agents, values, marker=marker, linewidth=2.2, label=MODEL_LABELS[model], color=color)
    ax.set_title(title)
    ax.set_xlabel("Agents")
    ax.set_ylabel(ylabel)
    ax.set_xticks(agents)
    ax.grid(True, axis="y", alpha=0.25)
    ax.legend(frameon=False)
    fig.tight_layout()
    fig.savefig(out_dir / f"{metric}.png")
    plt.close(fig)


def plot_status(summary, out_dir):
    agents = sorted({row["agents"] for row in summary})
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.6), dpi=160, sharey=True)
    colors = {"success": "#54A24B", "timeout": "#E45756", "failed": "#B279A2"}
    for ax, model in zip(axes, MODELS):
        subset = {row["agents"]: row for row in summary if row["priority_model"] == model}
        bottom = [0] * len(agents)
        for status in STATUS_COLUMNS:
            values = [subset[agent][f"{status}_count"] for agent in agents]
            ax.bar(agents, values, bottom=bottom, color=colors[status], label=status.title())
            bottom = [a + b for a, b in zip(bottom, values)]
        ax.set_title(MODEL_LABELS[model])
        ax.set_xlabel("Agents")
        ax.set_xticks(agents)
        ax.grid(True, axis="y", alpha=0.25)
    axes[0].set_ylabel("Trials")
    axes[1].legend(frameon=False, loc="upper right")
    fig.suptitle("Trial status distribution")
    fig.tight_layout()
    fig.savefig(out_dir / "status_distribution.png")
    plt.close(fig)


def make_figures(summary, out_dir):
    out_dir.mkdir(parents=True, exist_ok=True)
    plot_metric(summary, out_dir, "success_rate", "Success rate vs. agent count", "Success rate (%)", True)
    plot_metric(summary, out_dir, "mean_flight_time", "Mean flight time vs. agent count", "Flight time")
    plot_metric(summary, out_dir, "mean_total_distance", "Mean total distance vs. agent count", "Total distance")
    plot_metric(
        summary,
        out_dir,
        "mean_planning_time_per_agent",
        "Mean planning time per agent vs. agent count",
        "Planning time per agent",
    )
    plot_metric(summary, out_dir, "mean_energy", "Mean energy vs. agent count", "Energy")
    plot_status(summary, out_dir)


def col_name(index):
    name = ""
    while index:
        index, rem = divmod(index - 1, 26)
        name = chr(65 + rem) + name
    return name


def xml_text(value):
    return escape(str(value), {'"': "&quot;"})


def style_for(value, header=False, percent=False):
    if header:
        return 1
    if isinstance(value, (int, float)):
        return 3 if percent else 2
    return 0


def cell_xml(row_idx, col_idx, value, style=0):
    ref = f"{col_name(col_idx)}{row_idx}"
    attrs = f' r="{ref}"'
    if style:
        attrs += f' s="{style}"'
    if value is None:
        return f"<c{attrs}/>"
    if isinstance(value, bool):
        return f"<c{attrs}><v>{1 if value else 0}</v></c>"
    if isinstance(value, int):
        return f"<c{attrs}><v>{value}</v></c>"
    if isinstance(value, float):
        if not math.isfinite(value):
            return f"<c{attrs}/>"
        return f"<c{attrs}><v>{value:.15g}</v></c>"
    return f'<c{attrs} t="inlineStr"><is><t>{xml_text(value)}</t></is></c>'


def sheet_xml(headers, rows, percent_columns=None):
    percent_columns = set(percent_columns or ())
    xml_rows = []
    header_cells = [
        cell_xml(1, col_idx, header, style_for(header, header=True))
        for col_idx, header in enumerate(headers, start=1)
    ]
    xml_rows.append('<row r="1">' + "".join(header_cells) + "</row>")
    for row_idx, row in enumerate(rows, start=2):
        cells = []
        for col_idx, header in enumerate(headers, start=1):
            value = row.get(header)
            cells.append(
                cell_xml(
                    row_idx,
                    col_idx,
                    value,
                    style_for(value, percent=header in percent_columns),
                )
            )
        xml_rows.append(f'<row r="{row_idx}">' + "".join(cells) + "</row>")
    last_col = max(1, len(headers))
    last_row = max(1, len(rows) + 1)
    return f"""<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<worksheet xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main">
  <sheetViews><sheetView workbookViewId="0"/></sheetViews>
  <dimension ref="A1:{col_name(last_col)}{last_row}"/>
  <cols><col min="1" max="{last_col}" width="18" customWidth="1"/></cols>
  <sheetData>{''.join(xml_rows)}</sheetData>
  <autoFilter ref="A1:{col_name(last_col)}{last_row}"/>
  <pageMargins left="0.7" right="0.7" top="0.75" bottom="0.75" header="0.3" footer="0.3"/>
</worksheet>"""


def workbook_files(sheets):
    content_overrides = "\n".join(
        f'  <Override PartName="/xl/worksheets/sheet{idx}.xml" '
        f'ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.worksheet+xml"/>'
        for idx in range(1, len(sheets) + 1)
    )
    workbook_sheets = "\n".join(
        f'    <sheet name="{xml_text(name)}" sheetId="{idx}" r:id="rId{idx}"/>'
        for idx, (name, _xml) in enumerate(sheets, start=1)
    )
    rels = "\n".join(
        f'  <Relationship Id="rId{idx}" '
        f'Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/worksheet" '
        f'Target="worksheets/sheet{idx}.xml"/>'
        for idx in range(1, len(sheets) + 1)
    )
    files = {
        "[Content_Types].xml": f"""<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">
  <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>
  <Default Extension="xml" ContentType="application/xml"/>
  <Override PartName="/xl/workbook.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.sheet.main+xml"/>
{content_overrides}
  <Override PartName="/xl/styles.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.styles+xml"/>
  <Override PartName="/docProps/core.xml" ContentType="application/vnd.openxmlformats-package.core-properties+xml"/>
  <Override PartName="/docProps/app.xml" ContentType="application/vnd.openxmlformats-officedocument.extended-properties+xml"/>
</Types>""",
        "_rels/.rels": """<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
  <Relationship Id="rId1" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/officeDocument" Target="xl/workbook.xml"/>
  <Relationship Id="rId2" Type="http://schemas.openxmlformats.org/package/2006/relationships/metadata/core-properties" Target="docProps/core.xml"/>
  <Relationship Id="rId3" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/extended-properties" Target="docProps/app.xml"/>
</Relationships>""",
        "xl/workbook.xml": f"""<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<workbook xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main" xmlns:r="http://schemas.openxmlformats.org/officeDocument/2006/relationships">
  <sheets>
{workbook_sheets}
  </sheets>
</workbook>""",
        "xl/_rels/workbook.xml.rels": f"""<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
{rels}
  <Relationship Id="rId{len(sheets) + 1}" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/styles" Target="styles.xml"/>
</Relationships>""",
        "xl/styles.xml": """<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<styleSheet xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main">
  <numFmts count="2">
    <numFmt numFmtId="164" formatCode="0.0000"/>
    <numFmt numFmtId="165" formatCode="0.00%"/>
  </numFmts>
  <fonts count="2">
    <font><sz val="11"/><name val="Calibri"/></font>
    <font><b/><sz val="11"/><name val="Calibri"/></font>
  </fonts>
  <fills count="3">
    <fill><patternFill patternType="none"/></fill>
    <fill><patternFill patternType="gray125"/></fill>
    <fill><patternFill patternType="solid"><fgColor rgb="FFE7EEF8"/><bgColor indexed="64"/></patternFill></fill>
  </fills>
  <borders count="2">
    <border><left/><right/><top/><bottom/><diagonal/></border>
    <border><left/><right/><top/><bottom style="thin"><color rgb="FFAAAAAA"/></bottom><diagonal/></border>
  </borders>
  <cellStyleXfs count="1"><xf numFmtId="0" fontId="0" fillId="0" borderId="0"/></cellStyleXfs>
  <cellXfs count="4">
    <xf numFmtId="0" fontId="0" fillId="0" borderId="0" xfId="0"/>
    <xf numFmtId="0" fontId="1" fillId="2" borderId="1" xfId="0" applyFont="1" applyFill="1" applyBorder="1"/>
    <xf numFmtId="164" fontId="0" fillId="0" borderId="0" xfId="0" applyNumberFormat="1"/>
    <xf numFmtId="165" fontId="0" fillId="0" borderId="0" xfId="0" applyNumberFormat="1"/>
  </cellXfs>
  <cellStyles count="1"><cellStyle name="Normal" xfId="0" builtinId="0"/></cellStyles>
</styleSheet>""",
        "docProps/core.xml": f"""<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<cp:coreProperties xmlns:cp="http://schemas.openxmlformats.org/package/2006/metadata/core-properties" xmlns:dc="http://purl.org/dc/elements/1.1/">
  <dc:title>Square Scalability 360 Trial Report</dc:title>
  <dc:creator>Codex</dc:creator>
</cp:coreProperties>""",
        "docProps/app.xml": """<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<Properties xmlns="http://schemas.openxmlformats.org/officeDocument/2006/extended-properties">
  <Application>Codex</Application>
</Properties>""",
    }
    for idx, (_name, xml) in enumerate(sheets, start=1):
        files[f"xl/worksheets/sheet{idx}.xml"] = xml
    return files


def write_xlsx(
    path,
    overview,
    raw_original,
    raw_enriched,
    summary,
    statuses,
    success_rates,
    comparison,
    paired,
    metric_stats,
    failures,
    dictionary,
):
    summary_headers = [
        "agents",
        "priority_model",
        "trials",
        "successes",
        "success_count",
        "timeout_count",
        "failed_count",
        "success_rate",
    ] + [key for key, _label, _direction, _kind in SUMMARY_METRICS if key != "success_rate"]
    comparison_headers = [
        "agents",
        "metric",
        "distance",
        "cpm",
        "cpm_minus_distance_percent",
        "cpm_improvement_percent",
        "better_when",
        "kind",
    ]
    status_headers = [
        "agents",
        "priority_model",
        "trials",
        "success_count",
        "success_rate",
        "timeout_count",
        "timeout_rate",
        "failed_count",
        "failed_rate",
    ]
    success_headers = [
        "agents",
        "distance_successes",
        "distance_trials",
        "distance_success_rate",
        "cpm_successes",
        "cpm_trials",
        "cpm_success_rate",
        "cpm_minus_distance_rate",
        "cpm_relative_change",
    ]
    paired_headers = [
        "agents",
        "seed",
        "distance_status",
        "cpm_status",
        "distance_success",
        "cpm_success",
        "success_delta",
    ]
    for metric in RAW_METRICS:
        paired_headers.extend(
            [
                f"distance_{metric}",
                f"cpm_{metric}",
                f"diff_{metric}",
                f"relative_change_{metric}",
            ]
        )
    metric_stats_headers = [
        "scope",
        "agents",
        "priority_model",
        "status",
        "metric",
        "rows",
        "finite_count",
        "missing_count",
        "mean",
        "median",
        "std_dev",
        "min",
        "p25",
        "p75",
        "max",
        "sum",
    ]
    failure_headers = list(RAW_COLUMNS) + ["success_flag", "failure_type"]
    grouped_paired = defaultdict(list)
    for row in paired:
        grouped_paired[row["agents"]].append(row)
    sheets = [
        ("Overview", sheet_xml(["item", "value"], overview)),
        ("Raw 360 original", sheet_xml(list(RAW_COLUMNS), raw_original)),
        (
            "Raw 360 enriched",
            sheet_xml(
                list(ENRICHED_COLUMNS),
                raw_enriched,
                {"group_success_rate", "group_timeout_rate", "group_failed_rate", "status_rate_in_group"},
            ),
        ),
        ("Summary", sheet_xml(summary_headers, summary, {"success_rate"})),
        (
            "Status rates",
            sheet_xml(
                status_headers,
                statuses,
                {"success_rate", "timeout_rate", "failed_rate"},
            ),
        ),
        (
            "Success matrix",
            sheet_xml(
                success_headers,
                success_rates,
                {
                    "distance_success_rate",
                    "cpm_success_rate",
                    "cpm_minus_distance_rate",
                    "cpm_relative_change",
                },
            ),
        ),
        (
            "CPM comparison",
            sheet_xml(
                comparison_headers,
                comparison,
                {"cpm_minus_distance_percent", "cpm_improvement_percent"},
            ),
        ),
        (
            "Paired seeds",
            sheet_xml(
                paired_headers,
                paired,
                {f"relative_change_{metric}" for metric in RAW_METRICS},
            ),
        ),
        ("Metric stats", sheet_xml(metric_stats_headers, metric_stats)),
        ("Failures", sheet_xml(failure_headers, failures)),
        ("Data dictionary", sheet_xml(["column", "type", "description"], dictionary)),
    ]
    for agents in sorted(grouped_paired):
        sheets.append(
            (
                f"{agents} agents compare",
                sheet_xml(
                    paired_headers,
                    grouped_paired[agents],
                    {f"relative_change_{metric}" for metric in RAW_METRICS},
                ),
            )
        )
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as workbook:
        for name, content in workbook_files(sheets).items():
            workbook.writestr(name, content)


def write_raw_original_xlsx(path, raw_original):
    sheets = [("Raw 360 original", sheet_xml(list(RAW_COLUMNS), raw_original))]
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as workbook:
        for name, content in workbook_files(sheets).items():
            workbook.writestr(name, content)


def overview_rows(rows, summary):
    statuses = Counter(row["status"] for row in rows)
    by_model = defaultdict(list)
    for row in rows:
        by_model[row["priority_model"]].append(row)
    records = [
        {"item": "source rows", "value": len(rows)},
        {"item": "expected trials", "value": 360},
        {"item": "agent counts", "value": ", ".join(str(v) for v in sorted({row["agents"] for row in rows}))},
        {"item": "models", "value": ", ".join(MODELS)},
        {"item": "success", "value": statuses.get("success", 0)},
        {"item": "timeout", "value": statuses.get("timeout", 0)},
        {"item": "failed", "value": statuses.get("failed", 0)},
        {"item": "overall success rate", "value": statuses.get("success", 0) / len(rows) if rows else None},
    ]
    for model in MODELS:
        items = by_model[model]
        successes = sum(1 for row in items if row["status"] == "success")
        records.append({"item": f"{model} success rate", "value": successes / len(items) if items else None})
    best = max(
        (row for row in summary if row["priority_model"] == "cpm"),
        key=lambda row: row["success_rate"] or -1,
    )
    records.append({"item": "best CPM scale success rate", "value": f"{best['agents']} agents: {best['success_rate']:.2%}"})
    return records


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mc-dir", type=Path, default=DEFAULT_MC_DIR)
    parser.add_argument("--out-dir", type=Path, default=DEFAULT_OUT_DIR)
    return parser.parse_args()


def main():
    args = parse_args()
    raw_path = args.mc_dir / "results_raw.csv"
    out_dir = args.out_dir
    figures_dir = out_dir / "figures"
    out_dir.mkdir(parents=True, exist_ok=True)
    rows = read_rows(raw_path)
    summary = summarize(rows)
    raw_original = original_raw_rows(rows)
    raw_enriched = enrich_raw_rows(rows, summary)
    statuses = status_rows(summary)
    success_rates = success_matrix(summary)
    comparison = compare(summary)
    paired = paired_seed_rows(rows)
    metric_stats = metric_stat_rows(rows)
    failures = failure_rows(rows)
    dictionary = data_dictionary_rows()
    make_figures(summary, figures_dir)

    write_csv(
        out_dir / "square_scalability_360_summary.csv",
        summary,
        [
            "agents",
            "priority_model",
            "trials",
            "successes",
            "success_count",
            "timeout_count",
            "failed_count",
            "success_rate",
        ]
        + [key for key, _label, _direction, _kind in SUMMARY_METRICS if key != "success_rate"],
    )
    write_csv(
        out_dir / "square_scalability_360_raw_enriched.csv",
        raw_enriched,
        list(ENRICHED_COLUMNS),
    )
    write_csv(
        out_dir / "square_scalability_360_comparison.csv",
        comparison,
        [
            "agents",
            "metric",
            "distance",
            "cpm",
            "cpm_minus_distance_percent",
            "cpm_improvement_percent",
            "better_when",
            "kind",
        ],
    )
    write_csv(
        out_dir / "square_scalability_360_metric_stats.csv",
        metric_stats,
        [
            "scope",
            "agents",
            "priority_model",
            "status",
            "metric",
            "rows",
            "finite_count",
            "missing_count",
            "mean",
            "median",
            "std_dev",
            "min",
            "p25",
            "p75",
            "max",
            "sum",
        ],
    )
    shutil.copy2(raw_path, out_dir / "square_scalability_360_raw.csv")
    full_report = out_dir / "square_scalability_360_full_statistics.xlsx"
    write_xlsx(
        full_report,
        overview_rows(rows, summary),
        raw_original,
        raw_enriched,
        summary,
        statuses,
        success_rates,
        comparison,
        paired,
        metric_stats,
        failures,
        dictionary,
    )
    shutil.copy2(full_report, out_dir / "square_scalability_360_report.xlsx")
    raw_xlsx = out_dir / "square_scalability_360_raw_original.xlsx"
    write_raw_original_xlsx(raw_xlsx, raw_original)
    (out_dir / "README.txt").write_text(
        "\n".join(
            [
                "Square scalability 360-trial report",
                f"Generated: {datetime.now(timezone.utc).isoformat(timespec='seconds')}",
                f"Source: {raw_path}",
                "",
                "Files:",
                "- square_scalability_360_full_statistics.xlsx: complete Excel workbook with raw 360 rows and all analysis sheets.",
                "- square_scalability_360_report.xlsx: same complete workbook, kept as the simple report filename.",
                "- square_scalability_360_raw_original.xlsx: standalone Excel workbook containing only the 360 original raw trial rows.",
                "- square_scalability_360_raw_enriched.csv: raw rows plus group success/status rates.",
                "- square_scalability_360_summary.csv: compact aggregated table.",
                "- square_scalability_360_comparison.csv: CPM vs Distance metric comparison.",
                "- square_scalability_360_metric_stats.csv: descriptive metric statistics.",
                "- square_scalability_360_raw.csv: copy of all 360 raw trial rows.",
                "- figures/: PNG charts for success rate, status distribution, and key metrics.",
                "",
                "Excel sheets:",
                "Overview, Raw 360 original, Raw 360 enriched, Summary, Status rates, Success matrix, CPM comparison, Paired seeds, Metric stats, Failures, Data dictionary, and one compare sheet for each agent count.",
                "",
                "Continuous metric means use successful trials for each agent/model group.",
                "If a group has zero successful trials, finite values from all trials are used.",
                "In the CPM comparison sheet, positive CPM improvement percent means CPM is better under the metric direction.",
                "",
            ]
        ),
        encoding="utf-8",
    )
    print(f"rows: {len(rows)}")
    print(f"report: {full_report}")
    print(f"figures: {figures_dir}")


if __name__ == "__main__":
    main()
