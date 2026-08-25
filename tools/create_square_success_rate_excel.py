#!/usr/bin/env python3
"""Create a focused Excel workbook for square-scalability success rates."""

import argparse
import csv
import math
import zipfile
from collections import Counter, defaultdict
from pathlib import Path
from xml.sax.saxutils import escape


REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_RAW = (
    REPO_ROOT
    / "dlsc_gc_gurobi"
    / "dlsc_gc_planner"
    / "log"
    / "square_scalability_maze_mc"
    / "20260518_212544"
    / "results_raw.csv"
)
DEFAULT_OUT = REPO_ROOT / "square_scalability_360_report" / "square_scalability_success_rate_by_group.xlsx"
MODELS = ("distance", "cpm")
STATUS_LABELS = {"success": "成功", "timeout": "超时", "failed": "失败"}
METRIC_SPECS = (
    ("mean_flight_time_success", "平均飞行时间", "lower"),
    ("mean_total_distance_success", "平均路径长度", "lower"),
    ("mean_energy_success", "平均能耗", "lower"),
    ("mean_smoothness_success", "平均平滑度", "lower"),
    ("mean_planning_time_per_agent_success", "平均单机规划时间", "lower"),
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


def is_success(row):
    return row.get("success") in ("1", "true", "True", 1) and row.get("status") == "success"


def read_rows(path):
    with path.open(newline="") as raw_file:
        rows = list(csv.DictReader(raw_file))
    for row in rows:
        row["seed"] = int(row["seed"])
        row["agents"] = int(row["agents"])
    return rows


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
            metric_rows = successes if successes else items
            trials = len(items)
            summary.append(
                {
                    "agents": agents,
                    "priority_model": model,
                    "trials": trials,
                    "successes": len(successes),
                    "failures": trials - len(successes),
                    "success_count": statuses.get("success", 0),
                    "timeout_count": statuses.get("timeout", 0),
                    "failed_count": statuses.get("failed", 0),
                    "success_rate": len(successes) / trials if trials else None,
                    "timeout_rate": statuses.get("timeout", 0) / trials if trials else None,
                    "failed_rate": statuses.get("failed", 0) / trials if trials else None,
                    "mean_flight_time_success": mean(to_float(row.get("flight_time")) for row in successes),
                    "mean_total_distance_success": mean(to_float(row.get("total_distance")) for row in successes),
                    "mean_energy_success": mean(to_float(row.get("energy")) for row in successes),
                    "mean_smoothness_success": mean(to_float(row.get("smoothness")) for row in successes),
                    "mean_mapf_time_success": mean(to_float(row.get("mapf_time")) for row in successes),
                    "mean_planning_time_per_agent_success": mean(
                        to_float(row.get("planning_time_per_agent")) for row in successes
                    ),
                    "mean_smoothness_all_finite": mean(to_float(row.get("smoothness")) for row in metric_rows),
                    "mean_energy_all_finite": mean(to_float(row.get("energy")) for row in metric_rows),
                }
            )
    return summary


def success_matrix(summary):
    by_key = {(row["agents"], row["priority_model"]): row for row in summary}
    rows = []
    for agents in sorted({row["agents"] for row in summary}):
        distance = by_key[(agents, "distance")]
        cpm = by_key[(agents, "cpm")]
        distance_rate = distance["success_rate"]
        cpm_rate = cpm["success_rate"]
        rows.append(
            {
                "agents": agents,
                "distance_success_count": f"{distance['successes']}/{distance['trials']}",
                "distance_success_rate": distance_rate,
                "cpm_success_count": f"{cpm['successes']}/{cpm['trials']}",
                "cpm_success_rate": cpm_rate,
                "improvement_percentage_points": cpm_rate - distance_rate,
                "additional_successes": cpm["successes"] - distance["successes"],
            }
        )
    return rows


def chinese_success_rows(matrix):
    rows = []
    for row in matrix:
        distance_successes, distance_trials = row["distance_success_count"].split("/")
        cpm_successes, cpm_trials = row["cpm_success_count"].split("/")
        rows.append(
            {
                "智能体数量": row["agents"],
                "Distance成功次数": int(distance_successes),
                "Distance实验次数": int(distance_trials),
                "Distance成功率": row["distance_success_rate"],
                "CPM成功次数": int(cpm_successes),
                "CPM实验次数": int(cpm_trials),
                "CPM成功率": row["cpm_success_rate"],
                "成功率提升": row["improvement_percentage_points"],
                "成功次数提升": row["additional_successes"],
            }
        )
    return rows


def metric_comparison_rows(summary):
    by_key = {(row["agents"], row["priority_model"]): row for row in summary}
    rows = []
    for agents in sorted({row["agents"] for row in summary}):
        distance = by_key[(agents, "distance")]
        cpm = by_key[(agents, "cpm")]
        for key, label, direction in METRIC_SPECS:
            distance_value = distance.get(key)
            cpm_value = cpm.get(key)
            diff = None
            improvement = None
            if distance_value is not None and cpm_value is not None:
                diff = cpm_value - distance_value
                if abs(distance_value) > 1e-12:
                    if direction == "lower":
                        improvement = (distance_value - cpm_value) / abs(distance_value)
                    else:
                        improvement = (cpm_value - distance_value) / abs(distance_value)
            rows.append(
                {
                    "智能体数量": agents,
                    "指标": label,
                    "Distance成功样本数": distance["successes"],
                    "Distance": distance_value,
                    "CPM成功样本数": cpm["successes"],
                    "CPM": cpm_value,
                    "差值(CPM-Distance)": diff,
                    "提升率": improvement,
                    "提升方向": "越低越好" if direction == "lower" else "越高越好",
                }
            )
    return rows


def chinese_group_rows(summary):
    rows = []
    for agents in sorted({row["agents"] for row in summary}):
        distance = next(row for row in summary if row["agents"] == agents and row["priority_model"] == "distance")
        cpm = next(row for row in summary if row["agents"] == agents and row["priority_model"] == "cpm")
        rows.append(
            {
                "智能体数量": agents,
                "Distance成功次数": distance["successes"],
                "Distance失败次数": distance["failed_count"],
                "Distance超时次数": distance["timeout_count"],
                "Distance成功率": distance["success_rate"],
                "CPM成功次数": cpm["successes"],
                "CPM失败次数": cpm["failed_count"],
                "CPM超时次数": cpm["timeout_count"],
                "CPM成功率": cpm["success_rate"],
                "成功次数提升": cpm["successes"] - distance["successes"],
                "成功率提升": cpm["success_rate"] - distance["success_rate"],
                "超时减少次数": distance["timeout_count"] - cpm["timeout_count"],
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
            if distance is None or cpm is None:
                continue
            distance_success = 1 if is_success(distance) else 0
            cpm_success = 1 if is_success(cpm) else 0
            paired.append(
                {
                    "agents": agents,
                    "seed": seed,
                    "distance_status": distance["status"],
                    "cpm_status": cpm["status"],
                    "distance_success": distance_success,
                    "cpm_success": cpm_success,
                    "success_delta": cpm_success - distance_success,
                }
            )
    return paired


def chinese_paired_seed_rows(paired):
    rows = []
    for row in paired:
        rows.append(
            {
                "智能体数量": row["agents"],
                "种子": row["seed"],
                "Distance状态": STATUS_LABELS.get(row["distance_status"], row["distance_status"]),
                "CPM状态": STATUS_LABELS.get(row["cpm_status"], row["cpm_status"]),
                "Distance是否成功": row["distance_success"],
                "CPM是否成功": row["cpm_success"],
                "成功变化": row["success_delta"],
            }
        )
    return rows


def paired_transition_rows(paired):
    grouped = defaultdict(Counter)
    for row in paired:
        transition = f"{row['distance_status']} -> {row['cpm_status']}"
        grouped[row["agents"]][transition] += 1
    transitions = sorted({transition for counts in grouped.values() for transition in counts})
    rows = []
    for agents in sorted(grouped):
        out = {"agents": agents}
        total = sum(grouped[agents].values())
        for transition in transitions:
            out[f"{transition}_count"] = grouped[agents][transition]
            out[f"{transition}_rate"] = grouped[agents][transition] / total if total else None
        rows.append(out)
    return rows, transitions


def chinese_transition_rows(transitions):
    rows = []
    for row in transitions:
        out = {"智能体数量": row["agents"]}
        total = 0
        for key, value in row.items():
            if key.endswith("_count"):
                total += value
        out["配对总数"] = total
        for key, value in row.items():
            if key == "agents" or not key.endswith("_count"):
                continue
            transition = key[:-6]
            before, after = transition.split(" -> ")
            label = f"{STATUS_LABELS.get(before, before)}转{STATUS_LABELS.get(after, after)}"
            out[f"{label}次数"] = value
            out[f"{label}比例"] = value / total if total else None
        rows.append(out)
    return rows


def transition_headers(transition_labels):
    headers = ["智能体数量", "配对总数"]
    for transition in transition_labels:
        before, after = transition.split(" -> ")
        label = f"{STATUS_LABELS.get(before, before)}转{STATUS_LABELS.get(after, after)}"
        headers.extend([f"{label}次数", f"{label}比例"])
    return headers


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
            cells.append(cell_xml(row_idx, col_idx, value, style_for(value, percent=header in percent_columns)))
        xml_rows.append(f'<row r="{row_idx}">' + "".join(cells) + "</row>")
    last_col = max(1, len(headers))
    last_row = max(1, len(rows) + 1)
    return f"""<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<worksheet xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main">
  <dimension ref="A1:{col_name(last_col)}{last_row}"/>
  <cols><col min="1" max="{last_col}" width="20" customWidth="1"/></cols>
  <sheetData>{''.join(xml_rows)}</sheetData>
  <autoFilter ref="A1:{col_name(last_col)}{last_row}"/>
  <pageMargins left="0.7" right="0.7" top="0.75" bottom="0.75" header="0.3" footer="0.3"/>
</worksheet>"""


def workbook_files(sheets):
    overrides = "\n".join(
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
{overrides}
  <Override PartName="/xl/styles.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.styles+xml"/>
</Types>""",
        "_rels/.rels": """<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
  <Relationship Id="rId1" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/officeDocument" Target="xl/workbook.xml"/>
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
    }
    for idx, (_name, xml) in enumerate(sheets, start=1):
        files[f"xl/worksheets/sheet{idx}.xml"] = xml
    return files


def write_xlsx(path, rows, summary, matrix, paired, transitions, transition_labels):
    success_headers = [
        "智能体数量",
        "Distance成功次数",
        "Distance实验次数",
        "Distance成功率",
        "CPM成功次数",
        "CPM实验次数",
        "CPM成功率",
        "成功率提升",
        "成功次数提升",
    ]
    metric_headers = [
        "智能体数量",
        "指标",
        "Distance成功样本数",
        "Distance",
        "CPM成功样本数",
        "CPM",
        "差值(CPM-Distance)",
        "提升率",
        "提升方向",
    ]
    group_headers = [
        "智能体数量",
        "Distance成功次数",
        "Distance失败次数",
        "Distance超时次数",
        "Distance成功率",
        "CPM成功次数",
        "CPM失败次数",
        "CPM超时次数",
        "CPM成功率",
        "成功次数提升",
        "成功率提升",
        "超时减少次数",
    ]
    paired_headers = [
        "智能体数量",
        "种子",
        "Distance状态",
        "CPM状态",
        "Distance是否成功",
        "CPM是否成功",
        "成功变化",
    ]
    status_transition_headers = transition_headers(transition_labels)
    overview = [
        {"项目": "数据源", "内容": str(DEFAULT_RAW)},
        {"项目": "原始实验记录数", "内容": len(rows)},
        {"项目": "智能体数量分组", "内容": ", ".join(str(v) for v in sorted({row["agents"] for row in rows}))},
        {"项目": "每组实验次数", "内容": 30},
        {"项目": "Distance平均成功率", "内容": mean(row["success_rate"] for row in summary if row["priority_model"] == "distance")},
        {"项目": "CPM平均成功率", "内容": mean(row["success_rate"] for row in summary if row["priority_model"] == "cpm")},
        {"项目": "性能指标统计范围", "内容": "飞行时间、路径长度、能耗、平滑度和规划时间等指标仅统计成功实验；无成功样本时留空。"},
    ]
    sheets = [
        (
            "成功率对比",
            sheet_xml(
                success_headers,
                chinese_success_rows(matrix),
                {"Distance成功率", "CPM成功率", "成功率提升"},
            ),
        ),
        (
            "成功样本指标对比",
            sheet_xml(
                metric_headers,
                metric_comparison_rows(summary),
                {"提升率"},
            ),
        ),
        (
            "分组统计",
            sheet_xml(
                group_headers,
                chinese_group_rows(summary),
                {"Distance成功率", "CPM成功率", "成功率提升"},
            ),
        ),
        (
            "种子配对结果",
            sheet_xml(
                paired_headers,
                chinese_paired_seed_rows(paired),
            ),
        ),
        (
            "状态转化",
            sheet_xml(
                status_transition_headers,
                chinese_transition_rows(transitions),
                {header for header in status_transition_headers if header.endswith("比例")},
            ),
        ),
        ("说明", sheet_xml(["项目", "内容"], overview, {"内容"})),
    ]
    path.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as workbook:
        for name, content in workbook_files(sheets).items():
            workbook.writestr(name, content)


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--raw", type=Path, default=DEFAULT_RAW)
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT)
    return parser.parse_args()


def main():
    args = parse_args()
    rows = read_rows(args.raw)
    summary = summarize(rows)
    matrix = success_matrix(summary)
    paired = paired_seed_rows(rows)
    transitions, transition_labels = paired_transition_rows(paired)
    write_xlsx(args.out, rows, summary, matrix, paired, transitions, transition_labels)
    print(args.out)


if __name__ == "__main__":
    main()
