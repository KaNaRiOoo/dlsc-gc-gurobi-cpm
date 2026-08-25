#!/usr/bin/env python3
import csv
import html
import math
import sys
import zipfile
from collections import OrderedDict, defaultdict
from pathlib import Path
from xml.sax.saxutils import escape


PACKAGE_ROOT = Path(__file__).resolve().parents[1] / "dlsc_gc_gurobi" / "dlsc_gc_planner"
THREE_SCENARIO_CSV = PACKAGE_ROOT / "log" / "mc" / "results_raw.csv"
OUT_XLSX = PACKAGE_ROOT / "performance_table2_from_raw.xlsx"
OUT_HTML = PACKAGE_ROOT / "performance_table2_from_raw.html"

SCENARIO_LABELS = OrderedDict(
    [
        ("asymmetric_corridor", "Asymmetric Corridor"),
        ("junction_deadlock", "Junction Deadlock"),
        ("deadend_trap", "Dead-end Trap"),
        ("random_closed_special_maze", "Random Closed Special Maze"),
        ("closed_large_maze", "Closed Large Maze"),
    ]
)

MODELS = OrderedDict([("distance", "Original"), ("cpm", "Proposed")])

OLD_RAW_HEADER = [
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

NEW_RAW_HEADER = [
    "scenario",
    "seed",
    "priority_model",
    "status",
    "success",
    "collision",
    "deadlock",
    "return_code",
    "flight_time",
    "total_distance",
    "mapf_time",
    "planning_time_per_agent",
    "safety_ratio_agent",
    "safety_ratio_obstacle",
    "minimum_clearance",
    "smoothness",
    "latency",
    "energy",
    "timeout",
    "infeasible",
    "result_file",
    "world_file",
    "mission_file",
]

METRICS = [
    ("Success Rate", "success_rate", "rate", 3),
    ("Collision Rate", "collision_rate", "rate", 3),
    ("Deadlock Rate", "deadlock_rate", "rate", 3),
    ("Flight Time", "flight_time", "number", 3),
    ("Path Length", "total_distance", "number", 3),
    ("Smoothness", "smoothness", "number", 3),
    ("Computation Time", "planning_time_per_agent", "number", 5),
    ("Minimum Clearance", "minimum_clearance", "number", 3),
    ("Energy Cost", "energy", "number", 3),
]


def read_deduped_rows(path):
    latest = OrderedDict()
    with path.open(newline="") as f:
        reader = csv.reader(f)
        try:
            file_header = next(reader)
        except StopIteration:
            return []
        for raw_row in reader:
            if not raw_row:
                continue
            if len(raw_row) == len(file_header):
                row = dict(zip(file_header, raw_row))
            elif len(raw_row) == len(NEW_RAW_HEADER):
                row = dict(zip(NEW_RAW_HEADER, raw_row))
            elif len(raw_row) == len(OLD_RAW_HEADER):
                row = dict(zip(OLD_RAW_HEADER, raw_row))
            else:
                continue
            key = (row["scenario"], row["priority_model"], row["seed"])
            latest[key] = row
    return list(latest.values())


def scenario_label(scenario):
    if scenario in SCENARIO_LABELS:
        return SCENARIO_LABELS[scenario]
    return scenario.replace("_", " ").title()


def ordered_scenarios(rows):
    present = {row["scenario"] for row in rows}
    scenarios = OrderedDict()
    for scenario, label in SCENARIO_LABELS.items():
        if scenario in present:
            scenarios[scenario] = label
    for scenario in sorted(present):
        if scenario not in scenarios:
            scenarios[scenario] = scenario_label(scenario)
    return scenarios


def as_float(row, key):
    try:
        value = float(row[key])
    except (KeyError, ValueError):
        return None
    if math.isinf(value) or math.isnan(value) or value >= 1e8:
        return None
    return value


def to_bool(row, key):
    value = row.get(key)
    if value in ("1", "true", "True", "yes", "Yes"):
        return True
    if value in ("0", "false", "False", "no", "No"):
        return False
    return None


def is_collision(row):
    explicit = to_bool(row, "collision")
    if explicit is not None:
        return explicit
    if row.get("status") == "collision":
        return True
    safety_ratio_agent = as_float(row, "safety_ratio_agent")
    safety_ratio_obstacle = as_float(row, "safety_ratio_obstacle")
    return (
        safety_ratio_agent is not None and safety_ratio_agent < 1.0
    ) or (
        safety_ratio_obstacle is not None and safety_ratio_obstacle < 1.0
    )


def is_success(row):
    return row.get("success") in ("1", "true", "True") and not is_collision(row)


def is_deadlock(row):
    explicit = to_bool(row, "deadlock")
    if explicit is not None:
        return explicit
    if is_success(row) or is_collision(row):
        return False
    return row.get("status") in ("deadlock", "timeout", "failed")


def metric_value(row, key):
    value = as_float(row, key)
    if value is not None:
        return value
    if key == "minimum_clearance":
        safety_ratio_agent = as_float(row, "safety_ratio_agent")
        if safety_ratio_agent is not None:
            return (safety_ratio_agent - 1.0) * 0.3
    return None


def mean(values):
    values = [v for v in values if v is not None]
    if not values:
        return None
    return sum(values) / len(values)


def summarize(rows, scenarios):
    grouped = defaultdict(list)
    for row in rows:
        grouped[(row["scenario"], row["priority_model"])].append(row)

    summary = {}
    for scenario in scenarios:
        for model in MODELS:
            items = grouped[(scenario, model)]
            if not items:
                summary[(scenario, model)] = {
                    "trials": 0,
                    "success_count": 0,
                    "success_rate": None,
                    "collision_rate": None,
                    "deadlock_rate": None,
                }
                continue
            successes = [row for row in items if is_success(row)]
            collisions = [row for row in items if is_collision(row)]
            deadlocks = [row for row in items if is_deadlock(row)]
            metric_rows = successes if successes else items
            record = {
                "trials": len(items),
                "success_count": len(successes),
                "success_rate": len(successes) / len(items),
                "collision_rate": len(collisions) / len(items),
                "deadlock_rate": len(deadlocks) / len(items),
                "used_success_only": bool(successes),
            }
            for _label, key, _kind, _decimals in METRICS:
                if key.endswith("_rate"):
                    continue
                record[key] = mean(metric_value(row, key) for row in metric_rows)
            summary[(scenario, model)] = record
    return summary


def pct_change(original, proposed):
    if original is None or proposed is None:
        return None
    if original == 0:
        return proposed - original
    return (proposed - original) / abs(original)


def table_matrix(summary, scenarios):
    rows = []
    for label, key, kind, decimals in METRICS:
        row = [label]
        for scenario in scenarios:
            original = summary[(scenario, "distance")][key]
            proposed = summary[(scenario, "cpm")][key]
            row.extend([original, proposed, pct_change(original, proposed)])
        rows.append((label, kind, decimals, row))
    return rows


def xml_escape(value):
    return escape(str(value), {'"': "&quot;"})


def col_name(index):
    name = ""
    while index:
        index, rem = divmod(index - 1, 26)
        name = chr(65 + rem) + name
    return name


def cell(ref, value, style=0):
    attrs = f' r="{ref}"'
    if style:
        attrs += f' s="{style}"'
    if isinstance(value, (int, float)):
        return f'<c{attrs}><v>{value:.15g}</v></c>'
    return f'<c{attrs} t="inlineStr"><is><t>{xml_escape(value)}</t></is></c>'


def row_xml(row_idx, values):
    cells = []
    for col_idx, value, style in values:
        cells.append(cell(f"{col_name(col_idx)}{row_idx}", value, style))
    return f'<row r="{row_idx}">' + "".join(cells) + "</row>"


def build_styles_xml():
    return """<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<styleSheet xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main">
  <numFmts count="3">
    <numFmt numFmtId="164" formatCode="0.000"/>
    <numFmt numFmtId="165" formatCode="0.00000"/>
    <numFmt numFmtId="166" formatCode="0.00%"/>
  </numFmts>
  <fonts count="3">
    <font><sz val="11"/><name val="Times New Roman"/></font>
    <font><sz val="16"/><name val="Times New Roman"/></font>
    <font><sz val="12"/><name val="Times New Roman"/></font>
  </fonts>
  <fills count="2">
    <fill><patternFill patternType="none"/></fill>
    <fill><patternFill patternType="gray125"/></fill>
  </fills>
  <borders count="5">
    <border><left/><right/><top/><bottom/><diagonal/></border>
    <border><left/><right/><top style="medium"><color rgb="FF000000"/></top><bottom/><diagonal/></border>
    <border><left/><right/><top style="medium"><color rgb="FF000000"/></top><bottom style="thin"><color rgb="FF000000"/></bottom><diagonal/></border>
    <border><left/><right/><top/><bottom style="thin"><color rgb="FF000000"/></bottom><diagonal/></border>
    <border><left/><right/><top/><bottom style="medium"><color rgb="FF000000"/></bottom><diagonal/></border>
  </borders>
  <cellStyleXfs count="1"><xf numFmtId="0" fontId="0" fillId="0" borderId="0"/></cellStyleXfs>
  <cellXfs count="13">
    <xf numFmtId="0" fontId="0" fillId="0" borderId="0" xfId="0"/>
    <xf numFmtId="0" fontId="1" fillId="0" borderId="0" xfId="0" applyFont="1" applyAlignment="1"><alignment horizontal="center" vertical="center"/></xf>
    <xf numFmtId="0" fontId="2" fillId="0" borderId="1" xfId="0" applyFont="1" applyBorder="1" applyAlignment="1"><alignment horizontal="left" vertical="center"/></xf>
    <xf numFmtId="0" fontId="2" fillId="0" borderId="2" xfId="0" applyFont="1" applyBorder="1" applyAlignment="1"><alignment horizontal="center" vertical="center"/></xf>
    <xf numFmtId="0" fontId="2" fillId="0" borderId="3" xfId="0" applyFont="1" applyBorder="1" applyAlignment="1"><alignment horizontal="center" vertical="center"/></xf>
    <xf numFmtId="0" fontId="0" fillId="0" borderId="0" xfId="0" applyAlignment="1"><alignment horizontal="left" vertical="center"/></xf>
    <xf numFmtId="164" fontId="0" fillId="0" borderId="0" xfId="0" applyNumberFormat="1" applyAlignment="1"><alignment horizontal="center" vertical="center"/></xf>
    <xf numFmtId="165" fontId="0" fillId="0" borderId="0" xfId="0" applyNumberFormat="1" applyAlignment="1"><alignment horizontal="center" vertical="center"/></xf>
    <xf numFmtId="166" fontId="0" fillId="0" borderId="0" xfId="0" applyNumberFormat="1" applyAlignment="1"><alignment horizontal="center" vertical="center"/></xf>
    <xf numFmtId="0" fontId="0" fillId="0" borderId="4" xfId="0" applyBorder="1" applyAlignment="1"><alignment horizontal="left" vertical="center"/></xf>
    <xf numFmtId="164" fontId="0" fillId="0" borderId="4" xfId="0" applyNumberFormat="1" applyBorder="1" applyAlignment="1"><alignment horizontal="center" vertical="center"/></xf>
    <xf numFmtId="165" fontId="0" fillId="0" borderId="4" xfId="0" applyNumberFormat="1" applyBorder="1" applyAlignment="1"><alignment horizontal="center" vertical="center"/></xf>
    <xf numFmtId="166" fontId="0" fillId="0" borderId="4" xfId="0" applyNumberFormat="1" applyBorder="1" applyAlignment="1"><alignment horizontal="center" vertical="center"/></xf>
  </cellXfs>
  <cellStyles count="1"><cellStyle name="Normal" xfId="0" builtinId="0"/></cellStyles>
</styleSheet>"""


def build_sheet_xml(summary, scenarios):
    table_rows = table_matrix(summary, scenarios)
    last_row = 3 + len(table_rows)
    last_col = 1 + 3 * len(scenarios)
    rows = []
    title = "Performance comparison under representative scenarios"
    if len(scenarios) == 1:
        title = f"Performance comparison in {next(iter(scenarios.values()))}"
    rows.append(row_xml(1, [(1, title, 1)]))
    header = [(1, "Metric", 2)]
    for idx, label in enumerate(scenarios.values()):
        header.append((2 + 3 * idx, label, 3))
    rows.append(row_xml(2, header))
    sub = []
    for base in range(2, last_col + 1, 3):
        sub.extend([(base, "Original", 4), (base + 1, "Proposed", 4), (base + 2, "Change", 4)])
    rows.append(row_xml(3, sub))
    for excel_row, (_label, _kind, decimals, values) in enumerate(table_rows, start=4):
        is_last = excel_row == last_row
        metric_style = 9 if is_last else 5
        number_style = (11 if decimals == 5 else 10) if is_last else (7 if decimals == 5 else 6)
        pct_style = 12 if is_last else 8
        entries = [(1, values[0], metric_style)]
        for col_idx, value in enumerate(values[1:], start=2):
            style = pct_style if (col_idx - 1) % 3 == 0 else number_style
            entries.append((col_idx, "" if value is None else value, style))
        rows.append(row_xml(excel_row, entries))

    merge_cells = [
        f'<mergeCell ref="A1:{col_name(last_col)}1"/>',
        '<mergeCell ref="A2:A3"/>',
    ]
    for base in range(2, last_col + 1, 3):
        merge_cells.append(f'<mergeCell ref="{col_name(base)}2:{col_name(base + 2)}2"/>')

    return f"""<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<worksheet xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main" xmlns:r="http://schemas.openxmlformats.org/officeDocument/2006/relationships">
  <sheetViews><sheetView workbookViewId="0" showGridLines="0"/></sheetViews>
  <dimension ref="A1:{col_name(last_col)}{last_row}"/>
  <cols>
    <col min="1" max="1" width="18" customWidth="1"/>
    <col min="2" max="{last_col}" width="12" customWidth="1"/>
  </cols>
  <sheetData>{''.join(rows)}</sheetData>
  <mergeCells count="{len(merge_cells)}">{''.join(merge_cells)}</mergeCells>
  <pageMargins left="0.7" right="0.7" top="0.75" bottom="0.75" header="0.3" footer="0.3"/>
</worksheet>"""


def write_xlsx(path, summary, scenarios):
    files = {
        "[Content_Types].xml": """<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">
  <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>
  <Default Extension="xml" ContentType="application/xml"/>
  <Override PartName="/xl/workbook.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.sheet.main+xml"/>
  <Override PartName="/xl/worksheets/sheet1.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.worksheet+xml"/>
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
        "xl/workbook.xml": """<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<workbook xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main" xmlns:r="http://schemas.openxmlformats.org/officeDocument/2006/relationships">
  <sheets><sheet name="Table2" sheetId="1" r:id="rId1"/></sheets>
</workbook>""",
        "xl/_rels/workbook.xml.rels": """<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
  <Relationship Id="rId1" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/worksheet" Target="worksheets/sheet1.xml"/>
  <Relationship Id="rId2" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/styles" Target="styles.xml"/>
</Relationships>""",
        "xl/styles.xml": build_styles_xml(),
        "xl/worksheets/sheet1.xml": build_sheet_xml(summary, scenarios),
        "docProps/core.xml": """<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<cp:coreProperties xmlns:cp="http://schemas.openxmlformats.org/package/2006/metadata/core-properties" xmlns:dc="http://purl.org/dc/elements/1.1/" xmlns:dcterms="http://purl.org/dc/terms/" xmlns:dcmitype="http://purl.org/dc/dcmitype/" xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance">
  <dc:title>Performance comparison table</dc:title>
  <dc:creator>Codex</dc:creator>
</cp:coreProperties>""",
        "docProps/app.xml": """<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<Properties xmlns="http://schemas.openxmlformats.org/officeDocument/2006/extended-properties" xmlns:vt="http://schemas.openxmlformats.org/officeDocument/2006/docPropsVTypes">
  <Application>Codex</Application>
  <TitlesOfParts><vt:vector size="1" baseType="lpstr"><vt:lpstr>Table2</vt:lpstr></vt:vector></TitlesOfParts>
</Properties>""",
    }
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        for name, content in files.items():
            z.writestr(name, content)


def fmt_number(value, decimals):
    if value is None:
        return ""
    return f"{value:.{decimals}f}"


def fmt_pct(value):
    if value is None:
        return ""
    return f"{value * 100:.2f}%"


def write_html(path, summary, scenarios):
    table_rows = table_matrix(summary, scenarios)
    caption = "Performance comparison under representative scenarios"
    if len(scenarios) == 1:
        caption = f"Performance comparison in {next(iter(scenarios.values()))}"
    css = """
body { font-family: "Times New Roman", serif; margin: 18px; }
table { border-collapse: collapse; font-size: 18px; }
caption { caption-side: top; font-size: 26px; margin-bottom: 4px; }
th, td { padding: 2px 10px; text-align: center; white-space: nowrap; }
td.metric, th.metric { text-align: left; padding-left: 4px; }
thead tr:first-child th { border-top: 2px solid #111; }
thead tr:first-child th.group { border-bottom: 1px solid #555; }
thead tr:last-child th { border-bottom: 1px solid #555; }
tbody tr:last-child td { border-bottom: 2px solid #111; }
"""
    parts = [
        "<!doctype html><html><head><meta charset='utf-8'><style>",
        css,
        f"</style></head><body><table><caption>{html.escape(caption)}</caption>",
        "<thead><tr><th class='metric' rowspan='2'>Metric</th>",
    ]
    for scenario in scenarios.values():
        parts.append(f"<th class='group' colspan='3'>{html.escape(scenario)}</th>")
    parts.append("</tr><tr>")
    for _ in scenarios:
        parts.append("<th>Original</th><th>Proposed</th><th>Change</th>")
    parts.append("</tr></thead><tbody>")
    for _label, _kind, decimals, values in table_rows:
        parts.append(f"<tr><td class='metric'>{html.escape(values[0])}</td>")
        for idx, value in enumerate(values[1:], start=1):
            text = fmt_pct(value) if idx % 3 == 0 else fmt_number(value, decimals)
            parts.append(f"<td>{html.escape(text)}</td>")
        parts.append("</tr>")
    parts.append("</tbody></table></body></html>")
    path.write_text("".join(parts), encoding="utf-8")


def main():
    source = Path(sys.argv[1]) if len(sys.argv) > 1 else THREE_SCENARIO_CSV
    out_xlsx = Path(sys.argv[2]) if len(sys.argv) > 2 else OUT_XLSX
    out_html = Path(sys.argv[3]) if len(sys.argv) > 3 else OUT_HTML
    rows = read_deduped_rows(source)
    scenarios = ordered_scenarios(rows)
    summary = summarize(rows, scenarios)
    write_xlsx(out_xlsx, summary, scenarios)
    write_html(out_html, summary, scenarios)
    print(f"source rows after dedupe: {len(rows)}")
    print(f"xlsx: {out_xlsx}")
    print(f"html: {out_html}")


if __name__ == "__main__":
    main()
