#!/usr/bin/env python3
"""Summarize multiple Group 5 corridor evaluation JSON files into Markdown & JSON."""
from __future__ import annotations

import argparse
import glob
import json
import math
from pathlib import Path
from typing import Any


METRIC_SPECS = [
    (
        "icp_min_chassis_to_box_clearance_mm",
        "最小车体净距（mm）",
        ">= 40.0 mm",
        "min",
        "mm",
        2,
    ),
    (
        "icp_max_lateral_detour_mm",
        "最大侧向绕行偏移（mm）",
        "260–330 mm",
        "max",
        "mm",
        2,
    ),
    (
        "icp_end_err_mm",
        "ICP 终点位置误差（mm）",
        "<= 55.0 mm",
        "max",
        "mm",
        2,
    ),
    (
        "icp_yaw_err_deg",
        "ICP 终点航向误差（deg）",
        "<= 2.5°（标定后 <= 1.0°）",
        "max",
        "°",
        3,
    ),
    (
        "elapsed_s",
        "单趟总耗时（s）",
        "14.0–16.5 s",
        "max",
        "s",
        2,
    ),
]


def resolve_input_files(inputs: list[str]) -> list[Path]:
    """Expand files, directories, and glob patterns into sorted unique JSON paths."""
    resolved: dict[Path, None] = {}
    for item in inputs:
        p = Path(item)
        if p.is_dir():
            matches = sorted(p.glob("*_eval.json")) or sorted(p.glob("*.json"))
            for m in matches:
                resolved[m.resolve()] = None
            continue
        if p.is_file():
            resolved[p.resolve()] = None
            continue
        globbed = sorted(Path(m).resolve() for m in glob.glob(item, recursive=True))
        for m in globbed:
            if m.is_file():
                resolved[m] = None
    paths = sorted(resolved.keys())
    if not paths:
        raise FileNotFoundError(f"No evaluation JSON files matched inputs: {inputs}")
    return paths


def load_eval_records(paths: list[Path]) -> list[dict[str, Any]]:
    records: list[dict[str, Any]] = []
    required_keys = {
        "status",
        "elapsed_s",
        "icp_end_err_mm",
        "icp_yaw_err_deg",
        "icp_max_lateral_detour_mm",
        "icp_min_chassis_to_box_clearance_mm",
    }
    for p in paths:
        data = json.loads(p.read_text(encoding="utf-8"))
        missing = sorted(required_keys - set(data.keys()))
        if missing:
            raise ValueError(f"{p} missing required evaluation keys: {missing}")
        data_copy = dict(data)
        data_copy["_file"] = p.name
        data_copy["_path"] = str(p)
        records.append(data_copy)
    return records


def _mean_and_sample_std(values: list[float]) -> tuple[float, float]:
    n = len(values)
    mean = sum(values) / n
    if n < 2:
        return mean, 0.0
    var = sum((v - mean) ** 2 for v in values) / (n - 1)
    return mean, math.sqrt(var)


def summarize_records(records: list[dict[str, Any]]) -> dict[str, Any]:
    if not records:
        raise ValueError("Cannot summarize empty record list")

    n = len(records)
    succeeded = [r for r in records if str(r["status"]).upper() == "SUCCEEDED"]
    zero_coll = [
        r for r in records if float(r["icp_min_chassis_to_box_clearance_mm"]) > 0.0
    ]

    metrics: dict[str, dict[str, Any]] = {}
    for key, label, target, worst_mode, unit, decimals in METRIC_SPECS:
        vals = [float(r[key]) for r in records]
        mean, std = _mean_and_sample_std(vals)
        worst_idx = (
            min(range(n), key=lambda i: vals[i])
            if worst_mode == "min"
            else max(range(n), key=lambda i: vals[i])
        )
        metrics[key] = {
            "label": label,
            "target": target,
            "unit": unit,
            "decimals": decimals,
            "worst_mode": worst_mode,
            "mean": mean,
            "std": std,
            "min": min(vals),
            "max": max(vals),
            "worst": vals[worst_idx],
            "worst_file": records[worst_idx]["_file"],
        }

    return {
        "count": n,
        "succeeded_count": len(succeeded),
        "success_rate": len(succeeded) / n,
        "failed_files": [
            r["_file"] for r in records if str(r["status"]).upper() != "SUCCEEDED"
        ],
        "zero_collision_count": len(zero_coll),
        "zero_collision_rate": len(zero_coll) / n,
        "collision_files": [
            r["_file"]
            for r in records
            if float(r["icp_min_chassis_to_box_clearance_mm"]) <= 0.0
        ],
        "metrics": metrics,
        "runs": [
            {
                "file": r["_file"],
                "status": r["status"],
                "elapsed_s": float(r["elapsed_s"]),
                "icp_min_chassis_to_box_clearance_mm": float(
                    r["icp_min_chassis_to_box_clearance_mm"]
                ),
                "icp_max_lateral_detour_mm": float(r["icp_max_lateral_detour_mm"]),
                "icp_end_err_mm": float(r["icp_end_err_mm"]),
                "icp_yaw_err_deg": float(r["icp_yaw_err_deg"]),
            }
            for r in records
        ],
    }


def format_markdown_table(summary: dict[str, Any]) -> str:
    n = summary["count"]
    s_cnt = summary["succeeded_count"]
    s_pct = 100.0 * summary["success_rate"]
    c_cnt = summary["zero_collision_count"]
    c_pct = 100.0 * summary["zero_collision_rate"]

    s_worst = (
        "—"
        if not summary["failed_files"]
        else ", ".join(summary["failed_files"])
    )
    clr_metric = summary["metrics"]["icp_min_chassis_to_box_clearance_mm"]
    c_worst = (
        f"{clr_metric['worst']:.2f} mm ({clr_metric['worst_file']})"
        if summary["collision_files"]
        else "—"
    )

    lines = [
        f"| 统计指标 | 验收目标 | `n = {n}` 实测均值 ± 标准差 | 最差样本（Worst-Case） |",
        "|---|---|---|---|",
        f"| 任务完成率（`SUCCEEDED`） | `10 / 10 (100%)` | `{s_cnt} / {n} ({s_pct:.1f}%)` | {s_worst} |",
        f"| 零碰撞率（`min_clearance > 0`） | `10 / 10 (100%)` | `{c_cnt} / {n} ({c_pct:.1f}%)` | {c_worst} |",
    ]
    for key, label, target, _, unit, dec in METRIC_SPECS:
        m = summary["metrics"][key]
        unit_suffix = unit if unit == "°" else f" {unit}"
        lines.append(
            f"| {label} | `{target}` | "
            f"`{m['mean']:.{dec}f} ± {m['std']:.{dec}f}{unit_suffix}` | "
            f"`{m['worst']:.{dec}f}{unit_suffix}` (`{m['worst_file']}`) |"
        )
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(
        description="Summarize Group 5 real-car corridor evaluation JSON files."
    )
    ap.add_argument(
        "--inputs",
        nargs="+",
        required=True,
        help="Input eval JSON paths, directories, or glob patterns.",
    )
    ap.add_argument(
        "--json-out",
        default=None,
        help="Optional output path for structured JSON summary.",
    )
    ap.add_argument(
        "--md-out",
        default=None,
        help="Optional output path for Markdown summary table.",
    )
    args = ap.parse_args(argv)

    paths = resolve_input_files(args.inputs)
    records = load_eval_records(paths)
    summary = summarize_records(records)
    table = format_markdown_table(summary)
    print(table)

    if args.json_out:
        out_p = Path(args.json_out)
        out_p.parent.mkdir(parents=True, exist_ok=True)
        out_p.write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
    if args.md_out:
        md_p = Path(args.md_out)
        md_p.parent.mkdir(parents=True, exist_ok=True)
        md_p.write_text(table + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
