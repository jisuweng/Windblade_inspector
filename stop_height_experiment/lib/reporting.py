"""CSV summaries, plots, and a Markdown report for the stop-height benchmark.

The ten seeds in this benchmark are repeated algorithm executions over the same
recorded sensor stream.  This module deliberately reports seed dispersion but
never treats those executions as independent flights or uses them to construct
confidence intervals.
"""

from __future__ import annotations

import csv
import json
import os
from collections import Counter, defaultdict
from pathlib import Path
from typing import Dict, Iterable, List, Mapping, MutableMapping, Optional, Sequence, Tuple

import numpy as np

from .config import EXPECTED_ANGLES_DEG, METHOD_NAMES, SEEDS

MANIFEST_FIELDS = (
    "bag",
    "path",
    "expected_angle_deg",
    "actual_angle_deg",
    "angle_velocity_deg_s",
    "start_s",
    "end_s",
    "duration_s",
    "topic_count",
    "topics",
    "cloud_frames",
    "odom_samples",
    "tower_status_samples",
    "hub_truth_x",
    "hub_truth_y",
    "hub_truth_z",
    "odom_z_min",
    "odom_z_max",
    "height_above_hub_m",
    "camera_width",
    "camera_height",
    "valid",
    "validation_errors",
    "validation_warnings",
    "config_hash",
)

EVENT_FIELDS = (
    "bag",
    "method",
    "seed",
    "triggered",
    "status",
    "trigger_stamp_s",
    "trigger_x",
    "trigger_y",
    "trigger_z",
    "hub_truth_x",
    "hub_truth_y",
    "hub_truth_z",
    "estimated_hub_x",
    "estimated_hub_y",
    "estimated_hub_z",
    "signed_height_error_m",
    "absolute_height_error_m",
    "horizontal_distance_m",
    "distance_3d_m",
    "estimated_hub_height_error_m",
    "runtime_median_ms",
    "runtime_p95_ms",
    "updates",
    "reason",
)

TIMELINE_FIELDS = (
    "bag",
    "method",
    "seed",
    "stamp_s",
    "candidate",
    "confidence",
    "hub_x",
    "hub_y",
    "hub_z",
    "normal_x",
    "normal_y",
    "normal_z",
    "reason",
    "runtime_ms",
)

BAG_METHOD_FIELDS = (
    "bag",
    "angle_deg",
    "method",
    "trials",
    "expected_trials",
    "trigger_count",
    "trigger_rate",
    "pass_in_band_count",
    "pass_in_band_rate",
    "early_trigger_count",
    "early_trigger_rate",
    "late_trigger_count",
    "late_trigger_rate",
    "no_trigger_count",
    "no_trigger_rate",
    "invalid_input_count",
    "invalid_input_rate",
    "process_timeout_count",
    "process_timeout_rate",
    "trigger_height_median_m",
    "trigger_height_min_m",
    "trigger_height_max_m",
    "trigger_height_std_m",
    "trigger_height_p90_m",
    "signed_error_median_m",
    "signed_error_std_m",
    "absolute_error_median_m",
    "absolute_error_p90_m",
    "unique_result_count",
    "runtime_median_ms",
    "runtime_p95_ms",
)

METHOD_FIELDS = (
    "rank",
    "method",
    "bags",
    "bags_with_trigger",
    "trials",
    "trigger_count",
    "macro_trigger_rate",
    "macro_failure_rate",
    "macro_pass_in_band_rate",
    "macro_early_trigger_rate",
    "macro_late_trigger_rate",
    "macro_no_trigger_rate",
    "macro_invalid_input_rate",
    "macro_process_timeout_rate",
    "macro_trigger_height_median_m",
    "macro_signed_error_median_m",
    "macro_absolute_error_median_m",
    "macro_absolute_error_p90_m",
    "macro_seed_height_std_m",
    "macro_unique_result_count",
    "macro_runtime_median_ms",
    "macro_runtime_p95_ms",
)


def _as_mapping(value: object) -> Dict[str, object]:
    if isinstance(value, Mapping):
        return dict(value)
    as_row = getattr(value, "as_row", None)
    if callable(as_row):
        return dict(as_row())
    raise TypeError("report rows must be mappings or expose an as_row() method")


def _float(value: object, default: float = float("nan")) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError):
        return default
    return result


def _finite(value: object) -> bool:
    return bool(np.isfinite(_float(value)))


def _int(value: object, default: int = 0) -> int:
    number = _float(value)
    return int(number) if np.isfinite(number) else int(default)


def _truthy(value: object) -> bool:
    if isinstance(value, str):
        return value.strip().lower() in {"1", "true", "yes", "y", "on"}
    return bool(value)


def _percentile(values: Iterable[object], q: float) -> float:
    finite = [_float(value) for value in values if _finite(value)]
    return float(np.percentile(np.asarray(finite, dtype=np.float64), q)) if finite else float("nan")


def _mean(values: Iterable[object]) -> float:
    finite = [_float(value) for value in values if _finite(value)]
    return float(np.mean(np.asarray(finite, dtype=np.float64))) if finite else float("nan")


def _std(values: Iterable[object]) -> float:
    """Population standard deviation across the complete configured seed set."""

    finite = [_float(value) for value in values if _finite(value)]
    return float(np.std(np.asarray(finite, dtype=np.float64), ddof=0)) if finite else float("nan")


def _bag_id(row: Mapping[str, object]) -> str:
    for key in ("bag", "bag_id", "name", "filename"):
        value = row.get(key)
        if value not in (None, ""):
            return str(value)
    return ""


def _angle(row: Mapping[str, object]) -> float:
    for key in ("actual_angle_deg", "angle_deg", "expected_angle_deg", "target_angle_deg"):
        value = _float(row.get(key))
        if np.isfinite(value):
            return value
    return float("nan")


def _normalise_manifest_rows(rows: Iterable[Mapping[str, object]]) -> List[Dict[str, object]]:
    normalised = []
    for source in rows:
        row = dict(source)
        bag = _bag_id(row)
        if bag and "bag" not in row:
            row["bag"] = bag
        normalised.append(row)
    return normalised


def _csv_value(value: object) -> object:
    if value is None:
        return ""
    if isinstance(value, (list, tuple, dict, set)):
        if isinstance(value, set):
            value = sorted(value)
        return json.dumps(value, ensure_ascii=False, sort_keys=isinstance(value, dict))
    if isinstance(value, (np.floating, np.integer, np.bool_)):
        return value.item()
    return value


def _fieldnames(rows: Sequence[Mapping[str, object]], preferred: Sequence[str]) -> List[str]:
    result = list(preferred)
    seen = set(result)
    for row in rows:
        for field in row:
            if field not in seen:
                seen.add(field)
                result.append(field)
    return result


def _write_csv(path: Path, rows: Sequence[Mapping[str, object]], preferred: Sequence[str]) -> None:
    fields = _fieldnames(rows, preferred)
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, extrasaction="ignore")
        writer.writeheader()
        for row in rows:
            writer.writerow({field: _csv_value(row.get(field, "")) for field in fields})


def _read_csv(path: Path) -> List[Dict[str, object]]:
    with path.open("r", newline="", encoding="utf-8") as stream:
        return [dict(row) for row in csv.DictReader(stream)]


def _event_signature(row: Mapping[str, object]) -> Tuple[object, ...]:
    """Algorithm-result identity, excluding seed, timing noise, and update count."""

    numeric = (
        "trigger_stamp_s",
        "trigger_x",
        "trigger_y",
        "trigger_z",
        "estimated_hub_x",
        "estimated_hub_y",
        "estimated_hub_z",
        "signed_height_error_m",
    )
    rounded = []
    for field in numeric:
        value = _float(row.get(field))
        rounded.append(round(value, 6) if np.isfinite(value) else None)
    return (
        _truthy(row.get("triggered")),
        str(row.get("status", "")),
        *rounded,
        str(row.get("reason", "")),
    )


def _angle_map(manifest_rows: Sequence[Mapping[str, object]]) -> Dict[str, float]:
    return {_bag_id(row): _angle(row) for row in manifest_rows if _bag_id(row)}


def _ordered_bags(
        manifest_rows: Sequence[Mapping[str, object]],
        event_rows: Sequence[Mapping[str, object]]) -> List[str]:
    angle_by_bag = _angle_map(manifest_rows)
    bags = []
    seen = set()
    for row in manifest_rows:
        bag = _bag_id(row)
        if bag and bag not in seen:
            seen.add(bag)
            bags.append(bag)
    for row in event_rows:
        bag = _bag_id(row)
        if bag and bag not in seen:
            seen.add(bag)
            bags.append(bag)
    return sorted(
        bags,
        key=lambda bag: (
            not np.isfinite(angle_by_bag.get(bag, float("nan"))),
            angle_by_bag.get(bag, float("inf")),
            bag,
        ),
    )


def summarize_by_bag_method(
        manifest_rows: Sequence[Mapping[str, object]],
        events: Sequence[object],
        timeline_rows: Sequence[Mapping[str, object]] = (),
        *,
        method_names: Sequence[str] = METHOD_NAMES) -> List[Dict[str, object]]:
    """Summarise seed sensitivity separately for each physical bag and method."""

    manifests = _normalise_manifest_rows(manifest_rows)
    event_rows = [_as_mapping(event) for event in events]
    timelines = [dict(row) for row in timeline_rows]
    angle_by_bag = _angle_map(manifests)
    bags = _ordered_bags(manifests, event_rows)

    grouped_events: MutableMapping[Tuple[str, str], List[Dict[str, object]]] = defaultdict(list)
    for row in event_rows:
        grouped_events[(_bag_id(row), str(row.get("method", "")))].append(row)
    grouped_runtime: MutableMapping[Tuple[str, str], List[float]] = defaultdict(list)
    for row in timelines:
        value = _float(row.get("runtime_ms"))
        if np.isfinite(value):
            grouped_runtime[(_bag_id(row), str(row.get("method", "")))].append(value)

    result: List[Dict[str, object]] = []
    for bag in bags:
        for method in method_names:
            rows = grouped_events.get((bag, method), [])
            trials = len(rows)
            statuses = Counter(str(row.get("status", "")) for row in rows)
            triggered_rows = [row for row in rows if _truthy(row.get("triggered"))]
            heights = [row.get("trigger_z") for row in triggered_rows if _finite(row.get("trigger_z"))]
            signed = [row.get("signed_height_error_m") for row in triggered_rows
                      if _finite(row.get("signed_height_error_m"))]
            absolute = [row.get("absolute_height_error_m") for row in triggered_rows
                        if _finite(row.get("absolute_height_error_m"))]
            runtimes = grouped_runtime.get((bag, method), [])
            if not runtimes:
                runtime_median = _percentile(
                    (row.get("runtime_median_ms") for row in rows), 50.0)
                runtime_p95 = _percentile(
                    (row.get("runtime_p95_ms") for row in rows), 95.0)
            else:
                runtime_median = _percentile(runtimes, 50.0)
                runtime_p95 = _percentile(runtimes, 95.0)

            def count(status: str) -> int:
                return int(statuses.get(status, 0))

            def rate(status: str) -> float:
                return float(count(status)) / trials if trials else float("nan")

            result.append({
                "bag": bag,
                "angle_deg": angle_by_bag.get(bag, float("nan")),
                "method": method,
                "trials": trials,
                "expected_trials": len(SEEDS),
                "trigger_count": len(triggered_rows),
                "trigger_rate": float(len(triggered_rows)) / trials if trials else float("nan"),
                "pass_in_band_count": count("PASS_IN_BAND"),
                "pass_in_band_rate": rate("PASS_IN_BAND"),
                "early_trigger_count": count("EARLY_TRIGGER"),
                "early_trigger_rate": rate("EARLY_TRIGGER"),
                "late_trigger_count": count("LATE_TRIGGER"),
                "late_trigger_rate": rate("LATE_TRIGGER"),
                "no_trigger_count": count("NO_TRIGGER"),
                "no_trigger_rate": rate("NO_TRIGGER"),
                "invalid_input_count": count("INVALID_INPUT"),
                "invalid_input_rate": rate("INVALID_INPUT"),
                "process_timeout_count": count("PROCESS_TIMEOUT"),
                "process_timeout_rate": rate("PROCESS_TIMEOUT"),
                "trigger_height_median_m": _percentile(heights, 50.0),
                "trigger_height_min_m": min((_float(value) for value in heights), default=float("nan")),
                "trigger_height_max_m": max((_float(value) for value in heights), default=float("nan")),
                "trigger_height_std_m": _std(heights),
                "trigger_height_p90_m": _percentile(heights, 90.0),
                "signed_error_median_m": _percentile(signed, 50.0),
                "signed_error_std_m": _std(signed),
                "absolute_error_median_m": _percentile(absolute, 50.0),
                "absolute_error_p90_m": _percentile(absolute, 90.0),
                "unique_result_count": len({_event_signature(row) for row in rows}),
                "runtime_median_ms": runtime_median,
                "runtime_p95_ms": runtime_p95,
            })
    return result


def summarize_by_method(
        bag_method_rows: Sequence[Mapping[str, object]],
        *,
        method_names: Sequence[str] = METHOD_NAMES) -> List[Dict[str, object]]:
    """Equal-weight macro average over bags; seeds are never pooled as flights."""

    grouped: MutableMapping[str, List[Mapping[str, object]]] = defaultdict(list)
    for row in bag_method_rows:
        grouped[str(row.get("method", ""))].append(row)

    result: List[Dict[str, object]] = []
    for method in method_names:
        rows = grouped.get(method, [])

        def macro(field: str) -> float:
            return _mean(row.get(field) for row in rows)

        trigger_rate = macro("trigger_rate")
        result.append({
            "rank": 0,
            "method": method,
            "bags": len(rows),
            "bags_with_trigger": sum(int(_float(row.get("trigger_count"), 0.0) > 0.0) for row in rows),
            "trials": sum(_int(row.get("trials")) for row in rows),
            "trigger_count": sum(_int(row.get("trigger_count")) for row in rows),
            "macro_trigger_rate": trigger_rate,
            "macro_failure_rate": 1.0 - trigger_rate if np.isfinite(trigger_rate) else float("nan"),
            "macro_pass_in_band_rate": macro("pass_in_band_rate"),
            "macro_early_trigger_rate": macro("early_trigger_rate"),
            "macro_late_trigger_rate": macro("late_trigger_rate"),
            "macro_no_trigger_rate": macro("no_trigger_rate"),
            "macro_invalid_input_rate": macro("invalid_input_rate"),
            "macro_process_timeout_rate": macro("process_timeout_rate"),
            "macro_trigger_height_median_m": macro("trigger_height_median_m"),
            "macro_signed_error_median_m": macro("signed_error_median_m"),
            "macro_absolute_error_median_m": macro("absolute_error_median_m"),
            "macro_absolute_error_p90_m": macro("absolute_error_p90_m"),
            "macro_seed_height_std_m": macro("trigger_height_std_m"),
            "macro_unique_result_count": macro("unique_result_count"),
            "macro_runtime_median_ms": macro("runtime_median_ms"),
            "macro_runtime_p95_ms": macro("runtime_p95_ms"),
        })

    def rank_value(row: Mapping[str, object], field: str) -> float:
        value = _float(row.get(field))
        return value if np.isfinite(value) else float("inf")

    ranked = sorted(result, key=lambda row: (
        rank_value(row, "macro_failure_rate"),
        rank_value(row, "macro_late_trigger_rate"),
        rank_value(row, "macro_absolute_error_median_m"),
        rank_value(row, "macro_runtime_p95_ms"),
        str(row.get("method", "")),
    ))
    for index, row in enumerate(ranked, 1):
        row["rank"] = index
    # Preserve the configured method order in CSV; rank is an explicit column.
    return result


def validate_event_matrix(
        manifest_rows: Sequence[Mapping[str, object]],
        events: Sequence[object],
        *,
        method_names: Sequence[str] = METHOD_NAMES) -> List[str]:
    """Return actionable matrix warnings without preventing partial/pilot reports."""

    manifests = _normalise_manifest_rows(manifest_rows)
    event_rows = [_as_mapping(event) for event in events]
    bags = [_bag_id(row) for row in manifests if _bag_id(row)]
    unique_bags = list(dict.fromkeys(bags))
    warnings: List[str] = []

    expected_total = len(EXPECTED_ANGLES_DEG) * len(METHOD_NAMES) * len(SEEDS)
    if len(manifests) != len(EXPECTED_ANGLES_DEG):
        warnings.append(
            "manifest应包含{}个bag，实际为{}个".format(len(EXPECTED_ANGLES_DEG), len(manifests)))
    if len(unique_bags) != len(bags):
        warnings.append("manifest包含重复bag标识")
    if len(event_rows) != expected_total:
        warnings.append("events应恰好包含{}条，实际为{}条".format(expected_total, len(event_rows)))
    if tuple(method_names) != tuple(METHOD_NAMES):
        warnings.append("当前为部分方法运行，不是正式8方法矩阵")

    seen: Counter = Counter()
    unexpected = []
    for row in event_rows:
        key = (_bag_id(row), str(row.get("method", "")), _int(row.get("seed"), -1))
        seen[key] += 1
        if key[0] not in unique_bags or key[1] not in method_names or key[2] not in SEEDS:
            unexpected.append(key)
    duplicates = [key for key, count in seen.items() if count > 1]
    if duplicates:
        warnings.append("发现{}个重复的bag/method/seed组合".format(len(duplicates)))
    if unexpected:
        warnings.append("发现{}个非预期bag/method/seed组合".format(len(unexpected)))
    unknown_statuses = sorted({str(row.get("status", "")) for row in event_rows}
                              - {"PASS_IN_BAND", "EARLY_TRIGGER", "LATE_TRIGGER",
                                 "NO_TRIGGER", "INVALID_INPUT", "PROCESS_TIMEOUT"})
    if unknown_statuses:
        warnings.append("events包含未知状态：{}".format(", ".join(unknown_statuses)))

    missing = []
    for bag in unique_bags:
        for method in method_names:
            for seed in SEEDS:
                if seen[(bag, method, seed)] != 1:
                    missing.append((bag, method, seed))
    if missing:
        warnings.append("缺失或非唯一的bag/method/seed组合共{}个".format(len(missing)))

    finite_angles = sorted(_angle(row) for row in manifests if np.isfinite(_angle(row)))
    if len(finite_angles) == len(EXPECTED_ANGLES_DEG):
        nearest_errors = []
        remaining = list(finite_angles)
        for expected in EXPECTED_ANGLES_DEG:
            if not remaining:
                nearest_errors.append(float("inf"))
                continue
            index = min(range(len(remaining)), key=lambda item: abs(remaining[item] - expected))
            nearest_errors.append(abs(remaining.pop(index) - expected))
        if any(error > 0.2 for error in nearest_errors):
            warnings.append("5个bag的实际叶片角度未覆盖0/15/30/60/90度（容差0.2度）")

    # These methods are deterministic in the frozen v1 design.
    deterministic = {"TowerTransition", "RGBYDepth"}
    groups: MutableMapping[Tuple[str, str], List[Mapping[str, object]]] = defaultdict(list)
    for row in event_rows:
        groups[(_bag_id(row), str(row.get("method", "")))].append(row)
    for (bag, method), rows in groups.items():
        if method in deterministic and len({_event_signature(row) for row in rows}) > 1:
            warnings.append("确定性方法{}在bag {}的不同seed产生了不同结果".format(method, bag))
    return warnings


def _fmt_number(value: object, digits: int = 3) -> str:
    number = _float(value)
    return ("{:.{}f}".format(number, digits)) if np.isfinite(number) else "—"


def _fmt_rate(value: object) -> str:
    number = _float(value)
    return ("{:.1f}%".format(100.0 * number)) if np.isfinite(number) else "—"


def _has_manifest_warning(row: Mapping[str, object]) -> bool:
    value = row.get("validation_warnings")
    if isinstance(value, (list, tuple, set, dict)):
        return bool(value)
    return str(value or "").strip().lower() not in {"", "[]", "{}", "null", "none"}


def _canonical_five_bags(manifests: Sequence[Mapping[str, object]]) -> bool:
    expected = {"stopangle_{:03d}".format(int(angle)) for angle in EXPECTED_ANGLES_DEG}
    actual = {Path(_bag_id(row)).stem.lower() for row in manifests if _bag_id(row)}
    return len(manifests) == len(EXPECTED_ANGLES_DEG) and actual == expected


def _experiment_context_notes(
        manifests: Sequence[Mapping[str, object]],
        events: Sequence[Mapping[str, object]]) -> List[str]:
    """Emit dataset caveats only when the supplied rows support them."""

    notes: List[str] = []
    canonical = _canonical_five_bags(manifests)
    all_valid = bool(manifests) and all(_truthy(row.get("valid")) for row in manifests)
    warning_count = sum(_has_manifest_warning(row) for row in manifests)
    if canonical and all_valid:
        notes.append(
            "本轮5个规范命名bag此前的独立审查结论为 **VALID_WITH_WARNINGS**；"
            "它们通过硬性有效性检查，但仍保留轨迹和上游感知预热差异等限制。")
        notes.append(
            "统一的 **5秒 burn-in** 排除了录包开头的在线方法更新，避免将初始预热直接计入"
            "停升触发；它不能消除录制前已形成的持久累计地图差异。")
    elif len(manifests) == len(EXPECTED_ANGLES_DEG) and all_valid and warning_count:
        notes.append(
            "当前5个manifest均通过硬性有效性检查，其中{}个保留validation_warnings；"
            "本报告按 **VALID_WITH_WARNINGS** 解读，而不是无条件有效。".format(warning_count))
    elif warning_count:
        notes.append(
            "当前输入有{}/{}个manifest包含validation_warnings；详见manifest.csv。".format(
                warning_count, len(manifests)))

    bags = _ordered_bags(manifests, events)
    angle_by_bag = _angle_map(manifests)
    tower_rows: MutableMapping[str, List[Mapping[str, object]]] = defaultdict(list)
    for row in events:
        if str(row.get("method", "")) == "TowerTransition":
            tower_rows[_bag_id(row)].append(row)
    complete_tower_matrix = bool(bags) and all(
        {_int(row.get("seed"), -1) for row in tower_rows.get(bag, [])} == set(SEEDS)
        for bag in bags)
    triggered_bags = [
        bag for bag in bags
        if any(_truthy(row.get("triggered")) for row in tower_rows.get(bag, []))
    ]
    if (len(bags) == len(EXPECTED_ANGLES_DEG) and complete_tower_matrix
            and len(triggered_bags) == 1
            and abs(angle_by_bag.get(triggered_bags[0], float("inf")) - 60.0) <= 0.2):
        notes.append(
            "实际结果中仅60° bag出现TowerTransition停升事件，对应数据中只有060出现"
            "`TOWER_FROZEN`。因此 **TowerTransition只作为诊断基线，不能作角度间横向公平比较**。")
    return notes


def _default_seed_rows(
        manifests: Sequence[Mapping[str, object]],
        events: Sequence[Mapping[str, object]],
        methods: Sequence[str]) -> List[Dict[str, object]]:
    """One display row per bag/method for the project's default seed 7."""

    bags = _ordered_bags(manifests, events)
    angle_by_bag = _angle_map(manifests)
    grouped: MutableMapping[Tuple[str, str], List[Mapping[str, object]]] = defaultdict(list)
    for row in events:
        if _int(row.get("seed"), -1) == 7:
            grouped[(_bag_id(row), str(row.get("method", "")))].append(row)

    rows: List[Dict[str, object]] = []
    for bag in bags:
        for method in methods:
            matches = grouped.get((bag, method), [])
            if not matches:
                rows.append({
                    "bag": bag,
                    "angle_deg": angle_by_bag.get(bag, float("nan")),
                    "method": method,
                    "status": "MISSING",
                    "trigger_height_m": float("nan"),
                    "signed_error_m": float("nan"),
                })
                continue
            row = matches[0]
            status = str(row.get("status", ""))
            if len(matches) > 1:
                status = "DUPLICATE[{}]:{}".format(len(matches), status)
            rows.append({
                "bag": bag,
                "angle_deg": angle_by_bag.get(bag, float("nan")),
                "method": method,
                "status": status,
                "trigger_height_m": (row.get("trigger_z")
                                     if _truthy(row.get("triggered")) else float("nan")),
                "signed_error_m": (row.get("signed_height_error_m")
                                   if _truthy(row.get("triggered")) else float("nan")),
            })
    return rows


def _markdown_cell(value: object) -> str:
    return str(value).replace("|", "\\|").replace("\n", " ")


def _report_text(
        manifests: Sequence[Mapping[str, object]],
        events: Sequence[Mapping[str, object]],
        bag_method_rows: Sequence[Mapping[str, object]],
        method_rows: Sequence[Mapping[str, object]],
        warnings: Sequence[str],
        generated_plots: Sequence[str]) -> str:
    ranked = sorted(method_rows, key=lambda row: _int(row.get("rank"), 9999))
    lines = [
        "# 风机停升高度实验报告",
        "",
        "## 实验解释",
        "",
        "本报告对5个叶片角度bag分别运行每种算法的10个固定随机种子。"
        "同一bag上的10次运行共享完全相同的飞行轨迹与传感器数据，"
        "因此**只衡量算法随机性，不是10次独立飞行**；报告不据此计算传感器泛化置信区间。",
        "方法级结果先在每个bag内汇总，再对5个bag等权宏平均，避免将50个seed结果伪装成独立样本。",
    ]
    context_notes = _experiment_context_notes(manifests, events)
    if context_notes:
        lines.extend([""] + ["- " + note for note in context_notes])
    lines.extend([
        "",
        "## 矩阵校验",
        "",
        "- manifest bag数：`{}`（期望5）".format(len(manifests)),
        "- event数：`{}`（期望400 = 5×8×10）".format(len(events)),
        "- 校验结果：**{}**".format("PASS" if not warnings else "WARNING"),
    ])
    if warnings:
        lines.extend("- ⚠ {}".format(item) for item in warnings)

    lines.extend([
        "",
        "## 方法汇总（5个bag等权宏平均）",
        "",
        "排名按漏检/无效率、晚触发率、成功触发绝对误差中位数、运行时间P95依次比较；"
        "这是一种字典序展示，不是综合分数。误差统计只覆盖成功产生停升事件的结果，失败率单独保留。",
        "",
        "| 排名 | 方法 | 触发率 | 带内率 | 早停率 | 晚停率 | 绝对误差中位数/m | seed高度标准差/m | 运行P95/ms |",
        "|---:|---|---:|---:|---:|---:|---:|---:|---:|",
    ])
    for row in ranked:
        lines.append(
            "| {rank} | {method} | {trigger} | {passed} | {early} | {late} | {error} | {std} | {runtime} |".format(
                rank=_int(row.get("rank")),
                method=row.get("method", ""),
                trigger=_fmt_rate(row.get("macro_trigger_rate")),
                passed=_fmt_rate(row.get("macro_pass_in_band_rate")),
                early=_fmt_rate(row.get("macro_early_trigger_rate")),
                late=_fmt_rate(row.get("macro_late_trigger_rate")),
                error=_fmt_number(row.get("macro_absolute_error_median_m")),
                std=_fmt_number(row.get("macro_seed_height_std_m")),
                runtime=_fmt_number(row.get("macro_runtime_p95_ms")),
            ))

    methods = [str(row.get("method", "")) for row in method_rows]
    seed_rows = _default_seed_rows(manifests, events, methods)
    available_seed_rows = [row for row in seed_rows if row.get("status") != "MISSING"]
    lines.extend([
        "",
        "## seed=7 当前工程默认结果（非主汇总）",
        "",
        "seed=7是当前工程默认随机种子，仅作为可复现的单次配置快照。"
        "**主结论仍使用全部10个seed的bag内统计和5-bag宏平均**，本表不参与替代或重排主汇总。",
    ])
    if available_seed_rows:
        lines.extend([
            "",
            "| 角度/° | Bag | 方法 | 状态 | 停升高度/m | 有符号误差/m |",
            "|---:|---|---|---|---:|---:|",
        ])
        for row in seed_rows:
            lines.append(
                "| {angle} | {bag} | {method} | {status} | {height} | {error} |".format(
                    angle=_fmt_number(row.get("angle_deg"), 1),
                    bag=_markdown_cell(row.get("bag", "")),
                    method=_markdown_cell(row.get("method", "")),
                    status=_markdown_cell(row.get("status", "")),
                    height=_fmt_number(row.get("trigger_height_m")),
                    error=_fmt_number(row.get("signed_error_m")),
                ))
    else:
        lines.extend(["", "当前运行未包含seed=7，无法生成默认配置结果表。"])

    lines.extend([
        "",
        "## 各角度与方法",
        "",
        "`unique`按状态、触发时刻/位置、Hub估计及高度误差（1e-6精度）计数；运行时间不参与unique。",
        "",
        "| 角度/° | 方法 | 触发/10 | 停升高度中位数/m | 有符号误差中位数/m | 绝对误差P90/m | seed标准差/m | unique |",
        "|---:|---|---:|---:|---:|---:|---:|---:|",
    ])
    for row in bag_method_rows:
        lines.append(
            "| {angle} | {method} | {count}/{trials} | {height} | {signed} | {p90} | {std} | {unique} |".format(
                angle=_fmt_number(row.get("angle_deg"), 1),
                method=row.get("method", ""),
                count=_int(row.get("trigger_count")),
                trials=_int(row.get("trials")),
                height=_fmt_number(row.get("trigger_height_median_m")),
                signed=_fmt_number(row.get("signed_error_median_m")),
                p90=_fmt_number(row.get("absolute_error_p90_m")),
                std=_fmt_number(row.get("trigger_height_std_m")),
                unique=_int(row.get("unique_result_count")),
            ))

    lines.extend([
        "",
        "## 产物",
        "",
        "- 原始表：`manifest.csv`、`events.csv`、`timelines.csv`",
        "- 汇总表：`summary_by_bag_method.csv`、`summary_by_method.csv`",
    ])
    if generated_plots:
        lines.extend("- 图：`{}`".format(name) for name in generated_plots)
    else:
        lines.append("- 图：未生成；CSV和本报告仍然有效。")
    lines.extend([
        "",
        "分类带宽为轮毂真值高度±2 m：负误差是提前停升，正误差是越过轮毂后停升。"
        "本轮不评价真实制动距离、停稳位置或随后飞向轮毂的过程。",
        "",
    ])
    return "\n".join(lines)


def _plot_all(
        output_dir: Path,
        events: Sequence[Mapping[str, object]],
        bag_method_rows: Sequence[Mapping[str, object]],
        method_rows: Sequence[Mapping[str, object]],
        method_names: Sequence[str]) -> Tuple[List[str], List[str]]:
    generated: List[str] = []
    warnings: List[str] = []
    try:
        import matplotlib
        matplotlib.use("Agg", force=True)
        import matplotlib.pyplot as plt
    except Exception as exc:  # matplotlib is explicitly optional for reporting.
        return generated, ["matplotlib不可用，未生成图表：{}".format(exc)]

    def save(figure, filename: str) -> None:
        figure.tight_layout()
        figure.savefig(str(output_dir / filename), dpi=160, bbox_inches="tight")
        plt.close(figure)
        generated.append(filename)

    try:
        data = []
        for method in method_names:
            values = [_float(row.get("signed_height_error_m")) for row in events
                      if str(row.get("method", "")) == method
                      and _truthy(row.get("triggered"))
                      and _finite(row.get("signed_height_error_m"))]
            data.append(values)
        figure, axis = plt.subplots(figsize=(12, 5.5))
        positions = [index + 1 for index, values in enumerate(data) if values]
        nonempty = [values for values in data if values]
        if nonempty:
            axis.boxplot(nonempty, positions=positions, widths=0.6, showfliers=True)
            axis.axhline(0.0, color="black", linewidth=0.8)
            axis.axhspan(-2.0, 2.0, color="#55a868", alpha=0.12, label="pass band")
            axis.set_xticks(range(1, len(method_names) + 1))
            axis.set_xticklabels(method_names, rotation=30, ha="right")
            axis.legend(loc="best")
        else:
            axis.text(0.5, 0.5, "No triggered events", ha="center", va="center", transform=axis.transAxes)
            axis.set_xticks([])
        axis.set_ylabel("Signed height error (m)")
        axis.set_title("Height-error dispersion across algorithm seeds")
        axis.grid(axis="y", alpha=0.25)
        save(figure, "error_boxplot.png")
    except Exception as exc:
        warnings.append("误差箱线图生成失败：{}".format(exc))

    try:
        angles = sorted({_float(row.get("angle_deg")) for row in bag_method_rows
                         if _finite(row.get("angle_deg"))})
        matrix = np.full((len(method_names), len(angles)), np.nan, dtype=np.float64)
        for method_index, method in enumerate(method_names):
            for angle_index, angle in enumerate(angles):
                values = [_float(row.get("signed_error_median_m")) for row in bag_method_rows
                          if str(row.get("method", "")) == method
                          and np.isclose(_float(row.get("angle_deg")), angle, atol=1.0e-8)
                          and _finite(row.get("signed_error_median_m"))]
                if values:
                    matrix[method_index, angle_index] = float(np.mean(values))
        figure, axis = plt.subplots(figsize=(8, 7))
        finite = np.abs(matrix[np.isfinite(matrix)])
        limit = max(2.0, float(np.max(finite))) if finite.size else 2.0
        axis.set_yticks(range(len(method_names)))
        axis.set_yticklabels(method_names)
        axis.set_xlabel("Rotor angle (deg)")
        axis.set_title("Median signed height error by bag and method (m)")
        if angles:
            image = axis.imshow(
                matrix, cmap="coolwarm", vmin=-limit, vmax=limit, aspect="auto")
            axis.set_xticks(range(len(angles)))
            axis.set_xticklabels(["{:.1f}".format(value) for value in angles])
            for row_index in range(matrix.shape[0]):
                for column_index in range(matrix.shape[1]):
                    value = matrix[row_index, column_index]
                    text = "—" if not np.isfinite(value) else "{:.2f}".format(value)
                    color = ("white" if np.isfinite(value) and abs(value) > 0.55 * limit
                             else "black")
                    axis.text(column_index, row_index, text, ha="center", va="center",
                              color=color, fontsize=8)
            figure.colorbar(image, ax=axis, label="Signed error (m)")
        else:
            axis.set_xticks([])
            axis.text(0.5, 0.5, "No angle/error data", ha="center", va="center",
                      transform=axis.transAxes)
        save(figure, "angle_heatmap.png")
    except Exception as exc:
        warnings.append("角度热图生成失败：{}".format(exc))

    try:
        figure, axis = plt.subplots(figsize=(12, 5.5))
        plotted = False
        for method_index, method in enumerate(method_names):
            rows = [row for row in bag_method_rows if str(row.get("method", "")) == method]
            rows = sorted(rows, key=lambda row: _float(row.get("angle_deg"), float("inf")))
            count = max(1, len(rows))
            for bag_index, row in enumerate(rows):
                value = _float(row.get("trigger_height_std_m"))
                if not np.isfinite(value):
                    continue
                jitter = (bag_index - (count - 1) / 2.0) * min(0.12, 0.5 / count)
                axis.scatter(method_index + 1 + jitter, value, s=35, alpha=0.8)
                plotted = True
        if plotted:
            axis.set_xticks(range(1, len(method_names) + 1))
            axis.set_xticklabels(method_names, rotation=30, ha="right")
        else:
            axis.text(0.5, 0.5, "No seed-dispersion data", ha="center", va="center", transform=axis.transAxes)
            axis.set_xticks([])
        axis.set_ylabel("Population std. of trigger height over seeds (m)")
        axis.set_title("Algorithm seed sensitivity for each recorded bag")
        axis.grid(axis="y", alpha=0.25)
        save(figure, "seed_dispersion.png")
    except Exception as exc:
        warnings.append("seed离散度图生成失败：{}".format(exc))

    try:
        by_method = {str(row.get("method", "")): row for row in method_rows}
        medians = [_float(by_method.get(method, {}).get("macro_runtime_median_ms"))
                   for method in method_names]
        p95s = [_float(by_method.get(method, {}).get("macro_runtime_p95_ms"))
                for method in method_names]
        x = np.arange(len(method_names), dtype=np.float64)
        figure, axis = plt.subplots(figsize=(12, 5.5))
        axis.bar(x - 0.2, medians, width=0.4, label="median")
        axis.bar(x + 0.2, p95s, width=0.4, label="P95")
        axis.set_xticks(x)
        axis.set_xticklabels(method_names, rotation=30, ha="right")
        axis.set_ylabel("Per-update runtime (ms)")
        axis.set_title("Runtime macro-averaged equally over bags")
        axis.legend(loc="best")
        axis.grid(axis="y", alpha=0.25)
        if not any(np.isfinite(value) for value in medians + p95s):
            axis.text(0.5, 0.5, "No runtime data", ha="center", va="center",
                      transform=axis.transAxes)
        save(figure, "runtime.png")
    except Exception as exc:
        warnings.append("运行时间图生成失败：{}".format(exc))

    return generated, warnings


def write_all(
        output_dir: os.PathLike,
        manifest_rows: Sequence[Mapping[str, object]],
        events: Sequence[object],
        timeline_rows: Sequence[Mapping[str, object]],
        *,
        method_names: Sequence[str] = METHOD_NAMES) -> Dict[str, str]:
    """Write all raw data, summaries, plots, and the final report.

    ``events`` may contain :class:`StopEvent` instances or dictionaries loaded
    from ``events.csv``.  Timeline dictionaries are the rows returned by
    ``Observation.as_row(bag_id, method)``.
    """

    destination = Path(output_dir)
    destination.mkdir(parents=True, exist_ok=True)
    manifests = _normalise_manifest_rows(manifest_rows)
    event_rows = [_as_mapping(event) for event in events]
    timelines = [dict(row) for row in timeline_rows]

    bag_order = {bag: index for index, bag in enumerate(_ordered_bags(manifests, event_rows))}
    method_order = {method: index for index, method in enumerate(method_names)}
    manifests.sort(key=lambda row: bag_order.get(_bag_id(row), len(bag_order)))
    event_rows.sort(key=lambda row: (
        bag_order.get(_bag_id(row), len(bag_order)),
        method_order.get(str(row.get("method", "")), len(method_order)),
        _int(row.get("seed"), -1),
    ))
    timelines.sort(key=lambda row: (
        bag_order.get(_bag_id(row), len(bag_order)),
        method_order.get(str(row.get("method", "")), len(method_order)),
        _int(row.get("seed"), -1),
        _float(row.get("stamp_s"), float("inf")),
    ))

    _write_csv(destination / "manifest.csv", manifests, MANIFEST_FIELDS)
    _write_csv(destination / "events.csv", event_rows, EVENT_FIELDS)
    _write_csv(destination / "timelines.csv", timelines, TIMELINE_FIELDS)

    bag_method_rows = summarize_by_bag_method(
        manifests, event_rows, timelines, method_names=method_names)
    method_rows = summarize_by_method(bag_method_rows, method_names=method_names)
    _write_csv(destination / "summary_by_bag_method.csv", bag_method_rows, BAG_METHOD_FIELDS)
    _write_csv(destination / "summary_by_method.csv", method_rows, METHOD_FIELDS)

    warnings = validate_event_matrix(manifests, event_rows, method_names=method_names)
    generated_plots, plot_warnings = _plot_all(
        destination, event_rows, bag_method_rows, method_rows, method_names)
    warnings.extend(plot_warnings)
    report = _report_text(
        manifests, event_rows, bag_method_rows, method_rows, warnings, generated_plots)
    report_path = destination / "report.md"
    report_path.write_text(report, encoding="utf-8")

    artifacts = {
        "manifest": str(destination / "manifest.csv"),
        "events": str(destination / "events.csv"),
        "timelines": str(destination / "timelines.csv"),
        "summary_by_bag_method": str(destination / "summary_by_bag_method.csv"),
        "summary_by_method": str(destination / "summary_by_method.csv"),
        "report": str(report_path),
    }
    for filename in generated_plots:
        artifacts[Path(filename).stem] = str(destination / filename)
    return artifacts


def write_report_from_csv(
        directory: os.PathLike,
        output_dir: Optional[os.PathLike] = None,
        *,
        method_names: Sequence[str] = METHOD_NAMES) -> Dict[str, str]:
    """Regenerate all summaries from the three fixed raw CSV files."""

    source = Path(directory)
    manifests = _read_csv(source / "manifest.csv")
    events = _read_csv(source / "events.csv")
    timelines = _read_csv(source / "timelines.csv")
    return write_all(
        source if output_dir is None else output_dir,
        manifests,
        events,
        timelines,
        method_names=method_names,
    )


__all__ = [
    "summarize_by_bag_method",
    "summarize_by_method",
    "validate_event_matrix",
    "write_all",
    "write_report_from_csv",
]
