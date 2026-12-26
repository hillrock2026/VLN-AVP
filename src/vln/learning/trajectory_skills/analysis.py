"""Phase B: deterministic trajectory segmentation and maneuver metrics.

The segmenter uses only recorded poses, headings and speeds. It deliberately
does not use the archived phase *names* to decide what a segment is; those
names are retained as observations and compared with the geometric result.
This keeps trajectory segmentation separate from Skill classification and makes
label/geometry conflicts visible instead of silently copying them.

The produced normalized path signatures are expressed in the maneuver frame
(start point, initial heading) so duplicate detection and cross-scene comparison
never depend on absolute CARLA coordinates.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Iterable, Mapping, Optional

from .ingest import load_entry_samples, load_episode_record
from .schema import (
    SCHEMA_ANALYSIS,
    as_float,
    mean,
    read_json,
    sha256_payload,
    utc_now,
    wrap_deg,
    write_json_atomic,
)

TURN_HEADING_THRESHOLD_DEG = 10.0
STROKE_MIN_LENGTH_M = 0.35
MANEUVER_MAX_SPEED_MPS = 0.42
MANEUVER_MIN_TOTAL_TURN_DEG = 60.0
MANEUVER_MAX_TOTAL_TURN_DEG = 110.0


def _position(sample: Mapping[str, Any]) -> Optional[tuple[float, float]]:
    x = as_float(sample.get("x"))
    y = as_float(sample.get("y"))
    if x is None or y is None:
        return None
    return x, y


def _heading(sample: Mapping[str, Any]) -> Optional[float]:
    return as_float(sample.get("yaw_deg"))


def _path_points(samples: Iterable[Mapping[str, Any]]) -> list[tuple[float, float, Optional[float]]]:
    points = []
    for sample in samples:
        position = _position(sample)
        if position is None:
            continue
        points.append((position[0], position[1], _heading(sample)))
    return points


def _unwrap_headings(headings: list[Optional[float]]) -> list[Optional[float]]:
    unwrapped: list[Optional[float]] = []
    previous = None
    for heading in headings:
        if heading is None:
            unwrapped.append(None)
            continue
        if previous is None:
            unwrapped.append(heading)
        else:
            unwrapped.append(previous + wrap_deg(heading - previous))
        previous = unwrapped[-1]
    return unwrapped


def _path_length(points: list[tuple[float, float, Optional[float]]]) -> float:
    total = 0.0
    for (x0, y0, _), (x1, y1, _) in zip(points, points[1:]):
        total += math.hypot(x1 - x0, y1 - y0)
    return total


def _resample(
    points: list[tuple[float, float, Optional[float]]], count: int
) -> list[list[float]]:
    if len(points) < 2 or count < 2:
        return [[round(x, 4), round(y, 4)] for x, y, _ in points]
    cumulative = [0.0]
    for (x0, y0, _), (x1, y1, _) in zip(points, points[1:]):
        cumulative.append(cumulative[-1] + math.hypot(x1 - x0, y1 - y0))
    total = cumulative[-1]
    if total <= 1e-9:
        x, y, _ = points[0]
        return [[round(x, 4), round(y, 4)] for _ in range(count)]
    output: list[list[float]] = []
    cursor = 1
    for index in range(count):
        target = total * index / (count - 1)
        while cursor < len(cumulative) - 1 and cumulative[cursor] < target:
            cursor += 1
        span = cumulative[cursor] - cumulative[cursor - 1]
        weight = 0.0 if span <= 1e-9 else (target - cumulative[cursor - 1]) / span
        x0, y0, _ = points[cursor - 1]
        x1, y1, _ = points[cursor]
        output.append(
            [
                round(x0 + weight * (x1 - x0), 4),
                round(y0 + weight * (y1 - y0), 4),
            ]
        )
    return output


def normalize_path(
    points: list[tuple[float, float, Optional[float]]], count: int = 64
) -> list[list[float]]:
    """Express a path in the local frame of its first point and heading.

    ``+x`` is the initial heading. The result is independent of CARLA world
    coordinates and can be compared across scenes without leaking scene IDs.
    """

    if not points:
        return []
    x0, y0, heading0 = points[0]
    if heading0 is None:
        heading0 = 0.0
    rad = math.radians(heading0)
    cos_h, sin_h = math.cos(rad), math.sin(rad)
    local = [
        (
            (x - x0) * cos_h + (y - y0) * sin_h,
            -(x - x0) * sin_h + (y - y0) * cos_h,
            heading,
        )
        for x, y, heading in points
    ]
    return _resample(local, count)


def _direction(samples: list[Mapping[str, Any]], points: list[tuple[float, float, Optional[float]]]) -> str:
    signs = [
        int(sample["motion_sign"])
        for sample in samples
        if isinstance(sample.get("motion_sign"), int) and sample.get("motion_sign") != 0
    ]
    if signs:
        return "REVERSE" if sum(signs) < 0 else "FORWARD"
    if len(points) < 2:
        return "NONE"
    x0, y0, heading = points[0]
    x1, y1, _ = points[-1]
    if heading is None:
        return "NONE"
    rad = math.radians(heading)
    projection = (x1 - x0) * math.cos(rad) + (y1 - y0) * math.sin(rad)
    if abs(projection) < 1e-6:
        return "NONE"
    return "FORWARD" if projection > 0 else "REVERSE"


def _min_optional(values: Iterable[Any]) -> Optional[float]:
    numbers = [as_float(value) for value in values]
    valid = [number for number in numbers if number is not None]
    return round(min(valid), 6) if valid else None


def _stroke(
    samples: list[Mapping[str, Any]],
    *,
    transaction_index: int,
    declared_phase: str,
) -> Optional[dict]:
    points = _path_points(samples)
    if len(points) < 2:
        return None
    headings = _unwrap_headings([point[2] for point in points])
    known = [value for value in headings if value is not None]
    heading_change = 0.0 if len(known) < 2 else known[-1] - known[0]
    path_length = _path_length(points)
    displacement = math.hypot(
        points[-1][0] - points[0][0], points[-1][1] - points[0][1]
    )
    duration = None
    times = [as_float(sample.get("t")) for sample in samples]
    times = [value for value in times if value is not None]
    if len(times) >= 2:
        duration = round(times[-1] - times[0], 4)
    direction = _direction(samples, points)
    if path_length < STROKE_MIN_LENGTH_M:
        kind = "HOLD"
    elif abs(heading_change) >= TURN_HEADING_THRESHOLD_DEG:
        kind = "TURN"
    else:
        kind = "STRAIGHT"
    speeds = [as_float(sample.get("speed_mps")) for sample in samples]
    speeds = [value for value in speeds if value is not None]
    steers = [as_float(sample.get("steer")) for sample in samples]
    steers = [value for value in steers if value is not None]
    radius = None
    if abs(heading_change) >= TURN_HEADING_THRESHOLD_DEG and path_length > 1e-6:
        radius = round(path_length / abs(math.radians(heading_change)), 4)
    return {
        "transaction_index": transaction_index,
        "declared_phase": declared_phase,
        "sample_count": len(samples),
        "kind": kind,
        "direction": direction,
        "path_length_m": round(path_length, 6),
        "displacement_m": round(displacement, 6),
        "heading_change_deg": round(heading_change, 6),
        "radius_m": radius,
        "mean_speed_mps": round(mean(speeds), 6) if speeds else None,
        "max_speed_mps": round(max(speeds), 6) if speeds else None,
        "max_abs_steer": round(max(abs(value) for value in steers), 6) if steers else None,
        "min_boundary_clearance_m": _min_optional(
            sample.get("boundary_clearance_m") for sample in samples
        ),
        "min_obstacle_clearance_m": _min_optional(
            sample.get("obstacle_clearance_m") for sample in samples
        ),
        "duration_s": duration,
        "start_pose": {
            "x": round(points[0][0], 6),
            "y": round(points[0][1], 6),
            "yaw_deg": None if points[0][2] is None else round(points[0][2], 6),
        },
        "end_pose": {
            "x": round(points[-1][0], 6),
            "y": round(points[-1][1], 6),
            "yaw_deg": None if points[-1][2] is None else round(points[-1][2], 6),
        },
    }


def segment_transactions(samples: Iterable[Mapping[str, Any]]) -> list[dict]:
    grouped: dict[int, list[Mapping[str, Any]]] = {}
    for sample in samples:
        index = sample.get("transaction_index")
        if not isinstance(index, int):
            continue
        grouped.setdefault(index, []).append(sample)
    strokes = []
    for index in sorted(grouped):
        chunk = grouped[index]
        declared = next(
            (
                str(sample.get("phase"))
                for sample in chunk
                if isinstance(sample.get("phase"), str)
            ),
            "ROUTE_FOLLOW",
        )
        stroke = _stroke(
            chunk,
            transaction_index=index,
            declared_phase=declared,
        )
        if stroke is not None:
            strokes.append(stroke)
    return strokes


def _summarize_strokes(strokes: list[dict]) -> dict:
    return {
        "stroke_count": len(strokes),
        "path_length_m": round(sum(stroke["path_length_m"] for stroke in strokes), 6),
        "turn_deg": round(sum(stroke["heading_change_deg"] for stroke in strokes), 6),
        "turn_count": sum(1 for stroke in strokes if stroke["kind"] == "TURN"),
        "reverse_count": sum(1 for stroke in strokes if stroke["direction"] == "REVERSE"),
        "max_speed_mps": (
            round(max(stroke["max_speed_mps"] for stroke in strokes if stroke["max_speed_mps"] is not None), 6)
            if any(stroke["max_speed_mps"] is not None for stroke in strokes)
            else None
        ),
        "min_boundary_clearance_m": _min_optional(
            stroke["min_boundary_clearance_m"] for stroke in strokes
        ),
        "min_obstacle_clearance_m": _min_optional(
            stroke["min_obstacle_clearance_m"] for stroke in strokes
        ),
    }


def _label_conflicts(strokes: list[dict]) -> dict:
    conflicts = []
    agreements = 0
    for stroke in strokes:
        phase = str(stroke["declared_phase"])
        kind = stroke["kind"]
        expected = None
        if "ARC" in phase or phase.startswith("TERMINAL"):
            expected = "TURN" if abs(stroke["heading_change_deg"]) >= TURN_HEADING_THRESHOLD_DEG else "STRAIGHT"
        elif "STRAIGHT" in phase or phase.startswith("ROUTE") or phase.startswith("FORWARD"):
            expected = "STRAIGHT"
        if expected is None:
            continue
        if expected == kind:
            agreements += 1
        else:
            conflicts.append(
                {
                    "transaction_index": stroke["transaction_index"],
                    "declared_phase": phase,
                    "geometric_kind": kind,
                    "heading_change_deg": stroke["heading_change_deg"],
                    "path_length_m": stroke["path_length_m"],
                }
            )
    return {
        "compared_strokes": agreements + len(conflicts),
        "agreements": agreements,
        "conflicts": conflicts,
    }


def _select_maneuver_start(strokes: list[dict]) -> Optional[int]:
    """Locate the low-speed turning run that performs the bay entry.

    Approach route-following can also contain turns, and staging can reverse.
    The entry run is therefore identified geometrically: a contiguous
    forward-only run of 2-3 turns totalling 60-110 degrees, every stroke below
    the entry speed envelope. The last such run wins, which keeps a slow
    pre-staging turn from being mistaken for the bay entry.
    """

    candidates: list[tuple[int, float, int]] = []
    for start in range(len(strokes)):
        run = []
        cursor = start
        while cursor < len(strokes):
            stroke = strokes[cursor]
            if stroke["direction"] != "FORWARD" or stroke["kind"] == "HOLD":
                break
            run.append(stroke)
            cursor += 1
        turns = [stroke for stroke in run if stroke["kind"] == "TURN"]
        if not 2 <= len(turns) <= 3:
            continue
        if any(
            stroke["max_speed_mps"] is None
            or stroke["max_speed_mps"] > MANEUVER_MAX_SPEED_MPS
            for stroke in run
        ):
            continue
        total_turn = abs(sum(stroke["heading_change_deg"] for stroke in turns))
        if not MANEUVER_MIN_TOTAL_TURN_DEG <= total_turn <= MANEUVER_MAX_TOTAL_TURN_DEG:
            continue
        if not (2.0 <= turns[0]["path_length_m"] <= 6.0):
            continue
        has_cusp = any(
            stroke["direction"] == "REVERSE" for stroke in strokes[cursor:]
        )
        if not has_cusp:
            continue
        candidates.append((start, total_turn, len(turns)))
    if not candidates:
        return None
    # Prefer the later run; ties on position are broken by total turn so the
    # result stays deterministic.
    return max(candidates, key=lambda item: (item[0], item[1], item[2]))[0]


def analyze_entry_episode(record: Mapping[str, Any], samples: Iterable[Mapping[str, Any]]) -> dict:
    sample_list = [sample for sample in samples if _position(sample) is not None]
    strokes = segment_transactions(sample_list)
    first_turn = _select_maneuver_start(strokes)
    validity_reasons: list[str] = []
    if len(sample_list) < 20:
        validity_reasons.append("insufficient_samples")
    if not strokes:
        validity_reasons.append("no_strokes")
    if first_turn is None:
        validity_reasons.append("no_forward_turn_detected")
    pre_strokes = [] if first_turn is None else strokes[:first_turn]
    maneuver_strokes = [] if first_turn is None else strokes[first_turn:]
    first_reverse = next(
        (
            index
            for index, stroke in enumerate(maneuver_strokes)
            if stroke["direction"] == "REVERSE"
        ),
        None,
    )
    coarse = maneuver_strokes if first_reverse is None else maneuver_strokes[:first_reverse]
    terminal = [] if first_reverse is None else maneuver_strokes[first_reverse:]

    for stroke in pre_strokes:
        if stroke["direction"] == "REVERSE" or stroke["declared_phase"] in {
            "REVERSE_ALIGN",
            "FORWARD_TO_STAGING",
        }:
            stroke["role"] = "STAGING_TRIM"
        else:
            stroke["role"] = "APPROACH"
    for stroke in coarse:
        stroke["role"] = "COARSE_ENTRY"
    for stroke in terminal:
        stroke["role"] = "TERMINAL_ALIGN"

    coarse_turns = [stroke for stroke in coarse if stroke["kind"] == "TURN"]
    reverse_strokes = [
        stroke for stroke in terminal if stroke["direction"] == "REVERSE"
    ]
    forward_cusp_strokes = [
        stroke
        for stroke in terminal
        if stroke["direction"] == "FORWARD" and stroke["kind"] != "HOLD"
    ]
    coarse_points = _path_points(
        [
            sample
            for sample in sample_list
            if first_turn is not None
            and isinstance(sample.get("transaction_index"), int)
            and strokes[first_turn]["transaction_index"]
            <= sample["transaction_index"]
            <= (coarse[-1]["transaction_index"] if coarse else strokes[first_turn]["transaction_index"])
        ]
    )
    maneuver_points = _path_points(
        [
            sample
            for sample in sample_list
            if first_turn is not None
            and isinstance(sample.get("transaction_index"), int)
            and sample["transaction_index"] >= strokes[first_turn]["transaction_index"]
        ]
    )
    environment = record.get("environment") or {}
    geometry = (environment.get("target") or {}).get("geometry") or {}
    final_measurement = ((record.get("outcome") or {}).get("final_measurement")) or {}
    coarse_start_heading = (
        coarse[0]["start_pose"]["yaw_deg"] if coarse else None
    )
    coarse_end_heading = coarse[-1]["end_pose"]["yaw_deg"] if coarse else None
    target_heading = (environment.get("target") or {}).get("pose", {}).get("yaw_deg")
    coarse_end_error = None
    if coarse_end_heading is not None and target_heading is not None:
        coarse_end_error = round(wrap_deg(coarse_end_heading - target_heading), 6)

    analysis = {
        "schema": SCHEMA_ANALYSIS,
        "created_at_utc": utc_now(),
        "episode_id": record.get("episode_id"),
        "entry_fingerprint": (record.get("execution") or {}).get(
            "entry_trajectory_fingerprint"
        ),
        "scene_group": environment.get("scene_group"),
        "target_identity": (environment.get("target") or {}).get("identity"),
        "scene_id": environment.get("scenario_id"),
        "declared_phases": (record.get("execution") or {}).get(
            "entry_declared_phases", []
        ),
        "environment": {
            "bay_width_m": geometry.get("width_m"),
            "bay_depth_m": geometry.get("depth_m"),
            "entry_depth_m": geometry.get("entry_depth_m"),
            "entry_depth_fraction": geometry.get("entry_depth_fraction"),
            "target_heading_deg": target_heading,
            "start_pose": environment.get("start_pose"),
            "initial_heading_offset_deg": environment.get("initial_heading_offset_deg"),
            "staging_lateral_offset_m": geometry.get("staging_lateral_offset_m"),
            "target_pose": (environment.get("target") or {}).get("pose"),
            "geometry_center_xy_m": geometry.get("center_xy_m"),
            "mouth_center_xy_m": geometry.get("mouth_center_xy_m"),
            "vehicle": environment.get("vehicle"),
        },
        "outcome": record.get("outcome"),
        "final_measurement": final_measurement,
        "strokes": strokes,
        "maneuver": {
            "detected": first_turn is not None,
            "start_transaction_index": None if first_turn is None else strokes[first_turn]["transaction_index"],
            "approach": _summarize_strokes(pre_strokes),
            "coarse": {
                **_summarize_strokes(coarse),
                "start_heading_deg": coarse_start_heading,
                "end_heading_deg": coarse_end_heading,
                "end_heading_error_deg": coarse_end_error,
                "turn_strokes": coarse_turns,
            },
            "terminal": {
                **_summarize_strokes(terminal),
                "reverse_strokes": reverse_strokes,
                "forward_cusp_strokes": forward_cusp_strokes,
                "cusp_pairs": min(len(reverse_strokes), len(forward_cusp_strokes)),
            },
            "total_path_m": round(
                sum(stroke["path_length_m"] for stroke in maneuver_strokes), 6
            ),
        },
        "label_geometry": _label_conflicts(strokes),
        "path_signature": {
            "coarse": normalize_path(coarse_points, 48) if coarse_points else [],
            "full": normalize_path(maneuver_points, 96) if maneuver_points else [],
        },
        "validity": {
            "ok": not validity_reasons,
            "reasons": validity_reasons,
            "sample_count": len(sample_list),
        },
        "limitations": list((record.get("limitations") or [])),
    }
    analysis["analysis_id"] = "ta-" + sha256_payload(
        {
            "episode_id": analysis["episode_id"],
            "fingerprint": analysis["entry_fingerprint"],
        }
    )[:20]
    return analysis


def analyze_output(output_dir: str | Path) -> dict:
    output_dir = Path(output_dir).resolve()
    index = read_json(output_dir / "index.json", default={})
    if not isinstance(index, Mapping):
        raise ValueError(f"missing ingestion index under {output_dir}")
    analyses = []
    missing = []
    for row in index.get("episodes", []):
        if not isinstance(row, Mapping) or not row.get("entry_trajectory_ref"):
            continue
        try:
            record = load_episode_record(output_dir / str(row["episode_ref"]))
        except ValueError:
            missing.append({"episode_ref": row.get("episode_ref"), "reason": "record_invalid"})
            continue
        samples = load_entry_samples(record, output_dir)
        if not samples:
            missing.append({"episode_ref": row.get("episode_ref"), "reason": "samples_missing"})
            continue
        analyses.append(analyze_entry_episode(record, samples))
    summary = {
        "schema": "vln.learning.trajectory_analysis_index.v1",
        "created_at_utc": utc_now(),
        "episode_count": index.get("episode_count"),
        "analyzed": len(analyses),
        "valid": sum(1 for item in analyses if item["validity"]["ok"]),
        "maneuver_detected": sum(1 for item in analyses if item["maneuver"]["detected"]),
        "missing": missing,
        "unique_fingerprints": len(
            {
                item["entry_fingerprint"]
                for item in analyses
                if item.get("entry_fingerprint")
            }
        ),
        "label_conflict_episodes": sum(
            1 for item in analyses if item["label_geometry"]["conflicts"]
        ),
        "analyses": analyses,
    }
    write_json_atomic(output_dir / "analysis.json", summary)
    return summary


def path_rms(a: Iterable[Iterable[float]], b: Iterable[Iterable[float]]) -> Optional[float]:
    first = [list(point) for point in a]
    second = [list(point) for point in b]
    if len(first) != len(second) or len(first) < 2:
        return None
    total = 0.0
    for p, q in zip(first, second):
        if len(p) < 2 or len(q) < 2:
            return None
        total += (p[0] - q[0]) ** 2 + (p[1] - q[1]) ** 2
    return math.sqrt(total / len(first))


def cluster_analyses(analyses: Iterable[Mapping[str, Any]], *, threshold_m: float = 0.05) -> list[dict]:
    """Group replay-equivalent analyses by full-path RMS distance.

    The representative is chosen deterministically (first by analysis id).
    Clustering is used for statistics and independence checks only; every
    source episode remains in the provenance of the report.
    """

    ordered = sorted(
        (item for item in analyses if item["validity"]["ok"] and item["path_signature"]["full"]),
        key=lambda item: item["analysis_id"],
    )
    clusters: list[dict] = []
    for item in ordered:
        target = None
        for cluster in clusters:
            distance = path_rms(item["path_signature"]["full"], cluster["representative"]["path_signature"]["full"])
            if distance is not None and distance <= threshold_m:
                target = cluster
                break
        if target is None:
            clusters.append(
                {
                    "cluster_id": "tc-" + sha256_payload(item["analysis_id"])[:16],
                    "representative": item,
                    "episode_ids": [item["episode_id"]],
                    "analysis_ids": [item["analysis_id"]],
                    "scene_groups": {item.get("scene_group")},
                    "max_rms_m": 0.0,
                }
            )
        else:
            distance = path_rms(item["path_signature"]["full"], target["representative"]["path_signature"]["full"]) or 0.0
            target["episode_ids"].append(item["episode_id"])
            target["analysis_ids"].append(item["analysis_id"])
            target["scene_groups"].add(item.get("scene_group"))
            target["max_rms_m"] = round(max(target["max_rms_m"], distance), 6)
    return clusters


def load_analyses(output_dir: str | Path) -> dict:
    payload = read_json(Path(output_dir) / "analysis.json", default=None)
    if not isinstance(payload, Mapping):
        raise ValueError("analysis.json not found; run analyze first")
    return dict(payload)