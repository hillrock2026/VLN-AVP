"""Phase A: ingest real archived CARLA parking episodes into trajectories.

The loader is intentionally read-only. It accepts the archive layouts that
already exist in this repository:

* ``<episode>/entry/result.json`` plus
  ``<episode>/entry/kernel_bridge_transactions.jsonl`` (production stage
  archive);
* ``<episode>/result.json`` / ``<episode>/episode.json`` (run-level outcome);
* ``<episode>/approach|alignment|refinement/result.json`` (execution summary).

Only fields that exist in an archive are copied. A missing pose, clearance or
outcome stays ``None``; nothing is interpolated or invented. Identical entry
trajectories are stored once under a content-addressed path and referenced by
every replay-equivalent episode.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable, Mapping, Optional

from .schema import (
    SCHEMA_INGEST_INDEX,
    SCHEMA_TRAJECTORY_EPISODE,
    as_float,
    as_int,
    canonical_json,
    heading_vector_deg,
    is_relative_to,
    read_json,
    round_optional,
    sha256_file,
    slug,
    utc_now,
    wrap_deg,
    write_json_atomic,
)

TRAJECTORY_SCHEMA = "vln.learning.entry_trajectory.v1"
STAGE_NAMES = ("approach", "alignment", "entry", "refinement")

_APPROACH_PHASES = {None, "", "ROUTE_FOLLOW", "APPROACH", "FORWARD_TO_STAGING"}
_STAGING_PHASES = {"REVERSE_ALIGN", "FORWARD_TO_STAGING"}


@dataclass(frozen=True)
class StageArchive:
    stage: str
    stage_dir: Path
    result_path: Path
    episode_root: Path
    transactions_path: Optional[Path]


@dataclass
class IngestedEpisode:
    record: dict
    entry_samples: tuple[dict, ...]
    trajectories: dict[str, tuple[dict, ...]]


def _first_mapping(*values: Any) -> Optional[Mapping[str, Any]]:
    for value in values:
        if isinstance(value, Mapping):
            return value
    return None


def _load_config(value: Any, *, repo_root: Path, episode_root: Path) -> Optional[Mapping[str, Any]]:
    if isinstance(value, Mapping):
        return dict(value)
    if not isinstance(value, str) or not value.strip():
        return None
    path = Path(value)
    candidates = [path] if path.is_absolute() else [repo_root / path, episode_root / path]
    for candidate in candidates:
        if not candidate.is_file():
            continue
        payload = read_json(candidate)
        if isinstance(payload, Mapping):
            return dict(payload)
    return None


def _episode_root(stage_dir: Path) -> Path:
    for candidate in (stage_dir.parent, stage_dir.parent.parent):
        if (candidate / "result.json").is_file() or (candidate / "episode.json").is_file():
            return candidate
    return stage_dir.parent


def discover_stage_archives(evidence_root: Path) -> list[StageArchive]:
    root = Path(evidence_root).resolve()
    archives: list[StageArchive] = []
    for stage_dir in sorted(root.rglob("entry")):
        if not stage_dir.is_dir():
            continue
        result_path = stage_dir / "result.json"
        if not result_path.is_file():
            continue
        transactions = stage_dir / "kernel_bridge_transactions.jsonl"
        archives.append(
            StageArchive(
                stage="entry",
                stage_dir=stage_dir,
                result_path=result_path,
                episode_root=_episode_root(stage_dir),
                transactions_path=transactions if transactions.is_file() else None,
            )
        )
    return archives


def _read_transactions(path: Optional[Path]) -> list[Mapping[str, Any]]:
    if path is None or not path.is_file():
        return []
    rows: list[Mapping[str, Any]] = []
    try:
        with path.open("r", encoding="utf-8") as handle:
            for line in handle:
                line = line.strip()
                if not line:
                    continue
                try:
                    payload = json.loads(line)
                except json.JSONDecodeError:
                    continue
                if isinstance(payload, Mapping):
                    rows.append(payload)
    except OSError:
        return []
    return rows


def _command_payload(value: Any) -> Optional[dict]:
    if not isinstance(value, Mapping):
        return None
    payload = {
        "throttle": round_optional(value.get("throttle"), 5),
        "brake": round_optional(value.get("brake"), 5),
        "steer": round_optional(value.get("steer"), 5),
        "reverse": value.get("reverse") if isinstance(value.get("reverse"), bool) else None,
        "done": value.get("done") if isinstance(value.get("done"), bool) else None,
        "done_reason": value.get("done_reason") if isinstance(value.get("done_reason"), str) else None,
    }
    if all(item is None for item in payload.values()):
        return None
    return payload


def _heading_of(record: Mapping[str, Any]) -> Optional[float]:
    return as_float(record.get("yaw_deg", record.get("yaw")))


def _direction_from_tx(
    records: list[Mapping[str, Any]],
) -> int:
    for record in records:
        command = record.get("command")
        if isinstance(command, Mapping) and isinstance(command.get("reverse"), bool):
            return -1 if command["reverse"] else 1
    if len(records) < 2:
        return 0
    first, last = records[0], records[-1]
    x0, y0 = as_float(first.get("x")), as_float(first.get("y"))
    x1, y1 = as_float(last.get("x")), as_float(last.get("y"))
    if None in (x0, y0, x1, y1):
        return 0
    dx, dy = x1 - x0, y1 - y0
    norm = math.hypot(dx, dy)
    if norm < 1e-6:
        return 0
    yaws = [value for value in (_heading_of(item) for item in records) if value is not None]
    if not yaws:
        return 0
    hx, hy = heading_vector_deg(sum(yaws) / len(yaws))
    return 1 if (dx * hx + dy * hy) / norm >= -0.2 else -1


def _normalize_sample(record: Mapping[str, Any]) -> dict:
    command = _command_payload(record.get("command"))
    return {
        "t": round_optional(record.get("t"), 6),
        "x": round_optional(record.get("x"), 6),
        "y": round_optional(record.get("y"), 6),
        "z": round_optional(record.get("z"), 6),
        "yaw_deg": round_optional(_heading_of(record), 6),
        "speed_mps": round_optional(record.get("speed"), 6),
        "steer": round_optional(
            (command or {}).get("steer", record.get("steer")), 6
        ),
        "command": command,
        "cross_track_m": round_optional(record.get("cross_track_m"), 6),
        "boundary_clearance_m": round_optional(record.get("boundary_clearance_m"), 6),
        "obstacle_clearance_m": round_optional(record.get("obstacle_clearance_m"), 6),
        "distance_to_slot_m": round_optional(record.get("distance_to_slot_m"), 6),
        "route_s": round_optional(record.get("route_s"), 6),
        "travelled_m": round_optional(record.get("travelled_m"), 6),
        "heading_error_deg": round_optional(record.get("heading_error_deg"), 6),
        "bay_penetration_m": round_optional(record.get("bay_penetration_m"), 6),
        "footprint_inside_bay": (
            record.get("footprint_inside_bay")
            if isinstance(record.get("footprint_inside_bay"), bool)
            else None
        ),
        "safety_min_hit_m": round_optional(record.get("safety_min_hit_m"), 6),
    }


def _stage_trajectory(
    transactions: list[Mapping[str, Any]],
) -> tuple[tuple[dict, ...], list[str], list[int]]:
    samples: list[dict] = []
    phases: list[str] = []
    transaction_indices: list[int] = []
    for index, transaction in enumerate(transactions):
        vehicle = transaction.get("vehicle")
        if not isinstance(vehicle, Mapping):
            continue
        records = [item for item in (vehicle.get("records") or []) if isinstance(item, Mapping)]
        records = [item for item in records if as_float(item.get("x")) is not None]
        if not records:
            continue
        phase = vehicle.get("phase")
        phase_name = str(phase) if isinstance(phase, str) and phase.strip() else "ROUTE_FOLLOW"
        direction = _direction_from_tx(records)
        segment_index = as_int(vehicle.get("segment_index"))
        for record in records:
            sample = _normalize_sample(record)
            sample.update(
                {
                    "phase": phase_name,
                    "transaction_index": index,
                    "segment_index": segment_index,
                    "motion_sign": direction,
                }
            )
            samples.append(sample)
        phases.append(phase_name)
        transaction_indices.append(index)
    return tuple(samples), phases, transaction_indices


def _trajectory_fingerprint(samples: Iterable[Mapping[str, Any]]) -> str:
    compact = [
        [
            item.get("phase"),
            item.get("transaction_index"),
            round(float(item["x"]), 2),
            round(float(item["y"]), 2),
            round(float(item["yaw_deg"]), 1) if item.get("yaw_deg") is not None else None,
            round(float(item["speed_mps"]), 2) if item.get("speed_mps") is not None else None,
        ]
        for item in samples
        if item.get("x") is not None and item.get("y") is not None
    ]
    return hashlib.sha256(canonical_json(compact).encode("utf-8")).hexdigest()[:24]


def _polygon_geometry(
    polygon: Any,
    *,
    target_pose: Mapping[str, Any],
    start_pose: Optional[Mapping[str, Any]],
) -> Optional[dict]:
    if not isinstance(polygon, list) or len(polygon) < 3:
        return None
    points: list[tuple[float, float]] = []
    for item in polygon:
        if isinstance(item, (list, tuple)) and len(item) >= 2:
            x, y = as_float(item[0]), as_float(item[1])
            if x is not None and y is not None:
                points.append((x, y))
    if len(points) < 3:
        return None
    heading = as_float(target_pose.get("heading_deg", target_pose.get("yaw_deg")))
    target_x = as_float(target_pose.get("x", target_pose.get("x_m")))
    target_y = as_float(target_pose.get("y", target_pose.get("y_m")))
    if heading is None or target_x is None or target_y is None:
        return None
    hx, hy = heading_vector_deg(heading)
    lx, ly = -hy, hx
    along = [px * hx + py * hy for px, py in points]
    lateral = [px * lx + py * ly for px, py in points]
    depth = max(along) - min(along)
    width = max(lateral) - min(lateral)
    if depth <= 0 or width <= 0:
        return None
    target_along = target_x * hx + target_y * hy
    start_along = None
    if start_pose is not None:
        start_x = as_float(start_pose.get("x"))
        start_y = as_float(start_pose.get("y"))
        if start_x is not None and start_y is not None:
            start_along = start_x * hx + start_y * hy
    mouth_along = min(along)
    if start_along is not None and abs(start_along - max(along)) < abs(start_along - min(along)):
        mouth_along = max(along)
    mouth_points = [
        point for point, value in zip(points, along) if abs(value - mouth_along) <= max(0.05, depth * 0.02)
    ]
    if mouth_points:
        mouth_center = (
            sum(point[0] for point in mouth_points) / len(mouth_points),
            sum(point[1] for point in mouth_points) / len(mouth_points),
        )
    else:
        mouth_center = (
            sum(px for px, _ in points) / len(points),
            sum(py for _, py in points) / len(points),
        )
    center = (
        sum(px for px, _ in points) / len(points),
        sum(py for _, py in points) / len(points),
    )
    entry_depth = abs(target_along - mouth_along)
    staging_lateral = None
    if start_pose is not None:
        start_x = as_float(start_pose.get("x"))
        start_y = as_float(start_pose.get("y"))
        if start_x is not None and start_y is not None:
            staging_lateral = abs(
                (start_x * lx + start_y * ly)
                - (center[0] * lx + center[1] * ly)
            )
    return {
        "center_xy_m": [round(center[0], 6), round(center[1], 6)],
        "heading_deg": round(heading, 6),
        "longitudinal_axis": [round(hx, 6), round(hy, 6)],
        "lateral_axis": [round(lx, 6), round(ly, 6)],
        "width_m": round(width, 6),
        "depth_m": round(depth, 6),
        "mouth_center_xy_m": [round(mouth_center[0], 6), round(mouth_center[1], 6)],
        "entry_depth_m": round(entry_depth, 6),
        "entry_depth_fraction": round(entry_depth / depth, 6),
        "staging_lateral_offset_m": (
            None if staging_lateral is None else round(staging_lateral, 6)
        ),
        "polygon": [[round(px, 6), round(py, 6)] for px, py in points],
    }


def _vehicle_profile(value: Any) -> Optional[dict]:
    if not isinstance(value, Mapping):
        return None
    footprint = value.get("footprint_config") if isinstance(value.get("footprint_config"), Mapping) else {}
    half_extent = value.get("half_extent") if isinstance(value.get("half_extent"), Mapping) else {}
    half_length = as_float(footprint.get("half_length_m", half_extent.get("x")))
    half_width = as_float(footprint.get("half_width_m", half_extent.get("y")))
    length = as_float(footprint.get("length_m"))
    width = as_float(footprint.get("width_m"))
    if length is None and half_length is not None:
        length = half_length * 2.0
    if width is None and half_width is not None:
        width = half_width * 2.0
    if half_length is None or half_width is None:
        return None
    return {
        "type_id": value.get("type_id") if isinstance(value.get("type_id"), str) else None,
        "half_length_m": round(half_length, 6),
        "half_width_m": round(half_width, 6),
        "length_m": round(length, 6) if length is not None else None,
        "width_m": round(width, 6) if width is not None else None,
        "front_margin_m": round_optional(footprint.get("front_margin_m"), 6),
    }


def _pose(value: Any) -> Optional[dict]:
    if not isinstance(value, Mapping):
        return None
    x = as_float(value.get("x"))
    y = as_float(value.get("y"))
    yaw = as_float(
        value.get("yaw_deg", value.get("heading_deg", value.get("yaw")))
    )
    if x is None or y is None:
        return None
    return {
        "x": round(x, 6),
        "y": round(y, 6),
        "z": round_optional(value.get("z"), 6),
        "yaw_deg": None if yaw is None else round(yaw, 6),
    }


def _final_measurement(value: Any) -> Optional[dict]:
    if not isinstance(value, Mapping):
        return None
    keys = (
        "x",
        "y",
        "yaw_deg",
        "distance_to_target_m",
        "distance_to_center_m",
        "heading_error_deg",
        "lateral_error_m",
        "longitudinal_error_m",
        "boundary_clearance_m",
        "obstacle_clearance_m",
        "footprint_inside_bay",
        "speed_mps",
        "stopped",
    )
    payload = {}
    for key in keys:
        if key in value:
            raw = value[key]
            payload[key] = raw if isinstance(raw, bool) else round_optional(raw, 6)
    return payload or None


def _outcome(
    *,
    entry_result: Mapping[str, Any],
    run_result: Optional[Mapping[str, Any]],
    run_episode: Optional[Mapping[str, Any]],
) -> dict:
    collisions = entry_result.get("collision_events")
    entry_verification = entry_result.get("final_verification")
    entry_verification = (
        entry_verification if isinstance(entry_verification, Mapping) else None
    )
    run_verification = None
    if run_episode is not None:
        candidate = run_episode.get("final_verification")
        run_verification = candidate if isinstance(candidate, Mapping) else None
    if run_verification is None and run_result is not None:
        candidate = run_result.get("final")
        run_verification = candidate if isinstance(candidate, Mapping) else None
    completion = None
    if run_episode is not None:
        candidate = run_episode.get("completion_gate")
        completion = candidate if isinstance(candidate, Mapping) else None
    if completion is None and run_result is not None:
        candidate = run_result.get("final", {}).get("completion_gate") if isinstance(run_result.get("final"), Mapping) else None
        completion = candidate if isinstance(candidate, Mapping) else None
    return {
        "entry_status": entry_result.get("status"),
        "entry_decision": entry_result.get("decision"),
        "entry_completed": (
            entry_result.get("entry_completed")
            if isinstance(entry_result.get("entry_completed"), bool)
            else None
        ),
        "entry_stop_reason": entry_result.get("stop_reason"),
        "collision_event_count": len(collisions) if isinstance(collisions, list) else None,
        "run_status": None if run_result is None else run_result.get("status"),
        "run_task_outcome": None if run_result is None else run_result.get("task_outcome"),
        "parking_completed": (
            bool(run_result.get("parking_completed"))
            if run_result is not None and isinstance(run_result.get("parking_completed"), bool)
            else None
        ),
        "entry_final_verification_decision": (
            entry_verification.get("decision")
            if entry_verification is not None
            else None
        ),
        "run_final_verification_decision": (
            run_verification.get("decision") if run_verification is not None else None
        ),
        "completion_gate_decision": (
            completion.get("decision") if completion is not None else None
        ),
        "final_measurement": _final_measurement(entry_result.get("final_measurement")),
    }


def _stage_summary(stage_dir: Path) -> Optional[dict]:
    result_path = stage_dir / "result.json"
    if not result_path.is_file():
        return None
    payload = read_json(result_path)
    if not isinstance(payload, Mapping):
        return None
    transactions = stage_dir / "kernel_bridge_transactions.jsonl"
    transaction_count = 0
    sample_count = 0
    if transactions.is_file():
        for transaction in _read_transactions(transactions):
            vehicle = transaction.get("vehicle")
            if not isinstance(vehicle, Mapping):
                continue
            transaction_count += 1
            records = vehicle.get("records")
            if isinstance(records, list):
                sample_count += len(records)
    return {
        "stage": stage_dir.name,
        "result_ref": str(result_path),
        "status": payload.get("status"),
        "decision": payload.get("decision"),
        "kernel_executions": payload.get("kernel_executions"),
        "transactions": transaction_count,
        "samples": sample_count,
    }


def _training_assets(episode_root: Path, repo_root: Path) -> dict:
    stage_dirs = {}
    image_count = 0
    for name in (*STAGE_NAMES, "target_binding", "target_verification", "goal_understanding", "graph", "final"):
        directory = episode_root / name
        if not directory.is_dir():
            continue
        if is_relative_to(directory, repo_root):
            ref = directory.resolve().relative_to(repo_root).as_posix()
        else:
            ref = str(directory.resolve())
        stage_dirs[name] = ref
        try:
            image_count += sum(
                1
                for path in directory.rglob("*")
                if path.is_file() and path.suffix.lower() in {".png", ".jpg", ".jpeg"}
            )
        except OSError:
            pass
    raw_refs = []
    candidates = (
        "target_binding/binding_round.json",
        "target_binding/binding_attempts.json",
        "target_binding/all_evidence.json",
        "target_verification/verification.json",
        "goal_understanding/result.json",
        "entry/result.json",
        "final/final_verification_result.json",
        "final/completion_gate_decision.json",
    )
    for relative in candidates:
        path = episode_root / relative
        if path.is_file():
            raw_refs.append(
                path.resolve().relative_to(repo_root).as_posix()
                if is_relative_to(path, repo_root)
                else str(path.resolve())
            )
    return {
        "stage_asset_dirs": stage_dirs,
        "observation_image_count": image_count,
        "raw_model_output_refs": raw_refs,
        "copy_policy": "referenced_in_place_not_copied",
        "note": (
            "Original camera observations and raw model outputs stay in the "
            "evidence archive; this record links to them for future SFT/LoRA "
            "dataset construction and error analysis."
        ),
    }


def _scene_group(
    *,
    scenario_id: Optional[str],
    target_id: Optional[str],
    geometry: Optional[Mapping[str, Any]],
    start_node: Optional[str],
) -> str:
    width = None if geometry is None else geometry.get("width_m")
    depth = None if geometry is None else geometry.get("depth_m")
    heading = None if geometry is None else geometry.get("heading_deg")
    geometry_key = (
        f"w={width:.2f}|d={depth:.2f}|h={heading:.1f}"
        if width is not None and depth is not None and heading is not None
        else "geometry=unknown"
    )
    identity = scenario_id or target_id or "scene=unknown"
    return f"{identity}|{geometry_key}|start={start_node or 'unknown'}"


def load_episode(archive: StageArchive, *, repo_root: Path, evidence_root: Path) -> IngestedEpisode:
    repo_root = Path(repo_root).resolve()
    evidence_root = Path(evidence_root).resolve()
    entry_result = read_json(archive.result_path, default={})
    if not isinstance(entry_result, Mapping):
        entry_result = {}
    run_result = read_json(archive.episode_root / "result.json", default=None)
    run_result = run_result if isinstance(run_result, Mapping) else None
    run_episode = read_json(archive.episode_root / "episode.json", default=None)
    run_episode = run_episode if isinstance(run_episode, Mapping) else None

    meta = {}
    if run_episode is not None and isinstance(run_episode.get("meta"), Mapping):
        meta = dict(run_episode["meta"])
    episode_meta = {}
    if run_episode is not None and isinstance(run_episode.get("scenario"), Mapping):
        episode_meta = dict(run_episode["scenario"])

    binding = entry_result.get("binding") if isinstance(entry_result.get("binding"), Mapping) else {}
    route = entry_result.get("route") if isinstance(entry_result.get("route"), Mapping) else {}
    target_pose = route.get("target_pose") if isinstance(route.get("target_pose"), Mapping) else {}
    start_pose_raw = route.get("start_pose") if isinstance(route.get("start_pose"), Mapping) else None
    if start_pose_raw is None:
        start_pose_raw = entry_result.get("initial_state")
    start_pose = _pose(start_pose_raw)
    initial_state_raw = entry_result.get("initial_state")
    if isinstance(initial_state_raw, Mapping) and start_pose is not None:
        if start_pose.get("z") is None:
            start_pose["z"] = round_optional(initial_state_raw.get("z"), 6)
    target_pose_clean = _pose(target_pose)
    geometry = _polygon_geometry(
        route.get("bay_polygon"),
        target_pose=target_pose,
        start_pose=start_pose_raw,
    )
    vehicle = _vehicle_profile(
        entry_result.get("vehicle")
        or route.get("vehicle")
        or (run_result or {}).get("vehicle")
        or ((run_result or {}).get("vehicle_profile") if isinstance((run_result or {}).get("vehicle_profile"), Mapping) else None)
    )

    scenario_config = _load_config(
        (run_result or {}).get("scenario_config"),
        repo_root=repo_root,
        episode_root=archive.episode_root,
    )
    if scenario_config is None:
        scenario_config = _load_config(
            (run_episode or {}).get("scenario", {}).get("scenario_config")
            if isinstance((run_episode or {}).get("scenario"), Mapping)
            else None,
            repo_root=repo_root,
            episode_root=archive.episode_root,
        )
    scenario_config = scenario_config or {}

    scenario_id = (
        (run_result or {}).get("scenario_id")
        or meta.get("scenario_id")
        or scenario_config.get("scenario_id")
    )
    if not scenario_id and run_episode is not None:
        scenario_id = run_episode.get("scene_id")
    instruction = (
        (run_result or {}).get("instruction")
        or meta.get("instruction")
        or scenario_config.get("instruction")
    )
    task_id = (run_result or {}).get("task_id") or meta.get("task_id")
    target_id = (
        binding.get("bay_id")
        or meta.get("target_bay")
        or scenario_config.get("target_bay")
    )
    target_slot = (
        binding.get("slot_node_id")
        or meta.get("target_slot_node")
        or scenario_config.get("target_slot_node")
    )
    start_node = (
        scenario_config.get("start_node")
        or episode_meta.get("start_node")
        or meta.get("start_node")
    )
    map_name = meta.get("map") or scenario_config.get("map") or "UndergroundCarPark"

    initial_heading_offset = None
    if start_pose is not None and target_pose_clean is not None:
        if start_pose.get("yaw_deg") is not None and target_pose_clean.get("yaw_deg") is not None:
            initial_heading_offset = round(
                wrap_deg(float(start_pose["yaw_deg"]) - float(target_pose_clean["yaw_deg"])), 6
            )

    transactions = _read_transactions(archive.transactions_path)
    entry_samples, phases, transaction_indices = _stage_trajectory(transactions)
    fingerprint = _trajectory_fingerprint(entry_samples) if entry_samples else None

    stage_summaries = []
    other_trajectories: dict[str, tuple[dict, ...]] = {}
    for name in STAGE_NAMES:
        summary = _stage_summary(archive.episode_root / name)
        if summary is not None:
            stage_summaries.append(summary)
        if name == "entry":
            continue
        other_transactions = _read_transactions(
            archive.episode_root / name / "kernel_bridge_transactions.jsonl"
        )
        if other_transactions:
            samples, _, _ = _stage_trajectory(other_transactions)
            if samples:
                other_trajectories[name] = samples

    relative = None
    if is_relative_to(archive.episode_root, repo_root):
        relative = archive.episode_root.resolve().relative_to(repo_root).as_posix()
    episode_id_seed = relative or str(archive.episode_root.resolve())
    episode_id = (
        slug(episode_id_seed, limit=64)
        + "-"
        + hashlib.sha256(episode_id_seed.encode("utf-8")).hexdigest()[:8]
    )
    if not entry_samples:
        episode_id = f"{episode_id}-no-trajectory"

    limitations = []
    if geometry is None:
        limitations.append("bay_polygon_or_target_pose_missing")
    if vehicle is None:
        limitations.append("vehicle_footprint_missing")
    if start_pose is None:
        limitations.append("start_pose_missing")
    if not entry_samples:
        limitations.append("no_entry_trajectory_records")
    if run_result is None:
        limitations.append("run_level_result_missing")
    if run_episode is None:
        limitations.append("episode_json_missing")

    record = {
        "schema": SCHEMA_TRAJECTORY_EPISODE,
        "episode_id": episode_id,
        "ingested_at_utc": utc_now(),
        "source": {
            "episode_root": relative or str(archive.episode_root.resolve()),
            "entry_result": (
                archive.result_path.resolve().relative_to(repo_root).as_posix()
                if is_relative_to(archive.result_path, repo_root)
                else str(archive.result_path.resolve())
            ),
            "entry_transactions": (
                archive.transactions_path.resolve().relative_to(repo_root).as_posix()
                if archive.transactions_path is not None
                and is_relative_to(archive.transactions_path, repo_root)
                else (None if archive.transactions_path is None else str(archive.transactions_path.resolve()))
            ),
            "entry_result_sha256": sha256_file(archive.result_path),
            "entry_transactions_sha256": (
                sha256_file(archive.transactions_path)
                if archive.transactions_path is not None
                else None
            ),
        },
        "environment": {
            "map": map_name,
            "scenario_id": scenario_id,
            "scene_group": _scene_group(
                scenario_id=str(scenario_id) if scenario_id else None,
                target_id=str(target_id) if target_id else None,
                geometry=geometry,
                start_node=str(start_node) if start_node else None,
            ),
            "start_node": start_node,
            "start_pose": start_pose,
            "target": {
                "identity": target_id,
                "slot_node_id": target_slot,
                "pose": target_pose_clean,
                "geometry": geometry,
                "geometry_status": route.get("geometry_status"),
                "route_source": route.get("source"),
            },
            "vehicle": vehicle,
            "parked_obstacle": (
                (run_result or {}).get("parked_obstacle")
                if isinstance((run_result or {}).get("parked_obstacle"), Mapping)
                else None
            ),
            "initial_heading_offset_deg": initial_heading_offset,
        },
        "task": {
            "task_id": task_id,
            "instruction": instruction,
            "scenario_config_id": scenario_config.get("scenario_id"),
            "start_node": start_node,
            "target_identity": target_id,
        },
        "planning": {
            "route_segments": route.get("segments"),
            "route_tolerances": route.get("tolerances"),
            "budget": entry_result.get("budget"),
            "terminal_correction_policy": entry_result.get("terminal_correction_policy"),
            "selected_skills": (
                run_episode.get("selected_skills")
                if run_episode is not None and isinstance(run_episode.get("selected_skills"), Mapping)
                else ((run_result or {}).get("composition") if isinstance((run_result or {}).get("composition"), Mapping) else None)
            ),
            "graph_id": (
                run_episode.get("graph_id") if run_episode is not None else None
            ) or ((run_result or {}).get("graph_id")),
            "validation_execution_ready": (
                (run_episode or {}).get("validation", {}).get("execution_ready")
                if isinstance((run_episode or {}).get("validation"), Mapping)
                else None
            ),
        },
        "execution": {
            "stages": stage_summaries,
            "entry_transaction_count": len(transactions),
            "entry_declared_phases": phases,
            "entry_transaction_indices": transaction_indices,
            "entry_sample_count": len(entry_samples),
            "entry_trajectory_ref": (
                f"trajectories/entry/{fingerprint}.json" if fingerprint else None
            ),
            "entry_trajectory_fingerprint": fingerprint,
            "other_stage_trajectory_refs": {
                name: f"trajectories/{name}/{_trajectory_fingerprint(samples)}.json"
                for name, samples in other_trajectories.items()
            },
            "kernel_executions": entry_result.get("kernel_executions"),
            "kernel_authorization_count": (
                len((run_result or {}).get("kernel_authorizations") or [])
                if isinstance((run_result or {}).get("kernel_authorizations"), list)
                else None
            ),
        },
        "outcome": _outcome(
            entry_result=entry_result,
            run_result=run_result,
            run_episode=run_episode,
        ),
        "training_assets": _training_assets(archive.episode_root, repo_root),
        "limitations": limitations,
    }
    return IngestedEpisode(
        record=record,
        entry_samples=entry_samples,
        trajectories=other_trajectories,
    )


def ingest_evidence(
    evidence_root: str | Path,
    output_dir: str | Path,
    *,
    repo_root: str | Path | None = None,
) -> dict:
    evidence_root = Path(evidence_root).resolve()
    output_dir = Path(output_dir).resolve()
    repo_root = (
        Path(repo_root).resolve()
        if repo_root is not None
        else Path(__file__).resolve().parents[4]
    )
    archives = discover_stage_archives(evidence_root)
    index_rows: list[dict] = []
    unique_fingerprints: dict[str, int] = {}
    unique_other: dict[str, dict[str, int]] = {}
    for archive in archives:
        ingested = load_episode(archive, repo_root=repo_root, evidence_root=evidence_root)
        record = ingested.record
        episode_path = output_dir / "episodes" / f"{record['episode_id']}.json"
        write_json_atomic(episode_path, record)
        fingerprint = record["execution"]["entry_trajectory_fingerprint"]
        if fingerprint and ingested.entry_samples:
            trajectory_path = output_dir / "trajectories" / "entry" / f"{fingerprint}.json"
            if not trajectory_path.exists():
                write_json_atomic(
                    trajectory_path,
                    {
                        "schema": TRAJECTORY_SCHEMA,
                        "stage": "entry",
                        "fingerprint": fingerprint,
                        "sample_count": len(ingested.entry_samples),
                        "samples": list(ingested.entry_samples),
                    },
                )
            unique_fingerprints[fingerprint] = unique_fingerprints.get(fingerprint, 0) + 1
        for name, samples in ingested.trajectories.items():
            other_fp = _trajectory_fingerprint(samples)
            if not other_fp:
                continue
            other_path = output_dir / "trajectories" / name / f"{other_fp}.json"
            if not other_path.exists():
                write_json_atomic(
                    other_path,
                    {
                        "schema": TRAJECTORY_SCHEMA,
                        "stage": name,
                        "fingerprint": other_fp,
                        "sample_count": len(samples),
                        "samples": list(samples),
                    },
                )
            unique_other.setdefault(name, {})
            unique_other[name][other_fp] = unique_other[name].get(other_fp, 0) + 1
        index_rows.append(
            {
                "episode_id": record["episode_id"],
                "source_dir": record["source"]["episode_root"],
                "scene_group": record["environment"]["scene_group"],
                "target_identity": record["environment"]["target"]["identity"],
                "entry_status": record["outcome"]["entry_status"],
                "entry_decision": record["outcome"]["entry_decision"],
                "entry_trajectory_fingerprint": fingerprint,
                "entry_trajectory_ref": record["execution"]["entry_trajectory_ref"],
                "entry_sample_count": record["execution"]["entry_sample_count"],
                "observation_image_count": record["training_assets"]["observation_image_count"],
                "raw_model_output_ref_count": len(
                    record["training_assets"]["raw_model_output_refs"]
                ),
                "episode_ref": f"episodes/{record['episode_id']}.json",
                "limitations": record["limitations"],
            }
        )
    index = {
        "schema": SCHEMA_INGEST_INDEX,
        "created_at_utc": utc_now(),
        "evidence_root": str(evidence_root),
        "repo_root": str(repo_root),
        "episode_count": len(index_rows),
        "with_entry_trajectory": sum(
            1 for row in index_rows if row["entry_trajectory_fingerprint"]
        ),
        "unique_entry_fingerprints": len(unique_fingerprints),
        "duplicate_entry_episodes": sum(
            count - 1 for count in unique_fingerprints.values()
        ),
        "other_unique_trajectories": {
            name: len(values) for name, values in unique_other.items()
        },
        "episodes": index_rows,
    }
    write_json_atomic(output_dir / "index.json", index)
    return index


def load_episode_record(path: str | Path) -> dict:
    payload = read_json(path)
    if not isinstance(payload, dict) or payload.get("schema") != SCHEMA_TRAJECTORY_EPISODE:
        raise ValueError(f"not a trajectory episode record: {path}")
    return payload


def load_entry_samples(episode: Mapping[str, Any], output_dir: str | Path) -> tuple[dict, ...]:
    ref = (episode.get("execution") or {}).get("entry_trajectory_ref")
    if not ref:
        return ()
    payload = read_json(Path(output_dir) / str(ref))
    if not isinstance(payload, Mapping):
        return ()
    samples = payload.get("samples")
    return tuple(item for item in (samples or []) if isinstance(item, Mapping))