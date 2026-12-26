"""CAP-LEARN-02-04-01: deterministic behavior feature extraction.

The input is the canonical multi-behavior dataset produced by CAP-LEARN-02-03
(``index.json`` + ``episodes/<id>.json`` + ``trajectories/behaviors/...``).
Nothing here re-parses production archives, starts CARLA, opens a Kernel
session or calls a model.

Design rules this module enforces:

* A missing measurement stays ``None``. It is never replaced by ``0`` and no
  value is interpolated from other samples.
* Per-sample control statistics and segment-level ``control_inputs`` are kept
  in separate buckets. The segment summary is never presented as a per-sample
  time series.
* Geometry is computed only over the longest contiguous run of samples that
  carries a real ``x``/``y``; gaps are counted, never stitched across.
* Feature extraction is pure and deterministic: the same canonical files
  produce the same ``feature_id`` and the same numeric values.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any, Iterable, Mapping, Optional

from .ingest import BEHAVIOR_REOBSERVATION, BEHAVIOR_TYPES, BEHAVIOR_UNKNOWN
from .schema import (
    SCHEMA_CANONICAL_EPISODE,
    SCHEMA_CANONICAL_INDEX,
    as_float,
    read_json,
    round_optional,
    sha256_payload,
    wrap_deg,
)

FEATURE_SCHEMA = "vln.learning.behavior_feature.v1"
FEATURE_COLLECTION_SCHEMA = "vln.learning.behavior_feature_collection.v1"
TRAJECTORY_INPUT_SCHEMA = "vln.learning.behavior_trajectory.v1"

MOTION_CLASS_MOTION = "MOTION"
MOTION_CLASS_NON_MOTION = "NON_MOTION"
MOTION_CLASS_OBSERVATION = "OBSERVATION"

OUTCOME_SUCCESS = "SUCCESS"
OUTCOME_PARTIAL = "PARTIAL"
OUTCOME_FAILED = "FAILED"
OUTCOME_SAFE_STOP = "SAFE_STOP"
OUTCOME_BLOCKED = "BLOCKED"
OUTCOME_UNKNOWN = "UNKNOWN"
OUTCOME_FAMILIES = (
    OUTCOME_SUCCESS,
    OUTCOME_PARTIAL,
    OUTCOME_FAILED,
    OUTCOME_SAFE_STOP,
    OUTCOME_BLOCKED,
    OUTCOME_UNKNOWN,
)

_OUTCOME_MAP = {
    "SUCCEEDED": OUTCOME_SUCCESS,
    "SUCCESS": OUTCOME_SUCCESS,
    "OK": OUTCOME_SUCCESS,
    "SUCCEEDED_SATISFIED_ZERO_MOTION": OUTCOME_SUCCESS,
    "SATISFIED_ZERO_MOTION": OUTCOME_SUCCESS,
    "PARTIAL": OUTCOME_PARTIAL,
    "FAILED": OUTCOME_FAILED,
    "FAILURE": OUTCOME_FAILED,
    "SAFE_STOP": OUTCOME_SAFE_STOP,
    "BLOCKED": OUTCOME_BLOCKED,
}

_MOTION_EPS_M = 1e-3
_SAFETY_TOKENS = (OUTCOME_SAFE_STOP, OUTCOME_BLOCKED, "EVIDENCE_CONFLICT")


class CanonicalDataError(ValueError):
    """Canonical input is unreadable, empty or violates its declared schema."""


def outcome_family(raw: Any) -> str:
    if raw is None:
        return OUTCOME_UNKNOWN
    return _OUTCOME_MAP.get(str(raw).strip().upper(), OUTCOME_UNKNOWN)


def _stats(values: Iterable[Any]) -> Optional[dict]:
    series = [number for number in (as_float(value) for value in values) if number is not None]
    if not series:
        return None
    return {
        "count": len(series),
        "min": round(min(series), 6),
        "max": round(max(series), 6),
        "mean": round(sum(series) / len(series), 6),
    }


def _pose(value: Any) -> Optional[dict]:
    if not isinstance(value, Mapping):
        return None
    x = as_float(value.get("x"))
    y = as_float(value.get("y"))
    if x is None or y is None:
        return None
    return {
        "x": round(x, 6),
        "y": round(y, 6),
        "z": round_optional(value.get("z"), 6),
        "yaw_deg": round_optional(value.get("yaw_deg"), 6),
    }


def _runs(samples: list[Any]) -> list[list[dict]]:
    """Split ordered samples into contiguous runs of coordinate-bearing rows."""

    runs: list[list[dict]] = []
    current: list[dict] = []
    for sample in samples:
        x = as_float(sample.get("x")) if isinstance(sample, Mapping) else None
        y = as_float(sample.get("y")) if isinstance(sample, Mapping) else None
        if x is None or y is None:
            if current:
                runs.append(current)
                current = []
            continue
        current.append(
            {
                "x": x,
                "y": y,
                "yaw_deg": as_float(sample.get("yaw_deg")),
                "t": as_float(sample.get("t")),
                "speed_mps": as_float(sample.get("speed_mps")),
                "motion_sign": as_float(sample.get("motion_sign")),
            }
        )
    if current:
        runs.append(current)
    return runs


def _geometry(samples: list[Any], behavior: Mapping[str, Any]) -> dict:
    runs = _runs(samples)
    primary = max(runs, key=len) if runs else []
    path_length = None
    displacement = None
    straightness = None
    lateral_deviation = None
    lateral_ratio = None
    heading_change = None
    heading_excursion = None
    heading_source = None
    duration = None
    mean_speed = None
    max_speed = None
    reverse_fraction = None
    if len(primary) >= 2:
        path_length = 0.0
        for first, second in zip(primary, primary[1:]):
            path_length += ((second["x"] - first["x"]) ** 2 + (second["y"] - first["y"]) ** 2) ** 0.5
        displacement = (
            (primary[-1]["x"] - primary[0]["x"]) ** 2
            + (primary[-1]["y"] - primary[0]["y"]) ** 2
        ) ** 0.5
        if path_length > 1e-9:
            straightness = min(displacement / path_length, 1.0)
        if displacement > 0.1 and len(primary) >= 3:
            ax, ay = primary[0]["x"], primary[0]["y"]
            bx, by = primary[-1]["x"], primary[-1]["y"]
            length = displacement
            lateral_deviation = max(
                abs((bx - ax) * (ay - point["y"]) - (ax - point["x"]) * (by - ay)) / length
                for point in primary
            )
            lateral_ratio = min(lateral_deviation / max(path_length, 1e-9), 1.0)
    elif len(primary) == 1:
        path_length = 0.0
        displacement = 0.0

    yaws = [point["yaw_deg"] for point in primary if point["yaw_deg"] is not None]
    if len(yaws) >= 2:
        heading_change = wrap_deg(yaws[-1] - yaws[0])
        heading_excursion = max(abs(wrap_deg(yaw - yaws[0])) for yaw in yaws)
        heading_source = "samples"
    else:
        start_pose = _pose(behavior.get("start_pose"))
        end_pose = _pose(behavior.get("end_pose"))
        if (
            start_pose is not None
            and end_pose is not None
            and start_pose["yaw_deg"] is not None
            and end_pose["yaw_deg"] is not None
        ):
            heading_change = wrap_deg(end_pose["yaw_deg"] - start_pose["yaw_deg"])
            heading_source = "behavior_poses"

    times = [point["t"] for point in primary if point["t"] is not None]
    if len(times) >= 2:
        delta = times[-1] - times[0]
        if delta >= 0.0:
            duration = delta
    if duration is None:
        start_time = as_float(behavior.get("start_sim_time"))
        end_time = as_float(behavior.get("end_sim_time"))
        if start_time is not None and end_time is not None and end_time >= start_time:
            duration = end_time - start_time

    speeds = [point["speed_mps"] for point in primary if point["speed_mps"] is not None]
    if speeds:
        mean_speed = sum(speeds) / len(speeds)
        max_speed = max(speeds)
    signs = [point["motion_sign"] for point in primary if point["motion_sign"] is not None]
    directional = [sign for sign in signs if abs(sign) > 1e-9]
    if directional:
        reverse_fraction = sum(1 for sign in directional if sign < 0) / len(directional)

    return {
        "start_pose": _pose(behavior.get("start_pose")),
        "end_pose": _pose(behavior.get("end_pose")),
        "path_length_m": round_optional(path_length, 6),
        "displacement_m": round_optional(displacement, 6),
        "straightness": round_optional(straightness, 6),
        "heading_change_deg": round_optional(heading_change, 6),
        "heading_excursion_deg": round_optional(heading_excursion, 6),
        "heading_source": heading_source,
        "lateral_deviation_m": round_optional(lateral_deviation, 6),
        "lateral_deviation_ratio": round_optional(lateral_ratio, 6),
        "duration_s": round_optional(duration, 6),
        "mean_speed_mps": round_optional(mean_speed, 6),
        "max_speed_mps": round_optional(max_speed, 6),
        "reverse_fraction": round_optional(reverse_fraction, 6),
        "sample_count": len(samples),
        "coordinate_sample_count": sum(len(run) for run in runs),
        "primary_sample_count": len(primary),
        "coordinate_break_count": max(0, len(runs) - 1),
        "recorded_moved_m": round_optional(behavior.get("moved_m"), 6),
    }


def _control(samples: list[Any], behavior: Mapping[str, Any]) -> dict:
    throttle: list[float] = []
    brake: list[float] = []
    steer: list[float] = []
    command_rows = 0
    for sample in samples:
        if not isinstance(sample, Mapping):
            continue
        command = sample.get("command")
        if not isinstance(command, Mapping):
            command = None
        else:
            command_rows += 1
        throttle_value = as_float(command.get("throttle")) if command else None
        brake_value = as_float(command.get("brake")) if command else None
        steer_value = as_float(command.get("steer")) if command else None
        if steer_value is None:
            steer_value = as_float(sample.get("steer"))
        if throttle_value is not None:
            throttle.append(throttle_value)
        if brake_value is not None:
            brake.append(brake_value)
        if steer_value is not None:
            steer.append(steer_value)

    per_sample = {
        "available": bool(throttle or brake or steer),
        "sample_count": len(samples),
        "command_row_count": command_rows,
        "throttle": _stats(throttle),
        "brake": _stats(brake),
        "steer": _stats(steer),
        "source": "per_sample_rows",
    }

    segment_raw = behavior.get("control_inputs")
    segment_fields: dict[str, Any] = {"throttle": None, "brake": None, "steer": None, "speed_mps": None}
    if isinstance(segment_raw, Mapping):
        for name in segment_fields:
            value = segment_raw.get(name)
            if isinstance(value, Mapping):
                segment_fields[name] = {
                    "count": value.get("count"),
                    "min": round_optional(value.get("min"), 6),
                    "max": round_optional(value.get("max"), 6),
                    "mean": round_optional(value.get("mean"), 6),
                }
    segment = {
        "available": any(value is not None for value in segment_fields.values()),
        "source": "segment_summary",
        "fields": segment_fields,
    }
    notes: list[str] = []
    if per_sample["available"] and segment["available"]:
        notes.append("per_sample_and_segment_control_both_present")
    if not per_sample["available"] and segment["available"]:
        notes.append(
            "per_sample_control_unavailable; segment summary is not a time series"
        )
    if per_sample["available"] and segment["available"]:
        for name in ("throttle", "brake", "steer"):
            sample_stat = per_sample[name]
            segment_stat = segment_fields[name]
            if sample_stat is not None and segment_stat is not None:
                if sample_stat["count"] != segment_stat.get("count"):
                    notes.append(f"{name}_count_differs_between_sample_and_segment")
    return {"per_sample": per_sample, "segment": segment, "notes": notes}


def _clearance(samples: list[Any], name: str) -> dict:
    values = [
        as_float(sample.get(name))
        for sample in samples
        if isinstance(sample, Mapping) and as_float(sample.get(name)) is not None
    ]
    series = [value for value in values if value is not None]
    if not series:
        return {"available": False, "count": 0, "min": None, "max": None, "first": None, "last": None}
    return {
        "available": True,
        "count": len(series),
        "min": round(min(series), 6),
        "max": round(max(series), 6),
        "first": round(series[0], 6),
        "last": round(series[-1], 6),
    }


def _environment(samples: list[Any], behavior: Mapping[str, Any]) -> dict:
    fields = {
        name: _clearance(samples, name)
        for name in (
            "obstacle_clearance_m",
            "boundary_clearance_m",
            "safety_min_hit_m",
            "bay_penetration_m",
            "distance_to_slot_m",
            "heading_error_deg",
            "cross_track_m",
        )
    }
    footprint_true = 0
    footprint_false = 0
    for sample in samples:
        if not isinstance(sample, Mapping):
            continue
        value = sample.get("footprint_inside_bay")
        if value is True:
            footprint_true += 1
        elif value is False:
            footprint_false += 1
    fields["footprint_inside_bay"] = {
        "available": footprint_true + footprint_false > 0,
        "true_count": footprint_true,
        "false_count": footprint_false,
    }
    provenance = behavior.get("provenance")
    provenance = provenance if isinstance(provenance, Mapping) else {}
    feedback = behavior.get("kernel_feedback")
    feedback = feedback if isinstance(feedback, Mapping) else {}
    recorded_states = sorted(
        {
            str(value)
            for value in (
                provenance.get("node_state"),
                provenance.get("node_outcome"),
                feedback.get("status"),
            )
            if value is not None
        }
    )
    unknown = [name for name, entry in fields.items() if not entry.get("available")]
    return {
        "samples": fields,
        "recorded_safety_states": recorded_states,
        "recorded_outcome_reasons": sorted(
            {
                str(value)
                for value in (
                    provenance.get("node_failure_reason"),
                    behavior.get("outcome_reason"),
                )
                if value is not None
            }
        ),
        "unknown_fields": unknown,
        "evidence_present": len(unknown) < len(fields),
    }


def _evidence_conflicts(behavior: Mapping[str, Any], geometry: Mapping[str, Any], family: str) -> list[dict]:
    provenance = behavior.get("provenance")
    provenance = provenance if isinstance(provenance, Mapping) else {}
    feedback = behavior.get("kernel_feedback")
    feedback = feedback if isinstance(feedback, Mapping) else {}
    conflicts: list[dict] = []
    executed = behavior.get("executed")
    sample_count = geometry.get("sample_count")
    if executed is True and sample_count == 0:
        conflicts.append(
            {"code": "executed_without_motion_samples", "executed": True, "sample_count": 0}
        )
    node_outcome = provenance.get("node_outcome")
    if family == OUTCOME_SUCCESS and node_outcome in (OUTCOME_SAFE_STOP, OUTCOME_BLOCKED):
        conflicts.append(
            {
                "code": "outcome_success_but_node_not_success",
                "execution_outcome": behavior.get("execution_outcome"),
                "node_outcome": node_outcome,
            }
        )
    if family == OUTCOME_SUCCESS and feedback.get("status") in (OUTCOME_SAFE_STOP, OUTCOME_FAILED):
        conflicts.append(
            {
                "code": "outcome_success_but_kernel_not_success",
                "execution_outcome": behavior.get("execution_outcome"),
                "kernel_status": feedback.get("status"),
            }
        )
    moved = as_float(behavior.get("moved_m"))
    path_length = as_float(geometry.get("path_length_m"))
    if moved is not None and moved > _MOTION_EPS_M and path_length is not None and path_length < _MOTION_EPS_M:
        conflicts.append(
            {
                "code": "recorded_moved_but_zero_sample_path",
                "moved_m": round(moved, 6),
                "path_length_m": round(path_length, 6),
            }
        )
    return conflicts


def _motion_class(behavior_type: str, behavior: Mapping[str, Any], geometry: Mapping[str, Any]) -> str:
    if behavior_type == BEHAVIOR_REOBSERVATION:
        return MOTION_CLASS_OBSERVATION
    moved = as_float(behavior.get("moved_m"))
    path_length = as_float(geometry.get("path_length_m"))
    displacement = as_float(geometry.get("displacement_m"))
    if (
        (moved is not None and moved > _MOTION_EPS_M)
        or (path_length is not None and path_length > _MOTION_EPS_M)
        or (displacement is not None and displacement > _MOTION_EPS_M)
    ):
        return MOTION_CLASS_MOTION
    return MOTION_CLASS_NON_MOTION


def _normalize_behavior_type(value: Any) -> str:
    if isinstance(value, str) and value in BEHAVIOR_TYPES:
        return value
    return BEHAVIOR_UNKNOWN


def _episode_outcome(record: Mapping[str, Any]) -> dict:
    outcomes = record.get("outcomes")
    episode = outcomes.get("episode") if isinstance(outcomes, Mapping) else None
    if not isinstance(episode, Mapping):
        return {
            "run_status": None,
            "task_outcome": None,
            "parking_completed": None,
            "runner_terminal_state": None,
            "completion_gate_decision": None,
        }
    return {
        "run_status": episode.get("run_status"),
        "task_outcome": episode.get("task_outcome"),
        "parking_completed": episode.get("parking_completed"),
        "runner_terminal_state": episode.get("runner_terminal_state"),
        "completion_gate_decision": episode.get("completion_gate_decision"),
    }


def _transaction_key(episode_id: Optional[str], behavior: Mapping[str, Any]) -> Optional[str]:
    if episode_id is None:
        return None
    request_id = behavior.get("request_id")
    intent_id = behavior.get("intent_id")
    transaction_index = behavior.get("transaction_index")
    if request_id is not None:
        return f"{episode_id}:request:{request_id}"
    if intent_id is not None and transaction_index is not None:
        return f"{episode_id}:intent:{intent_id}:{transaction_index}"
    if transaction_index is not None:
        return f"{episode_id}:transaction:{transaction_index}"
    return None


def extract_behavior_features(
    episode_record: Mapping[str, Any],
    behavior: Mapping[str, Any],
    samples: list[Any],
    *,
    episode_ref: Optional[str],
    trajectory_content_sha256: Optional[str],
) -> dict:
    """Build one deterministic feature record from a canonical behavior."""

    identity = episode_record.get("identity")
    identity = identity if isinstance(identity, Mapping) else {}
    behavior_type = _normalize_behavior_type(behavior.get("behavior_type"))
    geometry = _geometry(samples, behavior)
    control = _control(samples, behavior)
    environment = _environment(samples, behavior)
    execution_outcome = behavior.get("execution_outcome")
    family = outcome_family(execution_outcome)
    motion_class = _motion_class(behavior_type, behavior, geometry)
    provenance = behavior.get("provenance")
    provenance = provenance if isinstance(provenance, Mapping) else {}
    feedback = behavior.get("kernel_feedback")
    feedback = feedback if isinstance(feedback, Mapping) else {}
    episode_id = episode_record.get("episode_id")
    segment_index = behavior.get("segment_index")
    fingerprint = behavior.get("trajectory_fingerprint")
    deduplication_identity = behavior.get("deduplication_identity")

    feature_identity = {
        "episode_id": episode_id,
        "episode_ref": episode_ref,
        "scene_id": identity.get("scene_id"),
        "task_id": identity.get("task_id"),
        "graph_id": identity.get("graph_id"),
        "target_id": identity.get("target_id"),
        "start_node": identity.get("start_node"),
        "behavior_type": behavior_type,
        "declared_stage": behavior.get("declared_stage"),
        "phase": behavior.get("phase"),
        "skill_id": behavior.get("skill_id"),
        "skill_node_id": behavior.get("skill_node_id"),
        "request_id": behavior.get("request_id"),
        "intent_id": behavior.get("intent_id"),
        "transaction_index": behavior.get("transaction_index"),
        "segment_index": segment_index,
        "segment_label": behavior.get("segment_label"),
    }
    provenance_ref = {
        "trajectory_ref": behavior.get("trajectory_ref"),
        "trajectory_fingerprint": fingerprint,
        "trajectory_content_sha256": trajectory_content_sha256,
        "deduplication_identity": deduplication_identity,
        "source_record_refs": list(behavior.get("source_record_refs") or []),
        "observation_refs": list(behavior.get("observation_refs") or []),
        "transaction_key": _transaction_key(episode_id, behavior),
    }
    feature_id = "bf-" + sha256_payload(
        {
            "episode_id": episode_id,
            "deduplication_identity": deduplication_identity,
            "trajectory_fingerprint": fingerprint,
            "segment_index": segment_index,
            "behavior_type": behavior_type,
        }
    )[:20]

    conflicts = _evidence_conflicts(behavior, geometry, family)
    execution = {
        "execution_outcome": execution_outcome,
        "outcome_family": family,
        "outcome_reason": behavior.get("outcome_reason"),
        "executed": behavior.get("executed") if isinstance(behavior.get("executed"), bool) else None,
        "moved_m": round_optional(behavior.get("moved_m"), 6),
        "kernel_feedback": dict(feedback),
        "node_state": provenance.get("node_state"),
        "node_outcome": provenance.get("node_outcome"),
        "node_failure_reason": provenance.get("node_failure_reason"),
        "episode_outcome": _episode_outcome(episode_record),
    }

    issues: list[str] = []
    if behavior_type == BEHAVIOR_UNKNOWN:
        issues.append("missing_or_unknown_behavior_type")
    if episode_id is None:
        issues.append("missing_episode_id")
    if behavior.get("trajectory_ref") is None and samples:
        issues.append("samples_without_trajectory_ref")
    if geometry["sample_count"] and geometry["coordinate_sample_count"] == 0:
        issues.append("no_coordinate_samples")
    if motion_class == MOTION_CLASS_MOTION and geometry["path_length_m"] is None:
        issues.append("motion_without_computable_path")
    if conflicts:
        issues.append("evidence_conflict")
    usable = behavior_type != BEHAVIOR_UNKNOWN and episode_id is not None

    return {
        "schema": FEATURE_SCHEMA,
        "feature_id": feature_id,
        "identity": feature_identity,
        "motion_class": motion_class,
        "geometry": geometry,
        "control": control,
        "environment": environment,
        "execution": execution,
        "provenance": provenance_ref,
        "quality": {
            "usable_for_similarity": usable,
            "issues": issues,
            "missing_fields": _missing_fields(geometry, control, environment),
        },
        "evidence_conflicts": conflicts,
    }


def _missing_fields(geometry: Mapping[str, Any], control: Mapping[str, Any], environment: Mapping[str, Any]) -> list[str]:
    missing: list[str] = []
    for name in (
        "start_pose",
        "end_pose",
        "path_length_m",
        "displacement_m",
        "heading_change_deg",
        "duration_s",
        "max_speed_mps",
    ):
        if geometry.get(name) is None:
            missing.append(name)
    if not control["per_sample"]["available"]:
        missing.append("per_sample_control")
    if not control["segment"]["available"]:
        missing.append("segment_control")
    missing.extend(f"environment.{name}" for name in environment["unknown_fields"])
    return missing


def _load_trajectory(
    root: Path, trajectory_ref: Any, cache: dict[str, tuple[list[Any], str]]
) -> tuple[list[Any], str]:
    if not isinstance(trajectory_ref, str) or not trajectory_ref:
        return [], ""
    path = root / trajectory_ref
    key = str(path)
    if key in cache:
        return cache[key]
    payload = read_json(path)
    if payload is None:
        raise CanonicalDataError(f"missing or unreadable behavior trajectory: {path}")
    if not isinstance(payload, Mapping):
        raise CanonicalDataError(f"behavior trajectory is not an object: {path}")
    if payload.get("schema") != TRAJECTORY_INPUT_SCHEMA:
        raise CanonicalDataError(
            f"behavior trajectory schema mismatch at {path}: {payload.get('schema')!r}"
        )
    samples = payload.get("samples")
    if not isinstance(samples, list):
        raise CanonicalDataError(f"behavior trajectory has no sample list: {path}")
    content_sha = sha256_payload(
        {
            "fingerprint": payload.get("fingerprint"),
            "samples": samples,
        }
    )
    cache[key] = (samples, content_sha)
    return cache[key]


def load_canonical_dataset(input_root: str | Path) -> tuple[list[tuple[dict, Path]], dict]:
    """Read and validate every canonical episode referenced by the index."""

    root = Path(input_root).resolve()
    index = read_json(root / "index.json")
    if not isinstance(index, Mapping):
        raise CanonicalDataError(f"canonical index is missing or unreadable: {root / 'index.json'}")
    if index.get("schema") != SCHEMA_CANONICAL_INDEX:
        raise CanonicalDataError(
            f"canonical index schema mismatch: {index.get('schema')!r}"
        )
    rows = index.get("episodes")
    if not isinstance(rows, list):
        raise CanonicalDataError("canonical index has no episode list")
    if not rows:
        raise CanonicalDataError("canonical index contains no episodes")

    loaded: list[tuple[dict, Path]] = []
    seen: set[str] = set()
    for row in rows:
        if not isinstance(row, Mapping):
            raise CanonicalDataError("canonical index episode entry is not an object")
        episode_id = row.get("episode_id")
        if not isinstance(episode_id, str) or not episode_id:
            raise CanonicalDataError("canonical index episode entry has no episode_id")
        if episode_id in seen:
            raise CanonicalDataError(f"duplicate episode in canonical index: {episode_id}")
        seen.add(episode_id)
        episode_ref = row.get("episode_ref") or f"episodes/{episode_id}.json"
        path = root / episode_ref
        record = read_json(path)
        if not isinstance(record, Mapping):
            raise CanonicalDataError(f"missing or unreadable canonical episode: {path}")
        if record.get("schema") != SCHEMA_CANONICAL_EPISODE:
            raise CanonicalDataError(
                f"canonical episode schema mismatch at {path}: {record.get('schema')!r}"
            )
        if record.get("episode_id") != episode_id:
            raise CanonicalDataError(
                f"episode id mismatch at {path}: index {episode_id!r} record {record.get('episode_id')!r}"
            )
        behaviors = record.get("behaviors")
        if not isinstance(behaviors, list):
            raise CanonicalDataError(f"canonical episode has no behavior list: {path}")
        loaded.append((dict(record), path))
    return loaded, dict(index)


def extract_dataset_features(input_root: str | Path) -> dict:
    """Extract features for every canonical behavior, deterministically."""

    root = Path(input_root).resolve()
    episodes, index = load_canonical_dataset(root)
    cache: dict[str, tuple[list[Any], str]] = {}
    features: list[dict] = []
    episode_summaries: list[dict] = []
    for record, path in episodes:
        episode_ref = path.relative_to(root).as_posix()
        behaviors = record.get("behaviors") or []
        for behavior in behaviors:
            if not isinstance(behavior, Mapping):
                raise CanonicalDataError(
                    f"canonical behavior is not an object in {path}"
                )
            samples, content_sha = _load_trajectory(root, behavior.get("trajectory_ref"), cache)
            if samples and behavior.get("trajectory_fingerprint") is None:
                raise CanonicalDataError(
                    f"behavior has samples but no trajectory fingerprint in {path}"
                )
            features.append(
                extract_behavior_features(
                    record,
                    behavior,
                    samples,
                    episode_ref=episode_ref,
                    trajectory_content_sha256=content_sha or None,
                )
            )
        episode_summaries.append(
            {
                "episode_id": record.get("episode_id"),
                "episode_ref": episode_ref,
                "scene_id": (record.get("identity") or {}).get("scene_id")
                if isinstance(record.get("identity"), Mapping)
                else None,
                "graph_id": (record.get("identity") or {}).get("graph_id")
                if isinstance(record.get("identity"), Mapping)
                else None,
                "target_id": (record.get("identity") or {}).get("target_id")
                if isinstance(record.get("identity"), Mapping)
                else None,
                "behavior_count": len(behaviors),
                "behavior_types": sorted(
                    _normalize_behavior_type(item.get("behavior_type"))
                    for item in behaviors
                    if isinstance(item, Mapping)
                ),
                "episode_outcome": _episode_outcome(record),
                "limitations": list(record.get("limitations") or []),
            }
        )
    features.sort(
        key=lambda item: (
            str(item["identity"]["episode_id"]),
            item["identity"]["segment_index"] if item["identity"]["segment_index"] is not None else -1,
            str(item["identity"]["behavior_type"]),
            item["feature_id"],
        )
    )
    dataset_sha = sha256_payload(
        {
            "episode_ids": [summary["episode_id"] for summary in episode_summaries],
            "feature_ids": [feature["feature_id"] for feature in features],
        }
    )
    return {
        "schema": FEATURE_COLLECTION_SCHEMA,
        "input_root": str(root),
        "canonical_index_schema": index.get("schema"),
        "episode_count": len(episodes),
        "behavior_feature_count": len(features),
        "dataset_sha256": dataset_sha,
        "episodes": episode_summaries,
        "features": features,
    }