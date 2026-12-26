"""CAP-SIM-LOOP-12-WP3-B Phase 1: WP3-A -> WP2-R2 geometry adapter.

Reads the real WP3-A live-scene evidence directory and emits an independent,
provenance-labelled JSON artifact that:

* is directly readable by
  :func:`vln.carla.loop12_offline_replay._load_obstacle_probe` (top-level
  ``obstacle_points``);
* uses the filtered 29 obstacle points recorded in ``evidence.json``
  (``obstacles.probe_points.obstacle_points``) and never the raw 35 points
  from ``geometry_probe.json`` which include 6 live ego self-hits;
* records the live ego transform, target-bay association, coordinate frame,
  observation/frame provenance and the SHA-256 of every raw input file;
* marks fields UNKNOWN when the source evidence cannot confirm them instead
  of guessing.

It never modifies, overwrites or deletes the WP3-A evidence directory.
"""

from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence

__all__ = [
    "WP3A_GEOMETRY_ADAPTER_SCHEMA",
    "REQUIRED_SOURCE_FILES",
    "build_wp3a_geometry_adapter",
    "load_wp3a_live_ego_pose",
    "write_wp3a_geometry_adapter",
]

WP3A_GEOMETRY_ADAPTER_SCHEMA = "vln.carla.wp3a_geometry_adapter.v1"
REQUIRED_SOURCE_FILES = (
    "evidence.json",
    "geometry_probe.json",
    "planner_geometry_input.json",
    "scene_recovery.json",
    "sensor_evidence.json",
)
_TARGET_COMPARE_FIELDS = (
    "bay_id",
    "slot_node_id",
    "bay_polygon",
    "footprint",
    "reference_xy",
    "reference_heading_rad",
    "entry_xy",
    "region",
    "tolerances",
)
_EGO_MATCH_TOLERANCE = 1e-6


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _read_json(path: Path) -> Any:
    with path.open("r", encoding="utf-8") as handle:
        return json.load(handle)


def _finite(value: Any) -> Optional[float]:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(number):
        return None
    return number


def _points_from(raw: Any, label: str) -> tuple[tuple[float, float], ...]:
    if not isinstance(raw, (list, tuple)):
        raise ValueError(f"{label} must be a list of (x, y) points")
    points: list[tuple[float, float]] = []
    for index, point in enumerate(raw):
        if not isinstance(point, (list, tuple)) or len(point) < 2:
            raise ValueError(f"{label}[{index}] is not an (x, y) point")
        x = _finite(point[0])
        y = _finite(point[1])
        if x is None or y is None:
            raise ValueError(f"{label}[{index}] is not finite")
        points.append((x, y))
    return tuple(points)


def _file_record(run_dir: Path, name: str) -> dict:
    path = run_dir / name
    return {
        "path": str(path),
        "sha256": _sha256_file(path),
        "bytes": path.stat().st_size,
    }


def _verify_source_hashes(
    run_dir: Path,
    hashes: Mapping[str, dict],
    evidence: Mapping[str, Any],
    planner: Mapping[str, Any],
    manifest: Optional[Mapping[str, Any]],
) -> dict:
    checks: dict[str, Any] = {}
    mismatches: list[str] = []

    probe_block = (
        (evidence.get("obstacles") or {}).get("probe_points")
        if isinstance(evidence.get("obstacles"), Mapping)
        else None
    )
    probe_block = probe_block if isinstance(probe_block, Mapping) else {}
    planner_probe = (
        planner.get("obstacle_probe")
        if isinstance(planner.get("obstacle_probe"), Mapping)
        else {}
    )

    expected_probe_hashes = {
        "evidence.obstacles.probe_points.sha256": probe_block.get("sha256"),
        "planner_geometry_input.obstacle_probe.sha256": planner_probe.get(
            "sha256"
        ),
        "scene_recovery.probe_capture.sha256": (
            (_read_json(run_dir / "scene_recovery.json").get("probe_capture") or {})
            .get("sha256")
            if "scene_recovery.json" in hashes
            else None
        ),
    }
    actual_probe_sha = hashes["geometry_probe.json"]["sha256"]
    probe_checks: dict[str, Any] = {"actual_sha256": actual_probe_sha}
    for label, expected in expected_probe_hashes.items():
        if expected is None:
            probe_checks[label] = "UNKNOWN"
        else:
            probe_checks[label] = {
                "expected": str(expected),
                "matches": str(expected) == actual_probe_sha,
            }
            if str(expected) != actual_probe_sha:
                mismatches.append(f"{label}: {expected} != {actual_probe_sha}")
    checks["geometry_probe_sha256"] = probe_checks

    content_hashes = (
        evidence.get("content_hashes")
        if isinstance(evidence.get("content_hashes"), Mapping)
        else {}
    )
    content_checks: dict[str, Any] = {}
    for relative, expected in content_hashes.items():
        path = run_dir / str(relative)
        if not path.is_file():
            content_checks[str(relative)] = {
                "expected": expected,
                "status": "MISSING_FILE",
            }
            mismatches.append(f"content_hashes missing file {relative}")
            continue
        actual = _sha256_file(path)
        matches = actual == str(expected)
        content_checks[str(relative)] = {
            "expected": str(expected),
            "actual": actual,
            "matches": matches,
        }
        if not matches:
            mismatches.append(f"content_hashes mismatch {relative}")
    checks["evidence_content_hashes"] = content_checks

    if manifest is not None and isinstance(manifest.get("files"), Mapping):
        manifest_checks: dict[str, Any] = {}
        for relative, record in manifest["files"].items():
            path = run_dir / str(relative)
            expected = (
                record.get("sha256")
                if isinstance(record, Mapping)
                else record
            )
            if not path.is_file():
                manifest_checks[str(relative)] = {
                    "expected": expected,
                    "status": "MISSING_FILE",
                }
                mismatches.append(f"manifest missing file {relative}")
                continue
            actual = _sha256_file(path)
            matches = actual == str(expected)
            manifest_checks[str(relative)] = {
                "expected": str(expected),
                "actual": actual,
                "matches": matches,
            }
            if not matches:
                mismatches.append(f"manifest mismatch {relative}")
        checks["manifest_files"] = manifest_checks
    else:
        checks["manifest_files"] = "UNKNOWN_MANIFEST_UNAVAILABLE"

    checks["all_verified"] = not mismatches
    checks["mismatches"] = mismatches
    if mismatches:
        raise ValueError(
            "WP3-A source file hash verification failed: "
            + "; ".join(mismatches[:8])
        )
    return checks


def _extract_filtered_obstacles(
    evidence: Mapping[str, Any],
    probe_file: Mapping[str, Any],
) -> tuple[tuple[tuple[float, float], ...], dict]:
    obstacles = evidence.get("obstacles")
    if not isinstance(obstacles, Mapping):
        raise ValueError("evidence.json missing obstacles block")
    probe_block = obstacles.get("probe_points")
    if not isinstance(probe_block, Mapping):
        raise ValueError("evidence.json missing obstacles.probe_points block")

    filtered = _points_from(
        probe_block.get("obstacle_points"),
        "evidence.json obstacles.probe_points.obstacle_points",
    )
    raw_points = _points_from(
        probe_block.get("raw_obstacle_points"),
        "evidence.json obstacles.probe_points.raw_obstacle_points",
    )
    self_hits = _points_from(
        probe_block.get("live_ego_self_hit_points") or (),
        "evidence.json obstacles.probe_points.live_ego_self_hit_points",
    )
    if int(probe_block.get("obstacle_point_count") or -1) != len(filtered):
        raise ValueError(
            "evidence.json obstacle_point_count does not match filtered points"
        )
    if int(probe_block.get("raw_obstacle_point_count") or -1) != len(raw_points):
        raise ValueError(
            "evidence.json raw_obstacle_point_count does not match raw points"
        )
    if int(probe_block.get("live_ego_self_hit_count") or 0) != len(self_hits):
        raise ValueError(
            "evidence.json live_ego_self_hit_count does not match self hits"
        )
    if len(filtered) + len(self_hits) != len(raw_points):
        raise ValueError("filtered + self hits does not cover raw probe points")
    if sorted(raw_points) != sorted(filtered + self_hits):
        raise ValueError(
            "filtered + live-ego self-hit points do not reproduce raw points"
        )

    filter_spec = probe_block.get("live_ego_self_hit_filter")
    if not isinstance(filter_spec, Mapping):
        raise ValueError("evidence.json missing live-ego self-hit filter spec")
    bounds = filter_spec.get("ego_xy_bounds")
    if not isinstance(bounds, Mapping):
        raise ValueError("evidence.json missing ego_xy_bounds for filter")
    x_min = _finite(bounds.get("x_min_m"))
    x_max = _finite(bounds.get("x_max_m"))
    y_min = _finite(bounds.get("y_min_m"))
    y_max = _finite(bounds.get("y_max_m"))
    margin = _finite(bounds.get("margin_m"))
    if None in (x_min, x_max, y_min, y_max, margin):
        raise ValueError("evidence.json ego_xy_bounds are incomplete")
    recomputed_hits = tuple(
        point
        for point in raw_points
        if (x_min - margin <= point[0] <= x_max + margin)
        and (y_min - margin <= point[1] <= y_max + margin)
    )
    recomputed_filtered = tuple(
        point
        for point in raw_points
        if not (
            (x_min - margin <= point[0] <= x_max + margin)
            and (y_min - margin <= point[1] <= y_max + margin)
        )
    )
    if recomputed_hits != self_hits or recomputed_filtered != filtered:
        raise ValueError(
            "recorded live-ego self-hit filter does not reproduce the "
            "filtered obstacle points"
        )

    probe_file_points = _points_from(
        probe_file.get("obstacle_points"),
        "geometry_probe.json obstacle_points",
    )
    if probe_file_points != raw_points:
        raise ValueError(
            "geometry_probe.json raw points do not match evidence raw points"
        )
    if len(probe_file_points) != int(probe_block.get("raw_obstacle_point_count")):
        raise ValueError("geometry_probe.json raw point count mismatch")

    provenance = {
        "raw_point_count": len(raw_points),
        "excluded_live_ego_self_hit_count": len(self_hits),
        "filtered_obstacle_point_count": len(filtered),
        "raw_points_source": (
            "evidence.json:obstacles.probe_points.raw_obstacle_points"
        ),
        "filtered_points_source": (
            "evidence.json:obstacles.probe_points.obstacle_points"
        ),
        "live_ego_self_hit_points_source": (
            "evidence.json:obstacles.probe_points.live_ego_self_hit_points"
        ),
        "filter_method": filter_spec.get("method"),
        "filter_margin_m": float(margin),
        "ego_actor_id": filter_spec.get("ego_actor_id"),
        "ego_xy_bounds": dict(bounds),
        "filter_recomputed_and_matched": True,
        "geometry_probe_file_raw_point_count": len(probe_file_points),
        "geometry_probe_file_used_as_final_obstacle_set": False,
        "loop09_probe_point_count": probe_block.get("loop09_probe_point_count"),
        "loop09_point_values_recovered": probe_block.get(
            "loop09_point_values_recovered"
        ),
        "source_api": probe_block.get("source_api"),
        "note": probe_block.get("note"),
        "raw_obstacle_points": [
            [round(point[0], 6), round(point[1], 6)]
            for point in raw_points
        ],
        "live_ego_self_hit_points": [
            [round(point[0], 6), round(point[1], 6)]
            for point in self_hits
        ],
    }
    return filtered, provenance


def _extract_live_ego_pose(
    evidence: Mapping[str, Any],
    planner: Mapping[str, Any],
    sensor_evidence: Optional[Mapping[str, Any]],
) -> dict:
    live_ego = planner.get("live_ego_state")
    snapshot_ego = (
        (evidence.get("ego") or {}).get("snapshot_ego_state")
        if isinstance(evidence.get("ego"), Mapping)
        else None
    )
    unknown_fields: list[str] = []
    if not isinstance(live_ego, Mapping):
        return {
            "status": "UNKNOWN_MISSING_LIVE_EGO_STATE",
            "pose_source": "UNKNOWN",
            "x": None,
            "y": None,
            "z": None,
            "yaw_rad": None,
            "yaw_deg": None,
            "unknown_fields": ["live_ego_state"],
        }
    location = live_ego.get("world_location_m")
    rotation = live_ego.get("world_rotation_deg")
    if (
        not isinstance(location, (list, tuple))
        or len(location) < 3
        or not isinstance(rotation, (list, tuple))
        or len(rotation) < 3
    ):
        return {
            "status": "UNKNOWN_INCOMPLETE_LIVE_EGO_TRANSFORM",
            "pose_source": "UNKNOWN",
            "x": None,
            "y": None,
            "z": None,
            "yaw_rad": None,
            "yaw_deg": None,
            "unknown_fields": ["world_location_m", "world_rotation_deg"],
        }
    x = _finite(location[0])
    y = _finite(location[1])
    z = _finite(location[2])
    pitch = _finite(rotation[0])
    yaw_deg = _finite(rotation[1])
    roll = _finite(rotation[2])
    if None in (x, y, z, pitch, yaw_deg, roll):
        return {
            "status": "UNKNOWN_NON_FINITE_LIVE_EGO_TRANSFORM",
            "pose_source": "UNKNOWN",
            "x": None,
            "y": None,
            "z": None,
            "yaw_rad": None,
            "yaw_deg": None,
            "unknown_fields": ["live_ego_transform_values"],
        }
    yaw_rad = math.radians(yaw_deg)

    cross_check: dict[str, Any] = {
        "evidence_snapshot_ego_state_present": isinstance(
            snapshot_ego, Mapping
        ),
        "planner_and_evidence_ego_match": None,
        "sensor_pose_after_capture_present": False,
        "sensor_pose_matches": None,
        "actor_id_matches": None,
    }
    if isinstance(snapshot_ego, Mapping):
        snap_loc = snapshot_ego.get("world_location_m")
        snap_rot = snapshot_ego.get("world_rotation_deg")
        if (
            isinstance(snap_loc, (list, tuple))
            and len(snap_loc) >= 3
            and isinstance(snap_rot, (list, tuple))
            and len(snap_rot) >= 3
        ):
            matches = all(
                abs(float(a) - float(b)) <= _EGO_MATCH_TOLERANCE
                for a, b in zip(
                    (*location[:3], *rotation[:3]),
                    (*snap_loc[:3], *snap_rot[:3]),
                )
            )
            cross_check["planner_and_evidence_ego_match"] = bool(matches)
            if not matches:
                unknown_fields.append("ego_pose_conflict_between_files")
        else:
            unknown_fields.append("evidence_ego_transform")
    else:
        unknown_fields.append("evidence_snapshot_ego_state")

    actor_id = live_ego.get("actor_id")
    evidence_actor_id = (
        (evidence.get("ego") or {}).get("ego_actor_id")
        if isinstance(evidence.get("ego"), Mapping)
        else None
    )
    snapshot_actor_id = (
        snapshot_ego.get("actor_id")
        if isinstance(snapshot_ego, Mapping)
        else None
    )
    if actor_id is not None and evidence_actor_id is not None:
        cross_check["actor_id_matches"] = (
            int(actor_id) == int(evidence_actor_id)
            and (
                snapshot_actor_id is None
                or int(snapshot_actor_id) == int(actor_id)
            )
        )
        if not cross_check["actor_id_matches"]:
            unknown_fields.append("ego_actor_id_conflict")

    if isinstance(sensor_evidence, Mapping):
        pose_after = sensor_evidence.get("pose_after_capture")
        if isinstance(pose_after, Mapping):
            cross_check["sensor_pose_after_capture_present"] = True
            loc = pose_after.get("location_m")
            rot = pose_after.get("rotation_deg")
            if isinstance(loc, Mapping) and isinstance(rot, Mapping):
                try:
                    sensor_vals = (
                        float(loc["x"]),
                        float(loc["y"]),
                        float(loc["z"]),
                        float(rot["pitch_deg"]),
                        float(rot["yaw_deg"]),
                        float(rot["roll_deg"]),
                    )
                    cross_check["sensor_pose_matches"] = all(
                        abs(a - b) <= _EGO_MATCH_TOLERANCE
                        for a, b in zip(
                            (*location[:3], *rotation[:3]), sensor_vals
                        )
                    )
                except (KeyError, TypeError, ValueError):
                    cross_check["sensor_pose_matches"] = None
                    unknown_fields.append("sensor_pose_after_capture_values")
            else:
                unknown_fields.append("sensor_pose_after_capture_values")
        # A missing sensor block is not an ego conflict; it is reported as
        # provenance only.

    if unknown_fields:
        return {
            "status": "UNKNOWN_INCONSISTENT_LIVE_EGO_SNAPSHOT",
            "pose_source": "UNKNOWN",
            "x": None,
            "y": None,
            "z": None,
            "yaw_rad": None,
            "yaw_deg": None,
            "unknown_fields": list(dict.fromkeys(unknown_fields)),
            "cross_check": cross_check,
        }

    return {
        "status": "AVAILABLE_LIVE_EGO_SNAPSHOT",
        "pose_source": "WP3A_LIVE_EGO_SNAPSHOT",
        "frame": "CARLA world",
        "units": "metres; yaw_rad = radians(yaw_deg), CCW positive",
        "x": x,
        "y": y,
        "z": z,
        "yaw_rad": yaw_rad,
        "yaw_deg": yaw_deg,
        "pitch_deg": pitch,
        "roll_deg": roll,
        "world_location_m": [float(v) for v in location[:3]],
        "world_rotation_deg": [float(v) for v in rotation[:3]],
        "speed_mps": (
            _finite(live_ego.get("speed_mps"))
            if live_ego.get("speed_mps") is not None
            else None
        ),
        "actor_id": actor_id,
        "type_id": live_ego.get("type_id"),
        "role_name": live_ego.get("role_name"),
        "frame_id": (
            live_ego.get("frame")
            if live_ego.get("frame") is not None
            else planner.get("frame_id")
        ),
        "captured_at_utc": live_ego.get("captured_at_utc"),
        "source": (
            "planner_geometry_input.json:live_ego_state "
            "cross-checked with evidence.json:ego.snapshot_ego_state"
        ),
        "unknown_fields": [],
        "cross_check": cross_check,
    }


def _extract_target_bay(
    evidence: Mapping[str, Any],
    planner: Mapping[str, Any],
    compatibility: Optional[Mapping[str, Any]],
) -> dict:
    evidence_target = evidence.get("target")
    planner_target = planner.get("target")
    evidence_target = (
        evidence_target if isinstance(evidence_target, Mapping) else {}
    )
    planner_target = (
        planner_target if isinstance(planner_target, Mapping) else {}
    )
    unknown_fields: list[str] = []
    field_matches: dict[str, Any] = {}
    if evidence_target and planner_target:
        for field in _TARGET_COMPARE_FIELDS:
            in_evidence = field in evidence_target
            in_planner = field in planner_target
            if not in_evidence or not in_planner:
                field_matches[field] = "UNKNOWN"
                unknown_fields.append(field)
                continue
            field_matches[field] = (
                evidence_target[field] == planner_target[field]
            )
            if not field_matches[field]:
                unknown_fields.append(f"target_field_conflict:{field}")
    else:
        unknown_fields.extend(
            ["evidence_target", "planner_geometry_input_target"]
        )

    loop09_field_matches: Any = "UNKNOWN"
    loop09_all_match: Any = "UNKNOWN"
    if isinstance(compatibility, Mapping):
        target_compat = compatibility.get("target_geometry")
        if isinstance(target_compat, Mapping):
            loop09_field_matches = target_compat.get("field_matches")
            if isinstance(loop09_field_matches, Mapping):
                loop09_field_matches = dict(loop09_field_matches)
            else:
                loop09_field_matches = "UNKNOWN"
            loop09_all_match = target_compat.get(
                "all_required_fields_match"
            )
            if loop09_all_match is None:
                loop09_all_match = "UNKNOWN"
        else:
            unknown_fields.append("planner_input_compatibility.target_geometry")
    else:
        unknown_fields.append("planner_input_compatibility.json")

    target_source = evidence_target or planner_target
    if not target_source:
        return {
            "association_status": "UNKNOWN_MISSING_TARGET",
            "unknown_fields": list(dict.fromkeys(unknown_fields)),
        }

    fields_confirmed = bool(evidence_target and planner_target) and all(
        value is True
        for value in field_matches.values()
        if value is not None
    ) and not unknown_fields
    if fields_confirmed and loop09_all_match is True:
        association_status = (
            "CONFIRMED_REGISTERED_BAY_TARGET_MATCHES_WP2_R2_LOOP09_TARGET"
        )
    else:
        association_status = "UNKNOWN_TARGET_ASSOCIATION_UNCONFIRMED"

    return {
        "association_status": association_status,
        "bay_id": target_source.get("bay_id"),
        "slot_node_id": target_source.get("slot_node_id"),
        "target_kind": (
            (target_source.get("target_provenance") or {}).get("target_kind")
            if isinstance(target_source.get("target_provenance"), Mapping)
            else None
        ),
        "target_actor_id": (
            (target_source.get("target_provenance") or {}).get(
                "target_actor_id"
            )
            if isinstance(target_source.get("target_provenance"), Mapping)
            else None
        ),
        "bay_polygon": target_source.get("bay_polygon"),
        "footprint": target_source.get("footprint"),
        "reference_xy": target_source.get("reference_xy"),
        "reference_heading_rad": target_source.get("reference_heading_rad"),
        "entry_xy": target_source.get("entry_xy"),
        "region": target_source.get("region"),
        "tolerances": target_source.get("tolerances"),
        "obstacle_point_count_in_target": target_source.get(
            "obstacle_point_count"
        ),
        "evidence_planner_field_matches": field_matches,
        "loop09_target_compatibility": {
            "all_required_fields_match": loop09_all_match,
            "field_matches": loop09_field_matches,
            "source": (
                "planner_input_compatibility.json"
                if isinstance(compatibility, Mapping)
                else "UNKNOWN"
            ),
        },
        "target_provenance": target_source.get("target_provenance"),
        "unknown_fields": list(dict.fromkeys(unknown_fields)),
    }


def build_wp3a_geometry_adapter(
    run_dir: str | Path,
    *,
    source_files: Optional[Sequence[str]] = None,
) -> dict:
    """Build the adapter payload from a real WP3-A evidence run directory."""

    root = Path(run_dir)
    if not root.is_dir():
        raise FileNotFoundError(f"WP3-A run directory not found: {root}")

    required = tuple(
        REQUIRED_SOURCE_FILES
        if source_files is None
        else source_files
    )
    missing = [name for name in required if not (root / name).is_file()]
    if missing:
        raise FileNotFoundError(
            "WP3-A run directory missing required files: " + ", ".join(missing)
        )

    hashes: dict[str, dict] = {}
    for name in required:
        hashes[name] = _file_record(root, name)
    for optional in (
        "manifest.json",
        "recovery_manifest.json",
        "planner_input_compatibility.json",
        "cleanup_result.json",
    ):
        path = root / optional
        if path.is_file():
            hashes[optional] = _file_record(root, optional)

    evidence = _read_json(root / "evidence.json")
    probe_file = _read_json(root / "geometry_probe.json")
    planner = _read_json(root / "planner_geometry_input.json")
    scene_recovery = _read_json(root / "scene_recovery.json")
    sensor_evidence = _read_json(root / "sensor_evidence.json")
    manifest = (
        _read_json(root / "manifest.json")
        if (root / "manifest.json").is_file()
        else None
    )
    compatibility = (
        _read_json(root / "planner_input_compatibility.json")
        if (root / "planner_input_compatibility.json").is_file()
        else None
    )
    cleanup = (
        _read_json(root / "cleanup_result.json")
        if (root / "cleanup_result.json").is_file()
        else None
    )
    for value, label in (
        (evidence, "evidence.json"),
        (probe_file, "geometry_probe.json"),
        (planner, "planner_geometry_input.json"),
        (scene_recovery, "scene_recovery.json"),
        (sensor_evidence, "sensor_evidence.json"),
    ):
        if not isinstance(value, Mapping):
            raise ValueError(f"{label} must be a JSON object")
    if not isinstance(manifest, Mapping):
        manifest = None
    if not isinstance(compatibility, Mapping):
        compatibility = None

    hash_verification = _verify_source_hashes(
        root, hashes, evidence, planner, manifest
    )
    filtered_points, obstacle_provenance = _extract_filtered_obstacles(
        evidence, probe_file
    )
    live_ego_pose = _extract_live_ego_pose(
        evidence, planner, sensor_evidence
    )
    target_bay = _extract_target_bay(
        evidence, planner, compatibility
    )

    timestamps = (
        evidence.get("timestamps_frames")
        if isinstance(evidence.get("timestamps_frames"), Mapping)
        else {}
    )
    coordinate_frame = (
        evidence.get("coordinate_frame")
        if isinstance(evidence.get("coordinate_frame"), Mapping)
        else {}
    )
    planner_coordinate_frame = (
        planner.get("coordinate_frame")
        if isinstance(planner.get("coordinate_frame"), Mapping)
        else {}
    )
    if planner_coordinate_frame:
        coordinate_frame = {
            **planner_coordinate_frame,
            **coordinate_frame,
        }
    carla_connection = (
        evidence.get("carla_connection")
        if isinstance(evidence.get("carla_connection"), Mapping)
        else {}
    )
    sensors = (
        evidence.get("sensors")
        if isinstance(evidence.get("sensors"), Mapping)
        else {}
    )
    scene_recovery_capture = (
        scene_recovery.get("probe_capture")
        if isinstance(scene_recovery.get("probe_capture"), Mapping)
        else {}
    )
    probe_carla = (
        probe_file.get("carla")
        if isinstance(probe_file.get("carla"), Mapping)
        else {}
    )
    map_name = (
        carla_connection.get("map_name")
        or probe_carla.get("map")
        or scene_recovery.get("map_name")
    )
    probe_generated_utc = (
        timestamps.get("probe_generated_utc")
        or probe_file.get("generated_utc")
    )
    snapshot_timestamp_utc = timestamps.get("snapshot_timestamp_utc")
    evidence_captured_utc = (
        timestamps.get("evidence_captured_utc")
        or evidence.get("captured_at_utc")
    )
    frame_id = (
        planner.get("frame_id")
        if planner.get("frame_id") is not None
        else timestamps.get("live_world_frame_at_compose")
    )

    observation = {
        "task_id": evidence.get("task_id"),
        "run_id": evidence.get("run_id"),
        "carla_endpoint": carla_connection.get("endpoint")
        or scene_recovery.get("carla_endpoint"),
        "carla_map": map_name,
        "carla_server_version": carla_connection.get("server_version")
        or probe_carla.get("server_version"),
        "snapshot_timestamp_utc": snapshot_timestamp_utc,
        "probe_generated_utc": probe_generated_utc,
        "evidence_captured_utc": evidence_captured_utc,
        "frame_id": frame_id,
        "snapshot_frame_start": timestamps.get("snapshot_frame_start"),
        "snapshot_frame_end": timestamps.get("snapshot_frame_end"),
        "live_world_frame_at_compose": timestamps.get(
            "live_world_frame_at_compose"
        ),
        "live_world_sim_time_s": timestamps.get("live_world_sim_time_s"),
        "live_ego_available": evidence.get("ego", {}).get(
            "live_ego_actor_available"
        )
        if isinstance(evidence.get("ego"), Mapping)
        else None,
        "live_ego_actor_id": live_ego_pose.get("actor_id"),
        "sensor_evidence": {
            "status": sensors.get("status"),
            "live_sensor_actor_count": sensors.get(
                "live_sensor_actor_count"
            ),
            "archived_sensor_actor_count": sensors.get(
                "archived_sensor_actor_count"
            ),
            "measurement_count": sensors.get("measurement_count"),
            "captured_at_utc": sensors.get("sensor_evidence_captured_at_utc"),
            "note": sensors.get("note"),
        },
        "scene_recovery": {
            "task_id": scene_recovery.get("task_id"),
            "run_id": scene_recovery.get("run_id"),
            "status": scene_recovery.get("status"),
            "cleanup_mode": scene_recovery.get("cleanup_mode"),
            "commanded_vehicle_motion": scene_recovery.get(
                "commanded_vehicle_motion"
            ),
            "vehicle_motion_executed": scene_recovery.get(
                "vehicle_motion_executed"
            ),
            "production_session_created": scene_recovery.get(
                "production_session_created"
            ),
            "parking_move_called": scene_recovery.get(
                "parking_move_called"
            ),
            "probe_file": scene_recovery_capture.get("file"),
            "probe_sha256": scene_recovery_capture.get("sha256"),
        },
        "cleanup": (
            {
                "success": cleanup.get("success"),
                "errors": cleanup.get("errors"),
                "finished_utc": cleanup.get("finished_utc"),
            }
            if isinstance(cleanup, Mapping)
            else "UNKNOWN"
        ),
    }

    adapter = {
        "schema": WP3A_GEOMETRY_ADAPTER_SCHEMA,
        "adapter_status": "READY_FOR_WP2_R2_OFFLINE_REPLAY",
        "task_id": "CAP-SIM-LOOP-12-WP3-B-PHASE1",
        "source_task_id": evidence.get("task_id"),
        "source_run_id": evidence.get("run_id"),
        "source_run_dir": str(root),
        # Observation timestamp carried into _load_obstacle_probe metadata.
        "generated_utc": probe_generated_utc,
        "carla": {
            "map": map_name,
            "server_version": observation["carla_server_version"],
        },
        "obstacle_points": [
            [round(point[0], 6), round(point[1], 6)]
            for point in filtered_points
        ],
        "obstacle_point_count": len(filtered_points),
        "obstacle_point_provenance": obstacle_provenance,
        "coordinate_frame": {
            "obstacle_points": "CARLA world (x, y) metres",
            "probe_points_frame": coordinate_frame.get("probe_points_frame")
            or "UNKNOWN",
            "target_coordinate_contract": coordinate_frame.get(
                "target_coordinate_contract", "UNKNOWN"
            ),
            "snapshot_coordinate_frame": coordinate_frame.get(
                "snapshot_coordinate_frame", "UNKNOWN"
            ),
            "units": coordinate_frame.get("units", "UNKNOWN"),
            "ego_pose": (
                "CARLA world (x, y, z) metres; yaw_rad in radians, "
                "CCW positive numeric x-y plane"
            ),
            "consistent_world_xy_frame": coordinate_frame.get(
                "consistent_world_xy_frame"
            ),
        },
        "live_ego_pose": live_ego_pose,
        "target_bay": target_bay,
        "observation": observation,
        "source_files": hashes,
        "source_file_hashes": {
            name: record["sha256"] for name, record in hashes.items()
        },
        "hash_verification": hash_verification,
        "adapter_metadata": {
            "builder": "vln.carla.wp3a_geometry_adapter",
            "deterministic_output": True,
            "wall_clock_injected": False,
            "adapted_from_observation_utc": evidence_captured_utc,
            "overwrites_wp3a_evidence": False,
        },
        "unknowns_policy": (
            "Fields that cannot be confirmed from the WP3-A evidence are "
            "reported as UNKNOWN or with an explicit unknown_fields list; "
            "no coordinate, hash, pose or target value is fabricated."
        ),
        "non_claims": [
            "Adapter for offline counterfactual WP2-R2 replay only; it does not grant live execution readiness.",
            "The 29 obstacle points are sampled CARLA world.cast_ray collision hits, not a complete occupancy grid.",
            "LOOP-11-05 reverse calibration remains historical STALE evidence; this adapter does not refresh it.",
            "UNKNOWN is never converted to CLEAR, VACANT or FEASIBLE.",
        ],
    }
    return adapter


def write_wp3a_geometry_adapter(
    run_dir: str | Path,
    output_path: str | Path,
    *,
    overwrite: bool = False,
) -> dict:
    root = Path(run_dir).resolve()
    output = Path(output_path).resolve()
    try:
        output.relative_to(root)
    except ValueError:
        pass
    else:
        raise ValueError(
            "adapter output path must not be inside the WP3-A evidence "
            f"directory: {output}"
        )
    if output.exists() and not overwrite:
        raise FileExistsError(
            f"adapter output already exists; refusing to overwrite: {output}"
        )
    payload = build_wp3a_geometry_adapter(root)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(
        json.dumps(payload, ensure_ascii=False, indent=1) + "\n",
        encoding="utf-8",
    )
    return {
        "output_path": str(output),
        "obstacle_point_count": payload["obstacle_point_count"],
        "live_ego_pose_status": payload["live_ego_pose"]["status"],
        "adapter_status": payload["adapter_status"],
    }


def load_wp3a_live_ego_pose(path: str | Path) -> dict:
    """Load the WP3-A live ego pose from an adapter artifact (fail-closed)."""

    source_path = Path(path)
    payload = _read_json(source_path)
    if not isinstance(payload, Mapping):
        raise ValueError("pose input must be a JSON object")
    if payload.get("schema") != WP3A_GEOMETRY_ADAPTER_SCHEMA:
        raise ValueError(
            "pose input schema mismatch: expected "
            f"{WP3A_GEOMETRY_ADAPTER_SCHEMA!r}, got {payload.get('schema')!r}"
        )
    ego = payload.get("live_ego_pose")
    if not isinstance(ego, Mapping):
        raise ValueError("pose input missing live_ego_pose block")
    if ego.get("status") != "AVAILABLE_LIVE_EGO_SNAPSHOT":
        raise ValueError(
            "pose input live_ego_pose is not available: "
            f"{ego.get('status')!r} unknown_fields={ego.get('unknown_fields')!r}"
        )
    x = _finite(ego.get("x"))
    y = _finite(ego.get("y"))
    yaw_rad = _finite(ego.get("yaw_rad"))
    if x is None or y is None or yaw_rad is None:
        raise ValueError("pose input live_ego_pose coordinates are not finite")
    return {
        "pose": (x, y, yaw_rad),
        "x": x,
        "y": y,
        "yaw_rad": yaw_rad,
        "yaw_deg": _finite(ego.get("yaw_deg")),
        "z": _finite(ego.get("z")),
        "frame": ego.get("frame"),
        "units": ego.get("units"),
        "pose_source": ego.get("pose_source"),
        "source": ego.get("source"),
        "actor_id": ego.get("actor_id"),
        "type_id": ego.get("type_id"),
        "role_name": ego.get("role_name"),
        "frame_id": ego.get("frame_id"),
        "captured_at_utc": ego.get("captured_at_utc"),
        "adapter_path": str(source_path),
        "adapter_sha256": _sha256_file(source_path),
        "adapter_schema": payload.get("schema"),
        "source_task_id": payload.get("source_task_id"),
        "source_run_id": payload.get("source_run_id"),
        "obstacle_point_count": payload.get("obstacle_point_count"),
        "role": "WP3A_LIVE_SNAPSHOT_INPUT",
        "non_claim": (
            "Offline counterfactual pose input only; it is not a live "
            "execution permit or a fresh steering calibration."
        ),
    }
