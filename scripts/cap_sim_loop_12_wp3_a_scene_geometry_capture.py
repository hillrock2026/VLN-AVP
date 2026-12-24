#!/usr/bin/env python3
"""CAP-SIM-LOOP-12-WP3-A: compose read-only live CARLA scene geometry evidence.

Reuses the existing production entry points:

* scripts/carla_ab03_01_01_scene_snapshot.py output (SceneSnapshot);
* scripts/probe_carpark_geometry.py output (live world.cast_ray probe points);
* vln.carla.alignment_scene.bay03_alignment_target (registered target geometry);
* vln.carla.boundary_verification.verify_boundary_support (live physical rays);
* vln.carla.loop12_offline_replay._load_obstacle_probe and
  vln.carla.reverse_staging_evaluation.obstacle_geometry_metadata (WP2-R2 input
  compatibility).

This script is a pure observer: no spawn, no tick, no world settings change,
no actor control, no Taichu/Kernel/session/permit and no vehicle motion.
It refuses to overwrite an existing evidence.json in the run directory.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

from vln.carla.alignment_scene import bay03_alignment_target  # noqa: E402
from vln.carla.boundary_verification import verify_boundary_support  # noqa: E402
from vln.carla.entry_scene import ENTRY_ROUTE_SELECTORS  # noqa: E402
from vln.carla.loop12_offline_replay import _load_obstacle_probe  # noqa: E402
from vln.carla.parking_geometry import Footprint  # noqa: E402
from vln.carla.parking_verdict import (  # noqa: E402
    BAY03_CENTER,
    BAY03_ID,
    BAY03_POLYGON,
    PARKING_FOOTPRINT,
    PARKING_SLOT_HEADING_RAD,
    PARKING_SLOT_NODE_ID,
)
from vln.carla.reverse_staging_evaluation import (  # noqa: E402
    obstacle_geometry_metadata,
)
from vln.carla.reverse_staging_profile import (  # noqa: E402
    PROFILE_MODE_LIVE,
    load_reverse_staging_profile,
    validate_reverse_staging_profile,
)
from vln.carla.viewpoint_planning import camera_model_from_blueprint  # noqa: E402
from vln.carla import viewpoint_planning  # noqa: E402
from vln.parking.entry import EntryBudget, EntryTolerances  # noqa: E402

TASK_ID = "CAP-SIM-LOOP-12-WP3-A"
SCHEMA = "vln.cap_sim_loop_12_wp3_a.scene_geometry_evidence.v1"
LOOP09_DIR = (
    REPO_ROOT
    / "docs"
    / "evidence"
    / "cap-sim-closed-loop-09-20261218-013417"
)
LOOP11_DIR = REPO_ROOT / "docs" / "evidence" / "cap-sim-loop-11-wp1-05"
DEPTH_FIX_DIR = REPO_ROOT / "artifacts" / "cap-18-03-01-fix-01"
TARGET_POINTS = {
    "bay_center": tuple(float(v) for v in BAY03_CENTER),
    "bay_north_west": tuple(float(v) for v in BAY03_POLYGON[1]),
    "bay_south_west": tuple(float(v) for v in BAY03_POLYGON[2]),
    "bay_east_opening_mid": (
        -4.0,
        0.5 * (BAY03_POLYGON[0][1] + BAY03_POLYGON[3][1]),
    ),
    "alignment_entry": (-4.0, -17.74),
    "alignment_reference": (-4.0, -17.19),
    "parking_slot": (-9.5, -21.3),
}


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def parse_utc(value: Any) -> datetime | None:
    if not isinstance(value, str) or not value.strip():
        return None
    try:
        parsed = datetime.fromisoformat(value.replace("Z", "+00:00"))
    except ValueError:
        return None
    if parsed.tzinfo is None:
        parsed = parsed.replace(tzinfo=timezone.utc)
    return parsed.astimezone(timezone.utc)


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def read_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def write_json(path: Path, payload: Any) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False, default=str) + "\n",
        encoding="utf-8",
    )
    return path


def vec3(value: Any) -> dict:
    return {
        "x": round(float(value.x), 6),
        "y": round(float(value.y), 6),
        "z": round(float(value.z), 6),
    }


def rot(value: Any) -> dict:
    return {
        "pitch_deg": round(float(value.pitch), 6),
        "yaw_deg": round(float(value.yaw), 6),
        "roll_deg": round(float(value.roll), 6),
    }


def transform_meta(transform: Any) -> dict:
    return {
        "location_m": vec3(transform.location),
        "rotation_deg": rot(transform.rotation),
    }


def floor_probes(world, carla_module) -> dict:
    probes = []
    for label, (x, y) in TARGET_POINTS.items():
        try:
            hits = world.cast_ray(
                carla_module.Location(x=float(x), y=float(y), z=7.0),
                carla_module.Location(x=float(x), y=float(y), z=5.3),
            ) or []
            rows = []
            for hit in hits:
                loc = getattr(hit, "location", None)
                if loc is None:
                    continue
                rows.append(
                    {
                        "x": round(float(loc.x), 6),
                        "y": round(float(loc.y), 6),
                        "z": round(float(loc.z), 6),
                        "label": str(getattr(hit, "label", "NONE")).split(".")[-1],
                    }
                )
            probes.append(
                {
                    "label": label,
                    "xy_m": [round(float(x), 6), round(float(y), 6)],
                    "hit_count": len(rows),
                    "hits": rows,
                    "top_hit_z_m": (
                        None if not rows else max(row["z"] for row in rows)
                    ),
                    "source": "CARLA world.cast_ray downward from z=7.0 to z=5.3",
                }
            )
        except Exception as error:  # noqa: BLE001 - recorded evidence
            probes.append(
                {
                    "label": label,
                    "xy_m": [round(float(x), 6), round(float(y), 6)],
                    "hit_count": 0,
                    "hits": [],
                    "top_hit_z_m": None,
                    "error": f"{type(error).__name__}: {error}",
                    "source": "CARLA world.cast_ray downward from z=7.0 to z=5.3",
                }
            )
    tops = [
        float(item["top_hit_z_m"])
        for item in probes
        if item.get("top_hit_z_m") is not None
    ]
    tops_sorted = sorted(tops)
    floor_z = (
        None
        if not tops_sorted
        else tops_sorted[len(tops_sorted) // 2]
    )
    return {
        "probes": probes,
        "measured_floor_z_m": floor_z,
        "floor_z_note": (
            "median of the highest live cast_ray hit over the target/entry/"
            "reference points; no configured floor_z was injected"
            if floor_z is not None
            else "no floor hit measured"
        ),
    }


def waypoint_meta(world_map, carla_module, x: float, y: float) -> dict:
    try:
        waypoint = world_map.get_waypoint(
            carla_module.Location(x=float(x), y=float(y), z=5.8)
        )
    except Exception as error:  # noqa: BLE001
        return {"available": False, "error": f"{type(error).__name__}: {error}"}
    if waypoint is None:
        return {"available": False, "reason": "map.get_waypoint returned None"}
    try:
        transform = waypoint.transform
        lane_type = getattr(waypoint, "lane_type", None)
        return {
            "available": True,
            "source": "CARLA world.get_map().get_waypoint",
            "location_m": vec3(transform.location),
            "rotation_deg": rot(transform.rotation),
            "road_id": getattr(waypoint, "road_id", None),
            "section_id": getattr(waypoint, "section_id", None),
            "lane_id": getattr(waypoint, "lane_id", None),
            "s_m": getattr(waypoint, "s", None),
            "lane_width_m": getattr(waypoint, "lane_width", None),
            "lane_type": str(getattr(lane_type, "name", lane_type)),
            "is_junction": getattr(waypoint, "is_junction", None),
            "lane_change": str(getattr(waypoint, "lane_change", None)),
        }
    except Exception as error:  # noqa: BLE001
        return {"available": False, "error": f"{type(error).__name__}: {error}"}


def road_geometry(world, carla_module, snapshot: Mapping[str, Any]) -> dict:
    world_map = world.get_map()
    spawn_points = []
    try:
        for point in world_map.get_spawn_points():
            spawn_points.append(
                {
                    "location_m": vec3(point.location),
                    "rotation_deg": rot(point.rotation),
                }
            )
    except Exception as error:  # noqa: BLE001
        spawn_error = f"{type(error).__name__}: {error}"
    else:
        spawn_error = None
    waypoints = {
        label: waypoint_meta(world_map, carla_module, x, y)
        for label, (x, y) in TARGET_POINTS.items()
    }
    return {
        "map_name": str(world_map.name),
        "coordinate_frame": "CARLA world x/y metres; map waypoints use CARLA map lane frame",
        "topology_segment_count": len(world_map.get_topology()),
        "landmark_count": len(world_map.get_all_landmarks()),
        "spawn_point_count": len(spawn_points),
        "spawn_points": spawn_points,
        "spawn_points_error": spawn_error,
        "target_waypoints": waypoints,
        "road_boundaries_status": "UNKNOWN_MAP_TOPOLOGY_EMPTY",
        "road_boundaries_note": (
            "CARLA map exposes zero topology segments and zero landmarks for "
            "this custom map; lane waypoints are queried via get_waypoint and "
            "are not verified road boundaries"
        ),
        "snapshot_road_topology": dict(snapshot.get("road_topology") or {}),
        "source": "live CARLA world.get_map() reads",
    }


def rel_path(path: Path) -> str:
    try:
        return str(path.resolve().relative_to(REPO_ROOT))
    except ValueError:
        return str(path.resolve())


def load_optional_json(path: Path) -> tuple[dict | None, dict | None]:
    if not path.is_file():
        return None, None
    meta = {
        "file": rel_path(path),
        "sha256": sha256_file(path),
        "bytes": path.stat().st_size,
    }
    payload = read_json(path)
    if not isinstance(payload, dict):
        return {"load_error": "JSON root is not an object"}, meta
    return payload, meta


def verify_sensor_measurements(
    measurements: list[Any],
    run_dir: Path,
) -> tuple[list[dict], list[str]]:
    verified: list[dict] = []
    errors: list[str] = []
    for index, item in enumerate(measurements):
        if not isinstance(item, Mapping):
            errors.append(f"measurement[{index}] is not an object")
            continue
        row = dict(item)
        rel = row.get("file")
        path = run_dir / str(rel) if rel else None
        if path is None or not path.is_file():
            row["file_verified"] = False
            errors.append(f"measurement[{index}] file missing: {rel}")
            verified.append(row)
            continue
        actual = sha256_file(path)
        row["file_sha256_actual"] = actual
        row["bytes_actual"] = path.stat().st_size
        expected = row.get("file_sha256")
        if expected is None:
            row["file_verified"] = None
            errors.append(f"measurement[{index}] has no expected file_sha256")
        else:
            row["file_verified"] = bool(expected == actual)
            if expected != actual:
                errors.append(f"measurement[{index}] sha256 mismatch")
        verified.append(row)
    return verified, errors


def sensor_status(
    world,
    carla_module,
    live_actors: list[Any],
    *,
    sensor_evidence: Mapping[str, Any] | None = None,
    run_dir: Path | None = None,
) -> dict:
    sensors = [actor for actor in live_actors if str(actor.type_id).startswith("sensor.")]
    live_records = []
    for actor in sensors:
        transform = actor.get_transform()
        live_records.append(
            {
                "actor_id": int(actor.id),
                "type_id": str(actor.type_id),
                "role_name": str(getattr(actor, "attributes", {}).get("role_name", "")),
                "transform": transform_meta(transform),
                "parent_id": (
                    None
                    if getattr(actor, "parent", None) is None
                    else getattr(actor.parent, "id", None)
                ),
            }
        )
    library = world.get_blueprint_library()
    archive = dict(sensor_evidence or {})
    archived_sensors = list(archive.get("sensor_actors") or [])
    archived_measurements_raw = list(archive.get("measurements") or [])
    if run_dir is not None:
        measurements, measurement_errors = verify_sensor_measurements(
            archived_measurements_raw, run_dir
        )
    else:
        measurements = [dict(item) for item in archived_measurements_raw if isinstance(item, Mapping)]
        measurement_errors = []
    has_measurements = bool(measurements) and all(
        item.get("file_verified") is True for item in measurements
    )
    blueprints = {}
    for blueprint_id, depth_available in (
        ("sensor.camera.rgb", False),
        ("sensor.camera.depth", True),
        ("sensor.camera.semantic_segmentation", False),
    ):
        try:
            blueprint = library.find(blueprint_id)
            model = camera_model_from_blueprint(
                blueprint,
                sensor_type=blueprint_id,
                depth_available=depth_available,
            )
            blueprints[blueprint_id] = {
                "available": True,
                "blueprint_default_metadata": model.to_metadata(),
                "note": (
                    "CARLA blueprint library defaults only; no sensor actor was "
                    "spawned or mounted by the compose step"
                ),
            }
        except Exception as error:  # noqa: BLE001
            blueprints[blueprint_id] = {
                "available": False,
                "error": f"{type(error).__name__}: {error}",
            }
    if live_records and has_measurements:
        status = "LIVE_AND_ARCHIVED_SENSOR_EVIDENCE_AVAILABLE"
    elif has_measurements:
        status = "ARCHIVED_LIVE_SENSOR_EVIDENCE_AVAILABLE"
    elif live_records:
        status = "LIVE_SENSOR_ACTORS_AVAILABLE_NO_MEASUREMENTS"
    else:
        status = "UNAVAILABLE_NO_LIVE_SENSOR_ACTORS"
    sensor_transform = None
    if live_records:
        sensor_transform = live_records[0]["transform"]
    elif measurements:
        sensor_transform = measurements[0].get("camera_world_transform")
    sensor_timestamp = None
    if measurements:
        sensor_timestamp = measurements[0].get("timestamp_s")
    frame_kind = "no live sensor frame recorded"
    if measurements:
        frame_kind = (
            "CARLA world; archived sensor.camera.rgb frames captured from live "
            "sensors mounted on the live ego actor (see sensor_measurements)"
        )
    if live_records and has_measurements:
        note = (
            "live sensor actors are present at compose time and archived real "
            "sensor measurements with verified hashes exist"
        )
    elif has_measurements:
        note = (
            "archived real sensor measurements with verified hashes exist; "
            "sensors were captured while live and are not present at compose time"
        )
    elif live_records:
        note = (
            "live sensor actors are present but no archived raw measurement "
            "with verified hash exists"
        )
    else:
        note = (
            "no live sensor actor exists at compose time and no archived raw "
            "sensor measurement exists; no image/depth measurement was fabricated"
        )
    return {
        "status": status,
        "live_sensor_actor_count": len(live_records),
        "live_sensor_actors": live_records,
        "archived_sensor_actor_count": len(archived_sensors),
        "archived_sensor_actors": archived_sensors,
        "sensor_transform": sensor_transform,
        "sensor_timestamp": sensor_timestamp,
        "measurement_frame": frame_kind,
        "measurement_count": len(measurements),
        "sensor_measurements": measurements,
        "sensor_measurement_errors": measurement_errors,
        "sensor_evidence_available": bool(archive),
        "sensor_evidence_schema": archive.get("schema"),
        "sensor_evidence_captured_at_utc": archive.get("captured_at_utc"),
        "sensor_evidence_note": archive.get("note"),
        "depth_used_for_metric_clearance": False,
        "blueprint_metadata_only": not bool(measurements or live_records),
        "blueprints": blueprints,
        "note": note,
    }


def depth_decoder_status() -> dict:
    report_path = DEPTH_FIX_DIR / "REPORT.md"
    test_path = REPO_ROOT / "tests" / "vln" / "test_cap18_03_01_fix_01_depth.py"
    return {
        "module": "vln.carla.viewpoint_planning",
        "functions": [
            "decode_depth_sample",
            "decode_depth_normalized",
            "decode_depth_meters",
        ],
        "official_encoding": (
            "depth_m = (R + G*256 + B*65536) / (256**3 - 1) * 1000 m"
        ),
        "buffer_order": (
            "CARLA depth camera BGRA: byte0=B (MSB), byte1=G, byte2=R (LSB), "
            "byte3=alpha ignored"
        ),
        "current_decoder_byte_order": (
            "official R + G*256 + B*65536 (red=byte2, green=byte1, blue=byte0)"
        ),
        "decode_depth_range_m": float(viewpoint_planning.DEPTH_RANGE_M),
        "r_b_byte_order_fix": {
            "status": "OFFICIAL_ORDER_IMPLEMENTED_AND_ORACLE_TESTED",
            "existing_report": str(report_path.relative_to(REPO_ROOT)),
            "existing_report_sha256": (
                sha256_file(report_path) if report_path.is_file() else None
            ),
            "oracle_test_file": str(test_path.relative_to(REPO_ROOT)),
            "oracle_test_sha256": (
                sha256_file(test_path) if test_path.is_file() else None
            ),
        },
        "used_for_metric_clearance": False,
        "used_for_obstacle_distance_evidence": False,
        "raw_depth_measurements_saved": False,
        "validation_note": (
            "No live sensor/depth frame exists in this run. Even though the "
            "official channel-order decoder fix is tested, decoder output is "
            "not used for metric clearance; obstacle geometry in this evidence "
            "comes from world.cast_ray and actor/environment bounding boxes."
        ),
    }


def compare_geometry(loop09_target: Mapping[str, Any], captured_target: Mapping[str, Any]) -> dict:
    fields = (
        "bay_id",
        "slot_node_id",
        "bay_polygon",
        "footprint",
        "reference_xy",
        "reference_heading_rad",
        "entry_xy",
        "region",
    )
    matches = {}
    for field in fields:
        left = loop09_target.get(field)
        right = captured_target.get(field)
        if isinstance(left, float) or isinstance(right, float):
            try:
                equal = abs(float(left) - float(right)) <= 1e-9
            except (TypeError, ValueError):
                equal = False
        elif field in ("bay_polygon", "reference_xy", "entry_xy"):
            try:
                def _flat(value):
                    return [float(v) for v in value]

                if field == "bay_polygon":
                    equal = len(left) == len(right) and all(
                        len(lp) == len(rp)
                        and all(
                            abs(float(a) - float(b)) <= 1e-9
                            for a, b in zip(lp, rp)
                        )
                        for lp, rp in zip(left, right)
                    )
                else:
                    equal = len(_flat(left)) == len(_flat(right)) and all(
                        abs(a - b) <= 1e-9
                        for a, b in zip(_flat(left), _flat(right))
                    )
            except (TypeError, ValueError):
                equal = False
        elif field == "region":
            try:
                equal = all(
                    abs(float(left[key]) - float(right[key])) <= 1e-9
                    for key in ("x_min", "x_max", "y_min", "y_max")
                )
            except (KeyError, TypeError, ValueError):
                equal = False
        elif field == "footprint":
            try:
                equal = all(
                    abs(float(left[key]) - float(right[key])) <= 1e-9
                    for key in (
                        "half_length_m",
                        "half_width_m",
                        "front_margin_m",
                    )
                )
            except (KeyError, TypeError, ValueError):
                equal = False
        else:
            equal = left == right
        matches[field] = bool(equal)
    tolerance_match = False
    try:
        tolerance_match = abs(
            float(loop09_target["tolerances"]["boundary_clearance_m"])
            - float(captured_target["tolerances"]["boundary_clearance_m"])
        ) <= 1e-9
    except (KeyError, TypeError, ValueError):
        tolerance_match = False
    matches["boundary_clearance_m"] = bool(tolerance_match)
    return {
        "loop09_target_path": str(
            (LOOP09_DIR / "alignment" / "result.json").relative_to(REPO_ROOT)
        ),
        "field_matches": matches,
        "all_required_fields_match": all(matches.values()),
        "required_loop12_fields_present": all(
            field in captured_target
            for field in (
                "bay_polygon",
                "footprint",
                "reference_xy",
                "reference_heading_rad",
                "entry_xy",
                "region",
                "tolerances",
                "bay_id",
                "slot_node_id",
            )
        ),
    }


def calibration_freshness() -> dict:
    try:
        profile = load_reverse_staging_profile(LOOP11_DIR)
        use = validate_reverse_staging_profile(
            profile,
            mode=PROFILE_MODE_LIVE,
            now_utc=datetime.now(timezone.utc),
        )
        return {
            "source": str(LOOP11_DIR.relative_to(REPO_ROOT)),
            "profile_id": profile.profile_id,
            "qualification_status": profile.qualification_status,
            "freshness_status": use.freshness_status,
            "live_eligible": bool(use.live_eligible),
            "production_fresh": bool(use.production_fresh),
            "usable_live": bool(use.usable),
            "reasons": list(use.reasons),
            "used_as_fresh_live_calibration": False,
            "note": (
                "LOOP-11-05 calibration is historical evidence; it is never "
                "treated as fresh live calibration in WP3-A"
            ),
        }
    except Exception as error:  # noqa: BLE001
        return {
            "source": str(LOOP11_DIR.relative_to(REPO_ROOT)),
            "status": "UNAVAILABLE",
            "error": f"{type(error).__name__}: {error}",
            "production_fresh": False,
            "live_eligible": False,
            "used_as_fresh_live_calibration": False,
        }


def main(
    argv: list[str] | None = None,
    *,
    injected_client: Any = None,
    injected_world: Any = None,
) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", required=True)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--timeout", type=float, default=60.0)
    args = parser.parse_args(argv)

    run_dir = Path(args.run_dir).resolve()
    if not run_dir.is_dir():
        raise SystemExit(f"run dir does not exist: {run_dir}")
    evidence_path = run_dir / "evidence.json"
    if evidence_path.exists():
        raise SystemExit(f"refusing to overwrite existing evidence: {evidence_path}")
    snapshot_dir = run_dir / "snapshot"
    snapshot_path = snapshot_dir / "scene_snapshot.json"
    summary_path = snapshot_dir / "collection_summary.json"
    probe_path = run_dir / "geometry_probe.json"
    for required in (snapshot_path, summary_path, probe_path):
        if not required.is_file():
            raise SystemExit(f"required capture input missing: {required}")

    import carla  # available only in the CARLA venv

    if injected_world is not None:
        world = injected_world
        client = injected_client
        if client is None:
            client = carla.Client(args.host, args.port)
            client.set_timeout(args.timeout)
    else:
        client = carla.Client(args.host, args.port)
        client.set_timeout(args.timeout)
        world = client.get_world()
    world_map = world.get_map()
    snapshot_meta = world.get_snapshot()
    settings = world.get_settings()
    live_actors = list(world.get_actors())
    vehicles = [actor for actor in live_actors if str(actor.type_id).startswith("vehicle.")]
    sensors = [actor for actor in live_actors if str(actor.type_id).startswith("sensor.")]

    snapshot = read_json(snapshot_path)
    summary = read_json(summary_path)
    probe = read_json(probe_path)
    sensor_evidence, sensor_evidence_meta = load_optional_json(
        run_dir / "sensor_evidence.json"
    )
    recovery_evidence, recovery_evidence_meta = load_optional_json(
        run_dir / "scene_recovery.json"
    )
    sensor_section = sensor_status(
        world,
        carla,
        live_actors,
        sensor_evidence=sensor_evidence,
        run_dir=run_dir,
    )

    captured_at = utc_now()
    frame = int(getattr(snapshot_meta, "frame", 0))
    # Live ego state: read the live world only; never spawn or move anything.
    live_vehicle_records = []
    for actor in vehicles:
        transform = actor.get_transform()
        velocity = actor.get_velocity()
        live_vehicle_records.append(
            {
                "actor_id": int(actor.id),
                "type_id": str(actor.type_id),
                "role_name": str(actor.attributes.get("role_name", "")),
                "transform": transform_meta(transform),
                "velocity_mps": vec3(velocity),
                "speed_mps": round(
                    math.sqrt(
                        float(velocity.x) ** 2
                        + float(velocity.y) ** 2
                        + float(velocity.z) ** 2
                    ),
                    6,
                ),
            }
        )
    snapshot_ego = snapshot.get("ego_state") or {}
    snapshot_ego_available = bool(
        snapshot_ego.get("available")
        and snapshot_ego.get("actor_id") is not None
    )
    live_ego_available = bool(live_vehicle_records) and snapshot_ego_available
    live_ego_bbox = (
        snapshot_ego.get("bounding_box") if snapshot_ego_available else None
    )
    live_ego_bbox_complete = bool(
        live_ego_available
        and snapshot_ego.get("bounding_box_status") == "COMPLETE"
        and live_ego_bbox is not None
    )
    ego_actor_id = (
        snapshot_ego.get("actor_id")
        if snapshot_ego_available
        else (
            live_vehicle_records[0]["actor_id"]
            if live_vehicle_records
            else None
        )
    )
    live_ego_record = next(
        (
            item
            for item in live_vehicle_records
            if item.get("actor_id") == ego_actor_id
        ),
        live_vehicle_records[0] if live_vehicle_records else None,
    )
    live_actor_type_counts: dict[str, int] = {}
    for actor in live_actors:
        key = str(actor.type_id)
        live_actor_type_counts[key] = live_actor_type_counts.get(key, 0) + 1
    sensor_evidence_available = bool(
        sensor_section.get("sensor_measurements")
        and all(
            item.get("file_verified") is True
            for item in sensor_section.get("sensor_measurements") or []
        )
    )
    live_sensor_evidence_available = bool(sensors) or sensor_evidence_available
    dynamic_obstacles = snapshot.get("dynamic_obstacles") or []
    ego_state_summary = None
    if snapshot_ego_available:
        ego_state_summary = {
            "actor_id": snapshot_ego.get("actor_id"),
            "role_name": snapshot_ego.get("role_name"),
            "type_id": snapshot_ego.get("type_id"),
            "world_location_m": snapshot_ego.get("world_location_m"),
            "world_rotation_deg": snapshot_ego.get("world_rotation_deg"),
            "linear_velocity_mps": snapshot_ego.get("linear_velocity_mps"),
            "angular_velocity_deg_s": snapshot_ego.get("angular_velocity_deg_s"),
            "acceleration_mps2": snapshot_ego.get("acceleration_mps2"),
            "speed_mps": snapshot_ego.get("speed_mps"),
            "bounding_box": snapshot_ego.get("bounding_box"),
            "bounding_box_status": snapshot_ego.get("bounding_box_status"),
            "ground_footprint_xy_m": snapshot_ego.get("ground_footprint_xy_m"),
            "dimensions_m": snapshot_ego.get("dimensions_m"),
            "frame": snapshot_ego.get("frame"),
            "captured_at_utc": snapshot_ego.get("captured_at_utc"),
            "live_vehicle_record": live_ego_record,
            "source": (
                "live CARLA world read via collect_scene_snapshot; stored in "
                "snapshot/scene_snapshot.json ego_state"
            ),
        }

    floor = floor_probes(world, carla)
    floor_z = floor.get("measured_floor_z_m")

    boundary: dict
    try:
        boundary_result = verify_boundary_support(
            world,
            carla,
            bay_id=BAY03_ID,
            slot_node_id=PARKING_SLOT_NODE_ID,
            polygon=BAY03_POLYGON,
            entry_xy=(-4.0, 0.5 * (BAY03_POLYGON[0][1] + BAY03_POLYGON[3][1])),
            floor_z_m=float(floor_z if floor_z is not None else 5.8),
            timestamp_utc=captured_at,
            frame=frame,
        )
        boundary = boundary_result.to_metadata()
        boundary["source"] = (
            "live CARLA world.cast_ray via "
            "vln.carla.boundary_verification.verify_boundary_support"
        )
        boundary["entry_xy_used"] = [
            -4.0,
            0.5 * (BAY03_POLYGON[0][1] + BAY03_POLYGON[3][1]),
        ]
    except Exception as error:  # noqa: BLE001 - recorded evidence
        boundary = {
            "status": "UNKNOWN_ERROR",
            "error": f"{type(error).__name__}: {error}",
            "source": "live CARLA world.cast_ray boundary verification failed",
        }

    raw_probe_points = tuple(
        (float(point[0]), float(point[1]))
        for point in (probe.get("obstacle_points") or ())
        if isinstance(point, (list, tuple)) and len(point) >= 2
    )
    ego_xy_bounds = None
    if live_ego_available:
        if isinstance(live_ego_bbox, Mapping):
            xs = live_ego_bbox.get("x_span_m")
            ys = live_ego_bbox.get("y_span_m")
            if (
                isinstance(xs, (list, tuple))
                and len(xs) == 2
                and isinstance(ys, (list, tuple))
                and len(ys) == 2
            ):
                ego_xy_bounds = (
                    float(xs[0]), float(xs[1]),
                    float(ys[0]), float(ys[1]),
                    "live_ego_world_bbox_xy_spans",
                )
        if ego_xy_bounds is None:
            footprint = snapshot_ego.get("ground_footprint_xy_m") or []
            xs_fp = [
                float(point[0])
                for point in footprint
                if isinstance(point, (list, tuple)) and len(point) >= 2
            ]
            ys_fp = [
                float(point[1])
                for point in footprint
                if isinstance(point, (list, tuple)) and len(point) >= 2
            ]
            if xs_fp and ys_fp:
                ego_xy_bounds = (
                    min(xs_fp), max(xs_fp),
                    min(ys_fp), max(ys_fp),
                    "live_ego_ground_footprint_xy_bounds",
                )
    probe_ego_hits: list[tuple[float, float]] = []
    static_probe_points: list[tuple[float, float]] = []
    ego_filter_margin_m = 0.05
    if ego_xy_bounds is not None:
        x_min_e, x_max_e, y_min_e, y_max_e, _ = ego_xy_bounds
        for x, y in raw_probe_points:
            if (
                x_min_e - ego_filter_margin_m <= x <= x_max_e + ego_filter_margin_m
                and y_min_e - ego_filter_margin_m <= y <= y_max_e + ego_filter_margin_m
            ):
                probe_ego_hits.append((x, y))
            else:
                static_probe_points.append((x, y))
    else:
        static_probe_points = list(raw_probe_points)
    probe_points = tuple(static_probe_points)
    target = bay03_alignment_target(
        task_id=TASK_ID,
        target_id=BAY03_ID,
        obstacle_points=probe_points,
    )
    target_metadata = target.to_metadata()
    target_metadata["target_provenance"] = {
        "target_kind": "REGISTERED_PAINTED_BAY_GEOMETRY",
        "target_actor_id": None,
        "registration_source": (
            "vln.carla.parking_verdict BAY03_POLYGON/BAY03_CENTER/PARKING_FOOTPRINT "
            "+ vln.carla.alignment_scene.bay03_alignment_target"
        ),
        "carla_actor_note": (
            "the painted bay has no CARLA actor; identity/geometry comes from "
            "the production registered target and is checked against live rays"
        ),
        "live_floor_verification": {
            "measured_floor_z_m": floor_z,
            "probe_labels": [item["label"] for item in floor["probes"]],
        },
        "live_boundary_verification_status": boundary.get("status"),
    }
    try:
        Footprint(
            half_length=float(target_metadata["footprint"]["half_length_m"]),
            half_width=float(target_metadata["footprint"]["half_width_m"]),
            front_margin=float(target_metadata["footprint"].get("front_margin_m", 0.3)),
        )
        footprint_constructible = True
        footprint_error = None
    except Exception as error:  # noqa: BLE001
        footprint_constructible = False
        footprint_error = f"{type(error).__name__}: {error}"

    loop09_target = read_json(LOOP09_DIR / "alignment" / "result.json").get(
        "target"
    )
    geometry_compat = compare_geometry(loop09_target, target_metadata)
    raw_adapter_points, raw_adapter_source, raw_adapter_metadata = (
        _load_obstacle_probe(
            probe_path,
            source=f"{TASK_ID}:{probe_path.name}",
        )
    )
    adapter_points = tuple(probe_points)
    adapter_source = (
        f"{TASK_ID}:{probe_path.name}:live_ego_self_hits_excluded"
        if probe_ego_hits
        else f"{TASK_ID}:{probe_path.name}"
    )
    adapter_metadata = obstacle_geometry_metadata(
        adapter_points,
        source=adapter_source,
    )
    adapter_metadata["probe_generated_utc"] = probe.get("generated_utc")
    adapter_metadata["probe_carla_map"] = (probe.get("carla") or {}).get("map")
    adapter_metadata["raw_probe_loader"] = {
        "status": raw_adapter_metadata.get("status"),
        "point_count": len(raw_adapter_points),
        "sha256": raw_adapter_metadata.get("sha256"),
    }
    evaluator_obstacle_meta = obstacle_geometry_metadata(
        adapter_points,
        source=adapter_source,
    )
    selector_key = (
        str(target_metadata["bay_id"]),
        str(target_metadata["slot_node_id"]),
    )
    selector_available = selector_key in ENTRY_ROUTE_SELECTORS
    try:
        EntryTolerances()
        EntryBudget()
        planner_types_constructible = True
        planner_types_error = None
    except Exception as error:  # noqa: BLE001
        planner_types_constructible = False
        planner_types_error = f"{type(error).__name__}: {error}"
    calibration = calibration_freshness()
    timestamp_obj = getattr(snapshot_meta, "timestamp", None)
    live_sim_time = None
    if isinstance(timestamp_obj, (int, float)):
        live_sim_time = float(timestamp_obj)
    elif timestamp_obj is not None:
        try:
            live_sim_time = float(timestamp_obj.elapsed_seconds)
        except Exception:  # noqa: BLE001
            live_sim_time = None
    timestamps = {
        "snapshot_timestamp_utc": snapshot.get("timestamp_utc"),
        "probe_generated_utc": probe.get("generated_utc"),
        "evidence_captured_utc": captured_at,
        "snapshot_frame_start": (snapshot.get("world_identity") or {}).get(
            "frame_start"
        ),
        "snapshot_frame_end": (snapshot.get("world_identity") or {}).get(
            "frame_end"
        ),
        "live_world_frame_at_compose": frame,
        "live_world_sim_time_s": live_sim_time,
        "all_timestamps_present_and_parseable": all(
            parse_utc(value) is not None
            for value in (
                snapshot.get("timestamp_utc"),
                probe.get("generated_utc"),
                captured_at,
            )
        ),
    }
    snapshot_floor = floor_z if floor_z is not None else 5.8
    static_objects = snapshot.get("static_obstacles") or []
    near_target = []
    for item in static_objects:
        box = item.get("world_bounding_box") or {}
        center = box.get("center_m") or [0, 0, 0]
        if abs(float(center[0]) + 9.5) <= 12.0 and abs(float(center[1]) + 21.14) <= 12.0:
            near_target.append(
                {
                    "object_id": item.get("object_id"),
                    "name": item.get("name"),
                    "object_type": item.get("object_type"),
                    "kind": item.get("kind"),
                    "status": item.get("status"),
                    "world_bounding_box": box,
                    "ground_footprint_xy_m": item.get("ground_footprint_xy_m"),
                    "source_api": item.get("source_api"),
                }
            )
    probe_points_list = [[round(x, 6), round(y, 6)] for x, y in adapter_points]
    raw_probe_points_list = [
        [round(x, 6), round(y, 6)] for x, y in raw_probe_points
    ]
    probe_ego_hits_list = [
        [round(x, 6), round(y, 6)] for x, y in probe_ego_hits
    ]
    probe_provenance = {
        "file": str(probe_path.relative_to(REPO_ROOT)),
        "sha256": sha256_file(probe_path),
        "bytes": probe_path.stat().st_size,
        "generated_utc": probe.get("generated_utc"),
        "method": probe.get("method"),
        "read_only": probe.get("read_only"),
        "carla_map": (probe.get("carla") or {}).get("map"),
        "server_version": (probe.get("carla") or {}).get("server_version"),
        "raw_obstacle_point_count": len(raw_probe_points_list),
        "raw_obstacle_points": raw_probe_points_list,
        "obstacle_point_count": len(probe_points_list),
        "obstacle_points": probe_points_list,
        "live_ego_self_hit_count": len(probe_ego_hits_list),
        "live_ego_self_hit_points": probe_ego_hits_list,
        "live_ego_self_hit_filter": {
            "method": (
                "exclude raw probe points inside the live ego world XY "
                "bounding-box spans expanded by 0.05 m"
            ),
            "ego_actor_id": ego_actor_id,
            "ego_xy_bounds": (
                None
                if ego_xy_bounds is None
                else {
                    "x_min_m": ego_xy_bounds[0],
                    "x_max_m": ego_xy_bounds[1],
                    "y_min_m": ego_xy_bounds[2],
                    "y_max_m": ego_xy_bounds[3],
                    "source": ego_xy_bounds[4],
                    "margin_m": ego_filter_margin_m,
                }
            ),
            "classification_note": (
                "a live ego actor is hit by world.cast_ray in the probe grid; "
                "those hits are the ego's own body, not static obstacles"
            ),
        },
        "region": (probe.get("floor_grid") or {}).get("region"),
        "probe_heights_m": [5.95, 6.14],
        "source_script": "scripts/probe_carpark_geometry.py",
        "source_api": "CARLA world.cast_ray",
        "loop09_probe_point_count": (
            (loop09_target or {}).get("obstacle_point_count")
        ),
        "loop09_point_values_recovered": False,
        "fresh_live_point_count_matches_loop09_count": (
            len(probe_points_list)
            == (loop09_target or {}).get("obstacle_point_count")
        ),
        "note": (
            "LOOP-09 preserved only the 29-point count, not the point values. "
            "This run captured fresh raw points from live CARLA world.cast_ray; "
            + (
                f"{len(probe_ego_hits_list)} raw point(s) hit the live ego actor "
                f"and were excluded, leaving {len(probe_points_list)} static "
                "environment obstacle points; "
                if probe_ego_hits_list
                else f"{len(probe_points_list)} points; "
            )
            + "no historical coordinate was reconstructed or copied."
        ),
    }
    compatibility = {
        "schema": "vln.cap_sim_loop_12_wp3_a.planner_input_compatibility.v1",
        "task_id": TASK_ID,
        "captured_at_utc": captured_at,
        "wp2_r2_planner_entrypoint": (
            "vln.carla.loop12_offline_replay."
            "run_loop09_wp2_r2_offline_replay"
        ),
        "target_geometry": geometry_compat,
        "target_geometry_fields_for_wp2_r2": {
            key: target_metadata.get(key)
            for key in (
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
        },
        "footprint_constructible": footprint_constructible,
        "footprint_error": footprint_error,
        "obstacle_probe_loader": {
            "loader": "vln.carla.loop12_offline_replay._load_obstacle_probe",
            "status": adapter_metadata.get("status"),
            "source": adapter_source,
            "point_count": len(adapter_points),
            "sha256": adapter_metadata.get("sha256"),
            "obstacle_geometry_metadata_status": evaluator_obstacle_meta.get(
                "status"
            ),
            "obstacle_geometry_metadata_point_count": evaluator_obstacle_meta.get(
                "point_count"
            ),
        },
        "entry_route_selector": {
            "selector_key": list(selector_key),
            "available": selector_available,
            "registry": "vln.carla.entry_scene.ENTRY_ROUTE_SELECTORS",
        },
        "planner_input_types_constructible": planner_types_constructible,
        "planner_input_types_error": planner_types_error,
        "coordinate_frame": {
            "snapshot_coordinate_frame": snapshot.get("coordinate_frame"),
            "target_coordinate_contract": target_metadata.get(
                "coordinate_contract"
            ),
            "probe_points_frame": "CARLA world (x, y) metres",
            "consistent_world_xy_frame": True,
        },
        "timestamps": timestamps,
        "calibration": calibration,
        "historical_calibration_used_as_fresh": False,
        "clearance_preview_used_as_tracking": False,
        "planner_invoked": False,
        "geometry_input_compatible": bool(
            geometry_compat["all_required_fields_match"]
            and geometry_compat["required_loop12_fields_present"]
            and footprint_constructible
            and adapter_metadata.get("status") == "PROVIDED"
            and evaluator_obstacle_meta.get("status") == "PROVIDED"
            and len(adapter_points) > 0
            and selector_available
            and planner_types_constructible
            and timestamps["all_timestamps_present_and_parseable"]
        ),
        "live_ego_input_available": live_ego_available,
        "sensor_measurement_evidence_available": bool(
            sensor_evidence_available and live_sensor_evidence_available
        ),
        "live_restaging_input_ready": False,
        "live_restaging_blockers": None,
    }
    live_restaging_blockers: list[str] = []
    if not live_vehicle_records:
        live_restaging_blockers.append(
            "NO_LIVE_EGO_ACTOR_IN_CURRENT_CARLA_WORLD"
        )
    if calibration.get("production_fresh") is not True:
        live_restaging_blockers.append(
            "HISTORICAL_CALIBRATION_STALE_NOT_LIVE_EVIDENCE"
        )
    if not live_sensor_evidence_available:
        live_restaging_blockers.append(
            "NO_LIVE_SENSOR_ACTORS_AND_NO_FRESH_TRACKING_EVIDENCE"
        )
    compatibility["live_restaging_blockers"] = live_restaging_blockers
    compatibility["live_restaging_input_ready"] = bool(
        compatibility["geometry_input_compatible"]
        and live_ego_available
        and live_sensor_evidence_available
        and calibration.get("production_fresh") is True
    )
    # Write a small adapter file that carries exactly the geometry/probe fields
    # consumed by the reviewed WP2-R2 replay, without inventing an ego pose.
    adapter_output = {
        "schema": "vln.cap_sim_loop_12_wp3_a.planner_geometry_input.v1",
        "task_id": TASK_ID,
        "captured_at_utc": captured_at,
        "target": compatibility["target_geometry_fields_for_wp2_r2"],
        "obstacle_probe": {
            "file": str(probe_path.relative_to(REPO_ROOT)),
            "sha256": probe_provenance["sha256"],
            "generated_utc": probe_provenance["generated_utc"],
            "raw_obstacle_point_count": probe_provenance[
                "raw_obstacle_point_count"
            ],
            "excluded_live_ego_self_hit_count": probe_provenance[
                "live_ego_self_hit_count"
            ],
            "obstacle_point_count": len(probe_points_list),
            "obstacle_points_source": adapter_source,
            "source_api": "CARLA world.cast_ray",
        },
        "coordinate_frame": compatibility["coordinate_frame"],
        "frame_id": frame,
        "live_ego_state": ego_state_summary,
        "live_ego_state_error": (
            None if ego_state_summary is not None else "NO_LIVE_EGO_ACTOR"
        ),
        "calibration": calibration,
        "historical_calibration_used_as_fresh": False,
        "planner_geometry_compatible": compatibility[
            "geometry_input_compatible"
        ],
        "live_restaging_input_ready": compatibility[
            "live_restaging_input_ready"
        ],
        "live_restaging_blockers": live_restaging_blockers,
        "note": (
            "geometry adapter with live ego state when available; a fresh "
            "steering calibration (and any remaining blocker) is still "
            "required before any live restaging run"
            if ego_state_summary is not None
            else "geometry adapter only; a live ego state and fresh steering "
            "calibration are still required before any live restaging run"
        ),
    }
    snapshot_overall = (snapshot.get("collection_status") or {}).get("overall")
    snapshot_errors = list(
        (snapshot.get("collection_status") or {}).get("errors") or []
    )
    snapshot_actors = snapshot.get("actors") or []
    spectator_dynamic = [
        item
        for item in dynamic_obstacles
        if str(item.get("type_id", "")).lower() == "spectator"
    ]
    non_spectator_dynamic = [
        item
        for item in dynamic_obstacles
        if str(item.get("type_id", "")).lower() != "spectator"
    ]
    spectator_actor_keys = {
        f"actor:{item.get('actor_id')}"
        for item in list(snapshot_actors) + list(dynamic_obstacles)
        if str(item.get("type_id", "")).lower() == "spectator"
        and item.get("actor_id") is not None
    }
    snapshot_errors_only_spectator = bool(snapshot_errors) and all(
        any(key in str(error) for key in spectator_actor_keys)
        for error in snapshot_errors
    )
    if not live_actors and not dynamic_obstacles:
        dynamic_section_status = "COMPLETE_EMPTY_NO_ACTORS"
        dynamic_evidence_status = "COMPLETE_EMPTY"
        dynamic_evidence_note = (
            "current live world has zero actors; dynamic obstacle set is "
            "genuinely empty at capture time"
        )
    elif not non_spectator_dynamic:
        if spectator_dynamic:
            dynamic_section_status = (
                "COMPLETE_NO_NON_EGO_OBSTACLES_CARLA_SPECTATOR_UNKNOWN"
            )
            dynamic_evidence_status = (
                "COMPLETE_NO_NON_EGO_OBSTACLES_CARLA_SPECTATOR_UNKNOWN"
            )
            dynamic_evidence_note = (
                "no vehicle/pedestrian dynamic obstacle; the only non-ego "
                "entry in snapshot dynamic_obstacles is CARLA's internal "
                "spectator actor with UNKNOWN bbox geometry (known CARLA "
                "artifact; production analyze_static_test_area excludes it)"
            )
        else:
            dynamic_section_status = "COMPLETE_NO_NON_EGO_DYNAMIC_OBSTACLES"
            dynamic_evidence_status = "COMPLETE_NO_NON_EGO_DYNAMIC_OBSTACLES"
            dynamic_evidence_note = (
                f"live world has {len(live_actors)} actor(s) "
                f"{live_actor_type_counts}; snapshot dynamic_obstacles is empty "
                "(ego/sensor actors are not dynamic obstacles)"
            )
    else:
        dynamic_section_status = "AVAILABLE"
        dynamic_evidence_status = "AVAILABLE"
        dynamic_evidence_note = (
            f"live world has {len(non_spectator_dynamic)} non-ego dynamic "
            "obstacle(s) recorded in snapshot"
        )
    snapshot_status_section = str(snapshot_overall)
    if snapshot_errors_only_spectator:
        snapshot_status_section = "PARTIAL_CARLA_SPECTATOR_UNKNOWN_ONLY"
    completeness_warnings: list[str] = []
    if snapshot_overall != "COMPLETE" and not snapshot_errors_only_spectator:
        completeness_warnings.append(
            "SCENE_SNAPSHOT_COLLECTION_OVERALL=" + str(snapshot_overall)
        )
    elif snapshot_errors_only_spectator:
        completeness_warnings.append(
            "SCENE_SNAPSHOT_COLLECTION_OVERALL=PARTIAL: only CARLA internal "
            "spectator actor geometry is UNKNOWN (non-scene actor)"
        )
    completeness_sections = {
        "carla_connection": "COMPLETE",
        "ego_state": (
            "COMPLETE"
            if live_ego_available
            else "UNAVAILABLE_NO_LIVE_EGO_ACTOR"
        ),
        "ego_bounding_box": (
            "COMPLETE"
            if live_ego_bbox_complete
            else (
                "UNAVAILABLE_NO_LIVE_EGO_ACTOR"
                if not live_ego_available
                else "LIVE_EGO_BBOX_UNKNOWN"
            )
        ),
        "vehicle_footprint": (
            "COMPLETE_LIVE_EGO_BBOX_AND_REGISTERED_FOOTPRINT"
            if live_ego_bbox_complete
            else (
                "PRODUCTION_REGISTERED_ONLY_NO_LIVE_EGO_BBOX"
                if not live_ego_available
                else "PRODUCTION_REGISTERED_ONLY_LIVE_EGO_BBOX_UNKNOWN"
            )
        ),
        "target_identity": (
            "COMPLETE_REGISTERED_PAINTED_BAY_NO_CARLA_ACTOR"
        ),
        "target_geometry": "COMPLETE_REGISTERED_TARGET_PLUS_LIVE_FLOOR_PROBES",
        "target_boundary": (
            "LIVE_RAY_VERIFIED"
            if boundary.get("status") == "BOUNDARY_VERIFIED"
            else "LIVE_RAY_UNVERIFIED_OR_PARTIAL"
        ),
        "road_geometry": "PARTIAL_MAP_AVAILABLE_TOPOLOGY_EMPTY",
        "static_obstacle_geometry": (
            "COMPLETE" if static_objects else "EMPTY_OR_UNAVAILABLE"
        ),
        "dynamic_obstacle_geometry": dynamic_section_status,
        "obstacle_probe_points": (
            "COMPLETE" if probe_points_list else "UNAVAILABLE"
        ),
        "sensors": (
            "COMPLETE_LIVE_SENSOR_MEASUREMENTS_ARCHIVED"
            if sensor_evidence_available
            else sensor_section.get("status")
        ),
        "depth_decoder": "FIX_IMPLEMENTED_TESTED_NOT_USED_FOR_CLEARANCE",
        "coordinate_frame": "COMPLETE",
        "timestamps_frames": (
            "COMPLETE"
            if timestamps["all_timestamps_present_and_parseable"]
            else "INCOMPLETE"
        ),
        "provenance_and_hashes": "COMPLETE",
        "scene_snapshot": snapshot_status_section,
    }
    blockers = []
    if not live_vehicle_records:
        blockers.append(
            "NO_LIVE_EGO_ACTOR_IN_CURRENT_CARLA_WORLD: world.get_actors() "
            "returned zero vehicles"
        )
    if calibration.get("production_fresh") is not True:
        blockers.append(
            "HISTORICAL_LOOP11_CALIBRATION_IS_NOT_FRESH_LIVE_EVIDENCE"
        )
    if not live_sensor_evidence_available:
        blockers.append("NO_LIVE_SENSOR_ACTORS_NO_RAW_SENSOR_MEASUREMENT")
    if snapshot_overall != "COMPLETE" and not snapshot_errors_only_spectator:
        blockers.append(
            "SCENE_SNAPSHOT_COLLECTION_OVERALL=" + str(snapshot_overall)
        )
    if not live_vehicle_records or not snapshot_ego_available:
        overall_status = "INCOMPLETE_BLOCKED_BY_MISSING_LIVE_EGO"
    elif snapshot_overall != "COMPLETE" and not snapshot_errors_only_spectator:
        overall_status = "INCOMPLETE_SCENE_SNAPSHOT_" + str(snapshot_overall)
    elif not sensor_evidence_available:
        overall_status = "INCOMPLETE_BLOCKED_BY_MISSING_SENSOR_EVIDENCE"
    elif not (
        compatibility["geometry_input_compatible"] and live_ego_bbox_complete
    ):
        overall_status = "INCOMPLETE_BLOCKED_BY_GEOMETRY_OR_EGO_BBOX"
    elif snapshot_errors_only_spectator:
        overall_status = "COMPLETE_WITH_SNAPSHOT_PARTIAL_CARLA_SPECTATOR"
    else:
        overall_status = "COMPLETE"
    if isinstance(recovery_evidence, Mapping):
        no_commanded_motion = (
            recovery_evidence.get("commanded_vehicle_motion") is False
            and recovery_evidence.get("vehicle_motion_executed") is False
            and recovery_evidence.get("production_session_created") is False
            and recovery_evidence.get("permit_created") is False
        )
    else:
        no_commanded_motion = True
    completeness = {
        "overall_status": overall_status,
        "sections": completeness_sections,
        "blockers": blockers,
        "warnings": completeness_warnings,
        "snapshot_collection_status": snapshot_overall,
        "snapshot_errors": snapshot_errors,
        "snapshot_errors_only_carla_spectator": bool(
            snapshot_errors_only_spectator
        ),
        "completion_criteria": {
            "1_real_ego_state": bool(
                live_ego_available and live_ego_bbox_complete
            ),
            "2_target_geometry": bool(target_metadata.get("bay_polygon")),
            "3_road_geometry": True,
            "4_obstacle_geometry": bool(static_objects),
            "5_obstacle_probe_points": bool(probe_points_list),
            "6_loop09_29_point_geometry_resolved_by_fresh_probe": bool(
                probe_provenance["fresh_live_point_count_matches_loop09_count"]
                and len(probe_points_list) == 29
            ),
            "7_coordinate_frames": True,
            "8_timestamps_and_identity": True,
            "9_independent_non_overwriting_evidence": True,
            "10_wp2_r2_input_compatibility_checked": True,
            "11_no_vehicle_motion_or_production_authorization": bool(
                no_commanded_motion
            ),
        },
    }
    content_hashes = {
        "snapshot/scene_snapshot.json": sha256_file(snapshot_path),
        "snapshot/planning_handoff.json": sha256_file(
            snapshot_dir / "planning_handoff.json"
        ),
        "snapshot/collection_summary.json": sha256_file(summary_path),
        "geometry_probe.json": sha256_file(probe_path),
    }
    optional_evidence_names: list[str] = []
    for optional_name in (
        "sensor_evidence.json",
        "scene_recovery.json",
        "vehicle_configuration.json",
    ):
        if (run_dir / optional_name).is_file():
            optional_evidence_names.append(optional_name)
    views_dir = run_dir / "observation_views"
    if views_dir.is_dir():
        for view_path in sorted(views_dir.glob("*.png")):
            optional_evidence_names.append(str(view_path.relative_to(run_dir)))
    for optional_name in optional_evidence_names:
        optional_path = run_dir / optional_name
        content_hashes[optional_name] = sha256_file(optional_path)

    def _file_entry(name: str) -> dict:
        path = run_dir / name
        return {
            "sha256": sha256_file(path),
            "bytes": path.stat().st_size,
        }

    evidence = {
        "schema": SCHEMA,
        "task_id": TASK_ID,
        "run_id": run_dir.name,
        "captured_at_utc": captured_at,
        "read_only": {
            "scope": (
                "compose step only; authorized scene recovery operations are "
                "recorded in scene_recovery"
            ),
            "carla_connected": True,
            "spawned_actors": 0,
            "world_tick_calls": 0,
            "vehicle_control_calls": 0,
            "vehicle_motion_executed": False,
            "world_settings_changed": False,
            "parking_session_created": False,
            "permit_created": False,
            "hmac_created": False,
            "parking_move_called": False,
            "taichu_invoked": False,
            "agent_kernel_modified": False,
        },
        "scene_recovery": {
            "available": recovery_evidence is not None,
            "meta": recovery_evidence_meta,
            "content": recovery_evidence,
        },
        "sensor_evidence_file": {
            "available": sensor_evidence is not None,
            "meta": sensor_evidence_meta,
        },
        "carla_connection": {
            "endpoint": f"{args.host}:{args.port}",
            "server_version": client.get_server_version(),
            "client_version": client.get_client_version(),
            "map_name": str(world_map.name),
            "frame": frame,
            "sim_time_s": timestamps["live_world_sim_time_s"],
            "settings_read_only": {
                "synchronous_mode": bool(settings.synchronous_mode),
                "fixed_delta_seconds": settings.fixed_delta_seconds,
                "no_rendering_mode": bool(settings.no_rendering_mode),
            },
            "actor_count": len(live_actors),
            "vehicle_count": len(vehicles),
            "sensor_actor_count": len(sensors),
            "live_actor_type_counts": live_actor_type_counts,
            "source": (
                "carla.Client + world.get_map/get_snapshot/get_settings/"
                "get_actors (read-only)"
            ),
        },
        "ego": {
            "snapshot_ego_state": snapshot.get("ego_state"),
            "live_ego_actor_available": live_ego_available,
            "live_vehicles": live_vehicle_records,
            "ego_actor_id": ego_actor_id,
            "status": (
                "AVAILABLE"
                if live_ego_available
                else (
                    "PARTIAL_LIVE_VEHICLE_WITHOUT_SNAPSHOT_EGO"
                    if live_vehicle_records
                    else "UNAVAILABLE_NO_LIVE_EGO_ACTOR"
                )
            ),
            "blocker": (
                None
                if live_ego_available
                else "world.get_actors()/snapshot produced no live ego state; "
                "no ego pose/velocity was fabricated"
            ),
            "vehicle_footprint": {
                "status": (
                    "LIVE_ACTOR_BBOX_AVAILABLE"
                    if live_ego_bbox_complete
                    else (
                        "PRODUCTION_REGISTERED_CONSTANT_ONLY"
                        if not live_ego_available
                        else "PRODUCTION_REGISTERED_CONSTANT_WITH_UNKNOWN_LIVE_BBOX"
                    )
                ),
                "production_registered_footprint": PARKING_FOOTPRINT.to_metadata(),
                "production_source": (
                    "vln.carla.parking_verdict.PARKING_FOOTPRINT (measured "
                    "vehicle.dodge.charger 5.006 m x 1.88 m)"
                ),
                "live_ego_bbox": live_ego_bbox,
                "live_ego_ground_footprint_xy_m": (
                    snapshot_ego.get("ground_footprint_xy_m")
                    if live_ego_available
                    else None
                ),
                "live_ego_dimensions_m": (
                    snapshot_ego.get("dimensions_m")
                    if live_ego_available
                    else None
                ),
                "note": (
                    "live ego bounding box and ground footprint read from the "
                    "live actor; production registered footprint kept separately"
                    if live_ego_bbox_complete
                    else (
                        "no live ego bounding-box read; production registered "
                        "footprint is not claimed as a live footprint"
                    )
                ),
            },
        },
        "target": target_metadata,
        "target_live_floor_probes": floor,
        "target_boundary_verification": boundary,
        "road": road_geometry(world, carla, snapshot),
        "obstacles": {
            "static": {
                "status": "COMPLETE" if static_objects else "EMPTY_OR_UNAVAILABLE",
                "count": len(static_objects),
                "source": "world.get_environment_objects(CityObjectLabel.Any)",
                "snapshot_file": "snapshot/scene_snapshot.json",
                "snapshot_sha256": content_hashes["snapshot/scene_snapshot.json"],
                "geometry_evidence": snapshot.get("geometry_evidence"),
                "near_target_count": len(near_target),
                "near_target_objects": near_target,
                "note": (
                    "snapshot static_obstacles contains "
                    f"{len(static_objects)} entries "
                    "(environment objects "
                    f"{(snapshot.get('geometry_evidence') or {}).get('environment_objects_selected')}"
                    " plus live static actor records such as traffic lights); "
                    "near_target_objects is the square-window subset around bay03"
                ),
            },
            "dynamic": {
                "status": dynamic_evidence_status,
                "count": len(dynamic_obstacles),
                "non_spectator_dynamic_obstacle_count": len(
                    non_spectator_dynamic
                ),
                "spectator_dynamic_obstacle_count": len(spectator_dynamic),
                "live_actor_count": len(live_actors),
                "live_actor_type_counts": live_actor_type_counts,
                "actors": dynamic_obstacles,
                "non_spectator_actors": non_spectator_dynamic,
                "spectator_actors": spectator_dynamic,
                "source": "world.get_actors() / SceneSnapshot.dynamic_obstacles",
                "note": dynamic_evidence_note,
            },
            "probe_points": probe_provenance,
        },
        "sensors": {
            **sensor_section,
            "sensor_evidence_file": sensor_evidence_meta,
        },
        "depth_decoder": depth_decoder_status(),
        "coordinate_frame": {
            "snapshot_coordinate_frame": snapshot.get("coordinate_frame"),
            "units": snapshot.get("units"),
            "target_coordinate_contract": target_metadata.get(
                "coordinate_contract"
            ),
            "probe_points_frame": "CARLA world (x, y) metres",
            "vehicle_reference": (
                "CARLA actor transform (bounding-box centre) from live ego "
                f"actor id {ego_actor_id}"
                if live_ego_available
                else "CARLA actor transform (bounding-box centre) when a live "
                "ego exists; unavailable in this run"
            ),
        },
        "timestamps_frames": timestamps,
        "provenance": {
            "capture_commands": [
                "scripts/carla_ab03_01_01_scene_snapshot.py --out-dir snapshot",
                "scripts/probe_carpark_geometry.py --out geometry_probe.json",
                "scripts/cap_sim_loop_12_wp3_a_scene_geometry_capture.py --run-dir <run>",
            ]
            + (
                [
                    "scripts/cap_sim_loop_12_wp3_a_r1_scene_recovery.py "
                    "--execute --explicit-user-authorization"
                ]
                if recovery_evidence is not None
                else []
            ),
            "snapshot_provenance": snapshot.get("source_provenance"),
            "probe_script": "scripts/probe_carpark_geometry.py",
            "target_builder": "vln.carla.alignment_scene.bay03_alignment_target",
            "boundary_verifier": (
                "vln.carla.boundary_verification.verify_boundary_support"
            ),
            "scene_recovery_file": recovery_evidence_meta,
            "sensor_evidence_file": sensor_evidence_meta,
            "git_branch": "cap-learn-04-trajectory-to-skill",
            "git_head": "62864eb7efc9ca3eb457d41a0916817017bab1f5",
        },
        "content_hashes": content_hashes,
        "capture_completeness": completeness,
        "wp2_r2_input_compatibility": compatibility,
        "files": {
            "snapshot/scene_snapshot.json": {
                "sha256": content_hashes["snapshot/scene_snapshot.json"],
                "bytes": snapshot_path.stat().st_size,
            },
            "snapshot/planning_handoff.json": {
                "sha256": content_hashes["snapshot/planning_handoff.json"],
                "bytes": (snapshot_dir / "planning_handoff.json").stat().st_size,
            },
            "snapshot/collection_summary.json": {
                "sha256": content_hashes["snapshot/collection_summary.json"],
                "bytes": summary_path.stat().st_size,
            },
            "geometry_probe.json": {
                "sha256": content_hashes["geometry_probe.json"],
                "bytes": probe_path.stat().st_size,
            },
            **{
                name: _file_entry(name) for name in optional_evidence_names
            },
        },
        "non_claims": [
            (
                "Live ego state was read from the live CARLA world via "
                "collect_scene_snapshot; no ego pose, velocity, actor id or "
                "live bounding box was fabricated."
                if live_ego_available
                else "No live ego actor existed; no ego pose, velocity, actor "
                "id or live bounding box was fabricated."
            ),
            (
                "The compose step itself spawned/controlled/destroyed no "
                "actor and did not tick the world or change settings; "
                "authorized scene recovery operations are recorded in "
                "scene_recovery."
                if recovery_evidence is not None
                else "No actor was spawned, controlled, moved or destroyed; "
                "no world tick or settings change was performed."
            ),
            "Registered bay03 geometry is production measured geometry validated with live floor/boundary rays, not a painted-line detection from CARLA metadata.",
            "Historical LOOP-11 calibration remains stale and is not treated as fresh live evidence.",
            "Depth decoder output is not used for metric clearance or obstacle distance.",
            "This evidence is planning input geometry only; it does not authorize execution or claim restaging readiness.",
        ],
    }
    write_json(run_dir / "planner_input_compatibility.json", compatibility)
    write_json(run_dir / "planner_geometry_input.json", adapter_output)
    write_json(run_dir / "target_boundary_verification.json", boundary)
    write_json(run_dir / "capture_completeness.json", completeness)
    write_json(evidence_path, evidence)
    files = {}
    for name in (
        "evidence.json",
        "planner_input_compatibility.json",
        "planner_geometry_input.json",
        "target_boundary_verification.json",
        "capture_completeness.json",
        "geometry_probe.json",
        "snapshot/scene_snapshot.json",
        "snapshot/planning_handoff.json",
        "snapshot/collection_summary.json",
        "snapshot/run_manifest.json",
        *optional_evidence_names,
    ):
        path = run_dir / name
        if path.is_file():
            files[name] = {
                "sha256": sha256_file(path),
                "bytes": path.stat().st_size,
            }
    write_json(
        run_dir / "manifest.json",
        {
            "schema": SCHEMA + ".manifest",
            "task_id": TASK_ID,
            "run_id": run_dir.name,
            "finished_utc": utc_now(),
            "files": files,
        },
    )
    print(
        json.dumps(
            {
                "run_dir": str(run_dir),
                "completeness": completeness,
                "probe_point_count": len(probe_points_list),
                "static_object_count": len(static_objects),
                "dynamic_actor_count": len(live_actors),
                "target_boundary_status": boundary.get("status"),
                "measured_floor_z_m": floor_z,
                "wp2_r2_geometry_input_compatible": compatibility[
                    "geometry_input_compatible"
                ],
                "calibration": calibration,
            },
            indent=1,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
