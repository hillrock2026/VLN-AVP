#!/usr/bin/env python3
"""CAP-18.02-04: real static east11 evidence -> Taichu -> production planning.

This runner is stationary by construction: it spawns one Ego at a measured
east11 pose, records RGB/depth/occupancy/static geometry, runs the real local
ZDTaichu5.0-9B server against the real RGB frames, and feeds the validated
understanding into the existing ``integrate_scene_understanding`` production
path. It never creates a Kernel session/permit, never calls ``parking.move``
and never moves the Ego or any other vehicle.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import struct
import sys
import time
from dataclasses import replace
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace

REPO_ROOT = Path(__file__).resolve().parents[1]
for candidate in (REPO_ROOT / "src", REPO_ROOT / "scripts"):
    if str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))

import carla  # noqa: E402

import cap17_02_01_scene_adaptive as cap17  # noqa: E402
from vln.carla.live_planning import capture_live_occupancy  # noqa: E402
from vln.carla.parking_target_descriptor import (  # noqa: E402
    OCCUPANCY_CLEAR_AT_TESTED_QUERY,
    OCCUPANCY_OCCUPIED,
    OCCUPANCY_UNKNOWN,
)
from vln.carla.runtime_occupancy import ObservationView  # noqa: E402
from vln.carla.scene_adaptive_planning import (  # noqa: E402
    EgoObservation,
    OccupancyEvidence,
    load_measured_target_from_evidence,
)
from vln.carla.scene_identity import (  # noqa: E402
    build_canonical_scene_identity,
)
from vln.carla.scene_understanding import (  # noqa: E402
    integrate_scene_understanding,
    run_scene_understanding,
)
from vln.carla.target_descriptor_config import (  # noqa: E402
    DEFAULT_TARGET_DESCRIPTOR_CONFIG,
    load_target_descriptor_config,
)
from vln.vlm.server_client import ZDTaichuServerBackend  # noqa: E402

TASK_ID = "CAP-18.02-04"
DEFAULT_BASE_URL = "http://127.0.0.1:8100"
DEFAULT_POSE = (-9.5016508102417, -30.500017166137695, -1.2206768587930128e-05)
DEFAULT_OUT = REPO_ROOT / "artifacts/cap-18-02-04/east11-live"

OCC_GROUND_TOP_M = 5.82
OCC_BODY_BOTTOM_M = 5.90
OCC_BODY_TOP_M = 7.40
OCC_RESOLUTION_M = 0.40
OCC_SAMPLE_STEP_M = 0.10
OCC_MAX_CELLS = 9000

EGO_ROLE = "vln_cap180204_static_ego"


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _write_json(path: Path, payload: object) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False, default=str) + "\n",
        encoding="utf-8",
    )
    return path


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


class _LatestImage:
    def __init__(self) -> None:
        self.image = None

    def __call__(self, image) -> None:
        self.image = image


def _depth_statistics(raw: bytes, *, stride_pixels: int = 7) -> dict:
    """Sample normalized CARLA depth (raw BGRA) without inventing a metric."""

    if len(raw) < 4:
        return {"sampled_pixels": 0, "status": "EMPTY"}
    pixel_count = len(raw) // 4
    values: list[float] = []
    for pixel in range(0, pixel_count, stride_pixels):
        code = struct.unpack_from("<I", raw, pixel * 4)[0] & 0xFFFFFF
        values.append(max(0.0, (float(code) - 1.0) / 16777215.0))
    values.sort()
    return {
        "sampled_pixels": len(values),
        "normalized_min": round(values[0], 6),
        "normalized_max": round(values[-1], 6),
        "normalized_mean": round(sum(values) / len(values), 6),
        "normalized_p05": round(values[int(0.05 * (len(values) - 1))], 6),
        "encoding": "carla depth camera BGRA, first 24 bits little-endian",
        "metric_depth_status": "NOT_CALIBRATED_NOT_USED_FOR_CLEARANCE",
    }


def _capture_depth_views(world, ego, out_dir: Path, views) -> tuple[dict, ...]:
    library = world.get_blueprint_library()
    blueprint = library.find("sensor.camera.depth")
    blueprint.set_attribute("image_size_x", str(cap17.CAM_W))
    blueprint.set_attribute("image_size_y", str(cap17.CAM_H))
    blueprint.set_attribute("sensor_tick", "0.0")
    records: list[dict] = []
    for spec in views:
        blueprint.set_attribute("fov", str(spec["fov"]))
        blueprint.set_attribute(
            "role_name", f"vln_cap180204_depth_{spec['view_id']}"
        )
        relative = carla.Transform(
            carla.Location(x=spec["x"], y=spec["y"], z=spec["z"]),
            carla.Rotation(
                pitch=spec["pitch"], yaw=spec["yaw"], roll=spec["roll"]
            ),
        )
        camera = None
        latest = _LatestImage()
        try:
            camera = world.spawn_actor(blueprint, relative, attach_to=ego)
            camera.listen(latest)
            deadline = time.time() + 30.0
            while time.time() < deadline and latest.image is None:
                time.sleep(0.05)
            image = latest.image
            if image is None:
                raise RuntimeError(f"{spec['view_id']}: depth produced no frame")
            if image.width != cap17.CAM_W or image.height != cap17.CAM_H:
                raise RuntimeError(
                    f"{spec['view_id']}: depth frame is "
                    f"{image.width}x{image.height}"
                )
            raw = bytes(image.raw_data)
            raw_path = out_dir / f"{spec['view_id']}.depth.bin"
            raw_path.write_bytes(raw)
            png_path = out_dir / f"{spec['view_id']}.depth.png"
            image.save_to_disk(
                str(png_path), carla.ColorConverter.LogarithmicDepth
            )
            snapshot = world.get_snapshot()
            if snapshot.frame - int(image.frame) > 60:
                raise RuntimeError(
                    f"{spec['view_id']}: stale depth frame "
                    f"image={image.frame} world={snapshot.frame}"
                )
            records.append(
                {
                    "view_id": spec["view_id"],
                    "role": f"ego_depth_{spec['role']}",
                    "sensor": "carla.sensor.camera.depth",
                    "width": int(image.width),
                    "height": int(image.height),
                    "frame_id": int(image.frame),
                    "sim_frame": int(snapshot.frame),
                    "timestamp_s": float(image.timestamp),
                    "camera_transform": {
                        "world": cap17._transform_metadata(
                            camera.get_transform()
                        ),
                        "relative_to_ego": cap17._transform_metadata(relative),
                        "fov_deg": float(spec["fov"]),
                        "ego_actor_id": int(ego.id),
                    },
                    "raw_path": str(raw_path),
                    "raw_sha256": _sha256(raw_path),
                    "png_path": str(png_path),
                    "png_sha256": _sha256(png_path),
                    "statistics": _depth_statistics(raw),
                }
            )
        finally:
            if camera is not None:
                try:
                    camera.stop()
                except Exception:
                    pass
                try:
                    camera.destroy()
                except Exception:
                    pass
    return tuple(records)


def _surrounding_geometry(world, target, region, *, exclude_actor_id=None) -> dict:
    x_min, x_max, y_min, y_max = region
    center_x, center_y = target.bay.center_xy
    actors = []
    for actor in world.get_actors():
        type_id = str(actor.type_id)
        if type_id.startswith("spectator"):
            continue
        if exclude_actor_id is not None and int(actor.id) == int(exclude_actor_id):
            continue
        transform = actor.get_transform()
        x, y = float(transform.location.x), float(transform.location.y)
        if not (x_min - 2.0 <= x <= x_max + 2.0):
            continue
        if not (y_min - 2.0 <= y <= y_max + 2.0):
            continue
        bbox = actor.bounding_box
        actors.append(
            {
                "actor_id": int(actor.id),
                "type_id": type_id,
                "role_name": str(actor.attributes.get("role_name", "")),
                "transform": cap17._transform_metadata(transform),
                "bounding_box": {
                    "extent_m": [
                        round(float(bbox.extent.x), 4),
                        round(float(bbox.extent.y), 4),
                        round(float(bbox.extent.z), 4),
                    ],
                    "location_m": [
                        round(float(bbox.location.x), 4),
                        round(float(bbox.location.y), 4),
                        round(float(bbox.location.z), 4),
                    ],
                },
                "distance_to_target_center_m": round(
                    math.hypot(x - center_x, y - center_y), 4
                ),
            }
        )
    actors.sort(key=lambda item: item["distance_to_target_center_m"])
    return {
        "source": "live CARLA actors intersecting the target observation region",
        "target_center_xy_m": [round(center_x, 6), round(center_y, 6)],
        "region_xy_m": [x_min, x_max, y_min, y_max],
        "actor_count": len(actors),
        "actors": actors,
        "map_derived_boundary_segments": [
            segment.to_metadata()
            if hasattr(segment, "to_metadata")
            else {
                "edge_id": str(getattr(segment, "edge_id", "")),
                "kind": str(getattr(segment, "kind", "")),
                "source": str(getattr(segment, "source", "")),
            }
            for segment in target.bay.boundary_segments
        ],
        "wheel_stop_count": len(target.bay.wheel_stops),
        "boundary_verified": bool(target.bay.verified_boundary),
        "limitations": [
            "painted/map-derived geometry is not a surveyed physical boundary",
            "actor bounding boxes are CARLA collision proxies, not surveyed surfaces",
            "occluded regions remain UNKNOWN unless the occupancy/depth evidence covers them",
        ],
    }


def _runtime_descriptor(descriptor, *, occupancy_status, occupancy_evidence, captured_at):
    return replace(
        descriptor,
        occupancy_status=occupancy_status,
        occupancy_evidence=dict(occupancy_evidence),
        evidence=replace(
            descriptor.evidence,
            occupancy_provenance=tuple(
                dict.fromkeys(
                    (
                        *descriptor.evidence.occupancy_provenance,
                        "cap18_02_04_live_capture",
                    )
                )
            ),
            occupancy_captured_at=captured_at,
            occupancy_freshness="LIVE_SAME_RUN_OBSERVATION",
        ),
    )


def _target_occupancy_summary(occupancy_payload: dict, descriptor) -> dict:
    """Separate the target bay from its UNKNOWN surroundings.

    CLEAR_AT_TESTED_QUERY is a static raycast result, never VACANT. Unknown
    cells outside the bay stay UNKNOWN and are reported explicitly.
    """

    envelope = descriptor.bay_geometry.envelope
    x_min, x_max, y_min, y_max = envelope

    def inside(x: float, y: float) -> bool:
        return (
            x_min - 1e-9 <= x <= x_max + 1e-9
            and y_min - 1e-9 <= y <= y_max + 1e-9
        )

    def adjacent(x: float, y: float) -> bool:
        return (
            x_min - 2.0 <= x <= x_max + 2.0
            and y_min - 2.0 <= y <= y_max + 2.0
        ) and not inside(x, y)

    summary = {}
    for scope, predicate in (("target_bay", inside), ("adjacent_2m", adjacent)):
        counts = {}
        samples = {}
        for key in ("clear_cells", "occupied_cells", "unknown_cells"):
            cells = [
                cell
                for cell in occupancy_payload.get(key) or ()
                if predicate(float(cell["x"]), float(cell["y"]))
            ]
            counts[key] = len(cells)
            samples[key] = cells[:20]
        summary[scope] = {
            "status_counts": counts,
            "cell_samples": samples,
        }
    summary["target_bay"]["status"] = (
        OCCUPANCY_UNKNOWN
        if summary["target_bay"]["status_counts"]["unknown_cells"] > 0
        else (
            OCCUPANCY_OCCUPIED
            if summary["target_bay"]["status_counts"]["occupied_cells"] > 0
            else OCCUPANCY_CLEAR_AT_TESTED_QUERY
        )
    )
    summary["semantics"] = (
        "CLEAR_AT_TESTED_QUERY is a static raycast result, not VACANT; "
        "unknown adjacent cells remain UNKNOWN"
    )
    return summary


def _readiness(
    *,
    descriptor,
    integration,
    occupancy_status,
    approach_plan,
    target_occupancy=None,
    static_geometry=None,
):
    graph_validation = integration.graph_validation
    validation_checks = (
        {} if graph_validation is None else dict(graph_validation.checks)
    )
    structure_valid = bool(
        graph_validation is not None
        and validation_checks.get("dag")
        and validation_checks.get("terminal_completion_gate")
        and validation_checks.get("terminal_verification")
        and validation_checks.get("no_authorization_claim")
    )
    selected = getattr(approach_plan, "selected", None)
    geometry_feasible = bool(
        selected is not None and getattr(approach_plan, "status", "") == "selected"
    )
    # This static scene-understanding path has no Ego-to-endpoint route proof
    # (no joint connector sweep / coverage evidence), so it is never
    # ROUTE_FEASIBLE and never MOTION_READY.
    route_feasible = False
    blockers = []
    if not descriptor.boundary_verified or descriptor.blockers:
        blockers.append("BOUNDARY_UNVERIFIED")
    if occupancy_status == OCCUPANCY_UNKNOWN:
        blockers.append("UNKNOWN_OCCUPANCY")
    elif occupancy_status == OCCUPANCY_OCCUPIED:
        blockers.append("TARGET_OCCUPIED")
    if not geometry_feasible:
        blockers.append("NO_FEASIBLE_ENDPOINT")
    blockers.append("ROUTE_FEASIBILITY_NOT_EVALUATED")
    if graph_validation is None or not graph_validation.execution_ready:
        blockers.append("GRAPH_NOT_EXECUTABLE")
    motion_ready = bool(
        descriptor.motion_ready
        and geometry_feasible
        and route_feasible
        and structure_valid
        and graph_validation is not None
        and graph_validation.execution_ready
    )
    readiness = {
        "STRUCTURE_VALID": structure_valid,
        "GEOMETRY_FEASIBLE": geometry_feasible,
        "ROUTE_FEASIBLE": route_feasible,
        "MOTION_READY": motion_ready,
        "GRAPH_EXECUTION_READY": bool(
            graph_validation is not None and graph_validation.execution_ready
        ),
        "planning_ready": descriptor.planning_ready,
        "boundary_verified": descriptor.boundary_verified,
        "geometry_production_ready": descriptor.geometry_production_ready,
        "descriptor_motion_ready": descriptor.motion_ready,
        "occupancy_status": occupancy_status,
        "blockers": list(dict.fromkeys(blockers)),
        "note": (
            "static observation/planning only; no Kernel session, permit or motion"
        ),
    }
    if target_occupancy is not None:
        readiness["target_bay_occupancy_status"] = target_occupancy["target_bay"]["status"]
        readiness["target_bay_occupancy_counts"] = target_occupancy["target_bay"]["status_counts"]
        readiness["adjacent_occupancy_counts"] = target_occupancy["adjacent_2m"]["status_counts"]
    if static_geometry is not None:
        readiness["static_geometry_near_target_count"] = static_geometry["selected_count"]
        readiness["static_geometry_source_frame"] = static_geometry.get("frame")
    return readiness


def _spawn_stationary_ego(world, pose, trial_id):
    z = 5.787
    trial = {
        "trial_id": trial_id,
        "x": float(pose[0]),
        "y": float(pose[1]),
        "z": z,
        "yaw_deg": float(pose[2]),
        "views": cap17.TRIALS[0]["views"],
    }
    ego, transform = cap17._spawn_ego(world, trial)
    # try_spawn_actor can return before the actor's transform is readable in an
    # async server; wait for the real pose instead of accepting (0, 0, 0).
    deadline = time.time() + 10.0
    settled = ego.get_transform()
    while time.time() < deadline:
        settled = ego.get_transform()
        if math.isfinite(settled.location.x) and (
            math.hypot(
                settled.location.x - trial["x"],
                settled.location.y - trial["y"],
            )
            <= 0.5
        ):
            break
        time.sleep(0.05)
    if not math.isfinite(settled.location.x) or math.hypot(
        settled.location.x - trial["x"], settled.location.y - trial["y"]
    ) > 0.5:
        raise RuntimeError("spawned Ego transform did not settle at the requested pose")
    return ego, settled, trial


def run(*, host, port, pose, out_dir, base_url, max_new_tokens, timeout_s):
    config = load_target_descriptor_config(DEFAULT_TARGET_DESCRIPTOR_CONFIG)
    descriptor = config.descriptor
    target = load_measured_target_from_evidence(
        config.bay_geometry_path,
        config.entry_plan_path,
        registration_id=config.registration_id,
        measured_at_utc="2026-11-29T00:00:00+00:00",
        instruction_terms=config.instruction_terms,
        candidate_id=config.candidate_id,
    )
    out_dir.mkdir(parents=True, exist_ok=True)
    if not config.live_region_polygon:
        raise RuntimeError("east11 config has no live_region_polygon")

    client = carla.Client(host, port)
    client.set_timeout(60.0)
    world = client.get_world()
    map_name = str(world.get_map().name)
    if map_name != config.map_name:
        raise RuntimeError(
            f"CARLA map {map_name!r} does not match descriptor {config.map_name!r}"
        )

    result = {
        "task_id": TASK_ID,
        "started_utc": _utc_now(),
        "carla_endpoint": f"{host}:{port}",
        "map_name": map_name,
        "instruction": config.instruction,
        "target": {
            "bay_id": config.target_id,
            "slot_node_id": config.slot_node_id,
            "registration_id": config.registration_id,
        },
        "requested_pose": {
            "x": float(pose[0]),
            "y": float(pose[1]),
            "yaw_deg": float(pose[2]),
        },
        "safety": {
            "vehicle_motion": "NONE",
            "apply_control": False,
            "set_transform": False,
            "kernel_session": "ABSENT_BY_DESIGN",
            "permit": "ABSENT_BY_DESIGN",
            "parking_move": "NOT_CALLED",
        },
        "status": None,
        "error": None,
    }
    actors_before = {int(actor.id) for actor in world.get_actors()}
    ego = None
    try:
        try:
            ego, requested_transform, trial = _spawn_stationary_ego(
                world, pose, "cap18-02-04-e1"
            )
            spawn_mode = "REQUESTED_POSE"
        except Exception as first_error:
            # A second measured east11 pose is used only when the requested
            # pose is occupied; it is still a real, recorded observation.
            fallback = (-5.0010199546813965, -28.398712158203125, 0.0009229084826074541)
            ego, requested_transform, trial = _spawn_stationary_ego(
                world, fallback, "cap18-02-04-e2"
            )
            spawn_mode = "FALLBACK_POSE"
            result["requested_pose_error"] = (
                f"{type(first_error).__name__}: {first_error}"
            )
        transform = ego.get_transform()
        speed = float(ego.get_velocity().length() if hasattr(ego.get_velocity(), "length") else 0.0)
        snapshot = world.get_snapshot()
        from vln.carla.parking_entities import CameraPose  # noqa: F401

        ego_state = EgoObservation.from_actor(
            ego,
            map_name=map_name,
            frame=int(snapshot.frame),
            role_name=EGO_ROLE,
        )
        _write_json(out_dir / "ego_state.json", ego_state.to_metadata())
        result["ego"] = {
            "spawn_mode": spawn_mode,
            "actor_id": int(ego.id),
            "type_id": str(ego.type_id),
            "role_name": ego_state.role_name,
            "pose": ego_state.to_metadata()["pose"],
            "speed_mps": ego_state.speed_mps,
            "bounding_box": ego_state.to_metadata().get("bounding_box"),
            "spawn_request": {
                "x": trial["x"],
                "y": trial["y"],
                "z": trial["z"],
                "yaw_deg": trial["yaw_deg"],
            },
        }

        images = cap17._capture_ego_views(
            world, ego, out_dir, trial["views"]
        )
        result["rgb"] = [image.to_metadata() for image in images]
        depth = _capture_depth_views(world, ego, out_dir, trial["views"])
        result["depth"] = list(depth)

        identity = build_canonical_scene_identity(
            map_name=map_name,
            ego_actor_id=int(ego.id),
            run_token=f"{int(time.time())}",
        )
        scene_id = identity.scene_id
        capture = capture_live_occupancy(
            world,
            carla,
            target=SimpleNamespace(footprint=target.bay.footprint),
            scene_id=scene_id,
            run_id=f"cap18-02-04-{int(time.time())}",
            timestamp_utc=_utc_now(),
            ego_x=ego_state.x,
            ego_y=ego_state.y,
            ego_yaw_rad=ego_state.yaw_rad,
            polygon=config.live_region_polygon,
            ground_top_m=OCC_GROUND_TOP_M,
            body_bottom_m=OCC_BODY_BOTTOM_M,
            body_top_m=OCC_BODY_TOP_M,
            resolution_m=OCC_RESOLUTION_M,
            margin_m=0.2,
            sample_step_m=OCC_SAMPLE_STEP_M,
            max_cells=OCC_MAX_CELLS,
            ego_actor_id=int(ego.id),
        )
        _write_json(out_dir / "occupancy_capture.json", capture.to_dict())
        view = ObservationView(
            observation_id=f"{scene_id}:occupancy:{capture.frame_after}",
            source="vln.carla.live_planning:capture_live_occupancy",
            timestamp_utc=capture.captured_at_utc,
            coverage_bounds_m=tuple(capture.grid.coverage_bounds),
            cell_count=len(capture.grid.statuses),
            viewpoint_xy_m=(ego_state.x, ego_state.y),
            viewpoint_yaw_deg=ego_state.yaw_deg,
        )
        occupancy = OccupancyEvidence.from_cell_grid(
            capture.grid,
            scene_id=scene_id,
            captured_at_utc=capture.captured_at_utc,
            source_run_id=capture.to_dict().get("run_id", "cap18-02-04"),
            frame_before=capture.frame_before,
            frame_after=capture.frame_after,
            source="vln.carla.live_planning:capture_live_occupancy",
            views=(view,),
            evidence_refs=(
                f"occupancy_capture:{capture.frame_before}-{capture.frame_after}",
            ),
        )
        occupancy.save(out_dir / "occupancy.json")
        target_occupancy = _target_occupancy_summary(
            json.loads((out_dir / "occupancy.json").read_text(encoding="utf-8")),
            descriptor,
        )
        _write_json(out_dir / "target_occupancy.json", target_occupancy)
        occupancy_status = (
            OCCUPANCY_UNKNOWN
            if occupancy.unknown_cell_count > 0
            else (
                OCCUPANCY_OCCUPIED
                if occupancy.occupied_cell_count > 0
                else OCCUPANCY_CLEAR_AT_TESTED_QUERY
            )
        )
        result["occupancy"] = {
            "status": occupancy_status,
            "grid_available": True,
            "frame_before": capture.frame_before,
            "frame_after": capture.frame_after,
            "captured_at_utc": capture.captured_at_utc,
            "clear_cell_count": occupancy.clear_cell_count,
            "occupied_cell_count": occupancy.occupied_cell_count,
            "unknown_cell_count": occupancy.unknown_cell_count,
            "coverage_xy_m": [round(v, 6) for v in occupancy.coverage_bounds],
            "target_region": target_occupancy,
        }
        result["surrounding_geometry"] = _surrounding_geometry(
            world,
            target,
            occupancy.coverage_bounds,
            exclude_actor_id=int(ego.id),
        )
        _write_json(
            out_dir / "surrounding_geometry.json",
            result["surrounding_geometry"],
        )

        target_meta = cap17._target_metadata(target)
        bundle = cap17._bundle(
            scene_id=scene_id,
            target=target,
            ego=ego_state,
            images=images,
            occupancy=occupancy,
            target_meta=target_meta,
            instruction=config.instruction,
        )
        bundle = replace(
            bundle,
            provenance={
                **dict(bundle.provenance),
                "depth_sensor": "carla.sensor.camera.depth",
                "depth_records": list(depth),
                "depth_use": "occlusion/visibility evidence only; no clearance claim",
            },
            limitations=(
                *bundle.limitations,
                "depth is raw normalized CARLA output, not calibrated clearance",
                "static actor boxes are collision proxies, not surveyed boundaries",
            ),
        )
        bundle.save(out_dir / "scene_evidence_bundle.json")
        _write_json(out_dir / "scene_identity.json", identity.to_metadata())

        backend = ZDTaichuServerBackend(
            base_url=base_url,
            timeout=float(timeout_s),
            max_new_tokens=int(max_new_tokens),
            temperature=0.0,
            enable_thinking=True,
        )
        understanding = run_scene_understanding(
            backend,
            bundle,
            config.instruction,
            max_images=2,
            registered_bay_ids=(config.target_id,),
        )
        understanding.save(out_dir / "scene_understanding.json")
        result["taichu"] = {
            "mode": "FRESH_REAL_INFERENCE",
            "endpoint": base_url,
            "model": "ZDTaichu5.0-9B",
            "target_bay_id": understanding.target_bay_id,
            "target_grounding": understanding.target_grounding,
            "occupancy": understanding.occupancy,
            "requirements": list(understanding.requirements),
            "confidence": understanding.confidence,
            "uncertainties": list(understanding.uncertainties),
            "missing_evidence": list(understanding.missing_evidence),
            "conflicts": list(understanding.conflicts),
            "view_outputs": list(understanding.view_outputs),
        }

        runtime_descriptor = _runtime_descriptor(
            descriptor,
            occupancy_status=occupancy_status,
            occupancy_evidence=result["occupancy"],
            captured_at=capture.captured_at_utc,
        )
        _write_json(
            out_dir / "descriptor_runtime.json",
            runtime_descriptor.to_metadata(),
        )
        integration = integrate_scene_understanding(
            bundle,
            understanding,
            instruction=config.instruction,
            task_id=TASK_ID,
            descriptor=runtime_descriptor,
        )
        _write_json(out_dir / "integration.json", integration.to_metadata())
        static_geometry = None
        static_path = out_dir / "static_geometry_near_east11.json"
        if static_path.is_file():
            static_geometry = json.loads(static_path.read_text(encoding="utf-8"))
        readiness = _readiness(
            descriptor=runtime_descriptor,
            integration=integration,
            occupancy_status=occupancy_status,
            approach_plan=integration.approach_plan,
            target_occupancy=target_occupancy,
            static_geometry=static_geometry,
        )
        _write_json(out_dir / "readiness.json", readiness)
        result["integration"] = {
            "status": integration.status,
            "reasons": list(integration.reasons),
            "entry_reachability": integration.entry_reachability,
            "approach_plan_status": integration.approach_plan.status,
            "approach_selected": (
                None
                if integration.approach_plan.selected is None
                else integration.approach_plan.selected.endpoint.endpoint_id
            ),
            "requirement_extraction_status": integration.requirement_extraction.status,
            "requirement_composition_status": integration.requirement_composition.status,
            "composition_status": (
                None
                if integration.scene_graph_result is None
                else integration.scene_graph_result.composition.status
            ),
            "graph_validation": (
                None
                if integration.graph_validation is None
                else integration.graph_validation.to_dict()
            ),
        }
        result["readiness"] = readiness

        final_state = world.get_snapshot()
        final_transform = ego.get_transform()
        drift_m = math.hypot(
            final_transform.location.x - ego_state.x,
            final_transform.location.y - ego_state.y,
        )
        result["stationarity"] = {
            "start_frame": int(snapshot.frame),
            "end_frame": int(final_state.frame),
            "drift_m": round(drift_m, 6),
            "settle_tolerance_m": 0.05,
            "start_pose": {
                "x": round(float(ego_state.x), 6),
                "y": round(float(ego_state.y), 6),
                "yaw_deg": round(float(ego_state.yaw_deg), 6),
            },
            "end_pose": {
                "x": round(float(final_transform.location.x), 6),
                "y": round(float(final_transform.location.y), 6),
                "yaw_deg": round(float(final_transform.rotation.yaw), 6),
            },
            "moved": bool(drift_m > 0.05),
            "speed_mps": float(
                ego.get_velocity().length()
                if hasattr(ego.get_velocity(), "length")
                else 0.0
            ),
        }
        result["status"] = (
            "EGO_MOVED_REJECTED"
            if result["stationarity"]["moved"]
            else (
                "LIVE_EVIDENCE_ACQUIRED"
                if readiness["MOTION_READY"] is False
                else "UNEXPECTED_MOTION_READY"
            )
        )
        return result
    finally:
        if ego is not None:
            try:
                ego.destroy()
            except Exception as error:  # noqa: BLE001 - cleanup evidence
                result["ego_destroy_error"] = f"{type(error).__name__}: {error}"
        time.sleep(0.2)
        actors_after = {int(actor.id) for actor in world.get_actors()}
        residual = sorted(actors_after - actors_before)
        result["cleanup"] = {
            "actors_before": len(actors_before),
            "actors_after": len(actors_after),
            "residual_new_actor_ids": residual,
        }
        _write_json(out_dir / "result.json", result)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--pose", nargs=3, type=float, default=list(DEFAULT_POSE))
    parser.add_argument("--out-dir", default=str(DEFAULT_OUT))
    parser.add_argument("--base-url", default=DEFAULT_BASE_URL)
    parser.add_argument("--max-new-tokens", type=int, default=4096)
    parser.add_argument("--timeout", type=float, default=600.0)
    args = parser.parse_args(argv)
    try:
        result = run(
            host=args.host,
            port=args.port,
            pose=tuple(args.pose),
            out_dir=Path(args.out_dir).resolve(),
            base_url=args.base_url,
            max_new_tokens=args.max_new_tokens,
            timeout_s=args.timeout,
        )
    except Exception as error:  # noqa: BLE001 - report the real boundary
        result = {
            "task_id": TASK_ID,
            "status": "FAILED",
            "error": f"{type(error).__name__}: {error}",
            "finished_utc": _utc_now(),
        }
        _write_json(Path(args.out_dir).resolve() / "result.json", result)
        print(json.dumps(result, indent=1, ensure_ascii=False))
        return 1
    print(json.dumps(result, indent=1, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())