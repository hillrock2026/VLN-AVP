#!/usr/bin/env python3
"""CAP-17.02-01: same measured target + two real Ego poses -> different skills.

One read-only experiment:

    parked (never moved) real Ego actor at pose A and pose B
      + real RGB frames attached to that actor
      + real live occupancy ray-cast around the measured east stall 11
      -> real ZDTaichu5.0-9B scene understanding
      -> production joint planner from the real start pose
      -> production SkillComposer scene graph + SkillGraphValidator
      -> production EntryRoute reachability + swept-path clearance
      -> archived, independently comparable evidence

The measured target is east stall 11, reconstructed from the real
CAP-15-AUTO-SKILL-DEMO-01B evidence. It is not bay03/bay11 and has no fixed
production route.

No vehicle motion is executed: no ``apply_control``, no ``set_transform``, no
Kernel session/permit/HMAC, and no ``parking.move``.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

import carla  # noqa: E402  (CARLA venv only)

from vln.carla.live_planning import capture_live_occupancy  # noqa: E402
from vln.carla.observation import CameraFrame, write_rgb_png  # noqa: E402
from vln.carla.runtime_occupancy import ObservationView  # noqa: E402
from vln.carla.rejection_regeneration import (  # noqa: E402
    plan_rejection_driven_regeneration,
)
from vln.carla.scene_identity import (  # noqa: E402
    build_canonical_scene_identity,
)
from vln.carla.scene_adaptive_planning import (  # noqa: E402
    EGO_OBSERVATION_SCHEMA,
    EgoObservation,
    OccupancyEvidence,
    associate_ego_images,
    compare_pose_conditioned_plans,
    integrate_pose_conditioned_skills,
    load_measured_target_from_evidence,
    plan_pose_conditioned_target,
)
from vln.carla.scene_understanding import (  # noqa: E402
    EGO_AVAILABLE,
    OCCUPANCY_OCCUPIED,
    OCCUPANCY_UNKNOWN,
    ImageEvidence,
    SceneEvidenceBundle,
    build_scene_understanding_prompt,
    run_scene_understanding,
)
from vln.skills.evidence_gap import (  # noqa: E402
    validate_evidence_gap_report,
)
from vln.skills.production_stages import build_production_registry  # noqa: E402
from vln.vlm.server_client import ZDTaichuServerBackend  # noqa: E402

TASK_ID = "CAP-17.02-01"
TARGET_BAY_ID = "east11"
TARGET_SLOT_ID = "east11_slot"
EVIDENCE_ROOT = (
    REPO_ROOT
    / "docs/evidence/cap-15-auto-skill-demo-01b/feasibility-east11-r2"
)
EGO_BLUEPRINT = "vehicle.lincoln.mkz"
EGO_BLUEPRINT_FALLBACKS = (
    "vehicle.lincoln.mkz",
    "vehicle.mini.cooper",
    "vehicle.dodge.charger",
    "vehicle.nissan.patrol",
)
EGO_ROLE = "vln_cap1702_ego"
CAM_W, CAM_H = 960, 540

#: Measured east-module probe constants (CAP-15-AUTO-SKILL-DEMO-01B).
OCC_GROUND_TOP_M = 5.82
OCC_BODY_BOTTOM_M = 5.90
OCC_BODY_TOP_M = 7.40
OCC_RESOLUTION_M = 0.40
OCC_SAMPLE_STEP_M = 0.10
OCC_MAX_CELLS = 9000
OCC_POLYGON = ((-14.0, -37.0), (5.0, -37.0), (5.0, -25.0), (-14.0, -25.0))

INSTRUCTION = "请将车停到东侧 11 号车位（目标标识 east11，入口朝西）。"

TRIALS = (
    {
        "trial_id": "trial-A",
        "description": "aligned in the measured approach aisle, facing the stall mouth",
        "x": -9.5,
        "y": -30.5,
        "z": 5.787,
        "yaw_deg": 0.0,
        "views": (
            {
                "view_id": "front",
                "role": "ego_front",
                "x": 1.0,
                "y": 0.0,
                "z": 1.5,
                "pitch": -5.0,
                "yaw": 0.0,
                "roll": 0.0,
                "fov": 100.0,
            },
            {
                "view_id": "high",
                "role": "ego_high_oblique",
                "x": 0.0,
                "y": 0.0,
                "z": 2.5,
                "pitch": -30.0,
                "yaw": 0.0,
                "roll": 0.0,
                "fov": 100.0,
            },
        ),
    },
    {
        "trial_id": "trial-B",
        "description": "same aisle, 1.0 m south and 8 deg yaw offset",
        "x": -9.5,
        "y": -31.5,
        "z": 5.787,
        "yaw_deg": 8.0,
        "views": (
            {
                "view_id": "front",
                "role": "ego_front",
                "x": 1.0,
                "y": 0.0,
                "z": 1.5,
                "pitch": -5.0,
                "yaw": 0.0,
                "roll": 0.0,
                "fov": 100.0,
            },
            {
                "view_id": "high",
                "role": "ego_high_oblique",
                "x": 0.0,
                "y": 0.0,
                "z": 2.5,
                "pitch": -30.0,
                "yaw": 0.0,
                "roll": 0.0,
                "fov": 100.0,
            },
        ),
    },
)


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _write_json(path: Path, payload: object) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False, default=str) + "\n",
        encoding="utf-8",
    )
    return path


def _transform_metadata(transform) -> dict:
    return {
        "location_m": {
            "x": round(float(transform.location.x), 6),
            "y": round(float(transform.location.y), 6),
            "z": round(float(transform.location.z), 6),
        },
        "rotation_deg": {
            "pitch": round(float(transform.rotation.pitch), 6),
            "yaw": round(float(transform.rotation.yaw), 6),
            "roll": round(float(transform.rotation.roll), 6),
        },
    }


class _LatestImage:
    def __init__(self) -> None:
        self.image = None

    def __call__(self, image) -> None:
        self.image = image


def _capture_ego_views(world, ego, out_dir: Path, views) -> tuple[ImageEvidence, ...]:
    library = world.get_blueprint_library()
    blueprint = library.find("sensor.camera.rgb")
    blueprint.set_attribute("image_size_x", str(CAM_W))
    blueprint.set_attribute("image_size_y", str(CAM_H))
    blueprint.set_attribute("sensor_tick", "0.0")
    images = []
    for spec in views:
        blueprint.set_attribute("fov", str(spec["fov"]))
        blueprint.set_attribute(
            "role_name", f"vln_cap1702_{spec['view_id']}"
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
                raise RuntimeError(f"{spec['view_id']}: camera produced no frame")
            if image.width != CAM_W or image.height != CAM_H:
                raise RuntimeError(
                    f"{spec['view_id']}: frame is {image.width}x{image.height}"
                )
            if len(image.raw_data) != CAM_W * CAM_H * 4:
                raise RuntimeError(f"{spec['view_id']}: unexpected BGRA buffer")
            snapshot = world.get_snapshot()
            if snapshot.frame - int(image.frame) > 60:
                raise RuntimeError(
                    f"{spec['view_id']}: stale frame image={image.frame} "
                    f"world={snapshot.frame}"
                )
            frame = CameraFrame.from_bgra(
                frame_id=int(image.frame),
                timestamp=float(image.timestamp),
                width=image.width,
                height=image.height,
                raw_bgra=bytes(image.raw_data),
                sim_frame=int(snapshot.frame),
            )
            image_path = out_dir / f"{spec['view_id']}.png"
            write_rgb_png(str(image_path), frame.rgb, frame.width, frame.height)
            images.append(
                ImageEvidence(
                    image_id=spec["view_id"],
                    path=str(image_path),
                    sha256=frame.rgb_sha256(),
                    width=frame.width,
                    height=frame.height,
                    frame_id=frame.frame_id,
                    sim_frame=int(snapshot.frame),
                    timestamp_s=frame.timestamp,
                    camera_transform={
                        "world": _transform_metadata(camera.get_transform()),
                        "relative_to_ego": _transform_metadata(relative),
                        "fov_deg": float(spec["fov"]),
                        "role": spec["role"],
                        "ego_actor_id": int(ego.id),
                    },
                    role=spec["role"],
                    file_sha256=_sha256_file(image_path),
                )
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
    return tuple(images)


def _find_ego_blueprint(world):
    library = world.get_blueprint_library()
    for candidate in EGO_BLUEPRINT_FALLBACKS:
        try:
            return library.find(candidate)
        except Exception:
            continue
    raise RuntimeError(
        "none of the expected Ego blueprints exist: "
        + ", ".join(EGO_BLUEPRINT_FALLBACKS)
    )


def _spawn_ego(world, trial: dict):
    blueprint = _find_ego_blueprint(world)
    blueprint.set_attribute("role_name", EGO_ROLE)
    transform = carla.Transform(
        carla.Location(x=trial["x"], y=trial["y"], z=trial["z"]),
        carla.Rotation(yaw=trial["yaw_deg"]),
    )
    actor = world.try_spawn_actor(blueprint, transform)
    if actor is None:
        raise RuntimeError(
            f"{trial['trial_id']}: try_spawn_actor returned None at "
            f"({trial['x']}, {trial['y']}, {trial['yaw_deg']} deg)"
        )
    return actor, transform


def _destroy_actor(actor) -> dict:
    actor_id = int(actor.id)
    destroyed = False
    try:
        actor.destroy()
        destroyed = True
    except Exception as error:  # noqa: BLE001 - reported, not hidden
        return {"actor_id": actor_id, "destroyed": False, "error": str(error)}
    return {"actor_id": actor_id, "destroyed": destroyed}


def _target_metadata(target) -> dict:
    return {
        "bay_id": target.bay_id,
        "slot_node_id": target.slot_node_id,
        "approach_node_id": target.alignment_target.approach_node_id,
        "identity_source": "measured_scene_geometry+measured_entry_candidate",
        "registration_id": target.registration_id,
        "source": "CAP-15-AUTO-SKILL-DEMO-01B real measured east stall 11",
        "bay_polygon": [
            [round(x, 6), round(y, 6)] for x, y in target.bay.slot_polygon
        ],
        "bay_center": [round(v, 6) for v in target.bay.center_xy],
        "slot_pose": [
            round(target.entry_candidate.target_pose[0], 6),
            round(target.entry_candidate.target_pose[1], 6),
            round(target.entry_candidate.target_pose[2], 6),
        ],
        "entry_xy": [
            round(v, 6) for v in target.alignment_target.entry_xy
        ],
        "reference_xy": [
            round(v, 6) for v in target.alignment_target.reference_xy
        ],
        "reference_heading_deg": round(
            math.degrees(target.alignment_target.reference_heading_rad), 6
        ),
        "standoff_m": round(float(target.alignment_target.standoff_m), 6),
        "geometry_status": target.entry_candidate.geometry_status,
        "boundary_verified": bool(target.bay.verified_boundary),
        "source_evidence": list(target.source_evidence),
        "evidence_sha256": dict(target.evidence_sha256),
        "occupancy_status": OCCUPANCY_UNKNOWN,
        "entry_feasibility_status": "NOT_EVALUATED",
    }


def _bundle(
    *,
    scene_id: str,
    target,
    ego: EgoObservation,
    images: tuple[ImageEvidence, ...],
    occupancy: OccupancyEvidence,
    target_meta: dict,
    instruction: str,
) -> SceneEvidenceBundle:
    clear_count = occupancy.clear_cell_count
    occupied_count = occupancy.occupied_cell_count
    unknown_count = occupancy.unknown_cell_count
    status = (
        OCCUPANCY_UNKNOWN
        if unknown_count > 0
        else (
            OCCUPANCY_OCCUPIED
            if occupied_count > 0
            else "CLEAR_AT_TESTED_QUERY"
        )
    )
    frame_start = min(ego.frame, occupancy.frame_before)
    frame_end = max(ego.frame, occupancy.frame_after)
    return SceneEvidenceBundle(
        scene_id=scene_id,
        captured_at_utc=ego.captured_at_utc,
        map_name=ego.map_name,
        carla_endpoint="127.0.0.1:2000",
        snapshot_id=f"cap17-02-01-frame-{frame_start}-{frame_end}",
        snapshot_frame=frame_start,
        snapshot_frame_end=frame_end,
        snapshot_status="COMPLETE",
        images=images,
        ego={
            **ego.to_metadata(),
            "status": EGO_AVAILABLE,
            "pose": {
                "x": round(ego.x, 6),
                "y": round(ego.y, 6),
                "z": round(ego.z, 6),
                "yaw_deg": round(ego.yaw_deg, 6),
            },
        },
        scene_geometry={
            "target_geometry_status": target.entry_candidate.geometry_status,
            "target_registration_id": target.registration_id,
            "source": "measured east stall 11 + live occupancy",
        },
        target={**target_meta, "occupancy_status": status},
        obstacles={
            "static_count": occupied_count,
            "occupied_cell_count": occupied_count,
            "unknown_cell_count": unknown_count,
            "source": "vln.carla.live_planning:capture_live_occupancy",
        },
        occupancy={
            "status": status,
            "grid_available": True,
            "clear_cell_count": clear_count,
            "occupied_cell_count": occupied_count,
            "unknown_cell_count": unknown_count,
            "step_m": occupancy.step_m,
            "coverage_xy_m": [round(v, 6) for v in occupancy.coverage_bounds],
            "coordinate_frame": occupancy.coordinate_frame,
            "source_run_id": occupancy.source_run_id,
            "source": occupancy.source,
        },
        provenance={
            "data_class": "REAL_CARLA_EGO_OCCUPANCY_TAICHU_PLANNING_ONLY",
            "no_vehicle_motion": True,
            "no_kernel_session": True,
            "instruction": instruction,
            "target_evidence": list(target.source_evidence),
        },
        limitations=(
            "target boundary is measured but unverified (MEASURED_UNVERIFIED_BOUNDARY)",
            "UNKNOWN occupancy cells are preserved, never promoted to CLEAR",
            "the model is not geometry, reachability or execution authority",
        ),
    )


def _occupancy_evidence(capture, ego: EgoObservation, *, scene_id: str) -> OccupancyEvidence:
    view = ObservationView(
        observation_id=f"{scene_id}:occupancy:{capture.frame_after}",
        source="vln.carla.live_planning:capture_live_occupancy",
        timestamp_utc=capture.captured_at_utc,
        coverage_bounds_m=tuple(capture.grid.coverage_bounds),
        cell_count=len(capture.grid.statuses),
        viewpoint_xy_m=(ego.x, ego.y),
        viewpoint_yaw_deg=ego.yaw_deg,
    )
    return OccupancyEvidence.from_cell_grid(
        capture.grid,
        scene_id=scene_id,
        captured_at_utc=capture.captured_at_utc,
        source_run_id=f"cap17-02-01:{ego.actor_id}:{capture.frame_after}",
        frame_before=capture.frame_before,
        frame_after=capture.frame_after,
        source="vln.carla.live_planning:capture_live_occupancy",
        views=(view,),
        evidence_refs=(f"occupancy_capture:{capture.frame_before}-{capture.frame_after}",),
        merge_notes=("ego footprint cells are production-excluded",),
    )


def _run_trial(
    *,
    world,
    client,
    args,
    trial: dict,
    target,
    backend,
    out_dir: Path,
    result: dict,
) -> dict:
    trial_dir = out_dir / trial["trial_id"]
    trial_dir.mkdir(parents=True, exist_ok=True)
    trial_result: dict = {
        "trial_id": trial["trial_id"],
        "description": trial["description"],
        "requested_pose": {
            "x": trial["x"],
            "y": trial["y"],
            "z": trial["z"],
            "yaw_deg": trial["yaw_deg"],
        },
        "status": None,
    }
    actors_before = len(list(world.get_actors()))
    ego = None
    try:
        ego, requested_transform = _spawn_ego(world, trial)
        actors_after_spawn = len(list(world.get_actors()))
        trial_result["ego_spawn"] = {
            "actor_id": int(ego.id),
            "type_id": str(ego.type_id),
            "blueprint": EGO_BLUEPRINT,
            "requested_transform": _transform_metadata(requested_transform),
            "actors_before": actors_before,
            "actors_after_spawn": actors_after_spawn,
            "control_applied": False,
            "set_transform_called": False,
        }
        images = _capture_ego_views(world, ego, trial_dir, trial["views"])
        snapshot = world.get_snapshot()
        ego_state = EgoObservation.from_actor(
            ego,
            map_name=str(world.get_map().name),
            frame=int(snapshot.frame),
            role_name=EGO_ROLE,
        )
        trial_result["ego_state"] = ego_state.to_metadata()
        trial_result["ego_image_association"] = associate_ego_images(
            ego_state, images
        )
        if not ego_state.stopped:
            raise RuntimeError(
                f"the spawned Ego is not stopped ({ego_state.speed_mps:.3f} m/s)"
            )
        _write_json(trial_dir / "ego_state.json", ego_state.to_metadata())
        _write_json(
            trial_dir / "ego_image_association.json",
            trial_result["ego_image_association"],
        )
        identity = build_canonical_scene_identity(
            map_name=ego_state.map_name,
            ego_actor_id=ego_state.actor_id,
            run_token=trial["trial_id"],
        )
        scene_id = identity.scene_id
        trial_result["scene_identity"] = identity.to_metadata()
        print(f"[{trial['trial_id']}] capturing live occupancy ...", flush=True)
        capture = capture_live_occupancy(
            world,
            carla,
            target=SimpleNamespace(footprint=target.bay.footprint),
            scene_id=scene_id,
            run_id=f"cap17-02-01-{trial['trial_id']}-{int(time.time())}",
            timestamp_utc=_utc_now(),
            ego_x=ego_state.x,
            ego_y=ego_state.y,
            ego_yaw_rad=ego_state.yaw_rad,
            polygon=OCC_POLYGON,
            ground_top_m=OCC_GROUND_TOP_M,
            body_bottom_m=OCC_BODY_BOTTOM_M,
            body_top_m=OCC_BODY_TOP_M,
            resolution_m=OCC_RESOLUTION_M,
            margin_m=0.2,
            sample_step_m=OCC_SAMPLE_STEP_M,
            max_cells=OCC_MAX_CELLS,
            ego_actor_id=int(ego.id),
        )
        print(f"[{trial['trial_id']}] occupancy captured", flush=True)
        occupancy = _occupancy_evidence(capture, ego_state, scene_id=scene_id)
        occupancy.save(trial_dir / "occupancy.json")
        _write_json(trial_dir / "occupancy_capture.json", capture.to_dict())
        counts = occupancy.counts()
        center = target.bay.center_xy
        entry = target.alignment_target.entry_xy
        trial_result["occupancy"] = {
            "status_counts": {
                "clear": occupancy.clear_cell_count,
                "occupied": occupancy.occupied_cell_count,
                "unknown": occupancy.unknown_cell_count,
            },
            "step_m": occupancy.step_m,
            "coverage_xy_m": [round(v, 6) for v in occupancy.coverage_bounds],
            "coordinate_frame": occupancy.coordinate_frame,
            "frame_before": occupancy.frame_before,
            "frame_after": occupancy.frame_after,
            "target_center_cell_status": occupancy.status_at(center[0], center[1]),
            "target_entry_cell_status": occupancy.status_at(entry[0], entry[1]),
            "ego_excluded_cell_count": capture.ego_excluded_cell_count,
        }
        target_meta = _target_metadata(target)
        bundle = _bundle(
            scene_id=scene_id,
            target=target,
            ego=ego_state,
            images=images,
            occupancy=occupancy,
            target_meta=target_meta,
            instruction=INSTRUCTION,
        )
        bundle.save(trial_dir / "scene_evidence_bundle.json")
        trial_result["bundle"] = {
            "path": str(trial_dir / "scene_evidence_bundle.json"),
            "sha256": _sha256_file(trial_dir / "scene_evidence_bundle.json"),
            "ego_status": bundle.ego_status,
            "target_bay_id": bundle.target_bay_id,
            "occupancy_status": bundle.occupancy["status"],
        }

        prompt, prompt_metadata = build_scene_understanding_prompt(
            bundle, INSTRUCTION
        )
        (trial_dir / "taichu_prompt.txt").write_text(prompt, encoding="utf-8")
        _write_json(
            trial_dir / "taichu_prompt_metadata.json",
            {"metadata": prompt_metadata},
        )
        started = time.time()
        understanding = run_scene_understanding(
            backend,
            bundle,
            INSTRUCTION,
            max_images=2,
            registered_bay_ids=(TARGET_BAY_ID,),
        )
        elapsed = round(time.time() - started, 3)
        understanding.save(trial_dir / "scene_understanding.json")
        (trial_dir / "taichu_raw.txt").write_text(
            understanding.raw_output, encoding="utf-8"
        )
        trial_result["taichu"] = {
            "elapsed_s": elapsed,
            "understanding_path": str(trial_dir / "scene_understanding.json"),
            "understanding": understanding.to_metadata(),
        }

        regeneration = None
        if args.regeneration:
            regeneration = plan_rejection_driven_regeneration(
                target,
                ego_state,
                occupancy,
                scene_id=scene_id,
                task_id=args.task_id,
                max_rounds=2,
                round1_max_endpoints=3,
                max_candidates=24,
                image_association=trial_result["ego_image_association"],
            )
            plan = regeneration.final_plan
            regeneration.save(trial_dir / "regeneration.json")
            for round_ in regeneration.rounds:
                _write_json(
                    trial_dir / f"regeneration_round{round_.round_index}.json",
                    round_.joint_plan.to_metadata(),
                )
            _write_json(
                trial_dir / "regeneration_summary.json",
                regeneration.summary(),
            )
            trial_result["regeneration"] = regeneration.to_metadata(
                include_candidates=False
            )
            trial_result["regeneration_summary"] = regeneration.summary()
        else:
            plan = plan_pose_conditioned_target(
                target,
                ego_state,
                occupancy,
                scene_id=scene_id,
                task_id=args.task_id,
                max_endpoints=3,
                max_candidates=24,
                image_association=trial_result["ego_image_association"],
            )
        plan.save(trial_dir / "pose_conditioned_plan.json")
        trial_result["plan"] = plan.to_metadata()

        registry = build_production_registry()
        integration = integrate_pose_conditioned_skills(
            plan,
            bundle,
            understanding,
            instruction=INSTRUCTION,
            registry=registry,
        )
        _write_json(
            trial_dir / "skill_integration.json", integration.to_metadata()
        )
        if integration.candidate_contract is not None:
            contract = integration.candidate_contract
            _write_json(
                trial_dir / "candidate_contract.json",
                contract.to_metadata(),
            )
            if integration.graph_validation is not None:
                _write_json(
                    trial_dir / "candidate_contract_validation.json",
                    {
                        "candidate_contract_id": contract.contract_id,
                        "candidate_id": contract.candidate_id,
                        "generation_round": contract.generation_round,
                        "checks": {
                            key: value
                            for key, value in integration.graph_validation.checks.items()
                            if key.startswith("candidate_")
                        },
                        "issues": [
                            issue.to_dict()
                            for issue in integration.graph_validation.issues
                            if issue.code.startswith("CANDIDATE_")
                        ],
                    },
                )
        scene_graph_result = integration.scene_graph_result
        if scene_graph_result is not None:
            _write_json(
                trial_dir / "composition.json",
                scene_graph_result.composition.to_dict(),
            )
            if scene_graph_result.composition.graph is not None:
                _write_json(
                    trial_dir / "skill_graph.json",
                    scene_graph_result.composition.graph.to_dict(),
                )
        if integration.graph_validation is not None:
            _write_json(
                trial_dir / "validator_result.json",
                integration.graph_validation.to_dict(),
            )
        report = integration.evidence_gap_report
        if report is not None:
            _write_json(
                trial_dir / "evidence_gap_report.json",
                report.to_metadata(),
            )
            _write_json(
                trial_dir / "reobservation_requests.json",
                [
                    request.to_dict()
                    for request in report.reobservation_requests
                ],
            )
            graph = (
                None
                if scene_graph_result is None
                else scene_graph_result.composition.graph
            )
            composition = (
                None
                if scene_graph_result is None
                else scene_graph_result.composition
            )
            _write_json(
                trial_dir / "evidence_gap_validation.json",
                validate_evidence_gap_report(
                    report,
                    graph,
                    integration.graph_validation,
                    composition,
                ),
            )
            trial_result["evidence_gap_analysis"] = {
                "analysis_status": integration.evidence_gap_analysis_status,
                "graph_readiness": report.graph_readiness,
                "summary": report.summary,
                "gap_types": sorted(
                    {
                        gap.gap_type
                        for gap in (*report.gaps, *report.unresolvable_gaps)
                    }
                ),
                "request_types": sorted(
                    {
                        request.request_type
                        for request in report.reobservation_requests
                    }
                ),
            }
        else:
            trial_result["evidence_gap_analysis"] = {
                "analysis_status": integration.evidence_gap_analysis_status,
                "graph_readiness": None,
                "summary": None,
                "gap_types": [],
                "request_types": [],
            }
        trial_result["integration"] = integration.to_metadata()
        trial_result["status"] = "COMPLETED"
        trial_result["_objects"] = {
            "plan": plan,
            "integration": integration,
            "ego_state": ego_state,
            "occupancy": occupancy,
        }
    finally:
        cleanup = _destroy_actor(ego) if ego is not None else None
        if cleanup is not None:
            trial_result["ego_cleanup"] = cleanup
        # Destroy is asynchronous on the server; re-read once it settles.
        time.sleep(1.0)
        actors_after = len(list(world.get_actors()))
        leftover = [
            int(actor.id)
            for actor in world.get_actors()
            if str(actor.attributes.get("role_name", "")).startswith(
                "vln_cap1702"
            )
        ]
        remaining = [
            {
                "actor_id": int(actor.id),
                "type_id": str(actor.type_id),
                "role_name": str(actor.attributes.get("role_name", "")),
            }
            for actor in world.get_actors()
        ]
        trial_result["actor_cleanup"] = {
            "actors_before": actors_before,
            "actors_after_destroy": actors_after,
            "actor_count_delta": actors_after - actors_before,
            "leftover_vln_cap1702_actors": leftover,
            "remaining_actors": remaining,
            "clean": not leftover,
        }
        _write_json(trial_dir / "actor_cleanup.json", trial_result["actor_cleanup"])
    return trial_result


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--task-id", default=TASK_ID)
    parser.add_argument(
        "--regeneration",
        action="store_true",
        help="enable bounded CAP-17.02-02 rejection-driven regeneration",
    )
    parser.add_argument(
        "--out-dir",
        default=str(REPO_ROOT / "docs/evidence/cap-17-02-01/run-01"),
    )
    parser.add_argument("--base-url", default="http://127.0.0.1:8100")
    parser.add_argument("--max-new-tokens", type=int, default=4096)
    parser.add_argument("--temperature", type=float, default=0.0)
    parser.add_argument("--timeout", type=float, default=600.0)
    parser.add_argument("--carla-timeout", type=float, default=120.0)
    args = parser.parse_args(argv)

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    result: dict = {
        "task_id": args.task_id,
        "started_utc": _utc_now(),
        "command": sys.argv,
        "carla_endpoint": f"{args.host}:{args.port}",
        "taichu_endpoint": args.base_url,
        "status": None,
        "error": None,
        "instruction": INSTRUCTION,
        "baseline": {
            "branch": "cap-learn-04-trajectory-to-skill",
            "head": "cb262eaf2f5004b3112339ac485d979e9f869962",
        },
        "safety": {
            "vehicle_motion": "NONE",
            "apply_control": False,
            "set_transform": False,
            "kernel_session": "ABSENT_BY_DESIGN",
            "permit": "ABSENT_BY_DESIGN",
            "hmac": "ABSENT_BY_DESIGN",
            "parking_move": "NOT_CALLED",
            "thresholds": {
                "max_steer_deg": 45.0,
                "min_turn_radius_m": 3.0,
                "route_deviation_m": 0.50,
                "bay_boundary_prediction_m": 0.75,
                "approach_position_tolerance_m": 0.10,
                "approach_heading_tolerance_deg": 1.5,
                "command_clamp": 0.900,
            },
        },
    }
    client = None
    exit_code = 5
    try:
        client = carla.Client(args.host, args.port)
        client.set_timeout(args.carla_timeout)
        world = client.get_world()
        settings = world.get_settings()
        result["carla"] = {
            "server_version": client.get_server_version(),
            "client_version": client.get_client_version(),
            "map_name": world.get_map().name,
            "settings_read_only": {
                "synchronous_mode": bool(settings.synchronous_mode),
                "fixed_delta_seconds": settings.fixed_delta_seconds,
                "no_rendering_mode": bool(settings.no_rendering_mode),
            },
            "actors_before": len(list(world.get_actors())),
            "existing_vln_cap1702_actors": [
                int(actor.id)
                for actor in world.get_actors()
                if str(actor.attributes.get("role_name", "")).startswith(
                    "vln_cap1702"
                )
            ],
        }
        if result["carla"]["existing_vln_cap1702_actors"]:
            raise RuntimeError(
                "a previous vln_cap1702 actor is still present; refusing to run"
            )
        target = load_measured_target_from_evidence(
            EVIDENCE_ROOT / "bay_geometry.json",
            EVIDENCE_ROOT / "entry_plan.json",
            registration_id=f"{TARGET_BAY_ID}:{TARGET_SLOT_ID}",
            measured_at_utc="2026-11-29T00:00:00+00:00",
            instruction_terms=("east11", "东侧11号", "东侧 11 号"),
            candidate_id="east11_approach_entry",
        )
        if target.bay_id in ("bay03", "bay11"):
            raise RuntimeError("the selected target must not be bay03/bay11")
        result["target"] = _target_metadata(target)
        backend = ZDTaichuServerBackend(
            base_url=args.base_url,
            timeout=args.timeout,
            max_new_tokens=args.max_new_tokens,
            temperature=args.temperature,
            enable_thinking=True,
        )
        trials = []
        objects = {}
        for trial in TRIALS:
            trial_result = _run_trial(
                world=world,
                client=client,
                args=args,
                trial=trial,
                target=target,
                backend=backend,
                out_dir=out_dir,
                result=result,
            )
            objects[trial["trial_id"]] = trial_result.pop("_objects", None)
            trials.append(trial_result)
        result["trials"] = trials
        plan_a = objects["trial-A"]["plan"]
        plan_b = objects["trial-B"]["plan"]
        comparison = compare_pose_conditioned_plans(plan_a, plan_b)
        _write_json(out_dir / "comparison.json", comparison)
        result["comparison"] = comparison
        result["status"] = "COMPLETED"
        result["finished_utc"] = _utc_now()
        _write_json(out_dir / "result.json", result)
        manifest = {
            "schema": "vln.cap17_02_01.manifest.v1",
            "files": {
                str(path.relative_to(out_dir)): _sha256_file(path)
                for path in sorted(out_dir.rglob("*"))
                if path.is_file() and path.name != "manifest.json"
            },
        }
        _write_json(out_dir / "manifest.json", manifest)
        print(
            json.dumps(
                {
                    "status": result["status"],
                    "target": target.identity,
                    "trial_A": {
                        "ego_actor": trials[0]["ego_spawn"]["actor_id"],
                        "plan_status": plan_a.joint_plan.status,
                        "feasible_count": sum(
                            1 for c in plan_a.joint_plan.candidates if c.feasible
                        ),
                        "integration_status": trials[0]["integration"]["status"],
                    },
                    "trial_B": {
                        "ego_actor": trials[1]["ego_spawn"]["actor_id"],
                        "plan_status": plan_b.joint_plan.status,
                        "feasible_count": sum(
                            1 for c in plan_b.joint_plan.candidates if c.feasible
                        ),
                        "integration_status": trials[1]["integration"]["status"],
                    },
                    "meaningful_pose_conditioned_difference": comparison[
                        "meaningful_pose_conditioned_difference"
                    ],
                    "difference_fields": [
                        item["field"] for item in comparison["differences"]
                    ],
                    "out_dir": str(out_dir),
                },
                ensure_ascii=False,
                indent=1,
            )
        )
        exit_code = 0
    except Exception as error:  # noqa: BLE001 - recorded, not hidden
        result["status"] = "FAILED"
        result["error"] = f"{type(error).__name__}: {error}"
        result["finished_utc"] = _utc_now()
        _write_json(out_dir / "result.json", result)
        print(json.dumps(result, ensure_ascii=False, indent=1, default=str))
        exit_code = 5
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())