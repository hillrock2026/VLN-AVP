#!/usr/bin/env python3
"""CAP-17.02-03-02B: drive real CARLA re-observation from 02A evidence gaps.

Two production modes are supported:

1. ``--source-report-dir`` consumes a real archived 02A trial report and
   re-observes at the archived Ego pose (used by Experiment A).
2. ``--generate-source --pose X Y YAW`` runs the real 02A production chain
   (real CARLA Ego/RGB/occupancy, production planner/validator/analyzer) and
   then consumes the resulting request (used by Experiment B).

The experiment is stationary: the Ego is spawned at a measured pose, never
controlled or transformed, and the same live Ego is used for the source pass
and the re-observation pass when the source is generated. No Kernel session,
permit, HMAC, ``parking.move`` or vehicle motion is created.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import shutil
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace

REPO_ROOT = Path(__file__).resolve().parents[1]
for candidate in (REPO_ROOT / "src", REPO_ROOT / "scripts"):
    if str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))

import carla  # noqa: E402  (CARLA venv only)

import cap17_02_01_scene_adaptive as cap17  # noqa: E402
from vln.carla.live_planning import (  # noqa: E402
    DEFAULT_BODY_BOTTOM_M,
    DEFAULT_BODY_TOP_M,
    capture_live_occupancy,
)
from vln.carla.observation import CameraFrame, write_rgb_png  # noqa: E402
from vln.carla.parking_entities import CameraPose  # noqa: E402
from vln.carla.reobservation_capture import (  # noqa: E402
    execute_reobservation,
)
from vln.carla.rejection_regeneration import (  # noqa: E402
    plan_rejection_driven_regeneration,
)
from vln.carla.runtime_occupancy import ObservationView  # noqa: E402
from vln.carla.scene_identity import (  # noqa: E402
    build_canonical_scene_identity,
)
from vln.carla.scene_adaptive_planning import (  # noqa: E402
    EgoObservation,
    OccupancyEvidence,
    associate_ego_images,
    integrate_pose_conditioned_skills,
    load_measured_target_from_evidence,
)
from vln.carla.scene_understanding import (  # noqa: E402
    ImageEvidence,
    SceneEvidenceBundle,
    parse_scene_understanding,
)
from vln.carla.target_descriptor_config import (  # noqa: E402
    DEFAULT_TARGET_DESCRIPTOR_CONFIG,
    load_target_descriptor_config,
)
from vln.skills.evidence_gap import EvidenceGapReport  # noqa: E402
from vln.skills.reobservation import (  # noqa: E402
    ReobservationRequestConsumer,
)

TASK_ID = "CAP-17.02-03-02B"
_DEFAULT_CONFIG = load_target_descriptor_config(DEFAULT_TARGET_DESCRIPTOR_CONFIG)
TARGET_BAY_ID = _DEFAULT_CONFIG.target_id
TARGET_SLOT_ID = _DEFAULT_CONFIG.slot_node_id
REGISTRATION_ID = _DEFAULT_CONFIG.registration_id
CANDIDATE_ID = _DEFAULT_CONFIG.candidate_id
INSTRUCTION_TERMS = _DEFAULT_CONFIG.instruction_terms
EVIDENCE_ROOT = _DEFAULT_CONFIG.evidence_root
MEASURED_AT_UTC = "2026-11-29T00:00:00+00:00"
INSTRUCTION = _DEFAULT_CONFIG.instruction
_ACTIVE_CONFIG_PATH = DEFAULT_TARGET_DESCRIPTOR_CONFIG


def _validate_occupancy_polygon(
    polygon: object, *, target_id: str
) -> tuple[tuple[float, float], ...] | None:
    """Return a legal target polygon or ``None``; never a foreign default.

    A descriptor without its own observation region is an evidence gap, not a
    reason to observe east11's area. A malformed region is also refused so a
    typo cannot silently become an occupancy claim.
    """

    if polygon is None:
        return None
    try:
        points = tuple(
            (float(point[0]), float(point[1])) for point in polygon
        )
    except (TypeError, ValueError, IndexError):
        raise ValueError(
            f"target {target_id!r} live_region_polygon is malformed"
        ) from None
    if len(points) < 3:
        raise ValueError(
            f"target {target_id!r} live_region_polygon needs at least 3 points"
        )
    if any(
        not math.isfinite(value)
        for point in points
        for value in point
    ):
        raise ValueError(
            f"target {target_id!r} live_region_polygon has non-finite coordinates"
        )
    area = 0.0
    for index, point in enumerate(points):
        nxt = points[(index + 1) % len(points)]
        area += point[0] * nxt[1] - nxt[0] * point[1]
    if abs(area) * 0.5 <= 1e-6:
        raise ValueError(
            f"target {target_id!r} live_region_polygon has zero area"
        )
    return points


def _occupancy_region_gap(*, target_id: str) -> dict:
    return {
        "schema": "vln.cap17.occupancy_region_gap.v1",
        "gap_type": "target_occupancy_region_unavailable",
        "target_id": target_id,
        "reason": (
            "the target descriptor/config declares no live_region_polygon; "
            "no other target's region may be substituted"
        ),
        "occupancy_status": "UNKNOWN",
        "clear_or_vacant": False,
    }


def _apply_config(path: Path) -> None:
    """Select one descriptor for the whole runner (defaults to east11)."""

    global TARGET_BAY_ID, TARGET_SLOT_ID, REGISTRATION_ID, CANDIDATE_ID
    global INSTRUCTION, INSTRUCTION_TERMS, EVIDENCE_ROOT, OCC_POLYGON
    global SOURCE_UNDERSTANDING, _ACTIVE_CONFIG_PATH
    config = load_target_descriptor_config(path, repo_root=REPO_ROOT)
    TARGET_BAY_ID = config.target_id
    TARGET_SLOT_ID = config.slot_node_id
    REGISTRATION_ID = config.registration_id
    CANDIDATE_ID = config.candidate_id
    INSTRUCTION = config.instruction
    INSTRUCTION_TERMS = config.instruction_terms
    EVIDENCE_ROOT = config.evidence_root
    OCC_POLYGON = _validate_occupancy_polygon(
        config.live_region_polygon, target_id=config.target_id
    )
    SOURCE_UNDERSTANDING = config.source_understanding_path
    _ACTIVE_CONFIG_PATH = Path(path)
EGO_ROLE = "vln_02b_ego"
CAM_W, CAM_H = 960, 540
OCC_GROUND_TOP_M = 5.82
OCC_BODY_BOTTOM_M = 5.90
OCC_BODY_TOP_M = 7.40
OCC_RESOLUTION_M = 0.40
OCC_SAMPLE_STEP_M = 0.10
OCC_MAX_CELLS = 9000
OCC_POLYGON = _validate_occupancy_polygon(
    _DEFAULT_CONFIG.live_region_polygon, target_id=_DEFAULT_CONFIG.target_id
)
SOURCE_UNDERSTANDING = _DEFAULT_CONFIG.source_understanding_path


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _write_json(path: Path, payload: Any) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False, default=str) + "\n",
        encoding="utf-8",
    )
    return path


def _manifest(root: Path) -> dict:
    files = {}
    excluded = {"run_manifest.json", "run_manifest.sha256", "result.json"}
    for path in sorted(root.rglob("*")):
        if not path.is_file() or path.name in excluded:
            continue
        files[str(path.relative_to(root))] = _sha256_file(path)
    payload = {
        "schema": "vln.cap17_02_03_02b.manifest.v1",
        "created_at_utc": _utc_now(),
        "files": files,
    }
    _write_json(root / "run_manifest.json", payload)
    digest = hashlib.sha256(
        json.dumps(files, sort_keys=True).encode("utf-8")
    ).hexdigest()
    (root / "run_manifest.sha256").write_text(
        "".join(
            f"{value}  {name}\n" for name, value in sorted(files.items())
        ),
        encoding="utf-8",
    )
    return {"files": len(files), "manifest_digest_sha256": digest}


def _camera_pose_from_image(image: Mapping[str, Any]) -> CameraPose | None:
    try:
        world = image["camera_transform"]["world"]
        location = world["location_m"]
        rotation = world["rotation_deg"]
        return CameraPose(
            float(location["x"]),
            float(location["y"]),
            float(location["z"]),
            float(rotation["yaw"]),
            float(rotation["pitch"]),
            float(rotation["roll"]),
        )
    except (KeyError, TypeError, ValueError):
        return None


def _copy_archived_source(report_dir: Path, out_dir: Path) -> Path:
    destination = out_dir / "source_02a"
    destination.mkdir(parents=True, exist_ok=True)
    names = (
        "evidence_gap_report.json",
        "reobservation_requests.json",
        "evidence_gap_validation.json",
        "scene_evidence.json",
        "scene_evidence_bundle.json",
        "ego_state.json",
        "ego_image_association.json",
        "occupancy.json",
        "occupancy_capture.json",
        "validator_result.json",
        "candidate_contract.json",
        "candidate_contract_validation.json",
        "composition.json",
        "skill_graph.json",
        "skill_integration.json",
        "pose_conditioned_plan.json",
        "scene_understanding.json",
        "understanding_provenance.json",
        "front.png",
        "high.png",
    )
    copied = []
    for name in names:
        source = report_dir / name
        if not source.is_file():
            continue
        shutil.copy2(source, destination / name)
        copied.append(name)
    _write_json(
        destination / "source_index.json",
        {
            "source_dir": str(report_dir),
            "copied_files": copied,
            "model_inference_reused": True,
            "semantic_note": (
                "archived real 02A source evidence; no new Taichu inference"
            ),
        },
    )
    return destination


def _load_archived_source(report_dir: Path) -> dict:
    report = EvidenceGapReport.load(
        report_dir / "evidence_gap_report.json",
        requests_path=report_dir / "reobservation_requests.json",
    )
    ego_state = json.loads(
        (report_dir / "ego_state.json").read_text(encoding="utf-8")
    )
    bundle = json.loads(
        (report_dir / "scene_evidence_bundle.json").read_text(
            encoding="utf-8"
        )
    )
    prior_poses = tuple(
        pose
        for pose in (
            _camera_pose_from_image(image) for image in bundle["images"]
        )
        if pose is not None
    )
    prior_sha = tuple(
        str(image.get("sha256") or "") for image in bundle["images"]
    )
    pose = ego_state["pose"]
    source_grid = None
    occupancy_path = report_dir / "occupancy.json"
    if occupancy_path.is_file():
        occupancy = json.loads(occupancy_path.read_text(encoding="utf-8"))
        source_grid = {
            "origin_xy_m": occupancy.get("origin_xy_m"),
            "step_m": occupancy.get("step_m"),
        }
    understanding_provenance = None
    understanding_path = report_dir / "understanding_provenance.json"
    if understanding_path.is_file():
        understanding_provenance = json.loads(
            understanding_path.read_text(encoding="utf-8")
        )
    return {
        "report": report,
        "pose": {
            "x": float(pose["x"]),
            "y": float(pose["y"]),
            "z": float(pose["z"]),
            "yaw_deg": float(pose["yaw_deg"]),
        },
        "prior_camera_poses": prior_poses,
        "prior_evidence_sha256": prior_sha,
        "source_actor_id": int(ego_state["actor_id"]),
        "source_dir": str(report_dir),
        "source_grid": source_grid,
        "understanding_provenance": understanding_provenance,
    }


def _measured_target():
    return load_measured_target_from_evidence(
        EVIDENCE_ROOT / "bay_geometry.json",
        EVIDENCE_ROOT / "entry_plan.json",
        registration_id=REGISTRATION_ID,
        measured_at_utc=MEASURED_AT_UTC,
        instruction_terms=INSTRUCTION_TERMS,
        candidate_id=CANDIDATE_ID,
    )


def _generate_source(
    *,
    world,
    out_dir: Path,
    pose: Mapping[str, float],
    target,
    args,
) -> dict:
    source_dir = out_dir / "source_02a"
    source_dir.mkdir(parents=True, exist_ok=True)
    trial = {
        "trial_id": "source",
        "description": "real 02A source pass for 02B",
        "x": float(pose["x"]),
        "y": float(pose["y"]),
        "z": float(pose["z"]),
        "yaw_deg": float(pose["yaw_deg"]),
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
    }
    ego, _ = cap17._spawn_ego(world, trial)
    if ego is None:
        raise RuntimeError("failed to spawn the 02B source Ego")
    try:
        images = cap17._capture_ego_views(world, ego, source_dir, trial["views"])
        snapshot = world.get_snapshot()
        ego_state = EgoObservation.from_actor(
            ego,
            map_name=str(world.get_map().name),
            frame=int(snapshot.frame),
            role_name=EGO_ROLE,
        )
        _write_json(source_dir / "ego_state.json", ego_state.to_metadata())
        _write_json(
            source_dir / "ego_image_association.json",
            associate_ego_images(ego_state, images),
        )
        identity = build_canonical_scene_identity(
            map_name=ego_state.map_name,
            ego_actor_id=int(ego.id),
            run_token=f"{int(time.time())}",
        )
        scene_id = identity.scene_id
        capture = capture_live_occupancy(
            world,
            carla,
            target=SimpleNamespace(footprint=target.bay.footprint),
            scene_id=scene_id,
            run_id=f"cap17-02b-source-{int(time.time())}",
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
            source_run_id=f"{scene_id}:{capture.frame_after}",
            frame_before=capture.frame_before,
            frame_after=capture.frame_after,
            source="vln.carla.live_planning:capture_live_occupancy",
            views=(view,),
            evidence_refs=(
                f"occupancy_capture:{capture.frame_before}-{capture.frame_after}",
            ),
        )
        occupancy.save(source_dir / "occupancy.json")
        _write_json(
            source_dir / "occupancy_capture.json", capture.to_dict()
        )
        if args.run_taichu:
            from vln.carla.scene_understanding import run_scene_understanding
            from vln.vlm.server_client import ZDTaichuServerBackend

            target_meta = cap17._target_metadata(target)
            bundle = cap17._bundle(
                scene_id=scene_id,
                target=target,
                ego=ego_state,
                images=images,
                occupancy=occupancy,
                target_meta=target_meta,
                instruction=INSTRUCTION,
            )
            backend = ZDTaichuServerBackend(
                base_url=args.base_url,
                timeout=args.timeout,
                max_new_tokens=args.max_new_tokens,
                temperature=0.0,
                enable_thinking=True,
            )
            understanding = run_scene_understanding(
                backend,
                bundle,
                INSTRUCTION,
                max_images=2,
                registered_bay_ids=(TARGET_BAY_ID,),
            )
            understanding.save(source_dir / "scene_understanding.json")
            understanding_provenance = {
                "mode": "FRESH_REAL_TAICHU_INFERENCE",
                "model": "ZDTaichu5.0-9B",
                "endpoint": args.base_url,
            }
        else:
            payload = json.loads(
                SOURCE_UNDERSTANDING.read_text(encoding="utf-8")
            )
            understanding = parse_scene_understanding(
                payload["view_outputs"][0]["raw_output"],
                registered_bay_ids=(TARGET_BAY_ID,),
            )
            understanding.save(source_dir / "scene_understanding.json")
            understanding_provenance = {
                "mode": "REUSED_REAL_TAICHU_OUTPUT",
                "source": str(SOURCE_UNDERSTANDING),
                "note": (
                    "same real east11 scene/target; no model inference was "
                    "re-run for the 02B source pass"
                ),
            }
        _write_json(
            source_dir / "understanding_provenance.json",
            understanding_provenance,
        )
        target_meta = cap17._target_metadata(target)
        bundle = cap17._bundle(
            scene_id=scene_id,
            target=target,
            ego=ego_state,
            images=images,
            occupancy=occupancy,
            target_meta=target_meta,
            instruction=INSTRUCTION,
        )
        bundle.save(source_dir / "scene_evidence_bundle.json")
        regeneration = plan_rejection_driven_regeneration(
            target,
            ego_state,
            occupancy,
            scene_id=scene_id,
            task_id=TASK_ID,
            max_rounds=2,
            round1_max_endpoints=3,
            max_candidates=24,
            image_association={},
        )
        plan = regeneration.final_plan
        plan.save(source_dir / "pose_conditioned_plan.json")
        regeneration.save(source_dir / "regeneration.json")
        integration = integrate_pose_conditioned_skills(
            plan,
            bundle,
            understanding,
            instruction=INSTRUCTION,
        )
        report = integration.evidence_gap_report
        if report is None:
            raise RuntimeError("02A source did not produce an evidence gap report")
        _write_json(
            source_dir / "skill_integration.json",
            integration.to_metadata(),
        )
        _write_json(
            source_dir / "evidence_gap_report.json", report.to_metadata()
        )
        _write_json(
            source_dir / "reobservation_requests.json",
            [item.to_dict() for item in report.reobservation_requests],
        )
        if integration.graph_validation is not None:
            _write_json(
                source_dir / "validator_result.json",
                integration.graph_validation.to_dict(),
            )
        if integration.candidate_contract is not None:
            _write_json(
                source_dir / "candidate_contract.json",
                integration.candidate_contract.to_metadata(),
            )
        if integration.scene_graph_result is not None:
            _write_json(
                source_dir / "composition.json",
                integration.scene_graph_result.composition.to_dict(),
            )
            graph = integration.scene_graph_result.composition.graph
            if graph is not None:
                _write_json(source_dir / "skill_graph.json", graph.to_dict())
        prior_poses = tuple(
            pose
            for pose in (
                _camera_pose_from_image(image.to_metadata())
                for image in images
            )
            if pose is not None
        )
        prior_sha = tuple(image.sha256 for image in images)
        return {
            "report": report,
            "ego_actor": ego,
            "ego_state": ego_state,
            "pose": {
                "x": ego_state.x,
                "y": ego_state.y,
                "z": ego_state.z,
                "yaw_deg": ego_state.yaw_deg,
            },
            "prior_camera_poses": prior_poses,
            "prior_evidence_sha256": prior_sha,
            "source_actor_id": int(ego.id),
            "source_dir": str(source_dir),
            "source_scene_id": scene_id,
            "scene_identity": identity.to_metadata(),
            "integration_status": integration.status,
            "understanding_provenance": understanding_provenance,
            "source_grid": capture.grid,
        }
    except Exception:
        try:
            ego.destroy()
        except Exception:
            pass
        raise


def _spawn_ego_at(world, pose: Mapping[str, float]):
    # The archived pose is a settled physics pose; use it first, then the
    # production spawn clearance if the body is embedded in the floor.
    heights = [5.787, float(pose["z"]), 5.82]
    last_error = None
    for height in dict.fromkeys(round(value, 6) for value in heights):
        trial = {
            "trial_id": "reobserve",
            "x": float(pose["x"]),
            "y": float(pose["y"]),
            "z": height,
            "yaw_deg": float(pose["yaw_deg"]),
        }
        try:
            ego, _ = cap17._spawn_ego(world, trial)
        except Exception as error:  # noqa: BLE001 - try the next clearance
            last_error = error
            continue
        if ego is not None:
            return ego
    raise RuntimeError(
        f"failed to spawn the 02B Ego at archived pose: {last_error}"
    )


def _cleanup(world, ego) -> dict:
    destroyed = False
    if ego is not None:
        try:
            ego.destroy()
            destroyed = True
        except Exception as error:
            return {"destroyed": False, "error": str(error)}
    time.sleep(1.0)
    leftover = [
        int(actor.id)
        for actor in world.get_actors()
        if str(actor.attributes.get("role_name", "")).startswith(
            ("vln_cap1702", "vln_02b")
        )
    ]
    for actor in list(world.get_actors()):
        if int(actor.id) in leftover:
            try:
                actor.destroy()
            except Exception:
                pass
    time.sleep(0.5)
    remaining = [
        int(actor.id)
        for actor in world.get_actors()
        if str(actor.attributes.get("role_name", "")).startswith(
            ("vln_cap1702", "vln_02b")
        )
    ]
    return {
        "destroyed": destroyed,
        "leftover_after_destroy": leftover,
        "remaining_vln_actors": remaining,
        "clean": not remaining,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--task-id", default=TASK_ID)
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--source-report-dir", default=None)
    parser.add_argument("--generate-source", action="store_true")
    parser.add_argument("--pose", nargs=3, type=float, default=None,
                        metavar=("X", "Y", "YAW_DEG"))
    parser.add_argument("--request-type", required=True)
    parser.add_argument("--base-url", default="http://127.0.0.1:8100")
    parser.add_argument("--max-new-tokens", type=int, default=4096)
    parser.add_argument("--timeout", type=float, default=600.0)
    parser.add_argument("--run-taichu", action="store_true")
    parser.add_argument("--carla-timeout", type=float, default=120.0)
    parser.add_argument(
        "--target-descriptor",
        default=str(DEFAULT_TARGET_DESCRIPTOR_CONFIG),
    )
    args = parser.parse_args(argv)
    if bool(args.source_report_dir) == bool(args.generate_source):
        parser.error(
            "exactly one of --source-report-dir or --generate-source is required"
        )
    if args.generate_source and args.pose is None:
        parser.error("--generate-source requires --pose X Y YAW_DEG")

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    result: dict = {
        "task_id": args.task_id,
        "started_utc": _utc_now(),
        "command": sys.argv,
        "carla_endpoint": f"{args.host}:{args.port}",
        "mode": (
            "ARCHIVED_02A_REPORT"
            if args.source_report_dir
            else "GENERATED_02A_SOURCE"
        ),
        "request_type": args.request_type,
        "status": None,
        "error": None,
        "safety": {
            "vehicle_motion": "NONE",
            "apply_control": False,
            "set_transform": False,
            "kernel_session": "ABSENT_BY_DESIGN",
            "permit": "ABSENT_BY_DESIGN",
            "hmac": "ABSENT_BY_DESIGN",
            "parking_move": "NOT_CALLED",
        },
    }
    try:
        _apply_config(Path(args.target_descriptor))
    except ValueError as error:
        gap = _occupancy_region_gap(target_id=str(args.target_descriptor))
        gap["reason"] = str(error)
        _write_json(out_dir / "evidence_gap.json", gap)
        result.update(status="EVIDENCE_GAP", error=str(error), evidence_gap=gap)
        _write_json(out_dir / "result.json", result)
        return 2
    if OCC_POLYGON is None:
        gap = _occupancy_region_gap(target_id=TARGET_BAY_ID)
        _write_json(out_dir / "evidence_gap.json", gap)
        result.update(
            status="EVIDENCE_GAP",
            error=gap["reason"],
            evidence_gap=gap,
        )
        _write_json(out_dir / "result.json", result)
        return 2
    client = carla.Client(args.host, args.port)
    client.set_timeout(args.carla_timeout)
    world = None
    ego = None
    exit_code = 5
    try:
        world = client.get_world()
        result["carla"] = {
            "server_version": client.get_server_version(),
            "client_version": client.get_client_version(),
            "map_name": world.get_map().name,
            "actors_before": len(list(world.get_actors())),
            "existing_vln_actors": [
                int(actor.id)
                for actor in world.get_actors()
                if str(actor.attributes.get("role_name", "")).startswith(
                    ("vln_cap1702", "vln_02b")
                )
            ],
        }
        if result["carla"]["existing_vln_actors"]:
            raise RuntimeError(
                "a previous VLN observation actor is still present; refusing"
            )
        target = _measured_target()
        if target.bay_id != TARGET_BAY_ID:
            raise RuntimeError(
                f"loaded target identity {target.bay_id!r} does not match "
                f"the descriptor target {TARGET_BAY_ID!r}"
            )

        if args.generate_source:
            pose = {
                "x": float(args.pose[0]),
                "y": float(args.pose[1]),
                "z": 5.787,
                "yaw_deg": float(args.pose[2]),
            }
            source = _generate_source(
                world=world,
                out_dir=out_dir,
                pose=pose,
                target=target,
                args=args,
            )
            ego = source["ego_actor"]
            report = source["report"]
            prior_poses = source["prior_camera_poses"]
            prior_sha = source["prior_evidence_sha256"]
            source_pose = source["pose"]
            source_actor_id = source["source_actor_id"]
            source_grid = source.get("source_grid")
            result["source"] = {
                "mode": "GENERATED_02A_SOURCE",
                "source_dir": source["source_dir"],
                "pose": source_pose,
                "ego_actor_id": source_actor_id,
                "scene_identity": source.get("scene_identity"),
                "integration_status": source["integration_status"],
                "understanding_provenance": source[
                    "understanding_provenance"
                ],
                "report_scene_id": report.scene_id,
                "report_scene_revision": report.scene_revision,
                "report_candidate_id": report.candidate_id,
                "request_count": len(report.reobservation_requests),
                "gap_summary": report.summary,
            }
        else:
            source_dir = Path(args.source_report_dir)
            _copy_archived_source(source_dir, out_dir)
            archived = _load_archived_source(source_dir)
            report = archived["report"]
            source_pose = archived["pose"]
            prior_poses = archived["prior_camera_poses"]
            prior_sha = archived["prior_evidence_sha256"]
            source_actor_id = archived["source_actor_id"]
            source_grid = archived.get("source_grid")
            ego = _spawn_ego_at(world, source_pose)
            result["source"] = {
                "mode": "ARCHIVED_02A_REPORT",
                "source_dir": str(source_dir),
                "pose": source_pose,
                "source_ego_actor_id": source_actor_id,
                "report_scene_id": report.scene_id,
                "report_scene_revision": report.scene_revision,
                "report_candidate_id": report.candidate_id,
                "request_count": len(report.reobservation_requests),
                "gap_summary": report.summary,
                "understanding_provenance": archived.get(
                    "understanding_provenance"
                ),
            }

        consumer = ReobservationRequestConsumer(
            expected_candidate_id=report.candidate_id,
            expected_scene_id=report.scene_id,
            expected_scene_revision=report.scene_revision,
            expected_target_id=target.bay_id,
        )
        consumption = consumer.consume(
            report, source_occupancy_grid=source_grid
        )
        _write_json(
            out_dir / "request_consumption.json",
            consumption.to_metadata(),
        )
        selected = [
            item
            for item in consumption.consumed
            if item.request_type == args.request_type
        ]
        if not selected:
            raise RuntimeError(
                "no consumable request of type "
                f"{args.request_type!r}; rejected="
                f"{[item.to_metadata() for item in consumption.rejected]}"
            )
        consumed = selected[0]
        result["consumption"] = {
            "summary": consumption.summary,
            "selected_request_id": consumed.request_id,
            "selected_gap_ids": list(consumed.gap_ids),
            "selected_gap_types": [gap.gap_type for gap in consumed.gaps],
            "required_modalities": list(consumed.required_sensor_modalities),
            "source_frame": consumed.source_frame,
            "region_recovery": dict(consumed.region_recovery),
            "observation_region": dict(consumed.observation_region),
        }
        observation, plan, association, capture = execute_reobservation(
            consumed,
            world=world,
            carla_module=carla,
            ego_actor=ego,
            target_footprint=target.bay.footprint,
            target_polygon=(
                tuple(
                    (float(point[0]), float(point[1]))
                    for point in consumed.target_region.get("polygon_m", ())
                )
                if consumed.target_region.get("polygon_m")
                else None
            ),
            ground_top_m=OCC_GROUND_TOP_M,
            body_bottom_m=OCC_BODY_BOTTOM_M,
            body_top_m=OCC_BODY_TOP_M,
            out_dir=out_dir,
            run_id=f"cap17-02b-{datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')}",
            width=CAM_W,
            height=CAM_H,
            occupancy_capture_polygon=OCC_POLYGON,
            max_views=1,
            prior_camera_poses=prior_poses,
            prior_evidence_sha256=prior_sha,
        )
        result["reobservation"] = {
            "request_id": consumed.request_id,
            "observation_result": observation.to_metadata(),
            "observation_plan": plan.to_metadata(),
            "association": association,
            "capture_summary": {
                "evidence_count": len(capture.get("evidence_refs", ())),
                "frames": capture.get("captured_frames"),
                "observed_modalities": capture.get(
                    "observed_modalities"
                ),
                "missing_modalities": capture.get("missing_modalities"),
                "failure_count": len(capture.get("failures", ())),
            },
            "prior_evidence_sha256": list(prior_sha),
        }
        result["status"] = "COMPLETED"
        result["finished_utc"] = _utc_now()
        _write_json(out_dir / "result.json", result)
        manifest = _manifest(out_dir)
        result["manifest"] = manifest
        _write_json(out_dir / "result.json", result)
        print(
            json.dumps(
                {
                    "status": result["status"],
                    "mode": result["mode"],
                    "request_type": args.request_type,
                    "request_id": consumed.request_id,
                    "observation_status": observation.status,
                    "association_status": observation.association_status,
                    "frames": [
                        {
                            "sim_frame": item.get("sim_frame"),
                            "sha256": item.get("sha256"),
                        }
                        for item in observation.captured_frames
                    ],
                    "manifest": manifest,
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
        if world is not None:
            result["cleanup"] = _cleanup(world, ego)
            ego = None
        _write_json(out_dir / "result.json", result)
        print(json.dumps(result, ensure_ascii=False, indent=1, default=str))
        exit_code = 5
    finally:
        if world is not None:
            result["cleanup"] = _cleanup(world, ego)
            _write_json(out_dir / "result.json", result)
            manifest = _manifest(out_dir)
            result["manifest"] = manifest
            _write_json(out_dir / "result.json", result)
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())