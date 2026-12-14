#!/usr/bin/env python3
"""CAP-17.02-03-02F: top-level evidence task orchestration entry.

This entry calls the production ``run_evidence_parking_task`` with real 02A/02B
02C artifacts. It is not a second planner: planning, graph composition,
validation and candidate decisions stay in the existing modules.

Modes:
  --case A|B   replay the real archived east11 02B/02C evidence.

The archived A/B observations are cross-revision without an explicit
compatibility proof, so the production Bundle Builder must refuse them. That
refusal is the expected 02F regression result for historical evidence.

No CARLA, Kernel session, permit, motion or parking completion is created.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import subprocess
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

from vln.carla.evidence_fusion import (  # noqa: E402
    FusionResult,
    boundary_frames_from_observation,
    boundary_frames_from_source_bundle,
    fuse_evidence,
    load_boundary_geometry,
    occupancy_frame_from_capture,
)
from vln.skills.reobservation import AssociationStatus  # noqa: E402
from vln.carla.evidence_planning import (  # noqa: E402
    EvidenceTaskInput,
    run_evidence_parking_task,
)
from vln.carla.north_w6_connector_search import CellGrid  # noqa: E402
from vln.carla.runtime_occupancy import ObservationView  # noqa: E402
from vln.carla.scene_adaptive_planning import (  # noqa: E402
    EgoObservation,
    OccupancyEvidence,
    load_measured_target_from_evidence,
)
from vln.carla.scene_understanding import (  # noqa: E402
    SceneEvidenceBundle,
    parse_scene_understanding,
)
from vln.carla.target_descriptor_config import (  # noqa: E402
    DEFAULT_TARGET_DESCRIPTOR_CONFIG,
    load_target_descriptor_config,
)
from vln.skills.evidence_gap import EvidenceGapReport  # noqa: E402
from vln.skills.reobservation import ObservationResult  # noqa: E402

TASK_ID = "CAP-17.02-03-02F"
_DEFAULT_CONFIG = load_target_descriptor_config(DEFAULT_TARGET_DESCRIPTOR_CONFIG)
TARGET_BAY_ID = _DEFAULT_CONFIG.target_id
TARGET_SLOT_ID = _DEFAULT_CONFIG.slot_node_id
REGISTRATION_ID = _DEFAULT_CONFIG.registration_id
CANDIDATE_ID = _DEFAULT_CONFIG.candidate_id
INSTRUCTION = _DEFAULT_CONFIG.instruction
INSTRUCTION_TERMS = _DEFAULT_CONFIG.instruction_terms
EVIDENCE_ROOT = _DEFAULT_CONFIG.evidence_root
_ACTIVE_CONFIG_PATH = DEFAULT_TARGET_DESCRIPTOR_CONFIG


def _apply_config(path: Path) -> None:
    """Select one descriptor for the whole runner (defaults to east11)."""

    global TARGET_BAY_ID, TARGET_SLOT_ID, REGISTRATION_ID, CANDIDATE_ID
    global INSTRUCTION, INSTRUCTION_TERMS, EVIDENCE_ROOT, _ACTIVE_CONFIG_PATH
    config = load_target_descriptor_config(path, repo_root=REPO_ROOT)
    TARGET_BAY_ID = config.target_id
    TARGET_SLOT_ID = config.slot_node_id
    REGISTRATION_ID = config.registration_id
    CANDIDATE_ID = config.candidate_id
    INSTRUCTION = config.instruction
    INSTRUCTION_TERMS = config.instruction_terms
    EVIDENCE_ROOT = config.evidence_root
    _ACTIVE_CONFIG_PATH = Path(path)
CASES = {
    "A": (
        REPO_ROOT / "docs/evidence/cap-17-02-03-02b/experiment-A-boundary",
        REPO_ROOT / "docs/evidence/cap-17-02-03-02c/fusion-A-boundary",
    ),
    "B": (
        REPO_ROOT / "docs/evidence/cap-17-02-03-02b/experiment-B-route-unknown",
        REPO_ROOT / "docs/evidence/cap-17-02-03-02c/fusion-B-occupancy",
    ),
}


def _json(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def _write_json(path: Path, payload: object) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False, default=str)
        + "\n",
        encoding="utf-8",
    )
    return path


def _ego(source_dir: Path) -> EgoObservation:
    payload = _json(source_dir / "ego_state.json")
    pose = payload["pose"]
    return EgoObservation(
        actor_id=payload["actor_id"],
        type_id=payload["type_id"],
        role_name=payload["role_name"],
        map_name=payload["map_name"],
        x=pose["x"],
        y=pose["y"],
        z=pose["z"],
        yaw_deg=pose["yaw_deg"],
        pitch_deg=pose["pitch_deg"],
        roll_deg=pose["roll_deg"],
        linear_velocity_mps=payload["linear_velocity_mps"],
        angular_velocity_deg_s=payload["angular_velocity_deg_s"],
        acceleration_mps2=payload["acceleration_mps2"],
        speed_mps=payload["speed_mps"],
        bounding_box=payload["bounding_box"],
        frame=payload["frame"],
        captured_at_utc=payload["captured_at_utc"],
    )


def _occupancy(source_dir: Path, *, scene_id: str) -> OccupancyEvidence:
    payload = _json(source_dir / "occupancy.json")
    nx, ny = payload["nx"], payload["ny"]
    statuses = ["UNKNOWN"] * (nx * ny)
    for cell in payload.get("clear_cells", ()) or ():
        statuses[cell["iy"] * nx + cell["ix"]] = (
            "KNOWN_CLEAR_AT_TESTED_QUERY"
        )
    for cell in payload.get("occupied_cells", ()) or ():
        statuses[cell["iy"] * nx + cell["ix"]] = "KNOWN_OBSTACLE"
    grid = CellGrid(
        payload["origin_xy_m"][0],
        payload["origin_xy_m"][1],
        payload["step_m"],
        nx,
        ny,
        tuple(statuses),
    )
    view = ObservationView(
        observation_id=f"{scene_id}:source_occupancy",
        source=str(payload.get("source") or "archived"),
        timestamp_utc=str(payload.get("captured_at_utc") or ""),
        coverage_bounds_m=tuple(grid.coverage_bounds),
        cell_count=len(statuses),
        viewpoint_xy_m=tuple(grid.coverage_bounds[:2]),
        viewpoint_yaw_deg=0.0,
    )
    return OccupancyEvidence.from_cell_grid(
        grid,
        scene_id=scene_id,
        captured_at_utc=str(payload.get("captured_at_utc") or ""),
        source_run_id=str(payload.get("source_run_id") or ""),
        frame_before=int(payload.get("frame_before") or 0),
        frame_after=int(payload.get("frame_after") or 0),
        source=str(payload.get("source") or "archived"),
        views=(view,),
        evidence_refs=tuple(payload.get("evidence_refs") or ()),
    )


def _understanding(source_dir: Path):
    payload = _json(source_dir / "scene_understanding.json")
    raw = None
    if payload.get("view_outputs"):
        raw = payload["view_outputs"][0].get("raw_output")
    if not raw:
        raw = payload.get("raw_output")
    if not raw:
        raise RuntimeError("archived scene understanding has no raw output")
    return parse_scene_understanding(raw, registered_bay_ids=(TARGET_BAY_ID,))


def _source_plan(source_dir: Path) -> dict:
    path = source_dir / "pose_conditioned_plan.json"
    if path.is_file():
        return _json(path)
    return {}


def _source_base_scene_id(source_dir: Path) -> str:
    occupancy = source_dir / "occupancy.json"
    if occupancy.is_file():
        value = str(_json(occupancy).get("scene_id") or "")
        if value:
            return value
    plan = _source_plan(source_dir)
    scene_id = str(plan.get("scene_id") or "")
    marker = ":round-"
    if marker in scene_id:
        return scene_id.rsplit(marker, 1)[0]
    return scene_id


def run_source_dir(source_dir: Path, fusion_path: Path) -> dict:
    report = EvidenceGapReport.load(
        source_dir / "evidence_gap_report.json",
        requests_path=source_dir / "reobservation_requests.json",
    )
    observation = ObservationResult.load(
        source_dir.parent / "observation_result.json"
    )
    fusion = FusionResult.from_metadata(_json(fusion_path))
    scene_bundle = SceneEvidenceBundle.load(
        source_dir / "scene_evidence_bundle.json"
    )
    target = load_measured_target_from_evidence(
        EVIDENCE_ROOT / "bay_geometry.json",
        EVIDENCE_ROOT / "entry_plan.json",
        registration_id=REGISTRATION_ID,
        measured_at_utc="2026-11-29T00:00:00+00:00",
        instruction_terms=INSTRUCTION_TERMS,
        candidate_id=CANDIDATE_ID,
    )
    plan = _source_plan(source_dir)
    task_id = str(plan.get("task_id") or "CAP-17.02-03-02B")
    planning_scene_id = _source_base_scene_id(source_dir)
    ego = _ego(source_dir)
    understanding = _understanding(source_dir)
    understanding_provenance_path = source_dir / "understanding_provenance.json"
    understanding_provenance = (
        _json(understanding_provenance_path)
        if understanding_provenance_path.is_file()
        else {}
    )
    captured = (observation.captured_frames or ({},))[0]
    task = EvidenceTaskInput(
        task_id=task_id,
        instruction=INSTRUCTION,
        target=target,
        ego=ego,
        occupancy=_occupancy(
            source_dir, scene_id=planning_scene_id
        ),
        scene_bundle=scene_bundle,
        understanding=understanding,
        report=report,
        fusion=fusion,
        observations=(observation,),
        requests=report.reobservation_requests,
        repo_root=REPO_ROOT,
        verify_files=True,
        planning_scene_id=planning_scene_id,
        metadata={
            "mode": "REAL_CARLA_STATIC_OBSERVATION",
            "source_dir": str(source_dir),
            "fusion_result": str(fusion_path),
            "taichu_provenance": understanding_provenance,
            "understanding": understanding.to_metadata(),
            "ego": ego.to_metadata(),
            "observation": {
                "observation_id": observation.observation_id,
                "request_id": observation.request_id,
                "scene_id": observation.scene_id,
                "scene_revision": observation.scene_revision,
                "source_scene_revision": observation.source_scene_revision,
                "source_frame": observation.source_frame,
                "ego_actor_id": observation.ego_actor_id,
                "source_ego_actor_id": observation.source_ego_actor_id,
                "captured_frame": dict(captured),
            },
        },
    )
    result = run_evidence_parking_task(
        task,
        execution_class="REAL_CARLA_STATIC_OBSERVATION",
        round1_max_endpoints=3,
        max_candidates=24,
    )
    out_dir = source_dir.parent
    result.save(out_dir / "episode.json")
    summary = {
        "mode": "REAL_CARLA_STATIC_OBSERVATION",
        "status": result.status,
        "episode_id": result.episode_id,
        "task_id": result.task_id,
        "scene_id": result.scene_id,
        "scene_revision": result.scene_revision,
        "candidate_id": result.candidate_id,
        "bundle_build_status": result.bundle_build.status,
        "bundle_build_reasons": list(result.bundle_build.reasons),
        "revalidation_status": (
            None if result.revalidation is None else result.revalidation.status
        ),
        "candidate_accepted": (
            None if result.decision is None else result.decision.accepted
        ),
        "rejection_codes": list(result.rejection_codes),
        "execution_class": result.execution_class,
        "parking_completed": result.parking_completed,
        "motion": result.motion,
    }
    _write_json(out_dir / "summary.json", summary)
    return summary


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _request_bbox(run_dir: Path, request_id: str):
    path = run_dir / "request_consumption.json"
    if not path.is_file():
        return None
    payload = _json(path)
    for item in payload.get("consumed", ()) or ():
        if str(item.get("request_id")) != str(request_id):
            continue
        for key in ("observation_region", "region_recovery"):
            bbox = (item.get(key) or {}).get("bbox_xy_m")
            if isinstance(bbox, (list, tuple)) and len(bbox) == 4:
                return [float(value) for value in bbox]
    return None


def _fuse_live_run(run_dir: Path, request_type: str) -> Path:
    source_dir = run_dir / "source_02a"
    report = EvidenceGapReport.load(
        source_dir / "evidence_gap_report.json",
        requests_path=source_dir / "reobservation_requests.json",
    )
    observation = ObservationResult.load(run_dir / "observation_result.json")
    bay = load_boundary_geometry(
        EVIDENCE_ROOT / "bay_geometry.json"
    )
    boundary_frames = boundary_frames_from_source_bundle(
        source_dir / "scene_evidence_bundle.json", repo_root=REPO_ROOT
    ) + boundary_frames_from_observation(observation, repo_root=REPO_ROOT)
    occupancy_requested = request_type == "OBSERVE_OCCUPANCY_REGION"
    occupancy_frames = ()
    bbox = None
    if occupancy_requested:
        occupancy_frames = (
            occupancy_frame_from_capture(
                source_dir / "occupancy.json",
                source_dir / "occupancy_capture.json",
                label="02A_SOURCE",
                observation_id="source",
                request_id="",
                associated=True,
                scene_id=report.scene_id,
                scene_revision=report.scene_revision,
                repo_root=REPO_ROOT,
            ),
            occupancy_frame_from_capture(
                run_dir / "occupancy.json",
                run_dir / "occupancy_capture.json",
                label="02B_NEW",
                observation_id=observation.observation_id,
                request_id=observation.request_id,
                associated=(
                    observation.association_status
                    == AssociationStatus.ASSOCIATED
                ),
                scene_id=observation.scene_id,
                scene_revision=observation.scene_revision,
                repo_root=REPO_ROOT,
            ),
        )
        bbox = _request_bbox(run_dir, observation.request_id)
    input_files = [
        source_dir / "evidence_gap_report.json",
        source_dir / "reobservation_requests.json",
        run_dir / "observation_result.json",
        run_dir / "request_consumption.json",
        source_dir / "scene_evidence_bundle.json",
        EVIDENCE_ROOT / "bay_geometry.json",
        source_dir / "occupancy.json",
        source_dir / "occupancy_capture.json",
    ]
    if occupancy_requested:
        input_files.extend(
            [run_dir / "occupancy.json", run_dir / "occupancy_capture.json"]
        )
    input_files = [path for path in input_files if path.is_file()]
    fusion = fuse_evidence(
        report=report,
        observations=(observation,),
        boundary_geometry=bay,
        boundary_frames=boundary_frames,
        occupancy_frames=occupancy_frames,
        boundary_requested=True,
        occupancy_requested=occupancy_requested,
        floor_z_m=5.82,
        target_id=TARGET_BAY_ID,
        source_geometry_status=(
            "derived_from_measured_geometry_estimated_boundary"
        ),
        request_bbox=bbox,
        input_paths={
            "files_sha256": {
                str(path): _sha256(path) for path in input_files
            }
        },
    )
    path = run_dir / "fusion_result.json"
    fusion.save(path)
    return path


def _decimal(value: float) -> str:
    # argparse parses ``-1.2e-05`` as an option, not a negative number, so a
    # scientific-notation yaw must cross the CLI boundary as plain decimal.
    return format(float(value), ".17f")


def generate_live(
    *,
    pose: tuple[float, float, float],
    request_type: str,
    out_dir: Path,
    lmdrive_python: str,
    max_new_tokens: int,
    timeout_s: float,
) -> dict:
    out_dir.mkdir(parents=True, exist_ok=True)
    command = [
        lmdrive_python,
        str(REPO_ROOT / "scripts/cap17_02_03_02b_reobserve.py"),
        "--generate-source",
        "--target-descriptor",
        str(_ACTIVE_CONFIG_PATH),
        "--pose",
        _decimal(pose[0]),
        _decimal(pose[1]),
        _decimal(pose[2]),
        "--request-type",
        request_type,
        "--out-dir",
        str(out_dir),
        "--run-taichu",
        "--max-new-tokens",
        str(max_new_tokens),
        "--timeout",
        str(timeout_s),
    ]
    env = os.environ.copy()
    env["PYTHONPATH"] = str(REPO_ROOT / "src")
    completed = subprocess.run(
        command,
        cwd=str(REPO_ROOT),
        env=env,
        capture_output=True,
        text=True,
        timeout=timeout_s + 120.0,
    )
    if completed.returncode != 0:
        return {
            "status": "BLOCKED",
            "stage": "02B_REOBSERVATION",
            "returncode": completed.returncode,
            "stdout_tail": completed.stdout[-2000:],
            "stderr_tail": completed.stderr[-2000:],
        }
    fusion_path = _fuse_live_run(out_dir, request_type)
    return run_source_dir(out_dir / "source_02a", fusion_path)


def run_case(case: str) -> dict:
    source_dir, fusion_dir = CASES[case]
    report = EvidenceGapReport.load(
        source_dir / "source_02a/evidence_gap_report.json",
        requests_path=source_dir / "source_02a/reobservation_requests.json",
    )
    observation = ObservationResult.load(source_dir / "observation_result.json")
    fusion = FusionResult.from_metadata(
        _json(fusion_dir / "fusion_result.json")
    )
    scene_bundle = SceneEvidenceBundle.load(
        source_dir / "source_02a/scene_evidence_bundle.json"
    )
    target = load_measured_target_from_evidence(
        EVIDENCE_ROOT / "bay_geometry.json",
        EVIDENCE_ROOT / "entry_plan.json",
        registration_id=REGISTRATION_ID,
        measured_at_utc="2026-11-29T00:00:00+00:00",
        instruction_terms=INSTRUCTION_TERMS,
        candidate_id=CANDIDATE_ID,
    )
    task = EvidenceTaskInput(
        task_id=TASK_ID,
        instruction=INSTRUCTION,
        target=target,
        ego=_ego(source_dir / "source_02a"),
        occupancy=_occupancy(
            source_dir / "source_02a", scene_id=report.scene_id
        ),
        scene_bundle=scene_bundle,
        understanding=_understanding(source_dir / "source_02a"),
        report=report,
        fusion=fusion,
        observations=(observation,),
        requests=report.reobservation_requests,
        repo_root=REPO_ROOT,
        verify_files=True,
        metadata={
            "mode": "OFFLINE_ARCHIVED_02C",
            "source_dir": str(source_dir),
            "fusion_dir": str(fusion_dir),
        },
    )
    result = run_evidence_parking_task(
        task,
        execution_class="OFFLINE",
        round1_max_endpoints=3,
        max_candidates=24,
    )
    out_dir = REPO_ROOT / f"docs/evidence/cap-17-02-03-02f/offline-{case}"
    result.save(out_dir / "episode.json")
    summary = {
        "case": case,
        "status": result.status,
        "episode_id": result.episode_id,
        "bundle_build_status": result.bundle_build.status,
        "bundle_build_reasons": list(result.bundle_build.reasons),
        "revalidation_status": (
            None if result.revalidation is None else result.revalidation.status
        ),
        "candidate_accepted": (
            None if result.decision is None else result.decision.accepted
        ),
        "rejection_codes": list(result.rejection_codes),
        "execution_class": result.execution_class,
        "parking_completed": result.parking_completed,
        "motion": result.motion,
    }
    _write_json(out_dir / "summary.json", summary)
    return summary


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=sorted(CASES))
    parser.add_argument("--source-dir", default=None)
    parser.add_argument("--fusion-result", default=None)
    parser.add_argument("--generate-live", action="store_true")
    parser.add_argument("--pose", nargs=3, type=float, default=None,
                        metavar=("X", "Y", "YAW_DEG"))
    parser.add_argument("--request-type", default=None)
    parser.add_argument("--out-dir", default=None)
    parser.add_argument(
        "--lmdrive-python",
        default="/home/gaosong/anaconda3/envs/LMdrive/bin/python",
    )
    parser.add_argument("--max-new-tokens", type=int, default=4096)
    parser.add_argument("--timeout", type=float, default=600.0)
    parser.add_argument(
        "--target-descriptor",
        default=str(DEFAULT_TARGET_DESCRIPTOR_CONFIG),
    )
    args = parser.parse_args(argv)
    _apply_config(Path(args.target_descriptor))
    modes = sum(
        bool(value)
        for value in (args.case, args.source_dir, args.generate_live)
    )
    if modes != 1:
        parser.error(
            "exactly one of --case, --source-dir or --generate-live is required"
        )
    if args.source_dir:
        if not args.fusion_result:
            parser.error("--source-dir requires --fusion-result")
        summary = run_source_dir(
            Path(args.source_dir).resolve(),
            Path(args.fusion_result).resolve(),
        )
    elif args.generate_live:
        if args.pose is None or not args.request_type or not args.out_dir:
            parser.error(
                "--generate-live requires --pose, --request-type and --out-dir"
            )
        summary = generate_live(
            pose=(args.pose[0], args.pose[1], args.pose[2]),
            request_type=args.request_type,
            out_dir=Path(args.out_dir).resolve(),
            lmdrive_python=args.lmdrive_python,
            max_new_tokens=args.max_new_tokens,
            timeout_s=args.timeout,
        )
    else:
        summary = run_case(args.case)
    print(json.dumps(summary, indent=1, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())