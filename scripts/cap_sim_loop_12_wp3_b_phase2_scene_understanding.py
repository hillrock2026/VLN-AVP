#!/usr/bin/env python3
"""CAP-SIM-LOOP-12-WP3-B Phase 2B/2D: real RGB -> Taichu -> Grounding/SkillGraph.

Builds a SceneEvidenceBundle from an archived real CARLA live-ego run's RGB
frames and metadata (no CARLA connection, no actor spawn, no motion), sends two
real images to the already-running ZDTaichu service, parses/fuses the strict
answer, and runs the existing production integration (approach planner,
requirements, SkillGraph validation).

It never starts/stops a service and never overwrites existing evidence files.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

from vln.carla.scene_understanding import (  # noqa: E402
    ImageEvidence,
    SceneEvidenceBundle,
    integrate_scene_understanding,
    run_scene_understanding,
)
from vln.vlm.server_client import ZDTaichuServerBackend  # noqa: E402


def _write_json(path: Path, payload: object) -> None:
    if path.exists():
        raise FileExistsError(f"refusing to overwrite existing evidence: {path}")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=1, default=str) + "\n",
        encoding="utf-8",
    )


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def build_bundle(run_dir: Path) -> tuple[SceneEvidenceBundle, dict]:
    evidence = json.loads((run_dir / "evidence.json").read_text("utf-8"))
    sensor = json.loads((run_dir / "sensor_evidence.json").read_text("utf-8"))
    summary = json.loads(
        (run_dir / "snapshot" / "collection_summary.json").read_text("utf-8")
    )
    images = []
    for measurement in sensor.get("measurements") or []:
        view_id = str(measurement["view_id"])
        if view_id not in ("front", "high_oblique"):
            continue
        relative = str(measurement["file"])
        image_path = run_dir / relative
        camera = measurement.get("camera_world_transform") or {}
        images.append(
            ImageEvidence(
                image_id=view_id,
                path=str(image_path),
                sha256=str(measurement["rgb_sha256"]),
                width=int(measurement["width"]),
                height=int(measurement["height"]),
                frame_id=int(measurement["frame_id"]),
                sim_frame=int(measurement["sim_frame"]),
                timestamp_s=float(measurement["timestamp_s"]),
                camera_transform={
                    "world": camera,
                    "fov_deg": float(measurement["fov_deg"]),
                    "role": (
                        "front_ego_view"
                        if view_id == "front"
                        else "high_oblique_view"
                    ),
                },
                role=(
                    "front_ego_view"
                    if view_id == "front"
                    else "high_oblique_view"
                ),
                source=str(measurement.get("source") or "carla.sensor.camera.rgb"),
                file_sha256=str(measurement["file_sha256"]),
            )
        )
    if len(images) != 2:
        raise RuntimeError(
            f"expected front + high_oblique real images, got {len(images)}"
        )
    ego_state = evidence["ego"]["snapshot_ego_state"]
    location = ego_state["world_location_m"]
    rotation = ego_state["world_rotation_deg"]
    target = evidence["target"]
    snapshot_id = str(summary["snapshot_id"])
    snapshot_frame = int(summary["collection_status"]["frame_start"])
    snapshot_frame_end = int(summary["collection_status"]["frame_end"])
    bundle = SceneEvidenceBundle(
        scene_id=f"wp3a-live:{snapshot_id}",
        captured_at_utc=str(summary["timestamp_utc"]),
        map_name=str(evidence["carla_connection"]["map_name"]),
        carla_endpoint=str(evidence["carla_connection"]["endpoint"]),
        snapshot_id=snapshot_id,
        snapshot_frame=snapshot_frame,
        snapshot_frame_end=snapshot_frame_end,
        snapshot_status=str(summary["collection_status"]["overall"]),
        images=tuple(images),
        ego={
            "status": "AVAILABLE",
            "actor_id": evidence["ego"]["ego_actor_id"],
            "type_id": ego_state.get("type_id"),
            "pose": {
                "x": float(location[0]),
                "y": float(location[1]),
                "z": float(location[2]),
                "pitch_deg": float(rotation[0]),
                "yaw_deg": float(rotation[1]),
                "roll_deg": float(rotation[2]),
            },
            "frame": int(ego_state.get("frame") or snapshot_frame),
            "captured_at_utc": ego_state.get("captured_at_utc"),
            "source": "WP3-A live ego actor snapshot",
        },
        scene_geometry={
            "model_id": "wp3a-live-scene",
            "static_object_count": int(
                evidence["obstacles"]["static"]["count"]
            ),
            "probe_point_count": int(
                evidence["obstacles"]["probe_points"]["obstacle_point_count"]
            ),
            "note": "summary only; not a new geometric reconstruction",
        },
        target={
            "bay_id": target.get("bay_id"),
            "slot_node_id": target.get("slot_node_id"),
            "approach_node_id": target.get("approach_node_id"),
            "bay_polygon": target.get("bay_polygon"),
            "bay_center": target.get("bay_center"),
            "entry_xy": target.get("entry_xy"),
            "identity_source": (
                "WP3-A registered painted bay geometry; not live perception"
            ),
            "occupancy_status": "UNKNOWN",
        },
        obstacles={
            "static_count": int(evidence["obstacles"]["static"]["count"]),
            "probe_point_count": int(
                evidence["obstacles"]["probe_points"]["obstacle_point_count"]
            ),
            "source": "WP3-A evidence.json",
        },
        occupancy={
            "status": "UNKNOWN",
            "grid_available": False,
            "unknown_cell_count": 0,
            "source": (
                "WP3-A live-ego run captured RGB/snapshot only; no runtime "
                "occupancy ray-cast was performed"
            ),
        },
        provenance={
            "source_run_dir": str(run_dir),
            "evidence_json_sha256": _sha256(run_dir / "evidence.json"),
            "sensor_evidence_json_sha256": _sha256(
                run_dir / "sensor_evidence.json"
            ),
            "scene_recovery_json_sha256": _sha256(
                run_dir / "scene_recovery.json"
            ),
            "image_files": [
                {
                    "image_id": image.image_id,
                    "path": image.path,
                    "file_sha256": image.file_sha256,
                    "rgb_sha256": image.sha256,
                }
                for image in images
            ],
            "real_run_id": evidence.get("run_id"),
            "task": "CAP-SIM-LOOP-12-WP3-B-PHASE2",
        },
        limitations=(
            "images are archived real CARLA RGB from the WP3-A live-ego run; no new CARLA capture/spawn was performed",
            "occupancy is UNKNOWN (no runtime occupancy grid in WP3-A)",
            "registered target geometry is not live perception",
            "model answer is untrusted text and never an execution authorization",
        ),
    )
    return bundle, evidence


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--run-dir",
        default=str(
            REPO_ROOT
            / "artifacts"
            / "cap-sim-loop-12-wp3-a"
            / "run-20261219T044556Z-live-ego"
        ),
    )
    parser.add_argument(
        "--out-dir",
        default=str(
            REPO_ROOT
            / "artifacts"
            / "cap-sim-loop-12-wp3-b-phase2"
            / "real-scene-understanding"
        ),
    )
    parser.add_argument(
        "--instruction", default="请把车停到 bay03 车位"
    )
    parser.add_argument("--timeout-s", type=float, default=300.0)
    parser.add_argument("--max-new-tokens", type=int, default=256)
    args = parser.parse_args(argv)

    run_dir = Path(args.run_dir)
    out_dir = Path(args.out_dir)
    if out_dir.exists():
        raise RuntimeError(
            f"output directory already exists; refusing to overwrite: {out_dir}"
        )
    bundle, evidence = build_bundle(run_dir)
    _write_json(out_dir / "scene_evidence_bundle.json", bundle.to_metadata())
    backend = ZDTaichuServerBackend(
        timeout=float(args.timeout_s),
        max_new_tokens=int(args.max_new_tokens),
        temperature=0.0,
        enable_thinking=False,
    )
    status = "COMPLETED"
    error = None
    understanding = None
    integration = None
    try:
        understanding = run_scene_understanding(
            backend,
            bundle,
            args.instruction,
            max_images=2,
            registered_bay_ids=("bay03", "bay11", "east11"),
        )
        _write_json(
            out_dir / "scene_understanding.json",
            understanding.to_metadata(),
        )
        integration = integrate_scene_understanding(
            bundle,
            understanding,
            instruction=args.instruction,
            task_id="cap-sim-loop-12-wp3-b-phase2",
        )
        _write_json(
            out_dir / "integration_result.json",
            integration.to_metadata(),
        )
    except Exception as exc:  # noqa: BLE001 - recorded fail-closed
        status = "MODEL_OR_PARSE_FAILED"
        error = f"{type(exc).__name__}: {exc}"
    result = {
        "schema": "vln.capsim_loop12.wp3_b_phase2.scene_understanding_run.v1",
        "task_id": "CAP-SIM-LOOP-12-WP3-B-PHASE2",
        "run_id": evidence.get("run_id"),
        "ego_actor_id": evidence["ego"].get("ego_actor_id"),
        "frame": evidence["carla_connection"].get("frame"),
        "captured_at_utc": evidence.get("captured_at_utc"),
        "instruction": args.instruction,
        "taichu_endpoint": backend.endpoint,
        "image_count": len(bundle.images),
        "images": [
            {
                "image_id": image.image_id,
                "path": image.path,
                "file_sha256": image.file_sha256,
                "frame_id": image.frame_id,
                "sim_frame": image.sim_frame,
            }
            for image in bundle.images
        ],
        "occupancy_status": bundle.occupancy.get("status"),
        "ego_status": bundle.ego.get("status"),
        "status": status,
        "error": error,
        "understanding_summary": (
            None
            if understanding is None
            else {
                "target_bay_id": understanding.target_bay_id,
                "target_grounding": understanding.target_grounding,
                "occupancy": understanding.occupancy,
                "ego_grounding": understanding.ego_grounding,
                "parking_task": understanding.parking_task,
                "requirements": list(understanding.requirements),
                "confidence": understanding.confidence,
                "view_count": understanding.model_metadata.get("view_count"),
                "model_metadata": understanding.model_metadata,
            }
        ),
        "integration_summary": (
            None
            if integration is None
            else {
                "status": integration.status,
                "reasons": list(integration.reasons),
                "target_identity": dict(integration.target_identity),
                "approach_plan_status": integration.approach_plan.status,
                "approach_candidate_count": len(
                    integration.approach_plan.evaluations
                ),
                "requirement_status": integration.requirement_extraction.status,
                "graph_nodes": (
                    None
                    if integration.scene_graph_result is None
                    or integration.scene_graph_result.composition.graph is None
                    else [
                        node.skill_id
                        for node in integration.scene_graph_result.composition.graph.nodes
                    ]
                ),
                "graph_validation_ok": (
                    None
                    if integration.graph_validation is None
                    else integration.graph_validation.ok
                ),
                "kernel_authorization": "ABSENT_BY_DESIGN",
                "parking_completed": False,
            }
        ),
        "non_claims": [
            "Archived real RGB was sent to the local Taichu model; no new CARLA actor was spawned and no vehicle moved.",
            "Model output is untrusted text; structure and target binding require deterministic checks.",
            "UNKNOWN occupancy stays UNKNOWN; planning readiness is not Kernel authorization or parking completion.",
        ],
    }
    _write_json(out_dir / "result.json", result)
    print(json.dumps(result, ensure_ascii=False, indent=1))
    return 0 if status == "COMPLETED" else 2


if __name__ == "__main__":
    raise SystemExit(main())
