#!/usr/bin/env python3
"""AB-03-01-02: offline scene-geometry reconstruction from a SceneSnapshot.

This script never imports CARLA. It reads the AB-03-01-01 snapshot JSON,
reconstructs scene geometry, discovers open regions and parking candidates, and
writes serializable evidence. No vehicle motion, Taichu call, Kernel session or
bay-specific input is involved.

Exit codes: 0 success, 5 unexpected error or missing input.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
import time
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

from vln.carla.scene_geometry import (  # noqa: E402
    CANDIDATE_DISCOVERED,
    CANDIDATE_PARTIAL,
    CANDIDATE_REJECTED,
    CANDIDATE_UNKNOWN,
    SCENE_GEOMETRY_SCHEMA_VERSION,
    DiscoveryConfig,
    reconstruct_scene_geometry,
    to_planning_payload,
    to_scene_bounds,
)
from vln.carla.scene_snapshot import load_scene_snapshot  # noqa: E402

TASK_ID = "AB-03-01-02"
EXIT_OK = 0
EXIT_ERROR = 5


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def write_json(path: Path, payload: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )


def candidate_brief(candidate) -> dict:
    return {
        "candidate_id": candidate.candidate_id,
        "level_id": candidate.level_id,
        "status": candidate.status,
        "center_world_m": [round(value, 3) for value in candidate.center_world_m],
        "heading_deg": round(candidate.heading_deg, 3),
        "length_m": round(candidate.length_m, 3),
        "width_m": round(candidate.width_m, 3),
        "supported_side_count": candidate.supported_side_count,
        "physical_support_count": candidate.physical_support_count,
        "support_kinds": sorted(
            {item.support_kind for item in candidate.supported_sides}
        ),
        "open_side": candidate.open_side,
        "approach_depth_m": round(candidate.approach_depth_m, 3),
        "boundary_object_count": len(candidate.boundary_object_ids),
        "score": round(candidate.score, 3),
        "uncertainty": list(candidate.uncertainty),
        "rejection_reasons": list(candidate.rejection_reasons),
        "source_snapshot_id": candidate.source_snapshot_id,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--snapshot",
        default=str(
            REPO_ROOT
            / "docs"
            / "evidence"
            / "ab-03-01-01"
            / "run-01"
            / "scene_snapshot.json"
        ),
    )
    parser.add_argument(
        "--out-dir",
        default=str(REPO_ROOT / "docs" / "evidence" / "ab-03-01-02" / "run-01"),
    )
    parser.add_argument("--grid-resolution-m", type=float, default=0.5)
    parser.add_argument("--center-step-cells", type=int, default=2)
    parser.add_argument("--max-floor-levels", type=int, default=3)
    parser.add_argument("--max-candidates", type=int, default=200)
    parser.add_argument("--max-regions-per-level", type=int, default=50)
    parser.add_argument("--no-candidates", action="store_true")
    args = parser.parse_args()

    snapshot_path = Path(args.snapshot)
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    started = utc_now()
    clock = time.time()
    result = {
        "task_id": TASK_ID,
        "started_utc": started,
        "command": sys.argv,
        "snapshot_path": str(snapshot_path),
        "status": None,
        "error": None,
    }
    exit_code = EXIT_ERROR
    try:
        if not snapshot_path.is_file():
            raise FileNotFoundError(f"snapshot not found: {snapshot_path}")
        snapshot = load_scene_snapshot(snapshot_path)
        config = DiscoveryConfig(
            grid_resolution_m=args.grid_resolution_m,
            center_step_cells=args.center_step_cells,
            max_floor_levels=args.max_floor_levels,
            max_candidates=args.max_candidates,
            max_regions_per_level=args.max_regions_per_level,
        )
        model = reconstruct_scene_geometry(
            snapshot,
            config=config,
            discover_candidates=not args.no_candidates,
            source_snapshot_path=str(snapshot_path),
        )

        model_path = model.save(out_dir / "scene_geometry_model.json")
        planning_payload = to_planning_payload(model)
        planning_path = out_dir / "planning_handoff.json"
        write_json(planning_path, planning_payload)

        bounds = to_scene_bounds(model)
        regions_path = out_dir / "spatial_regions.json"
        write_json(
            regions_path,
            {
                "task_id": TASK_ID,
                "schema_version": SCENE_GEOMETRY_SCHEMA_VERSION,
                "snapshot_id": model.snapshot_id,
                "model_id": model.model_id,
                "coordinate_frame": model.coordinate_frame,
                "floor_levels": [item.to_metadata() for item in model.floor_levels],
                "dominant_level_id": model.dominant_level_id,
                "ego_level_association": model.ego_level_association,
                "ego_level_id": model.ego_level_id,
                "scene_bounds": bounds,
                "regions": [item.to_metadata() for item in model.regions],
                "relations": [item.to_metadata() for item in model.relations],
                "limitations": list(model.limitations),
            },
        )

        candidates_path = out_dir / "parking_candidates.json"
        write_json(
            candidates_path,
            {
                "task_id": TASK_ID,
                "schema_version": SCENE_GEOMETRY_SCHEMA_VERSION,
                "snapshot_id": model.snapshot_id,
                "model_id": model.model_id,
                "candidates": [item.to_metadata() for item in model.candidates],
                "status_counts": dict(
                    Counter(item.status for item in model.candidates)
                ),
                "level_counts": dict(
                    Counter(item.level_id for item in model.candidates)
                ),
                "candidate_status_note": (
                    "DISCOVERED/PARTIAL/UNKNOWN/REJECTED are geometric statuses; "
                    "none is FREE, VACANT or a verified parking target"
                ),
            },
        )

        by_status = Counter(item.status for item in model.candidates)
        by_level: dict[str, dict[str, int]] = {}
        for level in model.floor_levels:
            rows = [item for item in model.candidates if item.level_id == level.level_id]
            by_level[level.level_id] = {
                "discovered": sum(
                    1 for item in rows if item.status == CANDIDATE_DISCOVERED
                ),
                "partial": sum(1 for item in rows if item.status == CANDIDATE_PARTIAL),
                "rejected": sum(1 for item in rows if item.status == CANDIDATE_REJECTED),
                "unknown": sum(1 for item in rows if item.status == CANDIDATE_UNKNOWN),
            }
        def uncertainty_category(reason: str) -> str:
            if reason.startswith("unknown geometry near"):
                return "unknown geometry near the candidate"
            if reason.startswith("approach side has a"):
                return "approach side is a soft boundary"
            return reason

        uncertainty_counts = Counter(
            uncertainty_category(reason)
            for item in model.candidates
            for reason in item.uncertainty
        )
        summary = {
            "task_id": TASK_ID,
            "schema_version": SCENE_GEOMETRY_SCHEMA_VERSION,
            "started_utc": started,
            "finished_utc": utc_now(),
            "elapsed_s": round(time.time() - clock, 3),
            "snapshot_id": model.snapshot_id,
            "model_id": model.model_id,
            "model_status": model.model_status,
            "dominant_level_id": model.dominant_level_id,
            "ego_level_association": model.ego_level_association,
            "ego_level_id": model.ego_level_id,
            "counts": {
                "objects": len(model.objects),
                "relations": len(model.relations),
                "regions": len(model.regions),
                "candidates": len(model.candidates),
                "discovered": by_status.get(CANDIDATE_DISCOVERED, 0),
                "partial": by_status.get(CANDIDATE_PARTIAL, 0),
                "rejected": by_status.get(CANDIDATE_REJECTED, 0),
                "unknown": by_status.get(CANDIDATE_UNKNOWN, 0),
            },
            "candidate_counts_by_level": by_level,
            "candidate_uncertainty_counts": dict(uncertainty_counts),
            "floor_levels": [item.to_metadata() for item in model.floor_levels],
            "top_candidates": [
                candidate_brief(item)
                for item in sorted(
                    model.candidates,
                    key=lambda item: (
                        {CANDIDATE_DISCOVERED: 0, CANDIDATE_PARTIAL: 1,
                         CANDIDATE_REJECTED: 2, CANDIDATE_UNKNOWN: 3}.get(
                            item.status, 4
                        ),
                        -item.score,
                    ),
                )[:20]
            ],
            "object_status_counts": dict(
                Counter(item.status for item in model.objects)
            ),
            "structural_class_counts": dict(
                Counter(
                    classification.geometry_class
                    for item in model.objects
                    for classification in item.level_classifications
                    if classification.level_id == model.dominant_level_id
                )
            ),
            "limitations": list(model.limitations),
            "read_only": {
                "carla_connected": False,
                "spawned_actors": 0,
                "vehicle_motion_executed": False,
                "parking_session_created": False,
                "taichu_invoked": False,
                "kernel_motion_authorized": False,
                "bay_specific_inputs": False,
            },
            "files": {
                "scene_geometry_model.json": {
                    "sha256": sha256_file(model_path),
                    "bytes": model_path.stat().st_size,
                },
                "spatial_regions.json": {
                    "sha256": sha256_file(regions_path),
                    "bytes": regions_path.stat().st_size,
                },
                "parking_candidates.json": {
                    "sha256": sha256_file(candidates_path),
                    "bytes": candidates_path.stat().st_size,
                },
                "planning_handoff.json": {
                    "sha256": sha256_file(planning_path),
                    "bytes": planning_path.stat().st_size,
                },
            },
        }
        summary_path = out_dir / "candidate_summary.json"
        write_json(summary_path, summary)
        result["status"] = "reconstruction_written"
        result["model_status"] = model.model_status
        result["counts"] = summary["counts"]
        exit_code = EXIT_OK

        print("wrote", model_path)
        print(
            "model_status=%s objects=%d relations=%d regions=%d candidates=%d "
            "discovered=%d partial=%d rejected=%d"
            % (
                model.model_status,
                len(model.objects),
                len(model.relations),
                len(model.regions),
                len(model.candidates),
                by_status.get(CANDIDATE_DISCOVERED, 0),
                by_status.get(CANDIDATE_PARTIAL, 0),
                by_status.get(CANDIDATE_REJECTED, 0),
            )
        )
        print(
            "dominant_level=%s ego_level=%s"
            % (model.dominant_level_id, model.ego_level_association)
        )
        for level in model.floor_levels:
            counts = by_level.get(level.level_id, {})
            print(
                "level %s z=%.3f support=%d area=%.1f status=%s candidates=%s"
                % (
                    level.level_id,
                    level.z_m,
                    level.support_object_count,
                    level.support_area_m2,
                    level.level_status,
                    counts,
                )
            )
        return exit_code
    except Exception as exc:  # noqa: BLE001 - recorded, never hidden
        result["status"] = "error"
        result["error"] = {"type": type(exc).__name__, "message": str(exc)}
        exit_code = EXIT_ERROR
        return exit_code
    finally:
        result["finished_utc"] = utc_now()
        result["exit_code"] = exit_code
        write_json(out_dir / "run_manifest.json", result)


if __name__ == "__main__":
    sys.exit(main())
