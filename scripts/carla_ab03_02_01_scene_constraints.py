#!/usr/bin/env python3
"""AB-03-02-01: extract scene constraints from a SceneGeometryModel.

Offline only: no CARLA, no occupancy assessment, no target binding, no Entry
feasibility and no planner plan. The output preserves candidate status and all
UNKNOWN semantics.

Exit codes: 0 success, 5 error or missing input.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

from vln.carla.scene_constraints import (  # noqa: E402
    SCENE_CONSTRAINT_SCHEMA_VERSION,
    extract_scene_constraints,
)
from vln.carla.scene_geometry import load_scene_geometry  # noqa: E402

TASK_ID = "AB-03-02-01"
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
        "constraint_candidate_key": candidate.constraint_candidate_key,
        "original_candidate_id": candidate.original_candidate_id,
        "level_id": candidate.level_id,
        "candidate_status": candidate.candidate_status,
        "is_effective_constraint_candidate": (
            candidate.is_effective_constraint_candidate
        ),
        "center_world_m": [round(value, 3) for value in candidate.center_world_m],
        "heading_deg": round(candidate.heading_deg, 3),
        "supported_side_count": candidate.supported_side_count,
        "physical_support_count": candidate.physical_support_count,
        "open_side": candidate.open_side,
        "approach": (
            None
            if candidate.approach is None
            else {
                "side": candidate.approach.side,
                "approach_status": candidate.approach.approach_status,
                "clear_depth_m": round(candidate.approach.clear_depth_m, 3),
                "is_executable_corridor": candidate.approach.is_executable_corridor,
            }
        ),
        "occupancy_status": candidate.occupancy_status,
        "target_binding_status": candidate.target_binding_status,
        "entry_feasibility_status": candidate.entry_feasibility_status,
        "uncertainty": list(candidate.uncertainty),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--model",
        default=str(
            REPO_ROOT
            / "docs"
            / "evidence"
            / "ab-03-01-02"
            / "run-01"
            / "scene_geometry_model.json"
        ),
    )
    parser.add_argument(
        "--out-dir",
        default=str(REPO_ROOT / "docs" / "evidence" / "ab-03-02-01" / "run-01"),
    )
    parser.add_argument("--scene-id", default=None)
    args = parser.parse_args()

    model_path = Path(args.model)
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    started = utc_now()
    clock = time.time()
    result = {
        "task_id": TASK_ID,
        "started_utc": started,
        "model_path": str(model_path),
        "command": sys.argv,
        "status": None,
        "error": None,
    }
    exit_code = EXIT_ERROR
    try:
        if not model_path.is_file():
            raise FileNotFoundError(f"model not found: {model_path}")
        model = load_scene_geometry(model_path)
        constraints = extract_scene_constraints(
            model,
            scene_id=args.scene_id,
            source_model_path=str(model_path),
        )
        constraints_path = constraints.save(out_dir / "scene_constraints.json")

        effective = constraints.effective_candidates()
        summary = {
            "task_id": TASK_ID,
            "schema_version": SCENE_CONSTRAINT_SCHEMA_VERSION,
            "started_utc": started,
            "finished_utc": utc_now(),
            "elapsed_s": round(time.time() - clock, 3),
            "scene_id": constraints.scene_id,
            "snapshot_id": constraints.snapshot_id,
            "model_id": constraints.model_id,
            "model_status": constraints.model_status,
            "extraction_status": constraints.extraction_status,
            "extraction_reasons": list(constraints.extraction_reasons),
            "counts": {
                "candidates": constraints.candidate_count,
                "effective_candidates": constraints.effective_candidate_count,
                "candidate_status_counts": dict(constraints.candidate_status_counts),
                "static_obstacles": len(constraints.static_obstacles),
                "dynamic_obstacles": len(constraints.dynamic_obstacles),
                "obstacle_status_counts": dict(constraints.obstacle_status_counts),
                "geometry_complete_obstacles": (
                    constraints.geometry_complete_obstacle_count
                ),
                "floor_levels": len(constraints.floor_levels),
                "open_regions": constraints.open_region_count,
                "relations": constraints.relation_summary.get("total", 0),
            },
            "floor_levels": [item.to_metadata() for item in constraints.floor_levels],
            "dominant_level_id": constraints.dominant_level_id,
            "ego_level_association": constraints.ego_level_association,
            "ego_level_id": constraints.ego_level_id,
            "effective_candidates": [
                candidate_brief(item) for item in effective[:20]
            ],
            "sample_non_effective_candidates": [
                candidate_brief(item)
                for item in constraints.candidates
                if not item.is_effective_constraint_candidate
            ][:10],
            "scene_bounds_summary": dict(constraints.scene_bounds_summary),
            "relation_summary": dict(constraints.relation_summary),
            "source_provenance": dict(constraints.source_provenance),
            "limitations": list(constraints.limitations),
            "no_occupancy_note": (
                "every candidate/obstacle occupancy_status is UNKNOWN; no "
                "RuntimeOccupancySnapshot was attached"
            ),
            "no_binding_note": (
                "no target binding, Entry feasibility or planner plan was produced"
            ),
            "files": {
                "scene_constraints.json": {
                    "sha256": sha256_file(constraints_path),
                    "bytes": constraints_path.stat().st_size,
                }
            },
        }
        summary_path = out_dir / "constraint_summary.json"
        write_json(summary_path, summary)
        result["status"] = "constraints_written"
        result["extraction_status"] = constraints.extraction_status
        result["counts"] = summary["counts"]
        exit_code = EXIT_OK

        print("wrote", constraints_path)
        print(
            "extraction=%s candidates=%d effective=%d obstacles=%d floors=%d "
            "regions=%d"
            % (
                constraints.extraction_status,
                constraints.candidate_count,
                constraints.effective_candidate_count,
                constraints.obstacle_count,
                len(constraints.floor_levels),
                constraints.open_region_count,
            )
        )
        print(
            "candidate_statuses=%s dominant_level=%s ego_level=%s"
            % (
                constraints.candidate_status_counts,
                constraints.dominant_level_id,
                constraints.ego_level_association,
            )
        )
        print("scene_id=%s" % constraints.scene_id)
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
