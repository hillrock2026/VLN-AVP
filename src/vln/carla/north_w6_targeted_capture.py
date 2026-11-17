"""F-stage targeted capture planning for the fixed E-stage RL candidate.

This module reconstructs the exact CAP-12-03-07-03-03-03E candidate, verifies
its recorded geometry, extracts every UNKNOWN swept-footprint cell, and builds a
small CapturePlan that reuses the existing C02 read-only CARLA capture engine.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import replace
from pathlib import Path
from typing import Any, Mapping, Optional

from vln.carla.north_w6_alternative_connector import (
    generate_alternative_candidates,
    intersected_cells,
)
from vln.carla.north_w6_connector_search import (
    STATUS_UNKNOWN,
    SearchInputs,
    sample_primitives,
)
from vln.carla.north_w6_required_region_capture import (
    CaptureCell,
    CapturePlan,
    build_query_plan,
    load_capture_plan,
)
from vln.carla.north_w6_required_region_merge import EXPECTED_C01_MANIFEST_SHA256

__all__ = [
    "CANDIDATE_ID",
    "build_capture_plan",
    "build_capture_plan_payload",
    "extract_target_set",
    "load_candidate_record",
    "verify_candidate",
]

CANDIDATE_ID = (
    "ALT_C_RL_d-35_r14.50_r23.00_l0.00_offline_l-0.080_t-0.150"
)
_REPO_ROOT = Path(__file__).resolve().parents[3]
C03_DIR = _REPO_ROOT / "docs/evidence/cap-12-03-07-03-03-03c"
MERGED_DIR = C03_DIR / "required_region_merged_r1"
E_DIR = C03_DIR / "03e-alternative-route-search-01"
DEFAULT_OUT_DIR = C03_DIR / "03f-targeted-capture-01"
DEFAULT_RUN_ID = "cap12030703303f01_r1"


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _relative(path: Path) -> str:
    try:
        return str(path.resolve().relative_to(_REPO_ROOT))
    except ValueError:
        return str(path.resolve())


def load_candidate_record(candidate_id: str = CANDIDATE_ID) -> dict:
    payload = json.loads(
        (E_DIR / "candidate_results.json").read_text(encoding="utf-8")
    )
    for candidate in payload["candidates"]:
        if candidate["candidate_id"] == candidate_id:
            return candidate
    raise KeyError(f"candidate {candidate_id!r} is not present in E results")


def verify_candidate(
    inputs: SearchInputs, record: Mapping[str, Any]
) -> tuple[Any, dict]:
    candidates, _failures = generate_alternative_candidates(inputs)
    candidate = next(
        item for item in candidates if item.candidate_id == record["candidate_id"]
    )
    poses = sample_primitives(candidate.primitives, 0.1)
    checks = {
        "candidate_id": candidate.candidate_id == record["candidate_id"],
        "parameters": dict(candidate.parameters) == record["parameters"],
        "primitive_sequence": [
            primitive.to_metadata() for primitive in candidate.primitives
        ]
        == record["primitive_sequence"],
        "path_length_m": abs(candidate.path_length_m - record["path_length_m"])
        <= 1e-6,
        "sample_count": len(poses) == record["sample_count"],
        "target": candidate.target.to_metadata() == record["pre_entry_pose"],
    }
    if not all(checks.values()):
        raise ValueError(f"E candidate geometry drift detected: {checks}")
    return candidate, checks


def _origin(provenance_cell: Mapping[str, Any]) -> str:
    sources = provenance_cell.get("sources") or []
    if not sources:
        return "gap_unknown"
    source = sources[0]
    status = source["source_status"]
    if status == "KNOWN_CLEAR_AT_TESTED_QUERY":
        suffix = "clear"
    elif status == "KNOWN_OBSTACLE":
        suffix = "obstacle"
    else:
        suffix = "unknown"
    return f"{source['source']}_{suffix}"


def _source_details(provenance_cell: Mapping[str, Any]) -> dict:
    sources = provenance_cell.get("sources") or []
    if not sources:
        return {
            "source": None,
            "source_cell_id": None,
            "source_status": None,
            "source_cause": None,
            "source_query_ids": [],
        }
    source = sources[0]
    return {
        "source": source["source"],
        "source_cell_id": source["source_cell_id"],
        "source_status": source["source_status"],
        "source_cause": source["source_cause"],
        "source_query_ids": source["source_query_ids"] or [],
    }


def extract_target_set(
    inputs: SearchInputs,
    candidate,
    record: Mapping[str, Any],
    provenance_map: Mapping[tuple[int, int], Mapping[str, Any]],
) -> tuple[list[dict], dict]:
    """Recompute the swept footprint and verify the recorded 320 UNKNOWN cells."""

    poses = sample_primitives(candidate.primitives, 0.1)
    cells: dict[tuple[int, int], dict] = {}
    outside_poses = 0
    known_cells: set[tuple[int, int]] = set()
    for pose in poses:
        intersections = intersected_cells(inputs, pose.x, pose.y, pose.yaw_rad)
        if intersections is None:
            outside_poses += 1
            continue
        for ix, iy, status in intersections:
            key = (ix, iy)
            if status == STATUS_UNKNOWN:
                if key not in cells:
                    cells[key] = {
                        "first_pose_index": pose.index,
                        "first_station_m": round(pose.station_m, 6),
                        "hit_pose_count": 0,
                    }
                cells[key]["hit_pose_count"] += 1
            elif status == "KNOWN_OBSTACLE":
                known_cells.add(key)
    recorded = set(record["unknown_cell_indices"])
    computed = {iy * inputs.cells.nx + ix for ix, iy in cells}
    if computed != recorded:
        raise ValueError(
            "swept-footprint UNKNOWN set does not match the E record: "
            f"missing={len(recorded - computed)} extra={len(computed - recorded)}"
        )
    if known_cells:
        raise ValueError(f"candidate intersects {len(known_cells)} known cells")
    if outside_poses:
        raise ValueError(f"candidate has {outside_poses} outside-coverage poses")

    targets = []
    for (ix, iy), usage in sorted(cells.items()):
        provenance_cell = provenance_map[(ix, iy)]
        origin = _origin(provenance_cell)
        details = _source_details(provenance_cell)
        center_x = -15.6 + 0.2 * ix
        center_y = -21.4 + 0.2 * iy
        targets.append(
            {
                "cell_index": iy * inputs.cells.nx + ix,
                "cell_id": f"x{ix}_y{iy}",
                "ix": ix,
                "iy": iy,
                "x_m": round(center_x, 6),
                "y_m": round(center_y, 6),
                "cell_bounds_m": [
                    round(center_x - 0.1, 6),
                    round(center_x + 0.1, 6),
                    round(center_y - 0.1, 6),
                    round(center_y + 0.1, 6),
                ],
                "old_status": STATUS_UNKNOWN,
                "old_origin": origin,
                "source": details["source"],
                "source_cell_id": details["source_cell_id"],
                "source_cause": details["source_cause"],
                "source_query_ids": details["source_query_ids"],
                "first_pose_index": usage["first_pose_index"],
                "first_station_m": usage["first_station_m"],
                "hit_pose_count": usage["hit_pose_count"],
                "local_context_radius_m": 0.6,
            }
        )
    return targets, {
        "computed_unknown_count": len(computed),
        "recorded_unknown_count": len(recorded),
        "known_cell_count": len(known_cells),
        "outside_pose_count": outside_poses,
        "target_count": len(targets),
        "gap_target_count": sum(
            1 for item in targets if item["old_origin"] == "gap_unknown"
        ),
        "c02_unknown_target_count": sum(
            1 for item in targets if item["old_origin"] == "c02_unknown"
        ),
        "matches_e_record": True,
    }


def build_capture_plan(
    inputs: SearchInputs,
    candidate,
    targets: list[dict],
    *,
    plan_path: Path,
    run_id: str = DEFAULT_RUN_ID,
    duplicate_stride: int = 10,
) -> CapturePlan:
    """Build a CapturePlan with exact target cells and the C01 capture config."""

    template = load_capture_plan(
        expected_manifest_sha256=EXPECTED_C01_MANIFEST_SHA256
    )
    capture_cells = tuple(
        CaptureCell(
            ix=item["ix"],
            iy=item["iy"],
            x=item["x_m"],
            y=item["y_m"],
            role="TARGET",
            status_before=STATUS_UNKNOWN,
            candidate_ids=(candidate.candidate_id,),
            region_id=item["old_origin"],
            missing_cause=item["source_cause"],
        )
        for item in targets
    )
    source_paths = {
        **template.source_paths,
        "e_candidate_results": E_DIR / "candidate_results.json",
        "e_summary": E_DIR / "summary.json",
        "c03_classification": MERGED_DIR / "path_corridor_classification.json",
        "c03_provenance": MERGED_DIR / "cell_provenance.json",
    }
    source_hashes = {
        **template.source_hashes,
        **_relative_hashes(source_paths),
    }
    plan = replace(
        template,
        manifest_path=plan_path,
        manifest={},
        manifest_sha256="",
        cells=capture_cells,
        clear_halo_cells=(),
        grid_origin_m=(inputs.cells.origin_x, inputs.cells.origin_y),
        resolution_m=inputs.cells.step_m,
        source_paths=source_paths,
        source_hashes=source_hashes,
    )
    return plan


def _relative_hashes(paths: Mapping[str, Path]) -> dict[str, str]:
    return {_relative(path): _sha256(path) for path in paths.values()}


def build_capture_plan_payload(
    plan: CapturePlan,
    candidate,
    targets: list[dict],
    *,
    generated_utc: str,
    candidate_record: Mapping[str, Any],
) -> dict:
    query_plan = build_query_plan(plan, duplicate_stride=10)
    bounds = plan.capture_bounds_m()
    return {
        "schema_version": "1",
        "task_id": "CAP-12-03-07-03-03-03F",
        "generated_utc": generated_utc,
        "run_id": plan.manifest.get("run_id", DEFAULT_RUN_ID) if plan.manifest else DEFAULT_RUN_ID,
        "read_only": True,
        "vehicle_motion": False,
        "vehicle_spawn": False,
        "taichu_call": False,
        "agent_kernel_change": False,
        "production_planner_change": False,
        "coordinate_frame": "CARLA world frame; metres; yaw degrees counter-clockwise around +z",
        "candidate": {
            "candidate_id": candidate.candidate_id,
            "search_family": candidate.search_family,
            "parameters": dict(candidate.parameters),
            "start_pose": {
                "x_m": round(inputs_start(candidate).x, 6),
                "y_m": round(inputs_start(candidate).y, 6),
                "yaw_deg": round(math.degrees(inputs_start(candidate).yaw_rad), 6),
            },
            "target_pose": candidate.target.to_metadata(),
            "path_length_m": round(candidate.path_length_m, 6),
            "sample_count": candidate_record["sample_count"],
            "primitive_sequence": [
                primitive.to_metadata() for primitive in candidate.primitives
            ],
        },
        "source_sha256": dict(plan.source_hashes),
        "grid": {
            "origin_xy_m": [plan.grid_origin_m[0], plan.grid_origin_m[1]],
            "step_m": plan.resolution_m,
            "index_convention": "cell_id = x{ix}_y{iy}; index = iy * 104 + ix",
        },
        "target_set_sha256": _target_digest(targets),
        "target_counts": {
            "total": len(targets),
            "gap_unknown": sum(1 for item in targets if item["old_origin"] == "gap_unknown"),
            "c02_unknown": sum(1 for item in targets if item["old_origin"] == "c02_unknown"),
        },
        "capture_bounds_m": [round(value, 6) for value in bounds],
        "capture_region_m": [
            round(bounds[0] - 0.6, 6),
            round(bounds[1] + 0.6, 6),
            round(bounds[2] - 0.6, 6),
            round(bounds[3] + 0.6, 6),
        ],
        "targets": targets,
        "query_plan": query_plan,
        "capture_rules": {
            "mechanism": "CAP-12-03-07-03-03-03C-02 read-only cast_ray capture",
            "vertical_column": "per target cell",
            "ground_probe": "per target cell",
            "duplicate_probe_stride": 10,
            "horizontal_margin_m": 0.6,
            "targeted_object_margin_m": 0.8,
            "cell": "0.20 m square; discrete rays are not a continuous proof",
        },
        "capture_scope": (
            "exact 320 swept-footprint UNKNOWN cells only; no halo and no "
            "full-corridor scan"
        ),
    }


def inputs_start(candidate):
    return candidate.primitives[0].start


def _target_digest(targets: list[dict]) -> str:
    payload = [
        [
            item["ix"],
            item["iy"],
            item["old_status"],
            item["old_origin"],
            item["first_pose_index"],
        ]
        for item in targets
    ]
    encoded = json.dumps(payload, sort_keys=True, separators=(",", ":")).encode()
    return hashlib.sha256(encoded).hexdigest()
