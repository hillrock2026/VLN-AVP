#!/usr/bin/env python3
"""CAP-17.02-03-02C: fuse real 02A/02B evidence into FusionResults.

The runner consumes the accepted 02B Experiment A (boundary) and Experiment B
(route-UNKNOWN occupancy) evidence, the real 02A source reports, the measured
east11 bay geometry and the real source/new occupancy captures. It writes a
structured FusionResult plus boundary/occupancy/conflict/validation artifacts
and a SHA-256 manifest for each fusion.

No CARLA, Kernel, motion, request completion or graph-readiness decision is
made here.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping, Optional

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
    validate_fusion_result,
)
from vln.skills.evidence_gap import EvidenceGapReport  # noqa: E402
from vln.skills.reobservation import (  # noqa: E402
    AssociationStatus,
    ObservationResult,
)

TASK_ID = "CAP-17.02-03-02C"
DEFAULT_A = (
    REPO_ROOT / "docs/evidence/cap-17-02-03-02b/experiment-A-boundary"
)
DEFAULT_B = (
    REPO_ROOT / "docs/evidence/cap-17-02-03-02b/experiment-B-route-unknown"
)
DEFAULT_BAY = (
    REPO_ROOT
    / "docs/evidence/cap-15-auto-skill-demo-01b/feasibility-east11-r2/bay_geometry.json"
)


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
    excluded = {"run_manifest.json", "run_manifest.sha256"}
    files = {}
    for path in sorted(root.rglob("*")):
        if not path.is_file() or path.name in excluded:
            continue
        files[str(path.relative_to(root))] = _sha256_file(path)
    _write_json(
        root / "run_manifest.json",
        {
            "schema": "vln.cap17_02_03_02c.manifest.v1",
            "created_at_utc": _utc_now(),
            "files": files,
        },
    )
    (root / "run_manifest.sha256").write_text(
        "".join(f"{value}  {name}\n" for name, value in sorted(files.items())),
        encoding="utf-8",
    )
    return {
        "file_count": len(files),
        "digest_sha256": hashlib.sha256(
            json.dumps(files, sort_keys=True).encode("utf-8")
        ).hexdigest(),
    }


def _load_report(source_dir: Path) -> EvidenceGapReport:
    return EvidenceGapReport.load(
        source_dir / "evidence_gap_report.json",
        requests_path=source_dir / "reobservation_requests.json",
    )


def _request_consumption(experiment_dir: Path) -> dict:
    path = experiment_dir / "request_consumption.json"
    if not path.is_file():
        return {}
    return json.loads(path.read_text(encoding="utf-8"))


def _request_bbox(consumption: Mapping[str, Any], request_id: str) -> Optional[list[float]]:
    for item in consumption.get("consumed", ()) or ():
        if str(item.get("request_id")) != str(request_id):
            continue
        region = item.get("observation_region") or {}
        bbox = region.get("bbox_xy_m")
        if isinstance(bbox, (list, tuple)) and len(bbox) == 4:
            return [float(value) for value in bbox]
        recovered = item.get("region_recovery") or {}
        bbox = recovered.get("bbox_xy_m")
        if isinstance(bbox, (list, tuple)) and len(bbox) == 4:
            return [float(value) for value in bbox]
    return None


def _target_geometry_status(report: EvidenceGapReport) -> str:
    for gap in (*report.gaps, *report.unresolvable_gaps):
        for region in gap.affected_regions:
            status = region.get("target_geometry_status")
            if status:
                return str(status)
    return ""


def _input_records(
    *,
    source_dir: Path,
    experiment_dir: Path,
    observation: ObservationResult,
    bay_path: Path,
) -> dict:
    names = [
        source_dir / "evidence_gap_report.json",
        source_dir / "reobservation_requests.json",
        experiment_dir / "observation_result.json",
        experiment_dir / "request_consumption.json",
        source_dir / "scene_evidence_bundle.json",
        bay_path,
    ]
    for name in (
        "occupancy.json",
        "occupancy_capture.json",
    ):
        for root in (source_dir, experiment_dir):
            candidate = root / name
            if candidate.is_file():
                names.append(candidate)
    records = {}
    for path in names:
        if path.is_file():
            records[str(path)] = _sha256_file(path)
    return {
        "files_sha256": records,
        "observation_id": observation.observation_id,
        "request_id": observation.request_id,
        "gap_ids": list(observation.gap_ids),
        "observation_frames": [
            {
                "sim_frame": item.get("sim_frame"),
                "sha256": item.get("sha256"),
            }
            for item in observation.captured_frames
        ],
    }


def _run_fusion(
    *,
    label: str,
    source_dir: Path,
    experiment_dir: Path,
    bay_path: Path,
    floor_z_m: float,
    occupancy_requested: bool,
    out_root: Path,
) -> dict:
    output_dir = out_root / label
    output_dir.mkdir(parents=True, exist_ok=True)
    report = _load_report(source_dir)
    observation = ObservationResult.load(experiment_dir / "observation_result.json")
    bay = load_boundary_geometry(bay_path)
    boundary_frames = boundary_frames_from_source_bundle(
        source_dir / "scene_evidence_bundle.json", repo_root=REPO_ROOT
    ) + boundary_frames_from_observation(observation, repo_root=REPO_ROOT)
    occupancy_frames = []
    if occupancy_requested:
        occupancy_frames.append(
            occupancy_frame_from_capture(
                source_dir / "occupancy.json",
                source_dir / "occupancy_capture.json",
                label="02A_SOURCE",
                observation_id=f"{report.scene_id}:source_occupancy",
                request_id="",
                associated=True,
                scene_id=report.scene_id,
                scene_revision=report.scene_revision,
                repo_root=REPO_ROOT,
            )
        )
        occupancy_frames.append(
            occupancy_frame_from_capture(
                experiment_dir / "occupancy.json",
                experiment_dir / "occupancy_capture.json",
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
            )
        )
    consumption = _request_consumption(experiment_dir)
    bbox = _request_bbox(consumption, observation.request_id)
    result = fuse_evidence(
        report=report,
        observations=(observation,),
        boundary_geometry=bay,
        boundary_frames=boundary_frames,
        occupancy_frames=tuple(occupancy_frames),
        boundary_requested=True,
        occupancy_requested=occupancy_requested,
        target_polygon=bay["bay"]["slot_polygon"],
        floor_z_m=floor_z_m,
        request_bbox=bbox,
        source_geometry_status=_target_geometry_status(report),
        input_paths=_input_records(
            source_dir=source_dir,
            experiment_dir=experiment_dir,
            observation=observation,
            bay_path=bay_path,
        ),
    )
    validation = validate_fusion_result(result)
    _write_json(output_dir / "fusion_result.json", result.to_metadata())
    _write_json(
        output_dir / "fusion_result_summary.json",
        result.to_metadata(include_cells=False),
    )
    _write_json(
        output_dir / "boundary_fusion.json",
        None if result.boundary is None else result.boundary.to_metadata(),
    )
    _write_json(
        output_dir / "occupancy_fusion.json",
        (
            {"requested": False, "status": "NOT_REQUESTED"}
            if result.occupancy is None
            else result.occupancy.to_metadata()
        ),
    )
    _write_json(
        output_dir / "conflicts.json",
        [item.to_metadata() for item in result.conflicts],
    )
    _write_json(output_dir / "fusion_validation.json", validation)
    _write_json(
        output_dir / "inputs.json",
        {
            "fusion_id": result.fusion_id,
            "source_report": str(source_dir / "evidence_gap_report.json"),
            "observation_result": str(experiment_dir / "observation_result.json"),
            "bay_geometry": str(bay_path),
            "occupancy_requested": occupancy_requested,
            "occupancy_observation_count": len(occupancy_frames),
            "boundary_frame_count": len(boundary_frames),
            "boundary_new_observation_count": sum(
                1
                for frame in boundary_frames
                if frame.source == "observation" and frame.associated
            ),
            "request_bbox_xy_m": bbox,
            "floor_z_m": floor_z_m,
            "inputs": dict(result.provenance.get("inputs") or {}),
        },
    )
    manifest = _manifest(output_dir)
    return {
        "label": label,
        "fusion_id": result.fusion_id,
        "status": result.status,
        "boundary_status": (
            None if result.boundary is None else result.boundary.status
        ),
        "occupancy_status": (
            None if result.occupancy is None else result.occupancy.status
        ),
        "summary": dict(result.summary),
        "conflict_count": len(result.conflicts),
        "unresolved": list(result.unresolved),
        "validation_ok": validation["ok"],
        "manifest": manifest,
        "output_dir": str(output_dir),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-root", default=str(
        REPO_ROOT / "docs/evidence/cap-17-02-03-02c"
    ))
    parser.add_argument("--experiment-a", default=str(DEFAULT_A))
    parser.add_argument("--experiment-b", default=str(DEFAULT_B))
    parser.add_argument("--bay-geometry", default=str(DEFAULT_BAY))
    parser.add_argument("--floor-z", type=float, default=5.82)
    args = parser.parse_args(argv)
    out_root = Path(args.out_root)
    out_root.mkdir(parents=True, exist_ok=True)
    result = {
        "task_id": TASK_ID,
        "started_utc": _utc_now(),
        "branch": "cap-learn-04-trajectory-to-skill",
        "head": "cb262eaf2f5004b3112339ac485d979e9f869962",
        "status": None,
        "error": None,
        "fusions": [],
        "safety": {
            "vehicle_motion": "NONE",
            "kernel_session": "ABSENT_BY_DESIGN",
            "permit": "ABSENT_BY_DESIGN",
            "hmac": "ABSENT_BY_DESIGN",
            "parking_move": "NOT_CALLED",
            "agent_kernel_modified": False,
            "graph_ready_decision": False,
            "request_completed_decision": False,
        },
    }
    try:
        result["fusions"].append(
            _run_fusion(
                label="fusion-A-boundary",
                source_dir=Path(args.experiment_a) / "source_02a",
                experiment_dir=Path(args.experiment_a),
                bay_path=Path(args.bay_geometry),
                floor_z_m=args.floor_z,
                occupancy_requested=False,
                out_root=out_root,
            )
        )
        result["fusions"].append(
            _run_fusion(
                label="fusion-B-occupancy",
                source_dir=Path(args.experiment_b) / "source_02a",
                experiment_dir=Path(args.experiment_b),
                bay_path=Path(args.bay_geometry),
                floor_z_m=args.floor_z,
                occupancy_requested=True,
                out_root=out_root,
            )
        )
        result["status"] = "COMPLETED"
        result["finished_utc"] = _utc_now()
        _write_json(out_root / "summary.json", result)
        manifest = _manifest(out_root)
        print(json.dumps({**result, "manifest": manifest}, indent=1, ensure_ascii=False))
        return 0
    except Exception as error:  # noqa: BLE001 - recorded, not hidden
        result["status"] = "FAILED"
        result["error"] = f"{type(error).__name__}: {error}"
        result["finished_utc"] = _utc_now()
        _write_json(out_root / "summary.json", result)
        manifest = _manifest(out_root)
        print(json.dumps({**result, "manifest": manifest}, indent=1, ensure_ascii=False))
        return 5


if __name__ == "__main__":
    raise SystemExit(main())