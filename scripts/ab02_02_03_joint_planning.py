#!/usr/bin/env python
"""AB-02-02-03: bay11 joint planning on the measured corridor + start capture.

Offline: no CARLA client, no vehicle motion, no model call. It merges the
CAP-12-03-07 measured corridor grid with the AB-02-02-03 read-only w4
start-footprint capture (two rows that the corridor grid did not contain),
runs the production joint planner from the validated w4 scenario start, and
writes the selected candidate plus the execution-plan files.

Usage::

    python scripts/ab02_02_03_joint_planning.py
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
for _path in (str(REPO_ROOT / "src"), str(REPO_ROOT / "scripts")):
    if _path not in sys.path:
        sys.path.insert(0, _path)

from vln.carla.alignment_scene import bay11_alignment_target  # noqa: E402
from vln.carla.joint_execution import (  # noqa: E402
    joint_connector_plan_from_candidate,
    write_approach_endpoint_plan,
    write_joint_connector_plan,
)
from vln.carla.joint_parking import (  # noqa: E402
    VehicleStartPose,
    obstacles_from_object_attribution,
    plan_joint_parking,
)
from vln.carla.north_w6_connector_search import (  # noqa: E402
    STATUS_CLEAR,
    STATUS_UNKNOWN,
    CellGrid,
    load_search_inputs,
)
from vln.skills.production_stages import (  # noqa: E402
    resolve_measured_alignment_target,
)

C03 = REPO_ROOT / "docs/evidence/cap-12-03-07-03-03-03c"
CORRIDOR = C03 / "03f-targeted-capture-01/merged_evidence"
INVENTORY = REPO_ROOT / "docs/evidence/cap-12-03-07-03-03-01/run-01"
REASSESSMENT = REPO_ROOT / "docs/evidence/cap-12-03-07-03-03-02/run-01"
ATTRIBUTION = (
    C03 / "03i-03-02-capture-01/raw_capture/object_attribution.json"
)
EXTRA_CAPTURE = (
    REPO_ROOT / "docs/evidence/ab-02-02-03/w4-start-capture-01/capture_result.json"
)
DEFAULT_OUT = REPO_ROOT / "docs/evidence/ab-02-02-03/joint-planning"

#: Validated CAP-12-03-02 START-03 spatial spawn (configs/
#: cap12_03_02_start03_w4_spatial.json), reused as the measured start pose.
START = {
    "source": "configs/cap12_03_02_start03_w4_spatial.json spawn",
    "x": -7.6,
    "y": -7.6,
    "yaw_deg": -35.0,
}


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _rel(path: Path) -> str:
    try:
        return str(Path(path).resolve().relative_to(REPO_ROOT))
    except ValueError:
        return str(Path(path).resolve())


def _write(path: Path, payload) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=2, sort_keys=True, default=str) + "\n",
        encoding="utf-8",
    )


def _extend_with_capture(grid: CellGrid, capture: dict) -> tuple[CellGrid, dict]:
    """Append the captured rows to the corridor grid on the same lattice."""

    extra = capture["grid"]
    origin = tuple(float(value) for value in extra["origin_xy_m"])
    step = float(extra["step_m"])
    nx, ny = int(extra["nx"]), int(extra["ny"])
    if abs(step - grid.step_m) > 1e-9:
        raise ValueError("capture resolution differs from the corridor grid")
    ix0 = round((origin[0] - grid.origin_x) / grid.step_m)
    iy0 = round((origin[1] - grid.origin_y) / grid.step_m)
    if ix0 < 0 or iy0 < 0:
        raise ValueError("capture origin is outside the corridor lattice")
    if ix0 + nx > grid.nx:
        raise ValueError("capture is wider than the corridor grid")
    new_ny = max(grid.ny, iy0 + ny)
    statuses = list(grid.statuses)
    for _ in range(grid.ny, new_ny):
        statuses.extend([STATUS_UNKNOWN] * grid.nx)
    written = 0
    for cell in capture["cells"]:
        ix = ix0 + int(cell["ix"])
        iy = iy0 + int(cell["iy"])
        status = str(cell["status"])
        if status not in (
            "KNOWN_CLEAR_AT_TESTED_QUERY",
            "KNOWN_OBSTACLE",
            "UNKNOWN",
        ):
            raise ValueError(f"unknown capture status {status!r}")
        index = iy * grid.nx + ix
        if iy < grid.ny:
            original = grid.status(ix, iy)
            # Original measured evidence is never overwritten. Only an
            # UNKNOWN cell may be refined by a new measurement; a measured
            # CLEAR/OBSTACLE status stays authoritative even if the new query
            # disagrees (the disagreement is a capture conflict, not a merge).
            if original != STATUS_UNKNOWN and original != status:
                raise ValueError(
                    "capture conflict at "
                    f"x{ix}_y{iy}: original={original} capture={status}; "
                    "measured corridor evidence is not overwritten"
                )
            if original != STATUS_UNKNOWN:
                continue
        statuses[index] = status
        written += 1
    merged = CellGrid(
        origin_x=grid.origin_x,
        origin_y=grid.origin_y,
        step_m=grid.step_m,
        nx=grid.nx,
        ny=new_ny,
        statuses=tuple(statuses),
    )
    return merged, {
        "extra_origin_cell": [ix0, iy0],
        "extra_nx": nx,
        "extra_ny": ny,
        "cells_written": written,
        "extended_rows": new_ny - grid.ny,
        "original_ny": grid.ny,
        "merged_ny": new_ny,
        "merged_coverage_xy_m": list(merged.coverage_bounds),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUT)
    parser.add_argument("--standoff-m", type=float, default=1.30)
    parser.add_argument("--max-candidates", type=int, default=60)
    args = parser.parse_args(argv)

    inputs = load_search_inputs(
        corridor_evidence_dir=str(CORRIDOR),
        inventory_evidence_dir=str(INVENTORY),
        reassessment_evidence_dir=str(REASSESSMENT),
    )
    capture = json.loads(EXTRA_CAPTURE.read_text(encoding="utf-8"))
    grid, merge_meta = _extend_with_capture(inputs.cells, capture)
    obstacles = obstacles_from_object_attribution(
        json.loads(ATTRIBUTION.read_text(encoding="utf-8")),
        source_path=str(ATTRIBUTION),
    )
    target = resolve_measured_alignment_target(
        "bay11", "bay11_slot", task_id="ab02-02-03"
    )
    if target is None:
        raise SystemExit("bay11 measured alignment target is not registered")
    if not math.isclose(float(target.standoff_m), float(args.standoff_m)):
        target = bay11_alignment_target(
            task_id="ab02-02-03", standoff_m=float(args.standoff_m)
        )
    start = VehicleStartPose(
        x=START["x"],
        y=START["y"],
        z=5.78,
        yaw_rad=math.radians(START["yaw_deg"]),
        speed_mps=0.0,
        source=START["source"],
        captured_at_utc=datetime.now(timezone.utc).isoformat(),
    )
    plan = plan_joint_parking(
        target,
        start,
        grid,
        known_obstacles=obstacles,
        scene_id="ab02-02-03-bay11-w4",
        max_endpoints=5,
        max_candidates=int(args.max_candidates),
    )
    out = Path(args.output_dir)
    _write(out / "joint_plan.json", plan.to_metadata())
    summary = {
        "schema": "vln.skill.ab02_02_03.joint_planning.v1",
        "generated_utc": datetime.now(timezone.utc).isoformat(),
        "read_only": True,
        "carla_connection": False,
        "vehicle_motion": False,
        "taichu_call": False,
        "start": dict(START),
        "target": {
            "bay_id": "bay11",
            "slot_node_id": "bay11_slot",
            "entry_xy_m": list(target.entry_xy),
            "reference_xy_m": list(target.reference_xy),
            "reference_heading_deg": round(
                math.degrees(target.reference_heading_rad), 6
            ),
            "standoff_m": target.standoff_m,
            "geometry_status": target.geometry_status,
        },
        "status": plan.status,
        "candidate_count": len(plan.candidates),
        "feasible_count": sum(1 for item in plan.candidates if item.feasible),
        "selected_candidate_id": (
            None if plan.selected is None else plan.selected.candidate_id
        ),
        "classification_counts": dict(
            sorted(
                {
                    name: sum(
                        1
                        for item in plan.candidates
                        if item.classification == name
                    )
                    for name in {item.classification for item in plan.candidates}
                }.items()
            )
        ),
        "reasons": list(plan.reasons),
        "inputs": {
            "corridor": {
                "directory": _rel(CORRIDOR),
                "files": {
                    _rel(path): _sha256(path)
                    for path in sorted(CORRIDOR.iterdir())
                    if path.is_file()
                },
            },
            "extra_capture": {
                "path": _rel(EXTRA_CAPTURE),
                "sha256": _sha256(EXTRA_CAPTURE),
                **merge_meta,
            },
            "attribution": {
                "path": _rel(ATTRIBUTION),
                "sha256": _sha256(ATTRIBUTION),
                "obstacle_count": len(obstacles),
            },
        },
    }
    if plan.selected is not None:
        execution = joint_connector_plan_from_candidate(plan.selected)
        connector_path = write_joint_connector_plan(
            execution, out / "joint_connector_plan.json"
        )
        endpoint_path = write_approach_endpoint_plan(
            execution, out / "approach_endpoint_plan.json"
        )
        summary["execution_plan"] = execution.to_metadata()
        summary["execution_plan_files"] = {
            "joint_connector_plan": _rel(connector_path),
            "approach_endpoint_plan": _rel(endpoint_path),
        }
    _write(out / "summary.json", summary)
    print(json.dumps(summary, indent=2, sort_keys=True, default=str))
    return 0 if plan.status == "FEASIBLE" else 2


if __name__ == "__main__":
    raise SystemExit(main())
