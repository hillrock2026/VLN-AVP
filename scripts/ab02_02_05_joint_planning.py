#!/usr/bin/env python
"""AB-02-02-05: Alignment-feasible joint connector planning for bay11.

Offline: no CARLA client, no vehicle motion, no model call. It runs the
production joint planner from the AB-02-02-04 w4 start (the old LSR candidate
must now be rejected by the Alignment reachability gate) and from the
near-staging aisle start where a terminal-straight connector fits.

Usage::

    python scripts/ab02_02_05_joint_planning.py
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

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
ATTRIBUTION = C03 / "03i-03-02-capture-01/raw_capture/object_attribution.json"
EXTRA_CAPTURE = (
    REPO_ROOT / "docs/evidence/ab-02-02-03/w4-start-capture-01/capture_result.json"
)
DEFAULT_OUT = REPO_ROOT / "docs/evidence/ab-02-02-05/joint-planning"

STARTS = {
    "old_w4_yaw_minus35": {
        "source": "configs/ab02_02_04_w4_bay11_joint.json spawn",
        "x": -7.6,
        "y": -7.6,
        "yaw_deg": -35.0,
    },
    "near_staging_yaw_minus80": {
        "source": "declared aisle spawn 1.98 m before the bay11 staging pose",
        "x": -4.5,
        "y": -9.0,
        "yaw_deg": -80.0,
    },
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


def _write(path: Path, payload: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=2, sort_keys=True, default=str) + "\n",
        encoding="utf-8",
    )


def _merged_grid() -> CellGrid:
    inputs = load_search_inputs(
        corridor_evidence_dir=str(CORRIDOR),
        inventory_evidence_dir=str(INVENTORY),
        reassessment_evidence_dir=str(REASSESSMENT),
    )
    grid = inputs.cells
    capture = json.loads(EXTRA_CAPTURE.read_text(encoding="utf-8"))
    extra = capture["grid"]
    origin = tuple(float(value) for value in extra["origin_xy_m"])
    step = float(extra["step_m"])
    ix0 = round((origin[0] - grid.origin_x) / grid.step_m)
    iy0 = round((origin[1] - grid.origin_y) / grid.step_m)
    nx, ny = int(extra["nx"]), int(extra["ny"])
    statuses = list(grid.statuses) + [STATUS_UNKNOWN] * (grid.nx * 2)
    for cell in capture["cells"]:
        index = (iy0 + int(cell["iy"])) * grid.nx + (ix0 + int(cell["ix"]))
        if index >= grid.nx * grid.ny:
            statuses[index] = str(cell["status"])
    return CellGrid(
        origin_x=grid.origin_x,
        origin_y=grid.origin_y,
        step_m=grid.step_m,
        nx=grid.nx,
        ny=grid.ny + 2,
        statuses=tuple(statuses),
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUT)
    parser.add_argument("--max-candidates", type=int, default=60)
    parser.add_argument(
        "--full-evaluations",
        action="store_true",
        help=(
            "write one full candidate-evaluation JSON per start "
            "(candidate_evaluations_<start>.json)"
        ),
    )
    args = parser.parse_args(argv)

    grid = _merged_grid()
    obstacles = obstacles_from_object_attribution(
        json.loads(ATTRIBUTION.read_text(encoding="utf-8")),
        source_path=str(ATTRIBUTION),
    )
    target = resolve_measured_alignment_target(
        "bay11", "bay11_slot", task_id="ab02-02-05"
    )
    if target is None:
        raise SystemExit("bay11 measured alignment target is not registered")
    out = Path(args.output_dir)
    summary: dict[str, Any] = {
        "schema": "vln.skill.ab02_02_05.joint_planning.v1",
        "generated_utc": datetime.now(timezone.utc).isoformat(),
        "generation": {
            "script": _rel(Path(__file__)),
            "argv": list(sys.argv),
            "cwd": str(REPO_ROOT),
        },
        "read_only": True,
        "carla_connection": False,
        "vehicle_motion": False,
        "taichu_call": False,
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
            },
            "attribution": {
                "path": _rel(ATTRIBUTION),
                "sha256": _sha256(ATTRIBUTION),
                "obstacle_count": len(obstacles),
            },
        },
        "starts": {},
    }
    for name, start in STARTS.items():
        pose = VehicleStartPose(
            x=float(start["x"]),
            y=float(start["y"]),
            z=5.78,
            yaw_rad=math.radians(float(start["yaw_deg"])),
            speed_mps=0.0,
            source=str(start["source"]),
            captured_at_utc=datetime.now(timezone.utc).isoformat(),
        )
        plan = plan_joint_parking(
            target,
            pose,
            grid,
            known_obstacles=obstacles,
            scene_id=f"ab02-02-05-{name}",
            max_endpoints=5,
            max_candidates=int(args.max_candidates),
        )
        feasible = [item for item in plan.candidates if item.feasible]
        unreachable = [
            item
            for item in plan.candidates
            if any(
                str(reason).startswith("ALIGNMENT_UNREACHABLE")
                for reason in item.rejection_reasons
            )
        ]
        record: dict[str, Any] = {
            "start": dict(start),
            "status": plan.status,
            "candidate_count": len(plan.candidates),
            "feasible_count": len(feasible),
            "alignment_unreachable_count": len(unreachable),
            "selected_candidate_id": (
                None if plan.selected is None else plan.selected.candidate_id
            ),
            "reasons": list(plan.reasons[:4]),
            "alignment_unreachable_examples": [
                {
                    "candidate_id": item.candidate_id,
                    "staging_endpoint_id": item.staging_pose.get("endpoint_id"),
                    "terminal": (item.connector or {}).get("terminal"),
                    "reasons": list(item.rejection_reasons[:3]),
                }
                for item in unreachable[:3]
            ],
        }
        if args.full_evaluations:
            evaluation_path = out / f"candidate_evaluations_{name}.json"
            _write(
                evaluation_path,
                {
                    "schema": "vln.skill.ab02_02_05.candidate_evaluations.v1",
                    "start": dict(start),
                    "requested_start_pose": {
                        "x": pose.x,
                        "y": pose.y,
                        "z": pose.z,
                        "yaw_rad": pose.yaw_rad,
                    },
                    "plan": plan.to_metadata(),
                },
            )
            record["candidate_evaluations"] = _rel(evaluation_path)
        if plan.selected is not None:
            execution = joint_connector_plan_from_candidate(plan.selected)
            connector_path = write_joint_connector_plan(
                execution, out / f"joint_connector_plan_{name}.json"
            )
            endpoint_path = write_approach_endpoint_plan(
                execution, out / f"approach_endpoint_plan_{name}.json"
            )
            record["selected"] = plan.selected.to_metadata()
            record["execution_plan"] = execution.to_metadata()
            record["execution_plan_files"] = {
                "joint_connector_plan": _rel(connector_path),
                "approach_endpoint_plan": _rel(endpoint_path),
            }
        summary["starts"][name] = record
    _write(out / "summary.json", summary)
    print(json.dumps(summary, indent=2, sort_keys=True, default=str))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
