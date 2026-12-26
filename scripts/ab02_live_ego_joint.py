#!/usr/bin/env python
"""AB-02-02: live ego -> VehicleStartPose -> joint candidate preflight.

This script spawns the production ego at the scenario pose, settles it exactly
like the live graph runner, reads the REAL CARLA transform/velocity/frame and
feeds it to the existing joint planner. If a complete candidate exists it is
fed to the AB-01 composer/validator. It creates no Agent-Kernel session and
commands no motion; the live graph runner remains the only execution path.

Usage::

    /home/gaosong/workspace/.venv-carla010/bin/python \
        scripts/ab02_live_ego_joint.py \
        --scenario-config configs/cap12_w7_yaw90_scenario.json \
        --capture-dir docs/evidence/ab-02/corridor-capture-02 \
        --output-dir docs/evidence/ab-02/live-ego-joint-01
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[1]
for _path in (str(REPO_ROOT / "src"), str(REPO_ROOT / "scripts")):
    if _path not in sys.path:
        sys.path.insert(0, _path)

import carla  # noqa: E402

import carla_parking_nav as nav01b  # noqa: E402
import carla_vln_navigate as nav01e  # noqa: E402

from vln.carla.joint_parking import (  # noqa: E402
    live_ego_start,
    obstacles_from_object_attribution,
    plan_joint_parking,
    require_valid_vehicle_start,
)
from vln.carla.north_w6_connector_search import load_cell_grid  # noqa: E402
from vln.carla.parking_scenarios import ParkingScenario  # noqa: E402
from vln.carla.session import leftover_actors  # noqa: E402
from vln.skills import (  # noqa: E402
    CompositionRequest,
    JointCandidateEvidence,
    ParkingTaskSpec,
    PlanVerdict,
    PlanningEvidence,
    SceneFacts,
    SkillComposer,
    SkillGraphValidator,
    TaskConstraints,
    build_default_registry,
)
from vln.skills.production_stages import (  # noqa: E402
    resolve_measured_alignment_target,
)

TASK = ParkingTaskSpec(
    task_id="ab02-live-joint",
    target_id="bay03",
    slot_node_id="park_slot",
)


def _write(path: Path, payload: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=2, sort_keys=True, default=str) + "\n",
        encoding="utf-8",
    )


def _scene_facts(grid, obstacles) -> SceneFacts:
    return SceneFacts(
        scene_id="ab02-live-joint",
        target_identity_verified=True,
        occupancy_grid_available=True,
        alignment_target_available=True,
        measured_bay_geometry_available=True,
        geometry_complete=True,
        geometry_production_ready=True,
        boundary_unverified=False,
        entry_direction_ambiguous=False,
        direct_entry_approach=False,
        obstacle_count=len(obstacles),
        unknown_cell_count=sum(
            1 for status in grid.statuses if status == "UNKNOWN"
        ),
        aisle_width_m=None,
    )


def _compose(plan, grid, obstacles) -> dict:
    registry = build_default_registry()
    facts = _scene_facts(grid, obstacles)
    if plan.selected is None:
        return {"composition": None, "validation": None, "graph": None}
    meta = plan.selected.to_metadata()
    joint = JointCandidateEvidence(
        candidate_id=meta["candidate_id"],
        feasible=meta["feasible"],
        start_pose=meta["start_pose"],
        connector=meta["connector"],
        staging_pose=meta["staging_pose"],
        approach=meta["approach"],
        alignment=meta["alignment"],
        entry=meta["entry"],
        rejection_reasons=tuple(meta["rejection_reasons"]),
        soft_costs=meta["soft_costs"],
        connector_planner=meta["connector_planner"],
        source="AB-02 live ego joint planner",
    )
    feasible = [item for item in plan.candidates if item.feasible]
    planner = joint.connector_planner
    verdict = PlanVerdict(
        planner=planner,
        status="FEASIBLE",
        candidate_count=len(plan.candidates),
        feasible_count=len(feasible),
        feasible_ids=tuple(item.candidate_id for item in feasible[:12]),
        selected_id=joint.candidate_id,
        source="AB-02 live ego joint planner",
    )
    planning = PlanningEvidence(
        joint=joint, connectors={planner: verdict}
    )
    composition = SkillComposer().compose(
        CompositionRequest(
            task=TASK,
            scene=facts,
            constraints=TaskConstraints(require_refinement=True),
            planning=planning,
        ),
        registry,
    )
    validation = None
    if composition.graph is not None:
        validation = SkillGraphValidator(
            registry,
            context_types=composition.context_types,
            facts=composition.facts,
            planning=planning,
        ).validate(composition.graph)
    return {
        "composition": composition.to_dict(),
        "validation": None if validation is None else validation.to_dict(),
        "graph": None if composition.graph is None else composition.graph.to_dict(),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--scenario-config",
        type=Path,
        default=REPO_ROOT / "configs/cap12_w7_yaw90_scenario.json",
    )
    parser.add_argument(
        "--capture-dir",
        type=Path,
        default=REPO_ROOT / "docs/evidence/ab-02/corridor-capture-02",
    )
    parser.add_argument(
        "--attribution",
        type=Path,
        default=(
            REPO_ROOT
            / "docs/evidence/cap-12-03-07-03-03-03c"
            / "03i-03-02-capture-01/raw_capture/object_attribution.json"
        ),
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=REPO_ROOT / "docs/evidence/ab-02/live-ego-joint-01",
    )
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--max-endpoints", type=int, default=5)
    parser.add_argument("--max-candidates", type=int, default=40)
    args = parser.parse_args(argv)

    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    scenario = ParkingScenario.from_path(args.scenario_config)
    capture_path = (args.capture_dir / "capture_result.json").resolve()
    grid = load_cell_grid(capture_path)
    attribution = json.loads(args.attribution.read_text(encoding="utf-8"))
    obstacles = obstacles_from_object_attribution(
        attribution, source_path=str(args.attribution.resolve())
    )
    target = resolve_measured_alignment_target(
        scenario.target_bay,
        scenario.target_slot_node,
        task_id=TASK.task_id,
    )
    if target is None:
        raise SystemExit("no measured target geometry for the scenario target")

    session = None
    result: dict[str, Any] = {
        "schema": "vln.skill.ab02.live_ego_joint.v1",
        "scenario": scenario.to_dict(),
        "capture": str(capture_path.relative_to(REPO_ROOT)),
        "status": "NOT_RUN",
        "error": None,
        "live_ego": None,
        "joint_plan": None,
        "composition": None,
        "validation": None,
        "cleanup": None,
    }
    try:
        session = nav01b.Session(
            args.host, args.port, str(output / "session"), map_name="UndergroundCarPark"
        )
        leftovers = leftover_actors(session.world)
        if leftovers:
            raise RuntimeError(
                "world already contains vln_ actors; refusing to read an "
                "unknown ego"
            )
        ego = session.spawn_vehicle(
            nav01e.EGO_ROLE,
            scenario.spawn["x"],
            scenario.spawn["y"],
            scenario.spawn["z"],
            scenario.spawn["yaw_deg"],
        )
        session.tick(40)
        ego.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0))
        session.tick(10)
        start = live_ego_start(
            ego,
            captured_at_utc=datetime.now(timezone.utc).isoformat(),
            source="live CARLA ego actor after the production spawn settle",
        )
        require_valid_vehicle_start(start, max_age_s=60.0)
        result["live_ego"] = start.to_metadata()

        plan = plan_joint_parking(
            target,
            start,
            grid,
            known_obstacles=obstacles,
            evidence_dir=str(capture_path.parent),
            scene_id=f"ab02-live-{scenario.scenario_id}",
            max_endpoints=args.max_endpoints,
            max_candidates=args.max_candidates,
        )
        result["joint_plan"] = plan.to_metadata()
        composed = _compose(plan, grid, obstacles)
        result["composition"] = composed["composition"]
        result["validation"] = composed["validation"]
        if plan.selected is None:
            result["status"] = "LIVE_EGO_JOINT_INFEASIBLE"
            result["error"] = "; ".join(plan.reasons)
        else:
            result["status"] = "LIVE_EGO_JOINT_GRAPH_READY"
        _write(output / "joint_plan.json", result["joint_plan"])
        if composed["graph"] is not None:
            _write(output / "graph.json", composed["graph"])
        if result["validation"] is not None:
            _write(output / "validation.json", result["validation"])
    except Exception as error:
        result["status"] = "ERROR"
        result["error"] = f"{type(error).__name__}: {error}"
    finally:
        if session is not None:
            try:
                session.close()
                time.sleep(0.3)
                result["cleanup"] = {
                    "leftover_vln_actors": len(leftover_actors(session.world))
                }
            except Exception as error:
                result["cleanup"] = {"error": f"{type(error).__name__}: {error}"}
        _write(output / "result.json", result)
    print(
        json.dumps(
            {
                "status": result["status"],
                "error": result["error"],
                "live_ego": result["live_ego"],
                "joint_status": (
                    None
                    if result["joint_plan"] is None
                    else result["joint_plan"].get("status")
                ),
                "cleanup": result["cleanup"],
            },
            indent=2,
        )
    )
    return 0 if result["status"] in (
        "LIVE_EGO_JOINT_GRAPH_READY",
        "LIVE_EGO_JOINT_INFEASIBLE",
    ) else 1


if __name__ == "__main__":
    raise SystemExit(main())