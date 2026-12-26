#!/usr/bin/env python
"""AB-01: compose parking skill graphs from two real scene evidence sources.

This script performs no motion, imports no CARLA client and creates no session.
It composes two structurally different candidate graphs from real repository
evidence and then feeds the *real* production planner verdicts back into the
composer/validator:

* Scene A: the measured bay03 AlignmentTarget (production geometry) with a
  measured target, no occupancy grid. The production joint
  Approach/Alignment/Entry endpoint planner runs offline and its verdict is
  required for composition.
* Scene B: the measured north-strip occupancy grid and derived Entry geometry
  (CAP-12-03-07 evidence). The production connector planner runs offline; its
  verdict gates the candidate graph.

Usage::

    python scripts/ab01_scene_composition.py --output-dir docs/evidence/ab-01
"""

from __future__ import annotations

import argparse
import difflib
import json
import sys
import time
from pathlib import Path
from typing import Any, Optional

REPO_ROOT = Path(__file__).resolve().parents[1]
for _path in (str(REPO_ROOT / "src"), str(REPO_ROOT / "scripts")):
    if _path not in sys.path:
        sys.path.insert(0, _path)

from vln.carla.approach_feasibility import plan_approach_endpoint  # noqa: E402
from vln.carla.north_w6_connector_search import load_search_inputs  # noqa: E402
from vln.carla.north_strip_entry_geometry import (  # noqa: E402
    derive_north_strip_entry_plan,
    entry_geometry_handoff,
    load_north_strip_bay_geometry,
)
from vln.carla.scene_approach_planning import (  # noqa: E402
    plan_scene_approach,
    scene_from_search_inputs,
)
from vln.skills import (  # noqa: E402
    CompositionRequest,
    ExistingExecutionPlanAdapter,
    ParkingTaskSpec,
    PlanningEvidence,
    SkillComposer,
    SkillGraphValidator,
    approach_verdict_from_endpoint_plan,
    build_default_registry,
    connector_verdict_from_scene_plan,
    geometry_verdict_from_entry_plan,
    scene_facts_from_production,
)
from vln.skills.composer import SKILL_APPROACH_SCENE  # noqa: E402
from vln.skills.scene_pipeline import (  # noqa: E402
    MeasuredTargetEvidence,
    compose_scene_graph,
    derive_scene_target_bundle,
)
from vln.skills.production_stages import (  # noqa: E402
    resolve_measured_alignment_target,
)

TASK = ParkingTaskSpec(
    task_id="ab01-scene-composition",
    target_id="scene-selected-target",
    slot_node_id="scene-selected-slot",
    instruction="park in the free bay",
)
SCENE_A_ID = "ab01-A-measured-bay03"
SCENE_B_ID = "ab01-B-measured-north-strip"


def _write(path: Path, payload: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=2, sort_keys=True, default=str) + "\n",
        encoding="utf-8",
    )


def _graph_summary(composition) -> Optional[dict]:
    graph = composition.graph
    if graph is None:
        return None
    return {
        "graph_id": graph.graph_id,
        "fingerprint": graph.fingerprint(),
        "structure_fingerprint": graph.structure_fingerprint(),
        "nodes": [
            {
                "node_id": node.node_id,
                "skill_id": node.skill_id,
                "depends_on": list(node.depends_on),
                "branches": [branch.to_dict() for branch in node.branches],
            }
            for node in graph.nodes
        ],
        "selected_skills": dict(composition.selected_skills),
    }


def _validate(registry, composition, planning) -> dict:
    if composition.graph is None:
        return {"applicable": False}
    result = SkillGraphValidator(
        registry,
        context_types=composition.context_types,
        facts=composition.facts,
        planning=planning,
    ).validate(composition.graph)
    return result.to_dict()


def _scene_a(registry, *, output_dir: Path) -> dict:
    started = time.monotonic()
    target = resolve_measured_alignment_target(
        "bay03", "park_slot", task_id=TASK.task_id
    )
    if target is None:
        return {
            "scene_id": SCENE_A_ID,
            "status": "SCENE_TARGET_UNAVAILABLE",
            "error": "no production measured target for bay03/park_slot",
        }
    bundle = derive_scene_target_bundle(
        SCENE_A_ID,
        MeasuredTargetEvidence(
            target=target,
            obstacle_count=0,
            occupancy_grid_available=False,
            source="vln.skills.production_stages:resolve_measured_alignment_target",
        ),
        None,
        target_identity_verified=True,
    )
    approach_plan = plan_approach_endpoint(
        task_id=TASK.task_id, target=target
    )
    verdict = approach_verdict_from_endpoint_plan(
        approach_plan, planner="vln.approach.endpoint_feasibility"
    )
    planning = PlanningEvidence(approach=verdict)

    without = compose_scene_graph(
        bundle, registry, task=TASK, planning=PlanningEvidence()
    ).composition
    with_evidence = compose_scene_graph(
        bundle, registry, task=TASK, planning=planning
    ).composition

    validation = _validate(registry, with_evidence, planning)
    execution_plan = None
    if with_evidence.graph is not None and validation.get("ok"):
        pose = (
            float(target.reference_xy[0]),
            float(target.reference_xy[1]),
            float(target.reference_heading_rad),
        )
        execution_plan = ExistingExecutionPlanAdapter().build(
            with_evidence.graph,
            SkillGraphValidator(
                registry,
                context_types=with_evidence.context_types,
                facts=with_evidence.facts,
                planning=planning,
            ).validate(with_evidence.graph),
            registry,
            session_id="ab01-offline-no-session",
            expected_context_revision=0,
            motion_targets={
                "align_vehicle": pose,
                "enter_bay": pose,
                "refine_pose": pose,
            },
        ).to_dict()

    payload = {
        "scene_id": SCENE_A_ID,
        "evidence_source": "production measured bay03 AlignmentTarget",
        "scene_facts": {
            "occupancy_grid_available": bundle.facts.occupancy_grid_available,
            "measured_bay_geometry_available": (
                bundle.facts.measured_bay_geometry_available
            ),
            "target_identity_verified": bundle.facts.target_identity_verified,
            "direct_entry_approach": bundle.facts.direct_entry_approach,
            "obstacle_count": bundle.facts.obstacle_count,
            "unknown_cell_count": bundle.facts.unknown_cell_count,
        },
        "planner_verdict": verdict.to_dict(),
        "composition_without_planner_evidence": without.to_dict(),
        "composition_with_planner_evidence": with_evidence.to_dict(),
        "graph": _graph_summary(with_evidence),
        "validation_with_planner_evidence": validation,
        "execution_plan": execution_plan,
        "elapsed_seconds": round(time.monotonic() - started, 3),
    }
    _write(output_dir / "scene-a.json", payload)
    return payload


def _scene_b(
    registry,
    *,
    output_dir: Path,
    max_endpoints: int,
    max_candidates: int,
    run_topology: bool,
) -> dict:
    started = time.monotonic()
    search_inputs = load_search_inputs()
    bay = load_north_strip_bay_geometry(search_inputs, task_id=TASK.task_id)
    entry_plan = derive_north_strip_entry_plan(search_inputs, task_id=TASK.task_id)
    handoff = entry_geometry_handoff(bay, entry_plan.candidates[0], search_inputs)
    approach_scene = scene_from_search_inputs(
        search_inputs, scene_id=SCENE_B_ID, handoff=handoff
    )
    facts = scene_facts_from_production(
        search_inputs,
        bay,
        entry_plan,
        scene_id=SCENE_B_ID,
        aisle_width_m=3.0,
    )

    without = SkillComposer().compose(
        CompositionRequest(task=TASK, scene=facts, planning=PlanningEvidence()),
        registry,
    )

    analytic = plan_scene_approach(
        approach_scene,
        max_endpoints=max_endpoints,
        max_candidates=max_candidates,
        store_poses=False,
    )
    connectors = {
        "vln.connector.analytic": connector_verdict_from_scene_plan(
            analytic, planner="vln.connector.analytic"
        )
    }
    topology_plan = None
    if run_topology:
        topology_plan = plan_scene_approach(
            approach_scene,
            max_endpoints=max_endpoints,
            max_candidates=max_candidates,
            store_poses=False,
            topology_search=True,
        )
        connectors["vln.connector.topology"] = connector_verdict_from_scene_plan(
            topology_plan, planner="vln.connector.topology"
        )
    geometry = geometry_verdict_from_entry_plan(entry_plan)
    approach_verdict = connector_verdict_from_scene_plan(
        analytic, planner=SKILL_APPROACH_SCENE
    )
    planning = PlanningEvidence(
        approach=approach_verdict,
        connectors=connectors,
        geometry=geometry,
    )
    with_evidence = SkillComposer().compose(
        CompositionRequest(task=TASK, scene=facts, planning=planning),
        registry,
    )

    payload = {
        "scene_id": SCENE_B_ID,
        "evidence_source": "CAP-12-03-07 measured north-strip grid + Entry plan",
        "scene_facts": {
            "occupancy_grid_available": facts.occupancy_grid_available,
            "measured_bay_geometry_available": (
                facts.measured_bay_geometry_available
            ),
            "target_identity_verified": facts.target_identity_verified,
            "geometry_complete": facts.geometry_complete,
            "geometry_production_ready": facts.geometry_production_ready,
            "boundary_unverified": facts.boundary_unverified,
            "direct_entry_approach": facts.direct_entry_approach,
            "obstacle_count": facts.obstacle_count,
            "unknown_cell_count": facts.unknown_cell_count,
            "aisle_width_m": facts.aisle_width_m,
        },
        "approach_planner_verdict": approach_verdict.to_dict(),
        "connector_planner_verdicts": {
            key: verdict.to_dict() for key, verdict in connectors.items()
        },
        "geometry_planner_verdict": geometry.to_dict(),
        "composition_without_planner_evidence": without.to_dict(),
        "composition_with_planner_evidence": with_evidence.to_dict(),
        "candidate_graph": _graph_summary(without),
        "validation_of_candidate_with_planner_evidence": _validate(
            registry, without, planning
        ),
        "elapsed_seconds": round(time.monotonic() - started, 3),
    }
    _write(output_dir / "scene-b.json", payload)
    return payload


def _structural_diff(a: dict, b: dict) -> dict:
    a_graph = a.get("graph") or {}
    b_graph = b.get("candidate_graph") or {}
    a_nodes = {item["node_id"]: item["skill_id"] for item in a_graph.get("nodes", ())}
    b_nodes = {item["node_id"]: item["skill_id"] for item in b_graph.get("nodes", ())}
    shared = sorted(set(a_nodes) & set(b_nodes))
    return {
        "scene_a_graph_fingerprint": a_graph.get("structure_fingerprint"),
        "scene_b_candidate_graph_fingerprint": b_graph.get("structure_fingerprint"),
        "nodes_only_in_a": sorted(set(a_nodes) - set(b_nodes)),
        "nodes_only_in_b": sorted(set(b_nodes) - set(a_nodes)),
        "shared_nodes_with_different_skill": {
            node_id: {"a": a_nodes[node_id], "b": b_nodes[node_id]}
            for node_id in shared
            if a_nodes[node_id] != b_nodes[node_id]
        },
        "skill_set_a": sorted(set(a_nodes.values())),
        "skill_set_b": sorted(set(b_nodes.values())),
        "graph_diff": list(
            difflib.unified_diff(
                sorted(f"{node}:{skill}" for node, skill in a_nodes.items()),
                sorted(f"{node}:{skill}" for node, skill in b_nodes.items()),
                fromfile="scene-a",
                tofile="scene-b-candidate",
                lineterm="",
            )
        ),
    }


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=REPO_ROOT / "docs/evidence/ab-01/composition",
    )
    parser.add_argument("--max-endpoints", type=int, default=1)
    parser.add_argument("--max-candidates", type=int, default=8)
    parser.add_argument(
        "--no-topology",
        action="store_true",
        help="skip the slower bounded topology search",
    )
    args = parser.parse_args(argv)

    output_dir = args.output_dir.resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    registry = build_default_registry()

    scene_a = _scene_a(registry, output_dir=output_dir)
    scene_b = _scene_b(
        registry,
        output_dir=output_dir,
        max_endpoints=args.max_endpoints,
        max_candidates=args.max_candidates,
        run_topology=not args.no_topology,
    )
    capability_gaps: list[str] = []
    geometry_status = scene_b.get("geometry_planner_verdict", {}).get("status")
    if geometry_status is not None and geometry_status != "PRODUCTION":
        capability_gaps.append(f"geometry_not_production_ready:{geometry_status}")
    for key, verdict in scene_b.get("connector_planner_verdicts", {}).items():
        if verdict.get("feasible_count") == 0:
            capability_gaps.append(f"connector_infeasible:{key}")

    summary = {
        "schema": "vln.skill.ab01.scene_composition.v1",
        "task": {
            "task_id": TASK.task_id,
            "target_id": TASK.target_id,
            "slot_node_id": TASK.slot_node_id,
        },
        "registry": {
            "skill_count": len(registry),
            "skill_ids": list(registry.skill_ids),
        },
        "scene_a": {
            "scene_id": scene_a.get("scene_id"),
            "status": (
                scene_a.get("composition_with_planner_evidence", {}).get("status")
            ),
            "planner_status": scene_a.get("planner_verdict", {}).get("status"),
            "planner_candidates": scene_a.get("planner_verdict", {}).get(
                "candidate_count"
            ),
            "planner_feasible": scene_a.get("planner_verdict", {}).get(
                "feasible_count"
            ),
            "selected_endpoint": scene_a.get("planner_verdict", {}).get(
                "selected_id"
            ),
            "joint_entry_ok": scene_a.get("planner_verdict", {}).get(
                "joint_entry_ok"
            ),
            "validation_ok": scene_a.get(
                "validation_with_planner_evidence", {}
            ).get("ok"),
            "validation_execution_ready": scene_a.get(
                "validation_with_planner_evidence", {}
            ).get("execution_ready"),
            "execution_plan_ready_for_session": (
                scene_a.get("execution_plan") or {}
            ).get("ready_for_session"),
            "execution_plan_kernel_requests": len(
                (scene_a.get("execution_plan") or {}).get("kernel_requests", ())
            ),
            "execution_plan_authorization_granted": (
                scene_a.get("execution_plan") or {}
            ).get("kernel_authorization_granted"),
            "graph": scene_a.get("graph"),
        },
        "scene_b": {
            "scene_id": scene_b.get("scene_id"),
            "candidate_status_before_evidence": scene_b.get(
                "composition_without_planner_evidence", {}
            ).get("status"),
            "status_with_evidence": scene_b.get(
                "composition_with_planner_evidence", {}
            ).get("status"),
            "infeasibility_reasons": scene_b.get(
                "composition_with_planner_evidence", {}
            ).get("unresolved_constraints"),
            "connector_verdicts": {
                key: {
                    "status": verdict["status"],
                    "feasible": verdict["feasible_count"],
                    "candidates": verdict["candidate_count"],
                }
                for key, verdict in scene_b.get(
                    "connector_planner_verdicts", {}
                ).items()
            },
            "geometry_status": scene_b.get("geometry_planner_verdict", {}).get(
                "status"
            ),
            "candidate_validation": scene_b.get(
                "validation_of_candidate_with_planner_evidence", {}
            ),
            "candidate_graph": scene_b.get("candidate_graph"),
        },
        "structural_diff": _structural_diff(scene_a, scene_b),
        "capability_gaps": sorted(capability_gaps),
    }
    _write(output_dir / "summary.json", summary)
    print(json.dumps(
        {
            "output": str(output_dir),
            "scene_a_status": summary["scene_a"]["status"],
            "scene_a_planner": (
                f"{summary['scene_a']['planner_feasible']}/"
                f"{summary['scene_a']['planner_candidates']}"
            ),
            "scene_b_candidate_status": summary["scene_b"][
                "candidate_status_before_evidence"
            ],
            "scene_b_status_with_evidence": summary["scene_b"][
                "status_with_evidence"
            ],
            "structural_diff": {
                "nodes_only_in_a": summary["structural_diff"]["nodes_only_in_a"],
                "nodes_only_in_b": summary["structural_diff"]["nodes_only_in_b"],
                "shared_nodes_with_different_skill": summary["structural_diff"][
                    "shared_nodes_with_different_skill"
                ],
            },
            "capability_gaps": summary["capability_gaps"],
        },
        indent=2,
    ))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())