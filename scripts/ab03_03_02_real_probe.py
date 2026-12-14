#!/usr/bin/env python3
"""AB-03-03-02: real CARLA scene + real AB-03 evidence probe (read-only).

This probe is deliberately motion-free:

* it reads the current CARLA world (no spawn, no tick, no actor control);
* it runs the existing AB-03 planner adapter on the real AB-03-02 evidence;
* it composes the existing production skill graph from the real measured bay03
  target and the production registry;
* it attempts the production context binding with the live world objects and
  reports the honest safety boundary (no live ego -> not ready).

No Taichu call, no Kernel session, no permit and no vehicle motion.

Exit codes: 0 evidence written, 5 unexpected error.
"""

from __future__ import annotations

import argparse
import json
import sys
import traceback
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
for _path in (str(REPO_ROOT / "src"), str(REPO_ROOT / "scripts")):
    if _path not in sys.path:
        sys.path.insert(0, _path)

from vln.carla.auto_task_understanding import load_autonomous_parking_task  # noqa: E402
from vln.carla.automatic_target_grounding import (  # noqa: E402
    load_automatic_target_grounding,
)
from vln.carla.planner_adapter import adapt_and_plan_joint_parking  # noqa: E402
from vln.carla.runtime_scene_state import load_runtime_scene_state  # noqa: E402
from vln.carla.scene_constraints import load_scene_constraints  # noqa: E402
from vln.skills import (  # noqa: E402
    ParkingTaskSpec,
    PlanningEvidence,
    TaskConstraints,
    build_production_graph_context,
    classify_evidence_source,
    compose_planner_graph,
)
from vln.skills.production_stages import (  # noqa: E402
    build_production_registry,
    resolve_measured_alignment_target,
)
from vln.skills.scene_pipeline import (  # noqa: E402
    MeasuredTargetEvidence,
    plan_scene_skill_graph,
)
from vln.skills.validator import SkillGraphValidator  # noqa: E402

TASK_ID = "AB-03-03-02"
EVIDENCE = REPO_ROOT / "docs" / "evidence"
DEFAULT_TASK = EVIDENCE / "ab-03-02-03" / "run-01" / "case-01-parking-task.json"
DEFAULT_GROUNDING = EVIDENCE / "ab-03-02-04" / "run-01" / "grounding-01.json"
DEFAULT_CONSTRAINTS = EVIDENCE / "ab-03-02-01" / "run-01" / "scene_constraints.json"
DEFAULT_RUNTIME = (
    EVIDENCE
    / "ab-03-02-02"
    / "run-01"
    / "runtime_state_cand-L5.785--1998-550-h0-l541x238.json"
)


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def write_json(path: Path, payload) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False, default=str) + "\n",
        encoding="utf-8",
    )


def read_live_world(host: str, port: int) -> dict:
    """Read the live world only; never spawn, tick or apply settings."""

    import carla  # available only in the CARLA venv

    client = carla.Client(host, port)
    client.set_timeout(20.0)
    world = client.get_world()
    map_object = world.get_map()
    snapshot = world.get_snapshot()
    actors = list(world.get_actors())
    vehicles = [actor for actor in actors if actor.type_id.startswith("vehicle.")]
    return {
        "world": world,
        "map": map_object,
        "session_context": {
            "session": world,
            "world": world,
            "map": map_object,
            "session_id": f"{TASK_ID}-read-only-probe",
            "host": host,
            "port": port,
        },
        "summary": {
            "map_name": map_object.name,
            "frame": snapshot.frame,
            "actor_count": len(actors),
            "vehicle_count": len(vehicles),
            "vehicle_ids": [actor.id for actor in vehicles],
            "spawned": False,
            "ticked": False,
            "control_applied": False,
        },
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--out-dir",
        default=str(EVIDENCE / "ab-03-03-02" / "real-readonly-01"),
    )
    parser.add_argument("--task", default=str(DEFAULT_TASK))
    parser.add_argument("--grounding", default=str(DEFAULT_GROUNDING))
    parser.add_argument("--constraints", default=str(DEFAULT_CONSTRAINTS))
    parser.add_argument("--runtime-state", default=str(DEFAULT_RUNTIME))
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    args = parser.parse_args(argv)

    output = Path(args.out_dir)
    output.mkdir(parents=True, exist_ok=True)
    result: dict = {
        "schema": "vln.skills.ab03_03_02.real_probe.v1",
        "task_id": TASK_ID,
        "started_utc": utc_now(),
        "read_only": {
            "carla_connected": False,
            "actor_spawned": False,
            "world_ticked": False,
            "vehicle_motion": False,
            "taichu_invoked": False,
            "kernel_session_created": False,
            "parking_completed": False,
        },
        "status": "NOT_RUN",
        "error": None,
    }
    exit_code = 5
    try:
        # -- 1. the real AB-03 evidence and planner adapter -----------------
        task = load_autonomous_parking_task(args.task)
        grounding = load_automatic_target_grounding(args.grounding)
        constraints = load_scene_constraints(args.constraints)
        runtime = load_runtime_scene_state(args.runtime_state)
        adapter_result = adapt_and_plan_joint_parking(
            task,
            grounding,
            constraints,
            runtime,
            target_geometry=None,
            ego_start=None,
            cells=None,
            task_path=args.task,
            grounding_path=args.grounding,
            constraints_path=args.constraints,
            runtime_path=args.runtime_state,
        )
        adapter_result.save(output / "planner_adapter_result.json")
        composed = compose_planner_graph(adapter_result)
        composed.save(output / "planner_graph_result.json")
        result["planner_adapter"] = {
            "status": adapter_result.status,
            "gate_status": adapter_result.gate.status,
            "grounding_status": adapter_result.grounding_status,
            "grounding_planning_readiness": (
                adapter_result.grounding_planning_readiness
            ),
            "planner_invoked": adapter_result.planner_invoked,
            "blocking_reasons": list(adapter_result.blocking_reasons),
            "evidence_sources": {
                "target": classify_evidence_source(
                    (adapter_result.planner_input or {}).get("target", {}).get(
                        "source"
                    )
                    if adapter_result.planner_input
                    else None
                )
            },
        }
        result["planner_graph"] = {
            "status": composed.status,
            "composition_succeeded": composed.composition_succeeded,
            "graph_validated": composed.graph_validated,
            "execution_ready": composed.execution_ready,
            "graph_id": None if composed.graph is None else composed.graph.graph_id,
            "blocking_reasons": list(composed.blocking_reasons),
        }

        # -- 2. live CARLA world, read only --------------------------------
        live = read_live_world(args.host, args.port)
        result["read_only"]["carla_connected"] = True
        result["live_world"] = live["summary"]

        # -- 3. production graph from the real measured target ------------
        registry = build_production_registry()
        measured_target = resolve_measured_alignment_target(
            task.filters.target_bay_id or "bay03",
            grounding.selected_slot_node_id or "park_slot",
            task_id=TASK_ID,
        )
        result["measured_target"] = {
            "available": measured_target is not None,
            "bay_id": None if measured_target is None else measured_target.bay_id,
            "slot_node_id": (
                None if measured_target is None else measured_target.slot_node_id
            ),
            "geometry_status": (
                None if measured_target is None else measured_target.geometry_status
            ),
            "source": None if measured_target is None else measured_target.source,
            "source_label": classify_evidence_source(
                None if measured_target is None else measured_target.source
            ),
        }
        static_obstacle_count = len(getattr(constraints, "static_obstacles", ()))
        scene_graph = None
        context_binding = None
        if measured_target is not None:
            scene_graph = plan_scene_skill_graph(
                f"{TASK_ID}:measured-target",
                MeasuredTargetEvidence(
                    target=measured_target,
                    obstacle_count=static_obstacle_count,
                    occupancy_grid_available=False,
                    source="vln.carla.alignment_scene measured bay geometry",
                ),
                None,
                registry,
                task=ParkingTaskSpec(
                    task_id=TASK_ID,
                    target_id=measured_target.bay_id,
                    slot_node_id=measured_target.slot_node_id,
                ),
                constraints=TaskConstraints(require_refinement=True),
                target_identity_verified=False,
                extra_facts={"carla_session": "SATISFIED"},
                planning=PlanningEvidence(),
            )
            graph = scene_graph.composition.graph
            validation = None
            if graph is not None:
                validation = SkillGraphValidator(
                    registry,
                    context_types=scene_graph.composition.context_types,
                    facts=scene_graph.composition.facts,
                ).validate(graph)
                write_json(output / "production_graph.json", graph.to_dict())
                write_json(output / "production_validation.json", validation.to_dict())
            result["production_graph"] = {
                "composition_status": scene_graph.composition.status,
                "graph_id": None if graph is None else graph.graph_id,
                "graph_fingerprint": None if graph is None else graph.fingerprint(),
                "node_ids": [] if graph is None else list(graph.node_ids),
                "validation_ok": None if validation is None else validation.ok,
                "validation_execution_ready": (
                    None if validation is None else validation.execution_ready
                ),
                "validation_error_codes": (
                    [] if validation is None else list(validation.error_codes())
                ),
                "executors_attached": False,
            }
            if graph is not None:
                # The live graph needs `scene.scenario` from the real scenario
                # and a real ego snapshot; this probe has neither and must not
                # invent them.
                context_binding = build_production_graph_context(
                    graph,
                    registry,
                    task_id=TASK_ID,
                    instruction=task.instruction,
                    session_context=live["session_context"],
                    scene_context={
                        "scene_id": f"{TASK_ID}:measured-target",
                        "selected_target": measured_target,
                    },
                    vehicle=None,
                    vehicle_source="NO_LIVE_EGO_READ_ONLY_PROBE",
                    expected_task_id=TASK_ID,
                )
                write_json(
                    output / "production_context_binding.json",
                    context_binding.to_dict(),
                )
                result["production_context"] = {
                    "ready": context_binding.ready,
                    "missing": list(context_binding.missing),
                    "invalid": list(context_binding.invalid),
                    "node_statuses": {
                        item.node_id: item.status
                        for item in context_binding.node_bindings
                    },
                }

        result["status"] = "REAL_READONLY_EVIDENCE_WRITTEN"
        if scene_graph is not None and scene_graph.composition.graph is not None:
            result["status"] = "REAL_GRAPH_COMPOSED_CONTEXT_BLOCKED"
        exit_code = 0
    except Exception as error:  # noqa: BLE001 - recorded, never hidden
        result["error"] = f"{type(error).__name__}: {error}"
        result["traceback"] = traceback.format_exc()
        result["status"] = "ERROR"
        exit_code = 5
    finally:
        result["finished_utc"] = utc_now()
        write_json(output / "real_probe.json", result)
    print(json.dumps(result, indent=1, default=str)[:8000])
    return exit_code


if __name__ == "__main__":
    sys.exit(main())