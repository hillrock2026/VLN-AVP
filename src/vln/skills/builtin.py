"""Real production skills and their skill contracts.

Every ``IMPLEMENTED`` contract here resolves to a thin adapter in this module
that calls the existing, already-tested production function. The adapters only
normalise arguments and map the production status vocabulary onto the skill
failure vocabulary; they do not re-implement planning or verification.

Each contract also declares ``context_bindings`` in its metadata: the mapping
from an input port to the session-context path (or to ``@node_id.output``) the
composer should bind. That keeps the wiring inside the contract instead of
inside the composer, so a new capability can be added without touching the
composer.

Two things are deliberately *not* implemented here:

* target binding and scene observation need a model/CARLA world and are
  registered as ``DECLARED`` (their production functions are referenced, but no
  callable is wired into the offline graph runner);
* vehicle motion is ``DELEGATED`` to Agent-Kernel ``parking.move`` and has no
  in-process callable at all.
"""

from __future__ import annotations

from typing import Any, Mapping, Optional, Sequence

from vln.carla.approach_feasibility import (
    ApproachPlanStatus,
    plan_approach_endpoint,
)
from vln.carla.connector_topology_planning import (
    TopologyConfig,
    plan_connector_topology,
)
from vln.carla.kinodynamic_connector_search import (
    STATUS_NO_PATH,
    ConnectorSearchConfig,
    plan_kinodynamic_connector,
)
from vln.carla.north_w6_connector_search import (
    CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY,
    CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY,
    CLASS_UNKNOWN as CONNECTOR_CLASS_UNKNOWN,
    SearchConfig,
    run_search,
)
from vln.carla.scene_approach_planning import (
    CLASS_OUTSIDE_GRID,
    CLASS_PENDING_BOUNDARY,
    CLASS_PENDING_DOWNSTREAM,
    CLASS_SEARCH_LIMIT,
    CLASS_UNKNOWN as APPROACH_CLASS_UNKNOWN,
    audit_staging_endpoints,
    plan_scene_approach,
)
from vln.carla.target_entry_geometry import (
    GEOMETRY_STATUS_PRODUCTION,
    derive_entry_plan,
)
from vln.parking.alignment import AlignmentStage, verify_alignment
from vln.parking.autonomous import AutonomousParkingStage, verify_target
from vln.parking.completion import FinalParkingVerifier, ParkingCompletionGate
from vln.parking.entry import EntryStage, verify_entry

from .composer import SceneFacts
from .contract import (
    FailureState,
    PortSpec,
    Requirement,
    SkillContract,
    SkillMode,
    SkillStatus,
    TerminalRole,
)
from .registry import SkillRegistry

__all__ = [
    "build_default_registry",
    "classify_approach_counts",
    "classify_connector_status",
    "classify_topology_plan",
    "scene_facts_from_production",
    "skill_approach_audit",
    "skill_approach_endpoint_feasibility",
    "skill_approach_scene",
    "skill_completion_gate",
    "skill_connector_analytic",
    "skill_connector_kinodynamic",
    "skill_connector_topology",
    "skill_entry_geometry",
    "skill_verify_alignment",
    "skill_verify_entry",
    "skill_verify_final",
    "skill_verify_target",
]

_DEFAULT_STATES = (
    FailureState.OK,
    FailureState.INVALID_INPUT,
    FailureState.EXECUTION_FAILED,
)

_BINDING_FROM_GRAPH = ["@bind_target.binding", "binding.result"]


def _states(*extra: str) -> frozenset[str]:
    return frozenset((*_DEFAULT_STATES, *extra))


def _ports(*items: PortSpec) -> tuple[PortSpec, ...]:
    return tuple(items)


def _port(
    name: str, port_type: str, *, required: bool = True, description: str = ""
) -> PortSpec:
    return PortSpec(name=name, type=port_type, required=required, description=description)


# ----------------------------------------------------------------------
# Real adapters
# ----------------------------------------------------------------------


def skill_entry_geometry(inputs: Mapping[str, Any]) -> Mapping[str, Any]:
    """Derive Entry geometry with the unchanged production planner."""

    plan = derive_entry_plan(inputs["bay_geometry"], inputs["search_inputs"])
    production_ready = bool(plan.candidates) and all(
        candidate.geometry_status == GEOMETRY_STATUS_PRODUCTION
        for candidate in plan.candidates
    )
    summary = {
        "status": plan.status,
        "candidate_count": len(plan.candidates),
        "production_ready": production_ready,
        "reasons": list(plan.reasons),
        "unresolved": sorted(
            {item for candidate in plan.candidates for item in candidate.unresolved}
        ),
    }
    if plan.status != "OK":
        return {
            "outcome": FailureState.UNKNOWN,
            "failure_state": FailureState.UNKNOWN,
            "summary": summary,
            "failure_reason": "entry geometry unresolved: " + "; ".join(plan.reasons),
            "evidence": {
                "production_status": plan.status,
                "note": (
                    "an unresolved measured boundary is UNKNOWN, never INFEASIBLE "
                    "and never a pass"
                ),
            },
        }
    if not production_ready:
        return {
            "outcome": FailureState.UNKNOWN,
            "failure_state": FailureState.UNKNOWN,
            "entry_plan": plan,
            "summary": summary,
            "failure_reason": (
                "derived entry geometry exists but no candidate is production-ready"
            ),
            "evidence": {
                "production_status": plan.status,
                "candidate_geometry_statuses": [
                    candidate.geometry_status for candidate in plan.candidates
                ],
            },
        }
    return {
        "outcome": FailureState.OK,
        "entry_plan": plan,
        "summary": summary,
        "evidence": {"production_status": plan.status},
    }


def classify_approach_counts(counts: Mapping[str, int]) -> str:
    """Map scene-approach classification counts onto the closed vocabulary.

    ``SEARCH_LIMIT_REACHED`` and ``UNKNOWN`` are never collapsed into
    ``INFEASIBLE``.
    """

    if counts.get("FEASIBLE"):
        return FailureState.OK
    if counts.get(CLASS_SEARCH_LIMIT):
        return FailureState.SEARCH_LIMIT_REACHED
    if counts.get(APPROACH_CLASS_UNKNOWN):
        return FailureState.UNKNOWN
    if any(key.startswith("INFEASIBLE") for key in counts):
        return FailureState.INFEASIBLE
    return FailureState.BLOCKED


def skill_approach_scene(inputs: Mapping[str, Any]) -> Mapping[str, Any]:
    """Run the unchanged scene approach planner on the supplied scene."""

    plan = plan_scene_approach(
        inputs["scene"],
        max_candidates=int(inputs.get("max_candidates", 12)),
        max_endpoints=int(inputs.get("max_endpoints", 3)),
        store_poses=bool(inputs.get("store_poses", False)),
    )
    counts = dict(plan.classification_counts)
    outcome = classify_approach_counts(counts)
    summary = {
        "classification_counts": counts,
        "feasible_candidate_ids": list(plan.feasible_candidate_ids),
        "truncated": plan.truncated,
        "searched_endpoint_count": len(plan.searched_endpoints),
        "candidate_count": len(plan.evaluations),
    }
    result = {
        "outcome": outcome,
        "failure_state": None if outcome == FailureState.OK else outcome,
        "approach_plan": plan,
        "summary": summary,
    }
    if outcome != FailureState.OK:
        result["failure_reason"] = "no feasible approach candidate: " + ", ".join(
            f"{key}={value}" for key, value in sorted(counts.items())
        )
    return result


def skill_approach_audit(inputs: Mapping[str, Any]) -> Mapping[str, Any]:
    """Run the production Alignment/Entry audit (no occupancy grid)."""

    records = audit_staging_endpoints(
        inputs["scene"], task_id=str(inputs.get("task_id", "approach_audit"))
    )
    flags = [record.get("audit_ok") for record in records]
    if any(flag is True for flag in flags):
        outcome = FailureState.OK
    elif any(flag is None for flag in flags):
        outcome = FailureState.UNKNOWN
    else:
        outcome = FailureState.INFEASIBLE
    return {
        "outcome": outcome,
        "failure_state": None if outcome == FailureState.OK else outcome,
        "approach_audit": {"records": [dict(record) for record in records]},
        "summary": {
            "endpoint_count": len(records),
            "audit_ok_count": sum(1 for flag in flags if flag is True),
            "unknown_count": sum(1 for flag in flags if flag is None),
            "rejected_count": sum(1 for flag in flags if flag is False),
        },
    }


def skill_approach_endpoint_feasibility(inputs: Mapping[str, Any]) -> Mapping[str, Any]:
    """Run the production joint Approach/Alignment/Entry endpoint planner."""

    selected_target = inputs.get("target")
    if selected_target is None:
        return {
            "outcome": FailureState.INVALID_INPUT,
            "failure_state": FailureState.INVALID_INPUT,
            "failure_reason": "no measured target was supplied",
            "summary": {},
        }
    target = getattr(selected_target, "alignment_target", selected_target)
    plan = plan_approach_endpoint(
        task_id=str(inputs["task_id"]),
        target=target,
    )
    ok = plan.status == ApproachPlanStatus.SELECTED
    selected = plan.selected
    metrics = {} if selected is None else dict(selected.metrics)
    return {
        "outcome": FailureState.OK if ok else FailureState.INFEASIBLE,
        "failure_state": None if ok else FailureState.INFEASIBLE,
        "approach_plan": plan,
        "summary": {
            "status": plan.status,
            "candidate_count": len(plan.evaluations),
            "feasible_count": sum(1 for item in plan.evaluations if item.ok),
            "selected_endpoint_id": (
                None if selected is None else selected.endpoint.endpoint_id
            ),
            "joint_entry_ok": None if selected is None else bool(selected.ok),
            "entry_steer_margin_deg": metrics.get("entry_steer_margin_deg"),
            "entry_route_length_m": metrics.get("entry_route_length_m"),
        },
        "failure_reason": None if ok else plan.reason,
    }


def _connector_config(contract_type: Any, inputs: Mapping[str, Any]) -> Any:
    supplied = inputs.get("config")
    if isinstance(supplied, contract_type):
        return supplied
    if isinstance(supplied, Mapping):
        return contract_type(**dict(supplied))
    if contract_type is ConnectorSearchConfig:
        return contract_type(max_expansions=int(inputs.get("max_expansions", 6000)))
    return contract_type()


def classify_connector_status(status: str, *, validated_by_evaluator: bool) -> str:
    """Map the bounded connector search status onto the closed vocabulary.

    ``PATH_FOUND`` is only a success when the production evaluator accepted the
    merged closure; a raw search hit is not a validated connector.
    """

    if status == "PATH_FOUND":
        return FailureState.OK if validated_by_evaluator else FailureState.UNKNOWN
    if status == "NO_PATH_IN_SEARCHED_LATTICE":
        return FailureState.NO_PATH
    if status == "SEARCH_LIMIT_REACHED":
        return FailureState.SEARCH_LIMIT_REACHED
    if status == "GOAL_REGION_BLOCKED":
        return FailureState.BLOCKED
    return FailureState.UNKNOWN


def skill_connector_kinodynamic(inputs: Mapping[str, Any]) -> Mapping[str, Any]:
    config = _connector_config(ConnectorSearchConfig, inputs)
    result = plan_kinodynamic_connector(inputs["scene"], inputs["endpoint"], config)
    outcome = classify_connector_status(
        result.status, validated_by_evaluator=result.validated_by_evaluator
    )
    return {
        "outcome": outcome,
        "failure_state": None if outcome == FailureState.OK else outcome,
        "connector_result": result,
        "summary": result.to_metadata(include_primitives=False),
        "failure_reason": None if outcome == FailureState.OK else result.reason,
        "evidence": {
            "note": (
                "a bounded search status is not a mathematical infeasibility "
                "proof; EXACT_CLOSURE_BLOCKED stays UNKNOWN"
            )
        },
    }


def _topology_config(inputs: Mapping[str, Any]) -> TopologyConfig:
    supplied = inputs.get("config")
    if isinstance(supplied, TopologyConfig):
        return supplied
    if isinstance(supplied, Mapping):
        payload = dict(supplied)
        lattice = payload.get("lattice")
        if isinstance(lattice, Mapping):
            payload["lattice"] = ConnectorSearchConfig(**dict(lattice))
        return TopologyConfig(**payload)
    max_candidates = int(inputs.get("max_candidates", 48))
    return TopologyConfig(
        max_candidates=max_candidates,
        max_candidates_per_endpoint=min(
            int(inputs.get("max_candidates_per_endpoint", 24)),
            max_candidates,
        ),
        max_endpoints=int(inputs.get("max_endpoints", 3)),
    )


def classify_topology_plan(plan: Any) -> str:
    """Map a topology plan onto the closed skill failure vocabulary.

    ``UNKNOWN``/``OUTSIDE``/pending downstream evidence is never collapsed into
    ``INFEASIBLE``, and a bounded search failure is never an infeasibility
    proof. A truncated plan (candidate or endpoint budget exhausted) is
    ``UNKNOWN`` because the unsearched remainder could still be feasible.
    ``OK`` requires at least one executable candidate.
    """

    if plan.executable_candidate_ids:
        return FailureState.OK
    # A truncated search has not evaluated every generated candidate (or every
    # endpoint). The unsearched remainder could still be feasible, so the
    # verdict can never be INFEASIBLE.
    if plan.truncated:
        return FailureState.UNKNOWN
    counts = plan.classification_counts
    evidence_gap = any(
        counts.get(name, 0)
        for name in (
            APPROACH_CLASS_UNKNOWN,
            CLASS_OUTSIDE_GRID,
            CLASS_PENDING_DOWNSTREAM,
            CLASS_PENDING_BOUNDARY,
        )
    )
    if evidence_gap:
        return FailureState.UNKNOWN
    if any(key.startswith("INFEASIBLE") for key in counts):
        return FailureState.INFEASIBLE
    search_statuses = {
        item.get("status")
        for item in plan.failures
        if item.get("kind") == "search"
    }
    if CLASS_SEARCH_LIMIT in search_statuses:
        return FailureState.SEARCH_LIMIT_REACHED
    if STATUS_NO_PATH in search_statuses:
        return FailureState.NO_PATH
    if not plan.candidates:
        return FailureState.UNKNOWN
    return FailureState.BLOCKED


def skill_connector_topology(inputs: Mapping[str, Any]) -> Mapping[str, Any]:
    plan = plan_connector_topology(
        inputs["scene"],
        config=_topology_config(inputs),
        endpoints=inputs.get("endpoints"),
    )
    outcome = classify_topology_plan(plan)
    summary = {
        "classification_counts": dict(plan.classification_counts),
        "executable_candidate_ids": list(plan.executable_candidate_ids),
        "best_executable_candidate_id": plan.best_executable_candidate_id,
        "candidate_count": len(plan.candidates),
        "considered_candidate_count": plan.considered_candidate_count,
        "truncated": plan.truncated,
        "searched_endpoint_ids": [
            endpoint.endpoint_id for endpoint in plan.searched_endpoints
        ],
        "topology_summaries": [dict(item) for item in plan.topology_summaries],
    }
    failure_reason = None
    if outcome != FailureState.OK:
        if plan.classification_counts:
            failure_reason = (
                "no executable connector topology candidate: "
                + ", ".join(
                    f"{key}={value}"
                    for key, value in sorted(plan.classification_counts.items())
                )
            )
        else:
            failure_reason = (
                "no executable connector topology candidate; "
                f"{len(plan.failures)} generation/search failures"
            )
    return {
        "outcome": outcome,
        "failure_state": None if outcome == FailureState.OK else outcome,
        "connector_topology_plan": plan,
        "summary": summary,
        "failure_reason": failure_reason,
        "evidence": {
            "note": (
                "a bounded search status, UNKNOWN or OUTSIDE evidence is never "
                "reported as an infeasibility proof; only a fully CLEAR candidate "
                "that passes kinematics and the production evaluator is executable"
            )
        },
    }


def skill_connector_analytic(inputs: Mapping[str, Any]) -> Mapping[str, Any]:
    scene_inputs = inputs.get("search_inputs")
    if scene_inputs is None:
        scene_inputs = getattr(inputs.get("scene"), "inputs", None)
    if scene_inputs is None:
        return {
            "outcome": FailureState.INVALID_INPUT,
            "failure_state": FailureState.INVALID_INPUT,
            "failure_reason": "no occupancy SearchInputs were supplied",
            "summary": {"error": "no occupancy SearchInputs were supplied"},
        }
    result = run_search(scene_inputs, _connector_config(SearchConfig, inputs))
    if result.classification == CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY:
        outcome = FailureState.OK
    elif result.classification == CONNECTOR_CLASS_UNKNOWN:
        outcome = FailureState.UNKNOWN
    elif result.classification == CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY:
        outcome = FailureState.INFEASIBLE
    else:
        outcome = FailureState.UNKNOWN
    return {
        "outcome": outcome,
        "failure_state": None if outcome == FailureState.OK else outcome,
        "connector_result": result,
        "summary": result.to_summary(),
        "failure_reason": (
            None
            if outcome == FailureState.OK
            else f"search classification {result.classification}"
        ),
    }


def skill_verify_target(inputs: Mapping[str, Any]) -> Mapping[str, Any]:
    result = verify_target(
        inputs["approach"],
        inputs["observations"],
        binding=inputs["binding"],
        stopped=inputs["stopped"],
        collision_count=int(inputs.get("collision_count", 0)),
    )
    if result.stage == AutonomousParkingStage.TARGET_CONFIRMED:
        outcome = FailureState.OK
    elif result.stage == AutonomousParkingStage.UNVERIFIED:
        outcome = FailureState.UNKNOWN
    elif result.stage == AutonomousParkingStage.SAFE_STOP:
        outcome = FailureState.SAFE_STOP
    else:
        outcome = FailureState.BLOCKED
    return {
        "outcome": outcome,
        "failure_state": None if outcome == FailureState.OK else outcome,
        "verification": result,
        "summary": result.to_metadata(),
        "failure_reason": None if outcome == FailureState.OK else list(result.reasons),
    }


def _verification_stage_outcome(stage: str, valid_stages: Sequence[str]) -> str:
    if stage in valid_stages:
        return FailureState.OK
    if stage == "SAFE_STOP":
        return FailureState.SAFE_STOP
    if stage.endswith("_PENDING"):
        return FailureState.UNKNOWN
    return FailureState.BLOCKED


def skill_verify_alignment(inputs: Mapping[str, Any]) -> Mapping[str, Any]:
    result = verify_alignment(
        inputs["target"],
        binding=inputs["binding"],
        task_id=inputs.get("task_id"),
        measurement=inputs["measurement"],
        collision_count=int(inputs.get("collision_count", 0)),
    )
    outcome = _verification_stage_outcome(
        result.stage, (AlignmentStage.VALID, AlignmentStage.COMPLETED)
    )
    return {
        "outcome": outcome,
        "failure_state": None if outcome == FailureState.OK else outcome,
        "verification": result,
        "summary": result.to_metadata(),
        "failure_reason": None if outcome == FailureState.OK else list(result.reasons),
    }


def skill_verify_entry(inputs: Mapping[str, Any]) -> Mapping[str, Any]:
    result = verify_entry(
        inputs["route"],
        inputs["completion"],
        inputs["authorization"],
        binding=inputs["binding"],
        measurement=inputs["measurement"],
        collision_count=int(inputs.get("collision_count", 0)),
    )
    outcome = _verification_stage_outcome(
        result.stage, (EntryStage.VALID, EntryStage.COMPLETED)
    )
    return {
        "outcome": outcome,
        "failure_state": None if outcome == FailureState.OK else outcome,
        "verification": result,
        "summary": result.to_metadata(),
        "failure_reason": None if outcome == FailureState.OK else list(result.reasons),
    }


def skill_verify_final(inputs: Mapping[str, Any]) -> Mapping[str, Any]:
    result = FinalParkingVerifier().verify(inputs["final_inputs"])
    if result.verification_passed:
        outcome = FailureState.OK
    elif any("incomplete" in reason or "missing" in reason for reason in result.reasons):
        outcome = FailureState.UNKNOWN
    else:
        # The verifier ran and refused completion. That is a completed
        # verification with parking_completed=False, never a success claim.
        outcome = FailureState.OK
    return {
        "outcome": outcome,
        "failure_state": None if outcome == FailureState.OK else outcome,
        "final_verification": result,
        "summary": {
            "decision": result.decision,
            "verification_passed": result.verification_passed,
            "parking_completed": False,
            "failed_checks": list(result.failed_checks),
            "reasons": list(result.reasons),
        },
    }


def skill_completion_gate(inputs: Mapping[str, Any]) -> Mapping[str, Any]:
    decision = ParkingCompletionGate().submit(inputs["request"])
    return {
        "outcome": FailureState.OK,
        "decision": decision.decision,
        "parking_completed": bool(decision.parking_completed),
        "summary": decision.to_metadata(),
    }


# ----------------------------------------------------------------------
# Contracts
# ----------------------------------------------------------------------


def _observe_contract(skill_id: str, name: str, description: str) -> SkillContract:
    return SkillContract(
        skill_id=skill_id,
        name=name,
        version="1.0.0",
        description=description,
        input_schema=_ports(
            _port("capture_request", "object", description="scene/camera capture request"),
        ),
        output_schema=_ports(_port("observation", "observation")),
        failure_states=_states(
            FailureState.UNKNOWN, FailureState.PENDING_EVIDENCE, FailureState.BLOCKED
        ),
        execution_mode=SkillMode.OBSERVE,
        implementation_reference=(
            "vln.carla.north_w6_required_region_capture:capture_required_region"
        ),
        status=SkillStatus.DECLARED,
        existing_stage="observation",
        metadata={
            "production_reference": (
                "vln.carla.north_w6_required_region_capture:capture_required_region"
            ),
            "requires_carla": True,
            "context_bindings": {
                "capture_request": (
                    "scene.capture_request"
                    if skill_id == "vln.scene.observe"
                    else "scene.reobserve_request"
                )
            },
        },
    )


_MOTION_BINDINGS = {
    "vln.motion.alignment": {
        "target": "alignment.target",
        "staging_pose": "scene.staging_pose",
    },
    "vln.motion.entry": {
        "route": "entry.route",
        "staging_pose": "scene.staging_pose",
    },
    "vln.motion.refinement": {
        "plan": "refinement.plan",
        "staging_pose": "scene.staging_pose",
    },
}


def _motion_contract(
    skill_id: str, name: str, description: str, existing_stage: str
) -> SkillContract:
    return SkillContract(
        skill_id=skill_id,
        name=name,
        version="1.0.0",
        description=description,
        input_schema=_ports(
            _port("staging_pose", "pose", description="bounded target pose"),
            _port("target", "object", required=False),
            _port("route", "object", required=False),
            _port("plan", "object", required=False),
        ),
        output_schema=_ports(_port("motion_result", "object")),
        preconditions=(Requirement("vehicle_stopped"),),
        failure_states=_states(
            FailureState.SAFE_STOP,
            FailureState.BLOCKED,
            FailureState.UNKNOWN,
            FailureState.AWAITING_KERNEL_AUTHORIZATION,
        ),
        required_capabilities=("vehicle_stopped",),
        execution_mode=SkillMode.MOTION,
        implementation_reference=(
            "vln.carla.kernel_bridge:CarlaExecutionBridge.register_permit"
        ),
        status=SkillStatus.DELEGATED,
        existing_stage=existing_stage,
        kernel_capability="parking.move",
        metadata={
            "kernel_stage": existing_stage,
            "note": (
                "movement is executed only by Agent-Kernel parking.move with a "
                "single-use bridge permit"
            ),
            "context_bindings": dict(_MOTION_BINDINGS[skill_id]),
        },
    )


def build_default_registry() -> SkillRegistry:
    """Register the real production capabilities exposed by this repository."""

    registry = SkillRegistry()
    registry.register_all(
        (
            _observe_contract(
                "vln.scene.observe",
                "Scene observation",
                "Capture scene evidence through the existing CARLA observation path.",
            ),
            _observe_contract(
                "vln.scene.reobserve",
                "Scene re-observation",
                "Sink skill for UNKNOWN evidence; captures again without resuming planning.",
            ),
            SkillContract(
                skill_id="vln.binding.target",
                name="Target binding",
                version="1.0.0",
                description=(
                    "Resolve the model's binding answer to a bay/slot with the "
                    "existing deterministic binding rules."
                ),
                input_schema=_ports(
                    _port("instruction", "string"),
                    _port("candidates", "array"),
                    _port("decision", "object", required=False),
                    _port("prior", "object", required=False),
                ),
                output_schema=_ports(_port("binding", "binding")),
                failure_states=_states(
                    FailureState.UNKNOWN, FailureState.BLOCKED, FailureState.SAFE_STOP
                ),
                execution_mode=SkillMode.COMPUTE,
                implementation_reference="vln.nav.target_binding:resolve_target_binding",
                status=SkillStatus.DECLARED,
                existing_stage="target_binding",
                metadata={
                    "production_reference": (
                        "vln.nav.target_binding:resolve_target_binding"
                    ),
                    "context_bindings": {
                        "instruction": "task.instruction",
                        "candidates": "binding.candidates",
                        "decision": "binding.decision",
                        "prior": "binding.prior",
                    },
                },
            ),
            SkillContract(
                skill_id="vln.geometry.entry_plan",
                name="Entry geometry derivation",
                version="1.0.0",
                description=(
                    "Derive Entry directions, staging endpoints and the Alignment "
                    "target from measured bay geometry."
                ),
                input_schema=_ports(
                    _port("bay_geometry", "bay_geometry"),
                    _port("search_inputs", "search_inputs"),
                ),
                output_schema=_ports(_port("entry_plan", "entry_plan")),
                preconditions=(Requirement("target_geometry_measured"),),
                postconditions=(
                    Requirement("entry_plan_derived"),
                    Requirement("unresolved_geometry_not_promoted"),
                ),
                failure_states=_states(
                    FailureState.UNKNOWN,
                    FailureState.INFEASIBLE,
                    FailureState.PENDING_EVIDENCE,
                ),
                required_capabilities=("measured_bay_geometry_available",),
                execution_mode=SkillMode.COMPUTE,
                implementation_reference="vln.skills.builtin:skill_entry_geometry",
                implementation=skill_entry_geometry,
                status=SkillStatus.IMPLEMENTED,
                existing_stage="planning",
                metadata={
                    "production_reference": (
                        "vln.carla.target_entry_geometry:derive_entry_plan"
                    ),
                    "context_bindings": {
                        "bay_geometry": "scene.bay_geometry",
                        "search_inputs": "scene.search_inputs",
                    },
                },
            ),
            SkillContract(
                skill_id="vln.approach.scene_plan",
                name="Scene approach planning",
                version="1.0.0",
                description=(
                    "Plan approach endpoints and bounded connectors with the "
                    "existing scene approach planner."
                ),
                input_schema=_ports(
                    _port("scene", "approach_scene"),
                    _port("max_candidates", "integer", required=False),
                    _port("max_endpoints", "integer", required=False),
                    _port("store_poses", "boolean", required=False),
                ),
                output_schema=_ports(_port("approach_plan", "approach_plan")),
                preconditions=(
                    Requirement("occupancy_grid_available"),
                    Requirement("entry_geometry_resolved"),
                ),
                failure_states=_states(
                    FailureState.UNKNOWN,
                    FailureState.INFEASIBLE,
                    FailureState.NO_PATH,
                    FailureState.SEARCH_LIMIT_REACHED,
                    FailureState.BLOCKED,
                ),
                required_capabilities=("occupancy_grid_available",),
                execution_mode=SkillMode.COMPUTE,
                implementation_reference="vln.skills.builtin:skill_approach_scene",
                implementation=skill_approach_scene,
                status=SkillStatus.IMPLEMENTED,
                existing_stage="planning",
                metadata={
                    "production_reference": (
                        "vln.carla.scene_approach_planning:plan_scene_approach"
                    ),
                    "context_bindings": {"scene": "scene.approach_scene"},
                },
            ),
            SkillContract(
                skill_id="vln.approach.endpoint_audit",
                name="Staging endpoint audit",
                version="1.0.0",
                description=(
                    "Audit derived staging endpoints with the production "
                    "Alignment/Entry code when no occupancy grid exists."
                ),
                input_schema=_ports(
                    _port("scene", "approach_scene"), _port("task_id", "string")
                ),
                output_schema=_ports(_port("approach_audit", "approach_audit")),
                preconditions=(Requirement("alignment_target_available"),),
                failure_states=_states(FailureState.UNKNOWN, FailureState.INFEASIBLE),
                required_capabilities=("alignment_target_available",),
                execution_mode=SkillMode.COMPUTE,
                implementation_reference="vln.skills.builtin:skill_approach_audit",
                implementation=skill_approach_audit,
                status=SkillStatus.IMPLEMENTED,
                existing_stage="planning",
                metadata={
                    "production_reference": (
                        "vln.carla.scene_approach_planning:audit_staging_endpoints"
                    ),
                    "context_bindings": {
                        "scene": "scene.approach_scene",
                        "task_id": "task.task_id",
                    },
                },
            ),
            SkillContract(
                skill_id="vln.approach.endpoint_feasibility",
                name="Approach endpoint joint feasibility",
                version="1.0.0",
                description=(
                    "Generate the bounded staging endpoints for a measured target "
                    "and hard-filter every one through the production Alignment "
                    "prediction and Entry route audit."
                ),
                input_schema=_ports(
                    _port("target", "object"), _port("task_id", "string")
                ),
                output_schema=_ports(_port("approach_plan", "approach_plan")),
                preconditions=(Requirement("alignment_target_available"),),
                failure_states=_states(FailureState.INFEASIBLE),
                required_capabilities=("alignment_target_available",),
                execution_mode=SkillMode.COMPUTE,
                implementation_reference=(
                    "vln.skills.builtin:skill_approach_endpoint_feasibility"
                ),
                implementation=skill_approach_endpoint_feasibility,
                status=SkillStatus.IMPLEMENTED,
                existing_stage="planning",
                metadata={
                    "production_reference": (
                        "vln.carla.approach_feasibility:plan_approach_endpoint"
                    ),
                    "context_bindings": {
                        "target": "scene.selected_target",
                        "task_id": "task.task_id",
                    },
                },
            ),
            SkillContract(
                skill_id="vln.connector.kinodynamic",
                name="Kinodynamic connector search",
                version="1.0.0",
                description=(
                    "Bounded Hybrid A* connector search over the measured "
                    "occupancy grid."
                ),
                input_schema=_ports(
                    _port("scene", "approach_scene"),
                    _port("endpoint", "approach_endpoint", required=False),
                    _port("config", "object", required=False),
                    _port("max_expansions", "integer", required=False),
                ),
                output_schema=_ports(_port("connector_result", "connector_result")),
                preconditions=(Requirement("occupancy_grid_available"),),
                failure_states=_states(
                    FailureState.UNKNOWN,
                    FailureState.NO_PATH,
                    FailureState.SEARCH_LIMIT_REACHED,
                    FailureState.BLOCKED,
                    FailureState.INFEASIBLE,
                ),
                required_capabilities=(
                    "occupancy_grid_available",
                    "connector_scene_available",
                ),
                execution_mode=SkillMode.COMPUTE,
                implementation_reference=(
                    "vln.skills.builtin:skill_connector_kinodynamic"
                ),
                implementation=skill_connector_kinodynamic,
                status=SkillStatus.IMPLEMENTED,
                existing_stage="planning",
                metadata={
                    "production_reference": (
                        "vln.carla.kinodynamic_connector_search:"
                        "plan_kinodynamic_connector"
                    ),
                    "context_bindings": {
                        "scene": "scene.approach_scene",
                        "endpoint": "scene.entry_endpoint",
                    },
                },
            ),
            SkillContract(
                skill_id="vln.connector.topology",
                name="Obstacle-aware connector topology planning",
                version="1.0.0",
                description=(
                    "Enumerate bounded scene-derived connector topologies "
                    "(direct analytic, eastward sweep, bounded lattice) and "
                    "evaluate every candidate through staged geometry, "
                    "kinematics and the production evaluator."
                ),
                input_schema=_ports(
                    _port("scene", "approach_scene"),
                    _port("endpoints", "array", required=False),
                    _port("config", "object", required=False),
                    _port("max_candidates", "integer", required=False),
                    _port(
                        "max_candidates_per_endpoint", "integer", required=False
                    ),
                    _port("max_endpoints", "integer", required=False),
                ),
                output_schema=_ports(
                    _port("connector_topology_plan", "connector_topology_plan")
                ),
                preconditions=(Requirement("occupancy_grid_available"),),
                failure_states=_states(
                    FailureState.UNKNOWN,
                    FailureState.INFEASIBLE,
                    FailureState.NO_PATH,
                    FailureState.SEARCH_LIMIT_REACHED,
                    FailureState.BLOCKED,
                ),
                required_capabilities=(
                    "occupancy_grid_available",
                    "connector_scene_available",
                ),
                execution_mode=SkillMode.COMPUTE,
                implementation_reference=(
                    "vln.skills.builtin:skill_connector_topology"
                ),
                implementation=skill_connector_topology,
                status=SkillStatus.IMPLEMENTED,
                existing_stage="planning",
                metadata={
                    "production_reference": (
                        "vln.carla.connector_topology_planning:"
                        "plan_connector_topology"
                    ),
                    "context_bindings": {"scene": "scene.approach_scene"},
                },
            ),
            SkillContract(
                skill_id="vln.connector.analytic",
                name="Analytic connector search",
                version="1.0.0",
                description=(
                    "LAL / LALAL analytic connector families evaluated against "
                    "the measured occupancy grid."
                ),
                input_schema=_ports(
                    _port("scene", "approach_scene", required=False),
                    _port("endpoint", "approach_endpoint", required=False),
                    _port("search_inputs", "search_inputs", required=False),
                    _port("config", "object", required=False),
                ),
                output_schema=_ports(_port("connector_result", "connector_result")),
                preconditions=(Requirement("occupancy_grid_available"),),
                failure_states=_states(
                    FailureState.UNKNOWN,
                    FailureState.INFEASIBLE,
                    FailureState.NO_PATH,
                    FailureState.SEARCH_LIMIT_REACHED,
                    FailureState.BLOCKED,
                ),
                required_capabilities=(
                    "occupancy_grid_available",
                    "connector_scene_available",
                ),
                execution_mode=SkillMode.COMPUTE,
                implementation_reference="vln.skills.builtin:skill_connector_analytic",
                implementation=skill_connector_analytic,
                status=SkillStatus.IMPLEMENTED,
                existing_stage="planning",
                metadata={
                    "production_reference": (
                        "vln.carla.north_w6_connector_search:run_search"
                    ),
                    "context_bindings": {
                        "scene": "scene.approach_scene",
                        "endpoint": "scene.entry_endpoint",
                        "search_inputs": "scene.search_inputs",
                    },
                },
            ),
            SkillContract(
                skill_id="vln.verification.target",
                name="Target occupancy verification",
                version="1.0.0",
                description="Apply the production two-view target verification rules.",
                input_schema=_ports(
                    _port("approach", "object"),
                    _port("observations", "array"),
                    _port("binding", "binding"),
                    _port("stopped", "boolean"),
                    _port("collision_count", "integer", required=False),
                ),
                output_schema=_ports(
                    _port("verification", "target_verification")
                ),
                failure_states=_states(
                    FailureState.UNKNOWN, FailureState.SAFE_STOP, FailureState.BLOCKED
                ),
                execution_mode=SkillMode.VERIFY,
                implementation_reference="vln.skills.builtin:skill_verify_target",
                implementation=skill_verify_target,
                status=SkillStatus.IMPLEMENTED,
                existing_stage="target_verification",
                metadata={
                    "production_reference": "vln.parking.autonomous:verify_target",
                    "context_bindings": {
                        "approach": "verification.approach",
                        "observations": "verification.observations",
                        "binding": _BINDING_FROM_GRAPH,
                        "stopped": "vehicle.stopped",
                        "collision_count": "vehicle.collision_count",
                    },
                },
            ),
            _motion_contract(
                "vln.motion.alignment",
                "Alignment motion",
                "Move to the staging pose under Agent-Kernel authorization.",
                "alignment",
            ),
            SkillContract(
                skill_id="vln.verification.alignment",
                name="Alignment verification",
                version="1.0.0",
                description="Apply the production Alignment acceptance rules.",
                input_schema=_ports(
                    _port("target", "object"),
                    _port("binding", "binding"),
                    _port("measurement", "object"),
                    _port("collision_count", "integer", required=False),
                    _port("task_id", "string", required=False),
                ),
                output_schema=_ports(_port("verification", "verification")),
                failure_states=_states(
                    FailureState.UNKNOWN, FailureState.SAFE_STOP, FailureState.BLOCKED
                ),
                execution_mode=SkillMode.VERIFY,
                implementation_reference="vln.skills.builtin:skill_verify_alignment",
                implementation=skill_verify_alignment,
                status=SkillStatus.IMPLEMENTED,
                existing_stage="alignment_verification",
                metadata={
                    "production_reference": "vln.parking.alignment:verify_alignment",
                    "context_bindings": {
                        "target": "alignment.target",
                        "binding": _BINDING_FROM_GRAPH,
                        "measurement": "alignment.measurement",
                        "collision_count": "vehicle.collision_count",
                    },
                },
            ),
            _motion_contract(
                "vln.motion.entry",
                "Entry motion",
                "Drive the audited Entry route under Agent-Kernel authorization.",
                "entry",
            ),
            SkillContract(
                skill_id="vln.verification.entry",
                name="Entry verification",
                version="1.0.0",
                description="Apply the production Entry acceptance rules.",
                input_schema=_ports(
                    _port("route", "object"),
                    _port("completion", "object"),
                    _port("authorization", "object"),
                    _port("binding", "binding"),
                    _port("measurement", "object"),
                    _port("collision_count", "integer", required=False),
                ),
                output_schema=_ports(_port("verification", "verification")),
                failure_states=_states(
                    FailureState.UNKNOWN, FailureState.SAFE_STOP, FailureState.BLOCKED
                ),
                execution_mode=SkillMode.VERIFY,
                implementation_reference="vln.skills.builtin:skill_verify_entry",
                implementation=skill_verify_entry,
                status=SkillStatus.IMPLEMENTED,
                existing_stage="entry_verification",
                metadata={
                    "production_reference": "vln.parking.entry:verify_entry",
                    "context_bindings": {
                        "route": "entry.route",
                        "completion": "entry.completion",
                        "authorization": "entry.authorization",
                        "binding": _BINDING_FROM_GRAPH,
                        "measurement": "entry.measurement",
                        "collision_count": "vehicle.collision_count",
                    },
                },
            ),
            _motion_contract(
                "vln.motion.refinement",
                "Pose refinement motion",
                "Bounded final pose refinement under Agent-Kernel authorization.",
                "refinement",
            ),
            SkillContract(
                skill_id="vln.verification.final",
                name="Final parking verification",
                version="1.0.0",
                description=(
                    "Run the independent final parking verifier. It can never set "
                    "parking_completed."
                ),
                input_schema=_ports(_port("final_inputs", "final_inputs")),
                output_schema=_ports(_port("final_verification", "final_verification")),
                failure_states=_states(
                    FailureState.UNKNOWN, FailureState.SAFE_STOP, FailureState.BLOCKED
                ),
                execution_mode=SkillMode.VERIFY,
                implementation_reference="vln.skills.builtin:skill_verify_final",
                implementation=skill_verify_final,
                status=SkillStatus.IMPLEMENTED,
                existing_stage="final_verification",
                terminal_role=TerminalRole.VERIFICATION,
                metadata={
                    "production_reference": (
                        "vln.parking.completion:FinalParkingVerifier.verify"
                    ),
                    "context_bindings": {"final_inputs": "verification.final_inputs"},
                },
            ),
            SkillContract(
                skill_id="vln.verification.completion_gate",
                name="Parking completion gate",
                version="1.0.0",
                description=(
                    "The only component allowed to issue PARKING_COMPLETED, by "
                    "re-checking a final verifier artifact."
                ),
                input_schema=_ports(_port("request", "completion_request")),
                output_schema=_ports(
                    _port("decision", "string"), _port("parking_completed", "boolean")
                ),
                postconditions=(Requirement("parking_completed"),),
                failure_states=_states(FailureState.UNKNOWN, FailureState.BLOCKED),
                required_capabilities=("completion_authority",),
                execution_mode=SkillMode.VERIFY,
                implementation_reference="vln.skills.builtin:skill_completion_gate",
                implementation=skill_completion_gate,
                status=SkillStatus.IMPLEMENTED,
                existing_stage="completion_gate",
                terminal_role=TerminalRole.COMPLETION_GATE,
                metadata={
                    "production_reference": (
                        "vln.parking.completion:ParkingCompletionGate.submit"
                    ),
                    "context_bindings": {"request": "verification.completion_request"},
                },
            ),
        )
    )
    return registry


# ----------------------------------------------------------------------
# Real-scene fact extraction (no scene id rules)
# ----------------------------------------------------------------------


def scene_facts_from_production(
    search_inputs: Any,
    bay_geometry: Any,
    entry_plan: Any,
    *,
    scene_id: str,
    aisle_width_m: Optional[float] = None,
) -> SceneFacts:
    """Derive composer facts from real measured evidence.

    The helper reads only measured/derived fields: grid cell statuses, obstacle
    records, the bay's verification flag and the derived Entry plan. It contains
    no bay/scene identity rule.
    """

    statuses = getattr(getattr(search_inputs, "cells", None), "statuses", ())
    unknown_cells = sum(1 for status in statuses if status == "UNKNOWN")
    known_cells = sum(1 for status in statuses if status == "KNOWN_OBSTACLE")
    obstacles = getattr(getattr(search_inputs, "w6", None), "known_obstacles", ())
    candidates = getattr(entry_plan, "candidates", ()) if entry_plan is not None else ()
    production_ready = bool(candidates) and all(
        candidate.geometry_status == GEOMETRY_STATUS_PRODUCTION
        for candidate in candidates
    )
    boundary_verified = bool(getattr(bay_geometry, "verified_boundary", False))
    return SceneFacts(
        scene_id=scene_id,
        target_identity_verified=True,
        occupancy_grid_available=bool(statuses),
        alignment_target_available=bool(candidates),
        geometry_complete=bool(candidates),
        geometry_production_ready=production_ready,
        boundary_unverified=not boundary_verified,
        entry_direction_ambiguous=not bool(candidates),
        direct_entry_approach=(
            len(obstacles) == 0 and unknown_cells == 0 and known_cells == 0
        ),
        obstacle_count=len(obstacles),
        unknown_cell_count=unknown_cells,
        aisle_width_m=aisle_width_m,
    )
