"""Skill contracts for the *live* production parking chain.

CAP-13-01-01 registered the offline, pure-planning capabilities. This module
registers the contracts of the capabilities that only exist inside a live
CARLA + Agent-Kernel session: task understanding, scene binding with capture,
approach endpoint planning, and the four Kernel-authorized motion stages
(approach / alignment / entry / refinement) plus the live target verification,
final verification and completion gate.

Design rules:

* Nothing here imports CARLA, a driver script or the Kernel transport. The
  contracts are ``DECLARED`` until a session attaches a real executor with
  :func:`attach_stage_executors`, which turns them into ``DELEGATED`` skills.
  A declared skill can never be executed, and a motion skill can only be
  delegated through a :class:`~vln.skills.kernel_dispatch.KernelMotionDelegate`.
* Measured target geometry is looked up by the *bound* target identity through
  :data:`MEASURED_TARGET_GEOMETRY`. Today that table has exactly one entry
  (``bay03``/``park_slot``, the only bay with production-ready measured
  geometry). The lookup is data, not a branch in the composer, the runner or a
  contract; a target without measured geometry yields an explicit
  ``INFEASIBLE`` instead of a silently substituted bay.
"""

from __future__ import annotations

from typing import Any, Callable, Mapping, Optional

from vln.carla.alignment_scene import bay03_alignment_target, bay11_alignment_target
from vln.carla.parking_verdict import (
    BAY03_ID,
    BAY11_ID,
    BAY11_SLOT_NODE_ID,
    PARKING_SLOT_NODE_ID,
)

from .builtin import build_default_registry
from .contract import (
    FailureState,
    PortSpec,
    Requirement,
    SkillContract,
    SkillMode,
    SkillStatus,
    TerminalRole,
)
from .kernel_dispatch import KernelMotionDelegate
from .registry import SkillRegistry
from .scene_pipeline import (
    MeasuredTargetEvidence,
    RuntimeObservationEvidence,
    SceneEvidence,
    SceneGraphResult,
    SceneTargetBundle,
    compose_scene_graph,
    derive_scene_target_bundle,
    plan_scene_skill_graph,
    scene_evidence_from_slot_candidate,
    scene_facts_from_inventory,
)

__all__ = [
    "LIVE_CONTRACT_VERSION",
    "MEASURED_TARGET_GEOMETRY",
    "MeasuredTargetEvidence",
    "RuntimeObservationEvidence",
    "SceneEvidence",
    "SceneGraphResult",
    "SceneTargetBundle",
    "attach_stage_executors",
    "attach_simulation_stage_executors",
    "build_production_registry",
    "compose_scene_graph",
    "derive_scene_target_bundle",
    "plan_scene_skill_graph",
    "resolve_measured_alignment_target",
    "scene_evidence_from_slot_candidate",
    "scene_facts_from_inventory",
]

#: Live contracts carry a distinct version: their ports differ from the offline
#: contracts that share the same skill id.
LIVE_CONTRACT_VERSION = "1.1.0"

_SESSION_CONTEXT = "run.session_context"


def _port(name: str, port_type: str, *, required: bool = True) -> PortSpec:
    return PortSpec(name=name, type=port_type, required=required)


def _live_contract(
    *,
    skill_id: str,
    name: str,
    description: str,
    inputs: tuple[PortSpec, ...],
    outputs: tuple[PortSpec, ...],
    execution_mode: str,
    existing_stage: str,
    bindings: Mapping[str, Any],
    production_reference: str,
    failure_states: frozenset[str],
    required_capabilities: tuple[str, ...] = ("carla_session",),
    preconditions: tuple[Requirement, ...] = (),
    postconditions: tuple[Requirement, ...] = (),
    terminal_role: str = TerminalRole.NONE,
    kernel_capability: Optional[str] = None,
) -> SkillContract:
    # A motion contract cannot be DECLARED (it would have no dispatch contract),
    # so until a session attaches a KernelMotionDelegate it is UNAVAILABLE and
    # the validator refuses to execute it.
    status = (
        SkillStatus.UNAVAILABLE
        if execution_mode == SkillMode.MOTION
        else SkillStatus.DECLARED
    )
    return SkillContract(
        skill_id=skill_id,
        name=name,
        version=LIVE_CONTRACT_VERSION,
        description=description,
        input_schema=inputs,
        output_schema=outputs,
        preconditions=preconditions,
        postconditions=postconditions,
        failure_states=failure_states,
        required_capabilities=required_capabilities,
        execution_mode=execution_mode,
        implementation_reference=production_reference,
        status=status,
        existing_stage=existing_stage,
        terminal_role=terminal_role,
        kernel_capability=kernel_capability,
        metadata={
            "production_reference": production_reference,
            "requires_carla": True,
            "context_bindings": dict(bindings),
        },
    )


_PLANNING_STATES = frozenset(
    {
        FailureState.OK,
        FailureState.UNKNOWN,
        FailureState.INFEASIBLE,
        FailureState.NO_PATH,
        FailureState.SEARCH_LIMIT_REACHED,
        FailureState.BLOCKED,
        FailureState.SAFE_STOP,
        FailureState.INVALID_INPUT,
        FailureState.EXECUTION_FAILED,
    }
)
_MOTION_STATES = frozenset(
    {
        FailureState.OK,
        FailureState.UNKNOWN,
        FailureState.BLOCKED,
        FailureState.SAFE_STOP,
        FailureState.INVALID_INPUT,
        FailureState.EXECUTION_FAILED,
        FailureState.AWAITING_KERNEL_AUTHORIZATION,
    }
)
_VERIFY_STATES = frozenset(
    {
        FailureState.OK,
        FailureState.UNKNOWN,
        FailureState.BLOCKED,
        FailureState.SAFE_STOP,
        FailureState.INVALID_INPUT,
        FailureState.EXECUTION_FAILED,
    }
)


def _live_contracts() -> tuple[SkillContract, ...]:
    return (
        _live_contract(
            skill_id="vln.task.understanding",
            name="Task understanding",
            description=(
                "Understand the parking instruction in the live session with the "
                "existing goal-understanding stage."
            ),
            inputs=(
                _port("session_context", "object"),
                _port("instruction", "string"),
            ),
            outputs=(
                _port("task_understanding", "task_understanding"),
                _port("binding_instruction", "string"),
            ),
            execution_mode=SkillMode.COMPUTE,
            existing_stage="goal_understanding",
            bindings={
                "session_context": _SESSION_CONTEXT,
                "instruction": "task.instruction",
            },
            production_reference=(
                "scripts/carla_cap08c02_live_parking.py:_run_task_understanding"
            ),
            failure_states=_PLANNING_STATES,
        ),
        _live_contract(
            skill_id="vln.binding.scene",
            name="Live scene target binding",
            description=(
                "Capture the live scene and bind the instruction to a bay/slot "
                "with the existing binding + binding-recovery stages. Occupancy "
                "conflicts are preserved; unknown stays unknown."
            ),
            inputs=(
                _port("session_context", "object"),
                _port("binding_instruction", "string"),
            ),
            outputs=(
                _port("binding", "binding"),
                _port("binding_path", "string"),
                _port("binding_metadata", "object"),
            ),
            execution_mode=SkillMode.COMPUTE,
            existing_stage="target_binding",
            bindings={
                "session_context": _SESSION_CONTEXT,
                "binding_instruction": "@understand_task.binding_instruction",
            },
            production_reference=(
                "scripts/carla_cap08c02_live_parking.py:_run_binding"
            ),
            failure_states=_PLANNING_STATES,
            postconditions=(Requirement("scene_observation"),),
        ),
        _live_contract(
            skill_id="vln.approach.endpoint_plan",
            name="Approach endpoint planning",
            description=(
                "Select an Entry-feasible approach endpoint for the bound target "
                "with the existing approach feasibility planner."
            ),
            inputs=(
                _port("session_context", "object"),
                _port("binding", "binding"),
                _port("task_id", "string"),
                # The selected AB-02 joint candidate. When present the planner-
                # fixed staging pose and evaluated connector are used verbatim;
                # ranking a fresh endpoint would silently replace the plan.
                _port("joint_candidate", "object", required=False),
            ),
            outputs=(
                _port("approach_plan", "approach_plan"),
                _port("endpoint_plan_path", "string"),
                _port("joint_execution_plan_path", "string", required=False),
                _port("joint_execution_plan", "object", required=False),
            ),
            execution_mode=SkillMode.COMPUTE,
            existing_stage="approach_planning",
            bindings={
                "session_context": _SESSION_CONTEXT,
                "binding": "@bind_target.binding",
                "task_id": "task.task_id",
                "joint_candidate": "scene.joint_candidate",
            },
            production_reference=(
                "vln.carla.approach_feasibility:plan_approach_endpoint"
            ),
            failure_states=_PLANNING_STATES,
        ),
        _live_contract(
            skill_id="vln.motion.approach",
            name="Approach motion",
            description=(
                "Drive to the selected approach endpoint. Every motion segment is "
                "authorized by Agent-Kernel parking.move with a single-use permit."
            ),
            inputs=(
                _port("session_context", "object"),
                _port("endpoint_plan_path", "string"),
                _port("binding_path", "string"),
                _port("scenario", "object"),
                _port("instruction", "string"),
                _port("joint_execution_plan_path", "string", required=False),
            ),
            outputs=(
                _port("motion_result", "object"),
                _port("approach_result", "object"),
                _port("approach_result_path", "string"),
            ),
            execution_mode=SkillMode.MOTION,
            existing_stage="approach",
            bindings={
                "session_context": _SESSION_CONTEXT,
                "endpoint_plan_path": "@plan_approach.endpoint_plan_path",
                "binding_path": "@bind_target.binding_path",
                "scenario": "scene.scenario",
                "instruction": "task.instruction",
                "joint_execution_plan_path": (
                    "@plan_approach.joint_execution_plan_path"
                ),
            },
            production_reference="scripts/carla_vln_navigate.py:_execute_segment_via_kernel",
            failure_states=_MOTION_STATES,
            required_capabilities=("carla_session", "vehicle_stopped"),
            preconditions=(Requirement("vehicle_stopped"),),
            kernel_capability="parking.move",
        ),
        _live_contract(
            skill_id="vln.motion.reposition",
            name="Reposition motion",
            description=(
                "Move from the current Alignment pose to a scene-derived Entry "
                "staging pose with a bounded forward/reverse maneuver (cusps "
                "included). Every phase is authorized by Agent-Kernel "
                "parking.move with its own single-use permit."
            ),
            inputs=(
                _port("session_context", "object"),
                _port("staging_pose", "object"),
                _port("binding_path", "string"),
                _port("entry_route_length_m", "number", required=False),
                _port("reposition_plan", "object", required=False),
            ),
            outputs=(
                _port("motion_result", "object"),
                _port("reposition_result", "object"),
                _port("reposition_result_path", "string"),
                _port("staging_target", "object"),
            ),
            execution_mode=SkillMode.MOTION,
            existing_stage="reposition",
            bindings={
                "session_context": _SESSION_CONTEXT,
                "staging_pose": "scene.staging_pose",
                "binding_path": "@bind_target.binding_path",
            },
            production_reference=(
                "vln.carla.reposition_maneuvers:plan_reposition + "
                "Agent-Kernel parking.move"
            ),
            failure_states=_MOTION_STATES,
            required_capabilities=("carla_session", "vehicle_stopped"),
            preconditions=(Requirement("vehicle_stopped"),),
            kernel_capability="parking.move",
        ),
        _live_contract(
            skill_id="vln.motion.reverse",
            name="Reverse motion",
            description=(
                "Execute a validated reverse/multi-gear segment. The contract is "
                "UNAVAILABLE until a live session attaches a KernelMotionDelegate "
                "whose parking.move handler can execute and confirm reverse "
                "primitives with real feedback."
            ),
            inputs=(
                _port("session_context", "object"),
                _port("reverse_plan", "object"),
                _port("binding_path", "string"),
                _port("joint_execution_plan_path", "string", required=False),
            ),
            outputs=(
                _port("motion_result", "object"),
                _port("reverse_result", "object"),
                _port("reverse_result_path", "string"),
            ),
            execution_mode=SkillMode.MOTION,
            existing_stage="reverse",
            bindings={
                "session_context": _SESSION_CONTEXT,
                "reverse_plan": "scene.reverse_plan",
                "binding_path": "@bind_target.binding_path",
                "joint_execution_plan_path": (
                    "@plan_approach.joint_execution_plan_path"
                ),
            },
            production_reference=(
                "vln.carla.reverse_motion:validate_reverse_route + "
                "Agent-Kernel parking.move dispatch"
            ),
            failure_states=_MOTION_STATES,
            required_capabilities=("carla_session", "vehicle_stopped"),
            preconditions=(Requirement("vehicle_stopped"),),
            kernel_capability="parking.move",
        ),
        _live_contract(
            skill_id="vln.verification.live_target",
            name="Live target verification",
            description=(
                "Two-view close-range target verification with the existing "
                "production rules, including binding recovery captures."
            ),
            inputs=(
                _port("session_context", "object"),
                _port("binding", "binding"),
                _port("approach_result", "object"),
            ),
            outputs=(
                _port("verification", "target_verification"),
                _port("verification_path", "string"),
                _port("entry_authorization", "object"),
                _port("entry_authorization_path", "string"),
            ),
            execution_mode=SkillMode.VERIFY,
            existing_stage="target_verification",
            bindings={
                "session_context": _SESSION_CONTEXT,
                "binding": "@bind_target.binding",
                "approach_result": "@execute_approach.approach_result",
            },
            production_reference=(
                "scripts/carla_cap08c01_session_parking.py:_run_verification_attempts"
            ),
            failure_states=_VERIFY_STATES,
        ),
        _live_contract(
            skill_id="vln.motion.alignment",
            name="Alignment motion",
            description=(
                "Align the vehicle at the staging pose. Every round is authorized "
                "by Agent-Kernel parking.move with a single-use permit."
            ),
            inputs=(
                _port("session_context", "object"),
                _port("binding_path", "string"),
                _port("approach_result_path", "string"),
                _port("verification_path", "string"),
                _port("entry_authorization_path", "string"),
                # Terminal kind/margin of the evaluated joint connector. The
                # live Alignment must use the planner's LINE/ARC margin, not a
                # default chosen after the vehicle has already moved.
                _port("joint_execution_plan", "object", required=False),
            ),
            outputs=(
                _port("motion_result", "object"),
                _port("alignment_result", "object"),
                _port("alignment_result_path", "string"),
                _port("alignment_authorization_path", "string"),
            ),
            execution_mode=SkillMode.MOTION,
            existing_stage="alignment",
            bindings={
                "session_context": _SESSION_CONTEXT,
                "binding_path": "@bind_target.binding_path",
                "approach_result_path": "@execute_approach.approach_result_path",
                "verification_path": "@verify_target_occupancy.verification_path",
                "entry_authorization_path": (
                    "@verify_target_occupancy.entry_authorization_path"
                ),
                "joint_execution_plan": "@plan_approach.joint_execution_plan",
            },
            production_reference="scripts/carla_cap07b03_align.py:_run_round_via_kernel",
            failure_states=_MOTION_STATES,
            required_capabilities=("carla_session", "vehicle_stopped"),
            preconditions=(Requirement("vehicle_stopped"),),
            kernel_capability="parking.move",
        ),
        _live_contract(
            skill_id="vln.verification.alignment",
            name="Alignment verification",
            description=(
                "Read the production Alignment decision/authorization produced by "
                "the Alignment stage and map it onto the skill vocabulary."
            ),
            inputs=(
                _port("session_context", "object"),
                _port("alignment_result", "object"),
            ),
            outputs=(_port("verification", "verification"),),
            execution_mode=SkillMode.VERIFY,
            existing_stage="alignment_verification",
            bindings={
                "session_context": _SESSION_CONTEXT,
                "alignment_result": "@align_vehicle.alignment_result",
            },
            production_reference="vln.parking.alignment:verify_alignment",
            failure_states=_VERIFY_STATES,
        ),
        _live_contract(
            skill_id="vln.motion.entry",
            name="Entry motion",
            description=(
                "Drive the audited Entry route into the bay. Every segment is "
                "authorized by Agent-Kernel parking.move with a single-use permit."
            ),
            inputs=(
                _port("session_context", "object"),
                _port("alignment_result_path", "string"),
                _port("alignment_authorization_path", "string"),
                _port("binding_path", "string"),
                _port("entry_candidate_binding", "object", required=False),
            ),
            outputs=(
                _port("motion_result", "object"),
                _port("entry_result", "object"),
                _port("entry_result_path", "string"),
                _port("after_entry_bundle", "object"),
            ),
            execution_mode=SkillMode.MOTION,
            existing_stage="entry",
            bindings={
                "session_context": _SESSION_CONTEXT,
                "alignment_result_path": "@align_vehicle.alignment_result_path",
                "alignment_authorization_path": (
                    "@align_vehicle.alignment_authorization_path"
                ),
                "binding_path": "@bind_target.binding_path",
            },
            production_reference="scripts/carla_cap07b04_entry.py:_run_segment_via_kernel",
            failure_states=_MOTION_STATES,
            required_capabilities=("carla_session", "vehicle_stopped"),
            preconditions=(Requirement("vehicle_stopped"),),
            kernel_capability="parking.move",
        ),
        _live_contract(
            skill_id="vln.verification.entry",
            name="Entry verification",
            description=(
                "Read the production Entry verification produced by the Entry "
                "stage and map it onto the skill vocabulary."
            ),
            inputs=(
                _port("session_context", "object"),
                _port("entry_result", "object"),
            ),
            outputs=(_port("verification", "verification"),),
            execution_mode=SkillMode.VERIFY,
            existing_stage="entry_verification",
            bindings={
                "session_context": _SESSION_CONTEXT,
                "entry_result": "@enter_bay.entry_result",
            },
            production_reference="vln.parking.entry:verify_entry",
            failure_states=_VERIFY_STATES,
        ),
        _live_contract(
            skill_id="vln.motion.refinement",
            name="Pose refinement motion",
            description=(
                "Bounded final pose refinement. Each phase is authorized by "
                "Agent-Kernel parking.move with a single-use permit."
            ),
            inputs=(
                _port("session_context", "object"),
                _port("after_entry_bundle", "object"),
            ),
            outputs=(
                _port("motion_result", "object"),
                _port("refinement_result", "object"),
            ),
            execution_mode=SkillMode.MOTION,
            existing_stage="refinement",
            bindings={
                "session_context": _SESSION_CONTEXT,
                "after_entry_bundle": "@enter_bay.after_entry_bundle",
            },
            production_reference="scripts/carla_cap07b05_refine.py:_run_phase",
            failure_states=_MOTION_STATES,
            required_capabilities=("carla_session", "vehicle_stopped"),
            preconditions=(Requirement("vehicle_stopped"),),
            kernel_capability="parking.move",
        ),
        _live_contract(
            skill_id="vln.verification.final",
            name="Final parking verification",
            description=(
                "Run the existing independent FinalParkingVerifier on the real "
                "CARLA state. It can never set parking_completed."
            ),
            inputs=(
                _port("session_context", "object"),
                _port("after_entry_bundle", "object"),
                _port("refinement_result", "object", required=False),
            ),
            outputs=(_port("final_verification", "final_verification"),),
            execution_mode=SkillMode.VERIFY,
            existing_stage="final_verification",
            bindings={
                "session_context": _SESSION_CONTEXT,
                "after_entry_bundle": "@enter_bay.after_entry_bundle",
                "refinement_result": "@refine_pose.refinement_result",
            },
            production_reference=(
                "scripts/carla_cap07b06_final_verify.py:_run_final_verification"
            ),
            failure_states=_VERIFY_STATES,
            terminal_role=TerminalRole.VERIFICATION,
        ),
        _live_contract(
            skill_id="vln.verification.completion_gate",
            name="Parking completion gate",
            description=(
                "Surface the decision of the existing ParkingCompletionGate, the "
                "only component allowed to issue PARKING_COMPLETED."
            ),
            inputs=(
                _port("session_context", "object"),
                _port("final_verification", "final_verification"),
            ),
            outputs=(
                _port("decision", "string"),
                _port("parking_completed", "boolean"),
            ),
            execution_mode=SkillMode.VERIFY,
            existing_stage="completion_gate",
            bindings={
                "session_context": _SESSION_CONTEXT,
                "final_verification": "@verify_final.final_verification",
            },
            production_reference="vln.parking.completion:ParkingCompletionGate.submit",
            failure_states=_VERIFY_STATES,
            required_capabilities=("carla_session", "completion_authority"),
            postconditions=(Requirement("parking_completed"),),
            terminal_role=TerminalRole.COMPLETION_GATE,
        ),
    )


def build_production_registry() -> SkillRegistry:
    """Default registry plus the live-session contracts.

    Live contracts that share a skill id with an offline contract replace it at
    ``LIVE_CONTRACT_VERSION``; the offline contracts stay untouched in
    :func:`vln.skills.builtin.build_default_registry`.
    """

    registry = build_default_registry()
    for contract in _live_contracts():
        registry.register(contract, replace=True)
    return registry


def attach_stage_executors(
    registry: SkillRegistry,
    executors: Mapping[str, Callable[[Mapping[str, Any]], Mapping[str, Any]]],
) -> tuple[str, ...]:
    """Attach real session executors, turning DECLARED skills into DELEGATED.

    Motion skills may only receive a
    :class:`~vln.skills.kernel_dispatch.KernelMotionDelegate`; anything else is
    refused so that no direct vehicle-control callable can enter the graph.
    """

    attached: list[str] = []
    for skill_id, executor in executors.items():
        contract = registry.get(skill_id)
        if contract.execution_mode == SkillMode.MOTION and not isinstance(
            executor, KernelMotionDelegate
        ):
            raise TypeError(
                f"motion skill {skill_id!r} may only be executed by a "
                "KernelMotionDelegate bound to the existing Agent-Kernel session"
            )
        if not callable(executor):
            raise TypeError(f"executor for {skill_id!r} must be callable")
        registry.register(
            SkillContract(
                skill_id=contract.skill_id,
                name=contract.name,
                version=contract.version,
                description=contract.description,
                input_schema=contract.input_schema,
                output_schema=contract.output_schema,
                preconditions=contract.preconditions,
                postconditions=contract.postconditions,
                failure_states=contract.failure_states,
                required_capabilities=contract.required_capabilities,
                execution_mode=contract.execution_mode,
                implementation_reference=contract.implementation_reference,
                implementation=executor,
                status=SkillStatus.DELEGATED,
                existing_stage=contract.existing_stage,
                terminal_role=contract.terminal_role,
                kernel_capability=contract.kernel_capability,
                metadata=dict(contract.metadata),
            ),
            replace=True,
        )
        attached.append(skill_id)
    return tuple(sorted(attached))


def attach_simulation_stage_executors(
    registry: SkillRegistry,
    executors: Mapping[str, Callable[[Mapping[str, Any]], Mapping[str, Any]]],
) -> tuple[str, ...]:
    """Attach real session executors for an explicit simulation development run.

    This mirrors :func:`attach_stage_executors` but accepts an explicit
    :class:`~vln.simulation_motion.SimulationMotionDelegate` for motion skills.
    A plain callable, a Kernel delegate or any other object is still refused,
    so simulation motion can only enter through the explicit simulation
    boundary.
    """

    from vln.simulation_motion import SimulationMotionDelegate

    attached: list[str] = []
    for skill_id, executor in executors.items():
        contract = registry.get(skill_id)
        if contract.execution_mode == SkillMode.MOTION and not isinstance(
            executor, SimulationMotionDelegate
        ):
            raise TypeError(
                f"simulation motion skill {skill_id!r} may only be executed by "
                "an explicit SimulationMotionDelegate"
            )
        if not callable(executor):
            raise TypeError(f"executor for {skill_id!r} must be callable")
        registry.register(
            SkillContract(
                skill_id=contract.skill_id,
                name=contract.name,
                version=contract.version,
                description=contract.description,
                input_schema=contract.input_schema,
                output_schema=contract.output_schema,
                preconditions=contract.preconditions,
                postconditions=contract.postconditions,
                failure_states=contract.failure_states,
                required_capabilities=contract.required_capabilities,
                execution_mode=contract.execution_mode,
                implementation_reference=contract.implementation_reference,
                implementation=executor,
                status=SkillStatus.DELEGATED,
                existing_stage=contract.existing_stage,
                terminal_role=contract.terminal_role,
                kernel_capability=getattr(
                    executor, "kernel_capability", contract.kernel_capability
                ),
                metadata={
                    **dict(contract.metadata),
                    "simulation_development": True,
                    "production_evidence_allowed": False,
                },
            ),
            replace=True,
        )
        attached.append(skill_id)
    return tuple(sorted(attached))


#: Measured, production-ready AlignmentTarget providers keyed by the *bound*
#: target identity. Only bays with real measured geometry belong here; a target
#: that is absent is reported as infeasible instead of being substituted.
MEASURED_TARGET_GEOMETRY: Mapping[tuple[str, str], Callable[..., Any]] = {
    (BAY03_ID, PARKING_SLOT_NODE_ID): bay03_alignment_target,
    (BAY11_ID, BAY11_SLOT_NODE_ID): bay11_alignment_target,
}


def resolve_measured_alignment_target(
    bay_id: str,
    slot_node_id: str,
    *,
    task_id: str,
    obstacle_points: tuple[tuple[float, float], ...] = (),
) -> Optional[Any]:
    """Return the measured AlignmentTarget for a bound target, or ``None``."""

    provider = MEASURED_TARGET_GEOMETRY.get((str(bay_id), str(slot_node_id)))
    if provider is None:
        return None
    return provider(task_id=task_id, obstacle_points=tuple(obstacle_points))
