"""CAP-15-DEMO-01-03: bind the live CARLA driver to ``run_live_pipeline``.

The live driver already owns the CARLA world, the ego vehicle, the Agent-Kernel
session and the production stage executors. This module is the *only* extra
adapter between that environment and :func:`vln.skills.live_pipeline.run_live_pipeline`:

* it performs the live front half (binding + approach endpoint planning through
  the caller-supplied production executors) inside ``plan_scene``;
* it hands the resulting production ``plan_approach`` / ``bind_target``
  artifacts to the requirement context as upstream evidence;
* it forwards the caller's real ``after_approach`` verification, final
  verification and completion gate unchanged.

It owns no CARLA import, no controller, no session, no planner and no
completion authority. A missing plan, a refused binding or a refused approach
plan is reported as a blocked scene plan, so ``run_live_pipeline`` stops before
any motion authorization.
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace
from typing import Any, Callable, Mapping, Optional

from vln.carla.scene_derived_planning import (
    STATUS_BLOCKED,
    STATUS_PRODUCTION_EXECUTABLE,
    SceneDerivedParkingPlan,
)

from .live_pipeline import (
    EventSink,
    LivePipelineResult,
    LiveScenePlan,
    run_live_pipeline,
)
from .kernel_dispatch import KernelSessionLink
from .registry import SkillRegistry
from .requirement_extraction import PlannerRequirementEvidence

__all__ = [
    "LiveDriverAdapters",
    "LiveDriverResult",
    "LiveDriverScene",
    "run_live_driver",
]


@dataclass(frozen=True)
class LiveDriverScene:
    """The live scene half, already produced from CARLA observation.

    ``plan`` must be the real production scene-derived plan; ``joint_candidate``
    is the selected joint candidate record the approach planner consumes
    verbatim. The driver never re-ranks or substitutes it here.
    """

    plan: SceneDerivedParkingPlan
    session_context: Mapping[str, Any]
    scenario: Any
    facts: Mapping[str, str]
    observation_revision: int
    scene_id: str
    observation: Mapping[str, Any] = field(default_factory=dict)
    grounding: Mapping[str, Any] = field(default_factory=dict)
    joint_candidate: Optional[Mapping[str, Any]] = None
    reobserve_request: Optional[Mapping[str, Any]] = None
    planner_evidence: Optional[PlannerRequirementEvidence] = None
    #: Optional execution-time revision source. The live front half performs
    #: binding/approach writes, which advance the Kernel context revision; the
    #: requirement evidence must carry the revision that is fresh *after* those
    #: writes, not the one captured before the driver started.
    observation_revision_source: Optional[Callable[[], int]] = None

    def __post_init__(self) -> None:
        if not isinstance(self.plan, SceneDerivedParkingPlan):
            raise TypeError("plan must be a SceneDerivedParkingPlan")
        if not isinstance(self.session_context, Mapping):
            raise TypeError("session_context must be a mapping")
        if not isinstance(self.facts, Mapping):
            raise TypeError("facts must be a mapping")
        if type(self.observation_revision) is not int:
            raise ValueError("observation_revision must be an int")
        if type(self.scene_id) is not str or not self.scene_id.strip():
            raise ValueError("scene_id must be a non-blank string")
        if self.observation_revision_source is not None and not callable(
            self.observation_revision_source
        ):
            raise TypeError("observation_revision_source must be callable")


@dataclass(frozen=True)
class LiveDriverAdapters:
    """Production callables the live driver injects into the pipeline."""

    understand_task: Callable[[str], Mapping[str, Any]]
    bind_target: Callable[[Mapping[str, Any]], Mapping[str, Any]]
    plan_approach: Callable[
        [Mapping[str, Any], Optional[Mapping[str, Any]]], Mapping[str, Any]
    ]
    after_approach: Callable[[Any], Mapping[str, Any]]
    final_verify: Callable[[Mapping[str, Mapping[str, Any]]], Mapping[str, Any]]
    completion_gate: Callable[[Any], Mapping[str, Any]]
    scene: LiveDriverScene
    task_id: str
    events: Optional[EventSink] = None
    require_refinement: bool = True
    max_rounds: Optional[int] = None

    def __post_init__(self) -> None:
        for name in (
            "understand_task",
            "bind_target",
            "plan_approach",
            "after_approach",
            "final_verify",
            "completion_gate",
        ):
            if not callable(getattr(self, name)):
                raise TypeError(f"{name} must be callable")
        if type(self.task_id) is not str or not self.task_id.strip():
            raise ValueError("task_id must be a non-blank string")


@dataclass(frozen=True)
class LiveDriverResult:
    """The pipeline result plus the live-half evidence it consumed."""

    pipeline: LivePipelineResult
    evidence: Mapping[str, Any] = field(default_factory=dict)


def _blocked_plan(plan: SceneDerivedParkingPlan, reason: str) -> SceneDerivedParkingPlan:
    reasons = tuple(dict.fromkeys((reason, *plan.reasons)))
    return replace(plan, status=STATUS_BLOCKED, reasons=reasons)


def run_live_driver(
    instruction: str,
    *,
    adapters: LiveDriverAdapters,
    registry: SkillRegistry,
    link: KernelSessionLink,
    runner: Any,
) -> LiveDriverResult:
    """Run one live instruction through the production pipeline.

    ``adapters`` is the CARLA-bound half; this function never touches CARLA.
    The returned evidence names every live-half artifact (binding, approach
    plan, blocked reason) that the caller archives in the Episode.
    """

    if not isinstance(adapters, LiveDriverAdapters):
        raise TypeError("adapters must be LiveDriverAdapters")
    if not isinstance(registry, SkillRegistry):
        raise TypeError("registry must be a SkillRegistry")
    if not isinstance(link, KernelSessionLink):
        raise TypeError("link must be a KernelSessionLink")

    scene = adapters.scene
    evidence: dict[str, Any] = {
        "schema": "vln.skill.live_driver.v1",
        "scene_id": scene.scene_id,
        "observation_revision": scene.observation_revision,
        "plan_status": scene.plan.status,
        "plan": scene.plan.to_metadata(),
        "binding": None,
        "approach_plan": None,
        "blocked_reason": None,
    }

    def _scene(
        plan: SceneDerivedParkingPlan,
        upstream: Mapping[str, Mapping[str, Any]],
    ) -> LiveScenePlan:
        revision = scene.observation_revision
        if scene.observation_revision_source is not None:
            revision = scene.observation_revision_source()
            if type(revision) is not int:
                raise ValueError(
                    "observation_revision_source must return an int"
                )
            evidence["pipeline_observation_revision"] = revision
        return LiveScenePlan(
            instruction=instruction,
            scenario=scene.scenario,
            plan=plan,
            session_context=scene.session_context,
            facts=scene.facts,
            observation_revision=revision,
            scene_id=scene.scene_id,
            upstream=upstream,
            planner_evidence=scene.planner_evidence,
            reobserve_request=scene.reobserve_request,
            observation=scene.observation,
            grounding=scene.grounding,
        )

    def plan_scene(
        _instruction: str, understanding: Mapping[str, Any]
    ) -> LiveScenePlan:
        # A plan that is not production-executable is already refused by
        # run_live_pipeline before dispatch; do not spend a binding/planning
        # cycle on it.
        if scene.plan.status != STATUS_PRODUCTION_EXECUTABLE:
            return _scene(scene.plan, {})

        try:
            binding = adapters.bind_target(dict(understanding))
        except Exception as error:  # noqa: BLE001 - fail closed, record cause
            reason = f"TARGET_BINDING_ERROR:{type(error).__name__}:{error}"
            evidence["blocked_reason"] = reason
            return _scene(_blocked_plan(scene.plan, reason), {})
        evidence["binding"] = dict(binding)
        if binding.get("outcome") != "OK":
            reason = "TARGET_BINDING_" + str(binding.get("outcome") or "REFUSED")
            evidence["blocked_reason"] = reason
            return _scene(_blocked_plan(scene.plan, reason), {})

        try:
            approach = adapters.plan_approach(binding, scene.joint_candidate)
        except Exception as error:  # noqa: BLE001
            reason = f"APPROACH_PLANNING_ERROR:{type(error).__name__}:{error}"
            evidence["blocked_reason"] = reason
            return _scene(_blocked_plan(scene.plan, reason), {})
        evidence["approach_plan"] = dict(approach)
        if approach.get("outcome") != "OK":
            reason = "APPROACH_PLANNING_" + str(
                approach.get("outcome") or "REFUSED"
            )
            evidence["blocked_reason"] = reason
            return _scene(_blocked_plan(scene.plan, reason), {})

        plan_ports = {
            name: approach.get(name)
            for name in (
                "endpoint_plan_path",
                "joint_execution_plan_path",
                "joint_execution_plan",
            )
            if approach.get(name) is not None
        }
        binding_ports = {
            name: binding.get(name)
            for name in ("binding_path",)
            if binding.get(name) is not None
        }
        upstream: dict[str, dict[str, Any]] = {}
        if plan_ports:
            upstream["plan_approach"] = plan_ports
        if binding_ports:
            upstream["bind_target"] = binding_ports
        evidence["upstream"] = {key: dict(value) for key, value in upstream.items()}
        return _scene(scene.plan, upstream)

    result = run_live_pipeline(
        instruction,
        understand_task=adapters.understand_task,
        plan_scene=plan_scene,
        registry=registry,
        link=link,
        runner=runner,
        after_approach=adapters.after_approach,
        final_verify=adapters.final_verify,
        completion_gate=adapters.completion_gate,
        events=adapters.events,
        task_id=adapters.task_id,
        require_refinement=adapters.require_refinement,
        max_rounds=adapters.max_rounds,
    )
    evidence["pipeline_status"] = result.status
    evidence["parking_completed"] = result.parking_completed
    return LiveDriverResult(pipeline=result, evidence=evidence)