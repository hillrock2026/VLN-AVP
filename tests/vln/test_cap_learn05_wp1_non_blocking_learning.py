"""CAP-LEARN-05-WP1: the learning side-path never blocks parking execution.

Every test drives the REAL production surfaces on the execution/learning
boundary:

* ``vln.memory.experience_retrieval.retrieve_parking_experiences`` /
  ``vln.memory.experience_context.retrieve_and_inject_experience`` — the only
  synchronous learning-adjacent call the live CLI makes (opt-in
  ``--memory-enabled``);
* ``vln.learning.trajectory_skills.library.LearnedSkillLibrary`` — learned
  skill lifecycle permissions;
* ``vln.skills.builtin.build_default_registry`` +
  ``vln.learning.trajectory_skills.retrieval.retrieve``-style state filtering
  via ``LearnedSkillLibrary.bind_into``;
* ``vln.carla.experience_preference`` — the planner-side soft preference;
* ``vln.skills.task_continuation`` — task failure taxonomy and the completion
  gate mapping;
* ``vln.experiment.runner.ExperimentRunner`` — episode archiving.

No threshold, gate or authority is widened anywhere in this module.
"""

from __future__ import annotations

import copy
import json
import stat
import sys
from dataclasses import replace
from pathlib import Path

import pytest

from vln.carla.experience_preference import (
    apply_experience_preference,
    build_experience_preference,
)
from vln.learning.trajectory_skills.library import (
    LearnedSkillLibrary,
    TransitionError,
)
from vln.memory import (
    AgentKernelMemoryClient,
    ExperienceMemoryIds,
    MemoryHostError,
    MemoryObjectNotFound,
    ParkingSceneQuery,
    SceneContext,
    StoredExperience,
    StoredExperienceDescriptor,
    StoredExperienceIndex,
    build_parking_experience,
    experience_memory_ids,
    retrieve_parking_experiences,
)
from vln.memory.experience_context import retrieve_and_inject_experience
from vln.skills.builtin import build_default_registry
from vln.skills.task_continuation import (
    StageFailureClass,
    TaskContinuationController,
    TaskContinuationState,
    TaskRecoveryBudget,
    classify_stage_failure,
    extract_safety_facts,
)

FIXTURE = Path(__file__).parents[1] / "fixtures" / "vln-avp-cap-08c-02-experience.json"


def _real_experience():
    result = copy.deepcopy(json.loads(FIXTURE.read_text(encoding="utf-8")))
    return build_parking_experience(result, result_path=str(FIXTURE))


def _scene() -> SceneContext:
    return SceneContext(
        map_name="Carla/Maps/UndergroundCarPark",
        parking_type=None,
        target_type="parking_bay",
        obstacle_condition={
            "parked_obstacle_actor_id": 805,
            "static_obstacle_point_count": 29,
            "recovery_used": False,
            "collision_event_count": 0,
            "collision_evidence_gap": False,
        },
        environment_features={
            "bay_id": "bay03",
            "slot_node_id": "park_slot",
            "approach_node_id": "park_entry",
        },
    )


def _query() -> ParkingSceneQuery:
    return ParkingSceneQuery.from_scene_context(_scene())


class _FakeClient:
    """Protocol-faithful stand-in for AgentKernelMemoryClient storage calls."""

    available = True

    def __init__(self, entries, *, db_path=None, unavailable=False):
        self.entries = entries
        self.db_path = db_path or Path(__file__)
        self.available = not unavailable

    def list_stored_experiences(self):
        descriptors = []
        for experience in self.entries:
            if isinstance(experience, Exception):
                continue
            ids = experience_memory_ids(experience.experience_id)
            descriptors.append(
                StoredExperienceDescriptor(
                    experience_id=experience.experience_id,
                    entry_id=ids.entry_id,
                    domain_id=ids.domain_id,
                    object_id=ids.object_id,
                    metadata=experience.to_memory_metadata(),
                )
            )
        return StoredExperienceIndex(
            descriptors=tuple(descriptors),
            skipped_count=0,
            ignored=(),
            raw={"ok": True},
        )

    def retrieve_experience(self, ids, *, expected_experience_id=None):
        for experience in self.entries:
            if isinstance(experience, Exception):
                continue
            if experience.experience_id != expected_experience_id:
                continue
            memory_ids = experience_memory_ids(experience.experience_id)
            if memory_ids.object_id != ids.object_id:
                continue
            return StoredExperience(
                experience=experience,
                content=experience.canonical_json(),
                metadata=experience.to_memory_metadata(),
                entry_metadata=experience.to_memory_metadata(),
                entry_id=ids.entry_id,
                object_id=ids.object_id,
                domain_id=ids.domain_id,
                pid=1,
                raw={"ok": True},
            )
        raise MemoryObjectNotFound("missing")


class _TimeoutClient(_FakeClient):
    def list_stored_experiences(self):
        raise MemoryHostError(
            "memory host invocation failed: TimeoutExpired()"
        )


class _CrashClient(_FakeClient):
    def list_stored_experiences(self):
        raise MemoryHostError("memory host produced no response (rc=1)")


class _RaisingHost:
    """Kernel host stand-in whose transport raises."""

    def send(self, request):  # pragma: no cover - only raising matters
        raise RuntimeError("host transport broken")


# ---------------------------------------------------------------------------
# T1 — the learning/memory side-path running normally leaves the execution
#      behaviour unchanged and records its products.


def test_t1_healthy_memory_records_products_and_planner_order_unchanged():
    experience = _real_experience()
    retrieval = retrieve_parking_experiences(
        _query(), client=_FakeClient([experience])
    )
    assert retrieval.status == "matched"
    assert [m.experience.experience_id for m in retrieval.matches] == [
        experience.experience_id
    ]
    # Planner side: an empty applicability set produces an inactive
    # preference, and the planner's baseline order is returned unchanged.
    preference = build_experience_preference(())
    assert preference.active is False
    candidates = [type("C", (), {"pose": (float(i), 0.0, 0.0)})() for i in range(3)]
    reordered, audit = apply_experience_preference(candidates, preference)
    assert list(reordered) == candidates
    assert audit["applied"] is False


# ---------------------------------------------------------------------------
# T2 — a learning/memory timeout degrades to a status; the caller never
#      waits on or raises from the learning result.


def test_t2_memory_timeout_degrades_without_raising():
    retrieval = retrieve_parking_experiences(_query(), client=_TimeoutClient([]))
    assert retrieval.status == "memory_unavailable"
    assert retrieval.matches == ()
    assert "TimeoutExpired" in retrieval.diagnostics["reason"]
    # The full prepare call also stays non-raising and reports the error
    # instead of blocking the caller's planning flow.
    combined_retrieval, injection = retrieve_and_inject_experience(
        _RaisingHost(),
        "session-learn05",
        _query(),
        memory_client=_TimeoutClient([]),
        create_session=False,
    )
    assert combined_retrieval.status == "memory_unavailable"
    assert injection.injected is False


# ---------------------------------------------------------------------------
# T3 — learning-side exceptions are isolated and recorded, never propagated
#      into the execution path.


def test_t3_memory_exception_is_isolated():
    unavailable = retrieve_parking_experiences(
        _query(), client=_FakeClient([], unavailable=True)
    )
    assert unavailable.status == "memory_unavailable"
    crashed = retrieve_parking_experiences(_query(), client=_CrashClient([]))
    assert crashed.status == "memory_unavailable"
    # The injection boundary catches a broken host transport (experience_
    # context wraps the host call in `except Exception`) and returns an
    # error result instead of raising.
    experience = _real_experience()
    _, injection = retrieve_and_inject_experience(
        _RaisingHost(),
        "session-learn05",
        _query(),
        memory_client=_FakeClient([experience]),
        create_session=False,
    )
    assert injection.injected is False
    assert injection.error is not None


# ---------------------------------------------------------------------------
# T4 — no PRODUCTION_READY skill: the planner path is unchanged and learning
#      states are never a task admission gate.


def _candidate_payload(skill_id="skill-learn05", version="v1"):
    return {
        "skill_id": skill_id,
        "version": version,
        "candidate_sha256": "a" * 64,
        "output_type": "entry_maneuver_profile",
        "source_episodes": ["episode-learn05"],
        "maneuver_spec": {},
    }


def test_t4_no_production_ready_skill_does_not_gate_planning(tmp_path):
    library = LearnedSkillLibrary.create(tmp_path / "library.json")
    library.add_candidate(_candidate_payload(), state="DISCOVERED")
    # bind_into only exposes ACCEPTED/PRODUCTION_READY skills; a DISCOVERED
    # candidate grants nothing and the builtin safe skills are untouched.
    base = build_default_registry()
    registry = library.bind_into(
        base, states=("ACCEPTED", "PRODUCTION_READY")
    )
    assert len(registry.query()) == len(base.query())
    assert not any(
        getattr(contract, "skill_id", "") == "skill-learn05"
        for contract in registry.query()
    )
    # The planner-side preference stays inactive without applicable
    # episodes, so the hard-feasibility planner order is exactly baseline.
    candidates = [type("C", (), {"pose": (float(i), 0.0, 0.0)})() for i in range(3)]
    reordered, audit = apply_experience_preference(
        candidates, build_experience_preference(())
    )
    assert list(reordered) == candidates
    assert audit["applied"] is False


# ---------------------------------------------------------------------------
# T5 — a failed skill validation keeps the candidate non-executable without
#      blocking anything else.


def test_t5_validation_failure_keeps_candidate_non_production(tmp_path):
    library = LearnedSkillLibrary.create(tmp_path / "library.json")
    entry = library.add_candidate(_candidate_payload(), state="DISCOVERED")
    key = entry["key"]
    # The legal lifecycle: DISCOVERED -> GENERATED -> VALIDATING -> ACCEPTED.
    library.transition(key, "GENERATED", reason="generated")
    library.transition(key, "VALIDATING", reason="validation scheduled")
    # ACCEPTED requires a passing validation report.
    with pytest.raises(TransitionError):
        library.transition(
            key,
            "ACCEPTED",
            reason="attempt with failing report",
            validation_report={"ok": False},
        )
    assert library.data["skills"][key]["state"] == "VALIDATING"
    passing = {
        "ok": True,
        "candidate_sha256": "a" * 64,
        "validation_sha256": "b" * 64,
        "validation_scope": "held_out",
        "held_out": ["scene-b"],
        "production_ready": False,
        "production_blockers": ["no authorization evidence"],
        "report": {"ok": True},
    }
    library.transition(key, "ACCEPTED", reason="validated", validation_report=passing)
    # PRODUCTION_READY without an authorization record is refused.
    with pytest.raises(TransitionError, match="authorization"):
        library.transition(key, "PRODUCTION_READY", reason="no evidence")
    assert library.data["skills"][key]["state"] == "ACCEPTED"


# ---------------------------------------------------------------------------
# T6 — a real HARD_STOP stays fatal; learning isolation cannot mask it.


def test_t6_hard_stop_stays_fatal():
    controller = TaskContinuationController()
    decision = controller.handle_stage_failure(
        "ENTRY",
        "entry verifier reported collision",
        stage_payloads=[{"collision_events": [{"event": "impact"}]}],
    )
    assert decision.task_state is TaskContinuationState.HARD_STOP
    assert decision.failure_class is StageFailureClass.HARD_SAFETY
    assert decision.defer is False
    assert decision.safety_facts["collision"] is True


# ---------------------------------------------------------------------------
# T7 — a Kernel authorization refusal stays fatal and is never retried.


def test_t7_kernel_denial_stays_fatal():
    controller = TaskContinuationController()
    decision = controller.handle_stage_failure(
        "APPROACH", "kernel refused", kernel_denied=True
    )
    assert decision.failure_class is StageFailureClass.AUTHORIZATION
    assert decision.task_state is TaskContinuationState.HARD_STOP
    assert decision.defer is False
    # The structured fact alone is enough (no keyword needed).
    facts = extract_safety_facts({"authorized": False})
    assert facts["kernel_denied"] is True


# ---------------------------------------------------------------------------
# T8 — episode archive failure is diagnosed but never aborts the campaign.


def _write_json(path: Path, payload) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )


class _NullInvoker:
    def __init__(self):
        self.calls = 0

    def invoke(self, request):
        self.calls += 1
        from vln.experiment.runner import InvocationOutcome

        return InvocationOutcome(exit_code=0)


def _experiment_config(tmp_path: Path, repeat: int = 1):
    from vln.experiment.config import REPO_ROOT, ExperimentConfig

    scenario = tmp_path / "scenario.json"
    _write_json(
        scenario,
        json.loads(
            (REPO_ROOT / "configs" / "cap12_w7_yaw90_scenario.json").read_text(
                encoding="utf-8"
            ),
        )
    )
    host = tmp_path / "kernel_host"
    host.write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")
    host.chmod(host.stat().st_mode | stat.S_IXUSR)
    return ExperimentConfig.from_dict(
        {
            "schema": "vln.experiment.config.v1",
            "experiment_id": "exp-learn05",
            "scenario_config": str(scenario),
            "output_root": str(tmp_path / "experiments"),
            "python_executable": sys.executable,
            "kernel_host": str(host),
            "timeout_s": 30.0,
            "repeat": repeat,
            "memory_enabled": False,
        },
        repo_root=tmp_path,
    )


def test_t8_episode_archive_failure_does_not_abort_campaign(
    tmp_path, monkeypatch
):
    from vln.experiment import runner as runner_module

    def _boom(paths, episode):
        raise OSError("disk full while writing episode.json")

    monkeypatch.setattr(runner_module, "write_episode", _boom)
    config = _experiment_config(tmp_path, repeat=2)
    invoker = _NullInvoker()
    runner_module.ExperimentRunner(config, invoker=invoker)
    experiment_runner = runner_module.ExperimentRunner(config, invoker=invoker)
    runs = experiment_runner.run_all()
    assert invoker.calls == 2
    assert len(runs) == 2
    for run in runs:
        status = json.loads((run.paths.status).read_text(encoding="utf-8"))
        assert status["state"] == "FINISHED"
        assert "OSError" in (status.get("episode_archive_error") or "")
        assert run.episode.get("experiment_id")


# ---------------------------------------------------------------------------
# T9 — only ParkingCompletionGate produces TASK_COMPLETED.


def test_t9_completion_only_from_gate():
    for value in (
        "SKILL_EPISODE_SAVED",
        "SKILL_VALIDATED",
        "LEARNING_EPISODE_SUCCESS",
        None,
    ):
        assert TaskContinuationController.completion_gate_state(value) is None
    assert (
        TaskContinuationController.completion_gate_state("PARKING_COMPLETED")
        is TaskContinuationState.TASK_COMPLETED
    )


# ---------------------------------------------------------------------------
# T10 — LOCAL/EVIDENCE/PLANNING semantics are unchanged: recoverable classes
#       defer with their own state, hard classes stay hard, and no hint can
#       downgrade a safety fact.


def test_t10_recoverable_classes_defer_without_hard_stop():
    controller = TaskContinuationController(budget=TaskRecoveryBudget(max_cycles=3))
    cases = [
        ("reobservation required before replanning", StageFailureClass.EVIDENCE),
        ("no_feasible candidate after search", StageFailureClass.PLANNING),
        ("route_refused by controller", StageFailureClass.LOCAL_MOTION),
    ]
    states = {
        StageFailureClass.EVIDENCE: TaskContinuationState.EVIDENCE_BLOCKED,
        StageFailureClass.PLANNING: TaskContinuationState.PLANNING_DEFERRED,
        StageFailureClass.LOCAL_MOTION: TaskContinuationState.LOCAL_STOP,
    }
    for reason, expected in cases:
        decision = controller.handle_stage_failure("STAGE", reason)
        assert decision.failure_class is expected, reason
        assert decision.defer is True, reason
        assert decision.task_state is states[expected], reason
        assert decision.task_state is not TaskContinuationState.HARD_STOP


def test_t10_failure_class_hint_cannot_mask_safety():
    decision = classify_stage_failure(
        "ENTRY",
        failure_class="PLANNING",
        reason="planner produced candidate",
        collision=True,
    )
    assert decision is StageFailureClass.HARD_SAFETY


def test_t10_budget_exhaustion_preserves_state_not_hard_stop():
    controller = TaskContinuationController(
        budget=TaskRecoveryBudget(max_cycles=1)
    )
    first = controller.handle_stage_failure("STAGE", "evidence_ expired")
    assert first.defer is True
    second = controller.handle_stage_failure("STAGE", "evidence_ expired again")
    assert second.defer is False
    assert second.task_state is TaskContinuationState.EVIDENCE_BLOCKED
    assert second.task_state is not TaskContinuationState.HARD_STOP
