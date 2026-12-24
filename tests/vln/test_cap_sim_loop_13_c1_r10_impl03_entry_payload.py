"""CAP-SIM-LOOP-13-C1-R10-IMPLEMENT-03 tests.

Production-path propagation of the original Entry safety payload.

The tests drive the REAL production functions of the orchestrator
(``_run_entry_restaging``'s early-return path, which builds the restaging
record from the original Entry result before any CARLA/Kernel use, and
``_entry_failure_stage_payloads``, the payload builder used at the
production failure call site) with REAL archived artifacts, then run the
production continuation controller, persistence and resume gate.

The live orchestrator is imported with a stubbed ``carla`` module (its
top-level ``import carla`` is the only CARLA dependency on these paths).
No CARLA connection, Kernel session, permit or vehicle motion is created.
"""

from __future__ import annotations

import importlib.util
import json
import sys
import tempfile
import types
from pathlib import Path
from unittest import mock

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))
if str(REPO_ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "scripts"))

from vln.skills.task_continuation import (  # noqa: E402
    TaskContinuationController,
    TaskContinuationState,
)
from vln.skills.task_run_state import (  # noqa: E402
    build_task_run_state,
    load_task_run_state,
    resume_eligibility,
    save_task_run_state,
)

LIVE_SCRIPT = REPO_ROOT / "scripts" / "carla_cap08c02_live_parking.py"

# Real archived artifacts.
ARTIFACT_KERNEL_FAILED = (
    REPO_ROOT
    / "docs/evidence/cap-08c-01-attempt2-session-mismatch/entry/result.json"
)
ARTIFACT_VERIFIER_SAFETY = (
    REPO_ROOT / "artifacts/cap-18-03-08-11/run-05/entry/result.json"
)
ARTIFACT_NORMAL_REJECT = (
    REPO_ROOT / "artifacts/cap-18-03-08-17/runs/run-16/entry/result.json"
)


def _load(path: Path) -> dict:
    with open(path, "r", encoding="utf-8") as handle:
        return json.load(handle)


@pytest.fixture(scope="module")
def live():
    carla_stub = types.ModuleType("carla")
    carla_stub.__getattr__ = lambda name: mock.MagicMock(name=f"carla.{name}")
    sys.modules["carla"] = carla_stub
    spec = importlib.util.spec_from_file_location(
        "carla_cap08c02_live_parking_impl03test", str(LIVE_SCRIPT)
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _real_restaging_record(live, entry_result: dict, tmp: Path) -> dict:
    """Call the REAL production ``_run_entry_restaging`` early-return path.

    Ineligible Entry results (kernel failure / verifier SAFE_STOP) return
    the production record after ``source_entry`` construction and the
    eligibility gate, before any CARLA object is touched.
    """
    return live._run_entry_restaging(
        session=None,
        ego=None,
        host_client=None,
        bridge=None,
        binding=None,
        binding_path="binding.json",
        target=None,
        entry_result=entry_result,
        entry_dir=tmp / "entry",
        host_session_id="test-session",
        host_context_revision=0,
        collision_events=[],
        state={},
        approach_live=None,
        out_dir=tmp / "restaging",
        authorization_metadata=None,
        args=None,
        kernel_host="kernel-host",
        after_entry=None,
    )


def _production_failure_chain(
    live,
    entry_result: dict,
    tmp: Path,
    *,
    restaging_record: dict | None = None,
    run_state_entry: dict | None = None,
):
    """Reproduce the production Entry-failure classification chain:

    entry_result -> _run_entry_restaging (record) ->
    _entry_failure_stage_payloads (production call-site builder) ->
    handle_stage_failure -> extract_safety_facts -> TaskRunState.
    """
    record = restaging_record or _real_restaging_record(live, entry_result, tmp)
    payloads = live._entry_failure_stage_payloads(
        record,
        run_state_entry or {},
        entry_result,
        entry_executed=True,
    )
    controller = TaskContinuationController()
    decision = controller.handle_stage_failure(
        "ENTRY",
        reason=record.get("reason") or "Entry restaging did not complete",
        failure_class=live._RESTAGING_FAILURE_CLASS_MAP.get(
            record.get("failure_class")
        ),
        stage_payloads=payloads,
    )
    return record, payloads, controller, decision


def _persist_and_resume(decision, controller, tmp: Path):
    state_file = save_task_run_state(
        build_task_run_state(
            task_id="cap08c-02",
            scenario_config_hash="hash-impl03",
            task_state=decision.task_state.value,
            failure_class=decision.failure_class.value,
            safety_facts=dict(decision.safety_facts),
            transitions=list(controller.transitions),
        ),
        tmp,
    )
    loaded = load_task_run_state(state_file)
    refused = resume_eligibility(loaded, scenario_config_hash="hash-impl03")
    return loaded, refused


# ---------------------------------------------------------------------------
# T1 — real Kernel request failure through the production chain
# ---------------------------------------------------------------------------


def test_t1_kernel_request_failure_hard_stop_through_production_path(live):
    artifact = _load(ARTIFACT_KERNEL_FAILED)
    assert artifact["rounds"][0]["kernel"]["request_ok"] is False
    original_json = json.dumps(artifact, sort_keys=True)

    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        record, payloads, controller, decision = _production_failure_chain(
            live, artifact, tmp
        )
        # The restaging lifecycle labels the ineligible refusal with its
        # own taxonomy (STAGING here — the exact recoverable hint the fix
        # must defeat); the original result is part of the safety payloads
        # by identity.
        assert record["failure_class"] in ("STAGING", "ENTRY_PLANNING")
        assert any(p is artifact for p in payloads)
        assert decision.task_state is TaskContinuationState.HARD_STOP
        assert decision.defer is False
        facts = decision.safety_facts
        assert facts["kernel_request_failed"] is True
        assert facts["sources"]["kernel_request_failed"] == [
            "rounds[0].kernel.request_ok"
        ]
        loaded, refused = _persist_and_resume(decision, controller, tmp)
        assert loaded.task_state == "HARD_STOP"
        assert loaded.safety_facts["kernel_request_failed"] is True
        assert refused.ok is False
        assert refused.reason == "task_state_not_recoverable"
        # T6 (immutability, kernel case): the original artifact dict is
        # untouched by the whole chain.
        assert json.dumps(artifact, sort_keys=True) == original_json


def test_t1_production_call_site_passes_original_entry_result(live):
    source = LIVE_SCRIPT.read_text(encoding="utf-8")
    call_start = source.rindex(
        "_stage_task_failure(", 0, source.index('f"{TASK_ID}-stage-entry-restaging"')
    )
    call_body = source[call_start : source.index(
        'f"{TASK_ID}-stage-entry-restaging"'
    )]
    assert "_entry_failure_stage_payloads(" in call_body
    assert 'result.get("entry_result")' in call_body
    assert "entry_executed=True" in call_body
    # HARD_STOP persistence ordering (R2) is unchanged on this path.
    boundary = source[source.index("def _stage_task_failure("):][:4000]
    hard = boundary.index("is TaskContinuationState.HARD_STOP:")
    assert (
        boundary.index("_persist_task_run_state(", hard)
        < boundary.index("raise RuntimeError(reason)", hard)
    )


# ---------------------------------------------------------------------------
# T2 — real Entry verifier SAFE_STOP through the production chain
# ---------------------------------------------------------------------------


def test_t2_verifier_safe_stop_hard_stop_through_production_path(live):
    artifact = _load(ARTIFACT_VERIFIER_SAFETY)
    assert artifact["final_verification"]["stage"] == "SAFE_STOP"
    original_json = json.dumps(artifact, sort_keys=True)

    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        # Worst case for the old chain: _after_entry never ran, so
        # run_state["entry"] is EMPTY — classification must not depend on it.
        record, payloads, controller, decision = _production_failure_chain(
            live, artifact, tmp, run_state_entry=None
        )
        assert record["failure_class"] in ("STAGING", "ENTRY_PLANNING")
        assert any(p is artifact for p in payloads)
        assert decision.task_state is TaskContinuationState.HARD_STOP
        sources = decision.safety_facts["sources"]["verifier_safety"]
        assert "final_verification.stage" in sources
        assert any(s.startswith("rounds[") for s in sources)
        loaded, refused = _persist_and_resume(decision, controller, tmp)
        assert loaded.task_state == "HARD_STOP"
        assert refused.ok is False
        assert json.dumps(artifact, sort_keys=True) == original_json


# ---------------------------------------------------------------------------
# T3 — normal ENTRY_REJECTED must NOT be upgraded
# ---------------------------------------------------------------------------


def test_t3_normal_entry_reject_not_upgraded_through_production_path(live):
    artifact = _load(ARTIFACT_NORMAL_REJECT)
    # Ground truth: no kernel request failure and no verifier SAFE_STOP.
    assert artifact["decision"] == "ENTRY_REJECTED"
    assert all(
        (r.get("kernel") or {}).get("request_ok") is not False
        for r in artifact.get("rounds") or []
    )
    assert artifact.get("final_verification", {}).get("stage") != "SAFE_STOP"

    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        # run-16 is restaging-ELIGIBLE, so the production record at the
        # failure call site comes from a completed restaging attempt; build
        # the production-shaped failed record (no safety content of its
        # own) and pass the real artifact as the original entry result.
        restaging_record = {
            "schema": "vln.cap18_03_08_17.entry_restaging.v1",
            "ok": False,
            "status": "SAFE_STOP",
            "failure_class": "STAGING",
            "reason": "entry_not_feasible_after_reposition",
            "stages": ["STAGING_FEASIBILITY_VALIDATION"],
            "entry_motion": False,
        }
        record, payloads, controller, decision = _production_failure_chain(
            live,
            artifact,
            tmp,
            restaging_record=restaging_record,
            run_state_entry=None,
        )
        assert any(p is artifact for p in payloads)
        assert decision.task_state is not TaskContinuationState.HARD_STOP
        assert decision.task_state in (
            TaskContinuationState.LOCAL_STOP,
            TaskContinuationState.PLANNING_DEFERRED,
            TaskContinuationState.EVIDENCE_BLOCKED,
        )
        assert decision.defer is True
        assert not any(
            v for k, v in decision.safety_facts.items() if isinstance(v, bool)
        )


# ---------------------------------------------------------------------------
# T4 — normal planning failure must NOT be upgraded
# ---------------------------------------------------------------------------


def test_t4_normal_planning_failure_not_upgraded_through_production_path(live):
    planning_entry_result = {
        "status": "SAFE_STOP",
        "decision": "ENTRY_REJECTED",
        "entry_completed": False,
        "kernel_executions": 0,
        "collision_events": [],
        "rounds": [],
        "final_verification": {"stage": "ENTRY_REJECTED", "completed": False},
        "entry_staging_suggestion": {"status": "SEARCH_BUDGET_EXHAUSTED"},
        "stop_reason": None,
    }
    restaging_record = {
        "schema": "vln.cap18_03_08_17.entry_restaging.v1",
        "ok": False,
        "status": "SAFE_STOP",
        "failure_class": "ENTRY_PLANNING",
        "reason": "entry_not_feasible_after_reposition:"
        "no_feasible_executable_entry_candidate",
        "stages": ["STAGING_FEASIBILITY_VALIDATION"],
        "entry_motion": False,
    }
    with tempfile.TemporaryDirectory() as tmp:
        record, payloads, controller, decision = _production_failure_chain(
            live,
            planning_entry_result,
            Path(tmp),
            restaging_record=restaging_record,
        )
        assert decision.task_state is TaskContinuationState.PLANNING_DEFERRED
        assert decision.defer is True
        assert not any(
            v for k, v in decision.safety_facts.items() if isinstance(v, bool)
        )


# ---------------------------------------------------------------------------
# T5 — missing original payload guard (fail-closed, no silent downgrade)
# ---------------------------------------------------------------------------


def test_t5_missing_entry_safety_payload_fails_closed(live):
    with pytest.raises(ValueError, match="entry safety payload missing"):
        live._entry_failure_stage_payloads(
            {"ok": False, "failure_class": "STAGING"},
            {},
            None,
            entry_executed=True,
        )
    # A not-executed entry has nothing to classify from the original
    # result; omitting it is fine (e.g. pre-entry failures).
    payloads = live._entry_failure_stage_payloads(
        {"ok": False, "failure_class": "STAGING"},
        {},
        None,
        entry_executed=False,
    )
    assert len(payloads) == 1


def test_t5_empty_run_state_entry_does_not_skip_other_payloads(live):
    artifact = _load(ARTIFACT_VERIFIER_SAFETY)
    payloads = live._entry_failure_stage_payloads(
        {"ok": False, "failure_class": "ENTRY_PLANNING"},
        {},  # run_state["entry"] empty (after_entry never ran)
        artifact,
        entry_executed=True,
    )
    # The original entry result still reaches classification.
    assert any(p is artifact for p in payloads)
    controller = TaskContinuationController()
    decision = controller.handle_stage_failure(
        "ENTRY",
        reason="Entry restaging did not complete",
        failure_class="PLANNING",
        stage_payloads=payloads,
    )
    assert decision.task_state is TaskContinuationState.HARD_STOP


# ---------------------------------------------------------------------------
# T6 — original payload immutability (restaging record construction)
# ---------------------------------------------------------------------------


def test_t6_original_entry_result_immutable_through_restaging(live):
    artifact = _load(ARTIFACT_KERNEL_FAILED)
    original_json = json.dumps(artifact, sort_keys=True)
    with tempfile.TemporaryDirectory() as tmp:
        _real_restaging_record(live, artifact, Path(tmp))
        assert json.dumps(artifact, sort_keys=True) == original_json
        # The recorded whitelist is a copy, not a view into the original.
        record = _real_restaging_record(live, artifact, Path(tmp))
        record["source_entry"]["decision"] = "MUTATED"
        assert artifact["decision"] != "MUTATED"
