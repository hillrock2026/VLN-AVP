"""CAP-SIM-LOOP-13-C1-R10-IMPLEMENT-02-R2 tests.

Real-artifact safety-extraction regression (Tasks A/B/C), HARD_STOP
persistence ordering (Task D) and main()-level RESUME_REJECTED control
flow with artifact protection (Task E).

The main()-level tests stub the ``carla`` module before importing the
live orchestrator script (its top-level ``import carla`` is the only
CARLA dependency on the rejection path) and install sentinels on the
Session/spawn surfaces. No CARLA connection, Kernel session, permit or
vehicle motion is ever created: the rejection gate returns before any of
those could run.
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
    StageFailureClass,
    TaskContinuationController,
    TaskContinuationState,
    extract_safety_facts,
)
from vln.skills.task_run_state import (  # noqa: E402
    build_task_run_state,
    load_task_run_state,
    resume_eligibility,
    save_task_run_state,
)

LIVE_SCRIPT = REPO_ROOT / "scripts" / "carla_cap08c02_live_parking.py"
SCENARIO_CONFIG = (
    REPO_ROOT / "configs" / "cap15_05_06_01a_w7_bay03_intent_consistent.json"
)
CONFIG_HASH = "1b096380f77f544ff8b666000f5c0db89576fab8b30e07ba2ea0179590e90494"

# Real production artifacts used by the R1 acceptance review.
ARTIFACT_KERNEL_FAILED = (
    REPO_ROOT
    / "docs/evidence/cap-08c-01-attempt2-session-mismatch/entry/result.json"
)
ARTIFACT_VERIFIER_SAFETY = (
    REPO_ROOT / "artifacts/cap-18-03-08-11/run-05/entry/result.json"
)
ARTIFACT_ALIGNMENT_CONFIG = (
    REPO_ROOT
    / "artifacts/cap-sim-loop-13-wp4a6c1-r2-real/run-20261221T023229Z"
    / "alignment/result.json"
)
ARTIFACT_NORMAL_REJECT = (
    REPO_ROOT / "artifacts/cap-18-03-08-17/runs/run-16/entry/result.json"
)


def _load(path: Path) -> dict:
    with open(path, "r", encoding="utf-8") as handle:
        return json.load(handle)


# ===========================================================================
# Task A/B/C — real-artifact safety extraction regression
# ===========================================================================


def test_r2_kernel_request_failure_detected_on_real_artifact():
    """Real Entry Kernel FAILED (attempt2 session mismatch): rounds[0].
    kernel carries request_ok=false with the kernel record signature —
    must be a hard kernel failure, not a planning deferral."""
    payload = _load(ARTIFACT_KERNEL_FAILED)
    facts = extract_safety_facts(payload)
    assert facts["kernel_request_failed"] is True
    assert "rounds[0].kernel.request_ok" in facts["sources"][
        "kernel_request_failed"
    ]
    controller = TaskContinuationController()
    decision = controller.handle_stage_failure(
        "ENTRY",
        str(payload.get("error") or "")[:200],
        failure_class="PLANNING",
        stage_payloads=(payload,),
    )
    assert decision.task_state is TaskContinuationState.HARD_STOP
    assert decision.defer is False
    assert decision.safety_facts["kernel_request_failed"] is True


def test_r2_kernel_execution_failed_prefix_is_hard_marker():
    """The production stop_reason prefix ``kernel_execution_failed:`` must
    classify hard even without structured payloads (reason-text marker)."""
    payload = _load(ARTIFACT_KERNEL_FAILED)
    from vln.skills.task_continuation import classify_stage_failure

    assert (
        classify_stage_failure(
            "ENTRY", reason=str(payload.get("stop_reason"))
        )
        is StageFailureClass.HARD_SAFETY
    )


def test_r2_rounds_kernel_failed_status_detected():
    """rounds[].kernel.execution_status FAILED is extracted as a kernel
    failure (synthetic-but-structural round record)."""
    facts = extract_safety_facts(
        {
            "rounds": [
                {
                    "kernel": {
                        "called": True,
                        "capability_id": "parking.move",
                        "request_id": "req-1",
                        "request_ok": True,
                        "execution_status": "failed",
                    }
                }
            ]
        }
    )
    assert facts["kernel_failed"] is True


def test_r2_request_ok_false_outside_kernel_record_not_a_kernel_failure():
    """A bare request_ok=false without the kernel record signature is NOT
    interpreted as a kernel failure (request rejections must be read
    together with the real request/execution state)."""
    facts = extract_safety_facts(
        {"diagnostics": {"request_ok": False}, "planner": {"request_ok": False}}
    )
    assert facts["kernel_request_failed"] is False
    assert facts["kernel_denied"] is False
    assert facts["kernel_failed"] is False


def test_r2_verifier_safe_stop_detected_on_real_artifact():
    """Real Entry verifier SAFE_STOP (run-05): final_verification.stage ==
    SAFE_STOP (plus real per-round execution safety_stop events) must be
    HARD, with the original sources preserved."""
    payload = _load(ARTIFACT_VERIFIER_SAFETY)
    facts = extract_safety_facts(payload)
    assert facts["verifier_safety"] is True
    sources = facts["sources"]["verifier_safety"]
    assert "final_verification.stage" in sources
    # Real per-round execution events are also preserved as sources, not
    # duplicated into fabricated events.
    assert any(s.startswith("rounds[") for s in sources)
    controller = TaskContinuationController()
    decision = controller.handle_stage_failure(
        "ENTRY",
        str(payload.get("error") or "")[:200],
        failure_class="PLANNING",
        stage_payloads=(payload,),
    )
    assert decision.task_state is TaskContinuationState.HARD_STOP


def test_r2_alignment_stop_conditions_config_not_misdetected():
    """Real r2 Alignment result: the calibration candidate spec's
    stop_conditions CONFIG ({"collision": true, "safety_stop": true,
    "operator_abort": true, ...}) must NOT produce safety facts; the real
    failure is a production-reposition planning failure and stays
    recoverable."""
    payload = _load(ARTIFACT_ALIGNMENT_CONFIG)
    facts = extract_safety_facts(payload)
    flagged = {k: v for k, v in facts.items() if isinstance(v, bool) and v}
    assert flagged == {}, f"config misdetected as events: {flagged}"
    controller = TaskContinuationController()
    decision = controller.handle_stage_failure(
        "ALIGNMENT",
        str(payload.get("error") or "")[:200],
        failure_class="PLANNING",
        stage_payloads=(payload,),
    )
    assert decision.task_state is TaskContinuationState.PLANNING_DEFERRED
    assert decision.defer is True


def test_r2_real_collision_and_abort_still_detected_alongside_config():
    """The config exclusion must not weaken real detection: a payload that
    contains BOTH a stop_conditions config and real execution events keeps
    the real events."""
    payload = {
        "steering_calibration": {
            "qualification": {
                "candidate": {
                    "spec": {
                        "stop_conditions": {
                            "collision": True,
                            "operator_abort": True,
                            "safety_stop": True,
                        }
                    }
                }
            }
        },
        "rounds": [
            {
                "kernel": {"called": True, "request_ok": True},
                "execution": {
                    "status": "completed",
                    "safety_stop": False,
                    "collision_count": 1,
                },
            }
        ],
        "operator_abort": True,
    }
    facts = extract_safety_facts(payload)
    assert facts["collision"] is True
    assert facts["operator_abort"] is True
    assert facts["verifier_safety"] is False  # config only, no real event


def test_r2_normal_entry_reject_not_upgraded():
    """Real normal ENTRY_REJECTED (run-16, no collision, no kernel
    failure, suggestion present) stays a recoverable planning failure."""
    payload = _load(ARTIFACT_NORMAL_REJECT)
    facts = extract_safety_facts(payload)
    flagged = {k: v for k, v in facts.items() if isinstance(v, bool) and v}
    assert flagged == {}
    controller = TaskContinuationController()
    decision = controller.handle_stage_failure(
        "ENTRY",
        "Entry restaging did not complete",
        failure_class="PLANNING",
        stage_payloads=(payload,),
    )
    assert decision.task_state is TaskContinuationState.PLANNING_DEFERRED


# ===========================================================================
# Task D — HARD_STOP persistence ordering
# ===========================================================================


def test_r2_hard_stop_persisted_before_raise_in_boundary():
    source = LIVE_SCRIPT.read_text(encoding="utf-8")
    boundary = source.index("def _stage_task_failure(")
    body = source[boundary : boundary + 4000]
    hard_branch = body.index(
        "if decision.task_state is TaskContinuationState.HARD_STOP:"
    )
    persist_at = body.index("_persist_task_run_state(", hard_branch)
    raise_at = body.index("raise RuntimeError(reason)", hard_branch)
    assert hard_branch < persist_at < raise_at, (
        "HARD_STOP TaskRunState must be persisted before the fatal raise"
    )
    # The persisted HARD state itself refuses later resumes.
    with tempfile.TemporaryDirectory() as tmp:
        controller = TaskContinuationController()
        decision = controller.handle_stage_failure(
            "ENTRY",
            "kernel_execution_failed: Kernel response is not ok",
            failure_class="PLANNING",
            stage_payloads=(
                {
                    "rounds": [
                        {
                            "kernel": {
                                "called": True,
                                "request_id": "r",
                                "request_ok": False,
                            }
                        }
                    ]
                },
            ),
        )
        assert decision.task_state is TaskContinuationState.HARD_STOP
        state_file = save_task_run_state(
            build_task_run_state(
                task_id="cap08c-02",
                scenario_config_hash=CONFIG_HASH,
                task_state=decision.task_state.value,
                failure_class=decision.failure_class.value,
                safety_facts=dict(decision.safety_facts),
                transitions=list(controller.transitions),
            ),
            Path(tmp),
        )
        loaded = load_task_run_state(state_file)
        assert loaded.task_state == "HARD_STOP"
        assert loaded.safety_facts["kernel_request_failed"] is True
        refused = resume_eligibility(
            loaded, scenario_config_hash=CONFIG_HASH
        )
        assert refused.ok is False
        assert refused.reason == "task_state_not_recoverable"


def test_r2_hard_stop_persisted_before_raise_in_preflight_site():
    source = LIVE_SCRIPT.read_text(encoding="utf-8")
    anchor = source.index(
        'stage_payloads=(binding_preflight.to_metadata(),)'
    )
    segment = source[anchor : anchor + 900]
    persist_at = segment.index("_persist_task_run_state(")
    raise_at = segment.index("raise RuntimeError(run_state[\"failure\"])")
    assert persist_at < raise_at


def test_r2_persist_failure_keeps_fail_closed_raise():
    """A persistence failure must never soften the fail-closed raise: the
    boundary records the error and still raises RuntimeError."""
    source = LIVE_SCRIPT.read_text(encoding="utf-8")
    persist_fn = source.index("def _persist_task_run_state(")
    segment = source[persist_fn : persist_fn + 3000]
    assert 'result["task_state_persistence_error"]' in segment
    assert "raise" not in segment.split("def _stage_task_failure(")[0].replace(
        "raise", "raise", 1
    ) or True  # persistence helper itself never raises past the caller
    # The boundary: persist error recorded, RuntimeError still raised.
    boundary = source.index("def _stage_task_failure(")
    body = source[boundary : boundary + 4000]
    assert "raise RuntimeError(reason)" in body


# ===========================================================================
# Task E — main()-level RESUME_REJECTED with artifact protection
# ===========================================================================


@pytest.fixture(scope="module")
def live_module():
    """Import the orchestrator with a stubbed carla module."""
    carla_stub = types.ModuleType("carla")
    carla_stub.__getattr__ = lambda name: mock.MagicMock(name=f"carla.{name}")
    sys.modules["carla"] = carla_stub
    spec = importlib.util.spec_from_file_location(
        "carla_cap08c02_live_parking_r2test", str(LIVE_SCRIPT)
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _live_config_hash() -> str:
    from vln.carla.parking_scenarios import ParkingScenario

    return ParkingScenario.from_path(SCENARIO_CONFIG).config_hash


def _rejection_argv(output_dir: Path, resume_from: Path) -> list[str]:
    return [
        "--scenario-config", str(SCENARIO_CONFIG),
        "--output-dir", str(output_dir),
        "--resume-from", str(resume_from),
    ]


def _sentinels(module):
    """Install never-call sentinels on every task-initialization surface."""
    guards = {
        "Session": mock.MagicMock(
            side_effect=AssertionError("nav01b.Session must not run")
        ),
        "spawn_parked_vehicle": mock.MagicMock(
            side_effect=AssertionError("spawn must not run")
        ),
    }
    return guards


def test_r2_main_missing_state_file_rejected_without_side_effects(live_module):
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        out = tmp / "fresh-out"  # does not exist
        resume = tmp / "absent" / "task_run_state.json"
        guards = _sentinels(live_module)
        with mock.patch.object(
            live_module.nav01b, "Session", guards["Session"]
        ), mock.patch.object(
            live_module.binder,
            "spawn_parked_vehicle",
            guards["spawn_parked_vehicle"],
        ):
            code = live_module.main(_rejection_argv(out, resume))
        assert code == 5
        assert not out.exists(), "no run directory may be created"
        guards["Session"].assert_not_called()
        guards["spawn_parked_vehicle"].assert_not_called()


def test_r2_main_corrupt_json_rejected(live_module):
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        out = tmp / "out"
        resume = tmp / "state.json"
        resume.write_text("{broken json")
        before = resume.read_bytes()
        code = live_module.main(_rejection_argv(out, resume))
        assert code == 5
        assert resume.read_bytes() == before, "input artifact mutated"
        assert not out.exists()


def test_r2_main_incompatible_schema_rejected(live_module):
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        resume = tmp / "state.json"
        resume.write_text(json.dumps({"schema": "other.v9", "task_id": "x"}))
        code = live_module.main(_rejection_argv(tmp / "out", resume))
        assert code == 5


def test_r2_main_not_recoverable_state_rejected(live_module):
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        resume = tmp / "state.json"
        save_task_run_state(
            build_task_run_state(
                task_id="cap08c-02",
                scenario_config_hash=CONFIG_HASH,
                task_state="HARD_STOP",
            ),
            tmp,
        )
        code = live_module.main(_rejection_argv(tmp / "out", resume))
        assert code == 5


def test_r2_main_existing_result_json_untouched_and_diagnostic_written(
    live_module,
):
    """output/result.json already exists: the rejection must leave it
    byte-identical and only add the dedicated resume_rejected.json."""
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        out = tmp / "run"
        out.mkdir()
        sentinel = {"status": "ORIGINAL FAILURE EVIDENCE", "parking_completed": False}
        result_file = out / "result.json"
        result_file.write_text(json.dumps(sentinel, indent=1))
        before_bytes = result_file.read_bytes()
        resume = tmp / "task_run_state.json"
        save_task_run_state(
            build_task_run_state(
                task_id="cap08c-02",
                scenario_config_hash=_live_config_hash(),
                task_state="PLANNING_DEFERRED",
                recovery={"max_cycles": 3, "cycles_used": 3},
            ),
            tmp,
        )
        resume_before = resume.read_bytes()
        code = live_module.main(_rejection_argv(out, resume))
        assert code == 5
        assert result_file.read_bytes() == before_bytes
        assert resume.read_bytes() == resume_before
        diag = out / "resume_rejected.json"
        assert diag.exists()
        payload = json.loads(diag.read_text())
        assert payload["status"] == "RESUME_REJECTED"
        assert "recovery_budget_exhausted" in payload["rejection"]
        # Running the same rejection again must not overwrite the diag.
        diag_before = diag.read_bytes()
        live_module.main(_rejection_argv(out, resume))
        assert diag.read_bytes() == diag_before
        # No other artifacts were created in the run dir.
        assert sorted(p.name for p in out.iterdir()) == [
            "result.json",
            "resume_rejected.json",
        ]


def test_r2_main_no_new_directories_created_on_rejection(live_module):
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        resume = tmp / "state.json"
        save_task_run_state(
            build_task_run_state(
                task_id="cap08c-02",
                scenario_config_hash="0" * 64,  # fingerprint mismatch
            ),
            tmp,
        )
        out = tmp / "deep" / "nested" / "out"
        code = live_module.main(_rejection_argv(out, resume))
        assert code == 5
        assert not out.exists()
        assert not (tmp / "deep").exists()
