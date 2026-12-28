"""CAP-LEARN-05-WP1-R1: optional memory must not gate parking execution.

The tests load the REAL CLI module (``scripts/carla_cap08c02_live_parking.py``)
with only the ``carla`` import boundary stubbed — the established pattern from
``test_goal_understanding_fast_path.py`` — and drive the REAL memory stage
functions on it:

* ``_apply_memory_stage_result`` / ``_apply_first_prompt_experience_check`` /
  ``_expected_injected_ids`` — the CLI's own memory-outcome policy;
* ``vln.memory.experience_context.retrieve_and_inject_experience`` — the real
  retrieval+injection chain, whose real outputs are fed to the CLI policy.

The Kernel host and the memory client stand-ins implement the production
protocols (same shapes as ``tests/vln/test_experience_context.py`` /
``test_experience_retrieval.py``); the CLI decision logic under test is never
mocked.
"""

from __future__ import annotations

import copy
import importlib.util
import json
import sys
import types
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace

import pytest

# Import order matters: loading a vln.carla module first fully initialises
# the package and avoids the known vln.parking.completion <-> vln.carla
# import cycle that a vln.memory-first import triggers.
import vln.carla.route_control  # noqa: F401
from vln.memory import (
    AgentKernelMemoryClient,
    ExperienceMemoryIds,
    MemoryHostError,
    MemoryObjectNotFound,
    ParkingSceneQuery,
    StoredExperience,
    StoredExperienceDescriptor,
    StoredExperienceIndex,
    build_parking_experience,
    experience_memory_ids,
    retrieve_and_inject_experience,
)
from vln.skills.task_continuation import extract_safety_facts

REPO_ROOT = Path(__file__).resolve().parents[2]
CLI_PATH = REPO_ROOT / "scripts" / "carla_cap08c02_live_parking.py"
FIXTURE = Path(__file__).parents[1] / "fixtures" / "vln-avp-cap-08c-02-experience.json"

_SCRIPT_DEPENDENCIES = (
    "carla_cap07b03_align",
    "carla_cap07b04_entry",
    "carla_cap07b05_refine",
    "carla_cap07b06_final_verify",
    "carla_cap08b01_planner_navigation",
    "carla_cap08c01_session_parking",
    "carla_parking_nav",
    "carla_vln_bind_target",
    "carla_vln_navigate",
)


@contextmanager
def _live_cli():
    saved = {}
    for name in ("carla", *_SCRIPT_DEPENDENCIES):
        saved[name] = sys.modules.get(name)
    sys.modules["carla"] = types.ModuleType("carla")
    for name in _SCRIPT_DEPENDENCIES:
        sys.modules[name] = types.ModuleType(name)
    module_name = "carla_cap08c02_live_parking_r1_under_test"
    try:
        spec = importlib.util.spec_from_file_location(module_name, CLI_PATH)
        module = importlib.util.module_from_spec(spec)
        sys.modules[module_name] = module
        spec.loader.exec_module(module)
        yield module
    finally:
        sys.modules.pop(module_name, None)
        for name, original in saved.items():
            if original is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = original


def _experience():
    result = copy.deepcopy(json.loads(FIXTURE.read_text(encoding="utf-8")))
    return build_parking_experience(result, result_path=str(FIXTURE))


def _query() -> ParkingSceneQuery:
    return ParkingSceneQuery.from_scene_context(_experience().scene)


class _MemoryClient:
    """Protocol-faithful AgentKernelMemoryClient storage stand-in."""

    available = True

    def __init__(self, entries, *, db_path=None, unavailable=False, timeout=False):
        self.entries = entries
        self.db_path = db_path or Path(__file__)
        self.available = not unavailable
        self.timeout = timeout

    def list_stored_experiences(self):
        if self.timeout:
            raise MemoryHostError("memory host invocation failed: TimeoutExpired()")
        descriptors = []
        for experience in self.entries:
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


class _KernelHost:
    """Kernel host stand-in implementing the session/context protocol."""

    def __init__(self, *, fail_update=False, crash=False):
        self.fail_update = fail_update
        self.crash = crash
        self.requests = []

    def send(self, request):
        self.requests.append(request)
        if self.crash:
            raise RuntimeError("host transport broken")
        if request.capability_id == "session.get":
            return SimpleNamespace(
                accepted=True,
                context_revision=0,
                context_after={
                    "session_id": "s1",
                    "turn": 0,
                    "context_revision": 0,
                    "phase": "created",
                    "status": "created",
                    "history": [],
                },
                error=None,
            )
        if request.capability_id == "session.context.update":
            if self.fail_update:
                return SimpleNamespace(
                    accepted=True,
                    observation_status="failure",
                    context_updated=False,
                    context_revision=0,
                    context_after=None,
                    error={
                        "code": "context-update-failed",
                        "message": "persist failed",
                    },
                )
            payload = json.loads(request.payload)
            parking = dict(payload["parking"])
            parking["historical_experience"] = payload["historical_experience"]
            return SimpleNamespace(
                accepted=True,
                observation_status="success",
                context_updated=True,
                context_revision=1,
                context_after={
                    "session_id": "s1",
                    "turn": 1,
                    "context_revision": 1,
                    "phase": "domain",
                    "status": "historical_experience_injected",
                    "domain": {"parking": parking},
                    "history": [],
                },
                error=None,
            )
        raise AssertionError(f"unexpected capability {request.capability_id}")


def _args(*, strict=False):
    return SimpleNamespace(memory_strict_experiment=strict)


def _stage():
    return {
        "result": {"experiment": {"context_revision": None}},
        "run_state": {},
        "memory_record": {
            "enabled": True,
            "retrieval_status": "disabled",
            "retrieved_experience_ids": [],
            "injection": None,
            "context_revision_after_injection": None,
        },
        "state": {},
    }


def _run_memory_stage(cli, *, client, host=None, strict=False):
    """The CLI main-line memory stage sequence with real library calls."""

    stage = _stage()
    host = host or _KernelHost()
    retrieval, injection = retrieve_and_inject_experience(
        host,
        "s1",
        _query(),
        memory_client=client,
        create_session=False,
        request_id_prefix="cap-learn05-r1-memory",
    )
    stage["memory_record"].update(
        {
            "retrieval_status": retrieval.status,
            "injection": injection.to_metadata(),
            "context_revision_after_injection": injection.context_revision_after,
        }
    )
    continue_main_line = cli._apply_memory_stage_result(
        _args(strict=strict),
        retrieval=retrieval,
        injection=injection,
        result=stage["result"],
        run_state=stage["run_state"],
        memory_record=stage["memory_record"],
        state=stage["state"],
    )
    expected_ids = cli._expected_injected_ids(True, injection)
    return stage, retrieval, injection, continue_main_line, expected_ids


# ---------------------------------------------------------------------------
# T1 — memory disabled: the main line never builds a client and continues on
#      the normal goal-understanding path.


def test_t1_disabled_memory_leaves_goal_understanding_path_unchanged():
    with _live_cli() as cli:
        record = {
            "enabled": False,
            "retrieval_status": "disabled",
            "retrieved_experience_ids": [],
            "injection": None,
        }
        assert cli._expected_injected_ids(False, None) == ()
        # No memory expectation -> the fast path (normal goal understanding
        # behaviour) is enabled, exactly as before this change.
        assert cli._fast_path_enabled_for_memory(()) is True
        assert record["retrieval_status"] == "disabled"


# ---------------------------------------------------------------------------
# T2/T8 — matched + successful injection keeps the original success path.


def test_t2_matched_injection_success_preserves_original_behaviour():
    with _live_cli() as cli:
        cli.entry04.CONTEXT_REVISION = None
        stage, retrieval, injection, continues, expected_ids = _run_memory_stage(
            cli, client=_MemoryClient([_experience()])
        )
        assert continues is True
        assert retrieval.status == "matched"
        assert injection.injected is True
        assert injection.context_revision_after == 1
        assert stage["result"]["experiment"]["context_revision"] == 1
        assert cli.entry04.CONTEXT_REVISION == 1
        assert isinstance(stage["state"]["historical_experience"], dict)
        assert expected_ids == tuple(injection.experience_ids)
        assert "degraded_reason" not in stage["memory_record"]
        assert "experiment_status" not in stage["result"]


# ---------------------------------------------------------------------------
# T3 — host unavailable degrades.


def test_t3_host_unavailable_degrades_and_continues():
    with _live_cli() as cli:
        cli.entry04.CONTEXT_REVISION = None
        stage, retrieval, injection, continues, expected_ids = _run_memory_stage(
            cli, client=_MemoryClient([], unavailable=True)
        )
        assert retrieval.status == "memory_unavailable"
        assert injection.injected is False
        assert continues is True
        assert "experiment_status" not in stage["result"]
        assert "failure" not in stage["run_state"]
        assert "degraded_reason" in stage["memory_record"]
        assert "memory_unavailable" in stage["memory_record"]["degraded_reason"]
        assert cli.entry04.CONTEXT_REVISION is None
        assert "historical_experience" not in stage["state"]
        assert expected_ids == ()


# ---------------------------------------------------------------------------
# T4 — host timeout degrades with a bounded, recorded error.


def test_t4_host_timeout_degrades_without_unbounded_wait():
    with _live_cli() as cli:
        stage, retrieval, injection, continues, expected_ids = _run_memory_stage(
            cli, client=_MemoryClient([], timeout=True)
        )
        # The library maps a host timeout to a degraded status; the timeout
        # evidence stays in the durable retrieval diagnostics the CLI writes
        # to retrieval.json.
        assert "memory_unavailable" in stage["memory_record"]["degraded_reason"]
        assert "TimeoutExpired" in retrieval.diagnostics["reason"]
        assert continues is True
        assert "experiment_status" not in stage["result"]
        # The bounded timeout is real and configurable on the production
        # client (the CLI passes --memory-timeout-s through).
        client = AgentKernelMemoryClient("unused.db", timeout_s=0.5)
        assert client.timeout_s == 0.5


# ---------------------------------------------------------------------------
# T5 — no matching experience is not an experiment-setup failure.


def test_t5_no_match_continues_without_fabricated_experience():
    with _live_cli() as cli:
        stage, retrieval, injection, continues, expected_ids = _run_memory_stage(
            cli, client=_MemoryClient([])
        )
        assert retrieval.status == "no_experience"
        assert injection.injected is False
        assert continues is True
        assert stage["result"].get("experiment_status") is None
        assert stage["memory_record"]["injection"]["injected"] is False
        assert expected_ids == ()
        assert "historical_experience" not in stage["state"]


# ---------------------------------------------------------------------------
# T6 — context injection failure degrades without advancing the revision.


def test_t6_injection_failure_degrades_revision_untouched():
    with _live_cli() as cli:
        cli.entry04.CONTEXT_REVISION = None
        stage, retrieval, injection, continues, expected_ids = _run_memory_stage(
            cli,
            client=_MemoryClient([_experience()]),
            host=_KernelHost(fail_update=True),
        )
        assert retrieval.status == "matched"
        assert injection.injected is False
        assert injection.error is not None
        # A failed update does not advance the revision (before == after),
        # and the CLI never copies it into the execution context revision.
        assert injection.context_revision_after == injection.context_revision_before
        assert continues is True
        assert "injection_error" in stage["memory_record"]["degraded_reason"]
        assert cli.entry04.CONTEXT_REVISION is None
        assert "historical_experience" not in stage["state"]
        assert expected_ids == ()


# ---------------------------------------------------------------------------
# T7 — a strict memory validation experiment keeps the hard semantics.


def test_t7_strict_memory_experiment_keeps_invalid_setup():
    with _live_cli() as cli:
        with pytest.raises(RuntimeError, match="INVALID_EXPERIMENT_SETUP"):
            _run_memory_stage(
                cli,
                client=_MemoryClient([], unavailable=True),
                strict=True,
            )
        # The first-prompt checkpoint escalates only in strict mode too.
        result, run_state = {}, {}
        with pytest.raises(RuntimeError, match="first planning input"):
            cli._apply_first_prompt_experience_check(
                _args(strict=True),
                contains=False,
                result=result,
                run_state=run_state,
            )
        assert result["experiment_status"] == "INVALID_EXPERIMENT_SETUP"
        # Ordinary mode: the same failed check is recorded, never raised.
        result2, run_state2 = {}, {}
        cli._apply_first_prompt_experience_check(
            _args(strict=False), contains=False, result=result2, run_state=run_state2
        )
        assert result2 == {} and run_state2 == {}


# ---------------------------------------------------------------------------
# T9 — an unexpected host-layer exception is contained by the library
#      boundary and surfaces as a degraded stage, never as a main-line crash.


def test_t9_unexpected_host_exception_is_contained():
    with _live_cli() as cli:
        stage, retrieval, injection, continues, expected_ids = _run_memory_stage(
            cli, client=_MemoryClient([_experience()]), host=_KernelHost(crash=True)
        )
        assert continues is True
        assert injection.injected is False
        assert injection.error is not None
        assert "experiment_status" not in stage["result"]
        assert "degraded_reason" in stage["memory_record"]


# ---------------------------------------------------------------------------
# T10 — safety boundaries are untouched by any memory outcome.


def test_t10_memory_outcomes_never_produce_safety_facts_or_completion():
    with _live_cli() as cli:
        for client in (
            _MemoryClient([_experience()]),
            _MemoryClient([], unavailable=True),
            _MemoryClient([], timeout=True),
            _MemoryClient([]),
        ):
            stage, _, _, continues, _ = _run_memory_stage(cli, client=client)
            assert continues is True
            # Memory diagnostics carry no hard-safety facts.
            facts = extract_safety_facts(
                stage["memory_record"],
                stage["memory_record"].get("injection") or {},
            )
            assert facts["collision"] is False
            assert facts["kernel_denied"] is False
            assert facts["verifier_safety"] is False
            # No execution-state keys were invented.
            assert "parking_completed" not in stage["result"]
            assert stage["run_state"].get("failure") is None


def test_t10_cli_source_wiring_keeps_one_decision_path():
    """The main() memory stage must delegate to the shared policy helpers and
    keep no independent escalation branch (structural check on the real
    file)."""

    source = CLI_PATH.read_text(encoding="utf-8")
    assert source.count("_apply_memory_stage_result(") >= 2  # def + call
    assert source.count("_apply_first_prompt_experience_check(") >= 2
    assert "_expected_injected_ids(" in source
    # The memory stage inside main() — from the retrieval call up to the
    # Goal Understanding stage — contains no independent escalation: both
    # experiment-status writes and RuntimeError raises live only in the
    # strict-mode helpers.
    main_block = source[source.index("def main("):]
    start = main_block.index("retrieve_and_inject_experience(")
    end = main_block.index("stage.GOAL_UNDERSTANDING")
    memory_block = main_block[start:end]
    assert 'result["experiment_status"] = ' not in memory_block
    assert "raise RuntimeError(" not in memory_block
    assert "timeout_s=float(" in source  # --memory-timeout-s is passed through
