"""CAP-09A-02 end-to-end memory retrieval -> Session Context -> planner prompt.

These tests use the real compiled kernel_host and memory_host plus a
deterministic fake planner bridge. No CARLA and no model inference are
involved. The host and bridge are skipped when their executables are absent.
"""

from __future__ import annotations

import copy
import importlib.util
import json
import os
import sqlite3
import tempfile
from dataclasses import replace
from pathlib import Path

import pytest

from vln.client import HostClient
from vln.ipc.envelope import Request
from vln.memory import (
    AgentKernelMemoryClient,
    ExperienceStatus,
    ParkingSceneQuery,
    build_parking_experience,
    experience_memory_ids,
    inject_historical_experience,
    invalidate_experience,
    retrieve_parking_experiences,
)

_REPO_ROOT = Path(__file__).resolve().parents[2]
_FIXTURE = _REPO_ROOT / "tests" / "fixtures" / "vln-avp-cap-08c-02-experience.json"
_REAL_RESULT = (
    _REPO_ROOT / "docs" / "evidence" / "vln-avp-cap-08c-02" / "result.json"
)
_HOST_ENV = "VLN_KERNEL_HOST_EXE"
_MEMORY_ENV = "VLN_MEMORY_HOST_EXE"

pytestmark = pytest.mark.integration


def _executable(name: str) -> str:
    value = os.environ.get(name)
    if not value or not Path(value).is_file():
        pytest.skip(f"{name} is not set to a compiled executable")
    return str(Path(value))


def _harness():
    spec = importlib.util.spec_from_file_location(
        "_cap09a02_kernel_host_harness",
        Path(__file__).with_name("test_kernel_host_planner.py"),
    )
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _result() -> dict:
    return copy.deepcopy(json.loads(_FIXTURE.read_text(encoding="utf-8")))


def _verified_experience():
    return build_parking_experience(_result(), result_path=str(_FIXTURE))


def _candidate_experience():
    result = _result()
    result.pop("final", None)
    return replace(
        build_parking_experience(result, result_path=str(_FIXTURE)),
        experience_id="pexp-test-candidate",
    )


def _invalidated_experience():
    verified = _verified_experience()
    return invalidate_experience(
        replace(verified, experience_id="pexp-test-invalidated"),
        "superseded by a new bay layout",
    )


@pytest.fixture()
def memory_database(tmp_path: Path):
    _executable(_MEMORY_ENV)
    database = tmp_path / "memory.sqlite3"
    client = AgentKernelMemoryClient(database)
    verified = _verified_experience()
    client.retain_experience(verified)
    client.retain_experience(_candidate_experience())
    client.retain_experience(_invalidated_experience())
    return database, verified


def _scene_query() -> ParkingSceneQuery:
    if _REAL_RESULT.is_file():
        return ParkingSceneQuery.from_parking_result(
            json.loads(_REAL_RESULT.read_text(encoding="utf-8"))
        )
    return ParkingSceneQuery.from_scene_context(_verified_experience().scene)


def _send(
    client: HostClient,
    request_id: str,
    capability: str,
    payload: dict,
    *,
    session_id: str | None = None,
    revision: int | None = None,
):
    return client.send(
        Request(
            request_id=request_id,
            capability_id=capability,
            payload=json.dumps(payload, separators=(",", ":")),
            session_id=session_id,
            expected_context_revision=revision,
        )
    )


def test_real_memory_retrieval_filters_unverified_records(
    memory_database,
) -> None:
    database, verified = memory_database
    result = retrieve_parking_experiences(
        _scene_query(), client=AgentKernelMemoryClient(database)
    )

    assert result.status == "matched"
    assert [m.experience.experience_id for m in result.matches] == [
        verified.experience_id
    ]
    assert result.decision_matches[0].experience.experience_status == (
        ExperienceStatus.VERIFIED
    )
    excluded = {
        item.get("experience_id"): item["reason"]
        for item in result.diagnostics["excluded"]
    }
    assert "experience_status=candidate" in excluded["pexp-test-candidate"]
    assert excluded["pexp-test-invalidated"] == "experience_status=invalidated"
    assert isinstance(result.diagnostics["index_pid"], int)
    pids = result.diagnostics["retrieval_pids"]
    assert len(pids) == 3
    assert all(pid != result.diagnostics["index_pid"] for pid in pids)
    assert len(set(pids)) == 3


def test_retrieval_excludes_a_corrupted_memory_object(memory_database) -> None:
    database, verified = memory_database
    # Add a second verified object, then corrupt only its provider content.
    second = replace(
        _verified_experience(),
        experience_id="pexp-test-corrupt",
        created_at="2026-10-31T11:00:00Z",
    )
    AgentKernelMemoryClient(database).retain_experience(second)
    ids = experience_memory_ids(second.experience_id)
    connection = sqlite3.connect(database)
    connection.execute(
        "UPDATE memory_objects SET content = X'00' WHERE object_id = ?",
        (ids.object_id,),
    )
    connection.commit()
    connection.close()

    result = retrieve_parking_experiences(
        _scene_query(), client=AgentKernelMemoryClient(database)
    )
    returned = {m.experience.experience_id for m in result.matches}
    assert verified.experience_id in returned
    assert second.experience_id not in returned
    assert any(
        item.get("experience_id") == second.experience_id
        and "retrieval_or_content_invalid" in item["reason"]
        for item in result.diagnostics["excluded"]
    )


def test_retrieval_excludes_a_metadata_content_mismatch(memory_database) -> None:
    database, verified = memory_database
    second = replace(
        _verified_experience(),
        experience_id="pexp-test-mismatch",
        created_at="2026-10-31T11:30:00Z",
    )
    ids = experience_memory_ids(second.experience_id)
    # Store second's metadata with the verified experience's content under
    # second's identities. The host accepts the write; retrieval must reject
    # the inconsistent record rather than trust the metadata label.
    AgentKernelMemoryClient(database)._run(
        {
            "command": "retain",
            "db_path": str(database),
            "entry_id": ids.entry_id,
            "domain_id": ids.domain_id,
            "object_id": ids.object_id,
            "domain_name": "vln.parking.experience",
            "domain_metadata": {},
            "object_metadata": second.to_memory_metadata(),
            "content": verified.canonical_json(),
            "if_exists": "error",
        }
    )
    result = retrieve_parking_experiences(
        _scene_query(), client=AgentKernelMemoryClient(database)
    )
    assert verified.experience_id in {
        match.experience.experience_id for match in result.matches
    }
    assert any(
        item.get("experience_id") == second.experience_id
        and "retrieval_or_content_invalid" in item["reason"]
        for item in result.diagnostics["excluded"]
    )


def test_retrieval_excludes_an_unsupported_experience_schema(
    memory_database,
) -> None:
    database, _ = memory_database
    template = _verified_experience()
    incompatible = replace(
        template,
        experience_id="pexp-test-schema",
        created_at="2026-10-31T11:45:00Z",
    )
    ids = experience_memory_ids(incompatible.experience_id)
    AgentKernelMemoryClient(database)._run(
        {
            "command": "retain",
            "db_path": str(database),
            "entry_id": ids.entry_id,
            "domain_id": ids.domain_id,
            "object_id": ids.object_id,
            "domain_name": "vln.parking.experience",
            "domain_metadata": {},
            "object_metadata": incompatible.to_memory_metadata(),
            "content": json.dumps(
                {
                    "schema_version": 999,
                    "experience_id": incompatible.experience_id,
                },
                sort_keys=True,
                separators=(",", ":"),
            ),
            "if_exists": "error",
        }
    )
    result = retrieve_parking_experiences(
        _scene_query(), client=AgentKernelMemoryClient(database)
    )
    assert any(
        item.get("experience_id") == incompatible.experience_id
        and "retrieval_or_content_invalid" in item["reason"]
        for item in result.diagnostics["excluded"]
    )


def test_new_session_injects_experience_and_advances_context_revision(
    memory_database,
) -> None:
    host_exe = _executable(_HOST_ENV)
    database, verified = memory_database
    retrieval = retrieve_parking_experiences(
        _scene_query(), client=AgentKernelMemoryClient(database)
    )
    assert retrieval.status == "matched"

    with HostClient([host_exe], env=_harness()._host_env(None)) as client:
        created = _send(
            client, "create", "session.create", {"session_id": "cap09a02-s1"}
        )
        assert created.ok is True and created.context_revision == 0
        parking = _send(
            client,
            "parking",
            "session.context.update",
            {
                "parking": {
                    "current_stage": "GOAL_UNDERSTANDING",
                    "completed_stages": ["TARGET_BINDING"],
                    "target": {"bay_id": "bay03", "slot_node_id": "park_slot"},
                },
                "kind": "stage_transition",
                "status": "running",
            },
            session_id="cap09a02-s1",
            revision=0,
        )
        assert parking.ok is True and parking.context_revision == 1

        injection = inject_historical_experience(
            client, "cap09a02-s1", retrieval, request_id_prefix="cap09a02"
        )
        assert injection.injected is True
        assert injection.error is None
        assert injection.context_revision_before == 1
        assert injection.context_revision_after == 2
        assert injection.experience_ids == (verified.experience_id,)

        current = _send(
            client,
            "get",
            "session.get",
            {"session_id": "cap09a02-s1"},
            session_id="cap09a02-s1",
        )
        assert current.ok is True and current.context_revision == 2
        context = current.context_after
        parking_after = context["domain"]["parking"]
        assert parking_after["current_stage"] == "GOAL_UNDERSTANDING"
        assert parking_after["completed_stages"] == ["TARGET_BINDING"]
        assert parking_after["target"] == {
            "bay_id": "bay03",
            "slot_node_id": "park_slot",
        }
        block = parking_after["historical_experience"]
        assert block["source"] == "agent_kernel_memory"
        assert block["retrieval_status"] == "matched"
        assert block["experiences"][0]["experience_id"] == verified.experience_id
        assert context["history"][-1]["kind"] == "experience_retrieval"

        closed = _send(
            client,
            "close",
            "session.close",
            {"session_id": "cap09a02-s1"},
            session_id="cap09a02-s1",
        )
        assert closed.ok is True
        assert closed.session_state == "DESTROYED"


def test_stage_transition_preserves_historical_experience(memory_database) -> None:
    host_exe = _executable(_HOST_ENV)
    database, verified = memory_database
    retrieval = retrieve_parking_experiences(
        _scene_query(), client=AgentKernelMemoryClient(database)
    )

    with HostClient([host_exe], env=_harness()._host_env(None)) as client:
        created = _send(
            client, "create-p", "session.create", {"session_id": "cap09a03-p"}
        )
        assert created.ok is True and created.context_revision == 0
        injection = inject_historical_experience(
            client, "cap09a03-p", retrieval, request_id_prefix="cap09a03p"
        )
        assert injection.injected is True
        revision = injection.context_revision_after

        transition = _send(
            client,
            "stage-p",
            "session.context.update",
            {
                "parking": {
                    "current_stage": "APPROACH",
                    "completed_stages": ["GOAL_UNDERSTANDING", "TARGET_BINDING"],
                    "target": {"bay_id": "bay03", "slot_node_id": "park_slot"},
                },
                "kind": "stage_transition",
                "status": "running",
            },
            session_id="cap09a03-p",
            revision=revision,
        )
        assert transition.ok is True
        assert transition.context_revision == revision + 1
        parking = transition.context_after["domain"]["parking"]
        assert parking["current_stage"] == "APPROACH"
        assert parking["completed_stages"] == [
            "GOAL_UNDERSTANDING",
            "TARGET_BINDING",
        ]
        assert parking["target"] == {
            "bay_id": "bay03",
            "slot_node_id": "park_slot",
        }
        block = parking["historical_experience"]
        assert block["experiences"][0]["experience_id"] == verified.experience_id


def test_no_match_does_not_change_the_session_context(memory_database) -> None:
    host_exe = _executable(_HOST_ENV)
    database, _ = memory_database
    no_match_query = ParkingSceneQuery(
        map_name="Carla/Maps/DifferentMap",
        target_type="parking_bay",
        parking_type=None,
        obstacle_condition={},
        environment_features={},
    )
    retrieval = retrieve_parking_experiences(
        no_match_query, client=AgentKernelMemoryClient(database)
    )
    assert retrieval.status == "no_match"

    with HostClient([host_exe], env=_harness()._host_env(None)) as client:
        created = _send(
            client, "create-nm", "session.create", {"session_id": "cap09a02-nm"}
        )
        assert created.context_revision == 0
        injection = inject_historical_experience(
            client, "cap09a02-nm", retrieval, request_id_prefix="cap09a02nm"
        )
        assert injection.injected is False
        assert injection.retrieval_status == "no_match"
        current = _send(
            client,
            "get-nm",
            "session.get",
            {"session_id": "cap09a02-nm"},
            session_id="cap09a02-nm",
        )
        assert current.context_revision == 0
        assert "historical_experience" not in (
            current.context_after.get("domain", {}).get("parking", {})
        )


def test_memory_unavailable_does_not_change_the_session(tmp_path) -> None:
    host_exe = _executable(_HOST_ENV)
    memory = AgentKernelMemoryClient(
        tmp_path / "missing.sqlite3", executable=tmp_path / "missing-host"
    )
    retrieval = retrieve_parking_experiences(_scene_query(), client=memory)
    assert retrieval.status == "memory_unavailable"

    with HostClient([host_exe], env=_harness()._host_env(None)) as client:
        created = _send(
            client, "create-u", "session.create", {"session_id": "cap09a03-u"}
        )
        assert created.context_revision == 0
        injection = inject_historical_experience(
            client, "cap09a03-u", retrieval, request_id_prefix="cap09a03u"
        )
        assert injection.injected is False
        assert injection.retrieval_status == "memory_unavailable"
        current = _send(
            client,
            "get-u",
            "session.get",
            {"session_id": "cap09a03-u"},
            session_id="cap09a03-u",
        )
        assert current.context_revision == 0
        assert "historical_experience" not in (
            current.context_after.get("domain", {}).get("parking", {})
        )


def test_closed_session_injection_is_not_reported_as_success(
    memory_database,
) -> None:
    host_exe = _executable(_HOST_ENV)
    database, _ = memory_database
    retrieval = retrieve_parking_experiences(
        _scene_query(), client=AgentKernelMemoryClient(database)
    )

    with HostClient([host_exe], env=_harness()._host_env(None)) as client:
        _send(client, "create-c", "session.create", {"session_id": "cap09a02-c"})
        _send(
            client,
            "close-c",
            "session.close",
            {"session_id": "cap09a02-c"},
            session_id="cap09a02-c",
        )
        injection = inject_historical_experience(
            client, "cap09a02-c", retrieval, request_id_prefix="cap09a02c"
        )
        assert injection.injected is False
        assert injection.error


def test_final_planner_prompt_contains_experience_and_keeps_current_observation(
    memory_database,
) -> None:
    host_exe = _executable(_HOST_ENV)
    database, verified = memory_database
    retrieval = retrieve_parking_experiences(
        _scene_query(), client=AgentKernelMemoryClient(database)
    )
    harness = _harness()
    image = Path(tempfile.mkdtemp()) / "frame.png"
    image.write_bytes(b"current-visual-frame")

    with harness._fake_planner_bridge(["RAW-ONE", "RAW-TWO", "RAW-THREE"]) as (
        endpoint,
        backend,
    ):
        with HostClient(
            [host_exe], env=harness._host_env(endpoint)
        ) as client:
            created = harness._control(
                client,
                "create-plan",
                "session.create",
                {"session_id": "cap09a02-plan"},
            )
            assert created.ok is True and created.context_revision == 0
            injection = inject_historical_experience(
                client, "cap09a02-plan", retrieval,
                request_id_prefix="cap09a02plan",
            )
            assert injection.injected is True
            revision = injection.context_revision_after

            first = harness._plan(
                client,
                request_id="plan-1",
                session_id="cap09a02-plan",
                revision=revision,
                image_path=str(image),
                instruction="CURRENT VISUAL TASK",
                domain={"parking": {"current_stage": "GOAL_UNDERSTANDING"}},
            )
            assert first.ok is True
            prompt = backend.calls[0]["instruction"]
            assert backend.calls[0]["image_path"] == str(image)
            assert verified.experience_id in prompt
            assert (
                verified.verification.verifier_result["result_sha256"] in prompt
            )
            assert (
                verified.verification.completion_gate_result["decision_id"]
                in prompt
            )
            assert "CURRENT VISUAL TASK" in prompt
            assert "Historical verified experience is reference information only" in prompt
            assert "历史经验从不授权车辆运动" in prompt
            output = json.loads(first.output)
            assert output["context_selection"]["historical_experience"][
                "retrieval_status"
            ] == "matched"
            assert output["context_selection"]["historical_experience"][
                "experiences"
            ][0]["experience_id"] == verified.experience_id
            assert first.context_after["domain"]["parking"][
                "historical_experience"
            ]["experiences"][0]["experience_id"] == verified.experience_id

            second = harness._plan(
                client,
                request_id="plan-2",
                session_id="cap09a02-plan",
                revision=first.context_revision,
                image_path=str(image),
                instruction="SECOND CURRENT TASK",
                domain={"parking": {"current_stage": "TARGET_BINDING"}},
            )
            assert second.ok is True
            assert verified.experience_id in backend.calls[1]["instruction"]
            assert second.context_after["domain"]["parking"][
                "historical_experience"
            ]["experiences"][0]["experience_id"] == verified.experience_id

    with harness._fake_planner_bridge(["RAW-PLAIN"]) as (endpoint, backend):
        with HostClient(
            [host_exe], env=harness._host_env(endpoint)
        ) as client:
            harness._control(
                client,
                "create-plain",
                "session.create",
                {"session_id": "cap09a02-plain"},
            )
            plain = harness._plan(
                client,
                request_id="plain-plan",
                session_id="cap09a02-plain",
                revision=0,
                image_path=str(image),
                instruction="PLAIN CURRENT TASK",
            )
            assert plain.ok is True
            prompt = backend.calls[0]["instruction"]
            assert "PLAIN CURRENT TASK" in prompt
            assert "【历史已验证泊车经验" not in prompt
            assert verified.experience_id not in prompt
