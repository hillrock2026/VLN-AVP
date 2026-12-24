"""CAP-18.03-08-40A-R1: production authorization type-boundary tests."""

from __future__ import annotations

import importlib.util
import json
import math
import sys
import types
from contextlib import contextmanager
from datetime import datetime, timedelta, timezone
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import entry_maneuvers as em
from vln.carla.deterministic_cache import current_cache
from vln.carla.entry_route import route_geometry_audit
from vln.carla.entry_scene import bay03_entry_route
from vln.parking.alignment import AlignmentAuthorization, alignment_authorization_from_metadata
from vln.parking.entry import EntryBudget, EntryTolerances
from vln.parking.entry_restaging import ENTRY_RESTAGING_TASK_ID

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = REPO_ROOT / "scripts"
FAR_OBSTACLES = ((100.0, 100.0), (101.0, 100.0), (100.0, 101.0))
FIXED_POSE = (-4.0, -17.2, math.radians(-90.0))


def _load_test_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


CAP08 = _load_test_module(
    "cap40a_r1_alignment_recovery_fixtures",
    REPO_ROOT / "tests" / "vln" / "test_cap18_03_08_08_alignment_recovery.py",
)

_LIVE_SCRIPT_DEPENDENCIES = (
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
def _load_live_parking():
    saved = {}
    for name in ("carla", *_LIVE_SCRIPT_DEPENDENCIES):
        saved[name] = sys.modules.get(name)
    sys.modules["carla"] = types.ModuleType("carla")
    for name in _LIVE_SCRIPT_DEPENDENCIES:
        sys.modules[name] = types.ModuleType(name)
    module_name = "carla_cap08c02_live_parking_r1_under_test"
    try:
        spec = importlib.util.spec_from_file_location(
            module_name,
            SCRIPTS / "carla_cap08c02_live_parking.py",
        )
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


class _Sensor:
    def __init__(self):
        self.callback = None
        self.stopped = False
        self.destroyed = False

    def listen(self, callback):
        self.callback = callback

    def stop(self):
        self.stopped = True

    def destroy(self):
        self.destroyed = True


class _Session:
    def __init__(self):
        self.actors = []
        self.spawned = []
        self.world = SimpleNamespace(
            get_blueprint_library=lambda: SimpleNamespace(
                find=lambda role: SimpleNamespace(
                    set_attribute=lambda *args, **kwargs: None
                )
            ),
            spawn_actor=self._spawn_actor,
            get_snapshot=lambda: SimpleNamespace(frame=0),
        )

    def _spawn_actor(self, blueprint, transform, attach_to=None):
        sensor = _Sensor()
        self.spawned.append(sensor)
        return sensor


def _metadata(target, **overrides):
    identity = {
        "task_id": overrides.pop("task_id", ENTRY_RESTAGING_TASK_ID),
        "target_id": overrides.pop("target_id", target.target_id),
        "bay_id": overrides.pop("bay_id", target.bay_id),
        "slot_node_id": overrides.pop("slot_node_id", target.slot_node_id),
        "approach_node_id": overrides.pop(
            "approach_node_id", target.approach_node_id
        ),
    }
    metadata = {
        "schema": "vln.parking.alignment_authorization.v1",
        "skill": "vln.parking.alignment",
        "authorization_id": "a" * 64,
        "task_id": identity["task_id"],
        "target_id": identity["target_id"],
        "bay_id": identity["bay_id"],
        "slot_node_id": identity["slot_node_id"],
        "approach_node_id": identity["approach_node_id"],
        "entry_authorization_id": "b" * 64,
        "entry_observation_image_hashes": ["hash-a", "hash-b"],
        "decision": "ALIGNMENT_AUTHORIZED",
        "reason": "cap40a-r1 fixture",
        "created_at": "2026-01-01T00:00:00+00:00",
        "expires_at": "2099-01-01T00:00:00+00:00",
        "consumed_at": "2026-01-01T00:00:01+00:00",
        "revoked": False,
        "stage_scope": "ALIGNMENT",
        "permits_alignment": True,
        "permits_entry": False,
        "permits_parking_arc": False,
        "executes_motion": False,
        "single_use": True,
        "budget": {
            "max_rounds": 4,
            "max_phase_distance_m": 1.3,
            "max_total_distance_m": 6.0,
            "max_phase_sim_seconds": 25.0,
            "reverse_speed_cap_mps": 0.15,
            "forward_speed_cap_mps": 0.12,
        },
        "target_definition": dict(identity),
    }
    metadata.update(overrides)
    return metadata


def _eligible_entry_result():
    return {
        "decision": "ENTRY_REJECTED",
        "entry_completed": False,
        "kernel_executions": 0,
        "entry_staging_suggestion": {
            "status": "EXECUTABLE_STAGING_FOUND",
            "selected": {
                "pose": {"x": -3.4, "y": -16.19, "yaw_deg": -90.0},
                "candidate_id": "ARC_ADAPTIVE_SOLVED_R5.110",
                "route_length_m": 9.0,
                "required_steer_deg": 30.0,
            },
        },
    }


def _run_entry_restaging(
    live,
    align03,
    monkeypatch,
    tmp_path,
    authorization_metadata,
    *,
    host_session_id="cap40a-r1-session",
):
    session = _Session()
    target = CAP08._RelocatableTarget()
    measure_calls = []
    recovery_calls = []

    def fake_measure(session_arg, ego_arg, target_arg):
        measure_calls.append((session_arg, ego_arg, target_arg))
        return (
            SimpleNamespace(to_metadata=lambda: {"pose": "fixture"}),
            {
                "x": 0.0,
                "y": 0.0,
                "yaw_deg": 0.0,
                "yaw_rad": 0.0,
                "speed": 0.0,
                "frame": 0,
            },
            [],
        )

    def fake_recovery(**kwargs):
        recovery_calls.append(kwargs)
        return {
            "ok": False,
            "reason": "capture_fixture",
            "record": {},
            "target": kwargs["target"],
        }

    monkeypatch.setattr(align03, "_measure", fake_measure)
    monkeypatch.setattr(
        align03, "make_alignment_handler", lambda **kwargs: (lambda p: {})
    )
    monkeypatch.setattr(
        align03, "_execute_wide_reposition_recovery", fake_recovery
    )
    live.align03 = align03
    live.carla = SimpleNamespace(Transform=lambda: object())
    live.session01 = SimpleNamespace(
        _write_json=lambda path, payload: path.write_text(
            json.dumps(payload), encoding="utf-8"
        ),
        _context_payload=lambda state: {"state": dict(state)},
    )
    record = live._run_entry_restaging(
        session=session,
        ego=object(),
        host_client=None,
        bridge=None,
        binding=None,
        binding_path="",
        target=target,
        entry_result=_eligible_entry_result(),
        entry_dir=tmp_path / "entry",
        host_session_id=host_session_id,
        host_context_revision=1,
        collision_events=[],
        state={"x": 0.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0},
        approach_live={},
        out_dir=tmp_path / "restaging",
        authorization_metadata=authorization_metadata,
        args=SimpleNamespace(host="127.0.0.1", port=2000),
        kernel_host="kernel_host",
        after_entry=None,
    )
    return record, target, session, measure_calls, recovery_calls


def _recovery_stubs(align03, monkeypatch, target, probe, *, mutate_auth=None):
    session, ego = CAP08._session(align03, dx=0.0)
    evidence = SimpleNamespace(
        support_envelope_deg=31.0,
        source_id="cap40a-r1-fixture",
        captured_at=datetime.now(timezone.utc).isoformat(),
    )

    def fake_evaluate(*args, **kwargs):
        captured = datetime.now(timezone.utc).isoformat()
        return SimpleNamespace(
            valid=True,
            live_eligible=True,
            reasons=(),
            captured_at=captured,
            max_age_s=1800.0,
            policy_id="cap40a-r1-fixture",
            to_metadata=lambda: {
                "valid": True,
                "live_eligible": True,
                "reasons": [],
            },
        )

    monkeypatch.setattr(
        align03,
        "_fresh_steering_evidence",
        lambda **kwargs: (evidence, {"source": "fixture"}),
    )
    monkeypatch.setattr(
        align03, "evaluate_steering_evidence_validity", fake_evaluate
    )

    def builder_stub(**kwargs):
        probe["builder_calls"] = probe.get("builder_calls", 0) + 1
        probe["cache"] = current_cache()
        route, audit = bay03_entry_route(
            task_id="cap40a-r1",
            actual_pose=FIXED_POSE,
            obstacle_points=FAR_OBSTACLES,
        )
        second = route_geometry_audit(route)
        probe["audit_equal"] = audit == second
        return route, audit

    def staging_stub(**kwargs):
        probe["staging_calls"] = probe.get("staging_calls", 0) + 1
        return {
            "status": "EXECUTABLE_STAGING_FOUND",
            "poses_checked": 1,
            "executable_pose_count": 1,
            "candidates": [
                {
                    "pose": {"x": 0.0, "y": 0.0, "yaw_deg": 0.0},
                    "candidate_id": "R1_CAND",
                    "family": "TEST",
                    "required_steer_deg": 5.0,
                    "route_length_m": 9.0,
                    "distance_from_current_m": 1.0,
                    "margins": {},
                    "heading_delta_deg": 0.0,
                }
            ],
            "candidates_returned": 1,
            "candidate_capacity": None,
            "candidates_truncated": False,
            "selector_invocations": 1,
            "rejections": [],
            "rejected_pose_count": 0,
            "search_bounds": {},
        }

    maneuver = SimpleNamespace(
        to_metadata=lambda: {"maneuver_id": "r1-maneuver"},
        points=((0.0, 0.0), (0.0, 1.0)),
    )
    plan = SimpleNamespace(
        to_metadata=lambda: {"maneuver_id": "r1-maneuver"},
        selected=SimpleNamespace(maneuver=maneuver),
    )
    candidate = SimpleNamespace(
        row={
            "pose": {"x": 0.0, "y": 0.0, "yaw_deg": 0.0},
            "candidate_id": "R1_CAND",
            "route_length_m": 9.0,
            "required_steer_deg": 5.0,
            "source": "nominal",
        },
        plan=plan,
        pose=(0.0, 0.0, 0.0),
        joint=SimpleNamespace(status="ROBUST_EXECUTABLE"),
    )

    def selection_stub(**kwargs):
        probe["selection_calls"] = probe.get("selection_calls", 0) + 1
        if mutate_auth is not None:
            mutate_auth()
        return SimpleNamespace(
            status="ROBUST_EXECUTABLE",
            robust=True,
            termination_reason="robust_found",
            robust_candidates=(candidate,),
            selected=None,
            to_metadata=lambda: {
                "status": "ROBUST_EXECUTABLE",
                "robust": True,
                "selected": None,
                "robust_candidates": ["R1_CAND"],
            },
        )

    monkeypatch.setitem(
        align03.ENTRY_ROUTE_SELECTORS,
        (target.bay_id, target.slot_node_id),
        builder_stub,
    )
    monkeypatch.setattr(
        align03, "find_executable_entry_staging_pose", staging_stub
    )
    monkeypatch.setattr(align03, "select_robust_staging", selection_stub)
    monkeypatch.setattr(
        align03,
        "build_reposition_phases",
        lambda maneuver_arg: [SimpleNamespace(to_metadata=lambda: {"p": 0})],
    )
    monkeypatch.setattr(
        align03, "_reposition_preflight", lambda **kwargs: {"ok": True}
    )
    monkeypatch.setattr(
        align03,
        "execute_reposition_plan",
        lambda **kwargs: (_ for _ in ()).throw(
            AssertionError("execution must be blocked by authorization gate")
        ),
    )
    return session, ego


def _run_recovery_to_pre_execution(
    align03, monkeypatch, tmp_path, authorization, *, mutate_auth=None
):
    target = CAP08._RelocatableTarget()
    probe = {}
    session, ego = _recovery_stubs(
        align03, monkeypatch, target, probe, mutate_auth=mutate_auth
    )
    result = align03._execute_wide_reposition_recovery(
        session=session,
        ego=ego,
        target=target,
        binding=None,
        authorization=authorization,
        out_dir=tmp_path,
        measurement=SimpleNamespace(to_metadata=lambda: {}),
        state={"x": 0.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0},
        samples=[],
        collision_events=[],
        round_records=[],
        all_trace_poses=[],
        host_client=None,
        bridge=CAP08._FakeBridge(),
        alignment_handler=lambda permit: {},
        max_attempts=1,
        region_margin_m=0.0,
        max_lateral_worsening_m=None,
    )
    return result, probe, target


def test_valid_production_dict_metadata_is_converted_before_recovery(
    monkeypatch, tmp_path
):
    with CAP08._load_align("r1_valid_metadata") as align03:
        with _load_live_parking() as live:
            target = CAP08._RelocatableTarget()
            metadata = json.loads(json.dumps(_metadata(target)))
            record, target, session, measure_calls, recovery_calls = (
                _run_entry_restaging(
                    live, align03, monkeypatch, tmp_path, metadata
                )
            )
    assert len(measure_calls) == 1
    assert len(recovery_calls) == 1
    authorization = recovery_calls[0]["authorization"]
    assert isinstance(authorization, AlignmentAuthorization)
    assert not isinstance(authorization, dict)
    assert authorization.authorization_id == metadata["authorization_id"]
    assert authorization.task_id == ENTRY_RESTAGING_TASK_ID
    assert authorization.target_id == target.target_id
    assert authorization.bay_id == target.bay_id
    assert authorization.slot_node_id == target.slot_node_id
    assert authorization.approach_node_id == target.approach_node_id
    assert authorization.is_active(
        task_id=ENTRY_RESTAGING_TASK_ID,
        target_id=target.target_id,
        bay_id=target.bay_id,
        slot_node_id=target.slot_node_id,
        approach_node_id=target.approach_node_id,
    )
    assert record["authorization"]["object_type"] == "AlignmentAuthorization"
    assert record["status"] == "SAFE_STOP"
    assert record["reason"] == "capture_fixture"


@pytest.mark.parametrize(
    "mutation",
    [
        "missing",
        "none",
        "raw_dict",
        "malformed",
        "missing_field",
        "expired",
        "revoked",
        "task_mismatch",
        "target_mismatch",
        "target_definition_mismatch",
        "wrong_schema",
        "blank_session",
    ],
)
def test_invalid_metadata_fails_closed_before_restaging_planning(
    monkeypatch, tmp_path, mutation
):
    with CAP08._load_align(f"r1_invalid_{mutation}") as align03:
        with _load_live_parking() as live:
            target = CAP08._RelocatableTarget()
            metadata = _metadata(target)
            session_id = "cap40a-r1-session"
            if mutation == "missing":
                authorization_metadata = None
            elif mutation == "none":
                authorization_metadata = {}
            elif mutation == "raw_dict":
                authorization_metadata = {"active": True}
            elif mutation == "malformed":
                authorization_metadata = "not-a-mapping"
            elif mutation == "missing_field":
                metadata.pop("task_id")
                authorization_metadata = metadata
            elif mutation == "expired":
                metadata.update(
                    {
                        "created_at": "2026-01-01T00:00:00+00:00",
                        "expires_at": "2026-01-01T00:01:00+00:00",
                        "consumed_at": "2026-01-01T00:00:01+00:00",
                    }
                )
                authorization_metadata = metadata
            elif mutation == "revoked":
                metadata["revoked"] = True
                authorization_metadata = metadata
            elif mutation == "task_mismatch":
                metadata["task_id"] = "other-task"
                metadata["target_definition"]["task_id"] = "other-task"
                authorization_metadata = metadata
            elif mutation == "target_mismatch":
                metadata["target_id"] = "bay11"
                metadata["target_definition"]["target_id"] = "bay11"
                authorization_metadata = metadata
            elif mutation == "target_definition_mismatch":
                metadata["target_definition"]["bay_id"] = "bay11"
                authorization_metadata = metadata
            elif mutation == "wrong_schema":
                metadata["schema"] = "vln.parking.alignment_authorization.v0"
                authorization_metadata = metadata
            elif mutation == "blank_session":
                authorization_metadata = metadata
                session_id = "   "
            else:
                raise AssertionError(mutation)
            record, target, session, measure_calls, recovery_calls = (
                _run_entry_restaging(
                    live,
                    align03,
                    monkeypatch,
                    tmp_path,
                    authorization_metadata,
                    host_session_id=session_id,
                )
            )
    assert record["ok"] is False
    assert record["status"] == "SAFE_STOP"
    assert record["failure_class"] == "AUTHORIZATION"
    assert str(record["reason"]).startswith(
        "entry_restaging_authorization_invalid:"
    )
    assert measure_calls == []
    assert recovery_calls == []
    assert session.spawned == []
    assert not (tmp_path / "restaging").exists()


@pytest.mark.parametrize("mutation", ["expire_during_planning", "revoke_during_planning"])
def test_cache_hit_does_not_bypass_pre_execution_authorization_gate(
    monkeypatch, tmp_path, mutation
):
    with CAP08._load_align(f"r1_cache_auth_{mutation}") as align03:
        target = CAP08._RelocatableTarget()
        authorization = alignment_authorization_from_metadata(_metadata(target))
        assert authorization.is_active(
            task_id=align03.TASK_ID,
            target_id=target.target_id,
            bay_id=target.bay_id,
            slot_node_id=target.slot_node_id,
            approach_node_id=target.approach_node_id,
        )

        def mutate():
            if mutation == "expire_during_planning":
                object.__setattr__(
                    authorization, "expires_at", "2026-01-01T00:00:00+00:00"
                )
            else:
                object.__setattr__(authorization, "revoked", True)

        result, probe, target = _run_recovery_to_pre_execution(
            align03,
            monkeypatch,
            tmp_path,
            authorization,
            mutate_auth=mutate,
        )
    assert result["ok"] is False
    assert result["reason"] == "alignment_authorization_inactive"
    assert result["record"]["authorization_gate"] == "pre_execution"
    assert probe["builder_calls"] == 1
    assert probe["staging_calls"] == 1
    assert probe["selection_calls"] == 1
    assert probe["audit_equal"] is True
    assert result["record"]["deterministic_cache"]["hits"] >= 1
    assert current_cache() is None


@pytest.mark.parametrize("case", ["none", "dict", "unknown", "missing_is_active", "raising_is_active"])
def test_recovery_internal_authorization_guard_rejects_non_real_or_invalid_types(
    monkeypatch, tmp_path, case
):
    with CAP08._load_align(f"r1_internal_{case}") as align03:
        target = CAP08._RelocatableTarget()
        if case == "none":
            authorization = None
        elif case == "dict":
            authorization = _metadata(target)
        elif case == "unknown":
            authorization = SimpleNamespace(is_active=lambda **kwargs: True)
        elif case == "missing_is_active":
            authorization = SimpleNamespace(authorization_id="a" * 64)
        else:
            base = alignment_authorization_from_metadata(_metadata(target))
            object.__setattr__(
                base,
                "is_active",
                lambda **kwargs: (_ for _ in ()).throw(
                    RuntimeError("authorization status unavailable")
                ),
            )
            authorization = base
        result, probe, _target = _run_recovery_to_pre_execution(
            align03, monkeypatch, tmp_path, authorization
        )
    assert result["ok"] is False
    assert result["reason"] == "alignment_authorization_inactive"
    assert result["record"]["authorization_gate"] == "pre_planning"
    assert probe.get("builder_calls", 0) == 0
    assert probe.get("staging_calls", 0) == 0
    assert probe.get("selection_calls", 0) == 0
    assert current_cache() is None


def test_valid_production_metadata_crosses_both_gates_through_real_recovery(
    monkeypatch, tmp_path
):
    class _ExecutionReached(Exception):
        pass

    with CAP08._load_align("r1_valid_both_gates") as align03:
        with _load_live_parking() as live:
            target = CAP08._RelocatableTarget()
            metadata = json.loads(json.dumps(_metadata(target)))
            probe = {}
            session, ego = _recovery_stubs(
                align03, monkeypatch, target, probe
            )
            session.actors = []
            session.world.get_blueprint_library = lambda: SimpleNamespace(
                find=lambda role: SimpleNamespace(
                    set_attribute=lambda *args, **kwargs: None
                )
            )
            session.world.spawn_actor = (
                lambda blueprint, transform, attach_to=None: _Sensor()
            )

            execution_calls = []

            def execution_spy(**kwargs):
                execution_calls.append(kwargs)
                raise _ExecutionReached()

            monkeypatch.setattr(
                align03, "execute_reposition_plan", execution_spy
            )
            monkeypatch.setattr(
                align03,
                "_measure",
                lambda *args, **kwargs: (
                    SimpleNamespace(to_metadata=lambda: {}),
                    {
                        "x": 0.0,
                        "y": 0.0,
                        "yaw_deg": 0.0,
                        "yaw_rad": 0.0,
                        "speed": 0.0,
                        "frame": 0,
                    },
                    [],
                ),
            )
            monkeypatch.setattr(
                align03,
                "make_alignment_handler",
                lambda **kwargs: (lambda permit: {}),
            )
            live.align03 = align03
            live.carla = SimpleNamespace(Transform=lambda: object())
            live.session01 = SimpleNamespace(
                _write_json=lambda path, payload: path.write_text(
                    json.dumps(payload), encoding="utf-8"
                ),
                _context_payload=lambda state: {"state": dict(state)},
            )
            with pytest.raises(_ExecutionReached):
                live._run_entry_restaging(
                    session=session,
                    ego=ego,
                    host_client=None,
                    bridge=None,
                    binding=None,
                    binding_path="",
                    target=target,
                    entry_result=_eligible_entry_result(),
                    entry_dir=tmp_path / "entry",
                    host_session_id="cap40a-r1-session",
                    host_context_revision=1,
                    collision_events=[],
                    state={
                        "x": 0.0,
                        "y": 0.0,
                        "yaw_rad": 0.0,
                        "speed": 0.0,
                    },
                    approach_live={},
                    out_dir=tmp_path / "restaging",
                    authorization_metadata=metadata,
                    args=SimpleNamespace(host="127.0.0.1", port=2000),
                    kernel_host="kernel_host",
                    after_entry=None,
                )
    assert len(execution_calls) == 1
    assert probe["builder_calls"] == 1
    assert probe["staging_calls"] == 1
    assert probe["selection_calls"] == 1
    assert probe["audit_equal"] is True
    assert probe["cache"].stats["hits"] >= 1
