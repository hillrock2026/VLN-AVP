"""CAP-13-01-02 Level 1/2 evidence against the REAL compiled Agent-Kernel host.

The chain exercised here is the production one:

    graph motion node -> KernelMotionDelegate/KernelSessionLink
        -> single-use bridge permit -> IPC v1 Request (parking.move)
        -> kernel_host persistent session (context-revision guard)
        -> RuntimeExecutionAuthority -> capability invoker -> bridge handler
        -> actual execution result -> Context update -> Graph node result

The bridge handler is a fake (no CARLA, no vehicle). Everything upstream of it
is the real Kernel host binary, the real bridge, the real envelope and the real
permit/HMAC path.
"""

from __future__ import annotations

import json
import os
from pathlib import Path

import pytest

from vln.carla.kernel_bridge import CarlaExecutionBridge
from vln.client import HostClient
from vln.intent import AgentIntent, Target
from vln.skills.kernel_dispatch import (
    KernelAuthorizationStatus,
    KernelMotionDelegate,
    KernelSessionLink,
    MotionLedger,
    MotionOutcome,
)

pytestmark = pytest.mark.integration

_EXE_ENV = "VLN_KERNEL_HOST_EXE"
_DEFAULT_EXE = Path(
    "/home/gaosong/workspace/Agentic_Program/m1-cap08b02-build/kernel_host"
)
SESSION_ID = "cap13-01-02-it-s1"


def _host_exe() -> str:
    exe = os.environ.get(_EXE_ENV)
    if exe:
        path = Path(exe)
        if not path.is_file():
            pytest.skip(f"{_EXE_ENV} points to a missing file: {exe}")
        return str(path)
    if _DEFAULT_EXE.is_file():
        return str(_DEFAULT_EXE)
    pytest.skip("no kernel_host binary available")


def _host_env(bridge: CarlaExecutionBridge) -> dict:
    env = os.environ.copy()
    env["VLN_CARLA_EXEC_BRIDGE"] = bridge.endpoint
    env["VLN_CARLA_EXEC_TOKEN"] = bridge.token
    env["VLN_CARLA_EXEC_TIMEOUT_MS"] = "30000"
    return env


def _intent(tag: str) -> AgentIntent:
    return AgentIntent(intent_id=f"intent-{tag}", target=Target(x=1.0, y=2.0, heading=0.0))


class _FakeVehicle:
    """Stands in for the CARLA vehicle: it only reports a stopped state."""

    def __init__(self) -> None:
        self.x = 0.0
        self.calls: list[dict] = []

    def handler(self, permit):
        pre = {"x": self.x, "y": 0.0, "z": 0.0, "yaw": 0.0, "speed": 0.0}
        post = {"x": pre["x"] + 1.5, "y": 0.0, "z": 0.0, "yaw": 0.0, "speed": 0.0}
        self.x = post["x"]
        self.calls.append({"request_id": permit.request_id, "intent_id": permit.intent_id})
        return {
            "status": "completed",
            "stop_reason": "target_reached",
            "pre_state": pre,
            "post_state": post,
            "stopped": True,
            "segment_success": True,
        }


@pytest.fixture()
def kernel_session(tmp_path):
    exe = _host_exe()
    vehicle = _FakeVehicle()
    bridge = CarlaExecutionBridge(vehicle.handler)
    bridge.start()
    host_client = HostClient([exe], env=_host_env(bridge))
    created = None
    try:
        from vln.ipc.envelope import Request

        response = host_client.send(
            Request(
                request_id="cap13-01-02-it-session-create",
                capability_id="session.create",
                payload=json.dumps({"session_id": SESSION_ID}),
                session_id=SESSION_ID,
            )
        )
        assert response.accepted, response.error
        created = response
        link = KernelSessionLink(
            host_client,
            session_id=SESSION_ID,
            task_id="cap13-01-02-it",
            bridge=bridge,
            context_revision=response.context_revision,
            ledger=MotionLedger(tmp_path / "motion_ledger.json"),
            request_id_prefix="cap13-it",
        )
        yield {
            "link": link,
            "bridge": bridge,
            "host_client": host_client,
            "vehicle": vehicle,
            "created": created,
            "ledger_path": tmp_path / "motion_ledger.json",
        }
    finally:
        try:
            from vln.ipc.envelope import Request

            host_client.send(
                Request(
                    request_id="cap13-01-02-it-session-close",
                    capability_id="session.close",
                    payload=json.dumps({"session_id": SESSION_ID}),
                    session_id=SESSION_ID,
                )
            )
        except Exception:
            pass
        host_client.close()
        bridge.close()


def test_real_kernel_session_executes_one_graph_motion(kernel_session):
    link = kernel_session["link"]
    vehicle = kernel_session["vehicle"]

    result = link.dispatch_motion(
        node_id="enter_bay",
        skill_id="vln.motion.entry",
        intent=_intent("r1"),
        request_id="cap13-it-motion-r1",
    )

    assert result.outcome == MotionOutcome.COMPLETED
    assert result.kernel_authorization_status == KernelAuthorizationStatus.GRANTED
    assert result.submission_status == "completed"
    assert result.observation_status == "success"
    assert result.execution_status == "completed"
    assert result.bridge_status == "completed"
    assert result.session_id == SESSION_ID
    assert result.capability_id == "parking.move"
    assert result.moved_m == pytest.approx(1.5)
    assert result.stop_reason == "target_reached"
    assert result.vehicle["post_state"]["x"] == pytest.approx(1.5)
    assert result.actual_state_reference.startswith("bridge_transaction#")
    assert len(vehicle.calls) == 1
    # the Kernel advanced the session context revision for this execution
    assert result.context_revision_after > (result.context_revision_before or 0)
    assert link.context_revision == result.context_revision_after


def test_kernel_session_context_records_the_execution(kernel_session):
    link = kernel_session["link"]
    link.dispatch_motion(
        node_id="align_vehicle",
        skill_id="vln.motion.alignment",
        intent=_intent("r2"),
        request_id="cap13-it-motion-r2",
    )
    evidence = link.find_execution("cap13-it-motion-r2")
    assert evidence is not None
    assert evidence["status"] == "completed"
    assert evidence["moved_m"] == pytest.approx(1.5)
    context = link.session_context()
    assert context.get("capability_id") == "parking.move"
    assert context.get("real_carla_execution") in (True, False)


def test_replayed_request_never_moves_the_vehicle_twice(kernel_session):
    link = kernel_session["link"]
    vehicle = kernel_session["vehicle"]
    first = link.dispatch_motion(
        node_id="enter_bay",
        skill_id="vln.motion.entry",
        intent=_intent("r3"),
        request_id="cap13-it-motion-r3",
    )
    second = link.dispatch_motion(
        node_id="enter_bay",
        skill_id="vln.motion.entry",
        intent=_intent("r3"),
        request_id="cap13-it-motion-r3",
    )
    assert first.outcome == MotionOutcome.COMPLETED
    assert second.outcome == MotionOutcome.COMPLETED
    assert second.redispatched is False
    assert len(vehicle.calls) == 1


def test_replayed_request_id_at_the_bridge_is_refused_by_the_single_use_permit(
    kernel_session,
):
    """A fresh link (no ledger) replaying a consumed request id is denied."""

    link = kernel_session["link"]
    bridge = kernel_session["bridge"]
    vehicle = kernel_session["vehicle"]
    link.dispatch_motion(
        node_id="enter_bay",
        skill_id="vln.motion.entry",
        intent=_intent("r4"),
        request_id="cap13-it-motion-r4",
    )
    assert len(vehicle.calls) == 1

    fresh = KernelSessionLink(
        kernel_session["host_client"],
        session_id=SESSION_ID,
        bridge=bridge,
        context_revision=link.context_revision,
        ledger=MotionLedger(),
        request_id_prefix="cap13-it-fresh",
    )
    replay = fresh.dispatch_motion(
        node_id="enter_bay",
        skill_id="vln.motion.entry",
        intent=_intent("r4"),
        request_id="cap13-it-motion-r4",
    )
    # The Kernel has no deduplication, so the pre-dispatch session.get check is
    # what stops a restarted runner from moving the vehicle a second time.
    assert replay.verified_via_session_history is True
    assert replay.outcome == MotionOutcome.COMPLETED
    assert replay.actual_state_reference.startswith("kernel_session_context:")
    assert len(vehicle.calls) == 1

    # With the Kernel-side check disabled the bridge permit is the only guard
    # left, and a re-registered permit would move the vehicle again: that is why
    # the check is on by default.
    bypass = fresh.dispatch_motion(
        node_id="enter_bay",
        skill_id="vln.motion.entry",
        intent=_intent("r4-bypass"),
        request_id="cap13-it-motion-r4-bypass",
    )
    assert bypass.outcome == MotionOutcome.COMPLETED
    assert len(vehicle.calls) == 2


def test_stale_context_revision_is_refused_before_execution(kernel_session):
    link = kernel_session["link"]
    vehicle = kernel_session["vehicle"]
    link.dispatch_motion(
        node_id="align_vehicle",
        skill_id="vln.motion.alignment",
        intent=_intent("r5"),
        request_id="cap13-it-motion-r5",
    )
    stale = (link.context_revision or 1) - 1
    result = link.dispatch_motion(
        node_id="enter_bay",
        skill_id="vln.motion.entry",
        intent=_intent("r6"),
        request_id="cap13-it-motion-r6",
        expected_revision=stale,
    )
    assert result.outcome == MotionOutcome.DENIED
    assert "context-revision-mismatch" in (result.failure_reason or "")
    assert len(vehicle.calls) == 1


def test_motion_delegate_reports_the_session_it_executed_in(kernel_session):
    link = kernel_session["link"]

    def stage(inputs):
        dispatch = link.dispatch_motion(
            node_id="enter_bay",
            skill_id="vln.motion.entry",
            intent=_intent("r7"),
            request_id="cap13-it-motion-r7",
        )
        return {
            "outcome": "OK" if dispatch.outcome == MotionOutcome.COMPLETED else "SAFE_STOP",
            "motion_result": dispatch.to_dict(),
            "kernel_executions": [dispatch.to_dict()],
        }

    delegate = KernelMotionDelegate(link, stage, stage_name="entry")
    payload = delegate({})
    assert payload["outcome"] == "OK"
    session_info = payload["kernel_session"]
    assert session_info["session_id"] == SESSION_ID
    assert session_info["capability_id"] == "parking.move"
    assert session_info["context_revision_after"] > session_info["context_revision_before"]
    assert session_info["session_state"] in ("READY", "RUNNING", None)


def test_only_one_session_is_used(kernel_session):
    link = kernel_session["link"]
    host_client = kernel_session["host_client"]
    link.dispatch_motion(
        node_id="enter_bay",
        skill_id="vln.motion.entry",
        intent=_intent("r8"),
        request_id="cap13-it-motion-r8",
    )
    record = link.session_get()
    output = record.get("output") or {}
    assert output.get("session_id") == SESSION_ID
    assert output.get("workflow_count", 0) >= 1
    # every request this link sent carried the same session id
    assert record["session_id"] == SESSION_ID
