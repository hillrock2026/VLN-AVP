"""CAP-18.03-08-24: minimal execution lifecycle safety closure.

Focused offline tests: fake CARLA / fake Host only. No Kernel session, no
production permit, no CARLA motion.
"""

from __future__ import annotations

import importlib.util
import json
import socket
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla.kernel_bridge import CarlaExecutionBridge, KernelBridgeError
from vln.carla.parking_verdict import PARKING_FOOTPRINT

REPO_ROOT = Path(__file__).resolve().parents[2]


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


A02 = _load_module(
    "cap18_03_08_24_fixtures",
    REPO_ROOT / "tests" / "vln" / "test_cap16_02_03_02a02_steering_telemetry.py",
)


def _load_align(name: str):
    return A02._load_script(
        name,
        REPO_ROOT / "scripts" / "carla_cap07b03_align.py",
        nav_constants=True,
    )


def _intent(intent_id: str = "i-1", x: float = 1.0, y: float = 2.0) -> dict:
    return {
        "contract_version": "1",
        "intent_id": intent_id,
        "action": "parking.move",
        "target": {"x": x, "y": y, "heading": 0.0},
    }


def _request(
    *,
    request_id: str = "r-1",
    intent: dict | None = None,
    token: str = "t",
) -> dict:
    intent = _intent() if intent is None else intent
    return {
        "protocol_version": "1",
        "request_id": request_id,
        "intent_id": intent["intent_id"],
        "capability_id": "parking.move",
        "token": token,
        "payload": intent,
    }


def _raw_line(request: dict) -> bytes:
    return json.dumps(request).encode("utf-8")


def _register(bridge: CarlaExecutionBridge, request: dict) -> None:
    intent = request["payload"]
    bridge.register_permit(
        request_id=request["request_id"],
        intent_id=request["intent_id"],
        target=intent["target"],
        payload=json.dumps(intent),
    )


def _result(status: str = "completed", **overrides) -> dict:
    result = {
        "status": status,
        "stop_reason": "phase_endpoint",
        "pre_state": {"x": 0.0, "y": 0.0, "speed": 0.0},
        "post_state": {"x": 1.0, "y": 0.0, "speed": 0.0},
        "stopped": True,
        "phase_success": status == "completed",
    }
    result.update(overrides)
    return result


def _fresh_stopped(_permit) -> dict:
    return {
        "stopped": True,
        "speed_mps": 0.0,
        "source": "fresh_carla_state_read",
    }


# --------------------------------------------------------------------------- #
# 1. Host timeout / error while the handler is still running
# --------------------------------------------------------------------------- #
def test_host_error_while_handler_running_is_unresolved_and_blocks_lifecycle():
    started = threading.Event()
    release = threading.Event()

    def handler(permit):
        started.set()
        assert release.wait(5.0)
        return _result()

    bridge = CarlaExecutionBridge(
        handler, token="t", stop_verifier=_fresh_stopped
    )
    request = _request(request_id="r-timeout")
    _register(bridge, request)
    responses: dict = {}

    def _run():
        responses["response"] = bridge._handle_line(_raw_line(request))

    worker = threading.Thread(target=_run, daemon=True)
    worker.start()
    assert started.wait(2.0)

    state = bridge.get_execution_state("r-timeout")
    assert state["handler_started"] is True
    assert state["handler_finished"] is False
    assert state["handler_terminated"] is False
    assert state["unresolved"] is True
    assert state["lifecycle_unresolved"] is True

    # The Host returns an error/timeout while the handler thread is active.
    noted = bridge.note_host_response(
        "r-timeout", ok=False, error="host_timeout"
    )
    assert noted["handler_terminated"] is False
    assert noted["host_failure"] == "host_timeout"
    assert noted["host_unresolved"] is True
    assert noted["unresolved"] is True

    # A Host failure is not proof of handler termination: every lifecycle
    # transition and CARLA actor cleanup is refused while it is unresolved.
    next_request = _request(request_id="r-next", intent=_intent("i-next"))
    with pytest.raises(KernelBridgeError, match="unresolved"):
        _register(bridge, next_request)
    with pytest.raises(KernelBridgeError, match="unresolved"):
        bridge.set_handler(handler)
    with pytest.raises(KernelBridgeError, match="unresolved"):
        bridge.require_no_unresolved_execution("cleanup CARLA actors")
    with pytest.raises(KernelBridgeError, match="unresolved"):
        bridge.close()

    release.set()
    worker.join(timeout=3.0)
    assert not worker.is_alive()

    final_state = bridge.get_execution_state("r-timeout")
    assert final_state["handler_finished"] is True
    assert final_state["handler_terminated"] is True
    assert final_state["stop_verified"] is True
    assert final_state["host_unresolved"] is True
    assert final_state["unresolved"] is True
    assert final_state["classification"] == "host_failure_while_handler_active"
    transaction = bridge.get_transaction("r-timeout")
    assert transaction["handler_finished"] is True
    assert transaction["stop_verified"] is True
    assert transaction["execution_unresolved"] is True
    assert transaction["execution_classification"] == (
        "host_failure_while_handler_active"
    )
    # The handler thread has terminated and stopped: the server is no longer
    # racing, so teardown is allowed.
    bridge.close()


# --------------------------------------------------------------------------- #
# 2/3. Handler completion without verified stop + next-phase prohibition
# --------------------------------------------------------------------------- #
def test_handler_completion_without_verified_stop_stays_unresolved():
    def verifier(_permit):
        return {
            "stopped": False,
            "speed_mps": 0.42,
            "source": "fresh_carla_state_read",
        }

    bridge = CarlaExecutionBridge(
        lambda permit: _result(),
        token="t",
        stop_verifier=verifier,
    )
    request = _request(request_id="r-not-stopped")
    _register(bridge, request)
    response = bridge._handle_line(_raw_line(request))

    assert response["status"] == "rejected"
    assert "stop verification" in response["reason"]
    transaction = bridge.get_transaction("r-not-stopped")
    assert transaction["handler_finished"] is True
    assert transaction["handler_terminated"] is True
    assert transaction["stop_verified"] is False
    assert transaction["execution_unresolved"] is True
    assert bridge.execution_unresolved is True

    state = bridge.get_execution_state("r-not-stopped")
    assert state["handler_finished"] is True
    assert state["stop_verified"] is False
    assert state["unresolved"] is True

    next_request = _request(request_id="r-next", intent=_intent("i-next"))
    with pytest.raises(KernelBridgeError, match="unresolved"):
        _register(bridge, next_request)
    with pytest.raises(KernelBridgeError, match="unresolved"):
        bridge.set_handler(lambda permit: _result())
    with pytest.raises(KernelBridgeError, match="unresolved"):
        bridge.require_no_unresolved_execution("cleanup CARLA actors")
    with pytest.raises(KernelBridgeError, match="unresolved"):
        bridge.close()


# --------------------------------------------------------------------------- #
# 4. Stop verifier / CARLA state-read failure
# --------------------------------------------------------------------------- #
def test_stop_verifier_exception_preserves_error_and_unresolved_state():
    def verifier(_permit):
        raise RuntimeError("carla state read failed")

    bridge = CarlaExecutionBridge(
        lambda permit: _result(),
        token="t",
        stop_verifier=verifier,
    )
    request = _request(request_id="r-read-failed")
    _register(bridge, request)
    response = bridge._handle_line(_raw_line(request))

    assert response["status"] == "rejected"
    transaction = bridge.get_transaction("r-read-failed")
    assert transaction["handler_finished"] is True
    assert transaction["stop_verified"] is False
    assert transaction["stop_verification"]["configured"] is True
    assert "carla state read failed" in (
        transaction["stop_verification"]["error"]
    )
    assert transaction["execution_unresolved"] is True
    with pytest.raises(KernelBridgeError, match="unresolved"):
        bridge.require_no_unresolved_execution("cleanup CARLA actors")


# --------------------------------------------------------------------------- #
# 4/5. Production executor: Host error while handler active; brake/state-read
# --------------------------------------------------------------------------- #
def _target():
    return SimpleNamespace(
        bay_id="bay03",
        slot_node_id="park_slot",
        footprint=PARKING_FOOTPRINT,
        obstacle_points=((100.0, 100.0), (101.0, 100.0), (100.0, 101.0)),
        bay_polygon=((90.0, 90.0), (95.0, 90.0), (95.0, 95.0), (90.0, 95.0)),
        tolerances=SimpleNamespace(
            stop_speed_mps=0.05,
            obstacle_clearance_m=0.20,
            boundary_clearance_m=0.10,
        ),
        reference_heading_rad=0.0,
    )


def _straight_plan():
    from vln.carla.north_w6_connector_search import Pose2D, line_primitive
    from vln.carla.reposition_maneuvers import (
        RepositionManeuver,
        build_reposition_phases,
    )

    maneuver = RepositionManeuver(
        maneuver_id="test-straight",
        topology="FORWARD_STRAIGHT",
        start_pose=(0.0, 0.0, 0.0),
        goal_pose=(1.0, 0.0, 0.0),
        primitives=(line_primitive(Pose2D(0.0, 0.0, 0.0), 1.0),),
        points=((0.0, 0.0), (1.0, 0.0)),
        directions=("FORWARD",),
    )
    plan = SimpleNamespace(
        ok=True,
        reasons=(),
        selected=SimpleNamespace(maneuver=maneuver),
        to_metadata=lambda: {"maneuver_id": maneuver.maneuver_id},
    )
    return plan, build_reposition_phases(maneuver)


def _fake_session_ego():
    ego = A02._TickEgo(None, x=0.0, y=0.0, yaw_deg=0.0, dx=0.0, dy=0.0)
    world = A02._TickWorld(ego)
    ego.world = world
    session = A02._TickSession(ego)

    def brake_to_stop(ego_arg, max_ticks=100):
        ego_arg.dx = 0.0
        ego_arg.dy = 0.0

    session.brake_to_stop = brake_to_stop
    return session, ego


class _SimulatedTimedOutHost:
    """Sends the Kernel bridge envelope then returns before the handler ends."""

    def __init__(
        self,
        bridge: CarlaExecutionBridge,
        timeout: float = 0.2,
        started: threading.Event | None = None,
    ):
        self.bridge = bridge
        self.timeout = timeout
        self.started = started
        self.requests = []

    def send(self, request):
        self.requests.append(request)
        payload = json.loads(request.payload)
        envelope = {
            "protocol_version": "1",
            "request_id": request.request_id,
            "intent_id": payload["intent_id"],
            "capability_id": "parking.move",
            "token": self.bridge.token,
            "payload": payload,
            "session_id": getattr(request, "session_id", None),
            "expected_context_revision": getattr(
                request, "expected_context_revision", None
            ),
        }
        with socket.create_connection(
            tuple(self.bridge.endpoint.split(":"))
        ) as sock:
            sock.sendall(json.dumps(envelope).encode("utf-8") + b"\n")
            if self.started is not None:
                assert self.started.wait(2.0)
            sock.settimeout(self.timeout)
            try:
                sock.recv(65536)
            except socket.timeout:
                pass
        return SimpleNamespace(
            request_id=request.request_id,
            context_revision=None,
            execution_status="failed",
            ok=False,
            error={"code": "capability-invocation-failed", "message": "timeout"},
        )


def test_executor_marks_host_error_while_handler_active_as_unresolved(monkeypatch):
    with _load_align("cap18_03_08_24_executor_unresolved") as align03:
        plan, _phases = _straight_plan()
        session, ego = _fake_session_ego()
        monkeypatch.setattr(
            align03, "_reposition_preflight", lambda **kwargs: {"ok": True}
        )
        started = threading.Event()
        release = threading.Event()

        def blocking_driver(**kwargs):
            started.set()
            assert release.wait(5.0)
            return _result()

        monkeypatch.setattr(
            align03, "_drive_reposition_phase", blocking_driver
        )
        bridge = CarlaExecutionBridge(
            lambda permit: _result(),
            token="t",
            stop_verifier=_fresh_stopped,
        ).start()
        host = _SimulatedTimedOutHost(bridge, started=started)
        try:
            result = align03.execute_reposition_plan(
                session=session,
                ego=ego,
                target=_target(),
                plan=plan,
                host_client=host,
                bridge=bridge,
                out_dir=Path("/tmp/cap18-03-08-24"),
                request_prefix="cap24-rep",
                session_id="sess-1",
                task_id="task-1",
                parking_context={},
                collision_events=[],
                max_replans=0,
                total_budget_m=15.0,
                phase_label="reposition",
            )
            assert result["ok"] is False
            assert result["failure_class"] == "execution_unresolved"
            assert result["unresolved"] is True
            assert "execution_unresolved" in result["reason"]
            assert started.wait(2.0)
            assert bridge.execution_unresolved is True
            # A subsequent motion phase cannot register a permit.
            with pytest.raises(KernelBridgeError, match="unresolved"):
                bridge.register_permit(
                    request_id="next-request",
                    intent_id="next-intent",
                    target={"x": 1.0, "y": 0.0, "heading": 0.0},
                    payload=json.dumps(_intent("next-intent")),
                )
            with pytest.raises(KernelBridgeError, match="unresolved"):
                bridge.require_no_unresolved_execution("cleanup CARLA actors")
        finally:
            release.set()
            deadline = time.monotonic() + 3.0
            while not bridge.transactions and time.monotonic() < deadline:
                time.sleep(0.02)
            try:
                bridge.close()
            except Exception:
                pass
        request_id = host.requests[0].request_id
        transaction = bridge.get_transaction(request_id)
        assert transaction is not None
        assert transaction["handler_finished"] is True
        assert transaction["stop_verified"] is True
        assert transaction["execution_unresolved"] is True


def _reposition_phase():
    return SimpleNamespace(
        points=[(0.0, 0.0), (0.01, 0.0)],
        length_m=0.01,
        phase_index=1,
        direction="FORWARD",
        reverse=False,
        end_pose=(0.01, 0.0, 0.0),
        start_station_m=0.0,
        end_station_m=0.01,
    )


def test_drive_reposition_phase_preserves_brake_failure_and_reads_state():
    with _load_align("cap18_03_08_24_brake_failure") as align03:
        session, ego = _fake_session_ego()

        def failing_brake(*args, **kwargs):
            raise RuntimeError("brake rpc failed")

        session.brake_to_stop = failing_brake
        result = align03._drive_reposition_phase(
            session=session,
            ego=ego,
            target=_target(),
            phase=_reposition_phase(),
            baseline_collisions=0,
            collision_events=[],
            attempt_index=1,
        )

    assert result["brake_attempted"] is True
    assert "brake rpc failed" in result["brake_error"]
    assert result["status"] == "failed"
    assert result["phase_success"] is False
    assert result["safety_stop"] is True
    assert result["stop_reason"].startswith("brake_error:")
    # Independent state measurement still ran after the brake exception.
    assert result["post_state"] is not None
    assert result["stopped"] is True
    assert result["stop_verified"] is True


def test_drive_reposition_phase_state_read_failure_fails_closed():
    with _load_align("cap18_03_08_24_state_read_failure") as align03:
        session, ego = _fake_session_ego()
        real_state = align03._state
        calls = {"count": 0}

        def flaky_state(session_arg, ego_arg):
            calls["count"] += 1
            if calls["count"] >= 3:
                raise RuntimeError("carla state read failed")
            return real_state(session_arg, ego_arg)

        align03._state = flaky_state
        result = align03._drive_reposition_phase(
            session=session,
            ego=ego,
            target=_target(),
            phase=_reposition_phase(),
            baseline_collisions=0,
            collision_events=[],
            attempt_index=1,
        )

    assert result["status"] == "failed"
    assert result["phase_success"] is False
    assert result["safety_stop"] is True
    assert result["stop_verified"] is False
    assert result["stopped"] is False
    assert result["post_state"] is None
    assert "carla state read failed" in result["stop_state_error"]
    assert result["stop_reason"].startswith("state_read_error:")
    assert result["stop_class"] == "unknown_stop_state"
    assert result["recoverable"] is False


def test_drive_reposition_phase_wall_clock_limit_stops_safely():
    with _load_align("cap18_03_08_24_wall_clock") as align03:
        session, ego = _fake_session_ego()
        result = align03._drive_reposition_phase(
            session=session,
            ego=ego,
            target=_target(),
            phase=_reposition_phase(),
            baseline_collisions=0,
            collision_events=[],
            attempt_index=1,
            max_wall_s=1e-9,
        )

    assert result["wall_clock_limit_reached"] is True
    assert result["stop_reason"] == "wall_clock_limit"
    assert result["status"] == "failed"
    assert result["safety_stop"] is True
    assert result["records"] == []
    assert result["post_state"] is not None
    assert result["stop_verified"] is True
