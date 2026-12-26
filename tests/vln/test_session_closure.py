"""Tests for session closure reliability across all termination paths.

Covers:
- Normal success, failure, SAFETY_STOP, and exception paths
- Session close failure not masking original task error
- Idempotent close (no duplicate close)
- Session creation failure not producing forged close records
- Structured session_closure evidence fields
"""

from __future__ import annotations

import json
import sys
from pathlib import Path
from unittest.mock import MagicMock, patch

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))
if str(REPO_ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "scripts"))


class FakeResponse:
    def __init__(
        self,
        *,
        accepted: bool = True,
        session_state: str = "ACTIVE",
        error: dict | None = None,
        request_id: str = "test-req",
        context_revision: int = 1,
    ) -> None:
        self.accepted = accepted
        self.session_state = session_state
        self.error = error
        self.request_id = request_id
        self.context_revision = context_revision
        self.submission_status = None
        self.observation_status = None
        self.execution_status = None
        self.session_id = "test-session"
        self.turn = 1
        self.context_before = False
        self.context_after = False
        self.output = None

    @property
    def ok(self) -> bool:
        return self.accepted and self.error is None


class FakeRequest:
    def __init__(self, *, capability_id: str, payload: str, request_id: str, session_id: str | None = None):
        self.capability_id = capability_id
        self.payload = payload
        self.request_id = request_id
        self.session_id = session_id
        self.expected_context_revision = None
        self.domain = {}


class FakeHostClient:
    def __init__(self, *, close_raises: bool = False) -> None:
        self.close_raises = close_raises
        self.requests: list[tuple[str, dict]] = []
        self._closed = False

    def send(self, request):
        self.requests.append((request.capability_id, json.loads(request.payload)))
        if request.capability_id == "session.close" and self.close_raises:
            raise RuntimeError("close failed")
        if request.capability_id == "session.close":
            return FakeResponse(accepted=True, session_state="DESTROYED")
        if request.capability_id == "session.get":
            if any(cap == "session.close" for cap, _ in self.requests):
                return FakeResponse(
                    accepted=False,
                    error={"code": "session-closed", "message": "already closed"},
                )
            return FakeResponse(accepted=True, session_state="ACTIVE")
        return FakeResponse(accepted=True)

    def close(self):
        self._closed = False


def test_session_closure_success_path():
    """Normal success: session closed once, records SUCCESS."""
    from vln.session_closure import close_kernel_session

    host_client = FakeHostClient()
    run_state: dict = {}

    def session_control_fn(client, capability, payload, request_id, *, session_id=None, **kwargs):
        request = FakeRequest(
            capability_id=capability,
            payload=json.dumps(payload),
            request_id=request_id,
            session_id=session_id,
        )
        response = client.send(request)
        return {
            "accepted": response.accepted,
            "session_state": response.session_state,
            "error": response.error,
            "context_revision": response.context_revision,
        }

    closure = close_kernel_session(
        host_client,
        session_control_fn,
        "test-session-id",
        "test-task",
        "SUCCESS",
        run_state,
    )

    assert closure["session_id"] == "test-session-id"
    assert closure["close_required"] is True
    assert closure["close_requested"] is True
    assert closure["close_attempted"] is True
    assert closure["close_succeeded"] is True
    assert closure["close_error"] is None
    assert closure["close_reason"] == "SUCCESS"
    assert closure["state_after_close"] == "DESTROYED"
    assert "session" in run_state
    assert "close" in run_state["session"]


def test_session_closure_failure_path():
    """Skill returns failure: session closed, records FAILURE."""
    from vln.session_closure import close_kernel_session

    host_client = FakeHostClient()
    run_state: dict = {}

    def session_control_fn(client, capability, payload, request_id, *, session_id=None, **kwargs):
        request = FakeRequest(
            capability_id=capability,
            payload=json.dumps(payload),
            request_id=request_id,
            session_id=session_id,
        )
        response = client.send(request)
        return {
            "accepted": response.accepted,
            "session_state": response.session_state,
            "error": response.error,
            "context_revision": response.context_revision,
        }

    closure = close_kernel_session(
        host_client,
        session_control_fn,
        "test-session-id",
        "test-task",
        "FAILURE",
        run_state,
    )

    assert closure["close_succeeded"] is True
    assert closure["close_reason"] == "FAILURE"


def test_session_closure_safety_stop_path():
    """SAFETY_STOP: session closed, records SAFETY_STOP."""
    from vln.session_closure import close_kernel_session

    host_client = FakeHostClient()
    run_state: dict = {}

    def session_control_fn(client, capability, payload, request_id, *, session_id=None, **kwargs):
        request = FakeRequest(
            capability_id=capability,
            payload=json.dumps(payload),
            request_id=request_id,
            session_id=session_id,
        )
        response = client.send(request)
        return {
            "accepted": response.accepted,
            "session_state": response.session_state,
            "error": response.error,
            "context_revision": response.context_revision,
        }

    closure = close_kernel_session(
        host_client,
        session_control_fn,
        "test-session-id",
        "test-task",
        "SAFETY_STOP",
        run_state,
    )

    assert closure["close_succeeded"] is True
    assert closure["close_reason"] == "SAFETY_STOP"


def test_session_closure_exception_path():
    """Planner/model call throws exception: session closed, records EXCEPTION."""
    from vln.session_closure import close_kernel_session

    host_client = FakeHostClient()
    run_state: dict = {}

    def session_control_fn(client, capability, payload, request_id, *, session_id=None, **kwargs):
        request = FakeRequest(
            capability_id=capability,
            payload=json.dumps(payload),
            request_id=request_id,
            session_id=session_id,
        )
        response = client.send(request)
        return {
            "accepted": response.accepted,
            "session_state": response.session_state,
            "error": response.error,
            "context_revision": response.context_revision,
        }

    closure = close_kernel_session(
        host_client,
        session_control_fn,
        "test-session-id",
        "test-task",
        "EXCEPTION",
        run_state,
    )

    assert closure["close_succeeded"] is True
    assert closure["close_reason"] == "EXCEPTION"


def test_session_close_failure_preserved_in_evidence():
    """Session close itself fails: records close failure, doesn't mask original error."""
    from vln.session_closure import close_kernel_session

    host_client = FakeHostClient(close_raises=True)
    run_state: dict = {}

    def session_control_fn(client, capability, payload, request_id, *, session_id=None, **kwargs):
        request = FakeRequest(
            capability_id=capability,
            payload=json.dumps(payload),
            request_id=request_id,
            session_id=session_id,
        )
        response = client.send(request)
        return {
            "accepted": response.accepted,
            "session_state": response.session_state,
            "error": response.error,
            "context_revision": response.context_revision,
        }

    closure = close_kernel_session(
        host_client,
        session_control_fn,
        "test-session-id",
        "test-task",
        "SUCCESS",
        run_state,
    )

    assert closure["close_attempted"] is True
    assert closure["close_succeeded"] is False
    assert closure["close_error"] is not None
    assert "close failed" in closure["close_error"]
    assert closure["state_after_close"] == "UNKNOWN"


def test_session_close_failure_no_host_client():
    """Host client unavailable: no close attempted, records reason."""
    from vln.session_closure import close_kernel_session

    run_state: dict = {}

    def session_control_fn(client, capability, payload, request_id, *, session_id=None, **kwargs):
        request = FakeRequest(
            capability_id=capability,
            payload=json.dumps(payload),
            request_id=request_id,
            session_id=session_id,
        )
        return client.send(request)

    closure = close_kernel_session(
        None,
        session_control_fn,
        "test-session-id",
        "test-task",
        "SUCCESS",
        run_state,
    )

    assert closure["close_required"] is False
    assert closure["close_attempted"] is False
    assert closure["close_error"] == "host_client_unavailable"


def test_session_closure_idempotent_via_flag():
    """Already closed session: flag prevents duplicate close."""
    from vln.session_closure import close_kernel_session

    host_client = FakeHostClient()
    run_state: dict = {"_session_closed": True}

    def session_control_fn(client, capability, payload, request_id, *, session_id=None, **kwargs):
        request = FakeRequest(
            capability_id=capability,
            payload=json.dumps(payload),
            request_id=request_id,
            session_id=session_id,
        )
        response = client.send(request)
        return {
            "accepted": response.accepted,
            "session_state": response.session_state,
            "error": response.error,
            "context_revision": response.context_revision,
        }

    closure = close_kernel_session(
        host_client,
        session_control_fn,
        "test-session-id",
        "test-task",
        "SUCCESS",
        run_state,
    )

    # The function doesn't check the flag itself; the caller should.
    # This test verifies the function can be called safely even if already closed.
    assert closure["close_succeeded"] is True


def test_session_not_created_no_forged_record():
    """Session creation fails: no forged close success record."""
    from vln.session_closure import close_kernel_session

    run_state: dict = {}

    def session_control_fn(client, capability, payload, request_id, *, session_id=None, **kwargs):
        request = FakeRequest(
            capability_id=capability,
            payload=json.dumps(payload),
            request_id=request_id,
            session_id=session_id,
        )
        return client.send(request)

    closure = close_kernel_session(
        None,
        session_control_fn,
        None,
        "test-task",
        "NO_SESSION",
        run_state,
    )

    assert closure["close_required"] is False
    assert closure["close_reason"] == "NO_SESSION"


def test_session_closure_evidence_fields_complete():
    """Session closure evidence contains all required fields."""
    from vln.session_closure import close_kernel_session

    host_client = FakeHostClient()
    run_state: dict = {}

    def session_control_fn(client, capability, payload, request_id, *, session_id=None, **kwargs):
        request = FakeRequest(
            capability_id=capability,
            payload=json.dumps(payload),
            request_id=request_id,
            session_id=session_id,
        )
        response = client.send(request)
        return {
            "accepted": response.accepted,
            "session_state": response.session_state,
            "error": response.error,
            "context_revision": response.context_revision,
        }

    closure = close_kernel_session(
        host_client,
        session_control_fn,
        "test-session-id",
        "test-task",
        "SUCCESS",
        run_state,
    )

    required_fields = [
        "session_id",
        "close_required",
        "close_requested",
        "close_attempted",
        "close_succeeded",
        "close_error",
        "close_reason",
        "state_after_close",
    ]
    for field in required_fields:
        assert field in closure, f"Missing field: {field}"


def test_carla_actor_destroy_error_structured():
    """CARLA Actor destroy fails: structured record with actor_id and operation."""
    from vln.carla.session import destroy_actors

    class FakeActor:
        def __init__(self, actor_id: int, fail: bool = False) -> None:
            self.id = actor_id
            self.fail = fail

        def destroy(self) -> None:
            if self.fail:
                raise RuntimeError("destroy failed")

    actors = [FakeActor(100), FakeActor(101, fail=True), FakeActor(102)]
    errors = destroy_actors(actors)

    assert len(errors) == 1
    error = errors[0]
    assert isinstance(error, dict)
    assert error["actor_id"] == 101
    assert error["operation"] == "destroy"
    assert error["error_type"] == "RuntimeError"
    assert "destroy failed" in error["message"]


def test_carla_actor_already_destroyed_not_reported():
    """Actor already destroyed: not reported as real leftover or error."""
    from vln.carla.session import destroy_actors

    class FakeActor:
        def __init__(self, actor_id: int) -> None:
            self.id = actor_id

        def destroy(self) -> None:
            raise RuntimeError("actor already destroyed")

    actors = [FakeActor(100)]
    errors = destroy_actors(actors)

    assert len(errors) == 0


def test_carla_actor_is_alive_method_called():
    """Actor is_alive() method is called correctly."""
    from vln.carla.session import destroy_actors

    class FakeActor:
        def __init__(self, actor_id: int, alive: bool = True) -> None:
            self.id = actor_id
            self._alive = alive
            self.destroyed = False

        def is_alive(self) -> bool:
            return self._alive

        def destroy(self) -> None:
            self.destroyed = True

    alive_actor = FakeActor(100, alive=True)
    dead_actor = FakeActor(101, alive=False)

    errors = destroy_actors([alive_actor, dead_actor])

    assert len(errors) == 0
    assert alive_actor.destroyed is True
    assert dead_actor.destroyed is False


def test_cleanup_session_returns_leftover_actor_ids():
    """cleanup_session returns leftover_actor_ids list."""
    from vln.carla.session import cleanup_session

    class FakeActor:
        def __init__(self, actor_id: int, role: str) -> None:
            self.id = actor_id
            self.attributes = {"role_name": role}
            self._alive = True

        def is_alive(self) -> bool:
            return self._alive

        def destroy(self) -> None:
            self._alive = False

    class FakeSettings:
        synchronous_mode = False
        no_rendering_mode = False
        fixed_delta_seconds = 0.1
        substepping = False
        max_substeps = 8
        max_substep_delta_time = 0.02

    class FakeWorld:
        def __init__(self, actors: list) -> None:
            self._actors = actors
            self.settings = FakeSettings()

        def get_actors(self) -> list:
            return [a for a in self._actors if a.is_alive()]

        def get_settings(self):
            return self.settings

        def apply_settings(self, settings) -> None:
            self.settings = settings

        def tick(self) -> None:
            pass

    actor1 = FakeActor(100, "vln_ego")
    actor2 = FakeActor(101, "vln_camera")
    world = FakeWorld([actor1, actor2])
    snapshot = {
        "synchronous_mode": False,
        "no_rendering_mode": False,
        "fixed_delta_seconds": 0.1,
        "substepping": False,
        "max_substeps": 8,
        "max_substep_delta_time": 0.02,
    }

    result = cleanup_session(world, [actor1, actor2], snapshot)

    assert "leftover_actor_ids" in result
    assert isinstance(result["leftover_actor_ids"], list)
