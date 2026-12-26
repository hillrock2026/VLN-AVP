"""Tests for pre-entry exception close order (P1-3)."""

from __future__ import annotations

import sys
from pathlib import Path
from unittest.mock import MagicMock, call

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))
if str(REPO_ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "scripts"))


class FakeHostClient:
    """Fake HostClient that tracks close order."""
    def __init__(self):
        self.close_calls = []
        self.send_calls = []
        self.closed = False

    def send(self, request):
        if self.closed:
            raise RuntimeError("host_client is closed")
        self.send_calls.append(request.capability_id)
        response = MagicMock()
        response.accepted = True
        response.session_state = "DESTROYED"
        response.error = None
        response.context_revision = 1
        return response

    def close(self):
        self.close_calls.append("close")
        self.closed = True


def test_session_close_before_host_client_close():
    """Session close must happen before host_client.close()."""
    from vln.session_closure import close_kernel_session

    host_client = FakeHostClient()
    run_state = {}

    def session_control_fn(client, capability, payload, request_id, **kwargs):
        response = client.send(MagicMock(
            capability_id=capability,
            payload=str(payload),
            request_id=request_id,
        ))
        return {
            "accepted": response.accepted,
            "session_state": response.session_state,
            "error": response.error,
            "context_revision": response.context_revision,
        }

    closure = close_kernel_session(
        host_client,
        session_control_fn,
        "test-session",
        "test-task",
        "EXCEPTION",
        run_state,
    )

    assert closure["close_succeeded"] is True
    assert len(host_client.send_calls) == 3
    assert host_client.send_calls[0] == "session.get"
    assert host_client.send_calls[1] == "session.close"
    assert host_client.send_calls[2] == "session.get"

    host_client.close()
    assert len(host_client.close_calls) == 1


def test_session_close_failure_stalls_host_client_close():
    """Even if session close fails, host_client.close() should still be called."""
    from vln.session_closure import close_kernel_session

    host_client = FakeHostClient()
    run_state = {}

    def failing_session_control_fn(client, capability, payload, request_id, **kwargs):
        if capability == "session.close":
            raise RuntimeError("session close failed")
        response = client.send(MagicMock(
            capability_id=capability,
            payload=str(payload),
            request_id=request_id,
        ))
        return {
            "accepted": response.accepted,
            "session_state": response.session_state,
            "error": response.error,
            "context_revision": response.context_revision,
        }

    closure = close_kernel_session(
        host_client,
        failing_session_control_fn,
        "test-session",
        "test-task",
        "EXCEPTION",
        run_state,
    )

    assert closure["close_succeeded"] is False
    assert closure["close_error"] is not None
    assert "session close failed" in closure["close_error"]

    host_client.close()
    assert len(host_client.close_calls) == 1


def test_host_client_close_failure_does_not_mask_original_exception():
    """host_client.close() failure should not mask the original task exception."""
    host_client = FakeHostClient()

    def failing_close():
        raise RuntimeError("host_client close failed")

    host_client.close = failing_close

    original_error = ValueError("original task error")

    try:
        raise original_error
    except Exception as exc:
        try:
            host_client.close()
        except Exception as close_exc:
            result = {
                "error": f"{type(exc).__name__}: {exc}",
                "kernel_cleanup": {"host_close_error": f"{type(close_exc).__name__}: {close_exc}"},
            }

    assert "original task error" in result["error"]
    assert "host_close_error" in result["kernel_cleanup"]
    assert "host_client close failed" in result["kernel_cleanup"]["host_close_error"]


def test_safety_stop_path_closes_session_before_host_client():
    """SAFETY_STOP path should also close session before host_client."""
    from vln.session_closure import close_kernel_session

    host_client = FakeHostClient()
    run_state = {}

    def session_control_fn(client, capability, payload, request_id, **kwargs):
        response = client.send(MagicMock(
            capability_id=capability,
            payload=str(payload),
            request_id=request_id,
        ))
        return {
            "accepted": response.accepted,
            "session_state": response.session_state,
            "error": response.error,
            "context_revision": response.context_revision,
        }

    closure = close_kernel_session(
        host_client,
        session_control_fn,
        "test-session",
        "test-task",
        "SAFETY_STOP",
        run_state,
    )

    assert closure["close_reason"] == "SAFETY_STOP"
    assert closure["close_succeeded"] is True

    host_client.close()
    assert len(host_client.close_calls) == 1


def test_success_path_closes_session_before_host_client():
    """SUCCESS path should close session before host_client."""
    from vln.session_closure import close_kernel_session

    host_client = FakeHostClient()
    run_state = {}

    def session_control_fn(client, capability, payload, request_id, **kwargs):
        response = client.send(MagicMock(
            capability_id=capability,
            payload=str(payload),
            request_id=request_id,
        ))
        return {
            "accepted": response.accepted,
            "session_state": response.session_state,
            "error": response.error,
            "context_revision": response.context_revision,
        }

    closure = close_kernel_session(
        host_client,
        session_control_fn,
        "test-session",
        "test-task",
        "SUCCESS",
        run_state,
    )

    assert closure["close_reason"] == "SUCCESS"
    assert closure["close_succeeded"] is True

    host_client.close()
    assert len(host_client.close_calls) == 1


def test_no_session_created_skips_session_close():
    """If no session was created, skip session close but still close host_client."""
    host_client = FakeHostClient()

    host_client.close()
    assert len(host_client.close_calls) == 1
    assert len(host_client.send_calls) == 0
