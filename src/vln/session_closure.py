"""Session closure utilities that don't depend on CARLA.

This module provides the _close_kernel_session helper for reliable session
cleanup across all termination paths (success, failure, SAFETY_STOP, exception).
"""

from __future__ import annotations

import json

from vln.observability.trace import span


def determine_session_close_reason(
    result: dict,
    state: dict,
    run_state: dict,
    task_state: str | None = None,
) -> str:
    """Determine the close_reason for a Kernel session based on final task state.

    Classification priority (highest to lowest):
    1. SUCCESS: CompletionGate confirmed parking_completed is True
    2. SAFETY_STOP: Last revision status is safe_stop or blocked
    3. TASK_DEFERRED: task_state is a deferred continuation state — the
       vehicle was stopped through the normal Kernel path but the task
       itself is preserved and resumable (R10-IMPLEMENT-01). Callers that
       do not pass ``task_state`` keep the legacy behavior exactly.
    4. EXCEPTION: Unexpected Python exception without explicit safety stop
    5. FAILURE: Generic task failure

    Args:
        result: The result dict being built, may contain "error" and "parking_completed"
        state: The parking state dict with "current_stage" and "completion_gate"
        run_state: Mutable execution trace with "revisions", "failure", "_session_closed"
        task_state: Optional R10 task-continuation state (HARD_STOP /
            LOCAL_STOP / EVIDENCE_BLOCKED / PLANNING_DEFERRED /
            RECOVERY_PENDING / TASK_COMPLETED / TASK_ABORTED)

    Returns:
        One of: SUCCESS, SAFETY_STOP, TASK_DEFERRED, EXCEPTION, FAILURE
    """
    revisions = run_state.get("revisions") or []
    last_revision_status = None
    if revisions:
        last_revision = revisions[-1]
        if isinstance(last_revision, dict):
            last_revision_status = last_revision.get("status")

    parking_completed = bool(
        state.get("current_stage") == "COMPLETED"
        and (state.get("completion_gate") or {}).get("parking_completed") is True
    )

    if parking_completed:
        return "SUCCESS"

    if last_revision_status in ("safe_stop", "blocked"):
        return "SAFETY_STOP"

    if task_state in (
        "LOCAL_STOP",
        "EVIDENCE_BLOCKED",
        "PLANNING_DEFERRED",
        "RECOVERY_PENDING",
    ):
        return "TASK_DEFERRED"

    if result.get("error") and not run_state.get("failure"):
        return "EXCEPTION"

    return "FAILURE"


def close_kernel_session(
    host_client,
    session_control_fn,
    session_id: str,
    task_id: str,
    close_reason: str,
    run_state: dict,
) -> dict:
    """Close a Kernel session idempotently and record structured evidence.

    Args:
        host_client: The HostClient instance (or None if unavailable).
        session_control_fn: A callable that sends session control requests.
            Signature: (host_client, capability, payload, request_id, session_id) -> dict
        session_id: The session ID to close.
        task_id: Task identifier for request IDs.
        close_reason: Why the session is being closed (SUCCESS, FAILURE, SAFETY_STOP, EXCEPTION).
        run_state: Mutable dict to store session trace data.

    Returns:
        A session_closure evidence dict with fields:
        - session_id, close_required, close_requested, close_attempted
        - close_succeeded, close_error, close_reason, state_after_close
    """

    closure = {
        "session_id": session_id,
        "close_required": True,
        "close_requested": False,
        "close_attempted": False,
        "close_succeeded": False,
        "close_error": None,
        "close_reason": close_reason,
        "state_after_close": "UNKNOWN",
    }
    if host_client is None:
        closure["close_required"] = False
        closure["close_error"] = "host_client_unavailable"
        return closure
    try:
        with span("session.get", metadata={"phase": "before_close"}) as item:
            get_result = session_control_fn(
                host_client,
                "session.get",
                {"session_id": session_id},
                f"{task_id}-session-get",
                session_id=session_id,
            )
            item.set(
                context_revision=get_result.get("context_revision"),
                session_state=get_result.get("session_state"),
            )
            run_state.setdefault("session", {})["get"] = get_result
        closure["close_requested"] = True
        closure["close_attempted"] = True
        with span("session.close", metadata={"phase": "close"}) as item:
            close_result = session_control_fn(
                host_client,
                "session.close",
                {"session_id": session_id},
                f"{task_id}-session-close",
                session_id=session_id,
            )
            item.set(
                accepted=close_result.get("accepted"),
                session_state=close_result.get("session_state"),
            )
            item.set_status(
                "ok" if close_result.get("accepted") else "error"
            )
            run_state.setdefault("session", {})["close"] = close_result
        closure["close_succeeded"] = bool(close_result.get("accepted"))
        closure["state_after_close"] = (
            close_result.get("session_state") or "UNKNOWN"
        )
        with span("session.get", metadata={"phase": "after_close"}) as item:
            verify_result = session_control_fn(
                host_client,
                "session.get",
                {"session_id": session_id},
                f"{task_id}-session-get-after-close",
                session_id=session_id,
            )
            item.set(
                accepted=verify_result.get("accepted"),
                error=verify_result.get("error"),
                context_revision=verify_result.get("context_revision"),
            )
            item.set_status(
                "ok" if not verify_result.get("accepted") else "error"
            )
            run_state.setdefault("session", {})["get_after_close"] = verify_result
    except Exception as exc:
        closure["close_error"] = f"{type(exc).__name__}: {exc}"
        closure["close_succeeded"] = False
        closure["state_after_close"] = "UNKNOWN"
    return closure
