"""Inject retrieved historical experience into the existing Session Context.

The injection uses the existing ``session.create`` / ``session.get`` /
``session.context.update`` control path and the existing Context revision
guard. It does not create a second Session, Mission, Context manager or
Memory runtime. Historical experience is stored under
``domain.parking.historical_experience`` and is explicitly labelled as
reference-only.

Failures are returned as an explicit result. Retrieval/injection never
blocks planning and never fabricates a successful Context update.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from datetime import datetime, timezone
from typing import Any, Mapping, Optional

from vln.ipc.envelope import Request
from vln.observability.trace import span

from .experience_retrieval import (
    DEFAULT_INJECTION_LIMIT,
    ExperienceRetrieval,
    ParkingExperienceMatch,
    ParkingSceneQuery,
    retrieve_parking_experiences,
)
from .agent_kernel_memory import AgentKernelMemoryClient

__all__ = [
    "HISTORICAL_EXPERIENCE_SCHEMA_VERSION",
    "HISTORICAL_EXPERIENCE_SOURCE",
    "HISTORICAL_EXPERIENCE_KIND",
    "HISTORICAL_EXPERIENCE_STATUS",
    "MAX_INJECTED_EXPERIENCES",
    "MAX_EXPERIENCE_SUMMARY_CHARS",
    "ExperienceInjectionResult",
    "build_historical_experience_context",
    "inject_historical_experience",
    "retrieve_and_inject_experience",
]

HISTORICAL_EXPERIENCE_SCHEMA_VERSION = 1
HISTORICAL_EXPERIENCE_SOURCE = "agent_kernel_memory"
HISTORICAL_EXPERIENCE_KIND = "experience_retrieval"
HISTORICAL_EXPERIENCE_STATUS = "historical_experience_injected"
MAX_INJECTED_EXPERIENCES = DEFAULT_INJECTION_LIMIT
MAX_EXPERIENCE_SUMMARY_CHARS = 320
MAX_HISTORICAL_CONTEXT_CHARS = 4000


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat().replace("+00:00", "Z")


def _nonblank(value: object) -> bool:
    return isinstance(value, str) and value.strip() != ""


def _short(value: object, limit: int = MAX_EXPERIENCE_SUMMARY_CHARS) -> str:
    text = "" if value is None else str(value)
    text = text.replace("\n", " ").replace("\r", " ").strip()
    if len(text) <= limit:
        return text
    return text[: max(0, limit - 1)] + "…"


def _mapping(value: object) -> Mapping[str, Any]:
    return value if isinstance(value, Mapping) else {}


def _scene_query_summary(retrieval: ExperienceRetrieval) -> dict[str, Any]:
    query = retrieval.scene_query
    obstacle = query.obstacle_condition
    return {
        "map_name": query.map_name,
        "target_type": query.target_type,
        "parking_type": query.parking_type,
        "obstacle_condition": {
            key: obstacle.get(key)
            for key in (
                "static_obstacle_point_count",
                "recovery_used",
                "collision_event_count",
                "collision_evidence_gap",
            )
            if key in obstacle
        },
    }


def _compact_match(match: ParkingExperienceMatch) -> dict[str, Any]:
    summary = match.to_context_summary()
    summary["strategy_summary"] = _short(summary.get("strategy_summary"))
    summary["execution_result"] = _short(summary.get("execution_result"))
    return summary


def build_historical_experience_context(
    retrieval: ExperienceRetrieval,
    *,
    limit: int = MAX_INJECTED_EXPERIENCES,
) -> dict[str, Any]:
    """Build the bounded Context block for decision-eligible matches."""

    if not isinstance(retrieval, ExperienceRetrieval):
        raise TypeError("retrieval must be an ExperienceRetrieval")
    if type(limit) is not int or not 1 <= limit <= MAX_INJECTED_EXPERIENCES:
        raise ValueError(
            f"limit must be an int in [1, {MAX_INJECTED_EXPERIENCES}]"
        )
    decision_matches = retrieval.decision_matches[:limit]
    experiences = [_compact_match(match) for match in decision_matches]
    block = {
        "schema_version": HISTORICAL_EXPERIENCE_SCHEMA_VERSION,
        "source": HISTORICAL_EXPERIENCE_SOURCE,
        "retrieval_status": retrieval.status,
        "retrieved_at": retrieval.retrieved_at,
        "scene_query": _scene_query_summary(retrieval),
        "experiences": experiences,
        "limits": {
            "max_experiences": limit,
            "max_summary_chars": MAX_EXPERIENCE_SUMMARY_CHARS,
            "max_context_chars": MAX_HISTORICAL_CONTEXT_CHARS,
        },
        "applicability": "historical_reference_only",
    }
    encoded = json.dumps(block, ensure_ascii=False, separators=(",", ":"))
    if len(encoded) > MAX_HISTORICAL_CONTEXT_CHARS:
        # Drop the least relevant trailing entries rather than emitting an
        # unbounded Context value.
        while block["experiences"] and len(encoded) > MAX_HISTORICAL_CONTEXT_CHARS:
            block["experiences"].pop()
            encoded = json.dumps(
                block, ensure_ascii=False, separators=(",", ":")
            )
    return block


@dataclass(frozen=True)
class ExperienceInjectionResult:
    injected: bool
    retrieval_status: str
    session_id: str
    context_revision_before: Optional[int]
    context_revision_after: Optional[int]
    experience_ids: tuple[str, ...]
    historical_experience: Optional[Mapping[str, Any]]
    error: Optional[str]
    response: Optional[Mapping[str, Any]]

    def to_metadata(self) -> dict[str, Any]:
        return {
            "injected": self.injected,
            "retrieval_status": self.retrieval_status,
            "session_id": self.session_id,
            "context_revision_before": self.context_revision_before,
            "context_revision_after": self.context_revision_after,
            "experience_ids": list(self.experience_ids),
            "historical_experience": (
                None
                if self.historical_experience is None
                else dict(self.historical_experience)
            ),
            "error": self.error,
        }


def _send(
    host_client: Any,
    capability_id: str,
    payload: Mapping[str, Any],
    request_id: str,
    *,
    session_id: Optional[str] = None,
    expected_context_revision: Optional[int] = None,
):
    return host_client.send(
        Request(
            request_id=request_id,
            capability_id=capability_id,
            payload=json.dumps(
                payload, ensure_ascii=False, separators=(",", ":")
            ),
            session_id=session_id,
            expected_context_revision=expected_context_revision,
        )
    )


def _response_context(response: object) -> Optional[Mapping[str, Any]]:
    context = getattr(response, "context_after", None)
    if isinstance(context, Mapping):
        return context
    output = getattr(response, "output", None)
    if isinstance(output, str):
        try:
            parsed = json.loads(output)
        except ValueError:
            return None
        if isinstance(parsed, Mapping):
            nested = parsed.get("context")
            if isinstance(nested, Mapping):
                return nested
    return None


def _response_error_code(response: object) -> Optional[str]:
    error = getattr(response, "error", None)
    if isinstance(error, Mapping):
        code = error.get("code")
        return code if isinstance(code, str) else None
    return None


def _error_result(
    *,
    session_id: str,
    retrieval_status: str,
    error: str,
    before: Optional[int] = None,
    after: Optional[int] = None,
    experience_ids: tuple[str, ...] = (),
    block: Optional[Mapping[str, Any]] = None,
    response: Optional[Mapping[str, Any]] = None,
) -> ExperienceInjectionResult:
    return ExperienceInjectionResult(
        injected=False,
        retrieval_status=retrieval_status,
        session_id=session_id,
        context_revision_before=before,
        context_revision_after=after,
        experience_ids=experience_ids,
        historical_experience=block,
        error=error,
        response=response,
    )


def inject_historical_experience(
    host_client: Any,
    session_id: str,
    retrieval: ExperienceRetrieval,
    *,
    create_session: bool = True,
    request_id_prefix: str = "cap09a02-experience",
    limit: int = MAX_INJECTED_EXPERIENCES,
) -> ExperienceInjectionResult:
    """Inject decision-eligible experiences through existing Session APIs.

    If there is no decision-eligible match, nothing is written and the
    original planning flow continues. A Context update failure is reported
    in the result; it is never reported as an injected success.
    """

    if not hasattr(host_client, "send"):
        raise TypeError("host_client must expose send(request)")
    if not _nonblank(session_id):
        raise ValueError("session_id must be a non-blank string")
    if not isinstance(retrieval, ExperienceRetrieval):
        raise TypeError("retrieval must be an ExperienceRetrieval")
    if not _nonblank(request_id_prefix):
        raise ValueError("request_id_prefix must be a non-blank string")
    if type(limit) is not int or not 1 <= limit <= MAX_INJECTED_EXPERIENCES:
        raise ValueError(
            f"limit must be an int in [1, {MAX_INJECTED_EXPERIENCES}]"
        )

    decision_matches = retrieval.decision_matches[:limit]
    if not decision_matches:
        return ExperienceInjectionResult(
            injected=False,
            retrieval_status=retrieval.status,
            session_id=session_id,
            context_revision_before=None,
            context_revision_after=None,
            experience_ids=(),
            historical_experience=None,
            error=None,
            response=None,
        )

    with span(
        "memory.build_context",
        metadata={"retrieval_status": retrieval.status, "limit": limit},
    ) as build_span:
        block = build_historical_experience_context(retrieval, limit=limit)
        build_span.set(block_chars=len(json.dumps(block, ensure_ascii=False)))
    experience_ids = tuple(
        item["experience_id"]
        for item in block.get("experiences", ())
        if isinstance(item, Mapping) and _nonblank(item.get("experience_id"))
    )
    if not experience_ids:
        return ExperienceInjectionResult(
            injected=False,
            retrieval_status=retrieval.status,
            session_id=session_id,
            context_revision_before=None,
            context_revision_after=None,
            experience_ids=(),
            historical_experience=None,
            error=None,
            response=None,
        )
    before: Optional[int] = None
    try:
        session_response = _send(
            host_client,
            "session.get",
            {"session_id": session_id},
            f"{request_id_prefix}-session-get",
            session_id=session_id,
        )
        if _response_error_code(session_response) == "session-not-found":
            if not create_session:
                return _error_result(
                    session_id=session_id,
                    retrieval_status=retrieval.status,
                    error="session does not exist",
                    experience_ids=experience_ids,
                    block=block,
                )
            session_response = _send(
                host_client,
                "session.create",
                {"session_id": session_id},
                f"{request_id_prefix}-session-create",
                session_id=session_id,
            )
        if not getattr(session_response, "accepted", False):
            return _error_result(
                session_id=session_id,
                retrieval_status=retrieval.status,
                error=(
                    "session.get/create failed: "
                    f"{getattr(session_response, 'error', None)}"
                ),
                experience_ids=experience_ids,
                block=block,
                response={"error": getattr(session_response, "error", None)},
            )
        before = getattr(session_response, "context_revision", None)
        context = _response_context(session_response)
        if not isinstance(context, Mapping):
            return _error_result(
                session_id=session_id,
                retrieval_status=retrieval.status,
                error="Session response has no Context",
                before=before if isinstance(before, int) else None,
                experience_ids=experience_ids,
                block=block,
            )
    except Exception as exc:  # Host transport is an untrusted boundary.
        return _error_result(
            session_id=session_id,
            retrieval_status=retrieval.status,
            error=f"session lookup failed: {type(exc).__name__}: {exc}",
            experience_ids=experience_ids,
            block=block,
        )

    domain = _mapping(context.get("domain"))
    parking = _mapping(domain.get("parking"))
    # Keep existing parking state; the Kernel merges additive parking updates
    # and preserves this experience block on later stage updates.
    parking_payload = dict(parking)
    try:
        with span(
            "memory.inject",
            session_id=session_id,
            metadata={
                "experience_count": len(experience_ids),
                "block_chars": len(json.dumps(block, ensure_ascii=False)),
                "expected_revision": (
                    before if isinstance(before, int) else None
                ),
            },
        ) as inject_span:
            update_response = _send(
                host_client,
                "session.context.update",
                {
                    "parking": parking_payload,
                    "historical_experience": block,
                    "kind": HISTORICAL_EXPERIENCE_KIND,
                    "status": HISTORICAL_EXPERIENCE_STATUS,
                },
                f"{request_id_prefix}-context-update",
                session_id=session_id,
                expected_context_revision=before if isinstance(before, int) else None,
            )
            inject_span.set(
                accepted=getattr(update_response, "accepted", False),
                observation_status=getattr(
                    update_response, "observation_status", None
                ),
                context_revision_after=getattr(
                    update_response, "context_revision", None
                ),
                context_updated=getattr(update_response, "context_updated", None),
            )
    except Exception as exc:
        return _error_result(
            session_id=session_id,
            retrieval_status=retrieval.status,
            error=f"context update failed: {type(exc).__name__}: {exc}",
            before=before if isinstance(before, int) else None,
            experience_ids=experience_ids,
            block=block,
        )

    after = getattr(update_response, "context_revision", None)
    accepted = getattr(update_response, "accepted", False)
    observation = getattr(update_response, "observation_status", None)
    updated = getattr(update_response, "context_updated", None)
    if not (accepted and observation == "success" and updated is True):
        return _error_result(
            session_id=session_id,
            retrieval_status=retrieval.status,
            error=(
                "context update was not accepted: "
                f"{getattr(update_response, 'error', None)}"
            ),
            before=before if isinstance(before, int) else None,
            after=after if isinstance(after, int) else None,
            experience_ids=experience_ids,
            block=block,
            response={"error": getattr(update_response, "error", None)},
        )
    if not isinstance(after, int) or (
        isinstance(before, int) and after <= before
    ):
        return _error_result(
            session_id=session_id,
            retrieval_status=retrieval.status,
            error="Context revision did not advance",
            before=before if isinstance(before, int) else None,
            after=after if isinstance(after, int) else None,
            experience_ids=experience_ids,
            block=block,
        )
    after_context = _response_context(update_response)
    if not isinstance(after_context, Mapping):
        return _error_result(
            session_id=session_id,
            retrieval_status=retrieval.status,
            error="Context update response has no Context",
            before=before if isinstance(before, int) else None,
            after=after,
            experience_ids=experience_ids,
            block=block,
        )
    after_domain = _mapping(after_context.get("domain"))
    after_parking = _mapping(after_domain.get("parking"))
    if after_parking.get("historical_experience") != block:
        return _error_result(
            session_id=session_id,
            retrieval_status=retrieval.status,
            error="injected historical experience is not present in Context",
            before=before if isinstance(before, int) else None,
            after=after,
            experience_ids=experience_ids,
            block=block,
        )
    # Existing parking fields must survive the injection unchanged.
    for key, value in parking.items():
        if key == "historical_experience":
            continue
        if after_parking.get(key) != value:
            return _error_result(
                session_id=session_id,
                retrieval_status=retrieval.status,
                error=f"existing parking field {key!r} changed",
                before=before if isinstance(before, int) else None,
                after=after,
                experience_ids=experience_ids,
                block=block,
            )

    return ExperienceInjectionResult(
        injected=True,
        retrieval_status=retrieval.status,
        session_id=session_id,
        context_revision_before=before if isinstance(before, int) else None,
        context_revision_after=after,
        experience_ids=experience_ids,
        historical_experience=block,
        error=None,
        response={
            "accepted": accepted,
            "observation_status": observation,
            "context_revision": after,
        },
    )


def retrieve_and_inject_experience(
    host_client: Any,
    session_id: str,
    scene: ParkingSceneQuery,
    *,
    memory_client: Optional[AgentKernelMemoryClient] = None,
    limit: int = MAX_INJECTED_EXPERIENCES,
    create_session: bool = True,
    request_id_prefix: str = "cap09a02-experience",
) -> tuple[ExperienceRetrieval, ExperienceInjectionResult]:
    """The complete historical-experience preparation for one Session.

    Retrieval and injection remain best-effort: an unavailable Memory
    or a Context update failure returns a result and does not create a
    second lifecycle or block the caller's planning flow.
    """

    if type(limit) is not int or not 1 <= limit <= MAX_INJECTED_EXPERIENCES:
        raise ValueError(
            f"limit must be an int in [1, {MAX_INJECTED_EXPERIENCES}]"
        )
    retrieval = retrieve_parking_experiences(
        scene, client=memory_client, limit=limit
    )
    injection = inject_historical_experience(
        host_client,
        session_id,
        retrieval,
        create_session=create_session,
        request_id_prefix=request_id_prefix,
        limit=limit,
    )
    return retrieval, injection
