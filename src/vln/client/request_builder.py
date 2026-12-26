"""Bridge a validated :class:`~vln.intent.agent_intent.AgentIntent` to an IPC :class:`~vln.ipc.envelope.Request`.

This module is a pure, side-effect-free data layer. It performs **no** IPC,
constructs **no** host and submits **nothing**; it only maps an already
validated intent value onto the existing IPC v1 request envelope
(:mod:`vln.ipc.envelope`). It never re-parses raw model text, never repairs or
rewrites the intent, and never invents protocol fields.

Mapping (all from the frozen AgentIntent v1 contract):

* ``capability_id`` <- ``intent.action`` (``"parking.move"`` in v1);
* ``payload``       <- ``intent.to_payload()`` (the authoritative serialization);
* ``request_id``    <- supplied by the caller, per the existing ``Request``
  contract. It is **not** derived from ``intent.intent_id``: the two are
  independent identities (an intent_id is a semantic-intent id; a request_id is
  the IPC correlation id). This bridge never equates them.

The bridge owns no idempotency, deduplication, retry or exactly-once claim;
``request_id`` is not treated as an idempotency key.
"""

from __future__ import annotations

import json
from typing import Mapping

from vln.intent import AgentIntent
from vln.ipc.envelope import Request

__all__ = ["build_request", "build_experimental_request"]


def build_request(
    intent: AgentIntent,
    *,
    request_id: str,
    session_id: str | None = None,
    expected_context_revision: int | None = None,
    domain: dict | None = None,
) -> Request:
    """Map a validated :class:`AgentIntent` to an IPC v1 :class:`Request`.

    Raises :class:`TypeError` when ``intent`` is not an :class:`AgentIntent`
    instance: the bridge accepts only an already-validated intent value and
    never silently coerces, repairs or accepts an arbitrary object. The intent
    itself is already validated by its own authoritative contract, so no field
    is re-checked, defaulted or rewritten here.

    The optional persistent-session fields are transport metadata only; they do
    not alter the AgentIntent payload.
    """

    if not isinstance(intent, AgentIntent):
        raise TypeError(
            "build_request expects a validated AgentIntent, "
            f"got {type(intent).__name__}"
        )

    return Request(
        request_id=request_id,
        capability_id=intent.action,
        payload=intent.to_payload(),
        session_id=session_id,
        expected_context_revision=expected_context_revision,
        domain=domain,
    )


def build_experimental_request(
    intent: AgentIntent,
    *,
    request_id: str,
    experimental_authorization: Mapping[str, object],
    session_id: str,
    expected_context_revision: int,
    domain: dict | None = None,
) -> Request:
    """Map a validated intent plus a signed experiment envelope to IPC v2.

    The envelope is produced by
    :func:`vln.carla.steering_experiment_runtime.build_experiment_envelope` and
    is serialized verbatim into the AgentIntent v2 payload. The Kernel signs
    the resulting payload string; this builder performs no signing and never
    invents experiment fields.
    """

    if not isinstance(intent, AgentIntent):
        raise TypeError(
            "build_experimental_request expects a validated AgentIntent, "
            f"got {type(intent).__name__}"
        )
    if not isinstance(experimental_authorization, Mapping):
        raise TypeError("experimental_authorization must be a mapping")
    if type(session_id) is not str or session_id.strip() == "":
        raise ValueError("session_id must be a non-blank string")
    if type(expected_context_revision) is not int or expected_context_revision < 0:
        raise ValueError("expected_context_revision must be a non-negative int")

    payload_object = {
        "contract_version": "2",
        "intent_id": intent.intent_id,
        "action": intent.action,
        "target": intent.target.to_object(),
        "experimental_authorization": dict(experimental_authorization),
    }
    return Request(
        request_id=request_id,
        capability_id=intent.action,
        payload=json.dumps(payload_object, separators=(",", ":")),
        session_id=session_id,
        expected_context_revision=expected_context_revision,
        domain=domain,
    )
