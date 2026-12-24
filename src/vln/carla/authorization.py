"""Kernel experiment-authorization verification for the CARLA bridge.

CAP-16.03.03. This module is the single Python implementation of the exact
byte framing produced by the Agent-Kernel ``HmacSha256Signer``:

    b"ak-exp-auth-v1\\n"
    + u64_be(len(request_id))   + request_id   (UTF-8)
    + u64_be(len(capability_id)) + capability_id (UTF-8)
    + u64_be(len(payload))      + payload      (UTF-8, exact original bytes)

The Host signs that framing and forwards the exact payload string as
``raw_payload``. The bridge verifies the same bytes; it never re-serializes a
parsed JSON object for verification.

This module performs no network, CARLA, Kernel or filesystem access. The key
is supplied by trusted Host configuration (environment), never by a request.
"""

from __future__ import annotations

import hashlib
import hmac
import json
import math
import os
import secrets
import threading
from dataclasses import dataclass, field
from typing import Any, Mapping, Optional

__all__ = [
    "AUTHORIZATION_ALGORITHM",
    "AUTHORIZATION_SCHEMA_VERSION",
    "SCHEDULE_SCHEMA_VERSION",
    "AuthorizationError",
    "AuthorizationConfigError",
    "ExperimentAuthorizationExpectation",
    "ExperimentalPayload",
    "VerifiedAuthorization",
    "encode_authorization_bytes",
    "parse_experimental_payload",
    "verify_experimental_request",
    "load_authorization_config_from_env",
    "optional_authorization_config_from_env",
    "resolve_local_authorization_config",
    "authorization_config_environment",
]

AUTHORIZATION_ALGORITHM = "HMAC-SHA256"
#: Version of the ``experimental_authorization`` envelope (Host contract).
AUTHORIZATION_SCHEMA_VERSION = "1"
#: Version of the schedule payload the experiment binding covers.
SCHEDULE_SCHEMA_VERSION = "1"

_FRAMING_PREFIX = b"ak-exp-auth-v1\n"
_EXPERIMENTAL_FIELD = "experimental_authorization"
_CONTRACT_VERSION = "2"
_DIGEST_HEX_CHARS = 64
_MAX_EXPERIMENT_ID_CHARS = 128
_MAX_SCHEDULE_SCHEMA_CHARS = 128

_V2_TOP_LEVEL_KEYS = frozenset(
    {"contract_version", "intent_id", "action", "target", _EXPERIMENTAL_FIELD}
)
_V2_ENVELOPE_KEYS = frozenset(
    {
        "schema_version",
        "experiment_id",
        "schedule_schema_version",
        "schedule_digest",
        "binding_digest",
    }
)
_PROOF_KEYS = frozenset({"algorithm", "key_id", "digest", "signature"})


class AuthorizationError(ValueError):
    """The request is not a valid, verifiable experiment authorization."""


class AuthorizationConfigError(ValueError):
    """The trusted Host authorization configuration is missing or invalid."""


def _is_non_blank(value: object) -> bool:
    return type(value) is str and any(not ch.isspace() for ch in value)


def _finite_number(value: object) -> bool:
    if type(value) is int:
        return True
    return type(value) is float and math.isfinite(value)


def _exact_target(value: object) -> dict:
    if not isinstance(value, Mapping) or set(value) != {"x", "y", "heading"}:
        raise AuthorizationError(
            "target must be an object with exactly x, y, heading"
        )
    for key in ("x", "y", "heading"):
        if not _finite_number(value[key]):
            raise AuthorizationError(f"target.{key} must be a finite number")
    return {key: value[key] for key in ("x", "y", "heading")}


def _is_digest(value: object) -> bool:
    if type(value) is not str or len(value) != _DIGEST_HEX_CHARS:
        return False
    return all(ch in "0123456789abcdefABCDEF" for ch in value)


def _utc_u64_be(value: int) -> bytes:
    if value < 0 or value >= 1 << 64:
        raise AuthorizationError("framing length is out of range")
    return value.to_bytes(8, "big")


def encode_authorization_bytes(
    request_id: str, capability_id: str, raw_payload: str
) -> bytes:
    """Return the exact bytes signed by the Kernel for one invocation."""

    try:
        request_bytes = request_id.encode("utf-8")
        capability_bytes = capability_id.encode("utf-8")
        payload_bytes = raw_payload.encode("utf-8")
    except (AttributeError, UnicodeEncodeError) as exc:
        raise AuthorizationError(
            f"authorization inputs are not valid UTF-8 strings: {exc}"
        ) from exc
    return (
        _FRAMING_PREFIX
        + _utc_u64_be(len(request_bytes))
        + request_bytes
        + _utc_u64_be(len(capability_bytes))
        + capability_bytes
        + _utc_u64_be(len(payload_bytes))
        + payload_bytes
    )


def _reject_duplicate_pairs(pairs: list[tuple[str, Any]]) -> dict:
    result: dict[str, Any] = {}
    for key, value in pairs:
        if key in result:
            raise AuthorizationError(f"duplicate JSON key: {key!r}")
        result[key] = value
    return result


def _reject_constant(name: str) -> Any:
    raise AuthorizationError(f"non-standard JSON constant: {name}")


@dataclass(frozen=True)
class ExperimentalPayload:
    """A strict AgentIntent v2 payload parsed from the signed raw bytes."""

    raw_payload: str
    raw_object: Mapping[str, Any]
    intent_id: str
    target: Mapping[str, Any]
    schema_version: str
    experiment_id: str
    schedule_schema_version: str
    schedule_digest: str
    binding_digest: str


def parse_experimental_payload(raw_payload: object) -> ExperimentalPayload:
    """Parse and strictly validate one signed v2 payload.

    The raw string is used only for parsing/validation; it is never
    re-serialized for signature verification.
    """

    if type(raw_payload) is not str or not _is_non_blank(raw_payload):
        raise AuthorizationError("raw_payload must be a non-blank string")
    try:
        parsed = json.loads(
            raw_payload,
            object_pairs_hook=_reject_duplicate_pairs,
            parse_constant=_reject_constant,
        )
    except AuthorizationError:
        raise
    except (UnicodeDecodeError, ValueError) as exc:
        raise AuthorizationError(f"raw_payload is not valid JSON: {exc}") from exc
    if not isinstance(parsed, Mapping):
        raise AuthorizationError("raw_payload must be a JSON object")
    if set(parsed) != _V2_TOP_LEVEL_KEYS:
        raise AuthorizationError("unexpected AgentIntent v2 field set")
    if parsed.get("contract_version") != _CONTRACT_VERSION:
        raise AuthorizationError("raw_payload is not AgentIntent contract_version 2")
    if parsed.get("action") != "parking.move":
        raise AuthorizationError("raw_payload action is not parking.move")
    intent_id = parsed.get("intent_id")
    if not _is_non_blank(intent_id):
        raise AuthorizationError("raw_payload intent_id must be a non-blank string")
    if len(intent_id) > _MAX_EXPERIMENT_ID_CHARS:
        raise AuthorizationError("raw_payload intent_id exceeds 128 characters")
    target = _exact_target(parsed.get("target"))

    envelope = parsed.get(_EXPERIMENTAL_FIELD)
    if not isinstance(envelope, Mapping):
        raise AuthorizationError(
            "experimental_authorization must be a JSON object"
        )
    if set(envelope) != _V2_ENVELOPE_KEYS:
        raise AuthorizationError(
            "experimental_authorization has an unexpected field set"
        )
    schema_version = envelope.get("schema_version")
    if schema_version != AUTHORIZATION_SCHEMA_VERSION:
        raise AuthorizationError(
            "unsupported experimental_authorization schema_version"
        )
    experiment_id = envelope.get("experiment_id")
    if not _is_non_blank(experiment_id):
        raise AuthorizationError(
            "experimental_authorization.experiment_id must be non-blank"
        )
    if len(experiment_id) > _MAX_EXPERIMENT_ID_CHARS:
        raise AuthorizationError(
            "experimental_authorization.experiment_id exceeds 128 characters"
        )
    schedule_schema_version = envelope.get("schedule_schema_version")
    if not _is_non_blank(schedule_schema_version):
        raise AuthorizationError(
            "experimental_authorization.schedule_schema_version must be "
            "non-blank"
        )
    if len(schedule_schema_version) > _MAX_SCHEDULE_SCHEMA_CHARS:
        raise AuthorizationError(
            "experimental_authorization.schedule_schema_version exceeds 128 "
            "characters"
        )
    schedule_digest = envelope.get("schedule_digest")
    if not _is_digest(schedule_digest):
        raise AuthorizationError(
            "experimental_authorization.schedule_digest must be a "
            "64-character hex digest"
        )
    binding_digest = envelope.get("binding_digest")
    if not _is_digest(binding_digest):
        raise AuthorizationError(
            "experimental_authorization.binding_digest must be a "
            "64-character hex digest"
        )

    return ExperimentalPayload(
        raw_payload=raw_payload,
        raw_object=dict(parsed),
        intent_id=intent_id,
        target=target,
        schema_version=schema_version,
        experiment_id=experiment_id,
        schedule_schema_version=schedule_schema_version,
        schedule_digest=schedule_digest,
        binding_digest=binding_digest,
    )


_VERIFIED_TOKEN = object()


@dataclass(frozen=True)
class VerifiedAuthorization:
    """A bridge-owned proof that one experiment request was verified.

    Construction requires the module-private token; ordinary callers and
    request dictionaries cannot produce this type.
    """

    request_id: str
    capability_id: str
    intent_id: str
    target: Mapping[str, Any]
    raw_payload: str
    experiment_id: str
    schedule_schema_version: str
    schedule_digest: str
    binding_digest: str
    session_id: str
    context_revision: int
    key_id: str
    digest: str
    signature: str
    algorithm: str = AUTHORIZATION_ALGORITHM
    _token: object = field(default=None, repr=False, compare=False)

    def __post_init__(self) -> None:
        if self._token is not _VERIFIED_TOKEN:
            raise TypeError(
                "VerifiedAuthorization must be constructed by the bridge "
                "verification path"
            )


@dataclass(frozen=True)
class ExperimentAuthorizationExpectation:
    """Trusted-side expected experiment binding registered with a permit.

    This is not a verification result. It is what the local driver expects the
    Kernel-signed envelope to contain; the bridge compares the verified
    envelope against it.
    """

    experiment_id: str
    schedule_schema_version: str
    schedule_digest: str
    binding_digest: str
    session_id: str
    context_revision: int

    def __post_init__(self) -> None:
        if not _is_non_blank(self.experiment_id):
            raise ValueError("expected experiment_id must be non-blank")
        if self.schedule_schema_version != SCHEDULE_SCHEMA_VERSION:
            raise ValueError(
                "expected schedule_schema_version must be "
                f"{SCHEDULE_SCHEMA_VERSION!r}"
            )
        if not _is_digest(self.schedule_digest):
            raise ValueError("expected schedule_digest must be 64-hex")
        if not _is_digest(self.binding_digest):
            raise ValueError("expected binding_digest must be 64-hex")
        if not _is_non_blank(self.session_id):
            raise ValueError("expected session_id must be non-blank")
        if type(self.context_revision) is not int or self.context_revision < 0:
            raise ValueError("expected context_revision must be a non-negative int")


def _constant_time_equal(left: str, right: str) -> bool:
    try:
        return hmac.compare_digest(
            left.encode("utf-8"), right.encode("utf-8")
        )
    except (AttributeError, UnicodeEncodeError):
        return False


def _proof_fields(proof: object) -> dict:
    if not isinstance(proof, Mapping) or set(proof) != _PROOF_KEYS:
        raise AuthorizationError(
            "authorization proof must have exactly algorithm/key_id/digest/"
            "signature"
        )
    for key in _PROOF_KEYS:
        value = proof[key]
        if type(value) is not str or not value:
            raise AuthorizationError(f"authorization.{key} must be a string")
    return dict(proof)


def verify_experimental_request(
    request: Mapping[str, Any],
    *,
    authorization_key: bytes,
    authorization_key_id: str,
) -> VerifiedAuthorization:
    """Verify one Host-forwarded v2 request and return a trusted result.

    The caller (bridge) must have already checked its transport token. This
    function checks the Kernel proof over the exact ``raw_payload`` string and
    binds the experiment identity, session and context revision.
    """

    if type(authorization_key) is not bytes or len(authorization_key) < 32:
        raise AuthorizationError("authorization key is not configured")
    if not _is_non_blank(authorization_key_id):
        raise AuthorizationError("authorization key_id is not configured")
    if not isinstance(request, Mapping):
        raise AuthorizationError("request must be a mapping")

    request_id = request.get("request_id")
    capability_id = request.get("capability_id")
    if not _is_non_blank(request_id):
        raise AuthorizationError("request_id must be a non-blank string")
    if not _is_non_blank(capability_id):
        raise AuthorizationError("capability_id must be a non-blank string")

    proof = _proof_fields(request.get("authorization"))
    if not _constant_time_equal(
        proof["algorithm"], AUTHORIZATION_ALGORITHM
    ):
        raise AuthorizationError("unsupported authorization algorithm")
    if not _constant_time_equal(proof["key_id"], authorization_key_id):
        raise AuthorizationError("unknown authorization key_id")

    parsed = parse_experimental_payload(request.get("raw_payload"))
    framing = encode_authorization_bytes(
        request_id, capability_id, parsed.raw_payload
    )
    expected_digest = hashlib.sha256(framing).hexdigest()
    expected_signature = hmac.new(
        authorization_key, framing, hashlib.sha256
    ).hexdigest()
    if not _constant_time_equal(proof["digest"], expected_digest):
        raise AuthorizationError("authorization digest does not match raw_payload")
    if not _constant_time_equal(proof["signature"], expected_signature):
        raise AuthorizationError(
            "authorization signature does not match raw_payload"
        )

    payload_object = request.get("payload")
    if not isinstance(payload_object, Mapping):
        raise AuthorizationError("payload must be a JSON object")
    if dict(payload_object) != parsed.raw_object:
        raise AuthorizationError("payload does not match raw_payload")
    if request.get("intent_id") != parsed.intent_id:
        raise AuthorizationError("intent_id does not match raw_payload")

    session_id = request.get("session_id")
    if not _is_non_blank(session_id):
        raise AuthorizationError(
            "experimental authorization requires a non-blank session_id"
        )
    context_revision = request.get("expected_context_revision")
    if type(context_revision) is not int or context_revision < 0:
        raise AuthorizationError(
            "experimental authorization requires a non-negative "
            "expected_context_revision"
        )

    return VerifiedAuthorization(
        request_id=request_id,
        capability_id=capability_id,
        intent_id=parsed.intent_id,
        target=parsed.target,
        raw_payload=parsed.raw_payload,
        experiment_id=parsed.experiment_id,
        schedule_schema_version=parsed.schedule_schema_version,
        schedule_digest=parsed.schedule_digest,
        binding_digest=parsed.binding_digest,
        session_id=session_id,
        context_revision=context_revision,
        key_id=proof["key_id"],
        digest=proof["digest"],
        signature=proof["signature"],
        _token=_VERIFIED_TOKEN,
    )


def optional_authorization_config_from_env(
    env: Optional[Mapping[str, str]] = None,
) -> tuple[Optional[bytes], Optional[str]]:
    """Normal production path: never require the experimental signer key.

    The standard Kernel Permit/HMAC path does not use this optional
    authorization envelope.  A partial or malformed experimental configuration
    must not block an otherwise valid normal parking task; the strict loader
    remains the authority for experiment mode.
    """

    try:
        return load_authorization_config_from_env(env)
    except AuthorizationConfigError:
        return None, None


def load_authorization_config_from_env(
    env: Optional[Mapping[str, str]] = None,
) -> tuple[Optional[bytes], Optional[str]]:
    """Load the trusted bridge key configuration.

    Both variables must be present together. No key is generated and no
    request-supplied key is accepted. Returns ``(None, None)`` when the
    authorization feature is not configured (v1 stays available).
    """

    source = os.environ if env is None else env
    key_text = source.get("VLN_KERNEL_AUTHORIZATION_KEY")
    key_id = source.get("VLN_KERNEL_AUTHORIZATION_KEY_ID")
    key_present = type(key_text) is str and key_text != ""
    key_id_present = type(key_id) is str and key_id != ""
    if not key_present and not key_id_present:
        return None, None
    if not key_present or not key_id_present:
        raise AuthorizationConfigError(
            "VLN_KERNEL_AUTHORIZATION_KEY and "
            "VLN_KERNEL_AUTHORIZATION_KEY_ID must be set together"
        )
    if not _is_non_blank(key_id):
        raise AuthorizationConfigError(
            "VLN_KERNEL_AUTHORIZATION_KEY_ID must be non-blank"
        )
    if len(key_id) > 128:
        raise AuthorizationConfigError(
            "VLN_KERNEL_AUTHORIZATION_KEY_ID exceeds 128 characters"
        )
    if key_text.startswith("hex:"):
        digits = key_text[4:]
        if len(digits) % 2 != 0:
            raise AuthorizationConfigError(
                "authorization key hex encoding has odd length"
            )
        try:
            key_bytes = bytes.fromhex(digits)
        except ValueError as exc:
            raise AuthorizationConfigError(
                "authorization key is not valid hexadecimal"
            ) from exc
    else:
        key_bytes = key_text.encode("utf-8")
    if len(key_bytes) < 32:
        raise AuthorizationConfigError(
            "authorization key must be at least 32 bytes"
        )
    return key_bytes, key_id


_PROCESS_AUTHORIZATION_LOCK = threading.Lock()
_PROCESS_AUTHORIZATION_CONFIG: Optional[tuple[bytes, str]] = None


def resolve_local_authorization_config(
    env: Optional[Mapping[str, str]] = None,
) -> tuple[bytes, str]:
    """Return the deployment signer configuration without requiring operator env.

    When both environment variables are present the strict loader validates
    and uses them unchanged.  When neither is set, one random 32-byte key is
    created for this process and reused by every Host/Bridge created from it;
    callers pass the same pair to the Kernel Host child environment via
    :func:`authorization_config_environment`.  Partial or malformed
    configuration still fails closed.
    """

    global _PROCESS_AUTHORIZATION_CONFIG
    key, key_id = load_authorization_config_from_env(env)
    if key is not None and key_id is not None:
        return key, key_id
    with _PROCESS_AUTHORIZATION_LOCK:
        if _PROCESS_AUTHORIZATION_CONFIG is None:
            _PROCESS_AUTHORIZATION_CONFIG = (
                secrets.token_bytes(32),
                f"vln-local-{secrets.token_hex(12)}",
            )
        return _PROCESS_AUTHORIZATION_CONFIG


def authorization_config_environment(
    key: bytes, key_id: str
) -> dict[str, str]:
    """Serialize a resolved signer pair for the Kernel Host child environment."""

    if type(key) is not bytes or len(key) < 32:
        raise AuthorizationConfigError("authorization key must be >= 32 bytes")
    if not _is_non_blank(key_id) or len(key_id) > 128:
        raise AuthorizationConfigError("authorization key_id is invalid")
    return {
        "VLN_KERNEL_AUTHORIZATION_KEY": "hex:" + key.hex(),
        "VLN_KERNEL_AUTHORIZATION_KEY_ID": key_id,
    }
