"""CAP-SIM-LOOP-14: unified parking episode record (R1 integrity revision).

One episode record per real parking task run — SUCCESS, FAILURE and
INCOMPLETE alike — so later scene retrieval and planning reuse have a
single, honest input. This module is a thin unifyier over pieces that
already exist; it is not a second memory framework:

* the SUCCESS verdict reuses :func:`vln.memory.build_parking_experience`
  unchanged: only that builder's full FinalParkingVerifier +
  ParkingCompletionGate + CARLA + Session evidence chain can mark a run
  verified, and only a verified run may be ``SUCCESS``;
* persistence reuses the existing Agent-Kernel Memory host protocol and
  the shared atomic-write helpers from
  :mod:`vln.learning.trajectory_skills.schema`;
* historical ingestion reads the real CARLA ``result.json`` layout
  (the cap-08c-01 mission family and the cap-08c-02 orchestrator family)
  and keeps file references and hashes in place — large telemetry and
  image files are referenced, never copied.

R1 (CAP-SIM-LOOP-14-R1) fixes the WP1 acceptance findings:

* **Evidence provenance (P0).** A file found in the run directory is no
  longer associated just because it exists. Every candidate evidence file
  is identity-checked against the identities the run's own ``result.json``
  *declares* (task/session/mission ids embedded in its own sections,
  including the mission family's legitimate chained cap07b-* stages, plus
  request/intent id prefixes). Files whose identity contradicts the
  declared set are ``CONFLICT``; files without identity metadata are
  ``UNVERIFIABLE``; unreadable ones are ``UNAVAILABLE``; only
  ``VERIFIED`` files enter ``evidence_refs``/``trajectory_refs``. The full
  per-file decision trail is kept in ``evidence_association``. Completion
  files additionally require the run to declare an in-process final
  verification record, so another attempt's or another task's
  ``FINAL_PARKING_VERIFIED`` can never attach to a run whose ``final`` is
  ``null``.
* **Extraction completeness (P1).** Scene geometry keeps the raw obstacle
  points (not just a count) with the run's own coordinate contract, the
  target bay polygon/centre/heading, and the measured ego-relative pose;
  ``kernel_executions`` supports both the integer-count form and the
  structured-list form without fabricating records; ``skill_graph_ref``
  is extracted from declared graph references (else explicitly
  ``UNAVAILABLE``); configured spawn state and the actually measured
  initial vehicle state are recorded separately.
* **Session honesty.** ``session_status`` says ``NO_SESSION`` when the
  result shows no live Agent-Kernel session was ever constructed, even if
  a planned session id string exists.

Honesty rules enforced by the schema (unchanged from WP1):

* ``FAILURE`` and ``INCOMPLETE`` can never carry ``verification_status``
  ``verified``, and ``SUCCESS`` can never exist without it;
* an unknown failure root cause is stored as ``UNKNOWN`` with confidence
  ``0.0``; a confidence above zero requires a named attribution source;
* ``INCOMPLETE`` means the run ended without a terminal parking decision.

Backward compatibility: ``UnifiedEpisode.from_dict`` still reads version-1
payloads (the R1 fields are filled with explicit defaults); version-1
episodes written by WP1 keep loading after this revision.

No CARLA import, no Kernel session, no vehicle motion happens here.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping, Optional

from vln.learning.trajectory_skills.schema import (
    sha256_file,
    write_json_atomic,
)

from .parking_experience import (
    ExperienceStatus,
    ParkingExperience,
    VerificationStatus,
    build_parking_experience,
    scene_context_from_result,
)

__all__ = [
    "ASSOCIATION_CONFLICT",
    "ASSOCIATION_UNAVAILABLE",
    "ASSOCIATION_UNVERIFIABLE",
    "ASSOCIATION_VERIFIED",
    "EPISODE_DOMAIN_NAME",
    "EPISODE_FILENAME",
    "EPISODE_SCHEMA",
    "EPISODE_SCHEMA_VERSION",
    "EpisodeEvidenceError",
    "EpisodeOutcome",
    "EpisodeSchemaError",
    "ROOT_CAUSE_UNKNOWN",
    "SESSION_NO_SESSION",
    "SESSION_RECORDED",
    "SESSION_UNKNOWN",
    "UnifiedEpisode",
    "build_unified_episode",
    "compute_episode_id",
    "ingest_run_directories",
    "ingest_run_result",
    "load_unified_episode",
    "save_unified_episode",
]

EPISODE_SCHEMA = "vln.parking.episode"
EPISODE_SCHEMA_VERSION = 2
EPISODE_DOMAIN_NAME = "vln.parking.episode"
EPISODE_FILENAME = "unified_episode.json"
_RETENTION_POLICY = "parking-episode-v1"

ROOT_CAUSE_UNKNOWN = "UNKNOWN"
ROOT_CAUSE_SOURCE_NONE = "none"
ROOT_CAUSE_SOURCE_TASK_CONTINUATION = "task_continuation"
ROOT_CAUSE_CLASSIFIER_CONFIDENCE = 0.4

#: Evidence-association verdicts (R1).
ASSOCIATION_VERIFIED = "VERIFIED"
ASSOCIATION_UNVERIFIABLE = "UNVERIFIABLE"
ASSOCIATION_CONFLICT = "CONFLICT"
ASSOCIATION_UNAVAILABLE = "UNAVAILABLE"

#: Session-recordedness verdicts (R1).
SESSION_RECORDED = "SESSION_RECORDED"
SESSION_NO_SESSION = "NO_SESSION"
SESSION_UNKNOWN = "UNKNOWN"

#: Identity field names probed in run-declared records and evidence files.
_DECLARED_ID_KEYS = ("task_id", "session_id", "mission_id")
#: Fields whose *value prefix* can bind to a declared id (e.g. request
#: id ``cap07b-04-s01-req-...`` binds to declared ``cap07b-04``).
_ID_PREFIX_KEYS = ("request_id", "intent_id", "execution_id")
#: How many JSONL lines of a telemetry file are probed for identity.
_JSONL_PROBE_LINES = 5

#: Evidence kinds that assert parking completion; associating them
#: additionally requires the run to declare an in-process final record.
_VERIFICATION_FILE_KINDS = frozenset(
    {
        "final_verification_result",
        "completion_gate_decision",
    }
)


class EpisodeOutcome:
    SUCCESS = "SUCCESS"
    FAILURE = "FAILURE"
    INCOMPLETE = "INCOMPLETE"
    ALL = frozenset({SUCCESS, FAILURE, INCOMPLETE})


class EpisodeEvidenceError(ValueError):
    """The input does not identify a real parking task run."""


class EpisodeSchemaError(ValueError):
    """A serialized episode does not match the declared schema."""


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat().replace("+00:00", "Z")


def _nonblank(value: object) -> bool:
    return isinstance(value, str) and value.strip() != ""


def _mapping(value: object, name: str) -> dict[str, Any]:
    if not isinstance(value, Mapping):
        raise EpisodeSchemaError(f"{name} must be an object")
    return dict(value)


def _json_mapping(value: object, name: str) -> dict[str, Any]:
    result = _mapping(value, name)
    try:
        json.dumps(result, sort_keys=True)
    except (TypeError, ValueError) as exc:
        raise EpisodeSchemaError(
            f"{name} is not JSON serializable: {exc}"
        ) from exc
    return result


def _refs(value: object, name: str) -> tuple[dict[str, Any], ...]:
    if value is None:
        return ()
    if not isinstance(value, (list, tuple)):
        raise EpisodeSchemaError(f"{name} must be a list")
    return tuple(
        _json_mapping(item, f"{name}[{index}]")
        for index, item in enumerate(value)
    )


def _require_exact_fields(
    value: Mapping[str, Any], expected: tuple[str, ...], name: str
) -> None:
    keys = set(value)
    required = set(expected)
    missing = required - keys
    extra = keys - required
    if missing:
        raise EpisodeSchemaError(f"{name} is missing fields: {sorted(missing)}")
    if extra:
        raise EpisodeSchemaError(
            f"{name} has unsupported fields: {sorted(extra)}"
        )


def _validate_timestamp(value: object, name: str) -> str:
    if not _nonblank(value):
        raise EpisodeSchemaError(f"{name} must be a non-blank ISO-8601 string")
    text = str(value).strip().replace("Z", "+00:00")
    try:
        parsed = datetime.fromisoformat(text)
    except ValueError as exc:
        raise EpisodeSchemaError(f"{name} is not ISO-8601: {value!r}") from exc
    if parsed.tzinfo is None:
        raise EpisodeSchemaError(f"{name} must include a timezone")
    return str(value)


_TOP_LEVEL_FIELDS = (
    "schema_version",
    "episode_id",
    "task_id",
    "source_session_id",
    "session_status",
    "created_at",
    "source",
    "result_status",
    "verification_status",
    "parking_experience_id",
    "scene_features",
    "task_constraints",
    "initial_vehicle_state",
    "selected_target",
    "candidate_summary",
    "skill_graph_ref",
    "skill_graph_status",
    "kernel_execution",
    "trajectory_refs",
    "stage_results",
    "motion_feedback_refs",
    "outcome",
    "failed_stage",
    "failure_reason",
    "root_cause",
    "root_cause_confidence",
    "root_cause_source",
    "evidence_refs",
    "evidence_association",
)

#: New in R1; version-1 payloads may omit these and :meth:`from_v1_payload`
#: fills explicit defaults.


@dataclass(frozen=True)
class UnifiedEpisode:
    """One real parking task run, regardless of how it ended."""

    schema_version: int
    episode_id: str
    task_id: str
    source_session_id: str
    session_status: str
    created_at: str
    source: str
    result_status: Optional[str]
    verification_status: str
    parking_experience_id: Optional[str]
    scene_features: Mapping[str, Any]
    task_constraints: Mapping[str, Any]
    initial_vehicle_state: Mapping[str, Any]
    selected_target: Mapping[str, Any]
    candidate_summary: Mapping[str, Any]
    skill_graph_ref: Optional[str]
    skill_graph_status: str
    kernel_execution: Mapping[str, Any]
    trajectory_refs: tuple[Mapping[str, Any], ...]
    stage_results: tuple[Mapping[str, Any], ...]
    motion_feedback_refs: tuple[Mapping[str, Any], ...]
    outcome: str
    failed_stage: Optional[str]
    failure_reason: Optional[str]
    root_cause: str
    root_cause_confidence: float
    root_cause_source: str
    evidence_refs: tuple[Mapping[str, Any], ...]
    evidence_association: tuple[Mapping[str, Any], ...]

    def __post_init__(self) -> None:
        if self.schema_version not in (1, EPISODE_SCHEMA_VERSION):
            raise EpisodeSchemaError(
                f"unsupported schema_version {self.schema_version!r}; "
                f"expected <= {EPISODE_SCHEMA_VERSION}"
            )
        if not _nonblank(self.episode_id) or not self.episode_id.startswith(
            "pep-"
        ):
            raise EpisodeSchemaError("episode_id must be a pep-* id")
        for name in ("task_id", "source_session_id", "source"):
            if not _nonblank(getattr(self, name)):
                raise EpisodeSchemaError(f"{name} must be non-blank")
        if self.session_status not in (
            SESSION_RECORDED,
            SESSION_NO_SESSION,
            SESSION_UNKNOWN,
        ):
            raise EpisodeSchemaError(
                f"unknown session_status {self.session_status!r}"
            )
        if self.result_status is not None and not _nonblank(
            self.result_status
        ):
            raise EpisodeSchemaError("result_status must be None or non-blank")
        if self.verification_status not in VerificationStatus.ALL:
            raise EpisodeSchemaError(
                f"unknown verification_status {self.verification_status!r}"
            )
        if self.parking_experience_id is not None and not _nonblank(
            self.parking_experience_id
        ):
            raise EpisodeSchemaError(
                "parking_experience_id must be None or non-blank"
            )
        _validate_timestamp(self.created_at, "created_at")
        if self.skill_graph_ref is not None and not _nonblank(
            self.skill_graph_ref
        ):
            raise EpisodeSchemaError("skill_graph_ref must be None or non-blank")
        if self.skill_graph_status not in (
            "VERIFIED",
            "UNAVAILABLE",
            "UNVERIFIABLE",
        ):
            raise EpisodeSchemaError(
                f"unknown skill_graph_status {self.skill_graph_status!r}"
            )
        if self.skill_graph_ref is None and self.skill_graph_status == "VERIFIED":
            raise EpisodeSchemaError(
                "a VERIFIED skill graph reference requires skill_graph_ref"
            )

        for name in (
            "scene_features",
            "task_constraints",
            "initial_vehicle_state",
            "selected_target",
            "candidate_summary",
            "kernel_execution",
        ):
            object.__setattr__(
                self, name, _json_mapping(getattr(self, name), name)
            )
        for name in (
            "trajectory_refs",
            "stage_results",
            "motion_feedback_refs",
            "evidence_refs",
            "evidence_association",
        ):
            object.__setattr__(self, name, _refs(getattr(self, name), name))

        if self.outcome not in EpisodeOutcome.ALL:
            raise EpisodeSchemaError(f"unknown outcome {self.outcome!r}")
        if self.outcome == EpisodeOutcome.SUCCESS:
            # The single allowed path to SUCCESS: the reused strict
            # verification chain marked the run verified.
            if self.verification_status != VerificationStatus.VERIFIED:
                raise EpisodeSchemaError(
                    "SUCCESS requires the FinalParkingVerifier + "
                    "ParkingCompletionGate chain to be verified"
                )
            if self.parking_experience_id is None:
                raise EpisodeSchemaError(
                    "SUCCESS requires the linked verified ParkingExperience id"
                )
        else:
            if self.verification_status == VerificationStatus.VERIFIED:
                raise EpisodeSchemaError(
                    f"a {self.outcome} episode can never claim verified evidence"
                )
        if self.outcome == EpisodeOutcome.FAILURE and not _nonblank(
            self.failure_reason
        ):
            raise EpisodeSchemaError("a FAILURE episode requires failure_reason")
        for name in ("failed_stage", "failure_reason"):
            value = getattr(self, name)
            if value is not None and not _nonblank(value):
                raise EpisodeSchemaError(f"{name} must be None or non-blank")

        if not _nonblank(self.root_cause):
            raise EpisodeSchemaError("root_cause must be non-blank")
        confidence = self.root_cause_confidence
        if (
            type(confidence) not in (int, float)
            or not math.isfinite(float(confidence))
            or not 0.0 <= float(confidence) <= 1.0
        ):
            raise EpisodeSchemaError(
                "root_cause_confidence must be a finite number in [0, 1]"
            )
        object.__setattr__(self, "root_cause_confidence", float(confidence))
        if not _nonblank(self.root_cause_source):
            raise EpisodeSchemaError("root_cause_source must be non-blank")
        if self.root_cause == ROOT_CAUSE_UNKNOWN:
            # UNKNOWN is never promoted to a verified fact.
            if self.root_cause_confidence != 0.0:
                raise EpisodeSchemaError(
                    "an UNKNOWN root cause must carry confidence 0.0"
                )
            if self.root_cause_source != ROOT_CAUSE_SOURCE_NONE:
                raise EpisodeSchemaError(
                    "an UNKNOWN root cause cannot claim an attribution source"
                )
        elif self.root_cause_confidence <= 0.0:
            raise EpisodeSchemaError(
                "a known root cause must carry confidence above 0.0"
            )

        # Only VERIFIED associations may enter the effective evidence refs
        # (the association report keeps the full trail, rejections included).
        for ref in self.evidence_refs:
            status = ref.get("association")
            if status is not None and status != ASSOCIATION_VERIFIED:
                raise EpisodeSchemaError(
                    "evidence_refs may only contain VERIFIED associations; "
                    f"got {status!r} for {ref.get('ref')!r}"
                )

    def to_dict(self) -> dict[str, Any]:
        return {
            "schema_version": self.schema_version,
            "episode_id": self.episode_id,
            "task_id": self.task_id,
            "source_session_id": self.source_session_id,
            "session_status": self.session_status,
            "created_at": self.created_at,
            "source": self.source,
            "result_status": self.result_status,
            "verification_status": self.verification_status,
            "parking_experience_id": self.parking_experience_id,
            "scene_features": dict(self.scene_features),
            "task_constraints": dict(self.task_constraints),
            "initial_vehicle_state": dict(self.initial_vehicle_state),
            "selected_target": dict(self.selected_target),
            "candidate_summary": dict(self.candidate_summary),
            "skill_graph_ref": self.skill_graph_ref,
            "skill_graph_status": self.skill_graph_status,
            "kernel_execution": dict(self.kernel_execution),
            "trajectory_refs": [dict(ref) for ref in self.trajectory_refs],
            "stage_results": [dict(item) for item in self.stage_results],
            "motion_feedback_refs": [
                dict(ref) for ref in self.motion_feedback_refs
            ],
            "outcome": self.outcome,
            "failed_stage": self.failed_stage,
            "failure_reason": self.failure_reason,
            "root_cause": self.root_cause,
            "root_cause_confidence": self.root_cause_confidence,
            "root_cause_source": self.root_cause_source,
            "evidence_refs": [dict(ref) for ref in self.evidence_refs],
            "evidence_association": [
                dict(item) for item in self.evidence_association
            ],
        }

    @classmethod
    def from_dict(cls, value: object) -> "UnifiedEpisode":
        data = _mapping(value, "UnifiedEpisode")
        _require_exact_fields(data, _TOP_LEVEL_FIELDS, "UnifiedEpisode")
        return cls(
            schema_version=data["schema_version"],
            episode_id=data["episode_id"],
            task_id=data["task_id"],
            source_session_id=data["source_session_id"],
            session_status=data["session_status"],
            created_at=data["created_at"],
            source=data["source"],
            result_status=data["result_status"],
            verification_status=data["verification_status"],
            parking_experience_id=data["parking_experience_id"],
            scene_features=data["scene_features"],
            task_constraints=data["task_constraints"],
            initial_vehicle_state=data["initial_vehicle_state"],
            selected_target=data["selected_target"],
            candidate_summary=data["candidate_summary"],
            skill_graph_ref=data["skill_graph_ref"],
            skill_graph_status=data["skill_graph_status"],
            kernel_execution=data["kernel_execution"],
            trajectory_refs=data["trajectory_refs"],
            stage_results=data["stage_results"],
            motion_feedback_refs=data["motion_feedback_refs"],
            outcome=data["outcome"],
            failed_stage=data["failed_stage"],
            failure_reason=data["failure_reason"],
            root_cause=data["root_cause"],
            root_cause_confidence=data["root_cause_confidence"],
            root_cause_source=data["root_cause_source"],
            evidence_refs=data["evidence_refs"],
            evidence_association=data["evidence_association"],
        )

    def canonical_json(self) -> str:
        return json.dumps(
            self.to_dict(),
            sort_keys=True,
            separators=(",", ":"),
            ensure_ascii=False,
        )

    def to_memory_metadata(self) -> dict[str, Any]:
        tags = ["vln", "parking", "episode", self.outcome.lower()]
        bay_id = self.selected_target.get("bay_id")
        if _nonblank(bay_id):
            tags.append(f"bay:{bay_id}")
        return {
            "core": {
                "name": EPISODE_SCHEMA,
                "label": self.episode_id,
                "description": (
                    f"{self.outcome} parking episode from session "
                    f"{self.source_session_id}"
                ),
                "tags": tags,
                "creation_time_us": _microseconds(self.created_at),
            },
            "version": self.schema_version,
            "classification": EPISODE_SCHEMA,
            "retention_policy": _RETENTION_POLICY,
            "annotations": [
                f"session:{self.source_session_id}",
                f"outcome:{self.outcome}",
                f"verification:{self.verification_status}",
                f"task:{self.task_id}",
            ],
        }

    @classmethod
    def from_v1_payload(cls, data: Mapping[str, Any]) -> "UnifiedEpisode":
        """Load a WP1 version-1 payload with explicit R1 defaults.

        The defaults deliberately degrade rather than invent: session and
        skill-graph status become ``UNKNOWN``/``UNAVAILABLE``, no kernel
        execution detail, no association trail (v1 refs are preserved
        as-is for traceability but carry no association claim).
        """

        payload = dict(data)
        payload["schema_version"] = 1
        payload.setdefault("session_status", SESSION_UNKNOWN)
        payload.setdefault("skill_graph_status", "UNAVAILABLE")
        payload.setdefault("kernel_execution", {"form": "unavailable"})
        payload.setdefault("evidence_association", ())
        initial = payload.get("initial_vehicle_state")
        if isinstance(initial, Mapping) and "observed" not in initial:
            payload["initial_vehicle_state"] = {
                "configured_spawn": {"available": False},
                "observed": dict(initial),
                "upgraded_from_v1": True,
            }
        return cls(**payload)


def _microseconds(value: str) -> int:
    parsed = datetime.fromisoformat(value.strip().replace("Z", "+00:00"))
    utc = parsed.astimezone(timezone.utc)
    epoch = datetime(1970, 1, 1, tzinfo=timezone.utc)
    delta = utc - epoch
    return (
        delta.days * 86_400 * 1_000_000
        + delta.seconds * 1_000_000
        + delta.microseconds
    )


def compute_episode_id(
    *,
    source_session_id: str,
    result_sha256: Optional[str] = None,
    finished_utc: Optional[str] = None,
    result_status: Optional[str] = None,
) -> str:
    """Deterministic episode identity: re-ingesting a run is idempotent."""

    seed = "|".join(
        [
            source_session_id,
            result_sha256 or "",
            finished_utc or "",
            result_status or "",
        ]
    )
    return "pep-" + hashlib.sha256(seed.encode("utf-8")).hexdigest()[:24]


# --------------------------------------------------------------------------- #
# Evidence ownership (R1 P0)
# --------------------------------------------------------------------------- #


def _collect_ids(
    node: Any, depth: int, found: dict[str, set[str]], path: str = ""
) -> None:
    if depth < 0 or not isinstance(node, (dict, list)):
        return
    items = node.items() if isinstance(node, dict) else enumerate(node)
    for key, value in items:
        child_path = f"{path}.{key}" if path else str(key)
        if isinstance(key, str) and (
            key in _DECLARED_ID_KEYS or key in _ID_PREFIX_KEYS
        ):
            if isinstance(value, str) and value.strip():
                found.setdefault(key, set()).add(value.strip())
            continue
        if isinstance(value, (dict, list)):
            _collect_ids(value, depth - 1, found, child_path)


def _declared_identities(result: Mapping[str, Any]) -> dict[str, set[str]]:
    """Identities the run's own result record declares.

    Depth is bounded so huge telemetry sections stay cheap. The cap-08c-01
    mission family legitimately chains earlier cap07b-* stage artifacts;
    those ids are declared by the run itself and therefore valid ownership
    anchors, unlike files that merely sit in the same directory.
    """

    found: dict[str, set[str]] = {}
    _collect_ids(result, 3, found)
    return found


def _probe_file_signals(path: Path) -> tuple[dict[str, set[str]], Optional[str]]:
    """Identity signals a candidate evidence file carries, if any.

    Returns ``(signals, error)`` with ``signals`` mapping field names to
    the set of observed values. JSON files are probed two levels deep;
    JSONL telemetry is probed on its first lines only (a full scan of
    large telemetry files is not worth the association decision).
    """

    signals: dict[str, set[str]] = {}
    if path.suffix == ".jsonl":
        try:
            with path.open("r", encoding="utf-8") as handle:
                for index, line in enumerate(handle):
                    if index >= _JSONL_PROBE_LINES:
                        break
                    line = line.strip()
                    if not line:
                        continue
                    try:
                        record = json.loads(line)
                    except json.JSONDecodeError:
                        continue
                    if isinstance(record, dict):
                        _collect_ids(record, 2, signals)
                    # Request/intent ids bound by prefix are picked up from
                    # the same shallow records.
                    for key in _ID_PREFIX_KEYS:
                        value = record.get(key)
                        if _nonblank(value):
                            signals.setdefault(key, set()).add(value.strip())
        except (OSError, UnicodeDecodeError) as exc:
            return {}, f"{type(exc).__name__}: {exc}"
        return signals, None
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError, UnicodeDecodeError) as exc:
        return {}, f"{type(exc).__name__}: {exc}"
    if isinstance(data, dict):
        # Deeper than the JSONL probe: mission artifacts nest session ids
        # three levels down (e.g. rounds[0].kernel.session_id).
        _collect_ids(data, 4, signals)
    return signals, None


def _match_signals(
    signals: Mapping[str, Any], declared: Mapping[str, set[str]]
) -> tuple[list[str], list[str]]:
    """Match file signals against declared identities.

    Precedence rules (fail-closed):

    - Session/mission-scoped ids outrank task-scoped ids: task ids are
      shared by every attempt of a task, so a file that carries session
      ids is accepted only when one matches a declared session/mission
      id exactly. A file whose session ids all differ from the declared
      ones is a conflict even if its task id matches (this is exactly the
      same-task-other-attempt / old-prefix-session pollution shape).
    - Prefix-bound keys (request/intent/execution ids) only help a file
      that carries no session/mission ids at all, or whose session ids
      already matched: an orchestrator stage request id like
      ``<task>-stage-entry`` exists in every run of the task and can
      never prove ownership on its own.
    """

    declared_values = {
        value for values in declared.values() for value in values
    }
    session_scoped = {
        f"{key}={value}"
        for key in ("session_id", "mission_id")
        for value in signals.get(key, ())
    }
    if session_scoped:
        matched_session = {
            token
            for token in session_scoped
            if token.split("=", 1)[1] in declared_values
        }
        if matched_session:
            matched = sorted(matched_session)
            mismatched = sorted(session_scoped - matched_session)
            return matched, mismatched
        # Session-scoped signals exist and none bind: conflict, regardless
        # of task-scoped or prefix matches.
        return [], sorted(session_scoped)

    matched: list[str] = []
    mismatched: list[str] = []
    for key in sorted(signals):
        exact = key in _DECLARED_ID_KEYS
        prefix = key in _ID_PREFIX_KEYS
        if not exact and not prefix:
            continue
        for value in sorted(signals[key]):
            if exact:
                ok = value in declared_values
                token = f"{key}={value}"
            else:
                ok = any(
                    value.startswith(declared + "-")
                    for declared in declared_values
                )
                token = f"{key}~{value}"
            (matched if ok else mismatched).append(token)
    return matched, mismatched


def _associate_evidence_file(
    path: Path,
    kind: str,
    declared: Mapping[str, set[str]],
    declared_final_exists: bool,
) -> dict[str, Any]:
    """Decide whether one candidate file belongs to the current run.

    Fail-closed: only an explicit identity match (or byte-equality with a
    record the run itself declared) yields ``VERIFIED``. A file whose
    identity contradicts the declared set is ``CONFLICT``; a file without
    identity metadata is ``UNVERIFIABLE``; an unreadable/missing file is
    ``UNAVAILABLE``. Verification-class files additionally require the run
    to have declared an in-process final record.
    """

    rel_kind = kind
    report: dict[str, Any] = {
        "path": str(path),
        "kind": rel_kind,
        "discovery": "run_directory_candidate",
        "signals": {},
        "matched": [],
        "status": ASSOCIATION_UNAVAILABLE,
        "included": False,
        "rejection": None,
    }
    if not path.is_file():
        report["rejection"] = "file_missing"
        return report
    try:
        size = path.stat().st_size
    except OSError:
        report["rejection"] = "file_unreadable"
        return report
    report["bytes"] = size
    signals, error = _probe_file_signals(path)
    if error is not None:
        report["rejection"] = f"unreadable:{error}"
        return report
    report["signals"] = {key: sorted(values) for key, values in signals.items()}
    matched, mismatched = _match_signals(signals, declared)
    report["matched"] = matched
    if matched:
        report["status"] = ASSOCIATION_VERIFIED
        report["basis"] = "identity field match against run-declared ids"
    elif mismatched or any(
        key in _DECLARED_ID_KEYS or key in _ID_PREFIX_KEYS
        for key in signals
    ):
        report["status"] = ASSOCIATION_CONFLICT
        report["rejection"] = (
            "identity mismatch: file declares "
            + ", ".join(mismatched)
            + " which the run never declared"
        )
    else:
        report["status"] = ASSOCIATION_UNVERIFIABLE
        report["rejection"] = (
            "file carries no task/session identity metadata; "
            "same-directory presence is not sufficient"
        )
    if (
        rel_kind in _VERIFICATION_FILE_KINDS
        and not declared_final_exists
        and report["status"] == ASSOCIATION_VERIFIED
    ):
        # Completion evidence of any kind requires the run itself to have
        # declared a final verification record; another attempt's or task's
        # verifier must never attach to a run whose final is null.
        report["status"] = ASSOCIATION_CONFLICT
        report["rejection"] = (
            "run declared no in-process final verification record; "
            "completion evidence cannot be associated"
        )
    report["included"] = report["status"] == ASSOCIATION_VERIFIED
    if report["included"]:
        report["rejection"] = None
    return report


# --------------------------------------------------------------------------- #
# Extraction from a real run result
# --------------------------------------------------------------------------- #

_STAGE_SECTIONS: tuple[tuple[str, str], ...] = (
    ("GOAL_UNDERSTANDING", "goal_understanding"),
    ("TARGET_BINDING", "target_binding"),
    ("APPROACH", "approach"),
    ("TARGET_VERIFICATION", "verification"),
    ("ALIGNMENT", "alignment"),
    ("ENTRY", "entry"),
    ("POSE_REFINEMENT", "refinement"),
    ("FINAL_VERIFICATION", "final"),
)

_MOTION_STAGE_DIRS = ("approach", "alignment", "entry", "refinement")

_CANDIDATE_EVIDENCE_FILES: tuple[tuple[str, str], ...] = (
    ("final/final_verification_result.json", "final_verification_result"),
    ("final/completion_gate_decision.json", "completion_gate_decision"),
    ("final/collision_evidence.json", "collision_evidence"),
    ("final/carla_final_state.json", "carla_final_state"),
    ("final/final_verification_inputs.json", "final_verification_inputs"),
    ("final/obstacle_evidence.json", "obstacle_evidence"),
)


def _section(result: Mapping[str, Any], name: str) -> Mapping[str, Any]:
    value = result.get(name)
    return value if isinstance(value, Mapping) else {}


def _entry_result(result: Mapping[str, Any]) -> Mapping[str, Any]:
    for key in ("entry_result", "entry"):
        value = result.get(key)
        if isinstance(value, Mapping) and value:
            return value
    return {}


def _session_status(result: Mapping[str, Any]) -> str:
    session = _section(result, "session")
    if session:
        has_live_record = any(
            isinstance(session.get(key), Mapping) and session.get(key)
            for key in ("get", "close", "get_after_close")
        )
        if has_live_record:
            return SESSION_RECORDED
    closure = _section(result, "session_closure")
    if closure.get("close_required") is False:
        return SESSION_NO_SESSION
    if not session:
        return SESSION_UNKNOWN
    return SESSION_UNKNOWN


def _stage_records(
    result: Mapping[str, Any],
    entry_result: Mapping[str, Any],
) -> list[dict[str, Any]]:
    """Per-stage records from the real result, in task order."""

    records: dict[str, dict[str, Any]] = {}
    parking_state = _section(result, "parking_state")
    completed = parking_state.get("completed_stages")
    if isinstance(completed, list):
        for stage in completed:
            if _nonblank(stage):
                records[str(stage)] = {
                    "stage": str(stage),
                    "status": "SUCCEEDED",
                    "source": "parking_state.completed_stages",
                }
    stages_map = _section(result, "stages")
    for stage, payload in stages_map.items():
        if not isinstance(payload, Mapping) or not _nonblank(stage):
            continue
        records[str(stage)] = {
            "stage": str(stage),
            "status": payload.get("status"),
            "reason": payload.get("record", {})
            .get("reason")
            if isinstance(payload.get("record"), Mapping)
            else None,
            "source": "stages",
        }
    for stage, section_name in _STAGE_SECTIONS:
        section = _section(result, section_name)
        if not section:
            continue
        record = records.setdefault(
            stage, {"stage": stage, "source": f"result.{section_name}"}
        )
        # Only the section's own verdict fields are merged; a section may
        # carry its internal stage taxonomy ("stage": "TARGET_CONFIRMED")
        # that must not rename the canonical task stage.
        for key in ("status", "decision", "stop_reason"):
            if section.get(key) is not None:
                record[key] = section.get(key)
    entry_decision = entry_result.get("decision")
    if _nonblank(entry_decision):
        record = records.setdefault(
            "ENTRY", {"stage": "ENTRY", "source": "entry_result"}
        )
        record["decision"] = entry_decision
        if _nonblank(entry_result.get("stop_reason")):
            record["stop_reason"] = entry_result.get("stop_reason")
        if entry_result.get("status") is not None:
            record["status"] = entry_result.get("status")
    ordered = [
        records[stage] for stage, _ in _STAGE_SECTIONS if stage in records
    ]
    for stage in sorted(set(records) - {name for name, _ in _STAGE_SECTIONS}):
        ordered.append(records[stage])
    return ordered


def _task_constraints(result: Mapping[str, Any]) -> dict[str, Any]:
    constraints: dict[str, Any] = {}
    instruction = result.get("user_instruction")
    if not _nonblank(instruction):
        binding_stage = _section(_section(result, "stages"), "TARGET_BINDING")
        record = binding_stage.get("record")
        outputs = (
            record.get("outputs") if isinstance(record, Mapping) else None
        )
        if isinstance(outputs, Mapping):
            instruction = outputs.get("instruction")
    if _nonblank(instruction):
        constraints["instruction"] = instruction
    scenario = _section(result, "scenario_config")
    for key in ("target_bay", "target_slot_node", "scenario_id"):
        value = scenario.get(key)
        if _nonblank(value):
            constraints[key] = value
    constraints["available"] = bool(constraints.keys() - {"available"})
    return constraints


def _configured_spawn(result: Mapping[str, Any]) -> dict[str, Any]:
    scenario = _section(result, "scenario_config")
    spawn = scenario.get("spawn")
    if isinstance(spawn, Mapping) and spawn:
        payload = {
            "available": True,
            "source": "scenario_config.spawn",
            "spawn": dict(spawn),
        }
        if scenario.get("start_yaw_deg") is not None:
            payload["start_yaw_deg"] = scenario.get("start_yaw_deg")
        if _nonblank(scenario.get("start_node")):
            payload["start_node"] = scenario.get("start_node")
        return payload
    return {"available": False}


def _observed_initial_state(
    entry_result: Mapping[str, Any],
    scene_features: Mapping[str, Any],
) -> dict[str, Any]:
    pose = entry_result.get("initial_state")
    if not isinstance(pose, Mapping):
        pose = scene_features.get("environment_features", {}).get(
            "initial_pose"
        )
    if not isinstance(pose, Mapping):
        return {"available": False}
    return {
        "available": True,
        "source": "entry_result.initial_state",
        "pose": dict(pose),
    }


def _selected_target(
    result: Mapping[str, Any],
    entry_result: Mapping[str, Any],
    scene_features: Mapping[str, Any],
) -> dict[str, Any]:
    target = _section(result, "parking_state").get("target")
    target = target if isinstance(target, Mapping) else {}
    features = scene_features.get("environment_features", {})
    binding = entry_result.get("binding")
    binding = binding if isinstance(binding, Mapping) else {}
    bay_id = (
        target.get("bay_id")
        or features.get("bay_id")
        or binding.get("bay_id")
    )
    slot_node_id = (
        target.get("slot_node_id")
        or features.get("slot_node_id")
        or binding.get("slot_node_id")
    )
    selected: dict[str, Any] = {
        "available": _nonblank(bay_id) and _nonblank(slot_node_id),
        "bay_id": bay_id if _nonblank(bay_id) else None,
        "slot_node_id": slot_node_id if _nonblank(slot_node_id) else None,
        "target_id": (
            target.get("target_id") if _nonblank(target.get("target_id")) else None
        ),
        "approach_node_id": (
            target.get("approach_node_id")
            if _nonblank(target.get("approach_node_id"))
            else features.get("approach_node_id")
        ),
    }
    label = features.get("selected_label") or binding.get("selected_label")
    if _nonblank(label):
        selected["selected_label"] = label
    return selected


def _candidate_summary(result: Mapping[str, Any]) -> dict[str, Any]:
    plan = result.get("approach_endpoint_plan")
    if isinstance(plan, Mapping) and plan:
        summary = {
            "available": True,
            "source": "result.approach_endpoint_plan",
        }
        selected = plan.get("selected") or plan.get("selected_candidate")
        if isinstance(selected, Mapping):
            summary["selected_candidate_id"] = selected.get("candidate_id")
        elif _nonblank(plan.get("candidate_id")):
            summary["selected_candidate_id"] = plan.get("candidate_id")
        joint = result.get("joint_alignment_policy")
        if isinstance(joint, Mapping):
            summary["joint_alignment_policy"] = dict(joint)
        return summary
    if isinstance(plan, str) and plan.strip():
        return {"available": True, "source": "plan_path", "ref": plan}
    return {"available": False}


def _scene_geometry(
    result: Mapping[str, Any],
    entry_result: Mapping[str, Any],
) -> dict[str, Any]:
    """Raw scene geometry from the run's own declared records.

    The coordinate frame comes from the run's own coordinate contract when
    it declares one; a missing contract yields ``UNKNOWN`` — never a guess.
    """

    route = entry_result.get("route")
    route = route if isinstance(route, Mapping) else {}
    contract = route.get("coordinate_contract")
    contract = contract if isinstance(contract, Mapping) else {}
    frame = contract.get("frame") if _nonblank(contract.get("frame")) else None

    obstacles = entry_result.get("obstacles")
    obstacles_available = isinstance(obstacles, (list, tuple)) and bool(
        obstacles
    )
    obstacle_points = None
    if obstacles_available:
        obstacle_points = [
            list(point) if isinstance(point, (list, tuple)) else point
            for point in obstacles
        ]

    bay_polygon = route.get("bay_polygon")
    polygon_available = isinstance(bay_polygon, (list, tuple)) and bool(
        bay_polygon
    )

    measurement = entry_result.get("initial_measurement")
    measurement = measurement if isinstance(measurement, Mapping) else {}
    ego_fields = (
        "x",
        "y",
        "yaw_deg",
        "distance_to_target_m",
        "heading_error_deg",
        "lateral_error_m",
        "longitudinal_error_m",
        "boundary_clearance_m",
        "obstacle_clearance_m",
        "speed_mps",
    )
    ego_relative = {
        key: measurement.get(key)
        for key in ego_fields
        if measurement.get(key) is not None
    }

    geometry: dict[str, Any] = {
        "obstacles": {
            "available": bool(obstacles_available),
            "point_count": len(obstacles) if obstacles_available else None,
            "points": obstacle_points,
            "coordinate_frame": frame if frame else "UNKNOWN",
        },
        "target_bay": {
            "available": bool(polygon_available),
            "bay_id": route.get("bay_id") if _nonblank(route.get("bay_id")) else None,
            "polygon": (
                [list(point) for point in bay_polygon]
                if polygon_available
                else None
            ),
            "source": "entry_result.route",
            "coordinate_frame": frame if frame else "UNKNOWN",
        },
        "ego_relative_pose": {
            "available": bool(ego_relative),
            "source": "entry_result.initial_measurement",
            "measurements": ego_relative or None,
        },
    }
    if route.get("length_m") is not None:
        geometry["target_bay"]["route_length_m"] = route.get("length_m")
    return geometry


def _kernel_execution(
    result: Mapping[str, Any],
    entry_result: Mapping[str, Any],
) -> dict[str, Any]:
    """Kernel execution feedback in whatever form the run recorded.

    ``integer`` is a real count recorded by the run — it is never expanded
    into fabricated execution records. ``structured_list`` carries the
    actual records. Anything else is ``unavailable``.
    """

    for source_name, source in (
        ("entry_result.kernel_executions", entry_result),
        ("result.kernel_executions", result),
    ):
        value = source.get("kernel_executions")
        if type(value) is int:
            return {
                "form": "integer",
                "source": source_name,
                "execution_count": value,
                "execution_records": None,
                "feedback_availability": "COUNT_ONLY",
            }
        if isinstance(value, (list, tuple)):
            records = [dict(item) for item in value if isinstance(item, Mapping)]
            return {
                "form": "structured_list",
                "source": source_name,
                "execution_count": len(records),
                "execution_records": records or None,
                "feedback_availability": (
                    "AVAILABLE" if records else "COUNT_ONLY"
                ),
            }
    return {
        "form": "unavailable",
        "source": None,
        "execution_count": None,
        "execution_records": None,
        "feedback_availability": "UNAVAILABLE",
    }


def _skill_graph(
    result: Mapping[str, Any],
    run_root: Optional[Path],
    declared: Mapping[str, set[str]],
) -> tuple[Optional[str], str, list[str]]:
    """A skill-graph reference the run itself declares, if any.

    Discovery order: explicit result keys first, then ``graph/`` artifacts
    in the run directory — but a directory file is only accepted when its
    identity matches the declared set (same fail-closed rule as evidence).
    """

    diagnostics: list[str] = []
    for key in ("skill_graph", "skill_graph_ref", "graph_run_state_path"):
        value = result.get(key)
        if _nonblank(value):
            return str(value), "VERIFIED", [
                f"declared by result.{key}"
            ]
        if value is not None:
            diagnostics.append(f"result.{key} present but not a path string")
    if run_root is not None:
        graph_dir = run_root / "graph"
        if graph_dir.is_dir():
            for name in (
                "live_pipeline_result.json",
                "requirement_execution.json",
                "live_pipeline_run_state.json",
            ):
                candidate = graph_dir / name
                if not candidate.is_file():
                    continue
                report = _associate_evidence_file(
                    candidate, f"graph/{name}", declared, True
                )
                if report["status"] == ASSOCIATION_VERIFIED:
                    return str(candidate), "VERIFIED", [
                        "graph artifact identity-matched run-declared ids"
                    ]
                diagnostics.append(
                    f"graph/{name}: {report['status']} ({report['rejection']})"
                )
        else:
            diagnostics.append("run directory has no graph/ artifact directory")
    else:
        diagnostics.append("no run directory available for graph discovery")
    return None, "UNAVAILABLE", diagnostics


def _terminal_failure(
    result: Mapping[str, Any],
    entry_result: Mapping[str, Any],
) -> tuple[Optional[str], Optional[str]]:
    """The real terminal failure decision, if the run recorded one."""

    continuation = result.get("task_continuation")
    if isinstance(continuation, Mapping) and result.get("task_deferred") is True:
        # Deferral is a resumable state, not a terminal failure verdict.
        return None, None
    final = _section(result, "final")
    verifier = final.get("verifier")
    verifier = verifier if isinstance(verifier, Mapping) else {}
    gate = final.get("gate")
    gate = gate if isinstance(gate, Mapping) else {}
    if verifier.get("decision") == "NOT_COMPLETED":
        reason = verifier.get("reasons")
        reason = (
            "; ".join(str(item) for item in reason)
            if isinstance(reason, (list, tuple))
            else None
        )
        return "FINAL_VERIFICATION", (
            reason
            if _nonblank(reason)
            else "final parking verification not completed"
        )
    if gate.get("decision") == "NOT_COMPLETED":
        return "COMPLETION", "completion gate refused PARKING_COMPLETED"
    entry_decision = entry_result.get("decision")
    if (
        _nonblank(entry_decision)
        and entry_decision != "ENTRY_COMPLETED"
        and _nonblank(entry_result.get("stop_reason"))
    ):
        return "ENTRY", str(entry_result.get("stop_reason"))
    for stage, payload in _section(result, "stages").items():
        if not isinstance(payload, Mapping):
            continue
        if payload.get("status") in ("FAILED", "SAFE_STOP", "BLOCKED"):
            record = payload.get("record")
            reason = (
                record.get("reason")
                if isinstance(record, Mapping)
                else payload.get("reason")
            )
            return (
                str(stage) if _nonblank(stage) else None,
                str(reason) if _nonblank(reason) else str(payload.get("status")),
            )
    error = result.get("error")
    if _nonblank(error) and not _nonblank(result.get("traceback")):
        return None, str(error)
    return None, None


def _root_cause(
    result: Mapping[str, Any],
) -> tuple[str, float, str]:
    continuation = result.get("task_continuation")
    if isinstance(continuation, Mapping):
        failure_class = continuation.get("failure_class")
        if _nonblank(failure_class):
            return (
                str(failure_class),
                ROOT_CAUSE_CLASSIFIER_CONFIDENCE,
                ROOT_CAUSE_SOURCE_TASK_CONTINUATION,
            )
    return ROOT_CAUSE_UNKNOWN, 0.0, ROOT_CAUSE_SOURCE_NONE


def build_unified_episode(
    result: Mapping[str, Any],
    *,
    result_path: Optional[str] = None,
    run_root: str | Path | None = None,
    source: str = "historical_ingest",
    created_at: Optional[str] = None,
) -> UnifiedEpisode:
    """Build one unified episode from a real run ``result.json`` mapping.

    The strict verification chain runs through
    :func:`vln.memory.build_parking_experience`; when even that builder
    cannot run (no stage/final evidence at all) the episode is saved as
    INCOMPLETE with the builder error recorded — a crashed early run is
    still a traceable episode, never a success.
    """

    if not isinstance(result, Mapping):
        raise EpisodeEvidenceError("parking result must be a mapping")
    session_id = result.get("session_id")
    if not _nonblank(session_id):
        raise EpisodeEvidenceError("parking result has no source session id")

    run_root = (
        Path(run_root)
        if run_root is not None
        else (Path(result_path).parent if _nonblank(result_path) else None)
    )
    result_sha: Optional[str] = None
    if _nonblank(result_path) and Path(result_path).is_file():
        result_sha = sha256_file(result_path)

    experience: Optional[ParkingExperience] = None
    experience_error: Optional[str] = None
    try:
        experience = build_parking_experience(
            result, result_path=result_path, created_at=created_at
        )
    except Exception as error:  # noqa: BLE001 - recorded, never fabricated
        experience_error = f"{type(error).__name__}: {error}"

    if experience is not None:
        verification_status = experience.verification.verification_status
        parking_experience_id: Optional[str] = experience.experience_id
        scene_features = experience.scene.to_dict()
        experience_refs = experience.source_evidence_refs
    else:
        verification_status = VerificationStatus.MISSING
        parking_experience_id = None
        try:
            scene_features = scene_context_from_result(result).to_dict()
        except Exception:  # noqa: BLE001 - scene extraction is best effort
            scene_features = {}
        experience_refs = ()

    entry_result = _entry_result(result)
    failed_stage, failure_reason = _terminal_failure(result, entry_result)
    root_cause, root_confidence, root_source = _root_cause(result)

    deferred = result.get("task_deferred") is True
    crashed = _nonblank(result.get("traceback")) or experience_error is not None

    if (
        experience is not None
        and experience.experience_status == ExperienceStatus.VERIFIED
    ):
        outcome = EpisodeOutcome.SUCCESS
    elif deferred or (
        crashed and failed_stage is None and not _nonblank(failure_reason)
    ):
        # No terminal parking decision: process abort or resumable deferral.
        outcome = EpisodeOutcome.INCOMPLETE
        if failed_stage is None:
            current = _section(result, "parking_state").get("current_stage")
            failed_stage = str(current) if _nonblank(current) else failed_stage
        if not _nonblank(failure_reason):
            if experience_error is not None:
                failure_reason = experience_error
            elif deferred and isinstance(
                result.get("task_continuation"), Mapping
            ):
                failure_reason = (
                    result["task_continuation"].get("reason")
                    or "task deferred for recovery"
                )
            elif _nonblank(result.get("traceback")):
                failure_reason = str(result.get("traceback")).splitlines()[-1]
            else:
                failure_reason = result.get("error")
                failure_reason = (
                    str(failure_reason)
                    if _nonblank(failure_reason)
                    else None
                )
    elif failed_stage is not None or _nonblank(failure_reason):
        outcome = EpisodeOutcome.FAILURE
    else:
        # Ended without any terminal record and without a crash marker:
        # the honest classification is INCOMPLETE, not failure.
        outcome = EpisodeOutcome.INCOMPLETE

    finished = result.get("finished_utc")
    created: str
    if created_at is not None:
        created = _validate_timestamp(created_at, "created_at")
    elif experience is not None and _nonblank(experience.created_at):
        created = experience.created_at
    elif _nonblank(finished):
        try:
            created = _validate_timestamp(finished, "finished_utc")
        except EpisodeSchemaError:
            created = _utc_now()
    else:
        created = _utc_now()

    episode_id = compute_episode_id(
        source_session_id=str(session_id),
        result_sha256=result_sha,
        finished_utc=str(finished) if _nonblank(finished) else None,
        result_status=result.get("status")
        if _nonblank(result.get("status"))
        else None,
    )

    # ---- R1: ownership-validated evidence association ----------------- #
    declared = _declared_identities(result)
    declared_final_exists = isinstance(
        _section(result, "final").get("verifier"), Mapping
    ) or isinstance(_section(result, "final").get("gate"), Mapping)

    association_reports: list[dict[str, Any]] = []
    accepted_evidence: list[dict[str, Any]] = []

    if _nonblank(result_path):
        entry = {
            "kind": "parking_result",
            "ref": result_path,
            "association": ASSOCIATION_VERIFIED,
            "basis": "the run's own result record",
        }
        if _nonblank(result_sha):
            entry["sha256"] = result_sha
        accepted_evidence.append(entry)

    trajectory_refs: list[dict[str, Any]] = []
    motion_feedback_refs: list[dict[str, Any]] = []
    if run_root is not None:
        candidates: list[tuple[Path, str]] = [
            (run_root / rel, kind)
            for rel, kind in _CANDIDATE_EVIDENCE_FILES
        ]
        for name in (*_MOTION_STAGE_DIRS, "target_binding"):
            candidates.append(
                (
                    run_root / name / "kernel_bridge_transactions.jsonl",
                    f"{name}/kernel_bridge_transactions",
                )
            )
            candidates.append(
                (run_root / name / "entry_rounds.json", f"{name}/motion_rounds")
            )
        for name in ("entry", "final"):
            candidates.append(
                (
                    run_root / name / "kernel_correlations.json",
                    f"{name}/kernel_correlations",
                )
            )
        for path, kind in candidates:
            if not path.is_file():
                continue
            report = _associate_evidence_file(
                path, kind, declared, declared_final_exists
            )
            association_reports.append(report)
            if not report["included"]:
                continue
            accepted: dict[str, Any] = {
                "kind": "evidence_file",
                "file_kind": kind,
                "ref": str(path),
                "association": ASSOCIATION_VERIFIED,
                "basis": report.get("basis"),
                "sha256": sha256_file(path),
            }
            if kind.endswith("kernel_bridge_transactions") or kind.endswith(
                "motion_rounds"
            ):
                accepted["bytes"] = path.stat().st_size
                trajectory_refs.append(
                    {
                        "kind": (
                            "kernel_bridge_transactions"
                            if "transactions" in kind
                            else "motion_rounds"
                        ),
                        "stage": kind.split("/")[0],
                        "ref": str(path),
                        "association": ASSOCIATION_VERIFIED,
                        "bytes": path.stat().st_size,
                    }
                )
            elif kind.endswith("kernel_correlations"):
                motion_feedback_refs.append(
                    {
                        "kind": "kernel_correlations",
                        "stage": kind.split("/")[0],
                        "ref": str(path),
                        "association": ASSOCIATION_VERIFIED,
                        "bytes": path.stat().st_size,
                    }
                )
            accepted_evidence.append(accepted)

    kernel = _kernel_execution(result, entry_result)
    if kernel["execution_count"] is not None:
        motion_feedback_refs.insert(
            0,
            {
                "kind": "entry_kernel_executions",
                "association": ASSOCIATION_VERIFIED,
                "basis": kernel["source"],
                "execution_count": kernel["execution_count"],
                "feedback_availability": kernel["feedback_availability"],
            },
        )

    for carried in experience_refs:
        normalized = {
            "kind": "experience_ref",
            "ref": carried.get("ref"),
            "association": ASSOCIATION_VERIFIED,
            "basis": "in-result record carried by the linked ParkingExperience",
        }
        original_kind = carried.get("kind")
        if _nonblank(original_kind) and original_kind != "ref":
            normalized["original_kind"] = original_kind
        accepted_evidence.append(normalized)

    skill_graph_ref, skill_graph_status, graph_diagnostics = _skill_graph(
        result, run_root, declared
    )
    if skill_graph_ref is not None and skill_graph_status == "VERIFIED":
        accepted_evidence.append(
            {
                "kind": "skill_graph",
                "ref": skill_graph_ref,
                "association": ASSOCIATION_VERIFIED,
                "basis": graph_diagnostics[0] if graph_diagnostics else None,
            }
        )
    elif graph_diagnostics:
        association_reports.append(
            {
                "path": None,
                "kind": "skill_graph",
                "discovery": "result keys + graph/ directory",
                "signals": {},
                "matched": [],
                "status": skill_graph_status,
                "included": False,
                "rejection": "; ".join(graph_diagnostics),
            }
        )

    scene_features = dict(scene_features)
    scene_features["geometry"] = _scene_geometry(result, entry_result)

    return UnifiedEpisode(
        schema_version=EPISODE_SCHEMA_VERSION,
        episode_id=episode_id,
        task_id=str(result.get("task_id") or "unknown-task"),
        source_session_id=str(session_id),
        session_status=_session_status(result),
        created_at=created,
        source=source,
        result_status=result.get("status")
        if _nonblank(result.get("status"))
        else None,
        verification_status=verification_status,
        parking_experience_id=parking_experience_id,
        scene_features=scene_features,
        task_constraints=_task_constraints(result),
        initial_vehicle_state={
            "configured_spawn": _configured_spawn(result),
            "observed": _observed_initial_state(entry_result, scene_features),
        },
        selected_target=_selected_target(result, entry_result, scene_features),
        candidate_summary=_candidate_summary(result),
        skill_graph_ref=skill_graph_ref,
        skill_graph_status=skill_graph_status,
        kernel_execution=kernel,
        trajectory_refs=tuple(trajectory_refs),
        stage_results=tuple(_stage_records(result, entry_result)),
        motion_feedback_refs=tuple(motion_feedback_refs),
        outcome=outcome,
        failed_stage=failed_stage,
        failure_reason=failure_reason,
        root_cause=root_cause,
        root_cause_confidence=root_confidence,
        root_cause_source=root_source,
        evidence_refs=tuple(accepted_evidence),
        evidence_association=tuple(association_reports),
    )


# --------------------------------------------------------------------------- #
# Historical ingestion and JSON persistence
# --------------------------------------------------------------------------- #


def ingest_run_result(
    run_dir: str | Path,
    *,
    source: str = "historical_ingest",
    created_at: Optional[str] = None,
) -> UnifiedEpisode:
    """Build an episode from one real run directory's ``result.json``."""

    run_dir = Path(run_dir)
    result_path = run_dir / "result.json"
    if not result_path.is_file():
        raise EpisodeEvidenceError(
            f"run directory has no result.json: {run_dir}"
        )
    try:
        result = json.loads(result_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise EpisodeEvidenceError(
            f"result.json is not readable: {exc}"
        ) from exc
    return build_unified_episode(
        result,
        result_path=str(result_path),
        run_root=run_dir,
        source=source,
        created_at=created_at,
    )


def ingest_run_directories(
    run_dirs: list[str | Path],
    *,
    source: str = "historical_ingest",
) -> tuple[tuple[UnifiedEpisode, ...], tuple[Mapping[str, Any], ...]]:
    """Ingest many run directories, reporting skips instead of aborting."""

    episodes: list[UnifiedEpisode] = []
    skipped: list[Mapping[str, Any]] = []
    for run_dir in run_dirs:
        try:
            episodes.append(ingest_run_result(run_dir, source=source))
        except EpisodeEvidenceError as error:
            skipped.append({"run_dir": str(run_dir), "reason": str(error)})
    return tuple(episodes), tuple(skipped)


def save_unified_episode(
    episode: UnifiedEpisode, out_dir: str | Path
) -> Path:
    """Atomically write the episode JSON into ``out_dir``."""

    if not isinstance(episode, UnifiedEpisode):
        raise TypeError("episode must be a UnifiedEpisode")
    payload = {"schema": EPISODE_SCHEMA, **episode.to_dict()}
    return write_json_atomic(Path(out_dir) / EPISODE_FILENAME, payload)


def load_unified_episode(path: str | Path) -> UnifiedEpisode:
    """Read back an episode written by :func:`save_unified_episode`."""

    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if not isinstance(data, Mapping):
        raise EpisodeSchemaError("episode file is not an object")
    schema = data.get("schema")
    if schema != EPISODE_SCHEMA:
        raise EpisodeSchemaError(f"unknown episode schema: {schema!r}")
    payload = {key: value for key, value in data.items() if key != "schema"}
    if payload.get("schema_version") == 1:
        return UnifiedEpisode.from_v1_payload(payload)
    return UnifiedEpisode.from_dict(payload)
