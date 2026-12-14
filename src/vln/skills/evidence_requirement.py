"""Evidence requirements consumed by the production SkillGraphValidator.

The validator already knows about structural and precondition evidence through
``facts``. Fusion evidence (CAP-17.02-03-02C) is not a precondition fact: it is
a scoped statement about specific graph nodes, gaps and spatial regions. This
record carries exactly that scope so the validator can make node readiness and
graph validity depend on it without inventing a second validator.

The status vocabulary is deliberately asymmetric: only ``SATISFIED`` may remove
a requirement. Every other status (including ``UNTRUSTED_CLEAR``) keeps the
requirement blocking.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Mapping, Sequence

__all__ = [
    "EvidenceRequirement",
    "EvidenceRequirementStatus",
    "EvidenceRequirementType",
    "merge_requirement_status",
]


class EvidenceRequirementStatus:
    SATISFIED = "SATISFIED"
    UNRESOLVED = "UNRESOLVED"
    CONFLICT = "CONFLICT"
    UNTRUSTED_CLEAR = "UNTRUSTED_CLEAR"
    UNKNOWN = "UNKNOWN"

    ALL = frozenset(
        {SATISFIED, UNRESOLVED, CONFLICT, UNTRUSTED_CLEAR, UNKNOWN}
    )


class EvidenceRequirementType:
    BOUNDARY = "BOUNDARY"
    OCCUPANCY = "OCCUPANCY"
    ROUTE_CLEARANCE = "ROUTE_CLEARANCE"
    EVIDENCE_CONFLICT = "EVIDENCE_CONFLICT"
    OTHER = "OTHER"

    ALL = frozenset(
        {BOUNDARY, OCCUPANCY, ROUTE_CLEARANCE, EVIDENCE_CONFLICT, OTHER}
    )


@dataclass(frozen=True)
class EvidenceRequirement:
    """One scoped evidence claim that the validator must accept or refuse."""

    requirement_id: str
    status: str
    node_ids: tuple[str, ...] = ()
    requirement_type: str = EvidenceRequirementType.OTHER
    gap_ids: tuple[str, ...] = ()
    request_ids: tuple[str, ...] = ()
    required_evidence: tuple[str, ...] = ()
    reasons: tuple[str, ...] = ()
    region: Mapping[str, Any] = field(default_factory=dict)
    supporting_evidence_ids: tuple[str, ...] = ()
    provenance: Mapping[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if type(self.requirement_id) is not str or not self.requirement_id.strip():
            raise ValueError("requirement_id must be non-blank")
        if self.status not in EvidenceRequirementStatus.ALL:
            raise ValueError(f"unknown evidence requirement status {self.status!r}")
        if (
            self.requirement_type not in EvidenceRequirementType.ALL
        ):
            raise ValueError(
                f"unknown evidence requirement type {self.requirement_type!r}"
            )
        for name in ("node_ids", "gap_ids", "request_ids"):
            values = getattr(self, name)
            if len(set(values)) != len(values):
                raise ValueError(f"{name} must be unique")

    @property
    def satisfied(self) -> bool:
        return self.status == EvidenceRequirementStatus.SATISFIED

    def to_metadata(self) -> dict:
        return {
            "requirement_id": self.requirement_id,
            "status": self.status,
            "node_ids": list(self.node_ids),
            "requirement_type": self.requirement_type,
            "gap_ids": list(self.gap_ids),
            "request_ids": list(self.request_ids),
            "required_evidence": list(self.required_evidence),
            "reasons": list(self.reasons),
            "region": dict(self.region),
            "supporting_evidence_ids": list(self.supporting_evidence_ids),
            "provenance": dict(self.provenance),
        }

    @classmethod
    def from_metadata(cls, payload: Mapping[str, Any]) -> "EvidenceRequirement":
        return cls(
            requirement_id=str(payload["requirement_id"]),
            status=str(payload["status"]),
            node_ids=tuple(str(item) for item in payload.get("node_ids", ())),
            requirement_type=str(
                payload.get(
                    "requirement_type", EvidenceRequirementType.OTHER
                )
            ),
            gap_ids=tuple(str(item) for item in payload.get("gap_ids", ())),
            request_ids=tuple(
                str(item) for item in payload.get("request_ids", ())
            ),
            required_evidence=tuple(
                str(item) for item in payload.get("required_evidence", ())
            ),
            reasons=tuple(str(item) for item in payload.get("reasons", ())),
            region=dict(payload.get("region") or {}),
            supporting_evidence_ids=tuple(
                str(item)
                for item in payload.get("supporting_evidence_ids", ())
            ),
            provenance=dict(payload.get("provenance") or {}),
        )


def merge_requirement_status(statuses: Sequence[str]) -> str:
    """Merge repeated requirement claims conservatively.

    Conflict dominates, then untrusted/unknown, then unresolved. Only an
    all-satisfied set is satisfied.
    """

    values = tuple(statuses)
    if not values:
        return EvidenceRequirementStatus.UNKNOWN
    order = (
        EvidenceRequirementStatus.CONFLICT,
        EvidenceRequirementStatus.UNTRUSTED_CLEAR,
        EvidenceRequirementStatus.UNKNOWN,
        EvidenceRequirementStatus.UNRESOLVED,
        EvidenceRequirementStatus.SATISFIED,
    )
    present = set(values)
    for status in order:
        if status in present:
            return status
    return EvidenceRequirementStatus.UNKNOWN