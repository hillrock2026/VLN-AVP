"""Entry restaging lifecycle contracts (CAP-18.03-08-17).

Pure helpers shared by the live orchestrator and offline tests. The actual
motion is still executed by the existing Alignment reposition executor through
normal Agent-Kernel permits; this module only defines when an Entry rejection
may enter restaging and how a restaging failure is classified.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence

__all__ = [
    "ENTRY_RESTAGING_TASK_ID",
    "ENTRY_RESTAGING_FINE_LATERAL_OFFSETS_M",
    "ENTRY_RESTAGING_FINE_LONGITUDINAL_OFFSETS_M",
    "ENTRY_RESTAGING_FINE_HEADING_OFFSETS_DEG",
    "ENTRY_RESTAGING_EXTENDED_HEADING_OFFSETS_DEG",
    "restaging_eligibility",
    "restaging_failure_class",
    "merge_transaction_files",
]

#: The relocated Alignment completion is issued under the Alignment task id,
#: while the Entry retry keeps its own production Entry task id.
ENTRY_RESTAGING_TASK_ID = "cap07b-03"

#: Relative staging-search grid used by the Entry restaging lifecycle. The
#: search is centered on the measured Alignment reference (the known
#: production staging line), not on the deviated current pose, so the grid is
#: symmetric: the earlier positive-only lateral set moved the vehicle further
#: off the reference and could never correct the measured lateral error. Every
#: pose still passes the unchanged production Entry selector, tracking preview
#: and clearance gates before it is eligible.
ENTRY_RESTAGING_FINE_LATERAL_OFFSETS_M = (
    -1.0,
    -0.6,
    -0.3,
    0.0,
    0.3,
    0.6,
    1.0,
)
ENTRY_RESTAGING_FINE_LONGITUDINAL_OFFSETS_M = (0.0, 0.5, 1.0, 2.0, 3.0)
ENTRY_RESTAGING_FINE_HEADING_OFFSETS_DEG = (0.0, -3.0, 3.0)
#: Extended heading grid bounded by the production Entry start-compatibility
#: limit (5 deg); used by the WP2-R2 live planning integration where a smooth
#: radius-adaptive arc may require the full compatible heading band.
ENTRY_RESTAGING_EXTENDED_HEADING_OFFSETS_DEG = (
    0.0,
    -3.0,
    3.0,
    -5.0,
    5.0,
)

#: Shared staging-search budget for the two production paths that relocate for
#: Entry (Alignment recovery and Entry-stage restaging). Keeping one published
#: value removes the accidental 105/63 and 8/6 asymmetry. 20 selector calls is
#: the WP3 experiment starting point; it is a bound, not a target.
ENTRY_STAGING_SEARCH_MAX_POSES = 105
ENTRY_STAGING_SEARCH_MAX_SELECTOR_INVOCATIONS = 20
#: Bounded mid-execution alternative-staging re-search (a phase-failure
#: recovery, not the main discovery path). It is joint-gated separately.
ENTRY_STAGING_ALTERNATIVE_MAX_POSES = 18
ENTRY_STAGING_ALTERNATIVE_MAX_SELECTOR_INVOCATIONS = 6

_FAILURE_CLASSES = (
    "EVIDENCE",
    "STAGING",
    "ALIGNMENT",
    "AUTHORIZATION",
    "EXECUTION",
    "REOBSERVATION",
    "ENTRY_PLANNING",
    "ENTRY_EXECUTION",
)


def restaging_eligibility(
    entry_result: Any,
) -> tuple[bool, Optional[str], Optional[str]]:
    """Whether a rejected Entry may enter the restaging lifecycle.

    Returns ``(eligible, reason, failure_class)``. An ``ENTRY_REJECTED``
    result with **no Entry motion** is eligible when the Entry-stage suggestion
    is either executable or only bounded-search exhausted (the restaging
    recovery then runs its own larger production-qualified search). Every
    other case stays on the original Entry outcome.
    """

    if not isinstance(entry_result, Mapping):
        return False, "entry result unavailable", "ENTRY_PLANNING"
    suggestion = entry_result.get("entry_staging_suggestion")
    if not isinstance(suggestion, Mapping) or suggestion.get("status") not in (
        "EXECUTABLE_STAGING_FOUND",
        "SEARCH_BUDGET_EXHAUSTED",
    ):
        return False, "no executable Entry staging suggestion", "STAGING"
    if (
        entry_result.get("decision") != "ENTRY_REJECTED"
        or entry_result.get("entry_completed") is True
        or int(entry_result.get("kernel_executions") or 0) != 0
    ):
        return (
            False,
            "Entry restaging is only defined for a rejection without Entry motion",
            "ENTRY_PLANNING",
        )
    if suggestion.get("status") == "EXECUTABLE_STAGING_FOUND":
        selected = suggestion.get("selected")
        if not isinstance(selected, Mapping) or not selected.get("pose"):
            return False, "Entry staging suggestion has no selected pose", "STAGING"
    # A bounded Entry-stage search that exhausted its selector budget does not
    # reject the lifecycle: the restaging recovery runs its own, larger bounded
    # production-qualified search. No motion occurs unless that search selects
    # a pose that passes the authoritative selector.
    return True, None, None


def _transaction_identity(payload: Mapping[str, Any]) -> str:
    return str(payload.get("request_id") or f"index:{payload.get('index')}")


def _transaction_record_count(payload: Mapping[str, Any]) -> int:
    vehicle = payload.get("vehicle")
    records = vehicle.get("records") if isinstance(vehicle, Mapping) else None
    return len(records or ())


def merge_transaction_files(
    paths: Sequence[Path], out_path: Path
) -> Optional[Path]:
    """Persist one deduplicated same-episode transaction file.

    Duplicate request ids keep the copy with the most per-tick records. This
    deliberately does not filter by request-id substring: phase-level
    qualification decides which samples count, so a forward phase is kept even
    when the same transaction also contains a reverse phase.
    """

    merged: dict[str, dict] = {}
    order: list[str] = []
    for path in paths:
        path = Path(path)
        if not path.is_file():
            continue
        try:
            lines = path.read_text(encoding="utf-8").splitlines()
        except OSError:
            continue
        for line in lines:
            line = line.strip()
            if not line:
                continue
            try:
                payload = json.loads(line)
            except ValueError:
                continue
            if not isinstance(payload, dict):
                continue
            identity = _transaction_identity(payload)
            existing = merged.get(identity)
            if existing is None:
                merged[identity] = payload
                order.append(identity)
            elif _transaction_record_count(payload) > _transaction_record_count(
                existing
            ):
                merged[identity] = payload
    if not merged:
        return None
    out_path = Path(out_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with out_path.open("w", encoding="utf-8") as handle:
        for identity in order:
            handle.write(
                json.dumps(merged[identity], ensure_ascii=False) + "\n"
            )
    return out_path


def restaging_failure_class(reason: Any) -> str:
    """Map the earliest restaging failure to the CAP failure taxonomy."""

    text = str(reason or "")
    if text.startswith("alignment_authorization") or text.startswith(
        "entry_restaging_authorization"
    ):
        return "AUTHORIZATION"
    if text.startswith("entry_not_feasible_after_restage"):
        return "ENTRY_PLANNING"
    if text.startswith("entry_not_feasible_after_reposition"):
        # The recovery concatenates every reason; classify by the earliest
        # production gate, not by a later "evidence" substring.
        if (
            "entry_route_start_heading_error" in text
            or "required_steer" in text
            or "entry_route_not_execution_ready" in text
            or "no_feasible_executable_entry_candidate" in text
        ):
            return "ENTRY_PLANNING"
        if "closed_loop_evidence_expired" in text or "telemetry_evidence" in text:
            return "EVIDENCE"
        return "ENTRY_PLANNING"
    if text.startswith("entry_not_executable_after_restaging"):
        return "ENTRY_PLANNING"
    if text.startswith("telemetry_evidence"):
        return "EVIDENCE"
    if text.startswith("no_executable_entry_staging_pose"):
        return "STAGING"
    if text.startswith("no_robust_staging:"):
        status = text.split(":", 1)[1]
        if status == "EVIDENCE_INSUFFICIENT":
            return "EVIDENCE"
        if status in (
            "ENTRY_INFEASIBLE_AFTER_EXECUTION",
            "PREDICTED_ENDPOINT_INFEASIBLE",
            "EXECUTION_SUPPORT_INSUFFICIENT",
            "NOMINAL_ONLY",
            "ENDPOINT_ROBUSTNESS_FAILED",
        ):
            return "ENTRY_PLANNING"
        return "STAGING"
    if text.startswith("staging_search_budget_exhausted"):
        return "STAGING"
    if text.startswith("staging_evidence_insufficient"):
        return "EVIDENCE"
    if text.startswith("no_feasible_reposition_maneuver"):
        return "STAGING"
    if text.startswith("lateral_correction") or text.startswith(
        "post_reposition_alignment"
    ):
        return "ALIGNMENT"
    if text.startswith("final_verification"):
        return "ALIGNMENT"
    return "STAGING"
