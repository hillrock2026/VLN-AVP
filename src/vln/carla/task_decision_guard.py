"""CAP-18.03-06: deterministic guard around Taichu task-understanding output.

Taichu only proposes task semantics.  This module checks the production
``AutonomousParkingTask`` for model choices that the instruction did not
authorize (e.g. an unprompted floor), and converts the combined result into a
fail-closed production decision.  It never creates a pose, route, gear
sequence, session or permit.
"""

from __future__ import annotations

import re
from dataclasses import dataclass, replace
from typing import Any, Iterable, Mapping, Optional, Sequence

__all__ = [
    "FLOOR_PATTERNS",
    "NEAREST_PATTERNS",
    "ENTRY_SIDE_PATTERNS",
    "CONSTRAINT_PROVENANCE_SCHEMA",
    "PROVENANCE_USER_EXPLICIT",
    "PROVENANCE_SCENE_OBSERVED",
    "PROVENANCE_MODEL_INFERRED",
    "PROVENANCE_UNSPECIFIED",
    "CONSTRAINT_VALID",
    "CONSTRAINT_UNSPECIFIED",
    "CONSTRAINT_MODEL_SUGGESTION_ONLY",
    "CONSTRAINT_CONFLICT",
    "CONSTRAINT_EVIDENCE_INSUFFICIENT",
    "CONSTRAINT_INVALID_PROVENANCE",
    "ConstraintProvenance",
    "ConstraintProvenanceReport",
    "floor_mentioned",
    "floor_expressions",
    "match_floor_expression",
    "user_floor_constraint",
    "nearest_mentioned",
    "entry_side_mentioned",
    "unprompted_floor_selection",
    "sanitize_task_understanding",
    "evaluate_constraint_provenance",
    "production_decision",
]

FLOOR_PATTERNS = (
    re.compile(r"\b[Ll]\s*-?\s*\d+(?:\.\d+)?\b"),
    re.compile(r"\b[Bb]\s*-?\s*\d+\b"),
    re.compile(r"\d+\s*(?:层|樓|楼)"),
    re.compile(r"(?:地下|楼层|樓層|负一层|负1层|负二层|负2层)"),
)

NEAREST_PATTERNS = (
    re.compile(r"(?:最近|最近处|最近的|最短|near(?:est)?|closest)", re.IGNORECASE),
)

ENTRY_SIDE_PATTERNS = (
    re.compile(r"(?:从|由).{0,8}(?:左|右|前|后|左側|右側|前方|后方).{0,8}(?:进入|入位|駛入|驶入)"),
    re.compile(r"(?:左侧|右侧|前方|后方)(?:进入|入位|駛入|驶入)"),
    re.compile(r"\b(?:front|rear|left|right)[ -]?entry\b", re.IGNORECASE),
)

# Floor value extraction is separate from "a floor was mentioned".  The
# patterns below return the token the user actually wrote; nothing is inferred
# from the scene or the model.
_FLOOR_L_VALUE = re.compile(r"(?<![A-Za-z0-9])[Ll]\s*-?\s*(\d+(?:\.\d+)?)")
_FLOOR_B_VALUE = re.compile(r"(?<![A-Za-z0-9])[Bb]\s*-?\s*(\d+)")
_FLOOR_NUM_VALUE = re.compile(r"(?<![\d.])(\d+(?:\.\d+)?)\s*(?:层|樓|楼)")

CONSTRAINT_PROVENANCE_SCHEMA = "vln.carla.constraint_provenance.v1"

PROVENANCE_USER_EXPLICIT = "USER_EXPLICIT"
PROVENANCE_SCENE_OBSERVED = "SCENE_OBSERVED"
PROVENANCE_MODEL_INFERRED = "MODEL_INFERRED"
PROVENANCE_UNSPECIFIED = "UNSPECIFIED"

CONSTRAINT_VALID = "VALID"
CONSTRAINT_UNSPECIFIED = "UNSPECIFIED"
CONSTRAINT_MODEL_SUGGESTION_ONLY = "MODEL_SUGGESTION_ONLY"
CONSTRAINT_CONFLICT = "CONSTRAINT_CONFLICT"
CONSTRAINT_EVIDENCE_INSUFFICIENT = "EVIDENCE_INSUFFICIENT"
CONSTRAINT_INVALID_PROVENANCE = "INVALID_PROVENANCE"

_PROVENANCES = frozenset(
    {
        PROVENANCE_USER_EXPLICIT,
        PROVENANCE_SCENE_OBSERVED,
        PROVENANCE_MODEL_INFERRED,
        PROVENANCE_UNSPECIFIED,
    }
)
_CONSTRAINT_STATUSES = frozenset(
    {
        CONSTRAINT_VALID,
        CONSTRAINT_UNSPECIFIED,
        CONSTRAINT_MODEL_SUGGESTION_ONLY,
        CONSTRAINT_CONFLICT,
        CONSTRAINT_EVIDENCE_INSUFFICIENT,
        CONSTRAINT_INVALID_PROVENANCE,
    }
)
_BLOCKING_STATUSES = frozenset(
    {
        CONSTRAINT_CONFLICT,
        CONSTRAINT_EVIDENCE_INSUFFICIENT,
        CONSTRAINT_INVALID_PROVENANCE,
    }
)


@dataclass(frozen=True)
class ConstraintProvenance:
    """One constraint together with where it came from and its validity."""

    constraint_type: str
    value: Optional[str]
    provenance: str
    validation_status: str
    original_user_expression: Optional[str] = None
    supporting_evidence: tuple[str, ...] = ()
    confidence: Optional[float] = None
    evidence_timestamp: Optional[str] = None
    evidence_identity: Optional[str] = None
    notes: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if type(self.constraint_type) is not str or not self.constraint_type.strip():
            raise ValueError("constraint_type must be a non-blank str")
        if self.provenance not in _PROVENANCES:
            raise ValueError(f"unknown provenance {self.provenance!r}")
        if self.validation_status not in _CONSTRAINT_STATUSES:
            raise ValueError(
                f"unknown constraint status {self.validation_status!r}"
            )
        if self.value is not None and type(self.value) is not str:
            raise ValueError("value must be a str or None")
        if self.original_user_expression is not None and (
            type(self.original_user_expression) is not str
        ):
            raise ValueError("original_user_expression must be a str or None")
        if self.confidence is not None:
            try:
                confidence = float(self.confidence)
            except (TypeError, ValueError) as error:
                raise ValueError("confidence must be a number or None") from error
            if not 0.0 <= confidence <= 1.0:
                raise ValueError("confidence must be in [0, 1]")
        for name in ("evidence_timestamp", "evidence_identity"):
            value = getattr(self, name)
            if value is not None and type(value) is not str:
                raise ValueError(f"{name} must be a str or None")

    @property
    def blocking(self) -> bool:
        return (
            self.provenance == PROVENANCE_USER_EXPLICIT
            and self.validation_status in _BLOCKING_STATUSES
        )

    def to_metadata(self) -> dict:
        return {
            "constraint_type": self.constraint_type,
            "value": self.value,
            "provenance": self.provenance,
            "original_user_expression": self.original_user_expression,
            "supporting_evidence": list(self.supporting_evidence),
            "confidence": self.confidence,
            "evidence_timestamp": self.evidence_timestamp,
            "evidence_identity": self.evidence_identity,
            "validation_status": self.validation_status,
            "blocking": self.blocking,
            "notes": list(self.notes),
        }


@dataclass(frozen=True)
class ConstraintProvenanceReport:
    """Pre-candidate constraints, their sources and the fail-closed decision."""

    instruction: str
    constraints: tuple[ConstraintProvenance, ...]
    conflicts: tuple[str, ...]
    model_suggestions: tuple[str, ...]
    blocking: bool
    status: str

    def __post_init__(self) -> None:
        if type(self.instruction) is not str or not self.instruction.strip():
            raise ValueError("instruction must be a non-blank str")
        if self.status not in _CONSTRAINT_STATUSES:
            raise ValueError(f"unknown report status {self.status!r}")
        if type(self.blocking) is not bool:
            raise ValueError("blocking must be a bool")
        for item in self.constraints:
            if not isinstance(item, ConstraintProvenance):
                raise TypeError("constraints must contain ConstraintProvenance")
            if item.blocking and not self.blocking:
                raise ValueError(
                    "a blocking constraint requires a blocking report"
                )

    def by_type(self, constraint_type: str) -> tuple[ConstraintProvenance, ...]:
        return tuple(
            item
            for item in self.constraints
            if item.constraint_type == constraint_type
        )

    def to_metadata(self) -> dict:
        return {
            "schema": CONSTRAINT_PROVENANCE_SCHEMA,
            "instruction": self.instruction,
            "constraints": [item.to_metadata() for item in self.constraints],
            "conflicts": list(self.conflicts),
            "model_suggestions": list(self.model_suggestions),
            "blocking": self.blocking,
            "status": self.status,
        }


def floor_mentioned(instruction: str) -> bool:
    if type(instruction) is not str:
        raise TypeError("instruction must be a str")
    return any(pattern.search(instruction) for pattern in FLOOR_PATTERNS)


def nearest_mentioned(instruction: str) -> bool:
    if type(instruction) is not str:
        raise TypeError("instruction must be a str")
    return any(pattern.search(instruction) for pattern in NEAREST_PATTERNS)


def entry_side_mentioned(instruction: str) -> bool:
    if type(instruction) is not str:
        raise TypeError("instruction must be a str")
    return any(pattern.search(instruction) for pattern in ENTRY_SIDE_PATTERNS)


def floor_expressions(instruction: str) -> tuple[str, ...]:
    """Return the floor tokens the user actually wrote, in order.

    Canonical ``L5.785`` / ``B1`` forms are returned as written (uppercased).
    A bare ``5.785层`` is returned as ``5.785`` and matched against the scene
    level ids by :func:`match_floor_expression`.
    """

    if type(instruction) is not str:
        raise TypeError("instruction must be a str")
    found: list[str] = []
    occupied: list[tuple[int, int]] = []
    for pattern, prefix in ((_FLOOR_L_VALUE, "L"), (_FLOOR_B_VALUE, "B")):
        for match in pattern.finditer(instruction):
            digits = match.group(1)
            if prefix == "B":
                tail = instruction[match.end() : match.end() + 10]
                # "B03 车位" / "B3号车位" is a bay id, not a floor. A
                # zero-padded B token is also the production bay-id form.
                if re.match(r"\s*(?:号)?\s*车位", tail):
                    continue
                if len(digits) > 1 and digits.startswith("0"):
                    continue
            found.append(f"{prefix}{digits}")
            occupied.append((match.start(), match.end()))
    for match in _FLOOR_NUM_VALUE.finditer(instruction):
        if any(
            start <= match.start() < end for start, end in occupied
        ):
            continue
        found.append(match.group(1))
    return tuple(dict.fromkeys(found))


def _scene_level_lookup(scene_floor_ids: Iterable[Any]) -> dict[str, str]:
    lookup: dict[str, str] = {}
    for item in scene_floor_ids:
        if isinstance(item, Mapping):
            value = item.get("level_id")
        else:
            value = getattr(item, "level_id", item)
        if value is None:
            continue
        text = str(value).strip()
        if text:
            lookup[text.upper()] = text
    return lookup


def match_floor_expression(
    expression: str, scene_floor_ids: Iterable[Any]
) -> tuple[Optional[str], str, Optional[str]]:
    """Match one user floor expression against the real scene level ids.

    No default and no "closest" floor is selected. A token that is not in the
    scene returns ``INVALID`` with an explicit reason.
    """

    if type(expression) is not str or not expression.strip():
        raise ValueError("expression must be a non-blank str")
    lookup = _scene_level_lookup(scene_floor_ids)
    token = expression.strip().upper().replace(" ", "")
    if token.startswith(("L", "B")):
        value = lookup.get(token)
        if value is None:
            return None, "INVALID", f"floor_requirement_not_in_scene:{expression}"
        return value, "CONFIRMED", None
    if not re.fullmatch(r"\d+(?:\.\d+)?", token):
        return None, "INVALID", f"unsupported_user_floor:{expression}"
    candidates = [
        lookup[key]
        for key in (f"L{token}", f"B{token}")
        if key in lookup
    ]
    if len(candidates) == 1:
        return candidates[0], "CONFIRMED", None
    if len(candidates) > 1:
        return None, "INVALID", f"ambiguous_user_floor:{expression}"
    return None, "INVALID", f"floor_requirement_not_in_scene:{expression}"


def user_floor_constraint(
    instruction: str, scene_floor_ids: Iterable[Any]
) -> tuple[Optional[str], str, Optional[str], tuple[str, ...]]:
    """Return the user floor filter, or UNSPECIFIED, without model input."""

    expressions = floor_expressions(instruction)
    if not expressions:
        return None, "UNKNOWN", None, ()
    if len(expressions) > 1:
        return (
            None,
            "INVALID",
            f"contradictory_user_floor:{','.join(expressions)}",
            expressions,
        )
    value, status, error = match_floor_expression(
        expressions[0], scene_floor_ids
    )
    return value, status, error, expressions


def _task_floor(task: Any) -> str | None:
    filters = getattr(task, "filters", None)
    value = getattr(filters, "floor_requirement", None)
    if value is None:
        return None
    text = str(value).strip()
    return None if text.upper() in ("", "UNKNOWN", "NONE") else text


def unprompted_floor_selection(instruction: str, task: Any) -> str | None:
    """Return a conflict reason when the model picked a floor the user did not."""

    floor = _task_floor(task)
    if floor is None:
        return None
    if floor_mentioned(instruction):
        return None
    return (
        "MODEL_UNPROMPTED_FLOOR_SELECTION:"
        f"instruction did not name a floor, model chose {floor!r}"
    )


def sanitize_task_understanding(
    instruction: str, understanding: Any, *, only_floor: bool = False
) -> tuple[Any, tuple[str, ...]]:
    """Normalize raw model constraints *before* production filters consume them.

    The raw model output object is never mutated.  A model-invented floor,
    nearest preference or entry side that the instruction did not authorize is
    replaced by the neutral value in a copy and recorded as a conflict.  The
    caller keeps the raw text for the Episode/audit.
    """

    if understanding is None:
        return None, ()
    conflicts: list[str] = []
    updates: dict[str, Any] = {}
    floor = str(getattr(understanding, "floor_requirement", "") or "").strip()
    if floor and floor.upper() not in ("UNKNOWN", "ANY", "NONE"):
        if not floor_mentioned(instruction):
            updates["floor_requirement"] = "UNKNOWN"
            conflicts.append(
                "MODEL_UNPROMPTED_FLOOR_SELECTION:"
                f"instruction did not name a floor, model chose {floor!r}"
            )
    selection = str(getattr(understanding, "target_selection", "") or "").strip()
    if only_floor:
        selection = ""
    if selection == "nearest_available" and not nearest_mentioned(instruction):
        updates["target_selection"] = "any_available"
        conflicts.append(
            "MODEL_UNPROMPTED_NEAREST_SELECTION:"
            "instruction did not ask for the nearest target"
        )
    entry_side = str(
        getattr(understanding, "preferred_entry_side", "") or ""
    ).strip()
    if only_floor:
        entry_side = ""
    if entry_side and entry_side.upper() not in ("UNKNOWN", "NONE", ""):
        if not entry_side_mentioned(instruction):
            updates["preferred_entry_side"] = "UNKNOWN"
            conflicts.append(
                "MODEL_UNPROMPTED_ENTRY_SIDE:"
                f"instruction did not name an entry side, model chose {entry_side!r}"
            )
    if not updates:
        return understanding, ()
    try:
        clean = replace(understanding, **updates)
    except TypeError:
        import copy

        clean = copy.copy(understanding)
        for name, value in updates.items():
            setattr(clean, name, value)
    return clean, tuple(conflicts)


def _field(value: Any, name: str, default: Any = None) -> Any:
    if value is None:
        return default
    if isinstance(value, Mapping):
        return value.get(name, default)
    return getattr(value, name, default)


def _text(value: Any) -> Optional[str]:
    if value is None:
        return None
    text = str(value).strip()
    return text or None


def evaluate_constraint_provenance(
    instruction: str,
    *,
    goal: Any = None,
    understanding: Any = None,
    filters: Any = None,
    runtime: Any = None,
    floor_levels: Sequence[Any] = (),
    scene_dominant_level_id: Optional[str] = None,
    scene_id: Optional[str] = None,
    target_candidate_side: Optional[str] = None,
    target_candidate_key: Optional[str] = None,
    target_candidate_evidence: Sequence[str] = (),
) -> ConstraintProvenanceReport:
    """Build the pre-candidate constraint provenance report.

    The report keeps the user's explicit value, the scene-observed value and
    the model's inferred value as separate constraints. A model suggestion is
    never a hard filter; only an unresolvable user-explicit constraint conflict
    (or missing/invalid user evidence) makes the report blocking.
    """

    if type(instruction) is not str or not instruction.strip():
        raise ValueError("instruction must be a non-blank str")

    constraints: list[ConstraintProvenance] = []
    conflicts: list[str] = []
    suggestions: list[str] = []

    # --- side ---------------------------------------------------------
    user_side = _text(_field(goal, "side"))
    user_side_upper = (user_side or "").upper()
    side_explicit = user_side_upper in ("LEFT", "RIGHT", "AHEAD", "BEHIND")
    user_side_constraint = ConstraintProvenance(
        constraint_type="side",
        value=user_side_upper if side_explicit else None,
        provenance=(
            PROVENANCE_USER_EXPLICIT if side_explicit else PROVENANCE_UNSPECIFIED
        ),
        validation_status=(
            CONSTRAINT_VALID if side_explicit else CONSTRAINT_UNSPECIFIED
        ),
        original_user_expression=instruction,
        supporting_evidence=(
            ("deterministic_instruction_parser",) if side_explicit else ()
        ),
    )
    constraints.append(user_side_constraint)

    scene_side = _text(target_candidate_side)
    if scene_side is not None:
        scene_side = scene_side.upper()
        evidence = list(str(item) for item in target_candidate_evidence)
        evidence.append(
            f"target_candidate:{target_candidate_key}"
            if target_candidate_key
            else "target_candidate"
        )
        constraints.append(
            ConstraintProvenance(
                constraint_type="side",
                value=scene_side,
                provenance=PROVENANCE_SCENE_OBSERVED,
                validation_status=CONSTRAINT_VALID,
                supporting_evidence=tuple(evidence),
                evidence_identity=target_candidate_key,
            )
        )
        if side_explicit and scene_side != user_side_upper:
            conflicts.append(
                "semantic_intent_conflict:"
                f"user_side={user_side_upper},scene_side={scene_side}"
                + (
                    f",target={target_candidate_key}"
                    if target_candidate_key
                    else ""
                )
            )
            constraints[0] = replace(
                user_side_constraint,
                validation_status=CONSTRAINT_CONFLICT,
                supporting_evidence=tuple(evidence),
                evidence_identity=target_candidate_key,
            )
    elif side_explicit:
        constraints.append(
            ConstraintProvenance(
                constraint_type="scene_side",
                value=None,
                provenance=PROVENANCE_SCENE_OBSERVED,
                validation_status=CONSTRAINT_EVIDENCE_INSUFFICIENT,
                supporting_evidence=("target_candidate_scene_side_unavailable",),
                evidence_identity=target_candidate_key,
            )
        )
        suggestions.append("SIDE_EVIDENCE_INSUFFICIENT:target_side_unavailable")

    # --- floor --------------------------------------------------------
    user_floor, user_floor_status, user_floor_error, floor_exprs = (
        user_floor_constraint(instruction, floor_levels)
    )
    if floor_exprs:
        if user_floor is not None:
            constraints.append(
                ConstraintProvenance(
                    constraint_type="floor",
                    value=user_floor,
                    provenance=PROVENANCE_USER_EXPLICIT,
                    validation_status=CONSTRAINT_VALID,
                    original_user_expression=instruction,
                    supporting_evidence=("deterministic_instruction_parser",),
                )
            )
        else:
            status = (
                CONSTRAINT_EVIDENCE_INSUFFICIENT
                if user_floor_status == "INVALID"
                else CONSTRAINT_INVALID_PROVENANCE
            )
            constraints.append(
                ConstraintProvenance(
                    constraint_type="floor",
                    value=None,
                    provenance=PROVENANCE_USER_EXPLICIT,
                    validation_status=status,
                    original_user_expression=instruction,
                    supporting_evidence=(
                        user_floor_error or "user_floor_invalid",
                    ),
                )
            )
            conflicts.append(user_floor_error or "user_floor_invalid")
    else:
        constraints.append(
            ConstraintProvenance(
                constraint_type="floor",
                value=None,
                provenance=PROVENANCE_UNSPECIFIED,
                validation_status=CONSTRAINT_UNSPECIFIED,
                original_user_expression=instruction,
            )
        )

    model_floor = _text(_field(understanding, "floor_requirement"))
    if model_floor and model_floor.upper() not in ("UNKNOWN", "ANY", "NONE"):
        matched, _matched_status, matched_error = match_floor_expression(
            model_floor, floor_levels
        )
        evidence = ["model_task_understanding_output"]
        if matched is not None:
            evidence.append(f"scene_floor_exists:{matched}")
        else:
            evidence.append(matched_error or "model_floor_not_in_scene")
        note = "MODEL_FLOOR_SUGGESTION_ONLY"
        if (
            user_floor is not None
            and model_floor.upper() != user_floor.upper()
        ):
            note = (
                "MODEL_FLOOR_IGNORED_USER_EXPLICIT:"
                f"model={model_floor},user={user_floor}"
            )
        suggestions.append(note)
        constraints.append(
            ConstraintProvenance(
                constraint_type="model_floor",
                value=model_floor,
                provenance=PROVENANCE_MODEL_INFERRED,
                validation_status=CONSTRAINT_MODEL_SUGGESTION_ONLY,
                supporting_evidence=tuple(evidence),
                notes=(note,),
            )
        )

    ego = _field(runtime, "ego")
    floor_evidence = _field(runtime, "runtime_floor_evidence")
    floor_evidence_status = _text(_field(floor_evidence, "status"))
    floor_evidence_level = _text(_field(floor_evidence, "level_id"))
    ego_level = _text(_field(ego, "level_id"))
    scene_floor_value = floor_evidence_level or ego_level
    if scene_floor_value is not None:
        constraints.append(
            ConstraintProvenance(
                constraint_type="scene_floor",
                value=scene_floor_value,
                provenance=PROVENANCE_SCENE_OBSERVED,
                validation_status=CONSTRAINT_VALID,
                supporting_evidence=(
                    "runtime_floor_evidence:"
                    f"{floor_evidence_status or 'UNKNOWN'}",
                ),
                evidence_timestamp=_text(
                    _field(floor_evidence, "captured_at_utc")
                ),
                evidence_identity=_text(
                    _field(runtime, "runtime_scene_id")
                ),
            )
        )
    elif runtime is not None and floor_evidence_status in (
        "AVAILABLE",
        "MEASURED",
    ):
        evidence = [
            f"runtime_floor_evidence:{floor_evidence_status}",
            "runtime_floor_level_id_unavailable",
        ]
        floor_z = _field(floor_evidence, "z_m")
        if floor_z is not None:
            evidence.append(f"measured_ground_z_m:{float(floor_z):.3f}")
        floor_source = _text(_field(floor_evidence, "source"))
        if floor_source is not None:
            evidence.append(floor_source)
        constraints.append(
            ConstraintProvenance(
                constraint_type="scene_floor",
                value=None,
                provenance=PROVENANCE_SCENE_OBSERVED,
                validation_status=CONSTRAINT_EVIDENCE_INSUFFICIENT,
                supporting_evidence=tuple(evidence),
                evidence_identity=_text(
                    _field(runtime, "runtime_scene_id")
                ),
            )
        )
    elif runtime is not None:
        constraints.append(
            ConstraintProvenance(
                constraint_type="scene_floor",
                value=None,
                provenance=PROVENANCE_SCENE_OBSERVED,
                validation_status=CONSTRAINT_EVIDENCE_INSUFFICIENT,
                supporting_evidence=("runtime_floor_evidence_unavailable",),
                evidence_identity=_text(
                    _field(runtime, "runtime_scene_id")
                ),
            )
        )

    dominant_level = _text(scene_dominant_level_id)
    if dominant_level is not None:
        constraints.append(
            ConstraintProvenance(
                constraint_type="scene_dominant_floor",
                value=dominant_level,
                provenance=PROVENANCE_SCENE_OBSERVED,
                validation_status=CONSTRAINT_VALID,
                supporting_evidence=(
                    "scene_constraints.dominant_level_id",
                    "static_floor_geometry_observation",
                ),
                evidence_identity=_text(scene_id),
            )
        )

    # --- entry side ---------------------------------------------------
    user_entry = _text(_field(filters, "preferred_entry_side"))
    user_entry_upper = (user_entry or "").upper()
    entry_explicit = user_entry_upper not in ("", "UNKNOWN")
    constraints.append(
        ConstraintProvenance(
            constraint_type="entry_side",
            value=user_entry_upper if entry_explicit else None,
            provenance=(
                PROVENANCE_USER_EXPLICIT
                if entry_explicit
                else PROVENANCE_UNSPECIFIED
            ),
            validation_status=(
                CONSTRAINT_VALID if entry_explicit else CONSTRAINT_UNSPECIFIED
            ),
            original_user_expression=instruction if entry_explicit else None,
            supporting_evidence=(
                ("parse_entry_direction",) if entry_explicit else ()
            ),
        )
    )
    model_entry = _text(_field(understanding, "preferred_entry_side"))
    if model_entry and model_entry.upper() not in ("", "UNKNOWN", "NONE"):
        note = "MODEL_ENTRY_SIDE_SUGGESTION_ONLY"
        if entry_explicit and model_entry.upper() != user_entry_upper:
            note = (
                "MODEL_ENTRY_SIDE_IGNORED_USER_EXPLICIT:"
                f"model={model_entry},user={user_entry_upper}"
            )
        suggestions.append(note)
        constraints.append(
            ConstraintProvenance(
                constraint_type="model_entry_side",
                value=model_entry.upper(),
                provenance=PROVENANCE_MODEL_INFERRED,
                validation_status=CONSTRAINT_MODEL_SUGGESTION_ONLY,
                supporting_evidence=("model_task_understanding_output",),
                notes=(note,),
            )
        )

    # --- target selection / occupancy / landmark ----------------------
    user_selection = _text(_field(goal, "target_selection"))
    constraints.append(
        ConstraintProvenance(
            constraint_type="target_selection",
            value=user_selection,
            provenance=(
                PROVENANCE_USER_EXPLICIT
                if user_selection
                else PROVENANCE_UNSPECIFIED
            ),
            validation_status=(
                CONSTRAINT_VALID if user_selection else CONSTRAINT_UNSPECIFIED
            ),
            original_user_expression=instruction if user_selection else None,
            supporting_evidence=(
                ("deterministic_goal_parser",) if user_selection else ()
            ),
        )
    )
    model_selection = _text(_field(understanding, "target_selection"))
    if (
        model_selection
        and user_selection
        and model_selection != user_selection
    ):
        note = (
            "MODEL_TARGET_SELECTION_IGNORED_USER_EXPLICIT:"
            f"model={model_selection},user={user_selection}"
        )
        suggestions.append(note)
        constraints.append(
            ConstraintProvenance(
                constraint_type="model_target_selection",
                value=model_selection,
                provenance=PROVENANCE_MODEL_INFERRED,
                validation_status=CONSTRAINT_MODEL_SUGGESTION_ONLY,
                supporting_evidence=("model_task_understanding_output",),
                notes=(note,),
            )
        )
    for constraint_type, attr in (
        ("occupancy", "occupancy"),
        ("landmark", "landmark"),
    ):
        value = _text(_field(goal, attr))
        explicit = bool(value) and value.upper() not in (
            "UNSPECIFIED",
            "UNKNOWN",
            "NONE",
        )
        constraints.append(
            ConstraintProvenance(
                constraint_type=constraint_type,
                value=value if explicit else None,
                provenance=(
                    PROVENANCE_USER_EXPLICIT
                    if explicit
                    else PROVENANCE_UNSPECIFIED
                ),
                validation_status=(
                    CONSTRAINT_VALID if explicit else CONSTRAINT_UNSPECIFIED
                ),
                original_user_expression=instruction if explicit else None,
                supporting_evidence=(
                    ("deterministic_instruction_parser",) if explicit else ()
                ),
            )
        )

    blocking_constraints = tuple(item for item in constraints if item.blocking)
    blocking = bool(blocking_constraints)
    if blocking:
        status = (
            CONSTRAINT_CONFLICT
            if any(
                item.validation_status == CONSTRAINT_CONFLICT
                for item in blocking_constraints
            )
            else CONSTRAINT_EVIDENCE_INSUFFICIENT
        )
    elif any(
        item.validation_status == CONSTRAINT_VALID for item in constraints
    ):
        status = CONSTRAINT_VALID
    else:
        status = CONSTRAINT_UNSPECIFIED
    return ConstraintProvenanceReport(
        instruction=instruction,
        constraints=tuple(constraints),
        conflicts=tuple(dict.fromkeys(conflicts)),
        model_suggestions=tuple(dict.fromkeys(suggestions)),
        blocking=blocking,
        status=status,
    )


def production_decision(task: Any, conflicts: Iterable[str] = ()) -> str:
    """Reduce a validated task plus guard conflicts into one production gate.

    The result is intentionally not an execution authorization.  Only a later
    production stage may bind a target, plan, create a session or dispatch
    motion.
    """

    reasons = tuple(
        str(item)
        for item in conflicts
        if not str(item).startswith("MODEL_UNPROMPTED_")
    )
    if reasons:
        return "REQUEST_OBSERVATION"
    understanding = getattr(task, "model_understanding", None)
    decision = None if understanding is None else getattr(understanding, "decision", None)
    if decision == "SAFE_STOP":
        return "SAFE_STOP"
    if decision == "REQUEST_OBSERVATION":
        return "REQUEST_OBSERVATION"
    eligible = tuple(getattr(task, "eligible_candidate_keys", ()) or ())
    if eligible:
        return "READY_FOR_NEXT_PRODUCTION_GATE"
    return "SAFE_STOP"