"""Deterministic parking Goal Understanding and its orchestration result.

This module is deliberately *not* a second task lifecycle and *not* an
execution permit.  It sits in front of the existing Taichu task-understanding
stage and answers one question:

    can the user's parking instruction be understood by a small, auditable
    deterministic grammar, or must the existing image + Taichu path decide?

Two data structures are defined here:

* :class:`ParkingGoal` - the user's semantic parking goal (action, target
  selection, and, when explicitly stated, a bay id).  It never claims that the
  target exists, is vacant, is bound, or may be driven to.
* :class:`GoalUnderstandingResult` - the orchestration result shared by the
  deterministic and Taichu paths.  It is intentionally distinct from
  :class:`vln.parking.session_decision.TaskUnderstanding` and
  :class:`vln.parking.session_decision.GoalUnderstanding`, which are strict
  *model output* structures.  This result records where the goal came from,
  whether it is complete, why the deterministic path was not used, and the real
  durations/model correlation ids observed by the caller.

Safety boundaries:

* The parser never invents a bay id, side, occupancy, landmark or selection.
* A bay id is only produced from the explicit form table below, which maps
  written forms to the repository's existing canonical ids ``bay03``/``bay11``.
  ``bay 3`` is *not* ``bay03`` and is refused.
* ``available`` is a user constraint, never evidence that a bay is vacant.
* ``nearest`` is a user constraint, never a computed bay choice.
* No function here builds an ``AgentIntent``, a Kernel request, an
  authorization, or a vehicle command.
"""

from __future__ import annotations

import math
import re
import time
from dataclasses import dataclass, replace
from typing import Callable, Collection, Optional

from vln.nav.parking_request import (
    LANDMARK_NEAR_EXIT,
    OCCUPANCY_UNSPECIFIED,
    OCCUPANCY_VACANT,
    OCCUPANCY_VALUES,
    SIDE_UNSPECIFIED,
    SIDE_VALUES,
    TARGET_KIND_BAY,
    ParkingInstruction,
    ParkingInstructionError,
    parse_parking_instruction,
)
from vln.observability.trace import get_recorder
from vln.parking.session_decision import TaskUnderstandingAction

__all__ = [
    "ACTION_PARK",
    "TARGET_SELECTION_EXPLICIT_BAY",
    "TARGET_SELECTION_ANY_AVAILABLE",
    "TARGET_SELECTION_NEAREST_AVAILABLE",
    "TARGET_SELECTION_CONSTRAINTS",
    "TARGET_SELECTIONS",
    "SOURCE_DETERMINISTIC",
    "SOURCE_TAICHU",
    "SOURCES",
    "UNRESOLVED_BAY_ID",
    "UNRESOLVED_OCCUPANCY",
    "UNRESOLVED_SIDE",
    "UNRESOLVED_LANDMARK",
    "UNRESOLVED_SELECTION",
    "UNRESOLVED_FIELDS",
    "FallbackReason",
    "ParkingGoal",
    "GoalUnderstandingResult",
    "DeterministicGoalParse",
    "parse_deterministic_goal",
    "goal_from_parking_instruction",
    "binding_instruction_for_goal",
    "deterministic_goal_result",
    "taichu_goal_result",
    "resolve_goal_understanding",
]

# ---------------------------------------------------------------------------
# Closed vocabularies
# ---------------------------------------------------------------------------

ACTION_PARK = "park"

TARGET_SELECTION_EXPLICIT_BAY = "explicit_bay"
TARGET_SELECTION_ANY_AVAILABLE = "any_available"
TARGET_SELECTION_NEAREST_AVAILABLE = "nearest_available"
TARGET_SELECTION_CONSTRAINTS = "constraints"
TARGET_SELECTIONS = frozenset(
    {
        TARGET_SELECTION_EXPLICIT_BAY,
        TARGET_SELECTION_ANY_AVAILABLE,
        TARGET_SELECTION_NEAREST_AVAILABLE,
        TARGET_SELECTION_CONSTRAINTS,
    }
)

SOURCE_DETERMINISTIC = "deterministic"
SOURCE_TAICHU = "taichu"
SOURCES = frozenset({SOURCE_DETERMINISTIC, SOURCE_TAICHU})

UNRESOLVED_BAY_ID = "bay_id"
UNRESOLVED_OCCUPANCY = "occupancy"
UNRESOLVED_SIDE = "side"
UNRESOLVED_LANDMARK = "landmark"
UNRESOLVED_SELECTION = "selection"
UNRESOLVED_FIELDS = frozenset(
    {
        UNRESOLVED_BAY_ID,
        UNRESOLVED_OCCUPANCY,
        UNRESOLVED_SIDE,
        UNRESOLVED_LANDMARK,
        UNRESOLVED_SELECTION,
    }
)


class FallbackReason:
    """Why the deterministic grammar declined an instruction.

    ``fast_path_disabled`` is an orchestration reason (for example, a Memory
    experiment requires the original Taichu prompt); it is not a semantic
    parse failure.
    """

    INVALID_INPUT = "invalid_input"
    UNSUPPORTED_ACTION = "unsupported_action"
    UNSUPPORTED_EXPRESSION = "unsupported_expression"
    MISSING_REQUIRED_SLOT = "missing_required_slot"
    CONFLICTING_TARGETS = "conflicting_targets"
    CONFLICTING_CONSTRAINTS = "conflicting_constraints"
    UNSUPPORTED_TARGET_ID = "unsupported_target_id"
    NEGATION_OR_CONDITION = "negation_or_condition"
    AMBIGUOUS_INSTRUCTION = "ambiguous_instruction"
    PARSER_ERROR = "parser_error"
    FAST_PATH_DISABLED = "fast_path_disabled"

    ALL = frozenset(
        {
            INVALID_INPUT,
            UNSUPPORTED_ACTION,
            UNSUPPORTED_EXPRESSION,
            MISSING_REQUIRED_SLOT,
            CONFLICTING_TARGETS,
            CONFLICTING_CONSTRAINTS,
            UNSUPPORTED_TARGET_ID,
            NEGATION_OR_CONDITION,
            AMBIGUOUS_INSTRUCTION,
            PARSER_ERROR,
            FAST_PATH_DISABLED,
        }
    )


# ---------------------------------------------------------------------------
# Data contracts
# ---------------------------------------------------------------------------


def _nonblank(value: object, name: str) -> str:
    if type(value) is not str or not value.strip():
        raise ValueError(f"{name} must be a non-blank str")
    return value


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise ValueError(f"{name} must be a number")
    if not math.isfinite(float(value)):
        raise ValueError(f"{name} must be finite")
    return float(value)


@dataclass(frozen=True)
class ParkingGoal:
    """The user's parking goal, before any binding or execution.

    ``explicit_bay`` is the only selection that may carry ``target_bay_id``.
    The other selections always carry ``None`` so a consumer cannot mistake a
    requested search for an already selected bay.
    """

    raw_instruction: str
    action: str = ACTION_PARK
    target_selection: str = TARGET_SELECTION_CONSTRAINTS
    target_bay_id: Optional[str] = None
    occupancy: str = OCCUPANCY_UNSPECIFIED
    side: str = SIDE_UNSPECIFIED
    landmark: str = ""

    def __post_init__(self) -> None:
        _nonblank(self.raw_instruction, "raw_instruction")
        if self.action != ACTION_PARK:
            raise ValueError(f"unsupported parking action {self.action!r}")
        if self.target_selection not in TARGET_SELECTIONS:
            raise ValueError(
                f"unsupported target selection {self.target_selection!r}"
            )
        if self.target_selection == TARGET_SELECTION_EXPLICIT_BAY:
            if type(self.target_bay_id) is not str or not self.target_bay_id.strip():
                raise ValueError("explicit_bay requires a non-blank target_bay_id")
        elif self.target_bay_id is not None:
            raise ValueError(
                "target_bay_id is only allowed for explicit_bay selection"
            )
        if self.occupancy not in OCCUPANCY_VALUES:
            raise ValueError(f"unsupported occupancy {self.occupancy!r}")
        if self.side not in SIDE_VALUES:
            raise ValueError(f"unsupported side {self.side!r}")
        if self.landmark not in ("", LANDMARK_NEAR_EXIT):
            raise ValueError(f"unsupported landmark {self.landmark!r}")

    def to_metadata(self) -> dict:
        return {
            "raw_instruction": self.raw_instruction,
            "action": self.action,
            "target_selection": self.target_selection,
            "target_bay_id": self.target_bay_id,
            "occupancy": self.occupancy,
            "side": self.side,
            "landmark": self.landmark,
        }


@dataclass(frozen=True)
class GoalUnderstandingResult:
    """The orchestration result shared by deterministic and Taichu paths.

    ``complete`` means only that the user's goal semantics are complete.  It
    does not mean the target is bound, vacant, authorized, or reachable.
    """

    source: str
    complete: bool
    goal: Optional[ParkingGoal]
    unresolved_fields: tuple[str, ...]
    fallback_reason: Optional[str]
    duration_ms: float
    taichu_called: bool
    decision: Optional[str] = None
    error: Optional[str] = None
    session_id: Optional[str] = None
    trace_id: Optional[str] = None
    model_request_id: Optional[str] = None
    model_duration_ms: Optional[float] = None

    def __post_init__(self) -> None:
        if self.source not in SOURCES:
            raise ValueError(f"unsupported goal source {self.source!r}")
        if type(self.complete) is not bool:
            raise ValueError("complete must be a bool")
        if self.goal is not None and not isinstance(self.goal, ParkingGoal):
            raise ValueError("goal must be a ParkingGoal or None")
        fields = tuple(self.unresolved_fields)
        if any(item not in UNRESOLVED_FIELDS for item in fields):
            raise ValueError(f"unknown unresolved field in {fields!r}")
        object.__setattr__(self, "unresolved_fields", fields)
        if self.fallback_reason is not None:
            if self.fallback_reason not in FallbackReason.ALL:
                raise ValueError(
                    f"unsupported fallback reason {self.fallback_reason!r}"
                )
        _finite(self.duration_ms, "duration_ms")
        if self.duration_ms < 0:
            raise ValueError("duration_ms must be non-negative")
        if type(self.taichu_called) is not bool:
            raise ValueError("taichu_called must be a bool")
        if self.decision is not None and self.decision not in TaskUnderstandingAction.ALL:
            raise ValueError(f"unsupported decision {self.decision!r}")
        if self.error is not None:
            if type(self.error) is not str or not self.error.strip():
                raise ValueError("error must be a non-blank str or None")
            if self.complete:
                raise ValueError("a result with an error cannot be complete")
        for value, name in (
            (self.session_id, "session_id"),
            (self.trace_id, "trace_id"),
            (self.model_request_id, "model_request_id"),
        ):
            if value is not None:
                _nonblank(value, name)
        if self.model_duration_ms is not None:
            _finite(self.model_duration_ms, "model_duration_ms")
            if self.model_duration_ms < 0:
                raise ValueError("model_duration_ms must be non-negative")
        if self.source == SOURCE_DETERMINISTIC:
            if self.taichu_called:
                raise ValueError("deterministic results cannot call Taichu")
            if self.model_request_id is not None or self.model_duration_ms is not None:
                raise ValueError(
                    "deterministic results cannot carry model request metadata"
                )
        elif not self.taichu_called:
            raise ValueError("taichu results must report taichu_called=True")
        if self.complete and self.goal is None:
            raise ValueError("complete results must carry a goal")
        if not self.complete and not fields:
            raise ValueError("incomplete results must carry an unresolved field")

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.parking.goal_understanding.v1",
            "source": self.source,
            "complete": self.complete,
            "goal": None if self.goal is None else self.goal.to_metadata(),
            "unresolved_fields": list(self.unresolved_fields),
            "fallback_reason": self.fallback_reason,
            "duration_ms": self.duration_ms,
            "taichu_called": self.taichu_called,
            "decision": self.decision,
            "error": self.error,
            "session_id": self.session_id,
            "trace_id": self.trace_id,
            "model_request_id": self.model_request_id,
            "model_duration_ms": self.model_duration_ms,
        }

    def to_trace_metadata(self) -> dict:
        """Fields added to the existing ``stage.GOAL_UNDERSTANDING`` span."""

        return {
            "source": self.source,
            "complete": self.complete,
            "unresolved_fields": list(self.unresolved_fields),
            "fallback_reason": self.fallback_reason,
            "duration_ms": self.duration_ms,
            "taichu_called": self.taichu_called,
            "decision": self.decision,
            "model_request_id": self.model_request_id,
            "model_duration_ms": self.model_duration_ms,
        }


@dataclass(frozen=True)
class DeterministicGoalParse:
    """One deterministic parse attempt; incomplete is a value, not an error."""

    goal: Optional[ParkingGoal]
    fallback_reason: Optional[str]
    unresolved_fields: tuple[str, ...]

    @property
    def complete(self) -> bool:
        return self.goal is not None

    def __post_init__(self) -> None:
        if self.goal is not None:
            if self.fallback_reason is not None or self.unresolved_fields:
                raise ValueError("a complete parse cannot carry fallback fields")
        else:
            if self.fallback_reason not in FallbackReason.ALL:
                raise ValueError("an incomplete parse requires a fallback reason")
            if not self.unresolved_fields:
                raise ValueError("an incomplete parse requires unresolved fields")
            if any(item not in UNRESOLVED_FIELDS for item in self.unresolved_fields):
                raise ValueError("unknown unresolved field")


# ---------------------------------------------------------------------------
# Explicit bay-id form table
# ---------------------------------------------------------------------------

#: The repository's canonical ids are ``bay03`` and ``bay11``.  Only the
#: written forms listed here may be normalized to them.  In particular, a bare
#: ``3`` is not ``03``.
_BAY_ID_BY_DIGITS = {
    "03": "bay03",
    "11": "bay11",
}
_BAY_ID_BY_LETTER = {
    "B03": "bay03",
    "B11": "bay11",
}

_EXPLICIT_EN_RE = re.compile(
    r"(?:please\s+)?park\s+in\s+(?:"
    r"bay\s*(?P<bay_num>\d{1,3})"
    r"|parking\s+space\s*(?P<parking_space_num>\d{1,3})"
    r"|space\s*(?P<space_num>\d{1,3})"
    r"|(?P<letter_id>[Bb]\d{2})"
    r")",
    re.IGNORECASE,
)

_ANY_EN_RE = re.compile(
    r"(?:please\s+)?find\s+(?:me\s+)?(?:an?\s+)?"
    r"(?P<occupancy>available|vacant|empty)\s+"
    r"(?:parking\s+)?(?:space|spot|bay)",
    re.IGNORECASE,
)

_NEAREST_EN_RE = re.compile(
    r"(?:please\s+)?park\s+in\s+the\s+nearest\s+"
    r"(?P<occupancy>available|vacant|empty)\s+"
    r"(?:parking\s+)?(?:space|spot|bay)",
    re.IGNORECASE,
)

_SIDE_EN_LEFT_FIRST_RE = re.compile(
    r"(?:please\s+)?park\s+in\s+the\s+(?P<side>left|right)\s+"
    r"(?:(?P<occupancy>available|vacant|empty)\s+)?"
    r"(?:parking\s+)?(?:space|spot|bay)",
    re.IGNORECASE,
)

_SIDE_EN_TRAILING_RE = re.compile(
    r"(?:please\s+)?(?:park|find)\s+(?:in\s+)?(?:the\s+|an?\s+)?"
    r"(?:(?P<occupancy>available|vacant|empty)\s+)?"
    r"(?:parking\s+)?(?:space|spot|bay)\s+on\s+the\s+(?P<side>left|right)",
    re.IGNORECASE,
)

_LANDMARK_EN_RE = re.compile(
    r"(?:please\s+)?(?:park|find)\s+(?:in\s+)?(?:the\s+|an?\s+)?"
    r"(?:(?P<occupancy>available|vacant|empty)\s+)?"
    r"(?:parking\s+)?(?:space|spot|bay)\s+near\s+the\s+exit",
    re.IGNORECASE,
)

_ZH_PARK_PREFIX = r"请?(?:将车辆|把车辆|把车)?停(?:入|在|到|进)"

_EXPLICIT_ZH_RES = (
    re.compile(_ZH_PARK_PREFIX + r"(?P<num>\d{1,3})\s*号车位"),
    re.compile(_ZH_PARK_PREFIX + r"车位\s*(?P<num>\d{1,3})"),
    re.compile(_ZH_PARK_PREFIX + r"(?P<letter>[Bb]\d{2})\s*车位"),
    re.compile(_ZH_PARK_PREFIX + r"(?P<letter>[Bb]\d{2})\s*号?车位"),
)

_ANY_ZH_RE = re.compile(
    r"请?(?:帮我)?(?:找|寻找)(?:一个|个)?(?:空闲|空)车位"
)

_NEAREST_ZH_RE = re.compile(
    _ZH_PARK_PREFIX + r"最近的(?:空闲|空)车位"
)

_ZH_CONSTRAINTS_RE = re.compile(
    _ZH_PARK_PREFIX + r"(?P<modifiers>.*?)车位"
)

# A floor qualifier ("L5.785 层", "B1", "3层") is not a side/occupancy/landmark
# modifier. It is parsed into the explicit floor constraint separately; for the
# deterministic side/occupancy/landmark goal it is removed before the audited
# modifier check so a legal floor wording cannot fall back as unsupported.
_ZH_FLOOR_MODIFIER_RE = re.compile(
    r"(?:[Ll]\s*-?\s*\d+(?:\.\d+)?|[Bb]\s*-?\s*\d+"
    r"|\d+(?:\.\d+)?\s*(?:层|樓|楼)"
    r"|地下一层|地下二层|负一层|负1层|负二层|负2层)\s*(?:层|樓|楼)?"
)

#: Only these Chinese modifiers may appear between the parking verb and
#: ``车位``.  Anything else is outside the audited grammar and falls back.
_ZH_MODIFIER_TOKENS = tuple(
    sorted(
        (
            "没有车",
            "未被占用",
            "未占用",
            "无车",
            "出口附近",
            "出口旁边",
            "出口旁",
            "临近出口",
            "靠近出口",
            "近出口",
            "靠出口",
            "左手边",
            "右手边",
            "左前方",
            "右前方",
            "车头方向",
            "左侧",
            "左边",
            "左方",
            "向左",
            "靠左",
            "左前",
            "右侧",
            "右边",
            "右方",
            "向右",
            "靠右",
            "右前",
            "正前方",
            "前方",
            "前面",
            "空闲",
            "空位",
            "空",
            "的",
        ),
        key=len,
        reverse=True,
    )
)

_EN_NEGATION_WORDS = (
    "not",
    "no",
    "never",
    "without",
    "unless",
    "if",
    "except",
    "but",
    "however",
    "instead",
    "rather",
    "or",
    "either",
    "only",
    "when",
    "after",
    "before",
    "while",
    "cannot",
    "can't",
    "don't",
    "doesn't",
)
_EN_NEGATION_RE = re.compile(
    r"\b(?:" + "|".join(re.escape(item) for item in _EN_NEGATION_WORDS) + r")\b",
    re.IGNORECASE,
)

_ZH_NEGATION_TOKENS = (
    "不",
    "别",
    "勿",
    "无需",
    "如果",
    "若",
    "假如",
    "除非",
    "除了",
    "但是",
    "但",
    "或者",
    "或",
    "还是",
    "而不是",
    "并非",
    "仅当",
    "只停",
    "只要",
    "否则",
)

_EN_BAY_MENTION_RES = (
    re.compile(r"\bbay\s*(?P<num>\d{1,3})\b", re.IGNORECASE),
    re.compile(r"\bparking\s+space\s*(?P<num>\d{1,3})\b", re.IGNORECASE),
    re.compile(r"\bspace\s*(?P<num>\d{1,3})\b", re.IGNORECASE),
    re.compile(r"\b(?P<letter>[Bb]\d{2})\b"),
)

_ZH_BAY_MENTION_RES = (
    re.compile(r"(?P<num>\d{1,3})\s*号车位"),
    re.compile(r"车位\s*(?:编号|号)?\s*(?P<num>\d{1,3})"),
    re.compile(r"车位\s*(?P<letter>[Bb]\d{2})"),
    re.compile(r"(?P<letter>[Bb]\d{2})\s*车位"),
)

_BAY_LIKE_RES = (
    re.compile(r"\bbay\s*\d+\b", re.IGNORECASE),
    re.compile(r"\bparking\s+space\s*\d+\b", re.IGNORECASE),
    re.compile(r"\bspace\s*\d+\b", re.IGNORECASE),
    re.compile(r"\b[Bb]\d+\b"),
    re.compile(r"\d+\s*号车位"),
    re.compile(r"车位\s*(?:编号|号)?\s*\d+"),
    re.compile(r"车位\s*[Bb]\d+"),
)

_EN_PARKING_WORDS = (
    "park",
    "find",
    "search",
    "parking",
    "space",
    "spot",
    "bay",
)
_ZH_PARKING_TOKENS = ("停", "找", "车位", "泊车", "停车")

_TRAILING_PUNCTUATION = "。．.!！?？"
_WS_RE = re.compile(r"\s+")


# ---------------------------------------------------------------------------
# Small helpers
# ---------------------------------------------------------------------------


def _normalize_text(text: str) -> str:
    return _WS_RE.sub(" ", text.strip()).rstrip(_TRAILING_PUNCTUATION).strip()


def _compact_zh(text: str) -> str:
    return _WS_RE.sub("", text).rstrip(_TRAILING_PUNCTUATION)


def _fallback(reason: str, unresolved: tuple[str, ...]) -> DeterministicGoalParse:
    return DeterministicGoalParse(
        goal=None,
        fallback_reason=reason,
        unresolved_fields=unresolved,
    )


def _canonical_bay_id_for_digits(digits: str) -> Optional[str]:
    return _BAY_ID_BY_DIGITS.get(digits)


def _canonical_bay_id_for_letter(letter_id: str) -> Optional[str]:
    return _BAY_ID_BY_LETTER.get(letter_id.upper())


def _collect_bay_id_mentions(text: str) -> list[tuple[str, Optional[str]]]:
    """Return every written bay-id mention and its canonical id, if mapped.

    Duplicates of the same (written, canonical) pair are collapsed so the same
    id written twice in one form is not reported as two different targets.
    """

    mentions: list[tuple[str, Optional[str]]] = []
    seen: set[tuple[str, Optional[str]]] = set()

    def add(raw: str, canonical: Optional[str]) -> None:
        key = (raw, canonical)
        if key not in seen:
            seen.add(key)
            mentions.append(key)

    for pattern in _EN_BAY_MENTION_RES:
        for match in pattern.finditer(text):
            if "num" in match.groupdict() and match.group("num") is not None:
                digits = match.group("num")
                add(digits, _canonical_bay_id_for_digits(digits))
            elif "letter" in match.groupdict() and match.group("letter") is not None:
                letter_id = match.group("letter")
                add(letter_id.upper(), _canonical_bay_id_for_letter(letter_id))

    for pattern in _ZH_BAY_MENTION_RES:
        for match in pattern.finditer(text):
            if "num" in match.groupdict() and match.group("num") is not None:
                digits = match.group("num")
                add(digits, _canonical_bay_id_for_digits(digits))
            elif "letter" in match.groupdict() and match.group("letter") is not None:
                letter_id = match.group("letter")
                add(letter_id.upper(), _canonical_bay_id_for_letter(letter_id))

    return mentions


def _has_bay_like_syntax(text: str) -> bool:
    return any(pattern.search(text) for pattern in _BAY_LIKE_RES)


def _has_negation_or_condition(text: str) -> bool:
    if _EN_NEGATION_RE.search(text):
        return True
    return any(token in text for token in _ZH_NEGATION_TOKENS)


def _has_parking_language(text: str) -> bool:
    lowered = text.lower()
    if any(word in lowered for word in _EN_PARKING_WORDS):
        return True
    return any(token in text for token in _ZH_PARKING_TOKENS)


def _occupancy_from_english(word: Optional[str]) -> str:
    if word is None:
        return OCCUPANCY_UNSPECIFIED
    if word.lower() in ("available", "vacant", "empty"):
        return OCCUPANCY_VACANT
    raise ValueError(f"unsupported English occupancy {word!r}")


def _side_from_english(word: Optional[str]) -> str:
    if word is None:
        return SIDE_UNSPECIFIED
    if word.lower() == "left":
        return "LEFT"
    if word.lower() == "right":
        return "RIGHT"
    raise ValueError(f"unsupported English side {word!r}")


def _explicit_goal(instruction: str, bay_id: str) -> ParkingGoal:
    return ParkingGoal(
        raw_instruction=instruction,
        target_selection=TARGET_SELECTION_EXPLICIT_BAY,
        target_bay_id=bay_id,
        occupancy=OCCUPANCY_UNSPECIFIED,
        side=SIDE_UNSPECIFIED,
        landmark="",
    )


def _constraints_goal(
    instruction: str,
    *,
    occupancy: str = OCCUPANCY_UNSPECIFIED,
    side: str = SIDE_UNSPECIFIED,
    landmark: str = "",
) -> ParkingGoal:
    return ParkingGoal(
        raw_instruction=instruction,
        target_selection=TARGET_SELECTION_CONSTRAINTS,
        target_bay_id=None,
        occupancy=occupancy,
        side=side,
        landmark=landmark,
    )


def _search_goal(
    instruction: str,
    *,
    selection: str,
    occupancy: str = OCCUPANCY_VACANT,
) -> ParkingGoal:
    return ParkingGoal(
        raw_instruction=instruction,
        target_selection=selection,
        target_bay_id=None,
        occupancy=occupancy,
        side=SIDE_UNSPECIFIED,
        landmark="",
    )


# ---------------------------------------------------------------------------
# Deterministic grammar
# ---------------------------------------------------------------------------


def parse_deterministic_goal(instruction: object) -> DeterministicGoalParse:
    """Parse one instruction with the audited grammar, or explain the fallback.

    This function never raises for user input or an internal parser fault; an
    internal fault is reported as :data:`FallbackReason.PARSER_ERROR`.
    """

    if type(instruction) is not str:
        return _fallback(FallbackReason.INVALID_INPUT, (UNRESOLVED_SELECTION,))
    raw = instruction.strip()
    if raw == "":
        return _fallback(FallbackReason.INVALID_INPUT, (UNRESOLVED_SELECTION,))

    try:
        return _parse_deterministic_goal_impl(raw)
    except Exception:
        return _fallback(FallbackReason.PARSER_ERROR, (UNRESOLVED_SELECTION,))


def _parse_deterministic_goal_impl(raw: str) -> DeterministicGoalParse:
    text = _normalize_text(raw)
    compact = _compact_zh(raw)

    mentions = _collect_bay_id_mentions(text)
    for item in _collect_bay_id_mentions(compact):
        if item not in mentions:
            mentions.append(item)
    distinct_canonical = {
        canonical for _written, canonical in mentions if canonical is not None
    }
    unmapped_mentions = {
        written for written, canonical in mentions if canonical is None
    }
    if len(distinct_canonical) > 1:
        return _fallback(
            FallbackReason.CONFLICTING_TARGETS,
            (UNRESOLVED_BAY_ID, UNRESOLVED_SELECTION),
        )

    if _has_negation_or_condition(text):
        return _fallback(
            FallbackReason.NEGATION_OR_CONDITION,
            (UNRESOLVED_SELECTION,),
        )

    if mentions:
        if unmapped_mentions:
            reason = (
                FallbackReason.CONFLICTING_TARGETS
                if len(mentions) > 1
                else FallbackReason.UNSUPPORTED_TARGET_ID
            )
            return _fallback(
                reason,
                (UNRESOLVED_BAY_ID, UNRESOLVED_SELECTION),
            )
        canonical = next(iter(distinct_canonical))
        if _EXPLICIT_EN_RE.fullmatch(text) or any(
            pattern.fullmatch(compact) for pattern in _EXPLICIT_ZH_RES
        ):
            return DeterministicGoalParse(
                goal=_explicit_goal(raw, canonical),
                fallback_reason=None,
                unresolved_fields=(),
            )
        return _fallback(
            FallbackReason.UNSUPPORTED_EXPRESSION,
            (UNRESOLVED_SELECTION,),
        )

    en_match = _ANY_EN_RE.fullmatch(text)
    if en_match is not None:
        return DeterministicGoalParse(
            goal=_search_goal(
                raw,
                selection=TARGET_SELECTION_ANY_AVAILABLE,
                occupancy=_occupancy_from_english(en_match.group("occupancy")),
            ),
            fallback_reason=None,
            unresolved_fields=(),
        )

    en_match = _NEAREST_EN_RE.fullmatch(text)
    if en_match is not None:
        return DeterministicGoalParse(
            goal=_search_goal(
                raw,
                selection=TARGET_SELECTION_NEAREST_AVAILABLE,
                occupancy=_occupancy_from_english(en_match.group("occupancy")),
            ),
            fallback_reason=None,
            unresolved_fields=(),
        )

    for pattern in (_SIDE_EN_LEFT_FIRST_RE, _SIDE_EN_TRAILING_RE):
        en_match = pattern.fullmatch(text)
        if en_match is not None:
            return DeterministicGoalParse(
                goal=_constraints_goal(
                    raw,
                    occupancy=_occupancy_from_english(
                        en_match.group("occupancy")
                    ),
                    side=_side_from_english(en_match.group("side")),
                ),
                fallback_reason=None,
                unresolved_fields=(),
            )

    en_match = _LANDMARK_EN_RE.fullmatch(text)
    if en_match is not None:
        return DeterministicGoalParse(
            goal=_constraints_goal(
                raw,
                occupancy=_occupancy_from_english(en_match.group("occupancy")),
                landmark=LANDMARK_NEAR_EXIT,
            ),
            fallback_reason=None,
            unresolved_fields=(),
        )

    if _ANY_ZH_RE.fullmatch(compact):
        return DeterministicGoalParse(
            goal=_search_goal(
                raw,
                selection=TARGET_SELECTION_ANY_AVAILABLE,
                occupancy=OCCUPANCY_VACANT,
            ),
            fallback_reason=None,
            unresolved_fields=(),
        )

    if _NEAREST_ZH_RE.fullmatch(compact):
        return DeterministicGoalParse(
            goal=_search_goal(
                raw,
                selection=TARGET_SELECTION_NEAREST_AVAILABLE,
                occupancy=OCCUPANCY_VACANT,
            ),
            fallback_reason=None,
            unresolved_fields=(),
        )

    zh_match = _ZH_CONSTRAINTS_RE.fullmatch(compact)
    if zh_match is not None:
        modifiers = zh_match.group("modifiers")
        remaining = _ZH_FLOOR_MODIFIER_RE.sub("", modifiers)
        for token in _ZH_MODIFIER_TOKENS:
            remaining = remaining.replace(token, "")
        if remaining:
            return _fallback(
                FallbackReason.UNSUPPORTED_EXPRESSION,
                (UNRESOLVED_SELECTION,),
            )
        try:
            parsed = parse_parking_instruction(raw)
        except ParkingInstructionError as error:
            message = str(error)
            if "contradictory" in message:
                reason = FallbackReason.CONFLICTING_CONSTRAINTS
            elif "names an explicit target id" in message:
                reason = FallbackReason.UNSUPPORTED_TARGET_ID
            else:
                reason = FallbackReason.UNSUPPORTED_EXPRESSION
            return _fallback(reason, (UNRESOLVED_SELECTION,))
        return _goal_from_parsed_or_fallback(raw, parsed)

    if _has_bay_like_syntax(text) or _has_bay_like_syntax(compact):
        return _fallback(
            FallbackReason.UNSUPPORTED_TARGET_ID,
            (UNRESOLVED_BAY_ID, UNRESOLVED_SELECTION),
        )

    reason = (
        FallbackReason.UNSUPPORTED_EXPRESSION
        if _has_parking_language(text)
        else FallbackReason.UNSUPPORTED_ACTION
    )
    return _fallback(reason, (UNRESOLVED_SELECTION,))


def _goal_from_parsed_or_fallback(
    raw: str,
    parsed: ParkingInstruction,
) -> DeterministicGoalParse:
    if (
        parsed.occupancy == OCCUPANCY_UNSPECIFIED
        and parsed.side == SIDE_UNSPECIFIED
        and parsed.landmark == ""
    ):
        return _fallback(
            FallbackReason.MISSING_REQUIRED_SLOT,
            (UNRESOLVED_SELECTION,),
        )
    if (
        parsed.occupancy == OCCUPANCY_VACANT
        and parsed.side == SIDE_UNSPECIFIED
        and parsed.landmark == ""
    ):
        return DeterministicGoalParse(
            goal=_search_goal(
                raw,
                selection=TARGET_SELECTION_ANY_AVAILABLE,
                occupancy=OCCUPANCY_VACANT,
            ),
            fallback_reason=None,
            unresolved_fields=(),
        )
    return DeterministicGoalParse(
        goal=_constraints_goal(
            raw,
            occupancy=parsed.occupancy,
            side=parsed.side,
            landmark=parsed.landmark,
        ),
        fallback_reason=None,
        unresolved_fields=(),
    )


def goal_from_parking_instruction(
    instruction: str,
    parsed: ParkingInstruction,
) -> ParkingGoal:
    """Map an existing deterministic ``ParkingInstruction`` to a goal.

    Used by the Taichu path only to report the already-validated constraints;
    it does not add any slot the parser did not provide.
    """

    if not isinstance(parsed, ParkingInstruction):
        raise TypeError("parsed must be a ParkingInstruction")
    if (
        parsed.occupancy == OCCUPANCY_UNSPECIFIED
        and parsed.side == SIDE_UNSPECIFIED
        and parsed.landmark == ""
    ):
        return _constraints_goal(instruction)
    if (
        parsed.occupancy == OCCUPANCY_VACANT
        and parsed.side == SIDE_UNSPECIFIED
        and parsed.landmark == ""
    ):
        return _search_goal(
            instruction,
            selection=TARGET_SELECTION_ANY_AVAILABLE,
            occupancy=OCCUPANCY_VACANT,
        )
    return _constraints_goal(
        instruction,
        occupancy=parsed.occupancy,
        side=parsed.side,
        landmark=parsed.landmark,
    )


# ---------------------------------------------------------------------------
# Binding hand-off
# ---------------------------------------------------------------------------


def _parking_instruction_from_goal(goal: ParkingGoal) -> ParkingInstruction:
    notes: tuple[str, ...] = ()
    if goal.landmark == LANDMARK_NEAR_EXIT:
        notes = (
            "landmark near_exit is advisory only: no verified exit anchor exists",
        )
    return ParkingInstruction(
        raw=goal.raw_instruction,
        target_kind=TARGET_KIND_BAY,
        occupancy=goal.occupancy,
        side=goal.side,
        landmark=goal.landmark,
        landmark_verified=False,
        notes=notes,
    )


def binding_instruction_for_goal(
    goal: ParkingGoal,
    *,
    supported_explicit_bay_ids: Collection[str],
) -> tuple[Optional[ParkingInstruction], str]:
    """Return the Binding input this driver can actually execute, or refuse.

    The current full-parking driver only has a fixed bay03/park_slot execution
    chain, so:

    * an explicit bay id is accepted only when it is in the driver's real
      supported set;
    * ``any_available``/``nearest_available`` are refused (no generic bay
      selection execution capability);
    * ``constraints`` are accepted only when a side constraint exists.  A
      landmark alone is advisory in this project and is not an enforceable
      binding target.
    """

    if not isinstance(goal, ParkingGoal):
        raise TypeError("goal must be a ParkingGoal")
    supported = frozenset(supported_explicit_bay_ids)
    if not supported:
        raise ValueError("supported_explicit_bay_ids must not be empty")

    if goal.target_selection == TARGET_SELECTION_EXPLICIT_BAY:
        if goal.target_bay_id not in supported:
            return None, f"unsupported_explicit_bay:{goal.target_bay_id}"
        return _parking_instruction_from_goal(goal), ""

    if goal.target_selection == TARGET_SELECTION_ANY_AVAILABLE:
        return None, "unsupported_target_selection:any_available"

    if goal.target_selection == TARGET_SELECTION_NEAREST_AVAILABLE:
        return None, "unsupported_target_selection:nearest_available"

    if goal.target_selection == TARGET_SELECTION_CONSTRAINTS:
        if goal.side == SIDE_UNSPECIFIED:
            return None, "constraints_without_enforceable_side"
        return _parking_instruction_from_goal(goal), ""

    return None, f"unsupported_target_selection:{goal.target_selection}"


# ---------------------------------------------------------------------------
# Unified orchestration
# ---------------------------------------------------------------------------


def _trace_id() -> Optional[str]:
    trace_id = getattr(get_recorder(), "trace_id", "")
    return trace_id if type(trace_id) is str and trace_id.strip() else None


def deterministic_goal_result(
    parse: DeterministicGoalParse,
    *,
    duration_ms: float,
    session_id: Optional[str] = None,
    trace_id: Optional[str] = None,
) -> GoalUnderstandingResult:
    if not isinstance(parse, DeterministicGoalParse):
        raise TypeError("parse must be a DeterministicGoalParse")
    if parse.goal is not None:
        return GoalUnderstandingResult(
            source=SOURCE_DETERMINISTIC,
            complete=True,
            goal=parse.goal,
            unresolved_fields=(),
            fallback_reason=None,
            duration_ms=duration_ms,
            taichu_called=False,
            decision=TaskUnderstandingAction.START_TASK,
            error=None,
            session_id=session_id,
            trace_id=trace_id,
        )
    return GoalUnderstandingResult(
        source=SOURCE_DETERMINISTIC,
        complete=False,
        goal=None,
        unresolved_fields=parse.unresolved_fields,
        fallback_reason=parse.fallback_reason,
        duration_ms=duration_ms,
        taichu_called=False,
        decision=None,
        error=None,
        session_id=session_id,
        trace_id=trace_id,
    )


def taichu_goal_result(
    *,
    instruction: str,
    decision: Optional[str],
    goal: Optional[ParkingGoal] = None,
    error: Optional[str] = None,
    model_request_id: Optional[str] = None,
    model_duration_ms: Optional[float] = None,
    session_id: Optional[str] = None,
) -> GoalUnderstandingResult:
    """Build a Taichu-path result; the resolver supplies total duration.

    ``model_request_id`` and ``model_duration_ms`` must come from the real
    ``HostPlannerModelClient.last_exchange``; callers pass ``None`` when no
    exchange existed.
    """

    _nonblank(instruction, "instruction")
    if decision is not None and decision not in TaskUnderstandingAction.ALL:
        raise ValueError(f"unsupported decision {decision!r}")
    complete = error is None and decision == TaskUnderstandingAction.START_TASK
    if complete and goal is None:
        error = "taichu_start_without_goal"
        complete = False
    unresolved = () if complete else (UNRESOLVED_SELECTION,)
    return GoalUnderstandingResult(
        source=SOURCE_TAICHU,
        complete=complete,
        goal=goal if complete else None,
        unresolved_fields=unresolved,
        fallback_reason=None,
        duration_ms=0.0,
        taichu_called=True,
        decision=decision,
        error=error,
        session_id=session_id,
        trace_id=_trace_id(),
        model_request_id=model_request_id,
        model_duration_ms=model_duration_ms,
    )


def resolve_goal_understanding(
    instruction: object,
    *,
    taichu_fallback: Optional[Callable[[], GoalUnderstandingResult]] = None,
    fast_path_enabled: bool = True,
    session_id: Optional[str] = None,
) -> GoalUnderstandingResult:
    """Resolve one instruction through the fast path or the Taichu fallback.

    The returned object is the single result contract for both paths.  The
    deterministic path performs no image capture, no host call and no Taichu
    request.  The fallback callable owns the existing multi-view Taichu flow;
    this function only measures the total duration and overlays the
    deterministic fallback reason.
    """

    if type(fast_path_enabled) is not bool:
        raise ValueError("fast_path_enabled must be a bool")
    started = time.monotonic()
    trace_id = _trace_id()

    if fast_path_enabled:
        parse = parse_deterministic_goal(instruction)
    else:
        parse = _fallback(
            FallbackReason.FAST_PATH_DISABLED,
            (UNRESOLVED_SELECTION,),
        )

    if parse.goal is not None:
        duration_ms = round((time.monotonic() - started) * 1000.0, 3)
        return deterministic_goal_result(
            parse,
            duration_ms=duration_ms,
            session_id=session_id,
            trace_id=trace_id,
        )

    if taichu_fallback is None:
        duration_ms = round((time.monotonic() - started) * 1000.0, 3)
        return deterministic_goal_result(
            parse,
            duration_ms=duration_ms,
            session_id=session_id,
            trace_id=trace_id,
        )

    try:
        fallback_result = taichu_fallback()
    except Exception as error:  # the model path is an untrusted boundary
        duration_ms = round((time.monotonic() - started) * 1000.0, 3)
        return GoalUnderstandingResult(
            source=SOURCE_TAICHU,
            complete=False,
            goal=None,
            unresolved_fields=parse.unresolved_fields,
            fallback_reason=parse.fallback_reason,
            duration_ms=duration_ms,
            taichu_called=True,
            decision=None,
            error=f"{type(error).__name__}: {error}"[:512],
            session_id=session_id,
            trace_id=trace_id,
        )

    if not isinstance(fallback_result, GoalUnderstandingResult):
        duration_ms = round((time.monotonic() - started) * 1000.0, 3)
        return GoalUnderstandingResult(
            source=SOURCE_TAICHU,
            complete=False,
            goal=None,
            unresolved_fields=parse.unresolved_fields,
            fallback_reason=parse.fallback_reason,
            duration_ms=duration_ms,
            taichu_called=True,
            decision=None,
            error="taichu fallback returned an invalid result type",
            session_id=session_id,
            trace_id=trace_id,
        )

    if fallback_result.source != SOURCE_TAICHU:
        duration_ms = round((time.monotonic() - started) * 1000.0, 3)
        return GoalUnderstandingResult(
            source=SOURCE_TAICHU,
            complete=False,
            goal=None,
            unresolved_fields=parse.unresolved_fields,
            fallback_reason=parse.fallback_reason,
            duration_ms=duration_ms,
            taichu_called=True,
            decision=None,
            error="taichu fallback returned a non-Taichu result",
            session_id=session_id,
            trace_id=trace_id,
        )

    total_ms = round((time.monotonic() - started) * 1000.0, 3)
    return replace(
        fallback_result,
        fallback_reason=parse.fallback_reason,
        duration_ms=total_ms,
        session_id=session_id if session_id is not None else fallback_result.session_id,
        trace_id=trace_id if trace_id is not None else fallback_result.trace_id,
        taichu_called=True,
    )
