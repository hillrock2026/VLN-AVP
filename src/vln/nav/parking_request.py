"""Deterministic parser for one natural-language parking instruction.

The instruction is the *task*, not the target identity. This module therefore
extracts only attributes the system can reason about:

* ``occupancy`` - vacant / occupied / unspecified;
* ``side`` - LEFT / RIGHT / AHEAD / unspecified;
* ``landmark`` - ``near_exit`` when the instruction asks for a bay near an exit.

It never extracts a bay id, a bay number or a coordinate. An instruction that
names one is refused (:class:`ParkingInstructionError`): candidate generation
must come from scene geometry, never from a pre-written target id in the prompt.

The exit landmark is parsed but deliberately **not** marked verified. This
project has no calibrated exit anchor, so the binding layer must not use the
landmark to break a tie; it may only report it. Treating an unverified landmark
as a hard constraint would be the same class of fabrication the rest of this
package refuses.
"""

from __future__ import annotations

import re
from dataclasses import dataclass

__all__ = [
    "OCCUPANCY_VACANT",
    "OCCUPANCY_OCCUPIED",
    "OCCUPANCY_UNSPECIFIED",
    "SIDE_LEFT",
    "SIDE_RIGHT",
    "SIDE_AHEAD",
    "SIDE_UNSPECIFIED",
    "ENTRY_UNSPECIFIED",
    "ENTRY_LEFT",
    "ENTRY_RIGHT",
    "ENTRY_FRONT",
    "ENTRY_BACK",
    "ENTRY_VALUES",
    "LANDMARK_NEAR_EXIT",
    "TARGET_KIND_BAY",
    "ParkingInstruction",
    "ParkingInstructionError",
    "parse_parking_instruction",
    "parse_entry_direction",
]


OCCUPANCY_VACANT = "vacant"
OCCUPANCY_OCCUPIED = "occupied"
OCCUPANCY_UNSPECIFIED = "unspecified"
OCCUPANCY_VALUES = frozenset(
    {OCCUPANCY_VACANT, OCCUPANCY_OCCUPIED, OCCUPANCY_UNSPECIFIED}
)

SIDE_LEFT = "LEFT"
SIDE_RIGHT = "RIGHT"
SIDE_AHEAD = "AHEAD"
SIDE_UNSPECIFIED = "unspecified"
SIDE_VALUES = frozenset({SIDE_LEFT, SIDE_RIGHT, SIDE_AHEAD, SIDE_UNSPECIFIED})

#: Entry direction is a separate user constraint from the target's position
#: relative to the ego (``SIDE_*`` above). "停入左侧车位" picks a target on the
#: left; it says nothing about which side of the bay the vehicle enters from.
ENTRY_LEFT = "LEFT"
ENTRY_RIGHT = "RIGHT"
ENTRY_FRONT = "FRONT"
ENTRY_BACK = "BACK"
ENTRY_UNSPECIFIED = ""
ENTRY_VALUES = frozenset(
    {ENTRY_LEFT, ENTRY_RIGHT, ENTRY_FRONT, ENTRY_BACK, ENTRY_UNSPECIFIED}
)

LANDMARK_NEAR_EXIT = "near_exit"

TARGET_KIND_BAY = "车位"

_VACANT_TOKENS = ("空闲", "空位", "空车位", "没有车", "无车", "未被占用", "未占用")
_OCCUPIED_TOKENS = ("已占用", "被占用", "占用", "有车")
_EXIT_TOKENS = (
    "靠近出口",
    "临近出口",
    "近出口",
    "出口附近",
    "出口旁边",
    "出口旁",
    "靠出口",
)
_LEFT_TOKENS = ("左侧", "左边", "左方", "左手边", "向左", "靠左", "左前")
_RIGHT_TOKENS = ("右侧", "右边", "右方", "右手边", "向右", "靠右", "右前")
_AHEAD_TOKENS = ("正前方", "前方", "前面", "车头方向")

_ENTRY_ZH_RE = re.compile(
    r"(?:从|由|自)(?:车位|停车位|车)?(?:的)?"
    r"(?P<place>后方|后侧|后面|车尾|尾部|前方|前侧|前面|车头"
    r"|左侧|左边|左方|左手边|右侧|右边|右方|右手边)"
    r"(?:方向)?(?:进入|驶入|倒入|倒进|开进)"
)
_ENTRY_ZH_PLACES = {
    "后方": ENTRY_BACK,
    "后侧": ENTRY_BACK,
    "后面": ENTRY_BACK,
    "车尾": ENTRY_BACK,
    "尾部": ENTRY_BACK,
    "前方": ENTRY_FRONT,
    "前侧": ENTRY_FRONT,
    "前面": ENTRY_FRONT,
    "车头": ENTRY_FRONT,
    "左侧": ENTRY_LEFT,
    "左边": ENTRY_LEFT,
    "左方": ENTRY_LEFT,
    "左手边": ENTRY_LEFT,
    "右侧": ENTRY_RIGHT,
    "右边": ENTRY_RIGHT,
    "右方": ENTRY_RIGHT,
    "右手边": ENTRY_RIGHT,
}
_ENTRY_EN_RES = (
    re.compile(
        r"\b(?:enter|entering|drive|driving|back|reverse)[a-z]*\s+"
        r"(?:the\s+[a-z ]+?\s+)?from\s+the\s+"
        r"(?P<place>rear|back|behind|front|left|right)\b",
        re.IGNORECASE,
    ),
    re.compile(
        r"\bfrom\s+the\s+(?P<place>rear|back|front|left|right)\s+"
        r"(?:of\s+the\s+[a-z ]+?\s+)?(?:enter|entry)\b",
        re.IGNORECASE,
    ),
)
_ENTRY_EN_PLACES = {
    "rear": ENTRY_BACK,
    "back": ENTRY_BACK,
    "behind": ENTRY_BACK,
    "front": ENTRY_FRONT,
    "left": ENTRY_LEFT,
    "right": ENTRY_RIGHT,
}

#: Bay ids appear in the scene, not in the task. ``B03``/``03号车位``/``车位03``
#: are all refused so a caller cannot smuggle a pre-written target through the
#: natural-language path.
_TARGET_ID_PATTERNS = (
    re.compile(r"车位\s*(?:编号|号)?\s*[:：]?\s*[A-Za-z]?\d+"),
    re.compile(r"\d+\s*号\s*车位"),
    re.compile(r"[A-Za-z]\d{1,3}\s*(?:号)?\s*车位"),
    re.compile(r"车位\s*[A-Za-z]\d{1,3}"),
)

_UNSUPPORTED_TARGET_TOKENS = ("充电", "残疾人", "货车位", "摩托车位", "女士车位")
_UNSUPPORTED_LANDMARK_TOKENS = (
    "电梯",
    "楼梯",
    "入口",
    "大门",
    "柱子",
    "充电桩",
    "广告牌",
)

_WS_RE = re.compile(r"[\s\u3000]+")


class ParkingInstructionError(ValueError):
    """The instruction is unsupported, contradictory, or names a target id."""


@dataclass(frozen=True)
class ParkingInstruction:
    """The attributes a parking task may carry, with no scene identity."""

    raw: str
    target_kind: str
    occupancy: str
    side: str
    landmark: str
    landmark_verified: bool = False
    notes: tuple[str, ...] = ()

    def to_metadata(self) -> dict:
        return {
            "raw": self.raw,
            "target_kind": self.target_kind,
            "occupancy": self.occupancy,
            "side": self.side,
            "landmark": self.landmark,
            "landmark_verified": self.landmark_verified,
            "notes": list(self.notes),
        }


def _compact(text: str) -> str:
    return _WS_RE.sub("", text)


def _find_landmark(text: str) -> str:
    if any(token in text for token in _EXIT_TOKENS):
        return LANDMARK_NEAR_EXIT
    for token in _UNSUPPORTED_LANDMARK_TOKENS:
        if token in text:
            raise ParkingInstructionError(
                f"unsupported landmark {token!r}: the scene has no verified "
                "anchor for it"
            )
    return ""


def _find_occupancy(text: str) -> str:
    vacant = any(token in text for token in _VACANT_TOKENS)
    occupied = any(token in text for token in _OCCUPIED_TOKENS)
    if vacant and occupied:
        raise ParkingInstructionError(
            "contradictory occupancy: the instruction asks for both a vacant "
            "and an occupied bay"
        )
    if occupied:
        raise ParkingInstructionError(
            "the instruction asks for an occupied bay; a parking task must "
            "name a vacant bay"
        )
    return OCCUPANCY_VACANT if vacant else OCCUPANCY_UNSPECIFIED


def _find_side(text: str) -> str:
    # An explicit entry phrase ("从车位左侧进入") names the bay side the vehicle
    # enters from, not where the target sits relative to the ego. Masking it
    # keeps the two constraints from being derived from the same words.
    text = _ENTRY_ZH_RE.sub("", text)
    found = []
    if any(token in text for token in _LEFT_TOKENS):
        found.append(SIDE_LEFT)
    if any(token in text for token in _RIGHT_TOKENS):
        found.append(SIDE_RIGHT)
    # A compound 左前方/右前方 is a lateral instruction; the lateral component
    # is what the candidate filter can check, so it wins over the AHEAD token.
    if not found and any(token in text for token in _AHEAD_TOKENS):
        found.append(SIDE_AHEAD)
    if len(found) > 1:
        raise ParkingInstructionError(
            f"contradictory side: the instruction names {found}"
        )
    return found[0] if found else SIDE_UNSPECIFIED


def parse_entry_direction(text: str) -> str:
    """Return the entry direction the user explicitly stated, else ``""``.

    Only forms that literally describe *how to enter* the bay produce a value
    ("从车位后方进入", "enter from the rear"). A target-position phrase such as
    "左侧车位" or "靠近出口" is not an entry direction and returns
    :data:`ENTRY_UNSPECIFIED`, so it can never be copied into the entry
    constraint by a later stage.

    Contradictory explicit forms ("从后方进入，又从左侧进入") raise
    :class:`ParkingInstructionError` instead of silently dropping a user
    constraint; callers must fail closed.
    """

    if type(text) is not str:
        raise ParkingInstructionError(
            f"instruction must be a string, got {type(text).__name__}"
        )
    compact = _compact(text.strip())
    found: set[str] = set()
    for match in _ENTRY_ZH_RE.finditer(compact):
        found.add(_ENTRY_ZH_PLACES[match.group("place")])
    lowered = text.strip()
    for pattern in _ENTRY_EN_RES:
        for match in pattern.finditer(lowered):
            found.add(_ENTRY_EN_PLACES[match.group("place").lower()])
    if len(found) > 1:
        raise ParkingInstructionError(
            f"contradictory entry direction: the instruction names {sorted(found)}"
        )
    return next(iter(found), ENTRY_UNSPECIFIED)


def parse_parking_instruction(text: str) -> ParkingInstruction:
    """Parse one instruction, refusing anything the binding layer cannot check."""

    if type(text) is not str:
        raise ParkingInstructionError(
            f"instruction must be a string, got {type(text).__name__}"
        )
    raw = text.strip()
    if raw == "":
        raise ParkingInstructionError("instruction is blank")
    compact = _compact(raw)

    if "车位" not in compact:
        raise ParkingInstructionError(
            "unsupported target: the instruction must ask for a 车位"
        )
    for token in _UNSUPPORTED_TARGET_TOKENS:
        if token in compact:
            raise ParkingInstructionError(
                f"unsupported parking target {token!r}"
            )
    for pattern in _TARGET_ID_PATTERNS:
        match = pattern.search(compact)
        if match is not None:
            raise ParkingInstructionError(
                "instruction names an explicit target id "
                f"{match.group(0)!r}; candidates must come from scene geometry"
            )

    notes = []
    landmark = _find_landmark(compact)
    if landmark == LANDMARK_NEAR_EXIT:
        notes.append(
            "landmark near_exit is advisory only: no verified exit anchor exists"
        )

    return ParkingInstruction(
        raw=raw,
        target_kind=TARGET_KIND_BAY,
        occupancy=_find_occupancy(compact),
        side=_find_side(compact),
        landmark=landmark,
        landmark_verified=False,
        notes=tuple(notes),
    )
