"""Offline tests for the parking-instruction parser.

The subject is the boundary between a natural-language task and scene identity:
the parser may extract occupancy/side/landmark, but it must never accept a
pre-written bay id or a landmark the scene cannot verify.

Module under test: :mod:`vln.nav.parking_request`.
"""

from __future__ import annotations

import pytest

from vln.nav.parking_request import (
    LANDMARK_NEAR_EXIT,
    OCCUPANCY_UNSPECIFIED,
    OCCUPANCY_VACANT,
    SIDE_AHEAD,
    SIDE_LEFT,
    SIDE_RIGHT,
    SIDE_UNSPECIFIED,
    ENTRY_BACK,
    ENTRY_FRONT,
    ENTRY_LEFT,
    ENTRY_RIGHT,
    ENTRY_UNSPECIFIED,
    ParkingInstructionError,
    parse_entry_direction,
    parse_parking_instruction,
)


def test_natural_instruction_extracts_all_attributes() -> None:
    request = parse_parking_instruction("请将车辆停入右侧靠近出口的空闲车位")

    assert request.occupancy == OCCUPANCY_VACANT
    assert request.side == SIDE_RIGHT
    assert request.landmark == LANDMARK_NEAR_EXIT
    # No exit anchor exists in this project; the landmark stays advisory.
    assert request.landmark_verified is False
    assert request.notes


def test_unspecified_attributes_are_not_invented() -> None:
    request = parse_parking_instruction("请把车停进车位")

    assert request.occupancy == OCCUPANCY_UNSPECIFIED
    assert request.side == SIDE_UNSPECIFIED
    assert request.landmark == ""
    assert request.landmark_verified is False


def test_left_and_ahead_are_parsed() -> None:
    assert parse_parking_instruction("停在左侧的空车位").side == SIDE_LEFT
    assert parse_parking_instruction("停在正前方的空车位").side == SIDE_AHEAD
    assert parse_parking_instruction("停在左前方的空车位").side == SIDE_LEFT


@pytest.mark.parametrize(
    "text",
    [
        "停在已占用的车位",
        "找一个有车的车位",
        "停在左侧右侧的车位",
    ],
)
def test_contradictory_instructions_are_refused(text: str) -> None:
    with pytest.raises(ParkingInstructionError):
        parse_parking_instruction(text)


@pytest.mark.parametrize(
    "text",
    [
        "去充电车位",
        "停在残疾人车位",
        "停在靠近电梯的车位",
        "停在入口旁边的车位",
    ],
)
def test_unsupported_target_or_landmark_is_refused(text: str) -> None:
    with pytest.raises(ParkingInstructionError):
        parse_parking_instruction(text)


@pytest.mark.parametrize(
    "text",
    [
        "停在B03车位",
        "停在3号车位",
        "停入车位03",
        "把车停到车位编号12",
    ],
)
def test_explicit_target_id_is_refused(text: str) -> None:
    with pytest.raises(ParkingInstructionError):
        parse_parking_instruction(text)


@pytest.mark.parametrize("text", ["", "   ", "请向前行驶", "打开车门"])
def test_non_parking_instruction_is_refused(text: str) -> None:
    with pytest.raises(ParkingInstructionError):
        parse_parking_instruction(text)


def test_non_string_is_refused() -> None:
    with pytest.raises(ParkingInstructionError):
        parse_parking_instruction(None)  # type: ignore[arg-type]


def test_metadata_is_serialisable_and_keeps_raw_text() -> None:
    request = parse_parking_instruction("停在左侧的空车位")
    meta = request.to_metadata()

    assert meta["raw"] == "停在左侧的空车位"
    assert meta["occupancy"] == OCCUPANCY_VACANT
    assert meta["side"] == SIDE_LEFT
    assert meta["landmark"] == ""
    assert meta["landmark_verified"] is False


# ---------------------------------------------------------------------------
# Entry direction is separate from the target's relative position
# ---------------------------------------------------------------------------


def test_target_position_is_not_an_entry_direction() -> None:
    for text in (
        "停入左侧车位",
        "停入右侧的空闲车位",
        "请将车辆停入左侧靠近出口的空闲车位",
        "停入前方空车位",
    ):
        assert parse_entry_direction(text) == ENTRY_UNSPECIFIED


def test_explicit_entry_direction_is_parsed() -> None:
    assert parse_entry_direction("从车位后方进入") == ENTRY_BACK
    assert parse_entry_direction("从车位左侧进入") == ENTRY_LEFT
    assert parse_entry_direction("从右侧驶入车位") == ENTRY_RIGHT
    assert parse_entry_direction("从车头方向开进车位") == ENTRY_FRONT


def test_target_position_and_entry_direction_coexist() -> None:
    assert parse_entry_direction("停入左侧车位，从车位后方进入") == ENTRY_BACK


def test_english_entry_direction_is_parsed() -> None:
    assert (
        parse_entry_direction("please park in the left bay and enter from the rear")
        == ENTRY_BACK
    )
    assert (
        parse_entry_direction("enter from the right side of the bay")
        == ENTRY_RIGHT
    )


def test_contradictory_entry_directions_fail_closed() -> None:
    with pytest.raises(ParkingInstructionError):
        parse_entry_direction("从车位后方进入，同时从左侧进入")
