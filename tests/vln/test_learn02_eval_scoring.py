"""Offline parsing/scoring tests for LEARN-02 evaluation (no model calls)."""

from __future__ import annotations

import sys
from pathlib import Path

SCRIPTS = Path(__file__).resolve().parents[2] / "scripts"
sys.path.insert(0, str(SCRIPTS))

from learn02_common import parse_output, score_sample  # noqa: E402


def _sample() -> dict:
    return {
        "sample_id": "synthetic",
        "targets": [
            {
                "bay_id": "bay11",
                "label": "A",
                "role": "REQUESTED_TARGET",
                "gt": {"gt_occupancy": "VACANT"},
            },
            {
                "bay_id": "bay03",
                "label": "B",
                "role": "ADJACENT_CANDIDATE",
                "gt": {"gt_occupancy": "OCCUPIED"},
            },
        ],
    }


def test_binding_output_scores_target_and_adjacent() -> None:
    score = score_sample(_sample(), "A: 空闲\nB: 占用\nSelected: A")
    assert score["target_gt"] == "VACANT"
    assert score["target_pred"] == "VACANT"
    assert score["target_correct"] is True
    assert score["identity_correct"] is True
    assert score["adjacent_correct"] is True
    assert score["schema_valid"] is True


def test_wrong_target_is_false_occupied_and_adjacent_regression() -> None:
    score = score_sample(_sample(), "A: 占用\nB: 空闲\nSelected: A")
    assert score["target_pred"] == "OCCUPIED"
    assert score["target_correct"] is False
    assert score["adjacent_correct"] is False


def test_missing_schema_is_rejected_but_parsed_text_kept() -> None:
    score = score_sample(_sample(), "The image looks empty.")
    assert score["schema_valid"] is False
    assert score["target_pred"] is None
    assert score["raw_output"].startswith("The image")


def test_verification_fields_are_parsed() -> None:
    parsed = parse_output(
        "Decision: PROPOSE_SAFE_STOP\nA: 占用\n边界: 清晰\n遮挡: 无\n证据: 充分\nSelected: 无法确定"
    )
    assert parsed["labels"] == {"A": "OCCUPIED"}
    assert parsed["selected_label"] == "UNKNOWN"
    assert parsed["evidence_sufficiency"] == "SUFFICIENT"
