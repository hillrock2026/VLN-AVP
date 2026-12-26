"""CAP-10B-01B image-quality gates for parking occupancy evidence."""

from __future__ import annotations

from vln.nav.binding_recovery import (
    ACCEPTANCE_ACCEPTED,
    ACCEPTANCE_EXCLUDED,
    IDENTITY_CONFIRMED,
    OBSERVABILITY_DEGRADED,
    OBSERVABILITY_OBSERVABLE,
    VISIBILITY_OCCLUDED,
    VISIBILITY_PARTIALLY_VISIBLE,
    VISIBILITY_VISIBLE,
    assess_evidence_acceptance,
)
from vln.nav.image_quality import (
    IMAGE_QUALITY_FAIL,
    IMAGE_QUALITY_PASS,
    REASON_LOW_DYNAMIC_RANGE,
    REASON_NEAR_BLACK,
    REASON_NO_STRUCTURE,
    REASON_OVEREXPOSED,
    REASON_ROI_TOO_SMALL,
    analyze_image_quality,
    evaluate_image_quality,
)

WIDTH = 64
HEIGHT = 64


def _clamp(value: float) -> int:
    return max(0, min(255, int(round(value))))


def _textured_pixel(x: int, y: int) -> int:
    base = 40 + (x * 3 + y * 2) % 120
    checker = 24 if ((x // 4 + y // 4) % 2 == 0) else 0
    return base + checker


def _image_pixels(kind: str) -> bytes:
    values = bytearray()
    for y in range(HEIGHT):
        for x in range(WIDTH):
            base = _textured_pixel(x, y)
            if kind == "normal":
                value = base
            elif kind == "shadow":
                value = base * 0.35
            elif kind == "low_light":
                value = base * 0.20
            elif kind == "near_black":
                value = base * 0.03
            elif kind == "overexposed":
                value = 250 + (5 if ((x // 4 + y // 4) % 2 == 0) else -5)
            elif kind == "low_contrast":
                value = 120
            elif kind == "backlit":
                vertical = 200.0 - 170.0 * (y / (HEIGHT - 1))
                value = vertical + (12 if ((x // 4 + y // 4) % 2 == 0) else -8)
            else:
                raise ValueError(kind)
            channel = _clamp(value)
            values.extend((channel, channel, channel))
    return bytes(values)


def _decision(kind: str, *, profile: str = "target"):
    metrics = analyze_image_quality(
        _image_pixels(kind), WIDTH, HEIGHT, sample_step=1
    )
    return evaluate_image_quality(metrics, profile=profile)


def test_near_black_is_rejected() -> None:
    decision = _decision("near_black")
    assert decision.status == IMAGE_QUALITY_FAIL
    assert REASON_NEAR_BLACK in decision.reason_codes
    assert decision.score == 0.0


def test_normal_shadow_is_not_rejected() -> None:
    decision = _decision("shadow")
    assert decision.status == IMAGE_QUALITY_PASS
    assert decision.score > 0.0


def test_low_light_but_visible_is_not_rejected() -> None:
    decision = _decision("low_light")
    assert decision.status == IMAGE_QUALITY_PASS


def test_backlit_structure_is_accepted() -> None:
    decision = _decision("backlit")
    assert decision.status == IMAGE_QUALITY_PASS


def test_overexposed_is_rejected() -> None:
    decision = _decision("overexposed")
    assert decision.status == IMAGE_QUALITY_FAIL
    assert REASON_OVEREXPOSED in decision.reason_codes


def test_low_contrast_is_rejected() -> None:
    decision = _decision("low_contrast")
    assert decision.status == IMAGE_QUALITY_FAIL
    assert REASON_LOW_DYNAMIC_RANGE in decision.reason_codes
    assert REASON_NO_STRUCTURE in decision.reason_codes


def test_too_small_roi_is_rejected() -> None:
    metrics = analyze_image_quality(
        _image_pixels("normal"),
        WIDTH,
        HEIGHT,
        roi=(10, 10, 14, 14),
        sample_step=1,
    )
    decision = evaluate_image_quality(metrics, profile="target")
    assert decision.status == IMAGE_QUALITY_FAIL
    assert REASON_ROI_TOO_SMALL in decision.reason_codes


def test_severe_occlusion_cannot_be_masked_by_high_quality_score() -> None:
    decision = _decision("normal")
    assert decision.status == IMAGE_QUALITY_PASS
    assert decision.score > 0.8
    acceptance = assess_evidence_acceptance(
        occupancy="vacant",
        identity_status=IDENTITY_CONFIRMED,
        all_corners_in_frame=True,
        image_quality_status=decision.status,
        image_quality_reasons=decision.reason_codes,
        intrusion_3d_ratio=0.40,
    )
    assert acceptance.target_visibility == VISIBILITY_OCCLUDED
    assert acceptance.acceptance_status == ACCEPTANCE_EXCLUDED


def test_neighbor_overlap_blocks_vacant_but_not_occupied() -> None:
    decision = _decision("normal")
    vacant = assess_evidence_acceptance(
        occupancy="vacant",
        identity_status=IDENTITY_CONFIRMED,
        all_corners_in_frame=True,
        image_quality_status=decision.status,
        image_quality_reasons=decision.reason_codes,
        visual_overlap_2d_ratio=0.20,
    )
    occupied = assess_evidence_acceptance(
        occupancy="occupied",
        identity_status=IDENTITY_CONFIRMED,
        all_corners_in_frame=True,
        image_quality_status=decision.status,
        image_quality_reasons=decision.reason_codes,
        visual_overlap_2d_ratio=0.20,
    )
    assert vacant.target_visibility == VISIBILITY_PARTIALLY_VISIBLE
    assert vacant.occupancy_observability == OBSERVABILITY_DEGRADED
    assert vacant.acceptance_status == ACCEPTANCE_EXCLUDED
    assert occupied.acceptance_status == ACCEPTANCE_ACCEPTED


def test_unknown_occlusion_is_not_assumed_clear() -> None:
    decision = _decision("normal")
    acceptance = assess_evidence_acceptance(
        occupancy="vacant",
        identity_status=IDENTITY_CONFIRMED,
        all_corners_in_frame=True,
        image_quality_status=decision.status,
        image_quality_reasons=decision.reason_codes,
        occluder_unknown=True,
    )
    assert acceptance.target_visibility == VISIBILITY_PARTIALLY_VISIBLE
    assert acceptance.acceptance_status == ACCEPTANCE_EXCLUDED


def test_clear_visible_vacant_is_accepted() -> None:
    decision = _decision("normal")
    acceptance = assess_evidence_acceptance(
        occupancy="vacant",
        identity_status=IDENTITY_CONFIRMED,
        all_corners_in_frame=True,
        image_quality_status=decision.status,
        image_quality_reasons=decision.reason_codes,
    )
    assert acceptance.target_visibility == VISIBILITY_VISIBLE
    assert acceptance.occupancy_observability == OBSERVABILITY_OBSERVABLE
    assert acceptance.acceptance_status == ACCEPTANCE_ACCEPTED


def test_metrics_keep_raw_values_not_only_a_score() -> None:
    metrics = analyze_image_quality(
        _image_pixels("normal"), WIDTH, HEIGHT, sample_step=1
    )
    payload = metrics.to_metadata()
    for key in (
        "mean_luma",
        "std_luma",
        "p05",
        "p95",
        "dynamic_range",
        "valid_pixel_ratio",
        "mean_abs_gradient",
        "edge_fraction",
    ):
        assert key in payload
