"""CAP-18.03-01-FIX-01: independent CARLA depth encoding oracle tests.

The oracle is written directly from CARLA's official definition:

    normalized = (R + G*256 + B*65536) / (256**3 - 1)
    depth_m    = 1000 * normalized

Fixtures are built from the official channel order, not from the production
decoder's internal convention.  The old swapped-byte implementation fails the
asymmetric R/B cases.
"""

from __future__ import annotations

import pytest

from vln.carla.viewpoint_planning import (
    DEPTH_BUFFER_INVALID,
    DEPTH_NOT_AVAILABLE,
    DEPTH_OUT_OF_IMAGE,
    DEPTH_SATURATED_FAR,
    DEPTH_VALID,
    DEPTH_ZERO,
    CameraModel,
    TargetPoint,
    decode_depth_meters,
    decode_depth_normalized,
    decode_depth_sample,
    evaluate_actual_view,
)

DENOMINATOR = 256 ** 3 - 1


def _bgra(code: int, *, alpha: int = 255) -> bytes:
    """Official BGRA bytes: R=low (byte 2), G=middle, B=high (byte 0)."""
    return bytes(
        [
            (code >> 16) & 0xFF,  # B = most significant
            (code >> 8) & 0xFF,   # G
            code & 0xFF,          # R = least significant
            alpha & 0xFF,
        ]
    )


def _code_for_meters(meters: float) -> int:
    normalized = meters / 1000.0
    return int(round(normalized * DENOMINATOR))


@pytest.mark.parametrize(
    "red,green,blue",
    (
        (1, 0, 0),
        (0, 1, 0),
        (0, 0, 1),
        (0x12, 0x34, 0x56),
    ),
)
def test_official_channel_order(red, green, blue) -> None:
    code = red + green * 256 + blue * 65536
    sample = decode_depth_sample(_bgra(code), 1, 1, 0, 0)
    assert sample.status == DEPTH_VALID
    assert sample.code_24bit == code
    assert sample.normalized == pytest.approx(code / DENOMINATOR, abs=1e-12)
    assert sample.depth_m == pytest.approx(code / DENOMINATOR * 1000.0, abs=1e-9)


def test_swapped_byte_order_would_fail_asymmetric_r_b() -> None:
    # R=1, B=0.  Official depth code is 1; the old B+G*256+R*65536 decoder
    # would return 65536.
    official = 1
    raw = _bgra(official)
    assert decode_depth_sample(raw, 1, 1, 0, 0).code_24bit == official
    swapped = raw[0] + raw[1] * 256 + raw[2] * 65536
    assert swapped != official


def test_alpha_is_ignored() -> None:
    code = _code_for_meters(12.5)
    values = [
        decode_depth_normalized(_bgra(code, alpha=a), 1, 1, 0, 0)
        for a in (0, 1, 128, 255)
    ]
    assert all(value == pytest.approx(values[0]) for value in values)
    assert values[0] == pytest.approx(code / DENOMINATOR, abs=1e-12)


@pytest.mark.parametrize(
    "meters", (0.5, 5.0, 10.0, 25.0, 999.0)
)
def test_near_mid_far_metric_decoding(meters) -> None:
    code = _code_for_meters(meters)
    decoded = decode_depth_meters(_bgra(code), 1, 1, 0, 0)
    assert decoded == pytest.approx(meters, abs=0.001)


def test_zero_and_far_clip_are_not_valid_depth() -> None:
    zero = decode_depth_sample(_bgra(0), 1, 1, 0, 0)
    assert zero.status == DEPTH_ZERO
    assert zero.valid is False
    assert decode_depth_normalized(_bgra(0), 1, 1, 0, 0) is None

    far = decode_depth_sample(_bgra(DENOMINATOR), 1, 1, 0, 0)
    assert far.status == DEPTH_SATURATED_FAR
    assert far.valid is False
    assert decode_depth_normalized(_bgra(DENOMINATOR), 1, 1, 0, 0) is None


def test_invalid_buffer_and_coordinates_are_explicit() -> None:
    short = decode_depth_sample(b"\x00\x00\x00", 1, 1, 0, 0)
    assert short.status == DEPTH_BUFFER_INVALID

    padded = decode_depth_sample(_bgra(1000) + b"\x00", 1, 1, 0, 0)
    assert padded.status == DEPTH_BUFFER_INVALID

    outside = decode_depth_sample(_bgra(1000), 1, 1, 1, 0)
    assert outside.status == DEPTH_OUT_OF_IMAGE

    missing = decode_depth_sample(None, 1, 1, 0, 0)
    assert missing.status == DEPTH_NOT_AVAILABLE


def test_multi_pixel_row_and_coordinate_mapping() -> None:
    codes = [
        _code_for_meters(1.0),
        _code_for_meters(2.0),
        _code_for_meters(3.0),
        _code_for_meters(4.0),
    ]
    raw = b"".join(_bgra(code) for code in codes)
    decoded = [
        decode_depth_meters(raw, 2, 2, u, v)
        for v in range(2)
        for u in range(2)
    ]
    assert decoded == pytest.approx([1.0, 2.0, 3.0, 4.0], abs=0.001)


def test_one_meter_pixel_is_valid_without_a_fixed_minimum_cutoff() -> None:
    # The previous 0.005 normalized cutoff would reject a 1 m pixel.
    sample = decode_depth_sample(
        _bgra(_code_for_meters(1.0)), 1, 1, 0, 0
    )
    assert sample.status == DEPTH_VALID
    assert sample.depth_m == pytest.approx(1.0, abs=0.001)


def _camera() -> CameraModel:
    return CameraModel(width=100, height=50, hfov_deg=90.0)


def _transform() -> dict:
    return {
        "x": 0.0,
        "y": 0.0,
        "z": 1.0,
        "yaw_deg": 0.0,
        "pitch_deg": 0.0,
        "roll_deg": 0.0,
    }


def test_invalid_depth_never_produces_observed_coverage() -> None:
    camera = _camera()
    target = TargetPoint("center", 10.0, 0.0, 1.0)
    raw = _bgra(0) * (camera.width * camera.height)
    coverage = evaluate_actual_view(
        viewpoint_id="v0",
        scene_id="scene:test",
        camera_model=camera,
        camera_transform=_transform(),
        frame=1,
        timestamp_utc="2026-12-08T00:00:00+00:00",
        sensor_type="sensor.camera.depth",
        depth_raw_bgra=raw,
        targets=(target,),
        los_callback=lambda transform, target: {"occluded": False},
    )
    assert coverage.observed_cell_ids == ()
    assert coverage.depth_invalid_cell_ids == ("center",)
    assert coverage.records[0]["depth_status"] == DEPTH_ZERO


def test_valid_depth_plus_clear_los_is_observed_one_meter_away() -> None:
    camera = _camera()
    target = TargetPoint("center", 1.0, 0.0, 1.0)
    raw = _bgra(_code_for_meters(1.0)) * (camera.width * camera.height)
    coverage = evaluate_actual_view(
        viewpoint_id="v0",
        scene_id="scene:test",
        camera_model=camera,
        camera_transform=_transform(),
        frame=1,
        timestamp_utc="2026-12-08T00:00:00+00:00",
        sensor_type="sensor.camera.depth",
        depth_raw_bgra=raw,
        targets=(target,),
        los_callback=lambda transform, target: {"occluded": False},
    )
    assert coverage.observed_cell_ids == ("center",)
    assert coverage.records[0]["depth_status"] == DEPTH_VALID
    assert coverage.records[0]["depth_m"] == pytest.approx(1.0, abs=0.001)


def test_saturated_far_depth_is_not_observed() -> None:
    camera = _camera()
    target = TargetPoint("center", 10.0, 0.0, 1.0)
    raw = _bgra(DENOMINATOR) * (camera.width * camera.height)
    coverage = evaluate_actual_view(
        viewpoint_id="v0",
        scene_id="scene:test",
        camera_model=camera,
        camera_transform=_transform(),
        frame=1,
        timestamp_utc="2026-12-08T00:00:00+00:00",
        sensor_type="sensor.camera.depth",
        depth_raw_bgra=raw,
        targets=(target,),
        los_callback=lambda transform, target: {"occluded": False},
    )
    assert coverage.observed_cell_ids == ()
    assert coverage.records[0]["depth_status"] == DEPTH_SATURATED_FAR