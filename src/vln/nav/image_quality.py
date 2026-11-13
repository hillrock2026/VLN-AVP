"""Pure-Python image-quality metrics for parking occupancy evidence.

The CARLA runtime used for the real parking runs has neither NumPy nor Pillow,
so the metrics here are computed from the tightly packed RGB buffer that the
camera already produced. The functions are deterministic and dependency-free.

Metrics are split into two layers:

* :class:`ImageQualityMetrics` - raw measurements (brightness distribution,
  contrast, dynamic range, texture, valid-pixel ratio).
* :func:`evaluate_image_quality` - hard pass/fail gates plus an informational
  score. A high score can never cancel a hard defect; callers must use
  ``status``/``reason_codes`` for acceptance, not ``score``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence

__all__ = [
    "IMAGE_QUALITY_PASS",
    "IMAGE_QUALITY_FAIL",
    "REASON_ROI_TOO_SMALL",
    "REASON_NEAR_BLACK",
    "REASON_OVEREXPOSED",
    "REASON_LOW_VALID_PIXELS",
    "REASON_LOW_DYNAMIC_RANGE",
    "REASON_NO_STRUCTURE",
    "ImageQualityMetrics",
    "ImageQualityDecision",
    "analyze_image_quality",
    "evaluate_image_quality",
]

IMAGE_QUALITY_PASS = "PASS"
IMAGE_QUALITY_FAIL = "FAIL"

REASON_ROI_TOO_SMALL = "ROI_TOO_SMALL"
REASON_NEAR_BLACK = "NEAR_BLACK"
REASON_OVEREXPOSED = "OVEREXPOSED"
REASON_LOW_VALID_PIXELS = "LOW_VALID_PIXELS"
REASON_LOW_DYNAMIC_RANGE = "LOW_DYNAMIC_RANGE"
REASON_NO_STRUCTURE = "NO_STRUCTURE"

_VALID_LUMA_MIN = 8
_DARK_LUMA_MAX = 8
_BRIGHT_LUMA_MIN = 247
_EDGE_DIFF_MIN = 16

# Hard gates. They are deliberately conservative: a frame that cannot support a
# VACANT conclusion is rejected instead of being treated as empty.
_NEAR_BLACK_P95 = 18.0
_NEAR_BLACK_VALID = 0.60
_NEAR_BLACK_MEAN = 5.0
_NEAR_BLACK_VALID_FLOOR = 0.25
_LOW_VALID_RATIO_TARGET = 0.50
_LOW_VALID_RATIO_FULL = 0.55
_OVEREXPOSED_BRIGHT = 0.75
_OVEREXPOSED_STD = 12.0
_OVEREXPOSED_P05 = 235.0
_LOW_RANGE = 12.0
_LOW_RANGE_GRADIENT = 1.2
_MIN_STRUCTURE_GRADIENT = 0.6
_MIN_ROI_SIDE = 8


@dataclass(frozen=True)
class ImageQualityMetrics:
    width: int
    height: int
    roi: tuple[int, int, int, int]
    sample_step: int
    sample_count: int
    mean_luma: float
    std_luma: float
    p05: float
    p50: float
    p95: float
    dynamic_range: float
    dark_fraction: float
    bright_fraction: float
    valid_pixel_ratio: float
    mean_abs_gradient: float
    edge_fraction: float
    min_luma: int
    max_luma: int

    def to_metadata(self) -> dict:
        return {
            "width": self.width,
            "height": self.height,
            "roi": list(self.roi),
            "roi_width": self.roi[2] - self.roi[0],
            "roi_height": self.roi[3] - self.roi[1],
            "sample_step": self.sample_step,
            "sample_count": self.sample_count,
            "mean_luma": round(self.mean_luma, 3),
            "std_luma": round(self.std_luma, 3),
            "p05": round(self.p05, 3),
            "p50": round(self.p50, 3),
            "p95": round(self.p95, 3),
            "dynamic_range": round(self.dynamic_range, 3),
            "dark_fraction": round(self.dark_fraction, 6),
            "bright_fraction": round(self.bright_fraction, 6),
            "valid_pixel_ratio": round(self.valid_pixel_ratio, 6),
            "mean_abs_gradient": round(self.mean_abs_gradient, 3),
            "edge_fraction": round(self.edge_fraction, 6),
            "min_luma": self.min_luma,
            "max_luma": self.max_luma,
        }


@dataclass(frozen=True)
class ImageQualityDecision:
    status: str
    reason_codes: tuple[str, ...]
    score: float
    profile: str
    metrics: ImageQualityMetrics

    def to_metadata(self) -> dict:
        return {
            "status": self.status,
            "reason_codes": list(self.reason_codes),
            "score": round(self.score, 4),
            "profile": self.profile,
            "metrics": self.metrics.to_metadata(),
        }


def _clamp_roi(
    roi: Optional[Sequence[float]], width: int, height: int
) -> tuple[int, int, int, int]:
    if roi is None:
        return (0, 0, width, height)
    if len(roi) != 4:
        raise ValueError("roi must be four numbers")
    values = [float(value) for value in roi]
    if not all(math.isfinite(value) for value in values):
        raise ValueError("roi values must be finite")
    x0, y0, x1, y1 = values
    left = max(0, min(width, int(math.floor(x0))))
    top = max(0, min(height, int(math.floor(y0))))
    right = max(0, min(width, int(math.ceil(x1))))
    bottom = max(0, min(height, int(math.ceil(y1))))
    if right <= left or bottom <= top:
        raise ValueError("roi is empty after clamping")
    return (left, top, right, bottom)


def _percentile(histogram: Sequence[int], total: int, fraction: float) -> float:
    if total <= 0:
        return 0.0
    target = max(1, int(math.ceil(total * fraction)))
    running = 0
    for value, count in enumerate(histogram):
        running += count
        if running >= target:
            return float(value)
    return 255.0


def _point_in_polygon(
    polygon: Sequence[tuple[float, float]], x: float, y: float
) -> bool:
    inside = False
    count = len(polygon)
    for index in range(count):
        x0, y0 = polygon[index]
        x1, y1 = polygon[(index + 1) % count]
        if (y0 > y) != (y1 > y):
            cross_x = x0 + (y - y0) * (x1 - x0) / (y1 - y0)
            if x < cross_x:
                inside = not inside
    return inside


def _inside_any(
    polygons: Sequence[Sequence[tuple[float, float]]], x: float, y: float
) -> bool:
    return any(_point_in_polygon(polygon, x, y) for polygon in polygons)


def analyze_image_quality(
    rgb: bytes,
    width: int,
    height: int,
    *,
    roi: Optional[Sequence[float]] = None,
    sample_step: int = 1,
    mask_polygons: Optional[Sequence[Sequence[tuple[float, float]]]] = None,
) -> ImageQualityMetrics:
    """Measure one RGB buffer, optionally restricted to a target ROI.

    ``mask_polygons`` restricts the measurement further to the union of the
    given image-space polygons. CAP-10B-01C uses it to keep the parking
    surface, occupancy-critical interior, boundary band and upper volume as
    separate measurements instead of one aggregate ROI score.
    """

    if type(width) is not int or type(height) is not int or width < 1 or height < 1:
        raise ValueError("width and height must be positive integers")
    if not isinstance(rgb, (bytes, bytearray, memoryview)):
        raise ValueError("rgb must be a bytes-like RGB buffer")
    if len(rgb) != width * height * 3:
        raise ValueError(
            f"rgb length {len(rgb)} does not match {width}x{height}x3"
        )
    if type(sample_step) is not int or sample_step < 1:
        raise ValueError("sample_step must be a positive integer")

    polygons: list[tuple[tuple[float, float], ...]] = []
    if mask_polygons is not None:
        for index, polygon in enumerate(mask_polygons):
            if len(polygon) < 3:
                raise ValueError(f"mask_polygons[{index}] needs three points")
            points = tuple(
                (float(point[0]), float(point[1])) for point in polygon
            )
            if not all(
                math.isfinite(value) for point in points for value in point
            ):
                raise ValueError(
                    f"mask_polygons[{index}] values must be finite"
                )
            polygons.append(points)

    left, top, right, bottom = _clamp_roi(roi, width, height)
    data = memoryview(rgb)

    histogram = [0] * 256
    count = 0
    total = 0.0
    total_sq = 0.0
    dark = 0
    bright = 0
    valid = 0
    gradient_sum = 0.0
    gradient_count = 0
    edge_count = 0
    min_luma = 255
    max_luma = 0

    previous_row: dict[int, int] = {}
    for y in range(top, bottom, sample_step):
        row: dict[int, int] = {}
        previous: Optional[int] = None
        for x in range(left, right, sample_step):
            if polygons and not _inside_any(polygons, x + 0.5, y + 0.5):
                continue
            index = 3 * (y * width + x)
            r = data[index]
            g = data[index + 1]
            b = data[index + 2]
            luma = (299 * r + 587 * g + 114 * b) // 1000
            row[x] = luma
            histogram[luma] += 1
            count += 1
            total += luma
            total_sq += luma * luma
            if luma < _DARK_LUMA_MAX:
                dark += 1
            if luma > _BRIGHT_LUMA_MIN:
                bright += 1
            if luma >= _VALID_LUMA_MIN:
                valid += 1
            if luma < min_luma:
                min_luma = luma
            if luma > max_luma:
                max_luma = luma

            if previous is not None:
                difference = abs(luma - previous)
                gradient_sum += difference
                gradient_count += 1
                if difference >= _EDGE_DIFF_MIN:
                    edge_count += 1
            above = previous_row.get(x)
            if above is not None:
                difference = abs(luma - above)
                gradient_sum += difference
                gradient_count += 1
                if difference >= _EDGE_DIFF_MIN:
                    edge_count += 1
            previous = luma
        previous_row = row

    mean = total / count if count else 0.0
    variance = max(0.0, total_sq / count - mean * mean) if count else 0.0
    p05 = _percentile(histogram, count, 0.05)
    p50 = _percentile(histogram, count, 0.50)
    p95 = _percentile(histogram, count, 0.95)
    return ImageQualityMetrics(
        width=width,
        height=height,
        roi=(left, top, right, bottom),
        sample_step=sample_step,
        sample_count=count,
        mean_luma=mean,
        std_luma=math.sqrt(variance),
        p05=p05,
        p50=p50,
        p95=p95,
        dynamic_range=p95 - p05,
        dark_fraction=dark / count if count else 0.0,
        bright_fraction=bright / count if count else 0.0,
        valid_pixel_ratio=valid / count if count else 0.0,
        mean_abs_gradient=(gradient_sum / gradient_count) if gradient_count else 0.0,
        edge_fraction=(edge_count / gradient_count) if gradient_count else 0.0,
        min_luma=min_luma,
        max_luma=max_luma,
    )


def _score(metrics: ImageQualityMetrics) -> float:
    valid = min(metrics.valid_pixel_ratio / 0.95, 1.0)
    contrast = min(metrics.dynamic_range / 80.0, 1.0)
    texture = min(metrics.mean_abs_gradient / 4.0, 1.0)
    balance = 1.0 - min(abs(metrics.mean_luma - 85.0) / 85.0, 1.0)
    return max(0.0, min(1.0, 0.35 * valid + 0.25 * contrast + 0.25 * texture + 0.15 * balance))


def evaluate_image_quality(
    metrics: ImageQualityMetrics, *, profile: str = "target"
) -> ImageQualityDecision:
    """Apply hard gates. ``profile`` selects the ROI/full-frame valid ratio."""

    if profile not in {"target", "full"}:
        raise ValueError("profile must be 'target' or 'full'")

    reasons: list[str] = []
    roi_width = metrics.roi[2] - metrics.roi[0]
    roi_height = metrics.roi[3] - metrics.roi[1]
    if roi_width < _MIN_ROI_SIDE or roi_height < _MIN_ROI_SIDE:
        reasons.append(REASON_ROI_TOO_SMALL)

    valid_floor = (
        _LOW_VALID_RATIO_TARGET if profile == "target" else _LOW_VALID_RATIO_FULL
    )
    if metrics.valid_pixel_ratio < valid_floor:
        reasons.append(REASON_LOW_VALID_PIXELS)
    if (
        metrics.mean_luma < _NEAR_BLACK_MEAN
        or (
            metrics.p95 < _NEAR_BLACK_P95
            and metrics.valid_pixel_ratio < _NEAR_BLACK_VALID
        )
        or metrics.valid_pixel_ratio < _NEAR_BLACK_VALID_FLOOR
    ):
        reasons.append(REASON_NEAR_BLACK)
    if (
        (metrics.bright_fraction > _OVEREXPOSED_BRIGHT and metrics.std_luma < _OVEREXPOSED_STD)
        or metrics.p05 > _OVEREXPOSED_P05
    ):
        reasons.append(REASON_OVEREXPOSED)
    if (
        metrics.dynamic_range < _LOW_RANGE
        and metrics.mean_abs_gradient < _LOW_RANGE_GRADIENT
    ):
        reasons.append(REASON_LOW_DYNAMIC_RANGE)
    if metrics.mean_abs_gradient < _MIN_STRUCTURE_GRADIENT:
        reasons.append(REASON_NO_STRUCTURE)

    unique = tuple(dict.fromkeys(reasons))
    status = IMAGE_QUALITY_FAIL if unique else IMAGE_QUALITY_PASS
    return ImageQualityDecision(
        status=status,
        reason_codes=unique,
        score=0.0 if unique else _score(metrics),
        profile=profile,
        metrics=metrics,
    )
