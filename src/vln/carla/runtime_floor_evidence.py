"""Runtime floor evidence built from real per-cell ground ray measurements.

The production target-region capture already casts one downward
``world.cast_ray`` ground probe per grid cell and records, per cell, a
``ground_query`` result: whether an attributed static object was hit inside
the measured ground band, the measured ground z, the query id and the
timestamp. This module turns those real measurements into:

* a :class:`RuntimeFloorMeasurement` (what was measured, where, when);
* an :class:`EnvelopeFloorAssessment` restricted to the exact CAP-15-05-01
  final parking envelope cells.

The only pass state is ``CLEAR``: every envelope cell must carry a valid,
attributed ground measurement from the same capture. Non-ground hits are
``BLOCKED``. Missing, stale, unattributable, errored or partially covered
measurements stay ``UNKNOWN``. Nothing here imports CARLA, derives a floor
from static geometry or from "the ray returned no echo".
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Iterable, Mapping, Optional, Sequence

from vln.carla.north_w6_required_region_capture import (
    GROUND_HEIGHT_TOLERANCE_M,
    GROUND_INVALID,
    GROUND_VALID,
)

__all__ = [
    "ENVELOPE_FLOOR_BLOCKED",
    "ENVELOPE_FLOOR_CLEAR",
    "ENVELOPE_FLOOR_UNKNOWN",
    "FLOOR_CELL_HEIGHT_ANOMALY",
    "FLOOR_CELL_INVALID",
    "FLOOR_CELL_MEASURED",
    "FLOOR_CELL_NO_ECHO",
    "FLOOR_CELL_NON_GROUND_HIT",
    "FLOOR_CELL_NON_GROUND_OCCUPIED",
    "FLOOR_CELL_UNATTRIBUTED",
    "FLOOR_CELL_UNMEASURED",
    "EnvelopeFloorAssessment",
    "FloorCellSample",
    "RuntimeFloorMeasurement",
    "assess_envelope_floor",
    "build_floor_measurement_from_capture",
]

MEASUREMENT_SCHEMA = "vln.carla.runtime_floor_measurement.v1"
ASSESSMENT_SCHEMA = "vln.carla.envelope_floor_assessment.v1"

#: Per-envelope-cell floor verdicts.
FLOOR_CELL_MEASURED = "MEASURED_GROUND"
FLOOR_CELL_UNMEASURED = "UNMEASURED"
FLOOR_CELL_NO_ECHO = "NO_ECHO"
FLOOR_CELL_NON_GROUND_HIT = "NON_GROUND_HIT"
FLOOR_CELL_NON_GROUND_OCCUPIED = "NON_GROUND_OCCUPIED_CELL"
FLOOR_CELL_UNATTRIBUTED = "UNATTRIBUTED_GROUND_HIT"
FLOOR_CELL_HEIGHT_ANOMALY = "GROUND_HEIGHT_ANOMALY"
FLOOR_CELL_INVALID = "INVALID_MEASUREMENT"

#: Envelope-level floor verdicts.
ENVELOPE_FLOOR_CLEAR = "CLEAR"
ENVELOPE_FLOOR_BLOCKED = "BLOCKED"
ENVELOPE_FLOOR_UNKNOWN = "UNKNOWN"

_NON_GROUND_CAUSES = frozenset({"HIT_OUTSIDE_GROUND_BAND"})


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _cell_id(ix: int, iy: int) -> str:
    return f"x{ix}_y{iy}"


@dataclass(frozen=True)
class FloorCellSample:
    """One cell's real ground probe result."""

    ix: int
    iy: int
    x_m: float
    y_m: float
    status: str
    cause: Optional[str]
    ground_z_m: Optional[float]
    query_id: str
    timestamp_utc: str
    hit_count: int = 0
    attributed_hit_count: int = 0

    def __post_init__(self) -> None:
        if type(self.ix) is not int or type(self.iy) is not int:
            raise ValueError("cell indices must be ints")
        if self.status not in (GROUND_VALID, GROUND_INVALID):
            raise ValueError(f"unknown ground query status {self.status!r}")
        if not isinstance(self.query_id, str) or not self.query_id.strip():
            raise ValueError("query_id must be non-blank")
        if not isinstance(self.timestamp_utc, str) or not self.timestamp_utc.strip():
            raise ValueError("timestamp_utc must be non-blank")
        if self.ground_z_m is not None:
            _finite(self.ground_z_m, "ground_z_m")
        if self.status == GROUND_VALID and self.ground_z_m is None:
            raise ValueError("a valid ground measurement needs ground_z_m")

    @property
    def valid(self) -> bool:
        return self.status == GROUND_VALID

    def to_metadata(self) -> dict:
        return {
            "cell_id": _cell_id(self.ix, self.iy),
            "ix": self.ix,
            "iy": self.iy,
            "x_m": round(self.x_m, 6),
            "y_m": round(self.y_m, 6),
            "status": self.status,
            "cause": self.cause,
            "ground_z_m": (
                None if self.ground_z_m is None else round(self.ground_z_m, 6)
            ),
            "query_id": self.query_id,
            "timestamp_utc": self.timestamp_utc,
            "hit_count": self.hit_count,
            "attributed_hit_count": self.attributed_hit_count,
        }

    @classmethod
    def from_metadata(cls, value: Mapping[str, Any]) -> "FloorCellSample":
        return cls(
            ix=int(value["ix"]),
            iy=int(value["iy"]),
            x_m=float(value["x_m"]),
            y_m=float(value["y_m"]),
            status=str(value["status"]),
            cause=value.get("cause"),
            ground_z_m=(
                None
                if value.get("ground_z_m") is None
                else float(value["ground_z_m"])
            ),
            query_id=str(value["query_id"]),
            timestamp_utc=str(value["timestamp_utc"]),
            hit_count=int(value.get("hit_count", 0)),
            attributed_hit_count=int(value.get("attributed_hit_count", 0)),
        )


@dataclass(frozen=True)
class RuntimeFloorMeasurement:
    """Real ground ray measurements from one complete region capture."""

    scene_id: str
    run_id: str
    captured_at_utc: str
    frame_before: int
    frame_after: int
    expected_ground_top_m: float
    method: str
    samples: tuple[FloorCellSample, ...]

    def __post_init__(self) -> None:
        for name in ("scene_id", "run_id", "captured_at_utc", "method"):
            value = getattr(self, name)
            if not isinstance(value, str) or not value.strip():
                raise ValueError(f"{name} must be non-blank")
        if type(self.frame_before) is not int or type(self.frame_after) is not int:
            raise ValueError("frames must be ints")
        if self.frame_before < 0 or self.frame_after < self.frame_before:
            raise ValueError("frame range is invalid")
        _finite(self.expected_ground_top_m, "expected_ground_top_m")
        seen: set[tuple[int, int]] = set()
        for sample in self.samples:
            if not isinstance(sample, FloorCellSample):
                raise ValueError("samples must be FloorCellSample values")
            key = (sample.ix, sample.iy)
            if key in seen:
                raise ValueError(f"duplicate ground sample for {_cell_id(*key)}")
            seen.add(key)

    @property
    def valid_samples(self) -> tuple[FloorCellSample, ...]:
        return tuple(sample for sample in self.samples if sample.valid)

    def sample_for(self, ix: int, iy: int) -> Optional[FloorCellSample]:
        for sample in self.samples:
            if sample.ix == ix and sample.iy == iy:
                return sample
        return None

    @property
    def median_ground_z_m(self) -> Optional[float]:
        values = sorted(sample.ground_z_m for sample in self.valid_samples)
        if not values:
            return None
        middle = len(values) // 2
        if len(values) % 2:
            return float(values[middle])
        return 0.5 * (values[middle - 1] + values[middle])

    def to_metadata(self) -> dict:
        return {
            "schema": MEASUREMENT_SCHEMA,
            "scene_id": self.scene_id,
            "run_id": self.run_id,
            "captured_at_utc": self.captured_at_utc,
            "frame_before": self.frame_before,
            "frame_after": self.frame_after,
            "expected_ground_top_m": round(self.expected_ground_top_m, 6),
            "method": self.method,
            "sample_count": len(self.samples),
            "valid_sample_count": len(self.valid_samples),
            "median_ground_z_m": (
                None
                if self.median_ground_z_m is None
                else round(self.median_ground_z_m, 6)
            ),
            "samples": [sample.to_metadata() for sample in self.samples],
        }

    def to_summary(self) -> dict:
        causes: dict[str, int] = {}
        for sample in self.samples:
            if sample.valid:
                continue
            key = str(sample.cause)
            causes[key] = causes.get(key, 0) + 1
        return {
            "schema": MEASUREMENT_SCHEMA,
            "scene_id": self.scene_id,
            "run_id": self.run_id,
            "captured_at_utc": self.captured_at_utc,
            "frame_before": self.frame_before,
            "frame_after": self.frame_after,
            "expected_ground_top_m": round(self.expected_ground_top_m, 6),
            "method": self.method,
            "sample_count": len(self.samples),
            "valid_sample_count": len(self.valid_samples),
            "invalid_cause_counts": causes,
            "median_ground_z_m": (
                None
                if self.median_ground_z_m is None
                else round(self.median_ground_z_m, 6)
            ),
        }

    @classmethod
    def from_metadata(cls, value: Mapping[str, Any]) -> "RuntimeFloorMeasurement":
        return cls(
            scene_id=str(value["scene_id"]),
            run_id=str(value["run_id"]),
            captured_at_utc=str(value["captured_at_utc"]),
            frame_before=int(value["frame_before"]),
            frame_after=int(value["frame_after"]),
            expected_ground_top_m=float(value["expected_ground_top_m"]),
            method=str(value["method"]),
            samples=tuple(
                FloorCellSample.from_metadata(item)
                for item in value.get("samples", ())
            ),
        )


@dataclass(frozen=True)
class EnvelopeFloorAssessment:
    """Cell-resolved floor verdict for one final parking envelope."""

    status: str
    envelope_cell_count: int
    measured_cell_ids: tuple[str, ...]
    unmeasured_cell_ids: tuple[str, ...]
    no_echo_cell_ids: tuple[str, ...]
    non_ground_cell_ids: tuple[str, ...]
    unattributed_cell_ids: tuple[str, ...]
    anomaly_cell_ids: tuple[str, ...]
    invalid_cell_ids: tuple[str, ...]
    measured_z_min_m: Optional[float]
    measured_z_max_m: Optional[float]
    expected_level_z_m: Optional[float]
    measurement_scene_id: Optional[str]
    measurement_timestamp_utc: Optional[str]
    reasons: tuple[str, ...]

    def __post_init__(self) -> None:
        if self.status not in (
            ENVELOPE_FLOOR_CLEAR,
            ENVELOPE_FLOOR_BLOCKED,
            ENVELOPE_FLOOR_UNKNOWN,
        ):
            raise ValueError(f"unknown envelope floor status {self.status!r}")
        if self.envelope_cell_count < 0:
            raise ValueError("envelope_cell_count must be non-negative")
        counted = (
            len(self.measured_cell_ids)
            + len(self.unmeasured_cell_ids)
            + len(self.no_echo_cell_ids)
            + len(self.non_ground_cell_ids)
            + len(self.unattributed_cell_ids)
            + len(self.anomaly_cell_ids)
            + len(self.invalid_cell_ids)
        )
        if counted != self.envelope_cell_count:
            raise ValueError("envelope floor cell classes do not add up")
        if self.status == ENVELOPE_FLOOR_CLEAR and (
            len(self.measured_cell_ids) != self.envelope_cell_count
            or self.envelope_cell_count == 0
        ):
            raise ValueError("a clear floor needs every envelope cell measured")

    @property
    def measured_cell_count(self) -> int:
        return len(self.measured_cell_ids)

    def to_metadata(self) -> dict:
        return {
            "schema": ASSESSMENT_SCHEMA,
            "status": self.status,
            "envelope_cell_count": self.envelope_cell_count,
            "measured_cell_count": self.measured_cell_count,
            "measured_cell_ids": list(self.measured_cell_ids),
            "unmeasured_cell_ids": list(self.unmeasured_cell_ids),
            "no_echo_cell_ids": list(self.no_echo_cell_ids),
            "non_ground_cell_ids": list(self.non_ground_cell_ids),
            "unattributed_cell_ids": list(self.unattributed_cell_ids),
            "anomaly_cell_ids": list(self.anomaly_cell_ids),
            "invalid_cell_ids": list(self.invalid_cell_ids),
            "measured_z_min_m": (
                None
                if self.measured_z_min_m is None
                else round(self.measured_z_min_m, 6)
            ),
            "measured_z_max_m": (
                None
                if self.measured_z_max_m is None
                else round(self.measured_z_max_m, 6)
            ),
            "expected_level_z_m": (
                None
                if self.expected_level_z_m is None
                else round(self.expected_level_z_m, 6)
            ),
            "measurement_scene_id": self.measurement_scene_id,
            "measurement_timestamp_utc": self.measurement_timestamp_utc,
            "reasons": list(self.reasons),
            "semantic_note": (
                "CLEAR requires a real attributed ground ray measurement in "
                "every envelope cell from this capture; a missing echo is not "
                "ground and a non-ground hit is a block"
            ),
        }


def build_floor_measurement_from_capture(
    capture: Any,
    *,
    scene_id: str,
    run_id: str,
    captured_at_utc: str,
    expected_ground_top_m: float,
    frame_before: int,
    frame_after: int,
    method: str = "world.cast_ray downward ground_probe per capture cell",
) -> RuntimeFloorMeasurement:
    """Extract the real ground probe results retained by the capture."""

    samples: list[FloorCellSample] = []
    for cell in capture.cells:
        ground = cell.get("ground_query") or {}
        samples.append(
            FloorCellSample(
                ix=int(cell["ix"]),
                iy=int(cell["iy"]),
                x_m=float(cell["x_m"]),
                y_m=float(cell["y_m"]),
                status=str(ground.get("status")),
                cause=ground.get("cause"),
                ground_z_m=(
                    None
                    if ground.get("ground_z_m") is None
                    else float(ground["ground_z_m"])
                ),
                query_id=str(ground.get("query_id") or ""),
                timestamp_utc=str(
                    cell.get("evidence_timestamp_utc") or captured_at_utc
                ),
                hit_count=int(ground.get("hit_count", 0)),
                attributed_hit_count=int(ground.get("attributed_hit_count", 0)),
            )
        )
    return RuntimeFloorMeasurement(
        scene_id=scene_id,
        run_id=run_id,
        captured_at_utc=captured_at_utc,
        frame_before=frame_before,
        frame_after=frame_after,
        expected_ground_top_m=expected_ground_top_m,
        method=method,
        samples=tuple(samples),
    )


def _classify_cell(
    sample: Optional[FloorCellSample], cell_status: str
) -> str:
    if cell_status == "KNOWN_OBSTACLE":
        return FLOOR_CELL_NON_GROUND_OCCUPIED
    if sample is None:
        return FLOOR_CELL_UNMEASURED
    if sample.valid:
        return FLOOR_CELL_MEASURED
    cause = sample.cause
    if cause == "GROUND_MISS":
        return FLOOR_CELL_NO_ECHO
    if cause in _NON_GROUND_CAUSES:
        return FLOOR_CELL_NON_GROUND_HIT
    if cause == "UNATTRIBUTED_GROUND_HIT":
        return FLOOR_CELL_UNATTRIBUTED
    if cause == "GROUND_HEIGHT_ANOMALY":
        return FLOOR_CELL_HEIGHT_ANOMALY
    return FLOOR_CELL_INVALID


def assess_envelope_floor(
    measurement: Optional[RuntimeFloorMeasurement],
    envelope_cells: Iterable[tuple[int, int, str]],
    *,
    runtime_scene_id: str,
    occupancy_captured_at_utc: str,
    expected_level_z_m: Optional[float],
    height_tolerance_m: float = GROUND_HEIGHT_TOLERANCE_M,
) -> EnvelopeFloorAssessment:
    """Resolve the floor verdict for the exact final parking envelope cells."""

    cells = tuple(envelope_cells)
    tolerance = _finite(height_tolerance_m, "height_tolerance_m")
    classes: dict[str, list[str]] = {
        FLOOR_CELL_MEASURED: [],
        FLOOR_CELL_UNMEASURED: [],
        FLOOR_CELL_NO_ECHO: [],
        FLOOR_CELL_NON_GROUND_HIT: [],
        FLOOR_CELL_NON_GROUND_OCCUPIED: [],
        FLOOR_CELL_UNATTRIBUTED: [],
        FLOOR_CELL_HEIGHT_ANOMALY: [],
        FLOOR_CELL_INVALID: [],
    }
    measured_z: list[float] = []
    reasons: list[str] = []
    stale = False
    if measurement is None:
        stale = True
        reasons.append("no runtime floor measurement was supplied")
    else:
        if measurement.scene_id != runtime_scene_id:
            stale = True
            reasons.append("floor measurement scene does not match the runtime scene")
        if measurement.captured_at_utc != occupancy_captured_at_utc:
            stale = True
            reasons.append(
                "floor measurement is not from this occupancy capture"
            )
    if not cells:
        stale = True
        reasons.append("the final parking envelope has no intersected cells")

    if not stale:
        for ix, iy, cell_status in cells:
            sample = measurement.sample_for(ix, iy)
            verdict = _classify_cell(sample, str(cell_status))
            classes[verdict].append(_cell_id(ix, iy))
            if verdict == FLOOR_CELL_MEASURED:
                measured_z.append(float(sample.ground_z_m))
    else:
        classes[FLOOR_CELL_UNMEASURED] = [
            _cell_id(ix, iy) for ix, iy, _status in cells
        ]

    non_ground = (
        classes[FLOOR_CELL_NON_GROUND_HIT]
        + classes[FLOOR_CELL_NON_GROUND_OCCUPIED]
    )
    if stale:
        status = ENVELOPE_FLOOR_UNKNOWN
    elif non_ground:
        status = ENVELOPE_FLOOR_BLOCKED
        reasons.append(
            "non-ground measurement inside the envelope: "
            + ", ".join(non_ground[:8])
        )
    elif len(classes[FLOOR_CELL_MEASURED]) == len(cells):
        status = ENVELOPE_FLOOR_CLEAR
        reasons.append(
            f"all {len(cells)} envelope cells carry a valid attributed "
            "ground ray measurement from this capture"
        )
    else:
        status = ENVELOPE_FLOOR_UNKNOWN
        missing = (
            len(classes[FLOOR_CELL_UNMEASURED])
            + len(classes[FLOOR_CELL_NO_ECHO])
            + len(classes[FLOOR_CELL_UNATTRIBUTED])
            + len(classes[FLOOR_CELL_HEIGHT_ANOMALY])
            + len(classes[FLOOR_CELL_INVALID])
        )
        reasons.append(
            f"only {len(classes[FLOOR_CELL_MEASURED])}/{len(cells)} envelope "
            f"cells carry a valid ground measurement ({missing} unresolved)"
        )

    if status == ENVELOPE_FLOOR_CLEAR and expected_level_z_m is not None:
        ordered = sorted(measured_z)
        middle = len(ordered) // 2
        median = (
            ordered[middle]
            if len(ordered) % 2
            else 0.5 * (ordered[middle - 1] + ordered[middle])
        )
        if abs(median - float(expected_level_z_m)) > tolerance:
            status = ENVELOPE_FLOOR_UNKNOWN
            reasons.append(
                "measured ground height disagrees with the static level "
                f"({median:.3f} m vs {expected_level_z_m:.3f} m)"
            )

    return EnvelopeFloorAssessment(
        status=status,
        envelope_cell_count=len(cells),
        measured_cell_ids=tuple(classes[FLOOR_CELL_MEASURED]),
        unmeasured_cell_ids=tuple(classes[FLOOR_CELL_UNMEASURED]),
        no_echo_cell_ids=tuple(classes[FLOOR_CELL_NO_ECHO]),
        non_ground_cell_ids=tuple(non_ground),
        unattributed_cell_ids=tuple(classes[FLOOR_CELL_UNATTRIBUTED]),
        anomaly_cell_ids=tuple(classes[FLOOR_CELL_HEIGHT_ANOMALY]),
        invalid_cell_ids=tuple(classes[FLOOR_CELL_INVALID]),
        measured_z_min_m=(min(measured_z) if measured_z else None),
        measured_z_max_m=(max(measured_z) if measured_z else None),
        expected_level_z_m=expected_level_z_m,
        measurement_scene_id=(
            None if measurement is None else measurement.scene_id
        ),
        measurement_timestamp_utc=(
            None if measurement is None else measurement.captured_at_utc
        ),
        reasons=tuple(reasons),
    )