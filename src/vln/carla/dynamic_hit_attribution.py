"""Ego-aware dynamic-actor evidence attribution for the CARLA occupancy capture.

CAP-15-06-03-06. The production occupancy capture uses ``world.cast_ray``,
which on CARLA 0.10 returns :class:`carla.LabelledPoint` values carrying only
``location`` and ``label`` (verified against the binding and the server-side
``URayTracer::CastRay``). A ray hit therefore has **no actor identity**, and the
old dynamic-actor rule could only ask "does a live actor's bounding box overlap
this cell square?". That conflates the ego (whose box necessarily overlaps its
own boundary cells) with a real third-party obstacle and with an unverifiable
hit.

The only CARLA 0.10 interface that exposes a *ray hit actor identity* is
``sensor.lidar.ray_cast_semantic``: every :class:`carla.SemanticLidarDetection`
carries ``object_idx``, which is the CARLA actor id for registered actors and
``0`` for the environment. This module runs semantic-lidar fans around each
dynamic actor: downward fans above the actor's long axis and side fans at two
vehicle-body heights. Every sampled point keeps the exact actor id. The side
fans give body-band coverage for the collision-box boundary cells that a
downward ray cannot reach (the mesh's side surface is inside the cell square).

Nothing here guesses an identity from a bounding box, a cell centre or a
footprint polygon. A hit whose actor id is missing, destroyed, unresolvable or
comes from an invalid rig is ``INVALID_HIT`` / ``UNATTRIBUTED_HIT`` and the
production status stays ``UNKNOWN`` (fail closed).

Only explicitly attributed evidence may change a cell:
``EGO_HIT_CONFIRMED`` lets the existing ego-exclusion semantics drop the ego
hit and keeps evaluating the other measured evidence; any non-ego, mixed,
unattributed or invalid hit keeps the cell ``UNKNOWN``.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Any, Mapping, Optional, Sequence

__all__ = [
    "PROBE_SENSOR_TYPE",
    "ATTRIBUTION_NO_OVERLAP",
    "ATTRIBUTION_EGO_CONFIRMED",
    "ATTRIBUTION_NON_EGO_CONFIRMED",
    "ATTRIBUTION_MIXED",
    "ATTRIBUTION_UNATTRIBUTED",
    "ATTRIBUTION_INVALID",
    "ATTRIBUTION_NO_BODY_HIT",
    "ATTRIBUTION_STATIC_BODY_HIT",
    "CLASSIFICATIONS",
    "ActorBox",
    "ProbeHit",
    "ProbeRigEvidence",
    "DynamicIdentityEvidence",
    "CellDynamicAttribution",
    "classify_cell_dynamic_attribution",
    "SemanticLidarIdentityProbe",
]

PROBE_SENSOR_TYPE = "sensor.lidar.ray_cast_semantic"

ATTRIBUTION_NO_OVERLAP = "NO_DYNAMIC_OVERLAP"
ATTRIBUTION_EGO_CONFIRMED = "EGO_HIT_CONFIRMED"
ATTRIBUTION_NON_EGO_CONFIRMED = "NON_EGO_HIT_CONFIRMED"
ATTRIBUTION_MIXED = "MIXED_HITS"
ATTRIBUTION_UNATTRIBUTED = "UNATTRIBUTED_HIT"
ATTRIBUTION_INVALID = "INVALID_HIT"
ATTRIBUTION_NO_BODY_HIT = "NO_BODY_BAND_HIT"
ATTRIBUTION_STATIC_BODY_HIT = "STATIC_BODY_HIT_PRESENT"

CLASSIFICATIONS = (
    ATTRIBUTION_NO_OVERLAP,
    ATTRIBUTION_EGO_CONFIRMED,
    ATTRIBUTION_NON_EGO_CONFIRMED,
    ATTRIBUTION_MIXED,
    ATTRIBUTION_UNATTRIBUTED,
    ATTRIBUTION_INVALID,
    ATTRIBUTION_NO_BODY_HIT,
    ATTRIBUTION_STATIC_BODY_HIT,
)

#: Hit validity after resolving ``object_idx`` against the live world.
HIT_VALID_ACTOR = "VALID_ACTOR"
HIT_ENVIRONMENT = "ENVIRONMENT"
HIT_INVALID = "INVALID"

_EPS = 1e-9

#: Default downward fans. 91 channels over +/-80 deg relative to straight down,
#: 600k points/s at 10 Hz and two ticks covers a full azimuth circle. One fan is
#: placed above each segment of the actor's long axis (<= 1.8 m): a single fan
#: at the box centre under-samples the 0.14 m sliver cells at the far ends, so
#: the actor is split into segments and each segment gets its own rig.
DEFAULT_FAN_CONFIG: Mapping[str, Any] = {
    "channels": 91,
    "range": 20.0,
    "upper_fov": 80.0,
    "lower_fov": -80.0,
    "horizontal_fov": 360.0,
    "points_per_second": 600000,
    "rotation_frequency": 10.0,
    "sensor_tick": 0.0,
    "ticks": 2,
    "roof_clearance_m": 0.75,
    "ceiling_check_m": 0.50,
    "segment_length_m": 1.80,
}

#: Default side fans for multi-direction/multi-height body-band evidence. Four
#: sides per actor at two heights inside the vehicle body band; each fan is
#: aimed at the actor and returns the actor's side-surface hits with real ids.
DEFAULT_LATERAL_CONFIG: Mapping[str, Any] = {
    "enabled": True,
    "channels": 7,
    "range": 12.0,
    "upper_fov": 8.0,
    "lower_fov": -8.0,
    "horizontal_fov": 140.0,
    "points_per_second": 40000,
    "rotation_frequency": 10.0,
    "sensor_tick": 0.0,
    "ticks": 2,
    "side_distance_m": 1.00,
    "height_fractions": (0.30, 0.70),
    "origin_clearance_m": 0.25,
}


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _round_xyz(values: Sequence[float]) -> list[float]:
    return [round(float(value), 6) for value in values]


@dataclass(frozen=True)
class ActorBox:
    """One dynamic actor's world-space AABB plus a stable identity."""

    actor_id: str
    type_id: str
    x_span: tuple[float, float]
    y_span: tuple[float, float]
    z_span: tuple[float, float]
    is_ego: bool = False

    def __post_init__(self) -> None:
        if not self.actor_id:
            raise ValueError("actor_id must be non-blank")
        for name in ("x_span", "y_span", "z_span"):
            span = getattr(self, name)
            if len(span) != 2 or not all(math.isfinite(float(v)) for v in span):
                raise ValueError(f"{name} must be two finite numbers")
            if float(span[0]) > float(span[1]):
                raise ValueError(f"{name} must be ordered")

    def overlaps_cell(self, x: float, y: float, resolution_m: float) -> bool:
        half = 0.5 * resolution_m
        return (
            self.x_span[1] >= x - half
            and self.x_span[0] <= x + half
            and self.y_span[1] >= y - half
            and self.y_span[0] <= y + half
        )

    def same_geometry(self, other: "ActorBox", tolerance: float = 1e-6) -> bool:
        return all(
            abs(a - b) <= tolerance
            for a, b in zip(
                self.x_span + self.y_span + self.z_span,
                other.x_span + other.y_span + other.z_span,
            )
        )

    def to_metadata(self) -> dict:
        return {
            "actor_id": self.actor_id,
            "type_id": self.type_id,
            "x_span_m": _round_xyz(self.x_span),
            "y_span_m": _round_xyz(self.y_span),
            "z_span_m": _round_xyz(self.z_span),
            "is_ego": self.is_ego,
        }


@dataclass(frozen=True)
class ProbeHit:
    """One semantic-lidar sample with its resolved actor identity."""

    world_xyz: tuple[float, float, float]
    object_idx: int
    object_tag: int
    actor_id: Optional[str]
    validity: str
    cos_inc_angle: float

    def __post_init__(self) -> None:
        if len(self.world_xyz) != 3 or not all(
            math.isfinite(float(v)) for v in self.world_xyz
        ):
            raise ValueError("world_xyz must be three finite numbers")
        if self.validity not in (HIT_VALID_ACTOR, HIT_ENVIRONMENT, HIT_INVALID):
            raise ValueError(f"unknown hit validity {self.validity!r}")

    def to_metadata(self) -> dict:
        return {
            "world_xyz_m": _round_xyz(self.world_xyz),
            "object_idx": int(self.object_idx),
            "object_tag": int(self.object_tag),
            "actor_id": self.actor_id,
            "validity": self.validity,
            "cos_inc_angle": round(float(self.cos_inc_angle), 6),
        }


@dataclass(frozen=True)
class ProbeRigEvidence:
    """One semantic-lidar rig and whether its measurements are usable."""

    actor_id: str
    origin_world: tuple[float, float, float]
    frames: tuple[int, ...]
    detection_count: int
    actor_returns: int
    valid: bool
    reasons: tuple[str, ...]
    mode: str = "vertical_fan"
    config: Mapping[str, Any] = field(default_factory=dict)

    def to_metadata(self) -> dict:
        return {
            "actor_id": self.actor_id,
            "origin_world_m": _round_xyz(self.origin_world),
            "frames": list(self.frames),
            "detection_count": self.detection_count,
            "actor_returns": self.actor_returns,
            "valid": self.valid,
            "reasons": list(self.reasons),
            "mode": self.mode,
            "config": {key: value for key, value in self.config.items()},
        }


@dataclass(frozen=True)
class CellDynamicAttribution:
    """Per-cell dynamic evidence derived only from resolved ray-hit identities."""

    classification: str
    overlap_actor_ids: tuple[str, ...]
    ego_overlap: bool
    non_ego_overlap_ids: tuple[str, ...]
    ego_hit_count: int
    non_ego_hit_counts: Mapping[str, int]
    static_body_hit_count: int
    unattributed_hit_count: int
    invalid_hit_count: int
    sample_count: int
    rig_valid: bool
    reasons: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if self.classification not in CLASSIFICATIONS:
            raise ValueError(
                f"unknown dynamic attribution {self.classification!r}"
            )

    @property
    def resolved(self) -> bool:
        return self.classification in (
            ATTRIBUTION_EGO_CONFIRMED,
            ATTRIBUTION_NON_EGO_CONFIRMED,
            ATTRIBUTION_MIXED,
            ATTRIBUTION_STATIC_BODY_HIT,
        )

    @property
    def allows_ego_exclusion(self) -> bool:
        """Only a cell whose sole dynamic hit is the ego may drop that hit."""

        return self.classification == ATTRIBUTION_EGO_CONFIRMED

    def to_metadata(self) -> dict:
        return {
            "classification": self.classification,
            "overlap_actor_ids": list(self.overlap_actor_ids),
            "ego_overlap": self.ego_overlap,
            "non_ego_overlap_ids": list(self.non_ego_overlap_ids),
            "ego_hit_count": self.ego_hit_count,
            "non_ego_hit_counts": dict(self.non_ego_hit_counts),
            "static_body_hit_count": self.static_body_hit_count,
            "unattributed_hit_count": self.unattributed_hit_count,
            "invalid_hit_count": self.invalid_hit_count,
            "sample_count": self.sample_count,
            "rig_valid": self.rig_valid,
            "reasons": list(self.reasons),
        }


def classify_cell_dynamic_attribution(
    *,
    overlap_actor_ids: Sequence[str],
    ego_actor_id: Optional[int],
    ego_hit_count: int,
    non_ego_hit_counts: Mapping[str, int],
    static_body_hit_count: int,
    unattributed_hit_count: int,
    invalid_hit_count: int,
    sample_count: int,
    rig_valid: bool,
    probe_available: bool,
) -> CellDynamicAttribution:
    """Conservative cell state from per-hit identities.

    ``probe_available=False`` reproduces the pre-CAP-15-06-03-06 behaviour: a
    dynamic overlap without an identity capability stays unattributed.
    """

    overlaps = tuple(str(value) for value in overlap_actor_ids)
    ego_id = None if ego_actor_id is None else str(ego_actor_id)
    ego_overlap = ego_id is not None and ego_id in overlaps
    non_ego_overlaps = tuple(
        value for value in overlaps if ego_id is None or value != ego_id
    )
    reasons: list[str] = []
    if not overlaps:
        classification = ATTRIBUTION_NO_OVERLAP
        return CellDynamicAttribution(
            classification=classification,
            overlap_actor_ids=(),
            ego_overlap=False,
            non_ego_overlap_ids=(),
            ego_hit_count=int(ego_hit_count),
            non_ego_hit_counts=dict(non_ego_hit_counts),
            static_body_hit_count=int(static_body_hit_count),
            unattributed_hit_count=int(unattributed_hit_count),
            invalid_hit_count=int(invalid_hit_count),
            sample_count=int(sample_count),
            rig_valid=bool(rig_valid),
            reasons=(),
        )
    if not probe_available:
        reasons.append("NO_RAY_HIT_IDENTITY_CAPABILITY")
        classification = ATTRIBUTION_UNATTRIBUTED
    elif not rig_valid:
        reasons.append("IDENTITY_PROBE_INVALID")
        classification = ATTRIBUTION_INVALID
    elif invalid_hit_count > 0:
        reasons.append("UNRESOLVED_ACTOR_REFERENCE")
        classification = ATTRIBUTION_INVALID
    elif sample_count <= 0:
        reasons.append("NO_PROBE_SAMPLES_IN_CELL")
        classification = ATTRIBUTION_UNATTRIBUTED
    else:
        ego_hits = int(ego_hit_count)
        non_ego_hits = {
            str(key): int(value)
            for key, value in non_ego_hit_counts.items()
            if int(value) > 0
        }
        if non_ego_overlaps:
            if ego_hits > 0 and non_ego_hits:
                reasons.append("EGO_AND_NON_EGO_HITS_IN_CELL")
                classification = ATTRIBUTION_MIXED
            elif non_ego_hits:
                reasons.append("NON_EGO_ACTOR_HITS_IN_CELL")
                classification = ATTRIBUTION_NON_EGO_CONFIRMED
            elif ego_hits > 0:
                reasons.append("EGO_HIT_WITH_UNATTRIBUTED_NON_EGO_OVERLAP")
                classification = ATTRIBUTION_MIXED
            else:
                reasons.append("NON_EGO_OVERLAP_WITHOUT_RESOLVED_HIT")
                classification = ATTRIBUTION_UNATTRIBUTED
        elif int(unattributed_hit_count) > 0:
            reasons.append("UNATTRIBUTED_BODY_HIT")
            classification = ATTRIBUTION_UNATTRIBUTED
        elif int(static_body_hit_count) > 0:
            reasons.append("STATIC_BODY_HIT_REQUIRES_STATIC_EVIDENCE")
            classification = ATTRIBUTION_STATIC_BODY_HIT
        elif ego_hits > 0:
            reasons.append("ONLY_EGO_HITS_IN_CELL")
            classification = ATTRIBUTION_EGO_CONFIRMED
        else:
            reasons.append("NO_DYNAMIC_BODY_BAND_HIT")
            classification = ATTRIBUTION_NO_BODY_HIT
    return CellDynamicAttribution(
        classification=classification,
        overlap_actor_ids=overlaps,
        ego_overlap=ego_overlap,
        non_ego_overlap_ids=non_ego_overlaps,
        ego_hit_count=int(ego_hit_count),
        non_ego_hit_counts=dict(non_ego_hit_counts),
        static_body_hit_count=int(static_body_hit_count),
        unattributed_hit_count=int(unattributed_hit_count),
        invalid_hit_count=int(invalid_hit_count),
        sample_count=int(sample_count),
        rig_valid=bool(rig_valid),
        reasons=tuple(reasons),
    )


@dataclass(frozen=True)
class DynamicIdentityEvidence:
    """All fingerprint evidence from one identity-probe pass."""

    scene_id: str
    ego_actor_id: int
    captured_at_utc: str
    frame_before: int
    frame_after: int
    rigs: tuple[ProbeRigEvidence, ...]
    hits: tuple[ProbeHit, ...]
    actor_boxes: Mapping[str, ActorBox]
    valid: bool
    reasons: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if not self.scene_id:
            raise ValueError("scene_id must be non-blank")
        if type(self.ego_actor_id) is not int:
            raise ValueError("ego_actor_id must be an int")
        if not self.captured_at_utc:
            raise ValueError("captured_at_utc must be non-blank")

    def rigs_for(self, actor_id: str) -> tuple[ProbeRigEvidence, ...]:
        return tuple(
            rig for rig in self.rigs if rig.actor_id == str(actor_id)
        )

    def box_for(self, actor_id: str) -> Optional[ActorBox]:
        return self.actor_boxes.get(str(actor_id))

    def classify_cell(
        self,
        *,
        x: float,
        y: float,
        resolution_m: float,
        overlap_actor_ids: Sequence[str],
        live_actor_boxes: Optional[Mapping[str, ActorBox]] = None,
        body_lower_m: float,
        body_top_m: float,
    ) -> CellDynamicAttribution:
        overlaps = tuple(str(value) for value in overlap_actor_ids)
        rig_valid = bool(self.valid)
        reasons: list[str] = []
        if not rig_valid:
            reasons.append("PROBE_GLOBAL_INVALID")
        for actor_id in overlaps:
            actor_rigs = self.rigs_for(actor_id)
            if not actor_rigs:
                rig_valid = False
                reasons.append(f"RIG_MISSING:{actor_id}")
                continue
            if not any(rig.valid for rig in actor_rigs):
                rig_valid = False
                reasons.append(f"RIG_INVALID:{actor_id}")
            box = self.actor_boxes.get(actor_id)
            if box is None:
                rig_valid = False
                reasons.append(f"PROBE_BOX_MISSING:{actor_id}")
                continue
            if live_actor_boxes is not None:
                live = live_actor_boxes.get(actor_id)
                if live is None or not box.same_geometry(live):
                    rig_valid = False
                    reasons.append(f"ACTOR_GEOMETRY_CHANGED:{actor_id}")
        half = 0.5 * resolution_m
        ego_id = str(self.ego_actor_id)
        ego_hits = 0
        non_ego_hits: dict[str, int] = {}
        static_body = 0
        invalid = 0
        unattributed = 0
        samples = 0
        for hit in self.hits:
            hx, hy, hz = hit.world_xyz
            if abs(hx - x) > half + _EPS or abs(hy - y) > half + _EPS:
                continue
            samples += 1
            in_band = body_lower_m + _EPS < hz <= body_top_m + _EPS
            if hit.validity == HIT_INVALID:
                if in_band:
                    invalid += 1
                continue
            if not in_band:
                continue
            if hit.validity == HIT_ENVIRONMENT:
                static_body += 1
            elif hit.actor_id == ego_id:
                ego_hits += 1
            elif hit.actor_id is not None:
                non_ego_hits[hit.actor_id] = non_ego_hits.get(hit.actor_id, 0) + 1
            else:
                unattributed += 1
        result = classify_cell_dynamic_attribution(
            overlap_actor_ids=overlaps,
            ego_actor_id=self.ego_actor_id,
            ego_hit_count=ego_hits,
            non_ego_hit_counts=non_ego_hits,
            static_body_hit_count=static_body,
            unattributed_hit_count=unattributed,
            invalid_hit_count=invalid,
            sample_count=samples,
            rig_valid=rig_valid,
            probe_available=True,
        )
        if not reasons:
            return result
        return CellDynamicAttribution(
            classification=result.classification
            if result.classification != ATTRIBUTION_NO_OVERLAP
            else ATTRIBUTION_INVALID,
            overlap_actor_ids=result.overlap_actor_ids,
            ego_overlap=result.ego_overlap,
            non_ego_overlap_ids=result.non_ego_overlap_ids,
            ego_hit_count=result.ego_hit_count,
            non_ego_hit_counts=result.non_ego_hit_counts,
            static_body_hit_count=result.static_body_hit_count,
            unattributed_hit_count=result.unattributed_hit_count,
            invalid_hit_count=result.invalid_hit_count,
            sample_count=result.sample_count,
            rig_valid=False,
            reasons=tuple(reasons) + result.reasons,
        )

    def to_metadata(self, *, include_hits: bool = False) -> dict:
        payload = {
            "schema": "vln.carla.dynamic_identity_evidence.v1",
            "scene_id": self.scene_id,
            "ego_actor_id": self.ego_actor_id,
            "captured_at_utc": self.captured_at_utc,
            "frame_before": self.frame_before,
            "frame_after": self.frame_after,
            "valid": self.valid,
            "reasons": list(self.reasons),
            "rigs": [rig.to_metadata() for rig in self.rigs],
            "actor_boxes": {
                key: value.to_metadata() for key, value in self.actor_boxes.items()
            },
            "hit_count": len(self.hits),
            "hit_validity_counts": {
                validity: sum(1 for hit in self.hits if hit.validity == validity)
                for validity in (HIT_VALID_ACTOR, HIT_ENVIRONMENT, HIT_INVALID)
            },
            "hit_actor_counts": _hit_actor_counts(self.hits),
        }
        if include_hits:
            payload["hits"] = [hit.to_metadata() for hit in self.hits]
        return payload


def _hit_actor_counts(hits: Sequence[ProbeHit]) -> dict[str, int]:
    counts: dict[str, int] = {}
    for hit in hits:
        key = "ENVIRONMENT" if hit.actor_id is None else str(hit.actor_id)
        counts[key] = counts.get(key, 0) + 1
    return counts


class SemanticLidarIdentityProbe:
    """Run downward and side semantic-lidar fans around each dynamic actor.

    Each rig is spawned, measured for a fixed number of ticks, destroyed and
    verified gone. Every returned hit keeps the exact ``object_idx`` and the
    resolved actor id; nothing is inferred from a box. A rig is only valid when
    the server returned one measurement per requested tick, the fan saw the
    target actor, and the rig origin is clear (read-only casts: upward for the
    downward fans, forward for the side fans). The side fans run at two heights
    inside the vehicle body band and return the actor's side-surface hits.
    """

    def __init__(
        self,
        world: Any,
        carla_module: Any,
        *,
        scene_id: str,
        ego_actor_id: int,
        captured_at_utc: str,
        body_lower_m: Optional[float] = None,
        body_top_m: Optional[float] = None,
        config: Optional[Mapping[str, Any]] = None,
        lateral_config: Optional[Mapping[str, Any]] = None,
    ) -> None:
        if type(ego_actor_id) is not int:
            raise ValueError("ego_actor_id must be an int")
        self._world = world
        self._carla = carla_module
        self._scene_id = scene_id
        self._ego_actor_id = ego_actor_id
        self._captured_at_utc = captured_at_utc
        merged = dict(DEFAULT_FAN_CONFIG)
        if config:
            merged.update(config)
        self._config = merged
        lateral = dict(DEFAULT_LATERAL_CONFIG)
        if lateral_config:
            lateral.update(lateral_config)
        self._lateral_config = lateral
        self._body_lower_m = body_lower_m
        self._body_top_m = body_top_m
        self._live_actor_ids: frozenset[int] = frozenset()

    @property
    def config(self) -> Mapping[str, Any]:
        return dict(self._config)

    def capture(self, actor_boxes: Sequence[ActorBox]) -> DynamicIdentityEvidence:
        world = self._world
        carla = self._carla
        self._live_actor_ids = frozenset(
            int(actor.id) for actor in world.get_actors()
        )
        frame_before = int(world.get_snapshot().frame)
        rigs: list[ProbeRigEvidence] = []
        hits: list[ProbeHit] = []
        global_reasons: list[str] = []
        boxes: dict[str, ActorBox] = {}
        for box in actor_boxes:
            boxes[box.actor_id] = box
            for origin_xy in self._segment_origins(box):
                transform = self._vertical_transform(box, origin_xy)
                rig, rig_hits, reasons = self._measure_rig(
                    box,
                    transform,
                    mode="vertical_fan",
                    precheck=self._vertical_origin_check,
                    fan_config=self._config,
                )
                rigs.append(rig)
                hits.extend(rig_hits)
                global_reasons.extend(reasons)
            for origin_xyz, yaw_deg, side, height in self._lateral_rig_specs(box):
                transform = self._carla.Transform(
                    self._carla.Location(*origin_xyz),
                    self._carla.Rotation(pitch=0.0, yaw=yaw_deg, roll=0.0),
                )
                rig, rig_hits, reasons = self._measure_rig(
                    box,
                    transform,
                    mode=f"lateral_fan:{side}:z{height:.3f}",
                    precheck=self._lateral_origin_check,
                    fan_config=self._lateral_config,
                    extra_config={
                        "side": side,
                        "height_m": round(height, 6),
                        "yaw_deg": yaw_deg,
                    },
                )
                rigs.append(rig)
                hits.extend(rig_hits)
                global_reasons.extend(reasons)
        frame_after = int(world.get_snapshot().frame)
        valid = bool(rigs) and frame_after >= frame_before
        if frame_after < frame_before:
            global_reasons.append("PROBE_FRAME_REGRESSION")
        if not rigs:
            global_reasons.append("NO_DYNAMIC_ACTORS_IN_CAPTURE_REGION")
        if rigs and not any(rig.frames for rig in rigs):
            global_reasons.append("NO_PROBE_MEASUREMENTS")
            valid = False
        return DynamicIdentityEvidence(
            scene_id=self._scene_id,
            ego_actor_id=self._ego_actor_id,
            captured_at_utc=self._captured_at_utc,
            frame_before=frame_before,
            frame_after=frame_after,
            rigs=tuple(rigs),
            hits=tuple(hits),
            actor_boxes=boxes,
            valid=valid,
            reasons=tuple(global_reasons),
        )

    # ------------------------------------------------------------------ #
    # Sensor rig
    # ------------------------------------------------------------------ #

    def _segment_origins(
        self, box: ActorBox
    ) -> tuple[tuple[float, float], ...]:
        span_x = float(box.x_span[1]) - float(box.x_span[0])
        span_y = float(box.y_span[1]) - float(box.y_span[0])
        length = max(span_x, span_y)
        if length <= 0.0:
            return (
                (
                    0.5 * (box.x_span[0] + box.x_span[1]),
                    0.5 * (box.y_span[0] + box.y_span[1]),
                ),
            )
        segment = float(self._config["segment_length_m"])
        count = max(1, int(math.ceil(length / segment - 1e-9)))
        size = length / count
        origins = []
        for index in range(count):
            offset = (index + 0.5) * size
            if span_x >= span_y:
                origins.append((float(box.x_span[0]) + offset, 0.5 * (box.y_span[0] + box.y_span[1])))
            else:
                origins.append((0.5 * (box.x_span[0] + box.x_span[1]), float(box.y_span[0]) + offset))
        return tuple(origins)

    def _vertical_transform(
        self, box: ActorBox, origin_xy: tuple[float, float]
    ) -> Any:
        x, y = float(origin_xy[0]), float(origin_xy[1])
        z = float(box.z_span[1]) + float(self._config["roof_clearance_m"])
        return self._carla.Transform(
            self._carla.Location(x=x, y=y, z=z),
            self._carla.Rotation(pitch=-90.0, yaw=0.0, roll=0.0),
        )

    def _lateral_rig_specs(
        self, box: ActorBox
    ) -> tuple[tuple[tuple[float, float, float], float, str, float], ...]:
        lateral = self._lateral_config
        if not lateral.get("enabled", False):
            return ()
        if self._body_lower_m is None or self._body_top_m is None:
            return ()
        lower = float(self._body_lower_m)
        top = float(self._body_top_m)
        if top <= lower:
            return ()
        distance = float(lateral["side_distance_m"])
        xc = 0.5 * (float(box.x_span[0]) + float(box.x_span[1]))
        yc = 0.5 * (float(box.y_span[0]) + float(box.y_span[1]))
        sides = (
            ("left", (float(box.x_span[0]) - distance, yc), 0.0),
            ("right", (float(box.x_span[1]) + distance, yc), 180.0),
            ("front", (xc, float(box.y_span[0]) - distance), 90.0),
            ("rear", (xc, float(box.y_span[1]) + distance), 270.0),
        )
        specs = []
        for side, (x, y), yaw_deg in sides:
            for fraction in lateral["height_fractions"]:
                height = lower + float(fraction) * (top - lower)
                specs.append(((x, y, height), float(yaw_deg), side, height))
        return tuple(specs)

    def _measure_rig(
        self,
        box: ActorBox,
        transform: Any,
        *,
        mode: str,
        precheck: Any,
        fan_config: Mapping[str, Any],
        extra_config: Optional[Mapping[str, Any]] = None,
    ) -> tuple[ProbeRigEvidence, list[ProbeHit], list[str]]:
        world = self._world
        carla = self._carla
        origin = (
            float(transform.location.x),
            float(transform.location.y),
            float(transform.location.z),
        )
        yaw_deg = float(transform.rotation.yaw)
        reasons: list[str] = []
        soft_reasons: list[str] = []
        control_keys = {
            "ticks",
            "roof_clearance_m",
            "ceiling_check_m",
            "segment_length_m",
            "enabled",
            "side_distance_m",
            "height_fractions",
            "origin_clearance_m",
        }
        rig_config: dict[str, Any] = {
            key: value
            for key, value in fan_config.items()
            if key not in control_keys
        }
        rig_config["ticks"] = int(fan_config["ticks"])
        if extra_config:
            rig_config.update(extra_config)

        def _invalid() -> tuple[ProbeRigEvidence, list[ProbeHit], list[str]]:
            return (
                ProbeRigEvidence(
                    actor_id=box.actor_id,
                    origin_world=origin,
                    frames=(),
                    detection_count=0,
                    actor_returns=0,
                    valid=False,
                    reasons=tuple(reasons),
                    mode=mode,
                    config=rig_config,
                ),
                [],
                reasons,
            )

        if not precheck(origin, yaw_deg, reasons):
            return _invalid()
        blueprint_library = world.get_blueprint_library()
        blueprint = blueprint_library.find(PROBE_SENSOR_TYPE)
        for key, value in rig_config.items():
            if key in ("ticks", "side", "height_m", "yaw_deg"):
                continue
            try:
                blueprint.set_attribute(key, str(value))
            except Exception as exc:  # pragma: no cover - real binding only
                reasons.append(f"SENSOR_ATTRIBUTE_REJECTED:{key}:{exc}")
                return _invalid()
        sensor = None
        measurements: list[Any] = []
        frames: list[int] = []
        sensor_transform = None
        try:
            sensor = world.spawn_actor(blueprint, transform)
            if sensor is None:
                reasons.append("SENSOR_SPAWN_FAILED")
            else:
                queue: list[Any] = []

                def _on_data(data: Any) -> None:
                    queue.append(data)

                sensor.listen(_on_data)
                ticks = int(fan_config["ticks"])
                for _ in range(ticks):
                    world.tick()
                    deadline = time.monotonic() + 5.0
                    measurement = None
                    while time.monotonic() < deadline:
                        if queue:
                            measurement = queue.pop(0)
                            break
                        time.sleep(0.005)
                    if measurement is None:
                        reasons.append("SENSOR_MEASUREMENT_TIMEOUT")
                        break
                    frames.append(int(getattr(measurement, "frame", -1)))
                    measurements.append(measurement)
                # CARLA returns an identity transform for a freshly spawned
                # sensor until the first tick; read it after the measurements.
                sensor_transform = sensor.get_transform()
        except Exception as exc:  # pragma: no cover - real binding only
            reasons.append(f"SENSOR_ERROR:{type(exc).__name__}:{exc}")
        finally:
            if sensor is not None:
                try:
                    sensor.stop()
                except Exception:
                    pass
                try:
                    sensor.destroy()
                    world.tick()
                except Exception as exc:  # pragma: no cover
                    reasons.append(f"SENSOR_DESTROY_ERROR:{type(exc).__name__}:{exc}")
                try:
                    if any(
                        int(actor.id) == int(sensor.id)
                        for actor in world.get_actors()
                    ):
                        reasons.append("SENSOR_NOT_DESTROYED")
                except Exception:
                    pass
        if len(frames) != int(fan_config["ticks"]):
            reasons.append("INCOMPLETE_MEASUREMENT_SET")
        if any(frames[index] <= frames[index - 1] for index in range(1, len(frames))):
            reasons.append("FRAME_DID_NOT_ADVANCE")
        detections: list[Any] = []
        for measurement in measurements:
            try:
                detections.extend(list(measurement))
            except Exception as exc:  # pragma: no cover
                reasons.append(f"MEASUREMENT_PARSE_ERROR:{type(exc).__name__}")
        if not detections:
            reasons.append("NO_DETECTIONS")
        probe_hits: list[ProbeHit] = []
        actor_returns = 0
        for detection in detections:
            point = getattr(detection, "point", None)
            if point is None:
                soft_reasons.append("DETECTION_WITHOUT_POINT")
                continue
            local = carla.Vector3D(
                float(point.x), float(point.y), float(point.z)
            )
            if not all(
                math.isfinite(value)
                for value in (local.x, local.y, local.z)
            ) or math.sqrt(local.x**2 + local.y**2 + local.z**2) <= 0.05:
                soft_reasons.append("DETECTION_AT_SENSOR_ORIGIN")
                continue
            if sensor_transform is None:
                reasons.append("SENSOR_TRANSFORM_UNAVAILABLE")
                break
            world_vec = sensor_transform.transform(local)
            world_xyz = (world_vec.x, world_vec.y, world_vec.z)
            object_idx = int(getattr(detection, "object_idx", -1))
            object_tag = int(getattr(detection, "object_tag", -1))
            cos_inc = float(getattr(detection, "cos_inc_angle", float("nan")))
            actor_id, validity = self._resolve_identity(object_idx)
            if validity == HIT_VALID_ACTOR and actor_id == box.actor_id:
                actor_returns += 1
            probe_hits.append(
                ProbeHit(
                    world_xyz=world_xyz,
                    object_idx=object_idx,
                    object_tag=object_tag,
                    actor_id=actor_id,
                    validity=validity,
                    cos_inc_angle=cos_inc if math.isfinite(cos_inc) else 0.0,
                )
            )
        if actor_returns <= 0:
            reasons.append("TARGET_ACTOR_NOT_OBSERVED")
        if mode == "vertical_fan":
            max_angle = max(
                abs(float(fan_config["upper_fov"])),
                abs(float(fan_config["lower_fov"])),
            )
            height = origin[2] - min(5.0, box.z_span[0])
            reach = height * math.tan(math.radians(min(89.0, max_angle)))
            half_diag = math.hypot(
                0.5 * (box.x_span[1] - box.x_span[0]),
                0.5 * (box.y_span[1] - box.y_span[0]),
            )
            if reach < half_diag:
                reasons.append(
                    f"FAN_DOES_NOT_COVER_TARGET:reach={reach:.3f}:half_diag={half_diag:.3f}"
                )
        rig = ProbeRigEvidence(
            actor_id=box.actor_id,
            origin_world=origin,
            frames=tuple(frames),
            detection_count=len(probe_hits),
            actor_returns=actor_returns,
            valid=not reasons,
            reasons=tuple(reasons) + tuple(soft_reasons),
            mode=mode,
            config=rig_config,
        )
        return rig, probe_hits, reasons

    def _vertical_origin_check(
        self,
        origin: tuple[float, float, float],
        yaw_deg: float,
        reasons: list[str],
    ) -> bool:
        world = self._world
        carla = self._carla
        clearance = float(self._config["ceiling_check_m"])
        start = carla.Location(x=origin[0], y=origin[1], z=origin[2])
        end = carla.Location(x=origin[0], y=origin[1], z=origin[2] + clearance)
        try:
            hits = world.cast_ray(start, end)
        except Exception as exc:
            reasons.append(f"CEILING_CHECK_FAILED:{type(exc).__name__}:{exc}")
            return False
        for hit in hits:
            distance = math.dist(
                (origin[0], origin[1], origin[2]),
                (hit.location.x, hit.location.y, hit.location.z),
            )
            if distance <= 0.08:
                reasons.append(
                    f"SENSOR_TOO_CLOSE_TO_STRUCTURE:{distance:.3f}"
                )
                return False
        return True

    def _lateral_origin_check(
        self,
        origin: tuple[float, float, float],
        yaw_deg: float,
        reasons: list[str],
    ) -> bool:
        world = self._world
        carla = self._carla
        clearance = float(self._lateral_config["origin_clearance_m"])
        yaw = math.radians(yaw_deg)
        start = carla.Location(x=origin[0], y=origin[1], z=origin[2])
        end = carla.Location(
            x=origin[0] + clearance * math.cos(yaw),
            y=origin[1] + clearance * math.sin(yaw),
            z=origin[2],
        )
        try:
            hits = world.cast_ray(start, end)
        except Exception as exc:
            reasons.append(f"ORIGIN_CHECK_FAILED:{type(exc).__name__}:{exc}")
            return False
        for hit in hits:
            distance = math.dist(
                (origin[0], origin[1], origin[2]),
                (hit.location.x, hit.location.y, hit.location.z),
            )
            if distance <= 0.08:
                reasons.append(
                    f"SENSOR_TOO_CLOSE_TO_STRUCTURE:{distance:.3f}"
                )
                return False
        return True

    def _resolve_identity(self, object_idx: int) -> tuple[Optional[str], str]:
        if object_idx == 0:
            return None, HIT_ENVIRONMENT
        if object_idx < 0 or object_idx > 2**31 - 1:
            return None, HIT_INVALID
        # world.get_actor() keeps returning a stale handle after destruction on
        # this build; the live actor list is the authoritative liveness source.
        if object_idx not in self._live_actor_ids:
            return None, HIT_INVALID
        return str(object_idx), HIT_VALID_ACTOR