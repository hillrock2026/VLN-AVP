"""CAP-SIM-LOOP-13-WP2-A-PHASE1: dynamic identity / attribution tests.

Offline only: no CARLA connection, no Kernel session, no vehicle motion.
"""

from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import live_planning as lp
from vln.carla import wp2_live_integration as wli
from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.dynamic_hit_attribution import (
    ATTRIBUTION_EGO_CONFIRMED,
    ATTRIBUTION_INVALID,
    ATTRIBUTION_MIXED,
    ATTRIBUTION_NON_EGO_CONFIRMED,
    ATTRIBUTION_UNATTRIBUTED,
    HIT_ENVIRONMENT,
    HIT_INVALID,
    HIT_VALID_ACTOR,
    STATE_AABB_OVERLAP_NO_SEMANTIC_BODY_HIT,
    STATE_INVALID_PROBE,
    STATE_MIXED_IDENTITY,
    STATE_NO_USABLE_IDENTITY_EVIDENCE,
    STATE_SEMANTIC_EGO,
    STATE_SEMANTIC_NON_EGO,
    STATE_UNATTRIBUTED_HIT,
    ActorBox,
    DynamicIdentityEvidence,
    DynamicIdentityEvidenceSerializationError,
    ProbeHit,
    ProbeRigEvidence,
    canonical_json_bytes,
    identity_evidence_state,
    verify_identity_evidence_digest,
)
from vln.carla.north_corridor_inventory import Vec3
from vln.carla.north_w6_required_region_capture import (
    CLASS_CLEAR_AT_TESTED_QUERY,
    CLASS_UNKNOWN,
    CaptureCell,
    CapturePlan,
    capture_required_region,
)
from vln.carla.parking_geometry import Footprint
from vln.carla.runtime_occupancy import ObservationView, RuntimeOccupancySnapshot
from vln.carla.runtime_scene_state import (
    ASSOCIATION_ASSOCIATED,
    ConstraintSetReference,
    EgoAssociation,
    IdentityAssociation,
    OccupancyReference,
    RuntimeFloorEvidence,
    RuntimeSceneState,
    RuntimeSnapshotReference,
    TemporalAssociation,
)
from vln.carla.scene_snapshot import COORDINATE_FRAME
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    CellGrid,
)

TS = "2026-12-19T05:00:00+00:00"
MAP = "Carla/Maps/UndergroundCarPark"
ENDPOINT = "127.0.0.1:2000"
RUNTIME_SCENE_ID = f"{MAP}:snap-runtime-01"

EGO_BOX = ActorBox(
    actor_id="99",
    type_id="vehicle.test",
    x_span=(-0.3, 0.3),
    y_span=(-0.3, 0.3),
    z_span=(5.8, 6.4),
    is_ego=True,
)
OTHER_BOX = ActorBox(
    actor_id="100",
    type_id="vehicle.test",
    x_span=(-0.3, 0.3),
    y_span=(-0.3, 0.3),
    z_span=(5.8, 6.4),
)


def _hit(x, y, z, actor_id, *, validity=HIT_VALID_ACTOR, idx=None, frame=10, rig_id="99:vertical:0"):
    return ProbeHit(
        world_xyz=(x, y, z),
        object_idx=(
            (0 if actor_id is None else int(actor_id)) if idx is None else idx
        ),
        object_tag=14 if actor_id is not None else 0,
        actor_id=actor_id,
        validity=validity,
        cos_inc_angle=0.99,
        frame=frame,
        rig_id=rig_id,
    )


def _rig(actor_id="99", *, valid=True, frames=(9, 10), rig_id=None):
    return ProbeRigEvidence(
        actor_id=actor_id,
        origin_world=(0.0, 0.0, 7.5),
        frames=tuple(frames),
        detection_count=10,
        actor_returns=5,
        valid=valid,
        reasons=() if valid else ("TARGET_ACTOR_NOT_OBSERVED",),
        mode="vertical_fan",
        config={"ticks": 2},
        rig_id=rig_id or f"{actor_id}:vertical:0",
    )


def _evidence(
    hits,
    *,
    boxes=None,
    rigs=None,
    valid=True,
    frame_before=8,
    frame_after=10,
):
    boxes = boxes or {"99": EGO_BOX, "100": OTHER_BOX}
    if rigs is None:
        rigs = tuple(_rig(actor_id) for actor_id in boxes)
    return DynamicIdentityEvidence(
        scene_id="scene-test",
        ego_actor_id=99,
        captured_at_utc=TS,
        frame_before=frame_before,
        frame_after=frame_after,
        rigs=rigs,
        hits=tuple(hits),
        actor_boxes=boxes,
        valid=valid,
    )


# --------------------------------------------------------------------------- #
# Fake CARLA objects for capture path tests
# --------------------------------------------------------------------------- #


class _Vec:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = float(x), float(y), float(z)


class _Rot:
    def __init__(self, pitch=0.0, yaw=0.0, roll=0.0):
        self.pitch, self.yaw, self.roll = pitch, yaw, roll


class _Box:
    def __init__(self, x, y, z, hx, hy, hz):
        self.location = _Vec(x, y, z)
        self.extent = _Vec(hx, hy, hz)
        self.rotation = _Rot()


class _Transform:
    def __init__(self, x, y, z, yaw=0.0):
        self.location = _Vec(x, y, z)
        self.rotation = _Rot(yaw=yaw)


class _EnvObject:
    def __init__(self, object_id, name, box):
        self.id = object_id
        self.name = name
        self.type = "STATIC"
        self.bounding_box = box
        self.transform = _Transform(
            box.location.x, box.location.y, box.location.z
        )


class _Actor:
    def __init__(
        self,
        actor_id,
        x,
        y,
        *,
        z=5.8,
        hx=0.3,
        hy=0.3,
        hz=0.3,
        type_id="vehicle.test",
        role_name="",
        yaw=0.0,
        velocity=(0.0, 0.0, 0.0),
        angular=(0.0, 0.0, 0.0),
    ):
        self.id = actor_id
        self.type_id = type_id
        self.attributes = {"role_name": role_name}
        self.bounding_box = _Box(0.0, 0.0, hz, hx, hy, hz)
        self._transform = _Transform(x, y, z, yaw=yaw)
        self._velocity = _Vec(*velocity)
        self._angular = _Vec(*angular)
        self.is_alive = True

    def get_transform(self):
        return self._transform

    def get_velocity(self):
        return self._velocity

    def get_angular_velocity(self):
        return self._angular

    def get_acceleration(self):
        return _Vec(0.0, 0.0, 0.0)

    def get_physics_control(self):
        return object()


class _Hit:
    def __init__(self, location, label=0):
        self.location = location
        self.label = label


class _Carla:
    class CityObjectLabel:
        Any = 0

    @staticmethod
    def Location(x=0.0, y=0.0, z=0.0):
        return _Vec(x, y, z)


def _inside(point, box):
    return (
        abs(point[0] - box.location.x) <= box.extent.x + 1e-9
        and abs(point[1] - box.location.y) <= box.extent.y + 1e-9
        and abs(point[2] - box.location.z) <= box.extent.z + 1e-9
    )


def _segment(origin, endpoint, step=0.01):
    distance = math.dist(
        (origin.x, origin.y, origin.z), (endpoint.x, endpoint.y, endpoint.z)
    )
    count = max(1, int(math.ceil(distance / step)))
    for index in range(count + 1):
        t = index / count
        yield (
            origin.x + (endpoint.x - origin.x) * t,
            origin.y + (endpoint.y - origin.y) * t,
            origin.z + (endpoint.z - origin.z) * t,
        )


class _World:
    def __init__(self, *, objects=(), actors=(), frame=10):
        self._objects = tuple(objects)
        self._actors = tuple(actors)
        self.frame = int(frame)

    def get_snapshot(self):
        return SimpleNamespace(frame=self.frame)

    def get_environment_objects(self, label):
        return list(self._objects)

    def get_actors(self):
        return list(self._actors)

    def get_actor(self, actor_id):
        for actor in self._actors:
            if int(actor.id) == int(actor_id):
                return actor
        return None

    def cast_ray(self, origin, endpoint):
        boxes = [item.bounding_box for item in self._objects]
        for x, y, z in _segment(origin, endpoint):
            for box in boxes:
                if _inside((x, y, z), box):
                    return [_Hit(_Vec(x, y, z))]
        return []


def _floor_objects():
    return (
        _EnvObject(
            "floor0",
            "floor0",
            _Box(0.0, 0.0, 5.801 - 0.002, 60.0, 10.0, 0.002),
        ),
    )


def _plan():
    cell = CaptureCell(
        ix=0,
        iy=0,
        x=0.0,
        y=0.0,
        role="RUNTIME_TARGET_REGION",
        status_before="UNKNOWN",
    )
    return CapturePlan(
        manifest_path=Path("synthetic.json"),
        manifest={},
        manifest_sha256="0" * 64,
        geometry_digest="0" * 64,
        cells=(cell,),
        clear_halo_cells=(),
        grid_origin_m=(0.0, 0.0),
        resolution_m=0.2,
        footprint=Footprint(half_length=0.3, half_width=0.3),
        sample_step_m=0.1,
        ground_top_m=5.801,
        body_bottom_m=5.806,
        body_top_m=7.319,
        effective_body_lower_m=5.806,
        vertical_origin_z_m=9.62,
        vertical_endpoint_z_m=5.30,
        horizontal_heights_m=(5.82, 6.10, 6.55, 7.00),
        obstacle_boxes=(),
        source_paths={},
        source_hashes={},
        manifest_input_hashes={},
    )


def _capture_cell(*, objects, actors, evidence):
    world = _World(objects=objects, actors=actors)
    result = capture_required_region(
        _plan(),
        world,
        _Carla,
        run_id="test-run",
        timestamp_utc=TS,
        dynamic_identity_evidence=evidence,
        ego_actor_id=99,
    )
    return result.cells[0], result


# --------------------------------------------------------------------------- #
# 1. Actor geometry preservation
# --------------------------------------------------------------------------- #


def test_01_actor_geometry_preserved_on_capture():
    ego = _Actor(
        99,
        0.0,
        0.0,
        role_name="hero",
        velocity=(0.1, 0.2, 0.0),
        angular=(0.0, 0.0, 4.0),
    )
    other = _Actor(
        100,
        0.2,
        0.0,
        type_id="vehicle.other",
        role_name="npc",
        velocity=(1.0, 0.0, 0.0),
        angular=(0.0, 0.0, 10.0),
    )
    far = _Actor(101, 50.0, 50.0)
    world = _World(actors=(ego, other, far), frame=10)
    spec = lp.build_target_region_spec(
        ((-0.2, -0.2), (0.2, -0.2), (0.2, 0.2), (-0.2, 0.2)),
        scene_id="scene-test",
        ground_top_m=5.801,
        body_bottom_m=5.806,
        body_top_m=7.319,
        footprint=Footprint(0.3, 0.3),
        resolution_m=0.4,
        margin_m=0.2,
    )
    records, errors = lp._collect_capture_actor_geometry(
        world,
        spec=spec,
        captured_at_utc=TS,
        frame=10,
        ego_actor_id=99,
    )
    assert errors == ()
    by_id = {record["actor_id"]: record for record in records}
    assert set(by_id) == {99, 100}
    record = by_id[100]
    assert record["type_id"] == "vehicle.other"
    assert record["role_name"] == "npc"
    assert record["kind"]
    assert record["frame"] == 10
    assert record["captured_at_utc"] == TS
    assert record["world_location_m"] is not None
    assert record["world_rotation_deg"] is not None
    assert record["world_bounding_box"]["x_span_m"]
    assert record["ground_footprint_xy_m"]
    assert record["linear_velocity_mps"][0] == pytest.approx(1.0)
    assert record["angular_velocity_deg_s"][2] == pytest.approx(10.0)
    assert record["geometry_ref"] == "actor:100"
    assert record["geometry_complete"] is True
    assert by_id[99]["is_ego"] is True


def test_01b_non_obstacle_sensor_is_excluded_from_actor_geometry():
    ego = _Actor(99, 0.0, 0.0, role_name="hero")
    sensor = _Actor(
        102,
        0.0,
        0.0,
        type_id="sensor.other.collision",
        role_name="vln_collision",
    )
    sensor.bounding_box = _Box(0.0, 0.0, 0.0, -1.0, 1.0, 1.0)
    spectator = _Actor(1, 0.0, 0.0, type_id="spectator")
    spectator.bounding_box = _Box(0.0, 0.0, 0.0, -1.0, 1.0, 1.0)
    world = _World(actors=(ego, sensor, spectator), frame=10)
    spec = lp.build_target_region_spec(
        ((-0.2, -0.2), (0.2, -0.2), (0.2, 0.2), (-0.2, 0.2)),
        scene_id="scene-test",
        ground_top_m=5.801,
        body_bottom_m=5.806,
        body_top_m=7.319,
        footprint=Footprint(0.3, 0.3),
        resolution_m=0.4,
        margin_m=0.2,
    )
    records, errors = lp._collect_capture_actor_geometry(
        world,
        spec=spec,
        captured_at_utc=TS,
        frame=10,
        ego_actor_id=99,
    )
    assert errors == ()
    assert {record["actor_id"] for record in records} == {99}


# --------------------------------------------------------------------------- #
# 2. Hit evidence serialization and digest
# --------------------------------------------------------------------------- #


def test_02_hit_evidence_serializes_with_frames_rigs_and_digest():
    evidence = _evidence(
        [
            _hit(0.0, 0.0, 6.15, "99", frame=9, rig_id="99:vertical:0"),
            _hit(0.05, 0.0, 6.20, "100", frame=10, rig_id="100:vertical:0"),
            _hit(0.0, 0.1, 6.10, None, validity=HIT_INVALID, idx=12345, frame=10),
        ]
    )
    payload = evidence.to_metadata(include_hits=True)
    assert payload["hit_count"] == 3
    assert len(payload["hits"]) == 3
    for hit in payload["hits"]:
        assert "frame" in hit and "rig_id" in hit
        assert "world_xyz_m" in hit
        assert "object_idx" in hit
        assert "classification" in hit
    assert payload["hits"][0]["classification"] == HIT_VALID_ACTOR
    assert payload["hit_summary"]["invalid_hit_count"] == 1
    assert payload["hit_summary"]["hits_missing_frame_count"] == 0
    assert payload["evidence_digest"]
    ok, reason = verify_identity_evidence_digest(payload)
    assert ok, reason
    # Summary view does not duplicate raw hits.
    summary = evidence.to_metadata(include_hits=False)
    assert "hits" not in summary
    # Missing digest / tampered payload is detectable.
    stripped = dict(payload)
    stripped.pop("evidence_digest")
    ok, reason = verify_identity_evidence_digest(stripped)
    assert not ok and reason == "missing_evidence_digest"
    tampered = json.loads(json.dumps(payload))
    tampered["hits"][0]["actor_id"] = "999"
    ok, reason = verify_identity_evidence_digest(tampered)
    assert not ok and reason == "evidence_digest_mismatch"
    # Deterministic JSON encoding rejects NaN explicitly instead of dropping.
    with pytest.raises(DynamicIdentityEvidenceSerializationError):
        canonical_json_bytes({"bad": float("nan")})


def test_02b_serialization_missing_frame_is_detected_by_binding():
    evidence = _evidence(
        [_hit(0.0, 0.0, 6.15, "99", frame=None)],
        frame_before=8,
        frame_after=10,
    )
    bound = evidence.bind_capture_frame(
        capture_frame_before=10,
        capture_frame_after=10,
        capture_timestamp_utc=TS,
    )
    assert bound.frame_provenance is not None
    assert bound.frame_provenance.valid is False
    assert bound.frame_provenance.hit_missing_frame_count == 1
    assert any("HIT_FRAME_MISSING" in reason for reason in bound.frame_provenance.reasons)
    assert bound.valid is False


# --------------------------------------------------------------------------- #
# 3/4/8/9. Actor-to-cell attribution, AABB vs semantic hits, UNKNOWN preserved
# --------------------------------------------------------------------------- #


def _bound_evidence(hits, *, boxes=None, rigs=None, valid=True):
    return _evidence(
        hits, boxes=boxes, rigs=rigs, valid=valid
    ).bind_capture_frame(
        capture_frame_before=10,
        capture_frame_after=10,
        capture_timestamp_utc=TS,
    )


def test_03_actor_to_cell_attribution_structure_is_complete():
    evidence = _bound_evidence([_hit(0.0, 0.0, 6.15, "99")])
    cell, _ = _capture_cell(
        objects=_floor_objects(),
        actors=(_Actor(99, 0.0, 0.0),),
        evidence=evidence,
    )
    record = cell["dynamic_cell_attribution"]
    assert record["cell_id"] == cell["cell_id"]
    assert (record["ix"], record["iy"]) == (0, 0)
    assert record["center_xy_m"] == [0.0, 0.0]
    assert record["boundary_xy_m"]
    assert record["intersecting_actor_ids"] == ["99"]
    assert record["actor_types"] == {"99": "vehicle.test"}
    assert record["actor_geometry_refs"] == {"99": "actor:99"}
    assert record["aabb_overlap"]["status"] == "ACTOR_AABB_OVERLAP_CONFIRMED"
    assert record["aabb_overlap"]["ego_overlap"] is True
    assert record["semantic_hit_attribution"]["classification"] == (
        ATTRIBUTION_EGO_CONFIRMED
    )
    assert record["identity_evidence_state"] == STATE_SEMANTIC_EGO
    assert record["probe_validity"]["evidence_present"] is True
    assert record["probe_validity"]["probe_frame_before"] == 8
    assert record["probe_validity"]["probe_frame_after"] == 10
    assert record["probe_validity"]["frame_provenance"]["status"] == "VALID"
    assert record["hit_evidence_ref"]["evidence_digest"] == evidence.evidence_digest()
    assert record["hit_evidence_ref"]["hit_indices"] == [0]
    assert record["final_occupancy_status"] == CLASS_CLEAR_AT_TESTED_QUERY
    assert record["unknown_preserved"] is True


def test_04_aabb_overlap_never_forges_a_semantic_hit():
    # No probe: overlap is confirmed, semantic evidence is unavailable, cell
    # stays UNKNOWN and zero hits are claimed.
    cell, result = _capture_cell(
        objects=_floor_objects(),
        actors=(_Actor(99, 0.0, 0.0), _Actor(100, 0.0, 0.0)),
        evidence=None,
    )
    record = cell["dynamic_cell_attribution"]
    assert record["aabb_overlap"]["status"] == "ACTOR_AABB_OVERLAP_CONFIRMED"
    assert record["semantic_hit_attribution"]["status"] == "NO_USABLE_IDENTITY_EVIDENCE"
    assert record["identity_evidence_state"] == STATE_NO_USABLE_IDENTITY_EVIDENCE
    assert record["hit_evidence_ref"]["hit_indices"] == []
    assert cell["final_status"] == CLASS_UNKNOWN
    from vln.carla.north_w6_required_region_capture import summarize_capture
    summary = summarize_capture(result, _plan())
    assert summary["dynamic_semantic_hit_attributed_cell_count"] == 0
    assert summary["dynamic_aabb_overlap_confirmed_cell_count"] == 1
    assert summary["unknown_preserved"] is True

    # Probe with no body-band hit must not be recorded as a hit either.
    evidence = _bound_evidence(
        [_hit(0.0, 0.0, 5.80, None, validity=HIT_ENVIRONMENT, idx=0)]
    )
    cell, _ = _capture_cell(
        objects=_floor_objects(),
        actors=(_Actor(99, 0.0, 0.0),),
        evidence=evidence,
    )
    record = cell["dynamic_cell_attribution"]
    assert record["aabb_overlap"]["status"] == "ACTOR_AABB_OVERLAP_CONFIRMED"
    assert record["semantic_hit_attribution"]["classification"] == "NO_BODY_BAND_HIT"
    assert record["semantic_hit_attribution"]["ego_hit_count"] == 0
    assert record["identity_evidence_state"] == STATE_AABB_OVERLAP_NO_SEMANTIC_BODY_HIT


def test_04b_states_are_distinct_for_non_ego_mixed_and_static_hits():
    assert identity_evidence_state(
        ATTRIBUTION_NON_EGO_CONFIRMED,
        overlap_confirmed=True,
        probe_present=True,
    ) == STATE_SEMANTIC_NON_EGO
    assert identity_evidence_state(
        ATTRIBUTION_MIXED, overlap_confirmed=True, probe_present=True
    ) == STATE_MIXED_IDENTITY
    assert identity_evidence_state(
        ATTRIBUTION_INVALID, overlap_confirmed=True, probe_present=True
    ) == STATE_INVALID_PROBE
    assert identity_evidence_state(
        ATTRIBUTION_UNATTRIBUTED, overlap_confirmed=True, probe_present=True
    ) == STATE_UNATTRIBUTED_HIT
    assert identity_evidence_state(
        None, overlap_confirmed=True, probe_present=False
    ) == STATE_NO_USABLE_IDENTITY_EVIDENCE


def test_08_unattributed_hit_keeps_cell_unknown():
    evidence = _bound_evidence(
        [_hit(0.0, 0.0, 6.15, None, validity=HIT_VALID_ACTOR)]
    )
    cell, _ = _capture_cell(
        objects=_floor_objects(),
        actors=(_Actor(99, 0.0, 0.0),),
        evidence=evidence,
    )
    record = cell["dynamic_cell_attribution"]
    assert record["semantic_hit_attribution"]["classification"] == ATTRIBUTION_UNATTRIBUTED
    assert record["identity_evidence_state"] == STATE_UNATTRIBUTED_HIT
    assert cell["final_status"] == CLASS_UNKNOWN
    assert cell["final_cause"] == "DYNAMIC_HIT_UNATTRIBUTED_HIT"
    assert record["original_unknown_cause"] == cell["final_cause"]


def test_09_non_ego_and_mixed_hits_never_upgrade_unknown_to_clear():
    non_ego = _bound_evidence(
        [_hit(0.0, 0.0, 6.15, "100")],
        boxes={"99": EGO_BOX, "100": OTHER_BOX},
    )
    cell, _ = _capture_cell(
        objects=_floor_objects(),
        actors=(_Actor(99, 0.0, 0.0), _Actor(100, 0.0, 0.0)),
        evidence=non_ego,
    )
    assert cell["final_status"] == CLASS_UNKNOWN
    assert cell["dynamic_cell_attribution"]["identity_evidence_state"] == (
        STATE_SEMANTIC_NON_EGO
    )
    mixed = _bound_evidence(
        [
            _hit(0.0, 0.0, 6.15, "99"),
            _hit(0.05, 0.0, 6.20, "100"),
        ]
    )
    cell, _ = _capture_cell(
        objects=_floor_objects(),
        actors=(_Actor(99, 0.0, 0.0), _Actor(100, 0.0, 0.0)),
        evidence=mixed,
    )
    assert cell["final_status"] == CLASS_UNKNOWN
    assert cell["dynamic_cell_attribution"]["identity_evidence_state"] == (
        STATE_MIXED_IDENTITY
    )


# --------------------------------------------------------------------------- #
# 5/6/7. Frame freshness, stale reobserve reuse, invalid rig
# --------------------------------------------------------------------------- #


def test_05_frame_mismatch_fails_closed():
    stale = _evidence([_hit(0.0, 0.0, 6.15, "99", frame=2)], frame_before=0, frame_after=2)
    bound = stale.bind_capture_frame(
        capture_frame_before=10,
        capture_frame_after=10,
        capture_timestamp_utc=TS,
    )
    provenance = bound.frame_provenance
    assert provenance is not None and provenance.valid is False
    assert any("PROBE_CAPTURE_FRAME_GAP" in reason for reason in provenance.reasons)
    assert bound.valid is False
    result = bound.classify_cell(
        x=0.0,
        y=0.0,
        resolution_m=0.2,
        overlap_actor_ids=("99",),
        live_actor_boxes={"99": EGO_BOX},
        body_lower_m=5.806,
        body_top_m=7.319,
    )
    assert result.classification == ATTRIBUTION_INVALID
    assert result.rig_valid is False
    assert any("FRAME_PROVENANCE" in reason for reason in result.reasons)

    # Production capture with the stale evidence keeps the cell UNKNOWN.
    cell, result = _capture_cell(
        objects=_floor_objects(),
        actors=(_Actor(99, 0.0, 0.0),),
        evidence=bound,
    )
    assert cell["final_status"] == CLASS_UNKNOWN
    assert cell["dynamic_cell_attribution"]["identity_evidence_state"] == (
        STATE_INVALID_PROBE
    )


def test_05b_unstable_capture_window_fails_closed():
    evidence = _evidence([_hit(0.0, 0.0, 6.15, "99")], frame_before=8, frame_after=10)
    bound = evidence.bind_capture_frame(
        capture_frame_before=10,
        capture_frame_after=11,
        capture_timestamp_utc=TS,
    )
    assert bound.frame_provenance.valid is False
    assert any(
        "CAPTURE_FRAME_WINDOW_UNSTABLE" in reason
        for reason in bound.frame_provenance.reasons
    )


def test_06_reobserve_does_not_reuse_stale_probe_evidence():
    # Old probe ended at frame 2; reobserve capture runs at frame 10.
    stale = _evidence(
        [_hit(0.0, 0.0, 6.15, "99", frame=2)], frame_before=0, frame_after=2
    )
    world = _World(
        objects=_floor_objects(),
        actors=(_Actor(99, 0.0, 0.0),),
        frame=10,
    )
    target = SimpleNamespace(footprint=Footprint(0.3, 0.3))
    polygon = ((-0.2, -0.2), (0.2, -0.2), (0.2, 0.2), (-0.2, 0.2))
    capture = lp.capture_live_occupancy(
        world,
        _Carla,
        target=target,
        scene_id="scene-test",
        run_id="reobserve-test",
        timestamp_utc=TS,
        ego_x=0.0,
        ego_y=0.0,
        ego_yaw_rad=0.0,
        polygon=polygon,
        ground_top_m=5.801,
        body_bottom_m=5.806,
        body_top_m=7.319,
        resolution_m=0.4,
        margin_m=0.2,
        ego_actor_id=99,
        enable_dynamic_identity_probe=False,
        identity_probe_evidence=stale,
    )
    assert capture.identity_probe is not None
    assert capture.identity_probe.valid is False
    assert capture.identity_probe.frame_provenance.valid is False
    assert capture.dynamic_attribution_summary["probe_valid"] is False
    assert capture.dynamic_attribution_summary["semantic_hit_attributed_cell_count"] == 0
    assert capture.dynamic_attribution_summary["frame_provenance"]["status"] == "INVALID"
    # Ego-overlap cells were not cleared by stale evidence.
    from vln.carla.dynamic_hit_attribution import HIT_INVALID as _  # noqa: F401
    for cell in capture.capture_cells:
        state = cell["dynamic_cell_attribution"]["identity_evidence_state"]
        if cell["dynamic_actor_overlap_ids"]:
            assert state == STATE_INVALID_PROBE
            assert cell["final_status"] != CLASS_CLEAR_AT_TESTED_QUERY


def test_06b_fresh_probe_binds_to_capture_frame():
    fresh = _evidence(
        [_hit(0.0, 0.0, 6.15, "99", frame=10)], frame_before=8, frame_after=10
    )
    world = _World(
        objects=_floor_objects(),
        actors=(_Actor(99, 0.0, 0.0),),
        frame=10,
    )
    target = SimpleNamespace(footprint=Footprint(0.3, 0.3))
    polygon = ((-0.2, -0.2), (0.2, -0.2), (0.2, 0.2), (-0.2, 0.2))
    capture = lp.capture_live_occupancy(
        world,
        _Carla,
        target=target,
        scene_id="scene-test",
        run_id="fresh-test",
        timestamp_utc=TS,
        ego_x=0.0,
        ego_y=0.0,
        ego_yaw_rad=0.0,
        polygon=polygon,
        ground_top_m=5.801,
        body_bottom_m=5.806,
        body_top_m=7.319,
        resolution_m=0.4,
        margin_m=0.2,
        ego_actor_id=99,
        enable_dynamic_identity_probe=False,
        identity_probe_evidence=fresh,
    )
    assert capture.identity_probe.valid is True
    assert capture.identity_probe.frame_provenance.valid is True
    assert capture.identity_probe.frame_provenance.capture_frame_before == 10
    assert capture.identity_probe.frame_provenance.capture_frame_after == 10
    assert capture.identity_probe_evidence_ref["evidence_digest"] == (
        capture.identity_probe.evidence_digest()
    )
    assert capture.dynamic_attribution_summary["semantic_hit_attributed_cell_count"] >= 1
    assert capture.dynamic_actor_geometry
    assert capture.dynamic_actor_geometry_frame == 10


def test_07_invalid_rig_fails_closed():
    evidence = _bound_evidence(
        [_hit(0.0, 0.0, 6.15, "99")],
        boxes={"99": EGO_BOX},
        rigs=(_rig("99", valid=False),),
    )
    result = evidence.classify_cell(
        x=0.0,
        y=0.0,
        resolution_m=0.2,
        overlap_actor_ids=("99",),
        live_actor_boxes={"99": EGO_BOX},
        body_lower_m=5.806,
        body_top_m=7.319,
    )
    assert result.classification == ATTRIBUTION_INVALID
    assert result.rig_valid is False
    cell, _ = _capture_cell(
        objects=_floor_objects(),
        actors=(_Actor(99, 0.0, 0.0),),
        evidence=evidence,
    )
    assert cell["final_status"] == CLASS_UNKNOWN
    assert cell["dynamic_cell_attribution"]["identity_evidence_state"] == (
        STATE_INVALID_PROBE
    )

    # A rig marked valid but carrying no frames fails provenance binding.
    no_frames = _evidence(
        [_hit(0.0, 0.0, 6.15, "99")],
        boxes={"99": EGO_BOX},
        rigs=(_rig("99", valid=True, frames=()),),
    )
    bound = no_frames.bind_capture_frame(
        capture_frame_before=10,
        capture_frame_after=10,
        capture_timestamp_utc=TS,
    )
    assert bound.frame_provenance.valid is False
    assert any(
        "RIG_FRAME_MISSING" in reason
        for reason in bound.frame_provenance.reasons
    )


def test_07b_actor_identity_type_mismatch_fails_closed():
    evidence = _bound_evidence(
        [_hit(0.0, 0.0, 6.15, "99")], boxes={"99": EGO_BOX}
    )
    wrong_type = ActorBox(
        actor_id="99",
        type_id="vehicle.different",
        x_span=EGO_BOX.x_span,
        y_span=EGO_BOX.y_span,
        z_span=EGO_BOX.z_span,
        is_ego=True,
    )
    result = evidence.classify_cell(
        x=0.0,
        y=0.0,
        resolution_m=0.2,
        overlap_actor_ids=("99",),
        live_actor_boxes={"99": wrong_type},
        body_lower_m=5.806,
        body_top_m=7.319,
    )
    assert result.classification == ATTRIBUTION_INVALID
    assert any("ACTOR_TYPE_MISMATCH" in reason for reason in result.reasons)


# --------------------------------------------------------------------------- #
# 10/11. WP2-R2 input propagation and digest recomputation
# --------------------------------------------------------------------------- #


def _runtime_state() -> RuntimeSceneState:
    ego = EgoAssociation(
        available=True,
        actor_id=99,
        frame=10,
        location_xyz_m=(0.0, 0.0, 5.78),
        yaw_deg=0.0,
        captured_at_utc=TS,
        source="test:live-ego",
    )
    identity = IdentityAssociation(
        status=ASSOCIATION_ASSOCIATED,
        coordinate_frame_match=True,
        map_name_match=True,
        endpoint_match=True,
        runtime_scene_id_match=True,
        static_snapshot_id="snap-static-00",
        runtime_snapshot_id="snap-runtime-01",
        snapshot_relationship="DISTINCT_RUNTIME_SNAPSHOT",
        static_coordinate_frame=COORDINATE_FRAME,
        runtime_coordinate_frame=COORDINATE_FRAME,
        static_map_name=MAP,
        runtime_map_name=MAP,
        reasons=(),
    )
    temporal = TemporalAssociation(
        status=ASSOCIATION_ASSOCIATED,
        ego_frame=10,
        occupancy_frame_before=10,
        occupancy_frame_after=10,
        frames_advanced=0,
        occupancy_captured_at_utc=TS,
        observation_timestamps=(TS,),
        reasons=(),
    )
    return RuntimeSceneState(
        schema_version="1",
        runtime_scene_id=RUNTIME_SCENE_ID,
        constraints=ConstraintSetReference(
            scene_id=f"{MAP}:snap-static-00",
            snapshot_id="snap-static-00",
            model_id="scene-geometry-snap-static-00",
            timestamp_utc=TS,
            coordinate_frame=COORDINATE_FRAME,
        ),
        runtime_snapshot=RuntimeSnapshotReference(
            snapshot_id="snap-runtime-01",
            timestamp_utc=TS,
            coordinate_frame=COORDINATE_FRAME,
            map_name=MAP,
            frame_start=10,
            frame_end=10,
            collection_overall="PARTIAL",
            ego_available=True,
        ),
        occupancy=OccupancyReference(
            scene_id=RUNTIME_SCENE_ID,
            run_id="run-01",
            captured_at_utc=TS,
            coverage_bounds_m=(-0.4, 0.4, -0.4, 0.4),
            status_counts={},
            observation_ids=("test-run",),
            declared_view_coverage_bounds_m=((-0.4, 0.4, -0.4, 0.4),),
            merge_notes=(),
        ),
        ego=ego,
        identity_association=identity,
        temporal_association=temporal,
        runtime_floor_evidence=RuntimeFloorEvidence(
            status="UNKNOWN",
            level_id=None,
            z_m=None,
            source="test:no-floor-evidence",
            independent_of_candidate_geometry=False,
        ),
        candidate_associations=(),
        association_status=ASSOCIATION_ASSOCIATED,
        is_valid_runtime_state=True,
        provenance={"read_only": True},
        limitations=(),
    )


def _capture_for_wp2():
    fresh = _evidence(
        [_hit(0.0, 0.0, 6.15, "99", frame=10)], frame_before=8, frame_after=10
    )
    world = _World(
        objects=_floor_objects(),
        actors=(_Actor(99, 0.0, 0.0),),
        frame=10,
    )
    target = SimpleNamespace(footprint=Footprint(0.3, 0.3))
    polygon = ((-0.2, -0.2), (0.2, -0.2), (0.2, 0.2), (-0.2, 0.2))
    return lp.capture_live_occupancy(
        world,
        _Carla,
        target=target,
        scene_id=RUNTIME_SCENE_ID,
        run_id="test-run",
        timestamp_utc=TS,
        ego_x=0.0,
        ego_y=0.0,
        ego_yaw_rad=0.0,
        polygon=polygon,
        ground_top_m=5.801,
        body_bottom_m=5.806,
        body_top_m=7.319,
        resolution_m=0.4,
        margin_m=0.2,
        ego_actor_id=99,
        enable_dynamic_identity_probe=False,
        identity_probe_evidence=fresh,
        identity_probe_evidence_ref={
            "path": "/tmp/live_dynamic_identity_probe.json",
            "raw_hits_included": True,
        },
    )


def test_10_wp2_scene_input_carries_dynamic_attribution_and_digest(tmp_path):
    capture = _capture_for_wp2()
    target = bay03_alignment_target(task_id="wp2a-test")
    payload = lp.build_live_scene_geometry_input(
        scene_id=RUNTIME_SCENE_ID,
        captured_at_utc=TS,
        map_name=MAP,
        carla_endpoint=ENDPOINT,
        runtime_state=_runtime_state(),
        capture=capture,
        target=target,
        scene_revision="rev-1",
        boundary_status="BOUNDARY_UNVERIFIED",
        boundary_evidence={"status": "BOUNDARY_UNVERIFIED", "source": "test"},
        source_paths={"occupancy": "live_occupancy.json"},
        provenance={"scene_capture": "test"},
    )
    identity = payload["dynamic_actor_identity"]
    attribution = payload["dynamic_actor_to_cell_attribution"]
    assert identity["schema"] == lp.LIVE_DYNAMIC_IDENTITY_SCHEMA
    assert identity["status"] == "PROVIDED"
    assert identity["probe_valid"] is True
    assert identity["probe_frame_before"] == 8
    assert identity["probe_frame_after"] == 10
    assert identity["capture_frame_before"] == 10
    assert identity["capture_frame_after"] == 10
    assert identity["frame_provenance"]["status"] == "VALID"
    assert identity["evidence_reference"]["evidence_digest"] == capture.identity_probe_evidence_ref["evidence_digest"]
    assert identity["hit_evidence_summary"]["hit_count"] == 1
    assert identity["actor_identity_summary"]["actor_count"] >= 1
    assert identity["actor_geometry"]
    assert identity["planner_consumption"] == "EVIDENCE_VISIBLE_PLANNER_NOT_CONSUMED"

    assert attribution["schema"] == lp.LIVE_DYNAMIC_ATTRIBUTION_SCHEMA
    assert attribution["status"] == "PROVIDED"
    assert attribution["evidence_frame_before"] == 8
    assert attribution["evidence_frame_after"] == 10
    assert attribution["aabb_overlap_confirmed_cell_count"] >= 1
    assert attribution["semantic_hit_attributed_cell_count"] >= 1
    assert attribution["remaining_unknown_cell_count"] >= 0
    assert attribution["cells"]
    cell = attribution["cells"][0]
    assert cell["identity_evidence_state"]
    assert cell["aabb_overlap"]["status"] in (
        "ACTOR_AABB_OVERLAP_CONFIRMED",
        "NO_ACTOR_AABB_OVERLAP",
    )
    assert payload["dynamic_attribution_evidence_digest"] == attribution["digest"]
    # Obstacle points semantics unchanged: still only KNOWN_OBSTACLE corners.
    assert "obstacle_points" in payload
    assert "obstacle_point_provenance" in payload
    recomputed = lp.compute_live_dynamic_attribution_digest(attribution)
    assert recomputed == attribution["digest"]
    tampered = dict(attribution)
    tampered["cells"] = []
    assert lp.compute_live_dynamic_attribution_digest(tampered) != attribution["digest"]
    # The WP2 receipt recomputes the digest too.
    receipt = wli._scene_dynamic_attribution_evidence(payload)
    assert receipt["received"] is True
    assert receipt["digest_verified"] is True
    assert receipt["status"] == "RECEIVED_DIGEST_VERIFIED"
    assert receipt["planner_consumed"] is False
    assert receipt["consumption_status"] == "EVIDENCE_VISIBLE_PLANNER_NOT_CONSUMED"

    # JSON round-trip keeps the evidence digest recomputable.
    round_tripped = json.loads(json.dumps(payload, allow_nan=False))
    receipt_rt = wli._scene_dynamic_attribution_evidence(round_tripped)
    assert receipt_rt["digest_verified"] is True


def test_10b_wp2_result_reports_dynamic_attribution_received():
    capture = _capture_for_wp2()
    target = bay03_alignment_target(task_id="wp2a-test")
    payload = lp.build_live_scene_geometry_input(
        scene_id=RUNTIME_SCENE_ID,
        captured_at_utc=TS,
        map_name=MAP,
        carla_endpoint=ENDPOINT,
        runtime_state=_runtime_state(),
        capture=capture,
        target=target,
        scene_revision="rev-1",
        boundary_status="BOUNDARY_UNVERIFIED",
        boundary_evidence={"status": "BOUNDARY_UNVERIFIED", "source": "test"},
    )
    # Stop before the planner by omitting forward evidence validity (it expires
    # or is resolved as not-live), but the result still carries the receipt.
    result = wli.run_live_wp2_r2_staging_planning(
        task_id="wp2a-test",
        scene_input=payload,
        target=target,
        now_utc=None,
    )
    receipt = result["dynamic_attribution_evidence"]
    assert receipt["received"] is True
    assert receipt["consumption_status"] == "EVIDENCE_VISIBLE_PLANNER_NOT_CONSUMED"
    assert receipt["planner_consumed"] is False
    assert result["input_lineage"]["dynamic_actor_attribution"]["received"] is True
    assert result["live_scene_input"]["dynamic_attribution_status"] == "PROVIDED"
    assert result["live_scene_input"]["dynamic_attribution_cell_count"] >= 1


# --------------------------------------------------------------------------- #
# 12. Missing serialized evidence is detectable
# --------------------------------------------------------------------------- #


def test_12_missing_serialized_evidence_is_detected():
    # No dynamic blocks at all -> receipt says ABSENT (not silently valid).
    scene_input = {
        "schema": lp.LIVE_SCENE_GEOMETRY_SCHEMA,
        "adapter_status": "READY_FOR_WP2_R2_LIVE_PLANNING",
        "obstacle_points": [],
        "live_ego_pose": {"status": "UNKNOWN_MISSING_LIVE_EGO"},
    }
    receipt = wli._scene_dynamic_attribution_evidence(scene_input)
    assert receipt["received"] is False
    assert receipt["status"] == "ABSENT"
    assert receipt["planner_consumed"] is False

    # Missing digest inside a present block -> unverified, not accepted.
    block = {
        "schema": lp.LIVE_DYNAMIC_ATTRIBUTION_SCHEMA,
        "status": "PROVIDED",
        "cells": [],
    }
    identity = {"schema": lp.LIVE_DYNAMIC_IDENTITY_SCHEMA, "status": "PROVIDED"}
    receipt = wli._scene_dynamic_attribution_evidence(
        {
            "dynamic_actor_identity": identity,
            "dynamic_actor_to_cell_attribution": block,
        }
    )
    assert receipt["received"] is True
    assert receipt["digest_verified"] is False
    assert receipt["status"] == "RECEIVED_DIGEST_MISMATCH"
