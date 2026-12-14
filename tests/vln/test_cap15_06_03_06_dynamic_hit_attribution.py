"""CAP-15-06-03-06: ego-aware dynamic hit attribution and merge compatibility.

Offline tests only. No CARLA connection, no model, no Kernel, no motion.
"""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from vln.carla.dynamic_hit_attribution import (
    ATTRIBUTION_EGO_CONFIRMED,
    ATTRIBUTION_INVALID,
    ATTRIBUTION_MIXED,
    ATTRIBUTION_NO_BODY_HIT,
    ATTRIBUTION_NO_OVERLAP,
    ATTRIBUTION_NON_EGO_CONFIRMED,
    ATTRIBUTION_STATIC_BODY_HIT,
    ATTRIBUTION_UNATTRIBUTED,
    HIT_ENVIRONMENT,
    HIT_INVALID,
    HIT_VALID_ACTOR,
    ActorBox,
    DynamicIdentityEvidence,
    ProbeHit,
    ProbeRigEvidence,
    classify_cell_dynamic_attribution,
)
from vln.carla.north_corridor_inventory import (
    ATTRIBUTION_AMBIGUOUS,
    ATTRIBUTION_UNIQUE,
    RayHit,
    RayQuery,
    Vec3,
)
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    CellGrid,
)
from vln.carla.north_w6_required_region_capture import (
    CLASS_CLEAR_AT_TESTED_QUERY,
    CLASS_KNOWN_OBSTACLE,
    CLASS_UNKNOWN,
    CaptureCell,
    CapturePlan,
    capture_required_region,
    classify_ground_query,
    combine_cell_status,
)
from vln.carla.parking_geometry import Footprint
from vln.carla.planner_observation_requirements import (
    merge_observation_into_grid,
)
from vln.carla.runtime_occupancy import ObservationView, RuntimeOccupancySnapshot

TS = "2026-11-27T00:00:00+00:00"
TS_NEW = "2026-11-27T00:01:00+00:00"


# --------------------------------------------------------------------------- #
# Per-hit classifier
# --------------------------------------------------------------------------- #


def _classify(**kwargs):
    defaults = dict(
        overlap_actor_ids=("99",),
        ego_actor_id=99,
        ego_hit_count=0,
        non_ego_hit_counts={},
        static_body_hit_count=0,
        unattributed_hit_count=0,
        invalid_hit_count=0,
        sample_count=10,
        rig_valid=True,
        probe_available=True,
    )
    defaults.update(kwargs)
    return classify_cell_dynamic_attribution(**defaults)


def test_01_ego_hit_identity_is_confirmed_only_for_ego_actor():
    result = _classify(ego_hit_count=4)
    assert result.classification == ATTRIBUTION_EGO_CONFIRMED
    assert result.allows_ego_exclusion is True
    assert result.ego_overlap is True


def test_02_non_ego_hit_is_not_cleared_by_ego_exclusion():
    result = _classify(
        overlap_actor_ids=("99", "100"),
        non_ego_hit_counts={"100": 2},
    )
    assert result.classification == ATTRIBUTION_NON_EGO_CONFIRMED
    assert result.allows_ego_exclusion is False


def test_03_mixed_hits_never_produce_a_clear():
    result = _classify(
        overlap_actor_ids=("99", "100"),
        ego_hit_count=2,
        non_ego_hit_counts={"100": 1},
    )
    assert result.classification == ATTRIBUTION_MIXED
    assert result.allows_ego_exclusion is False


def test_04_missing_actor_identity_stays_unattributed():
    result = _classify(probe_available=False)
    assert result.classification == ATTRIBUTION_UNATTRIBUTED
    assert "NO_RAY_HIT_IDENTITY_CAPABILITY" in result.reasons
    assert result.allows_ego_exclusion is False


def test_05_invalid_actor_reference_stays_unknown():
    result = _classify(invalid_hit_count=1)
    assert result.classification == ATTRIBUTION_INVALID
    assert "UNRESOLVED_ACTOR_REFERENCE" in result.reasons
    invalid_rig = _classify(rig_valid=False)
    assert invalid_rig.classification == ATTRIBUTION_INVALID


def test_stateless_ego_bbox_without_a_hit_never_clears():
    result = _classify(ego_hit_count=0)
    assert result.classification == ATTRIBUTION_NO_BODY_HIT


def test_non_ego_overlap_without_a_resolved_hit_stays_unknown():
    result = _classify(overlap_actor_ids=("99", "100"))
    assert result.classification == ATTRIBUTION_UNATTRIBUTED


def test_static_body_hit_is_not_attributed_to_the_ego():
    result = _classify(static_body_hit_count=1, ego_hit_count=1)
    assert result.classification == ATTRIBUTION_STATIC_BODY_HIT


def test_undersampled_cell_stays_unattributed():
    result = _classify(ego_hit_count=1, sample_count=0)
    assert result.classification == ATTRIBUTION_UNATTRIBUTED


def test_no_overlap_is_neutral():
    result = _classify(overlap_actor_ids=())
    assert result.classification == ATTRIBUTION_NO_OVERLAP


# --------------------------------------------------------------------------- #
# DynamicIdentityEvidence: real identity per hit, fail closed on any doubt
# --------------------------------------------------------------------------- #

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


def _hit(x, y, z, actor_id, validity=HIT_VALID_ACTOR, idx=None):
    return ProbeHit(
        world_xyz=(x, y, z),
        object_idx=(0 if actor_id is None else int(actor_id)) if idx is None else idx,
        object_tag=14,
        actor_id=actor_id,
        validity=validity,
        cos_inc_angle=0.99,
    )


def _evidence(hits, *, boxes=None, rigs=None, valid=True):
    boxes = boxes or {"99": EGO_BOX, "100": OTHER_BOX}
    if rigs is None:
        rigs = tuple(
            ProbeRigEvidence(
                actor_id=actor_id,
                origin_world=(0.0, 0.0, 7.5),
                frames=(1, 2),
                detection_count=10,
                actor_returns=5,
                valid=True,
                reasons=(),
            )
            for actor_id in boxes
        )
    return DynamicIdentityEvidence(
        scene_id="scene-test",
        ego_actor_id=99,
        captured_at_utc=TS,
        frame_before=0,
        frame_after=2,
        rigs=rigs,
        hits=tuple(hits),
        actor_boxes=boxes,
        valid=valid,
    )


def _cell_attribution(evidence, *, overlaps=("99",), x=0.0, y=0.0, live_boxes=None):
    return evidence.classify_cell(
        x=x,
        y=y,
        resolution_m=0.2,
        overlap_actor_ids=overlaps,
        live_actor_boxes=live_boxes,
        body_lower_m=5.806,
        body_top_m=7.319,
    )


def test_evidence_resolves_ego_only_cell():
    evidence = _evidence([_hit(0.0, 0.05, 6.15, "99")])
    assert _cell_attribution(evidence).classification == ATTRIBUTION_EGO_CONFIRMED


def test_evidence_keeps_non_ego_cell_unknown():
    evidence = _evidence([_hit(0.0, 0.0, 6.15, "100")])
    result = _cell_attribution(evidence, overlaps=("99", "100"))
    assert result.classification == ATTRIBUTION_NON_EGO_CONFIRMED


def test_evidence_mixed_cell_is_unknown():
    evidence = _evidence(
        [_hit(0.0, 0.0, 6.15, "99"), _hit(0.05, 0.0, 6.20, "100")]
    )
    result = _cell_attribution(evidence, overlaps=("99", "100"))
    assert result.classification == ATTRIBUTION_MIXED


def test_evidence_invalid_hit_in_body_band_is_invalid():
    evidence = _evidence([_hit(0.0, 0.0, 6.15, None, HIT_INVALID, idx=12345)])
    assert _cell_attribution(evidence).classification == ATTRIBUTION_INVALID


def test_evidence_missing_rig_is_invalid():
    evidence = _evidence([_hit(0.0, 0.0, 6.15, "99")], boxes={"99": EGO_BOX})
    result = _cell_attribution(evidence, overlaps=("99", "100"))
    assert result.classification == ATTRIBUTION_INVALID
    assert result.rig_valid is False


def test_evidence_actor_geometry_change_is_invalid():
    evidence = _evidence([_hit(0.0, 0.0, 6.15, "99")])
    moved = ActorBox(
        actor_id="99",
        type_id="vehicle.test",
        x_span=(0.0, 0.6),
        y_span=(-0.3, 0.3),
        z_span=(5.85, 6.45),
        is_ego=True,
    )
    result = _cell_attribution(evidence, live_boxes={"99": moved})
    assert result.classification == ATTRIBUTION_INVALID


def test_evidence_ground_hit_does_not_confirm_ego_occupancy():
    # A floor-level sample is a real sample of the cell, but it is not a
    # body-band dynamic hit and cannot confirm ego occupancy.
    evidence = _evidence([_hit(0.0, 0.0, 5.80, None, HIT_ENVIRONMENT, idx=0)])
    assert _cell_attribution(evidence).classification == ATTRIBUTION_NO_BODY_HIT


# --------------------------------------------------------------------------- #
# Production capture path with a fake world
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
    def __init__(self, x, y, z):
        self.location = _Vec(x, y, z)
        self.rotation = _Rot()


class _EnvObject:
    def __init__(self, object_id, name, box):
        self.id = object_id
        self.name = name
        self.type = "STATIC"
        self.bounding_box = box
        self.transform = _Transform(box.location.x, box.location.y, box.location.z)


class _Actor:
    def __init__(self, actor_id, x, y, hx=0.3, hy=0.3, hz=0.3):
        self.id = actor_id
        self.type_id = "vehicle.test"
        self.bounding_box = _Box(0.0, 0.0, hz, hx, hy, hz)
        self._transform = _Transform(x, y, 5.8)
        self.is_alive = True

    def get_transform(self):
        return self._transform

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
    def __init__(self, *, objects=(), actors=(), phantom_hits=()):
        self._objects = tuple(objects)
        self._actors = tuple(actors)
        self._phantom_hits = tuple(phantom_hits)

    def get_environment_objects(self, label):
        return self._objects

    def get_actors(self):
        return self._actors

    def cast_ray(self, origin, endpoint):
        boxes = [item.bounding_box for item in self._objects]
        for x, y, z in self._phantom_hits:
            if abs(origin.x - x) < 1e-9 and abs(origin.y - y) < 1e-9:
                boxes.append(_Box(x, y, z, 0.001, 0.001, 0.01))
        for x, y, z in _segment(origin, endpoint):
            for box in boxes:
                if _inside((x, y, z), box):
                    return [_Hit(_Vec(x, y, z))]
        return []


def _plan(*, obstacle_boxes=()):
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
        footprint=Footprint(half_length=2.503, half_width=0.94),
        sample_step_m=0.1,
        ground_top_m=5.801,
        body_bottom_m=5.778508,
        body_top_m=7.318822,
        effective_body_lower_m=5.806,
        vertical_origin_z_m=9.62,
        vertical_endpoint_z_m=5.30,
        horizontal_heights_m=(5.82, 6.10, 6.55, 7.00),
        obstacle_boxes=tuple(obstacle_boxes),
        source_paths={},
        source_hashes={},
        manifest_input_hashes={},
    )


def _floor_objects(count=1, *, top=5.801):
    objects = []
    for index in range(count):
        objects.append(
            _EnvObject(
                f"floor{index}",
                f"floor{index}",
                _Box(0.0, 0.0, top - 0.002, 60.0, 10.0, 0.002),
            )
        )
    return tuple(objects)


def _run_capture(*, objects=(), actors=(), evidence=None, phantom_hits=(), plan=None):
    world = _World(objects=objects, actors=actors, phantom_hits=phantom_hits)
    result = capture_required_region(
        plan or _plan(),
        world,
        _Carla,
        run_id="test",
        timestamp_utc=TS,
        dynamic_identity_evidence=evidence,
    )
    return result.cells[0]


def _ego_evidence(hits, *, valid=True):
    return _evidence(hits, valid=valid)


def test_capture_unverified_dynamic_overlap_stays_unknown_without_probe():
    record = _run_capture(
        objects=_floor_objects(),
        actors=(_Actor(99, 0.0, 0.0),),
    )
    assert record["final_status"] == CLASS_UNKNOWN
    assert record["final_cause"] == "DYNAMIC_ACTOR_OVERLAP_UNVERIFIED_STATIC_SPACE"
    assert record["dynamic_hit_attribution"] is None


def test_capture_ego_hit_ring_cell_clears_only_with_real_identity():
    record = _run_capture(
        objects=_floor_objects(),
        actors=(_Actor(99, 0.0, 0.0),),
        evidence=_ego_evidence([_hit(0.0, 0.0, 6.15, "99")]),
    )
    assert record["final_status"] == CLASS_CLEAR_AT_TESTED_QUERY
    attribution = record["dynamic_hit_attribution"]
    assert attribution["classification"] == ATTRIBUTION_EGO_CONFIRMED
    assert attribution["ego_hit_count"] == 1
    assert record["unresolved_attribution"] is False


def test_capture_ring_cell_without_a_body_hit_stays_unknown():
    record = _run_capture(
        objects=_floor_objects(),
        actors=(_Actor(99, 0.0, 0.0),),
        evidence=_ego_evidence(
            [_hit(0.0, 0.0, 5.80, None, HIT_ENVIRONMENT, idx=0)]
        ),
    )
    assert record["final_status"] == CLASS_UNKNOWN
    assert (
        record["final_cause"] == "DYNAMIC_HIT_NO_BODY_BAND_HIT"
    )


def test_capture_non_ego_hit_is_preserved_as_unknown():
    record = _run_capture(
        objects=_floor_objects(),
        actors=(_Actor(99, 0.0, 0.0), _Actor(100, 0.0, 0.0)),
        evidence=_ego_evidence([_hit(0.0, 0.0, 6.15, "100")]),
    )
    assert record["final_status"] == CLASS_UNKNOWN
    assert (
        record["final_cause"]
        == "DYNAMIC_HIT_NON_EGO_HIT_CONFIRMED"
    )


def test_capture_mixed_hits_stay_unknown():
    record = _run_capture(
        objects=_floor_objects(),
        actors=(_Actor(99, 0.0, 0.0), _Actor(100, 0.0, 0.0)),
        evidence=_ego_evidence(
            [_hit(0.0, 0.0, 6.15, "99"), _hit(0.05, 0.0, 6.2, "100")]
        ),
    )
    assert record["final_status"] == CLASS_UNKNOWN
    assert record["final_cause"] == "DYNAMIC_HIT_MIXED_HITS"


def test_capture_known_obstacle_is_not_overridden_by_ego_evidence():
    obstacle = _EnvObject(
        "column", "column", _Box(0.0, 0.0, 6.5, 0.2, 0.2, 0.2)
    )
    record = _run_capture(
        objects=(*_floor_objects(), obstacle),
        actors=(_Actor(99, 0.0, 0.0),),
        evidence=_ego_evidence([_hit(0.0, 0.0, 6.15, "99")]),
    )
    assert record["final_status"] == CLASS_KNOWN_OBSTACLE
    assert record["dynamic_hit_attribution"]["classification"] == (
        ATTRIBUTION_EGO_CONFIRMED
    )


def test_capture_invalid_probe_never_produces_clear():
    record = _run_capture(
        objects=_floor_objects(),
        actors=(_Actor(99, 0.0, 0.0),),
        evidence=_ego_evidence([_hit(0.0, 0.0, 6.15, "99")], valid=False),
    )
    assert record["final_status"] == CLASS_UNKNOWN
    assert record["final_cause"] == "DYNAMIC_HIT_INVALID_HIT"


def test_capture_static_body_hit_in_probe_stays_unknown():
    record = _run_capture(
        objects=_floor_objects(),
        actors=(_Actor(99, 0.0, 0.0),),
        evidence=_ego_evidence(
            [
                _hit(0.0, 0.0, 6.15, "99"),
                _hit(0.05, 0.0, 6.3, None, HIT_ENVIRONMENT, idx=0),
            ]
        ),
    )
    assert record["final_status"] == CLASS_UNKNOWN
    assert record["final_cause"] == "DYNAMIC_HIT_STATIC_BODY_HIT_PRESENT"


# --------------------------------------------------------------------------- #
# Structural ground evidence
# --------------------------------------------------------------------------- #


def _ground_hit(z=5.801, ids=("floor0", "floor1", "floor2")):
    return RayHit(
        location=Vec3(0.0, 0.0, z),
        label=0,
        label_repr="NONE",
        distance_m=0.0,
        at_query_origin=False,
        candidate_object_ids=tuple(ids),
        attribution=ATTRIBUTION_AMBIGUOUS,
    )


def _ground_query(hits):
    return RayQuery(
        query_id="ground",
        purpose="ground_probe",
        api="test",
        timestamp_utc=TS,
        origin=Vec3(0.0, 0.0, 6.9),
        endpoint=Vec3(0.0, 0.0, 5.5),
        z_m=6.9,
        floor_z_m=5.801,
        hits=tuple(hits),
    )


def test_ground_unattributed_hit_is_not_ego_attributed():
    evidence = classify_ground_query(
        _ground_query([_ground_hit()]),
        expected_ground_z_m=5.801,
    )
    assert evidence.status == "INVALID"
    assert evidence.cause == "UNATTRIBUTED_GROUND_HIT"
    assert evidence.attribution is None


def test_ground_coplanar_floor_meshes_are_accepted_when_all_are_ground():
    spans = {f"floor{i}": (5.799, 5.801) for i in range(3)}
    evidence = classify_ground_query(
        _ground_query([_ground_hit()]),
        expected_ground_z_m=5.801,
        object_z_spans=spans,
        body_lower_z_m=5.806,
    )
    assert evidence.status == "VALID"
    assert evidence.cause is None
    assert evidence.attribution == "GROUND_SURFACE_COPLANAR_MESHES"
    assert evidence.candidate_object_ids == ("floor0", "floor1", "floor2")


def test_ground_coplanar_rule_rejects_a_body_band_candidate():
    spans = {
        "floor0": (5.799, 5.801),
        "floor1": (5.799, 5.801),
        "floor2": (5.799, 6.50),
    }
    evidence = classify_ground_query(
        _ground_query([_ground_hit()]),
        expected_ground_z_m=5.801,
        object_z_spans=spans,
        body_lower_z_m=5.806,
    )
    assert evidence.status == "INVALID"
    assert evidence.cause == "UNATTRIBUTED_GROUND_HIT"


def test_ground_coplanar_rule_requires_known_object_spans():
    evidence = classify_ground_query(
        _ground_query([_ground_hit()]),
        expected_ground_z_m=5.801,
        object_z_spans={"floor0": (5.799, 5.801)},
        body_lower_z_m=5.806,
    )
    assert evidence.status == "INVALID"


def test_capture_structural_cell_with_three_floor_meshes_becomes_clear():
    record = _run_capture(
        objects=_floor_objects(3),
        actors=(),
    )
    assert record["ground_query"]["attribution"] == (
        "GROUND_SURFACE_COPLANAR_MESHES"
    )
    assert record["final_status"] == CLASS_CLEAR_AT_TESTED_QUERY


def test_capture_unattributed_structural_ground_stays_unknown():
    # A floor-level hit that is not inside any environment object cannot be
    # confirmed as a legal ground surface, so the cell stays UNKNOWN.
    record = _run_capture(objects=(), phantom_hits=((0.0, 0.0, 5.8),))
    assert record["ground_query"]["status"] == "INVALID"
    assert record["ground_query"]["cause"] == "UNATTRIBUTED_GROUND_HIT"
    assert record["final_status"] == CLASS_UNKNOWN
    assert record["final_cause"] in (
        "GROUND_EVIDENCE_INVALID:UNATTRIBUTED_GROUND_HIT",
        "BODY_HIT_UNATTRIBUTED_OR_NON_VOLUMETRIC",
    )


def test_capture_ground_blocked_by_a_body_band_object_is_not_accepted():
    extra = _EnvObject("wall", "wall", _Box(0.0, 0.0, 6.5, 0.05, 0.05, 0.5))
    record = _run_capture(objects=(*_floor_objects(3), extra), actors=())
    assert record["ground_query"]["status"] == "INVALID"
    assert record["ground_query"]["attribution"] is None
    assert record["final_status"] == CLASS_KNOWN_OBSTACLE


# --------------------------------------------------------------------------- #
# Production merge compatibility
# --------------------------------------------------------------------------- #


def _grid(statuses, *, origin=0.0, step=1.0, nx=4, ny=4):
    return CellGrid(
        origin_x=origin,
        origin_y=origin,
        step_m=step,
        nx=nx,
        ny=ny,
        statuses=tuple(statuses),
    )


def _snapshot(grid, *, scene_id="scene-test", ts=TS, run_id="run-1"):
    x0, x1, y0, y1 = grid.coverage_bounds
    view = ObservationView(
        observation_id="obs",
        source="test",
        timestamp_utc=ts,
        coverage_bounds_m=(x0, x1, y0, y1),
        cell_count=grid.nx * grid.ny,
    )
    return RuntimeOccupancySnapshot(
        scene_id=scene_id,
        cells=grid,
        views=(view,),
        captured_at_utc=ts,
        source_run_id=run_id,
    )


def _merge_case(*, obs_scene="scene-test", obs_origin=0.0, obs_step=1.0):
    primary = _grid([STATUS_UNKNOWN] * 16)
    observation = _grid(
        [STATUS_CLEAR] * 16, origin=obs_origin, step=obs_step
    )
    return _snapshot(primary), _snapshot(
        observation,
        scene_id=obs_scene,
        ts=TS_NEW,
        run_id="run-2",
    )


def test_merge_rejects_scene_identity_mismatch():
    primary, observation = _merge_case(obs_scene="other-scene")
    result = merge_observation_into_grid(primary, observation)
    assert result.compatible is False
    assert result.changed is False
    assert result.cells.status(0, 0) == STATUS_UNKNOWN
    assert any(
        reason.startswith("MERGE_SCENE_IDENTITY_MISMATCH")
        for reason in result.reasons
    )


def test_merge_rejects_missing_scene_identity():
    from types import SimpleNamespace

    primary, observation = _merge_case()
    blank = SimpleNamespace(
        cells=observation.cells,
        scene_id="",
        captured_at_utc=observation.captured_at_utc,
    )
    result = merge_observation_into_grid(primary, blank)
    assert result.compatible is False
    assert "MERGE_SCENE_IDENTITY_UNAVAILABLE" in result.reasons


def test_merge_rejects_grid_step_mismatch():
    primary, observation = _merge_case(obs_step=0.5)
    result = merge_observation_into_grid(primary, observation)
    assert result.compatible is False
    assert any(
        reason.startswith("MERGE_GRID_STEP_MISMATCH")
        for reason in result.reasons
    )


def test_merge_rejects_non_integer_origin_offset():
    primary, observation = _merge_case(obs_origin=0.25)
    result = merge_observation_into_grid(primary, observation)
    assert result.compatible is False
    assert any(
        reason.startswith("MERGE_GRID_ORIGIN_NOT_ALIGNED")
        for reason in result.reasons
    )


def test_merge_rejects_ambiguous_half_cell_offset():
    primary, observation = _merge_case(obs_origin=0.5)
    result = merge_observation_into_grid(primary, observation)
    assert result.compatible is False
    assert any(
        reason.startswith("MERGE_AMBIGUOUS_HALF_CELL_MAPPING")
        for reason in result.reasons
    )
    assert result.cells.status(0, 0) == STATUS_UNKNOWN


def test_merge_accepts_a_grid_aligned_observation():
    primary, observation = _merge_case(obs_origin=1.0)
    result = merge_observation_into_grid(primary, observation)
    assert result.compatible is True
    assert result.changed is True
    assert result.cells.status(1, 1) == STATUS_CLEAR


def test_merge_still_never_downgrades_a_known_obstacle():
    primary = _grid([STATUS_KNOWN] * 16)
    observation = _grid([STATUS_CLEAR] * 16)
    result = merge_observation_into_grid(
        _snapshot(primary), _snapshot(observation, ts=TS_NEW, run_id="run-2")
    )
    assert result.compatible is True
    assert result.changed is False
    assert result.cells.status(0, 0) == STATUS_KNOWN