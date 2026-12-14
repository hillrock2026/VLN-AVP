"""CAP-16-02-01: runtime temporal association after reobserve.

Covers the two confirmed root-cause classes of the production failure
``RUNTIME_STATE_INVALID / TEMPORAL_MISMATCH``:

* the ego of record was only ever the scene-snapshot ego, whose world frame
  is older than the occupancy capture frame (cap-15-06-03-06 signature);
* the reobserve recovery path re-consumed a runtime state whose occupancy
  capture window itself was unstable, so the mismatch could never heal
  (cap-16-01-05 signature).

The fix under test: a frame-anchored ego recheck captured inside the
occupancy capture's stable world frame is associated instead of the older
scene-snapshot ego, under the same fail-closed temporal rules. No CARLA,
Taichu or Kernel call is involved.
"""

from __future__ import annotations

import math
from types import SimpleNamespace

import pytest

from vln.carla.live_planning import LiveOccupancyCapture, build_live_runtime_state
from vln.carla.north_corridor_inventory import Rotation, Vec3
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    CellGrid,
)
from vln.carla.parking_geometry import Footprint
from vln.carla.runtime_occupancy import ObservationView, RuntimeOccupancySnapshot
from vln.carla.runtime_scene_state import (
    ASSOCIATION_ASSOCIATED,
    ASSOCIATION_EGO_UNAVAILABLE,
    ASSOCIATION_PARTIAL,
    ASSOCIATION_TEMPORAL_MISMATCH,
    FLOOR_EVIDENCE_AVAILABLE,
    OccupancyCaptureClock,
    RuntimeFloorEvidence,
    STATE_CLEAR_AT_TESTED_QUERY,
    STATE_OCCUPIED,
    STATE_UNKNOWN,
    associate_runtime_scene_state,
)
from vln.carla.scene_constraints import (
    ENTRY_FEASIBILITY_NOT_EVALUATED,
    TARGET_BINDING_NOT_BOUND,
    CandidateConstraint,
    SceneConstraintSet,
)
from vln.carla.scene_geometry import FloorLevelCandidate
from vln.carla.scene_snapshot import (
    COORDINATE_FRAME,
    UNITS,
    CollectionStatus,
    EgoState,
    GeometryEvidence,
    OccupancyEvidence,
    RoadTopology,
    SceneSnapshot,
    collect_frame_anchored_ego,
)

TS = "2026-01-01T00:00:00+00:00"
TS_LATER = "2026-01-01T01:00:00+00:00"
MAP = "TestMap"
ENDPOINT = "127.0.0.1:2000"
STATIC_SNAPSHOT = "snap-static-00"
RUNTIME_SNAPSHOT = "snap-runtime-02"
RUNTIME_SCENE_ID = f"{MAP}:{RUNTIME_SNAPSHOT}"
MODEL_ID = "scene-geometry-snap-static-00"
FOOTPRINT = Footprint(2.5, 1.2, 0.0)


# --------------------------------------------------------------------------- #
# Fixtures (same shape as the AB-03-02-02 association fixtures)
# --------------------------------------------------------------------------- #


def _candidate(key="key-a", candidate_id="cand:a", center=(0.0, 0.0, 0.0)):
    corners = tuple(
        (center[0] + lx, center[1] + ly)
        for lx, ly in (
            (2.5, 1.2),
            (2.5, -1.2),
            (-2.5, 1.2),
            (-2.5, -1.2),
        )
    )
    return CandidateConstraint(
        constraint_candidate_key=key,
        original_candidate_id=candidate_id,
        level_id="L1",
        candidate_status="DISCOVERED",
        center_world_m=center,
        heading_deg=0.0,
        length_m=5.0,
        width_m=2.4,
        polygon_xy_m=corners,
        supported_sides=(),
        supported_side_count=0,
        physical_support_count=0,
        open_side=None,
        boundary_object_ids=(),
        source_object_ids=(),
        source_snapshot_id=STATIC_SNAPSHOT,
        source_model_id=MODEL_ID,
        approach=None,
        geometry_evidence=(),
        uncertainty=(),
        not_occupancy_note="test fixture",
        occupancy_status="UNKNOWN",
        target_binding_status=TARGET_BINDING_NOT_BOUND,
        entry_feasibility_status=ENTRY_FEASIBILITY_NOT_EVALUATED,
        is_effective_constraint_candidate=True,
        is_executable_maneuver=False,
    )


def _constraint_set(candidates):
    floor = FloorLevelCandidate(
        level_id="L1",
        z_m=0.0,
        support_object_count=4,
        support_area_m2=100.0,
        bounds_m=(-20.0, 20.0, -20.0, 20.0),
        level_status="DOMINANT",
        evidence=("test fixture",),
        limitations=(),
    )
    return SceneConstraintSet(
        schema_version="1",
        scene_id=f"{MAP}:{STATIC_SNAPSHOT}",
        snapshot_id=STATIC_SNAPSHOT,
        model_id=MODEL_ID,
        model_status="PARTIAL",
        timestamp_utc=TS,
        coordinate_frame=COORDINATE_FRAME,
        units=dict(UNITS),
        world_identity={"map_name": MAP, "carla_endpoint": ENDPOINT},
        floor_levels=(floor,),
        dominant_level_id="L1",
        ego_level_association="UNKNOWN",
        ego_level_id=None,
        candidates=tuple(candidates),
        candidate_status_counts={
            "DISCOVERED": len(candidates),
            "PARTIAL": 0,
            "UNKNOWN": 0,
            "REJECTED": 0,
        },
        static_obstacles=(),
        dynamic_obstacles=(),
        obstacle_status_counts={"KNOWN_OBSTACLE": 0, "UNKNOWN_OBSTACLE": 0},
        geometry_complete_obstacle_count=0,
        open_regions=(),
        relation_summary={},
        scene_bounds_summary={},
        extraction_status="PARTIAL",
        extraction_reasons=("test fixture",),
        source_provenance={},
        limitations=(),
    )


def _ego_state(
    *,
    available=True,
    actor_id=7,
    frame=10,
    x=1.0,
    y=2.0,
    yaw=0.0,
    source="test:live-ego",
    errors=(),
):
    if not available:
        return EgoState(
            available=False,
            actor_id=actor_id,
            role_name="",
            type_id="",
            world_location=None,
            world_rotation=None,
            linear_velocity=None,
            angular_velocity=None,
            acceleration=None,
            speed_mps=None,
            bounding_box=None,
            bounding_box_status="UNKNOWN",
            ground_footprint=(),
            length_m=None,
            width_m=None,
            height_m=None,
            waypoint=None,
            lane_samples=(),
            frame=frame,
            captured_at_utc=TS,
            source=source,
            errors=errors,
        )
    return EgoState(
        available=True,
        actor_id=actor_id,
        role_name="vln_ego_test",
        type_id="vehicle.test",
        world_location=Vec3(x, y, 0.0),
        world_rotation=Rotation(yaw_deg=yaw),
        linear_velocity=Vec3(0.0, 0.0, 0.0),
        angular_velocity=Vec3(0.0, 0.0, 0.0),
        acceleration=Vec3(0.0, 0.0, 0.0),
        speed_mps=0.0,
        bounding_box=None,
        bounding_box_status="UNKNOWN",
        ground_footprint=(),
        length_m=5.0,
        width_m=1.9,
        height_m=1.4,
        waypoint=None,
        lane_samples=(),
        frame=frame,
        captured_at_utc=TS,
        source=source,
        errors=errors,
    )


def _snapshot(*, ego=None, frame=10):
    ego_state = ego if ego is not None else _ego_state(frame=frame)
    return SceneSnapshot(
        snapshot_id=RUNTIME_SNAPSHOT,
        timestamp_utc=TS,
        world_identity={
            "map_name": MAP,
            "carla_endpoint": ENDPOINT,
            "frame_start": frame,
            "frame_end": frame,
        },
        coordinate_frame=COORDINATE_FRAME,
        units=dict(UNITS),
        ego_state=ego_state,
        actors=(),
        dynamic_obstacles=(),
        static_obstacles=(),
        road_topology=RoadTopology(
            map_name=MAP,
            map_available=True,
            projection_lane_type=None,
            topology_segment_count=0,
            ego_waypoint=None,
            ego_lane_samples=(),
            adjacent_lanes=(),
            drivable_area_status="TOPOLOGY_ONLY_NOT_VERIFIED",
            limitations=(),
            errors=(),
            captured_at_utc=TS,
            frame=frame,
        ),
        geometry_evidence=GeometryEvidence(
            available=True,
            environment_objects_total=0,
            environment_objects_selected=0,
            level_bounding_box_count=None,
            actor_world_box_count=0,
            region=None,
            sources=("test",),
            errors=(),
            limitations=(),
        ),
        occupancy_evidence=OccupancyEvidence(
            status="UNKNOWN",
            decision=None,
            reason="test",
            sources=(),
            limitations=(),
        ),
        collection_status=CollectionStatus(
            overall="PARTIAL" if ego_state.available else "INCOMPLETE",
            ego="COMPLETE" if ego_state.available else "UNAVAILABLE",
            actors="COMPLETE",
            static_objects="COMPLETE",
            road_topology="COMPLETE",
            geometry="COMPLETE",
            occupancy="UNKNOWN",
            frame_start=frame,
            frame_end=frame,
            captured_at_utc=TS,
            errors=(),
            warnings=(),
        ),
        source_provenance={"read_only": True},
    )


def _grid(statuses=None, *, nx=11, ny=11, origin=-5.0, step=1.0):
    values = statuses or (STATUS_CLEAR,) * (nx * ny)
    assert len(values) == nx * ny
    return CellGrid(
        origin_x=origin,
        origin_y=origin,
        step_m=step,
        nx=nx,
        ny=ny,
        statuses=tuple(values),
    )


def _occupancy(grid=None, *, scene_id=RUNTIME_SCENE_ID, timestamp_utc=TS):
    grid = grid or _grid()
    return RuntimeOccupancySnapshot(
        scene_id=scene_id,
        cells=grid,
        views=(
            ObservationView(
                observation_id="obs-01",
                source="test:read-only-capture",
                timestamp_utc=timestamp_utc,
                coverage_bounds_m=grid.coverage_bounds,
                cell_count=grid.nx * grid.ny,
            ),
        ),
        captured_at_utc=TS,
        source_run_id="run-01",
        merge_notes=(),
    )


def _clock(frame_before=10, frame_after=10, captured_at_utc=TS):
    return OccupancyCaptureClock(
        frame_before=frame_before,
        frame_after=frame_after,
        captured_at_utc=captured_at_utc,
        source="test:world.get_snapshot().frame",
    )


def _floor():
    return RuntimeFloorEvidence(
        status=FLOOR_EVIDENCE_AVAILABLE,
        level_id="L1",
        z_m=0.0,
        source="test:independent floor measurement",
        independent_of_candidate_geometry=True,
    )


def _associate(
    *,
    snapshot=None,
    occupancy=None,
    clock=None,
    ego_state=None,
    grid=None,
):
    return associate_runtime_scene_state(
        _constraint_set([_candidate()]),
        snapshot if snapshot is not None else _snapshot(),
        occupancy if occupancy is not None else _occupancy(grid),
        footprint=FOOTPRINT,
        capture_clock=clock if clock is not None else _clock(),
        runtime_scene_id=RUNTIME_SCENE_ID,
        runtime_floor_evidence=_floor(),
        capture_plane_z_m=0.0,
        capture_plane_source="test:measured floor plane",
        ego_state=ego_state,
    )


# --------------------------------------------------------------------------- #
# collect_frame_anchored_ego: frame-confirm protocol on a fake world
# --------------------------------------------------------------------------- #


class _FakeSnapshot:
    def __init__(self, frame):
        self.frame = frame


class _FakeActor:
    def __init__(self, actor_id=7, yaw=0.0):
        self.id = actor_id
        self.type_id = "vehicle.dodge.charger"
        self.attributes = {"role_name": "vln_ego"}
        self._yaw = yaw

    def get_transform(self):
        return SimpleNamespace(
            location=SimpleNamespace(x=1.0, y=2.0, z=0.5),
            rotation=SimpleNamespace(pitch=0.0, yaw=self._yaw, roll=0.0),
        )

    def get_velocity(self):
        return SimpleNamespace(x=0.0, y=0.0, z=0.0)

    def get_angular_velocity(self):
        return SimpleNamespace(x=0.0, y=0.0, z=0.0)

    def get_acceleration(self):
        return SimpleNamespace(x=0.0, y=0.0, z=0.0)


class _FakeWorld:
    """Frame script advanced by the test between ``get_snapshot`` calls."""

    def __init__(self, actor, frames):
        self.actor = actor
        self._frames = list(frames)

    def get_snapshot(self):
        frame = self._frames.pop(0) if self._frames else self._frames_current
        self._frames_current = frame
        return _FakeSnapshot(frame)

    def get_actor(self, actor_id):
        assert actor_id == self.actor.id
        return self.actor


def _anchored_world(*, frames, actor_id=7):
    world = _FakeWorld(_FakeActor(actor_id), frames)
    world._frames_current = frames[-1]
    return world


def test_anchored_ego_available_when_frame_is_confirmed_stable():
    world = _anchored_world(frames=[41, 41, 41])
    ego = collect_frame_anchored_ego(
        world, None, ego_actor_id=7, expected_frame=41, captured_at_utc=TS
    )
    assert ego.available is True
    assert ego.frame == 41
    assert ego.actor_id == 7
    assert (ego.world_location.x, ego.world_location.y) == (1.0, 2.0)
    assert ego.errors == ()
    assert "frame-anchored" in ego.source


def test_anchored_ego_unavailable_when_frame_moved_before_the_read():
    world = _anchored_world(frames=[40, 40, 40])
    ego = collect_frame_anchored_ego(
        world, None, ego_actor_id=7, expected_frame=41, captured_at_utc=TS
    )
    assert ego.available is False
    assert "frame moved before ego recheck" in " ".join(ego.errors)


def test_anchored_ego_unavailable_when_frame_moves_during_the_read():
    # Frame is correct on the pre-read, then ticks once while the ego
    # transform is read; the confirm read must refuse the pose.
    world = _anchored_world(frames=[41, 42, 42])
    ego = collect_frame_anchored_ego(
        world, None, ego_actor_id=7, expected_frame=41, captured_at_utc=TS
    )
    assert ego.available is False
    assert "frame advanced during ego recheck" in " ".join(ego.errors)


def test_anchored_ego_unavailable_when_actor_lookup_fails():
    class _NoActorWorld:
        def get_snapshot(self):
            return _FakeSnapshot(41)

        def get_actor(self, actor_id):
            raise RuntimeError("actor 7 does not exist")

    ego = collect_frame_anchored_ego(
        _NoActorWorld(), None, ego_actor_id=7, expected_frame=41
    )
    assert ego.available is False
    assert any("lookup failed" in item for item in ego.errors)


# --------------------------------------------------------------------------- #
# Association with a frame-anchored ego
# --------------------------------------------------------------------------- #


def test_stale_snapshot_ego_without_recheck_is_temporal_mismatch():
    # The cap-15-06-03-06 failure signature: occupancy window stable at
    # frame 200, but the only ego of record is the scene-snapshot ego from
    # frame 100. The validator must refuse it.
    state = _associate(
        snapshot=_snapshot(ego=_ego_state(frame=100), frame=100),
        clock=_clock(frame_before=200, frame_after=200),
    )
    assert state.association_status == ASSOCIATION_TEMPORAL_MISMATCH
    assert state.is_valid_runtime_state is False
    assert state.temporal_association.ego_frame == 100
    assert state.temporal_association.occupancy_frame_before == 200


def test_frame_anchored_ego_passes_where_the_snapshot_ego_is_stale():
    # The fix: the same stale-snapshot scene, but the occupancy capture
    # carries a frame-anchored ego recheck at the capture frame.
    state = _associate(
        snapshot=_snapshot(ego=_ego_state(frame=100), frame=100),
        clock=_clock(frame_before=200, frame_after=200),
        ego_state=_ego_state(frame=200, source="frame-anchored ego recheck"),
    )
    assert state.association_status == ASSOCIATION_ASSOCIATED
    assert state.is_valid_runtime_state is True
    assert state.ego.available is True
    assert state.ego.frame == 200
    assert (
        state.provenance["ego_source"]
        == "caller-supplied frame-anchored ego recheck"
    )
    # The scene-snapshot reference keeps recording the snapshot's own facts.
    assert state.runtime_snapshot.ego_available is True
    assert state.runtime_snapshot.frame_start == 100


def test_unstable_capture_window_stays_temporal_mismatch_even_anchored():
    # The cap-16-01-05 failure signature: the occupancy capture itself
    # advanced the world (frame_before != frame_after). A frame-anchored ego
    # cannot repair an unstable capture window and none may be substituted.
    state = _associate(
        snapshot=_snapshot(ego=_ego_state(frame=12121656), frame=12121656),
        clock=_clock(frame_before=12121861, frame_after=12121876),
        ego_state=_ego_state(frame=12121861),
    )
    assert state.association_status == ASSOCIATION_TEMPORAL_MISMATCH
    assert state.is_valid_runtime_state is False
    assert state.temporal_association.frames_advanced == 15


def test_unavailable_recheck_fails_closed_without_snapshot_fallback():
    # A requested recheck that could not anchor the ego is the ego of
    # record: the association refuses instead of reverting to the older
    # scene-snapshot ego.
    stale = _ego_state(frame=100)
    failed_recheck = _ego_state(
        available=False,
        actor_id=7,
        frame=100,
        source="frame-anchored ego recheck (expected world frame 200)",
        errors=("frame moved before ego recheck: expected 200, read 199",),
    )
    state = _associate(
        snapshot=_snapshot(ego=stale, frame=100),
        clock=_clock(frame_before=200, frame_after=200),
        ego_state=failed_recheck,
    )
    assert state.association_status == ASSOCIATION_EGO_UNAVAILABLE
    assert state.is_valid_runtime_state is False
    assert state.ego.available is False
    assert any(
        "refuses instead of reverting" in item for item in state.limitations
    )


def test_vehicle_identity_change_between_captures_is_refused():
    # The re-anchored ego reports a different live actor id than the scene
    # snapshot ego: the ego identity itself changed, so the pose must not be
    # associated with the old scene.
    state = _associate(
        snapshot=_snapshot(ego=_ego_state(actor_id=7, frame=100), frame=100),
        clock=_clock(frame_before=200, frame_after=200),
        ego_state=_ego_state(actor_id=99, frame=200),
    )
    assert state.association_status == ASSOCIATION_EGO_UNAVAILABLE
    assert state.is_valid_runtime_state is False
    assert any(
        "vehicle identity changed" in item for item in state.limitations
    )


def test_reobserve_rebuild_recovers_a_valid_runtime_state():
    # Offline model of the production reobserve rebuild: the original
    # association is invalid (stale ego frame), the rebuilt association uses
    # a fresh capture clock plus a frame-anchored ego and becomes valid.
    original = _associate(
        snapshot=_snapshot(ego=_ego_state(frame=12121656), frame=12121656),
        clock=_clock(frame_before=12121861, frame_after=12121876),
    )
    assert original.is_valid_runtime_state is False

    rebuilt = _associate(
        snapshot=_snapshot(ego=_ego_state(frame=12121656), frame=12121656),
        clock=_clock(
            frame_before=12121900,
            frame_after=12121900,
            captured_at_utc=TS_LATER,
        ),
        ego_state=_ego_state(frame=12121900),
    )
    assert rebuilt.is_valid_runtime_state is True
    assert rebuilt.association_status == ASSOCIATION_ASSOCIATED
    assert rebuilt.ego.frame == rebuilt.temporal_association.occupancy_frame_before


def test_timestamps_are_not_used_as_frame_proof():
    # Wall-clock timestamps stay advisory: an observation timestamp far from
    # the capture clock never flips the frame-based decision.
    state = _associate(
        snapshot=_snapshot(ego=_ego_state(frame=200), frame=200),
        clock=_clock(frame_before=200, frame_after=200),
        ego_state=_ego_state(frame=200),
        occupancy=_occupancy(timestamp_utc="2030-05-05T05:05:05+00:00"),
    )
    assert state.association_status == ASSOCIATION_ASSOCIATED
    assert state.temporal_association.observation_timestamps == (
        "2030-05-05T05:05:05+00:00",
    )


def test_unknown_occupancy_is_never_promoted_to_clear():
    grid = _grid((STATUS_UNKNOWN,) * (11 * 11))
    state = _associate(
        snapshot=_snapshot(ego=_ego_state(frame=200), frame=200),
        clock=_clock(frame_before=200, frame_after=200),
        ego_state=_ego_state(frame=200),
        grid=grid,
    )
    candidate = state.candidate_associations[0]
    assert candidate.tested_query_status == STATE_UNKNOWN
    assert candidate.occupancy_status == STATE_UNKNOWN
    assert candidate.association_status != ASSOCIATION_ASSOCIATED
    assert state.association_status == ASSOCIATION_PARTIAL


def test_occupied_cell_and_sticky_conflicts_are_preserved():
    grid = _grid()
    # One KNOWN cell at the grid centre, inside the candidate footprint, plus
    # a sticky conflicting-duplicate record for the same cell.
    centre = (5, 5)
    values = list(grid.statuses)
    values[centre[1] * 11 + centre[0]] = STATUS_KNOWN
    conflicted = _grid(tuple(values))
    occupancy = RuntimeOccupancySnapshot(
        scene_id=RUNTIME_SCENE_ID,
        cells=conflicted,
        views=(
            ObservationView(
                observation_id="obs-01",
                source="test:read-only-capture",
                timestamp_utc=TS,
                coverage_bounds_m=conflicted.coverage_bounds,
                cell_count=conflicted.nx * conflicted.ny,
            ),
        ),
        captured_at_utc=TS,
        source_run_id="run-01",
        merge_notes=(f"conflicting_duplicate:x{centre[0]}_y{centre[1]}",),
    )
    state = _associate(
        snapshot=_snapshot(ego=_ego_state(frame=200), frame=200),
        clock=_clock(frame_before=200, frame_after=200),
        ego_state=_ego_state(frame=200),
        occupancy=occupancy,
    )
    candidate = state.candidate_associations[0]
    assert candidate.tested_query_status == STATE_OCCUPIED
    assert candidate.occupancy_status == STATE_OCCUPIED
    assert candidate.occupancy_status != STATE_CLEAR_AT_TESTED_QUERY
    # The conflict evidence is preserved, never downgraded: the intersected
    # KNOWN cell stays a recorded conflict even though the association is
    # sound (grounding, not the association, blocks on occupancy).
    assert candidate.conflict_cell_ids == ("x5_y5",)
    assert candidate.known_cell_ids == ("x5_y5",)


def test_non_ego_actor_id_override_with_unknown_snapshot_ego_is_used():
    # When the scene snapshot has no ego at all, the anchored recheck is the
    # only ego evidence and must associate on its own frame identity.
    state = _associate(
        snapshot=_snapshot(ego=_ego_state(available=False, actor_id=None)),
        clock=_clock(frame_before=200, frame_after=200),
        ego_state=_ego_state(frame=200),
    )
    assert state.association_status == ASSOCIATION_ASSOCIATED
    assert state.is_valid_runtime_state is True


# --------------------------------------------------------------------------- #
# build_live_runtime_state composition
# --------------------------------------------------------------------------- #


def _live_capture(
    *,
    frame_before,
    frame_after,
    ego_recheck,
    scene_id=RUNTIME_SCENE_ID,
    grid=None,
):
    grid = grid or _grid()
    return LiveOccupancyCapture(
        occupancy=_occupancy(grid, scene_id=scene_id),
        grid=grid,
        frame_before=frame_before,
        frame_after=frame_after,
        captured_at_utc=TS_LATER,
        ego_excluded_cell_count=0,
        original_status_counts={"CLEAR": grid.nx * grid.ny},
        spec_metadata={},
        ego_recheck=ego_recheck,
    )


def _build_state(capture):
    return build_live_runtime_state(
        _constraint_set([_candidate()]),
        _snapshot(ego=_ego_state(frame=100), frame=100),
        capture,
        target=SimpleNamespace(
            bay_id="bay03",
            slot_node_id="park_slot",
            footprint=FOOTPRINT,
        ),
        candidate_key="key-a",
        runtime_scene_id=RUNTIME_SCENE_ID,
        source_paths={},
    )


def test_build_live_runtime_state_uses_the_frame_anchored_ego():
    capture = _live_capture(
        frame_before=200,
        frame_after=200,
        ego_recheck=_ego_state(
            frame=200,
            source="frame-anchored ego recheck at world frame 200",
        ),
    )
    state = _build_state(capture)
    assert state.is_valid_runtime_state is True
    assert state.ego.frame == 200
    assert state.ego.frame == capture.frame_before == capture.frame_after
    assert (
        state.provenance["ego_source"]
        == "caller-supplied frame-anchored ego recheck"
    )
    # Without a floor measurement the capture records UNKNOWN floor
    # evidence, so the candidate association is PARTIAL even though the
    # identity/temporal/ego gate itself passes.
    assert state.association_status == ASSOCIATION_PARTIAL


def test_build_live_runtime_state_without_recheck_keeps_snapshot_ego():
    # Backward-compatible behaviour: a capture without a recheck associates
    # the scene-snapshot ego and is refused when its frame differs.
    capture = _live_capture(frame_before=200, frame_after=200, ego_recheck=None)
    state = _build_state(capture)
    assert state.is_valid_runtime_state is False
    assert state.association_status == ASSOCIATION_TEMPORAL_MISMATCH
    assert state.provenance["ego_source"] == "scene_snapshot.ego_state"


def test_capture_to_dict_records_the_recheck():
    recheck = _ego_state(
        frame=200,
        source="frame-anchored ego recheck at world frame 200",
    )
    capture = _live_capture(frame_before=200, frame_after=200, ego_recheck=recheck)
    payload = capture.to_dict()
    assert payload["ego_recheck"]["available"] is True
    assert payload["ego_recheck"]["frame"] == 200
    assert "frame-anchored" in payload["ego_recheck"]["source"]

    empty = _live_capture(frame_before=200, frame_after=201, ego_recheck=None)
    assert empty.to_dict()["ego_recheck"] is None
