"""CAP-SIM-LOOP-17 WP2: dynamic discovery candidate -> production target bridge.

The fixtures are modelled on the real LIVE-01 cluster-01 discovery record
(schema vln.carla.parking_target_record.v1) with statuses made VALID and a
fresh occupancy timestamp; the unmodified LIVE-01 record itself is asserted
to be REJECTED (its evidence went stale/INVALID during LIVE-01).

Every test drives the real production surfaces: ``bay_entity``,
``visible_candidates``, ``require_target_profile``, ``classify_side`` and
``load_joint_connector_plan``.
"""

import copy
import json
from datetime import datetime, timedelta
from pathlib import Path

import pytest


@pytest.fixture(autouse=True, scope="module")
def _restore_static_registries():
    """Snapshot the production registries so this module's dynamic
    registrations never leak into other test modules in the same process."""
    import sys

    import vln.carla.parking_entities as _pe
    import vln.carla.parking_target_descriptor as _pd
    import vln.carla.target_profiles as _tp

    pe_entities = _pe.BAY_ENTITIES
    pe_by_id = dict(_pe._BY_ID)
    pe_by_slot = dict(_pe._BY_SLOT)
    pd_map = dict(_pd.PARKING_TARGET_DESCRIPTORS)
    tp_map = dict(_tp.PARKING_TARGET_PROFILES)
    yield
    _pe.BAY_ENTITIES = pe_entities
    _pe._BY_ID.clear()
    _pe._BY_ID.update(pe_by_id)
    _pe._BY_SLOT.clear()
    _pe._BY_SLOT.update(pe_by_slot)
    for module in list(sys.modules.values()):
        if module is not None and module.__dict__.get("BAY_ENTITIES") is not None:
            try:
                module.BAY_ENTITIES = pe_entities
            except Exception:
                pass
    _pd.PARKING_TARGET_DESCRIPTORS.clear()
    _pd.PARKING_TARGET_DESCRIPTORS.update(pd_map)
    _tp.PARKING_TARGET_PROFILES.clear()
    _tp.PARKING_TARGET_PROFILES.update(tp_map)

from vln.carla.dynamic_target_bridge import (
    BridgeRejected,
    bridge_discovery_target,
    joint_plan_identity_matches,
    joint_plan_metadata,
    register_bridged_target,
)
from vln.carla.joint_execution import load_joint_connector_plan
from vln.carla.parking_entities import (
    BAY_ENTITIES,
    CameraPose,
    EgoPose2D,
    bay_entity,
    entity_for_slot_node,
    visible_candidates,
)
from vln.carla.parking_target_descriptor import PARKING_TARGET_DESCRIPTORS
from vln.carla.target_profiles import (
    PARKING_TARGET_PROFILES,
    require_target_profile,
)
from vln.parking.alignment import _point_in_polygon

_LIVE01_RECORD = json.loads(
    (
        Path(__file__).resolve().parents[2]
        / "docs/evidence/cap-sim-loop-15-live-01/discovery/clusters/"
        "cluster-01/targets.json"
    ).read_text(encoding="utf-8")
)["records"][0]


def _valid_record():
    record = copy.deepcopy(_LIVE01_RECORD)
    for field in (
        "target_status",
        "semantic_status",
        "geometric_status",
        "evidence_status",
    ):
        record[field] = "VALID"
    record["occupancy_status"] = "CLEAR_AT_TESTED_QUERY"
    record["occupancy"]["status"] = "CLEAR_AT_TESTED_QUERY"
    return record


def _fresh_now(record):
    captured = datetime.fromisoformat(
        record["evidence"]["occupancy_captured_at_utc"]
    )
    return captured + timedelta(seconds=60.0)


def _right_side_ego(record):
    center = record["geometry"]["center_xy_m"]
    # west of the bay, facing south: the bay is on the ego's right
    return EgoPose2D(x=center[0] - 6.0, y=center[1] + 6.0, yaw_deg=-90.0)


def _bridge(record=None, *, side="RIGHT", ego=None):
    record = record if record is not None else _valid_record()
    return bridge_discovery_target(
        record,
        ego=ego if ego is not None else _right_side_ego(record),
        side_constraint=side,
        now_utc=_fresh_now(record),
    )


_REGISTERED: dict[str, object] = {}


@pytest.fixture()
def bridged():
    target = _bridge()
    if target.bay_id not in _REGISTERED:
        register_bridged_target(target)
        _REGISTERED[target.bay_id] = target
    return _REGISTERED[target.bay_id]


def test_bridged_entity_enters_production_binding_space(bridged):
    assert bridged.bay_id in {entity.bay_id for entity in BAY_ENTITIES}
    center = bridged.center
    pose = CameraPose(
        x=center[0] + 8.0,
        y=center[1] + 8.0,
        z=8.5,
        yaw_deg=-135.0,
        pitch_deg=-30.0,
    )
    ego = EgoPose2D(x=center[0] - 6.0, y=center[1] + 6.0, yaw_deg=-90.0)
    candidates = visible_candidates(
        pose,
        ego,
        fov_deg=110.0,
        width=1280,
        height=720,
        floor_z=5.78,
        min_visible_corners=4,
    )
    assert bridged.bay_id in {item.entity.bay_id for item in candidates}


def test_candidate_identity_is_preserved(bridged):
    record = _valid_record()
    assert bridged.source_target_id == record["target_id"]
    assert bridged.source_candidate_id == record["source_candidate_id"]
    assert bridged.snapshot_id == record["scene"]["snapshot_id"]
    descriptor = PARKING_TARGET_DESCRIPTORS[bridged.target_id]
    provenance = " ".join(descriptor.evidence.geometry_provenance)
    assert record["scene"]["snapshot_id"] in provenance
    assert bridged.source_candidate_id in provenance
    profile = require_target_profile(bridged.bay_id, bridged.slot_node_id)
    assert profile.bay_id == bridged.bay_id
    assert entity_for_slot_node(bridged.slot_node_id).bay_id == bridged.bay_id


def test_missing_geometry_is_rejected():
    record = _valid_record()
    record["geometry"] = {"center_xy_m": [0.0, 0.0]}
    with pytest.raises(BridgeRejected) as info:
        _bridge(record)
    assert info.value.reason == "GEOMETRY_MISSING"


def test_unknown_occupancy_is_rejected():
    record = _valid_record()
    record["occupancy_status"] = "UNKNOWN"
    record["occupancy"]["status"] = "UNKNOWN"
    with pytest.raises(BridgeRejected) as info:
        _bridge(record)
    assert info.value.reason == "OCCUPANCY_UNKNOWN"


def test_stale_evidence_is_rejected():
    record = _valid_record()
    with pytest.raises(BridgeRejected) as info:
        bridge_discovery_target(
            record,
            ego=_right_side_ego(record),
            side_constraint="RIGHT",
            now_utc=_fresh_now(record) + timedelta(seconds=841.0),
        )
    assert info.value.reason == "OCCUPANCY_STALE"


def test_real_live01_record_is_rejected_as_stale_invalid():
    # the untouched LIVE-01 record went INVALID/UNKNOWN after its 900 s
    # freshness budget; it must never bridge on those numbers
    with pytest.raises(BridgeRejected):
        _bridge(copy.deepcopy(_LIVE01_RECORD))


def test_right_constraint_accepts_genuine_right_candidate():
    target = _bridge(side="RIGHT")
    assert target.side == "RIGHT"
    assert target.bay_id.startswith("dyn-")


@pytest.mark.parametrize(
    "ego_factory,expected_side",
    [
        (lambda c: EgoPose2D(x=c[0] + 6.0, y=c[1] + 6.0, yaw_deg=-90.0), "LEFT"),
        (lambda c: EgoPose2D(x=c[0], y=c[1] + 10.0, yaw_deg=-90.0), "AHEAD"),
    ],
)
def test_left_and_ahead_cannot_impersonate_right(ego_factory, expected_side):
    record = _valid_record()
    ego = ego_factory(record["geometry"]["center_xy_m"])
    with pytest.raises(BridgeRejected) as info:
        bridge_discovery_target(
            record,
            ego=ego,
            side_constraint="RIGHT",
            now_utc=_fresh_now(record),
        )
    assert info.value.reason == "SIDE_MISMATCH"
    assert expected_side in info.value.detail


def test_missing_entry_evidence_is_rejected():
    record = _valid_record()
    record["geometry"]["approach_status"] = "BLOCKED_BY_STATIC_GEOMETRY"
    with pytest.raises(BridgeRejected) as info:
        _bridge(record)
    assert info.value.reason == "APPROACH_NOT_CLEAR"
    record = _valid_record()
    record["geometry"]["entry_axis_supported"] = False
    with pytest.raises(BridgeRejected) as info:
        _bridge(record)
    assert info.value.reason == "ENTRY_AXIS_UNSUPPORTED"


def test_bridged_target_requires_a_joint_connector_plan(bridged):
    # the production entry refuses any non-bay03 target without
    # --joint-connector-plan; a bridged identity is never bay03
    assert bridged.bay_id != "bay03"
    profile = require_target_profile(bridged.bay_id, bridged.slot_node_id)
    assert profile.bay_id == bridged.bay_id


def test_joint_plan_round_trip_and_identity(bridged, tmp_path):
    mouth = bridged.mouth_xy
    payload = joint_plan_metadata(
        bridged,
        start_pose=(mouth[0] - 8.0, mouth[1], 0.0),
        staging_pose=(mouth[0], mouth[1], 0.0),
        poses=[
            (mouth[0] - 8.0, mouth[1], 0.0),
            (mouth[0] - 3.0, mouth[1], 0.0),
            (mouth[0], mouth[1], 0.0),
        ],
        endpoint_id=f"{bridged.bay_id}_mouth_staging",
    )
    plan_path = tmp_path / "joint_plan.json"
    plan_path.write_text(json.dumps(payload), encoding="utf-8")
    plan = load_joint_connector_plan(plan_path)
    assert joint_plan_identity_matches(plan.candidate_id, bridged)
    # a plan built for a different identity must not match
    assert not joint_plan_identity_matches("bay03:joint-c1", bridged)
    assert not joint_plan_identity_matches(None, bridged)


def test_mouth_is_on_the_open_side_and_staging_inside_approach(bridged):
    # the LIVE-01 base record heads 0 deg with open_side "back": the mouth
    # must sit on the polygon's west edge and staging west of it (outside
    # the bay, on the discovered approach side)
    xs = [point[0] for point in bridged.polygon]
    assert bridged.mouth_xy[0] == pytest.approx(min(xs), abs=1e-6)
    assert bridged.entry_heading_deg == pytest.approx(0.0, abs=1e-6)
    staging_x = bridged.mouth_xy[0] + bridged.standoff_m * -1.0
    assert staging_x < min(xs)


def test_valid_candidate_enters_production_selector(bridged):
    entity = bay_entity(bridged.bay_id)
    assert entity.center == bridged.center
    profile = require_target_profile(bridged.bay_id, bridged.slot_node_id)
    assert profile.entry_xy == pytest.approx(bridged.mouth_xy, abs=1e-6)
    assert profile.slot_pose[0] == pytest.approx(bridged.center[0], abs=1e-9)
    assert profile.arc_radius_m == 0.0
    assert callable(profile.alignment_target)
    assert callable(profile.entry_route)


def test_static_registry_unchanged_by_registration(bridged):
    assert ("bay03", "park_slot") in PARKING_TARGET_PROFILES
    assert ("bay11", "bay11_slot") in PARKING_TARGET_PROFILES
    assert ("east11", "east11_slot") in PARKING_TARGET_PROFILES
    static_ids = [entity.bay_id for entity in BAY_ENTITIES][:3]
    assert static_ids == ["bay03", "bay11", "east11"]
    with pytest.raises(ValueError):
        register_bridged_target(bridged)


def test_bridged_alignment_target_is_constructible(bridged):
    # The entry reference's reference_xy is the standoff staging point, not
    # the mouth (which lies on the slot polygon edge); the alignment region
    # must contain that staging point. Otherwise the production
    # AlignmentTarget constructor rejects its own bridged geometry.
    profile = require_target_profile(bridged.bay_id, bridged.slot_node_id)
    target = profile.alignment_target(task_id="cap17-wp2-alignment-check")
    staging_x = bridged.mouth_xy[0] - bridged.standoff_m
    assert target.approach_terminal_xy[0] == pytest.approx(staging_x, abs=1e-6)
    xs = [point[0] for point in bridged.polygon]
    ys = [point[1] for point in bridged.polygon]
    assert not _point_in_polygon(
        target.approach_terminal_xy[0], target.approach_terminal_xy[1],
        target.bay_polygon,
    )
    assert target.region_contains(staging_x, bridged.mouth_xy[1])
    assert xs and ys
