"""CAP-SIM-LOOP-17 WP3 preflight: dynamic candidate production chain (offline).

Walks the real production surfaces for ``dyn-edd75145`` with the REAL
discovery record and the REAL connector-search joint plan:

    record -> bridge -> descriptor/profile/entity registration
           -> require_target_profile
           -> visible_candidates (production camera geometry)
           -> classify_side / RIGHT constraint
           -> resolve_target_binding (production binding)
           -> load_joint_connector_plan + identity
           -> approach stop pose helpers

One occupancy decision inside ``resolve_target_binding`` is SIMULATED
(``_SIMULATED_DECISION``): no real multi-view VACANT evidence exists for this
bay yet, and none is claimed. The test verifies identity mechanics only.
The bridge uses a deterministic in-TTL reference time (capture + 300 s);
real execution requires a fresh capture and re-validation.
"""

import json
import math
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
    register_bridged_target,
)
from vln.carla.joint_execution import (
    approach_stop_pose,
    load_joint_connector_plan,
)
from vln.carla.parking_entities import (
    CameraPose,
    EgoPose2D,
    visible_candidates,
)
from vln.carla.target_profiles import require_target_profile
from vln.nav.parking_request import parse_parking_instruction
from vln.nav.target_binding import (
    BindingDecision,
    CandidateObservation,
    resolve_target_binding,
)

_REPO = Path(__file__).resolve().parents[2]
_RECORD_PATH = (
    _REPO / "docs/evidence/cap-sim-loop-17/wp1-occupancy-validation/"
    "clusters/cluster-01/targets.json"
)
_PLAN_PATH = (
    _REPO / "docs/evidence/cap-sim-loop-17/wp2-joint-plans/"
    "dyn-edd75145/joint_plan.json"
)
_OCC_PATH = (
    _REPO / "docs/evidence/cap-sim-loop-17/wp1-occupancy-validation/"
    "clusters/cluster-01/occupancy_capture.json"
)
START = (-9.3, -18.5, -90.0)  # the WP3 task start; equals the plan start pose
INSTRUCTION = (
    "请在当前地下停车场寻找一个确实空闲、可以安全驶入的车位，优先选择右侧车位。"
    "如果没有经过验证的右侧目标，就停止并报告原因，不要擅自选择其他方向。"
)

_REGISTERED: dict[str, object] = {}


def _record():
    for r in json.loads(_RECORD_PATH.read_text(encoding="utf-8"))["records"]:
        if (
            r["target_status"] == "VALID"
            and r["occupancy_status"] == "CLEAR_AT_TESTED_QUERY"
        ):
            return r
    raise AssertionError("no VALID+CLEAR record in the WP1 run")


def _reference_now():
    # deterministic in-TTL reference: 300 s after this grid's capture
    captured = datetime.fromisoformat(
        json.loads(_OCC_PATH.read_text(encoding="utf-8"))["captured_at_utc"]
    )
    return captured + timedelta(seconds=300.0)


@pytest.fixture(scope="module")
def bridged():
    target = bridge_discovery_target(
        _record(),
        ego=EgoPose2D(x=START[0], y=START[1], yaw_deg=START[2]),
        side_constraint="RIGHT",
        now_utc=_reference_now(),
    )
    if target.bay_id not in _REGISTERED:
        register_bridged_target(target)
        _REGISTERED[target.bay_id] = target
    return _REGISTERED[target.bay_id]


def test_chain_identity_is_preserved_end_to_end(bridged):
    bay = bridged.bay_id
    assert bay == "dyn-edd75145"

    # 6. production profile resolution by dynamic identity
    profile = require_target_profile(bay, bridged.slot_node_id)
    assert profile.bay_id == bay

    # 7. production binding entry: candidates visible from the WP3 start
    ego = EgoPose2D(x=START[0], y=START[1], yaw_deg=START[2])
    # the bay mouth (1.98 m east, ~3 m south of start) sits at a world
    # bearing of about -16 deg from the start pose
    pose = CameraPose(
        x=START[0], y=START[1], z=8.5,
        yaw_deg=-16.0, pitch_deg=-32.0,
    )
    projected = visible_candidates(
        pose, ego, fov_deg=110.0, width=1280, height=720, floor_z=5.78,
        min_visible_corners=4,
    )
    dyn = [item for item in projected if item.entity.bay_id == bay]
    assert dyn, "bridged bay not visible from the WP3 start"
    observation = CandidateObservation(
        label=dyn[0].label,
        bay_id=dyn[0].entity.bay_id,
        slot_node_id=dyn[0].entity.slot_node_id,
        occupancy="vacant",  # SIMULATED — no real multi-view evidence exists
        visible=True,
        side=dyn[0].side,
        bearing_deg=dyn[0].bearing_deg,
        distance_m=dyn[0].distance_m,
    )
    assert observation.side == "RIGHT"

    # 8+9. production binding under the parsed RIGHT constraint
    request = parse_parking_instruction(INSTRUCTION)
    assert request.side == "RIGHT"
    decision = BindingDecision(  # SIMULATED decision; identity mechanics only
        occupancies={dyn[0].label: "vacant"},
        selected=dyn[0].label,
    )
    binding = resolve_target_binding(request, [observation], decision)
    status = binding.status.value if hasattr(binding.status, "value") else binding.status
    assert status == "bound"
    assert binding.bay_id == bay
    assert binding.slot_node_id == bridged.slot_node_id

    # 10+11. real joint plan loads and matches the same identity
    plan = load_joint_connector_plan(_PLAN_PATH)
    assert joint_plan_identity_matches(plan.candidate_id, bridged)
    assert tuple(plan.start_pose[:2]) == pytest.approx(
        (START[0], START[1]), abs=1e-6
    )
    assert math.degrees(plan.start_pose[2]) == pytest.approx(START[2], abs=1e-6)

    # approach staging helpers accept the plan (production approach inputs)
    stop = approach_stop_pose(plan, offset_m=2.4)
    assert len(stop) == 3


def test_plan_pose_continuity(bridged):
    plan = load_joint_connector_plan(_PLAN_PATH)
    poses = plan.poses
    assert len(poses) == 87
    max_step = max(
        math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(poses, poses[1:])
    )
    assert max_step <= 0.11  # sampled at 0.10 m
    headings = [p[2] for p in poses]
    max_heading_step = max(
        abs(math.degrees(b - a)) for a, b in zip(headings, headings[1:])
    )
    assert max_heading_step <= 3.0  # smooth arc sampling


def test_stale_evidence_rejects_at_the_bridge(bridged):
    # the honest current state: with the wall-clock now, the WP1 evidence is
    # expired and the production entry refuses before any CARLA access
    from datetime import datetime, timezone

    with pytest.raises(BridgeRejected) as info:
        bridge_discovery_target(
            _record(),
            ego=EgoPose2D(x=START[0], y=START[1], yaw_deg=START[2]),
            side_constraint="RIGHT",
            now_utc=datetime.now(timezone.utc),
        )
    assert info.value.reason == "OCCUPANCY_STALE"
