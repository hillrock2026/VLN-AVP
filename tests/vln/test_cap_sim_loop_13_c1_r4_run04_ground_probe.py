"""CAP-SIM-LOOP-13-C1-R4-RUN-04 offline tests.

Covers the RUN-03 SAFE_STOP root cause: CARLA CityObjectLabel.NONE was
classified as a confirmed non-ground structure and legacy route-preview
ground probes (3.3-5.3 m) were applied to a 0.1148 m staging action.

All unit tests use fake CARLA sessions / offline observations. The RUN-03
replay test is offline against archived real CARLA transaction/telemetry
artifacts; it is NOT a real CARLA execution.
"""

from __future__ import annotations

import importlib.util
import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import reposition_safety as rs
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.route_control import MAX_GROUND_Z

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = REPO_ROOT / "scripts"
RUN03_DIR = (
    REPO_ROOT
    / "artifacts"
    / "cap-sim-loop-13-c1-r4-run-03"
    / "run-20261222T011024Z"
)


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


CAP31 = _load_module(
    "cap_sim_loop_13_c1_r4_run04_cap31_fixtures",
    REPO_ROOT / "tests" / "vln" / "test_cap18_03_08_31_restaging_dynamic_safety.py",
)
CAP08 = _load_module(
    "cap_sim_loop_13_c1_r4_run04_cap08_fixtures",
    REPO_ROOT / "tests" / "vln" / "test_cap18_03_08_08_alignment_recovery.py",
)


class _FakeLocation:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = float(x), float(y), float(z)


_FAKE_CARLA = SimpleNamespace(Location=_FakeLocation)


class _FakeGroundSession:
    def __init__(self, *, floor_hit=None, floor_at=None, ray_hit=None):
        if floor_hit is not None:
            self.floor_hit = floor_hit
        if floor_at is not None:
            self.floor_at = floor_at
        self._ray_hit = ray_hit
        self.ray_calls = 0
        self.ground_calls = 0

    def ray_hit(self, start, end):
        self.ray_calls += 1
        if self._ray_hit is not None:
            return self._ray_hit(start, end)
        return None

    def floor_hit(self, x, y, z=7.0):
        self.ground_calls += 1
        return self.floor_hit_impl(x, y, z=z)


def _target():
    return SimpleNamespace(
        bay_id="bay03",
        slot_node_id="park_slot",
        footprint=PARKING_FOOTPRINT,
        obstacle_points=((100.0, 100.0),),
        bay_polygon=((90.0, 90.0), (95.0, 90.0), (95.0, 95.0), (90.0, 95.0)),
        tolerances=SimpleNamespace(
            stop_speed_mps=0.05,
            obstacle_clearance_m=0.20,
            boundary_clearance_m=0.10,
        ),
    )


def _state(*, x=0.0, y=0.0, z=5.8, yaw_deg=0.0, speed=0.1, frame=1):
    return {
        "x": float(x),
        "y": float(y),
        "z": float(z),
        "yaw_deg": float(yaw_deg),
        "yaw_rad": math.radians(float(yaw_deg)),
        "speed": float(speed),
        "frame": int(frame),
        "sim_time": 1.0,
    }


def _command(*, steer=0.0, reverse=False):
    return SimpleNamespace(
        steer=float(steer),
        reverse=bool(reverse),
        throttle=0.0,
        brake=0.0,
        done=False,
        to_metadata=lambda: {
            "steer": round(float(steer), 4),
            "reverse": bool(reverse),
            "done": False,
        },
    )


def _ego_geometry():
    return {
        "location": {"x": 0.0, "y": 0.0, "z": 0.0},
        "rotation_deg": {"pitch": 0.0, "yaw": 0.0, "roll": 0.0},
        "extent": {
            "x": PARKING_FOOTPRINT.half_length,
            "y": PARKING_FOOTPRINT.half_width,
            "z": 0.7702,
        },
    }


def _check(session, *, state, command, action_distance_m=None, **kwargs):
    return rs.check_reposition_dynamic_safety(
        session=session,
        target=_target(),
        phase=SimpleNamespace(
            phase_index=0,
            direction="REVERSE" if command.reverse else "FORWARD",
        ),
        current_state=state,
        command=command,
        carla_module=_FAKE_CARLA,
        stop_distance_m=1.0,
        obstacle_clearance_m=0.20,
        floor_probe_z=7.0,
        max_ground_z=MAX_GROUND_Z,
        ego_geometry=_ego_geometry(),
        ego_hull_margin_m=0.0,
        action_distance_m=action_distance_m,
        **kwargs,
    )


def _plan(*, state, steer=0.0, reverse=False, action_distance_m=None, **kwargs):
    pose = rs.SafetyPose(
        x=float(state["x"]),
        y=float(state["y"]),
        z=float(state["z"]),
        yaw_rad=float(state["yaw_rad"]),
        speed_mps=float(state["speed"]),
    )
    return rs.build_safety_probe_plan(
        pose=pose,
        footprint=PARKING_FOOTPRINT,
        command_steer=float(steer),
        command_reverse=bool(reverse),
        stop_distance_m=1.0,
        action_distance_m=action_distance_m,
        **kwargs,
    )


def _none_floor(hit_z=5.8012, label="none"):
    def floor_hit(x, y, z=7.0):
        return {"hit_position": [x, y, hit_z], "label": label}

    return floor_hit


def _ground_floor(hit_z=5.8012, label="Ground"):
    def floor_hit(x, y, z=7.0):
        return {"hit_position": [x, y, hit_z], "label": label}

    return floor_hit


def _make_session(**kwargs):
    session = _FakeGroundSession()
    session.floor_hit_impl = kwargs.pop("floor_hit_impl", _ground_floor())
    if "ray_hit" in kwargs:
        session._ray_hit = kwargs["ray_hit"]
    return session


# --------------------------------------------------------------------------- #
# Phase A: NONE classification
# --------------------------------------------------------------------------- #


def test_classify_none_is_unlabeled_not_structure_and_not_ground():
    for raw_label in ("none", "None", 0, "CityObjectLabel.NONE"):
        status, is_ground, name, label_id = rs.classify_ground_label(raw_label)
        assert status == rs.GROUND_EVIDENCE_UNLABELED
        assert status != rs.GROUND_EVIDENCE_STRUCTURE
        assert status != rs.GROUND_EVIDENCE_GROUND
        assert is_ground is False
        assert name == "none"
        assert label_id == 0
    assert rs.classify_ground_label("Ground")[0] == rs.GROUND_EVIDENCE_GROUND
    assert rs.classify_ground_label("Roads")[0] == rs.GROUND_EVIDENCE_GROUND
    assert rs.classify_ground_label("GuardRail")[0] == rs.GROUND_EVIDENCE_STRUCTURE
    assert rs.classify_ground_label("Poles")[0] == rs.GROUND_EVIDENCE_STRUCTURE
    assert rs.classify_ground_label("Walls")[0] == rs.GROUND_EVIDENCE_STRUCTURE
    assert rs.classify_ground_label(None)[0] == rs.GROUND_EVIDENCE_UNKNOWN
    assert rs.classify_ground_label("MysterySurface")[0] == rs.GROUND_EVIDENCE_UNKNOWN


def test_run03_none_flat_floor_corroborated_clear():
    # RUN-03 real pose / hit geometry: support z=5.7908, probe plane 5.8012.
    state = _state(x=-4.0002, y=-17.1467, z=5.7908, yaw_deg=-88.9437, speed=0.0)
    session = _make_session(floor_hit_impl=_none_floor(5.8012))
    result = _check(
        session,
        state=state,
        command=_command(steer=-0.08295),
        action_distance_m=0.1148,
    )
    assert result.status == rs.SAFETY_CLEAR
    assert result.reason_code == "clear"
    corr = result.metadata["ground_geometry_corroboration"]
    assert corr["status"] == "CORROBORATED"
    assert corr["corroborated"] is True
    assert corr["reference"]["source"] == "vehicle_current_pose_z"
    assert corr["reference"]["pose_z"] == pytest.approx(5.7908)
    assert corr["fresh_probe_count"] == 3
    assert corr["plane_z_mean"] == pytest.approx(5.8012)
    assert corr["height_spread_m"] == pytest.approx(0.0, abs=1e-6)
    assert corr["max_reference_deviation_m"] == pytest.approx(0.0104, abs=1e-4)
    assert corr["tolerances"]["reference_tolerance_m"] == pytest.approx(0.02)
    assert corr["tolerances"]["height_spread_tolerance_m"] == pytest.approx(0.02)
    for probe in result.metadata["ground_probes"]:
        assert probe["ground_evidence_status"] == rs.GROUND_EVIDENCE_UNLABELED
        assert probe["geometry_corroborated"] is True
        assert probe["hit_is_ground"] is False
        assert probe["floor_z"] == pytest.approx(5.8012)
    for diagnostic in result.metadata["ground_probe_diagnostics"]:
        assert diagnostic["hit_label"] == "none"
        assert diagnostic["ground_evidence_status"] == rs.GROUND_EVIDENCE_UNLABELED
        assert diagnostic["ground_evidence_corroborated"] is True
        assert diagnostic["hit_is_ground"] is False
        assert diagnostic["floor_z"] == pytest.approx(5.8012)
        assert diagnostic["geometry_corroboration"]["corroborated"] is True


def test_none_flat_structure_top_is_not_auto_passed_by_height_consistency():
    # NONE hits are perfectly flat/consistent, but their plane is 0.0592 m
    # above the vehicle support reference: a flat structure top must not pass.
    state = _state(x=-4.0002, y=-17.1467, z=5.7908, yaw_deg=-88.9437, speed=0.0)
    session = _make_session(floor_hit_impl=_none_floor(5.85))
    result = _check(
        session,
        state=state,
        command=_command(),
        action_distance_m=0.1148,
    )
    assert result.status == rs.SAFETY_UNKNOWN
    assert result.reason_code == "ground_unlabeled_not_corroborated"
    corr = result.metadata["ground_geometry_corroboration"]
    assert corr["status"] == "NOT_CORROBORATED"
    assert corr["height_spread_m"] == pytest.approx(0.0, abs=1e-6)
    assert corr["max_reference_deviation_m"] == pytest.approx(0.0592, abs=1e-4)
    assert "unlabeled_support_reference_mismatch" in corr["reasons"]
    for item in result.metadata["unknowns"]:
        assert item["code"] == "ground_unlabeled_not_corroborated"
        assert item["geometry_corroborated"] is False
        assert "unlabeled_support_reference_mismatch" in item[
            "corroboration_reasons"
        ]
    for probe in result.metadata["ground_probes"]:
        assert probe["floor_z"] is None
        assert probe["geometry_corroborated"] is False


def test_none_off_plane_structure_and_xy_discontinuity_are_unknown():
    state = _state(x=0.0, y=0.0, z=5.8, yaw_deg=0.0, speed=0.1)
    # Ramp-edge / height discontinuity across the same tick.
    heights = iter((5.80, 5.82, 5.86))

    def floor_hit(x, y, z=7.0):
        return {"hit_position": [x, y, next(heights)], "label": "none"}

    result = _check(
        _make_session(floor_hit_impl=floor_hit),
        state=state,
        command=_command(),
        action_distance_m=0.225,
    )
    assert result.status == rs.SAFETY_UNKNOWN
    assert result.reason_code == "ground_unlabeled_not_corroborated"
    corr = result.metadata["ground_geometry_corroboration"]
    assert corr["status"] == "NOT_CORROBORATED"
    assert corr["height_spread_m"] == pytest.approx(0.06, abs=1e-6)
    assert "unlabeled_height_dispersion_exceeded" in corr["reasons"]

    # Same height, but one hit is not at its predicted probe XY (not locally
    # associated with the probe plane / structure outside the probe column).
    def shifted_hit(x, y, z=7.0):
        return {"hit_position": [x + 0.2, y, 5.8012], "label": "none"}

    shifted = _check(
        _make_session(floor_hit_impl=shifted_hit),
        state=state,
        command=_command(),
        action_distance_m=0.225,
    )
    assert shifted.status == rs.SAFETY_UNKNOWN
    corr = shifted.metadata["ground_geometry_corroboration"]
    assert corr["status"] == "NOT_CORROBORATED"
    assert "unlabeled_probe_xy_association_failed" in corr["reasons"]


def test_none_corroborated_plane_above_max_ground_z_still_blocks():
    # Vehicle is supported on the elevated plane (consistent geometry), but
    # the plane height exceeds the unchanged MAX_GROUND_Z=5.95 threshold.
    state = _state(x=0.0, y=0.0, z=6.0, yaw_deg=0.0, speed=0.0)
    session = _make_session(floor_hit_impl=_none_floor(6.0))
    result = _check(
        session,
        state=state,
        command=_command(),
        action_distance_m=0.225,
    )
    assert result.status == rs.SAFETY_BLOCKED
    assert result.reason_code == "ground_too_high"
    assert result.metadata["max_ground_z"] == pytest.approx(5.95)
    assert MAX_GROUND_Z == pytest.approx(5.95)
    assert any(
        item["code"] == "ground_too_high"
        and item["floor_z"] == pytest.approx(6.0)
        and item["max_ground_z"] == pytest.approx(5.95)
        and item["geometry_corroborated"] is True
        for item in result.metadata["violations"]
    )
    assert result.metadata["ground_geometry_corroboration"]["status"] == (
        "CORROBORATED"
    )


def test_known_non_ground_labels_keep_existing_fail_closed_semantics():
    state = _state(x=0.0, y=0.0, z=5.8, yaw_deg=0.0, speed=0.1)
    for label in ("GuardRail", "Poles", "Walls", "RailTrack"):
        for hit_z in (5.85, 6.8):
            session = _make_session(
                floor_hit_impl=_ground_floor(hit_z, label=label)
            )
            result = _check(
                session,
                state=state,
                command=_command(),
                action_distance_m=0.225,
            )
            assert result.status == rs.SAFETY_UNKNOWN
            assert result.reason_code == "ground_hit_non_ground_structure"
            assert all(
                item["ground_evidence_status"] == rs.GROUND_EVIDENCE_STRUCTURE
                for item in result.metadata["unknowns"]
            )
            assert all(
                probe["ground_evidence_status"]
                == rs.GROUND_EVIDENCE_STRUCTURE
                and probe["hit_is_ground"] is False
                and probe["floor_z"] is None
                for probe in result.metadata["ground_probes"]
            )
            assert result.metadata["ground_geometry_corroboration"]["status"] == (
                "NOT_APPLICABLE"
            )


def test_unlabeled_insufficient_probes_and_unknown_label_stay_unknown():
    state = _state(x=0.0, y=0.0, z=5.7908, yaw_deg=0.0, speed=0.0)
    calls = {"n": 0}

    def mixed_hit(x, y, z=7.0):
        calls["n"] += 1
        if calls["n"] == 1:
            return {"hit_position": [x, y, 5.8012], "label": "none"}
        return {"hit_position": [x, y, 5.8012], "label": "Ground"}

    result = _check(
        _make_session(floor_hit_impl=mixed_hit),
        state=state,
        command=_command(),
        action_distance_m=0.225,
    )
    assert result.status == rs.SAFETY_UNKNOWN
    assert result.reason_code == "ground_unlabeled_not_corroborated"
    corr = result.metadata["ground_geometry_corroboration"]
    assert corr["fresh_probe_count"] == 1
    assert "unlabeled_fresh_probe_count_insufficient" in corr["reasons"]
    assert result.metadata["unknowns"][0]["code"] == (
        "ground_unlabeled_not_corroborated"
    )

    unknown = _check(
        _make_session(
            floor_hit_impl=lambda x, y, z=7.0: {
                "hit_position": [x, y, 5.8],
                "label": "MysterySurface",
            }
        ),
        state=state,
        command=_command(),
        action_distance_m=0.225,
    )
    assert unknown.status == rs.SAFETY_UNKNOWN
    assert unknown.reason_code == "ground_evidence_unknown"


def test_unlabeled_stale_probe_remains_unknown():
    state = _state(x=0.0, y=0.0, z=5.7908, yaw_deg=0.0, speed=0.0)
    plan = _plan(state=state, action_distance_m=0.225)
    rays = [
        rs.RayObservation(
            ray_id=beam.ray_id,
            status="OK",
            hit=None,
            captured_monotonic_s=100.0,
        )
        for beam in plan.beams
    ]
    grounds = [
        rs.GroundObservation(
            probe_id=ground.probe_id,
            status="OK",
            floor_z=None,
            captured_monotonic_s=90.0,
            hit=(ground.x, ground.y, 5.8012),
            hit_z=5.8012,
            hit_label="none",
            hit_label_id=0,
            hit_is_ground=False,
            ground_evidence_status=rs.GROUND_EVIDENCE_UNLABELED,
        )
        for ground in plan.grounds
    ]
    result = rs.evaluate_dynamic_safety(
        plan,
        ray_observations=rays,
        ground_observations=grounds,
        now_monotonic_s=100.2,
        max_observation_age_s=1.5,
        stop_distance_m=1.0,
        obstacle_clearance_m=0.20,
        max_ground_z=MAX_GROUND_Z,
        observation_started_monotonic_s=89.0,
        floor_probe_z=7.0,
    )
    assert result.status == rs.SAFETY_UNKNOWN
    assert result.reason_code == "observation_stale"
    assert result.metadata["stale_observation_count"] == 3
    assert result.metadata["ground_geometry_corroboration"]["status"] == (
        "NOT_APPLICABLE"
    )


def test_unlabeled_tolerances_are_scoped_and_configurable():
    # Default 0.02 m rejects a 0.025 m support-plane offset; the explicit
    # per-call tolerance accepts it only when the caller opts in.
    state = _state(x=0.0, y=0.0, z=5.8, yaw_deg=0.0, speed=0.0)
    session = _make_session(floor_hit_impl=_none_floor(5.825))
    default = _check(
        session,
        state=state,
        command=_command(),
        action_distance_m=0.225,
    )
    assert default.status == rs.SAFETY_UNKNOWN
    assert (
        default.metadata["ground_geometry_corroboration"]["tolerances"][
            "reference_tolerance_m"
        ]
        == pytest.approx(rs.DEFAULT_UNLABELED_REFERENCE_TOL_M)
    )
    relaxed = _check(
        session,
        state=state,
        command=_command(),
        action_distance_m=0.225,
        unlabeled_reference_tolerance_m=0.03,
    )
    assert relaxed.status == rs.SAFETY_CLEAR
    assert (
        relaxed.metadata["ground_geometry_corroboration"]["tolerances"][
            "reference_tolerance_m"
        ]
        == pytest.approx(0.03)
    )


def test_far_hazard_does_not_block_short_action_but_blocks_when_reachable():
    state = _state(x=0.0, y=0.0, z=5.8, yaw_deg=0.0, speed=0.3)
    leading = (
        PARKING_FOOTPRINT.half_length + PARKING_FOOTPRINT.front_margin
    )
    far_x = leading + 2.5

    def far_hazard(x, y, z=7.0):
        hit_z = 6.8 if abs(x - far_x) <= 0.06 else 5.8
        return {"hit_position": [x, y, hit_z], "label": "Ground"}

    short = _check(
        _make_session(floor_hit_impl=far_hazard),
        state=state,
        command=_command(),
        action_distance_m=0.05,
    )
    assert short.status == rs.SAFETY_CLEAR
    assert short.metadata["ground_probe_mode"] == "action_reachable"
    assert all(
        ground["predicted_distance"]
        <= leading + short.metadata["action_reachable_distance_m"] + 1e-4
        for ground in short.metadata["ground_probe_diagnostics"]
    )
    assert all(
        ground["predicted_distance"] < far_x
        for ground in short.metadata["ground_probe_diagnostics"]
    )

    # As the reachable horizon grows to include the same far hazard, it is
    # re-checked as a current-action ground probe and blocks.
    reachable = _check(
        _make_session(floor_hit_impl=far_hazard),
        state=state,
        command=_command(),
        action_distance_m=2.5,
    )
    assert reachable.status == rs.SAFETY_BLOCKED
    assert reachable.reason_code == "ground_too_high"
    assert any(
        ground["predicted_distance"] == pytest.approx(far_x, abs=1e-3)
        for ground in reachable.metadata["ground_probe_diagnostics"]
    )


def test_reachable_hazard_uses_stopping_extension_margin():
    state = _state(x=0.0, y=0.0, z=5.8, yaw_deg=0.0, speed=0.3)
    plan = _plan(state=state, action_distance_m=0.05)
    assert plan.action_reachable_distance_m == pytest.approx(0.15)
    assert plan.stopping_extension_m == pytest.approx(0.10)
    max_offset_ground = max(plan.grounds, key=lambda g: g.probe_offset_m)
    assert max_offset_ground.probe_offset_m == pytest.approx(0.15)

    def hazard_at_max_probe(x, y, z=7.0):
        if math.hypot(x - max_offset_ground.x, y - max_offset_ground.y) <= 0.02:
            return {"hit_position": [x, y, 6.8], "label": "Ground"}
        return {"hit_position": [x, y, 5.8], "label": "Ground"}

    blocked = _check(
        _make_session(floor_hit_impl=hazard_at_max_probe),
        state=state,
        command=_command(),
        action_distance_m=0.05,
    )
    assert blocked.status == rs.SAFETY_BLOCKED
    assert blocked.reason_code == "ground_too_high"
    assert blocked.metadata["action_reachable_distance_m"] == pytest.approx(
        0.15
    )
    assert blocked.metadata["stopping_extension_m"] == pytest.approx(0.10)


def test_action_distance_missing_invalid_and_zero_semantics():
    state = _state(x=0.0, y=0.0, z=5.8, yaw_deg=0.0, speed=0.0)
    session = _make_session(floor_hit_impl=_none_floor(5.8012))

    # Missing action_distance keeps the historical route_preview diagnostics
    # (3.3/4.3/5.3 m) unchanged and remains fail-closed on real hazards.
    legacy = _check(
        session,
        state=_state(x=0.0, y=0.0, z=5.7908, yaw_deg=0.0, speed=0.0),
        command=_command(),
    )
    assert legacy.status == rs.SAFETY_CLEAR
    assert legacy.metadata["ground_probe_mode"] == "route_preview"
    assert legacy.metadata["action_distance_m"] is None
    assert legacy.metadata["action_reachable_distance_m"] is None
    assert [
        ground["predicted_distance"]
        for ground in legacy.metadata["ground_probe_diagnostics"]
    ] == pytest.approx([3.303, 4.303, 5.303], abs=1e-3)

    # Invalid action distances fail closed before any probe RPC.
    for bad in (-0.1, float("nan"), float("inf"), "0.1"):
        bad_session = _FakeGroundSession(floor_hit=lambda x, y, z=7.0: None)
        bad_session.floor_hit_impl = lambda x, y, z=7.0: None
        result = _check(
            bad_session,
            state=state,
            command=_command(),
            action_distance_m=bad,
        )
        assert result.status == rs.SAFETY_UNKNOWN
        assert result.reason_code == "invalid_safety_inputs"
        assert bad_session.ray_calls == 0
        assert bad_session.ground_calls == 0

    # Zero action distance is valid with the kinematic stopping extension but
    # still probes the leading edge and blocks a real danger there.
    zero_plan = _plan(state=state, action_distance_m=0.0)
    assert zero_plan.ground_probe_mode == "action_reachable"
    assert zero_plan.action_reachable_distance_m == pytest.approx(0.04)
    zero_clear = _check(
        _make_session(floor_hit_impl=_none_floor(5.8012)),
        state=_state(x=0.0, y=0.0, z=5.7908, yaw_deg=0.0, speed=0.0),
        command=_command(),
        action_distance_m=0.0,
    )
    assert zero_clear.status == rs.SAFETY_CLEAR
    assert zero_clear.metadata["action_distance_m"] == pytest.approx(0.0)

    zero_danger = _check(
        _make_session(floor_hit_impl=_ground_floor(6.8)),
        state=state,
        command=_command(),
        action_distance_m=0.0,
    )
    assert zero_danger.status == rs.SAFETY_BLOCKED
    assert zero_danger.reason_code == "ground_too_high"

    impossible = _check(
        _make_session(floor_hit_impl=_ground_floor(5.8)),
        state=state,
        command=_command(),
        action_distance_m=0.0,
        stopping_extension_m=0.0,
    )
    assert impossible.status == rs.SAFETY_UNKNOWN
    assert impossible.reason_code == "invalid_safety_inputs"


# --------------------------------------------------------------------------- #
# Phase B: production call-chain wiring
# --------------------------------------------------------------------------- #


def test_drive_reposition_phase_passes_real_remaining_action_distance_every_tick(
    monkeypatch,
):
    with CAP31._load_align("run04_drive_wiring") as align03:
        session, ego, _events = CAP31._drive_harness(align03, dx=0.05)
        phase = CAP31._phase_from_maneuver(
            CAP31._straight_maneuver(0.4)
        )
        align03.nav01e.PARKING_STOP_DISTANCE_M = 1.0
        real_check = align03.reposition_safety.check_reposition_dynamic_safety
        seen = []

        def spy_check(**kwargs):
            seen.append(kwargs.get("action_distance_m"))
            return real_check(**kwargs)

        monkeypatch.setattr(
            align03.reposition_safety,
            "check_reposition_dynamic_safety",
            spy_check,
        )
        result = align03._drive_reposition_phase(
            session=session,
            ego=ego,
            target=CAP31._target(),
            phase=phase,
            baseline_collisions=0,
            collision_events=[],
            attempt_index=1,
        )

    assert seen, "at least one motion tick must execute"
    assert all(value is not None for value in seen)
    assert all(0.0 <= value <= 0.4 + 1e-9 for value in seen)
    assert seen[0] == pytest.approx(0.4, abs=1e-3)
    assert min(seen) < 0.4
    if len(seen) > 1:
        assert all(a >= b - 1e-9 for a, b in zip(seen, seen[1:]))
    command_records = [
        record
        for record in result["records"]
        if "dynamic_safety" in record and "command" in record
    ]
    assert command_records
    for record in command_records:
        summary = record["dynamic_safety"]
        assert summary["ground_probe_mode"] == "action_reachable"
        assert summary["action_distance_m"] is not None
        assert summary["stopping_extension_m"] is not None
        assert summary["action_reachable_distance_m"] == pytest.approx(
            summary["action_distance_m"] + summary["stopping_extension_m"],
            abs=1e-4,
        )
        assert (
            summary["action_distance_m"]
            == pytest.approx(0.4 - record["route_s"], abs=2e-3)
        )
        assert summary["ground_probe_diagnostics"]
        leading = (
            PARKING_FOOTPRINT.half_length
            + PARKING_FOOTPRINT.front_margin
        )
        assert all(
            ground["predicted_distance"]
            <= leading + summary["action_reachable_distance_m"] + 1e-3
            for ground in summary["ground_probe_diagnostics"]
        )


@pytest.mark.parametrize(
    "phase_label",
    ("calibration_start_pose_staging", "reposition"),
)
def test_execute_reposition_plan_staging_and_restaging_wiring(
    monkeypatch, phase_label
):
    with CAP31._load_align(f"run04_exec_{phase_label}") as align03:
        session, ego, _events = CAP31._drive_harness(align03, dx=0.05)
        align03.SESSION_ID = "run04-wiring"
        align03.CONTEXT_REVISION = 0
        align03.PARKING_CONTEXT = {}
        align03.nav01e.PARKING_STOP_DISTANCE_M = 1.0
        monkeypatch.setattr(
            align03.nav01e,
            "_validate_kernel_correlation",
            lambda *a, **k: (None, None),
            raising=False,
        )
        monkeypatch.setattr(
            align03,
            "_reposition_preflight",
            lambda **kwargs: {"ok": True},
        )
        real_check = align03.reposition_safety.check_reposition_dynamic_safety
        seen = []

        def spy_check(**kwargs):
            seen.append(kwargs.get("action_distance_m"))
            return real_check(**kwargs)

        monkeypatch.setattr(
            align03.reposition_safety,
            "check_reposition_dynamic_safety",
            spy_check,
        )
        maneuver = CAP31._straight_maneuver(0.4)
        plan = SimpleNamespace(
            ok=True,
            reasons=(),
            selected=SimpleNamespace(maneuver=maneuver),
            to_metadata=lambda: {"maneuver_id": maneuver.maneuver_id},
        )
        bridge = CAP31._FakeBridge()
        host = CAP31._FakeHost(bridge)
        result = align03.execute_reposition_plan(
            session=session,
            ego=ego,
            target=CAP31._target(),
            plan=plan,
            host_client=host,
            bridge=bridge,
            out_dir=Path("/tmp/run04-wiring"),
            request_prefix=f"run04-{phase_label}",
            session_id="run04-wiring",
            task_id="run04",
            parking_context={},
            collision_events=[],
            max_replans=0,
            total_budget_m=21.0,
            phase_label=phase_label,
        )

    assert result["ok"] is True, result["reason"]
    assert seen and all(value is not None for value in seen)
    attempts = result["attempts"]
    assert attempts
    records = attempts[0]["transaction"]["vehicle"]["records"]
    assert any(
        record.get("dynamic_safety", {}).get("ground_probe_mode")
        == "action_reachable"
        for record in records
    )


def test_lateral_correction_wiring_passes_action_distance(monkeypatch, tmp_path):
    from vln.carla.reposition_maneuvers import RepositionPhase

    with CAP08._load_align("run04_lateral_wiring") as align03:
        target = CAP08._RelocatableTarget()
        session, ego = CAP08._session(align03, dx=0.05)
        align03.SESSION_ID = "run04-lateral"
        align03.CONTEXT_REVISION = 0
        align03.PARKING_CONTEXT = {}
        align03.nav01e.PARKING_STOP_DISTANCE_M = 1.0
        phase = RepositionPhase(
            phase_index=0,
            direction="FORWARD",
            points=((0.0, 0.0), (0.5, 0.0)),
            start_station_m=0.0,
            end_station_m=0.5,
            length_m=0.5,
            start_pose=(0.0, 0.0, 0.0),
            end_pose=(0.5, 0.0, 0.0),
        )
        measurement = SimpleNamespace(
            x=0.0,
            y=0.0,
            yaw_rad=0.0,
            lateral_error_m=0.0,
            heading_error_deg=0.0,
            longitudinal_error_m=0.0,
            reference_inside_bay=False,
            to_metadata=lambda: {"x": 0.0, "y": 0.0},
        )
        monkeypatch.setattr(
            align03,
            "plan_lateral_correction",
            lambda **kwargs: SimpleNamespace(
                required=True,
                ok=True,
                phases=(phase,),
                reason=None,
                to_metadata=lambda: {"ok": True},
            ),
        )
        monkeypatch.setattr(
            align03,
            "_reposition_preflight",
            lambda **kwargs: {"ok": True},
        )
        monkeypatch.setattr(
            align03,
            "_measure",
            lambda *a, **k: (
                measurement,
                {
                    "x": 0.0,
                    "y": 0.0,
                    "z": 5.8,
                    "yaw_rad": 0.0,
                    "yaw_deg": 0.0,
                    "speed": 0.0,
                    "frame": 1,
                    "sim_time": 1.0,
                },
                [],
            ),
        )
        monkeypatch.setattr(
            align03,
            "verify_alignment",
            lambda *args, **kwargs: SimpleNamespace(
                completed=True, reasons=(), to_metadata=lambda: {}
            ),
        )
        monkeypatch.setattr(
            align03,
            "validate_phase_execution",
            lambda **kwargs: SimpleNamespace(
                ok=True, reasons=(), to_metadata=lambda: {}
            ),
        )
        monkeypatch.setattr(
            align03.steering_telemetry,
            "record_configuration",
            lambda result, **kwargs: result,
        )
        monkeypatch.setattr(
            align03.nav01e,
            "_validate_kernel_correlation",
            lambda *args, **kwargs: (None, None),
            raising=False,
        )
        real_check = align03.reposition_safety.check_reposition_dynamic_safety
        seen = []

        def spy_check(**kwargs):
            seen.append(kwargs.get("action_distance_m"))
            return real_check(**kwargs)

        monkeypatch.setattr(
            align03.reposition_safety,
            "check_reposition_dynamic_safety",
            spy_check,
        )
        bridge = CAP08._FakeBridge()
        host = CAP08._FakeHost(bridge)
        result = align03._run_lateral_correction(
            session=session,
            ego=ego,
            target=target,
            binding=SimpleNamespace(),
            measurement=measurement,
            budget=align03.AlignmentBudget(max_rounds=4),
            collision_events=[],
            round_records=[],
            host_client=host,
            bridge=bridge,
            alignment_handler=lambda permit: {},
            out_dir=tmp_path,
            telemetry={},
        )

    assert result["record"]["executed"] is True, result["record"]["reason"]
    assert seen, "lateral correction must run the shared per-tick dynamic check"
    assert all(value is not None for value in seen)
    assert seen[0] == pytest.approx(0.5, abs=1e-3)
    assert min(seen) < 0.5
    attempts = result["record"]["attempts"]
    records = attempts[0]["transaction"]["vehicle"]["records"]
    assert any(
        record.get("dynamic_safety", {}).get("ground_probe_mode")
        == "action_reachable"
        for record in records
    )


# --------------------------------------------------------------------------- #
# Phase D: offline replay of the original RUN-03 phase-0 input
# --------------------------------------------------------------------------- #


def _run03_phase0_inputs():
    tx_path = RUN03_DIR / "alignment" / "kernel_bridge_transactions.jsonl"
    staging_path = RUN03_DIR / "alignment" / "calibration_staging.json"
    assert tx_path.is_file(), f"missing RUN-03 transaction: {tx_path}"
    assert staging_path.is_file(), f"missing RUN-03 staging: {staging_path}"
    transactions = [
        json.loads(line)
        for line in tx_path.read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]
    tx = next(
        item
        for item in transactions
        if str(item.get("request_id", "")).startswith(
            "cap07b-03-calstage-p00-req"
        )
    )
    vehicle = tx["vehicle"]
    record = next(
        item
        for item in vehicle["records"]
        if item.get("record_kind") == "dynamic_safety_stop"
    )
    staging = json.loads(staging_path.read_text(encoding="utf-8"))
    phase_meta = staging["execution"]["record"]["phases"][0]
    return tx, vehicle, record, phase_meta


def _run03_state(record):
    pose = record["pose"]
    return {
        "x": float(pose["x"]),
        "y": float(pose["y"]),
        "z": float(pose["z"]),
        "yaw_deg": float(pose["yaw_deg"]),
        "yaw_rad": float(pose["yaw_rad"]),
        "speed": float(pose["speed_mps"]),
        "frame": int(pose.get("frame") or 1),
        "sim_time": 1.0,
    }


def test_run03_original_phase0_offline_replay_root_cause_resolved():
    tx, vehicle, record, phase_meta = _run03_phase0_inputs()
    assert vehicle["status"] == "failed"
    assert vehicle["moved_m"] == pytest.approx(0.0, abs=1e-9)
    assert vehicle["stop_verified"] is True
    assert vehicle["stop_reason"] == (
        "dynamic_safety_unknown:ground_hit_non_ground_structure"
    )
    original_safety = record["dynamic_safety"]
    assert original_safety["ground_probe_mode"] == "route_preview"
    assert original_safety["action_distance_m"] is None
    assert [
        diagnostic["predicted_distance"]
        for diagnostic in original_safety["ground_probe_diagnostics"]
    ] == pytest.approx([3.303, 4.303, 5.303], abs=1e-3)
    assert all(
        probe["ground_evidence_status"] == rs.GROUND_EVIDENCE_STRUCTURE
        and probe["hit_z"] == pytest.approx(5.8012, abs=1e-4)
        and probe["hit_label"] == "none"
        for probe in original_safety["ground_probes"]
    )

    points = tuple(tuple(float(v) for v in point) for point in phase_meta["points"])
    cumulative = [0.0]
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        cumulative.append(
            cumulative[-1] + math.hypot(x1 - x0, y1 - y0)
        )
    control_length = cumulative[-1]
    assert control_length == pytest.approx(0.1148, abs=1e-3)
    phase = SimpleNamespace(
        phase_index=int(phase_meta["phase_index"]),
        direction=str(phase_meta["direction"]),
        reverse=bool(phase_meta["reverse"]),
        points=points,
        length_m=float(phase_meta["length_m"]),
        start_station_m=float(phase_meta["start_station_m"]),
        end_station_m=float(phase_meta["end_station_m"]),
        start_pose=tuple(phase_meta["start_pose"]),
        end_pose=tuple(phase_meta["end_pose"]),
        to_metadata=lambda: phase_meta,
    )
    state = _run03_state(record)
    command_meta = record["command_not_applied"]
    command = _command(
        steer=float(command_meta["steer"]),
        reverse=bool(command_meta["reverse"]),
    )
    s_at_stop = float(record.get("route_s") or 0.0)
    remaining_action = max(0.0, control_length - s_at_stop)

    # Fake world returns the archived RUN-03 NONE-labelled floor plane at the
    # new action-reachable probe points (hit_position is taken from the actual
    # ray x/y, matching the archived vertical ray behavior).
    session = _make_session(floor_hit_impl=_none_floor(5.8012))
    replayed = rs.check_reposition_dynamic_safety(
        session=session,
        target=_target(),
        phase=phase,
        current_state=state,
        command=command,
        carla_module=_FAKE_CARLA,
        stop_distance_m=1.0,
        obstacle_clearance_m=0.20,
        floor_probe_z=7.0,
        max_ground_z=MAX_GROUND_Z,
        ego_geometry=_ego_geometry(),
        ego_hull_margin_m=0.0,
        action_distance_m=remaining_action,
    )

    assert replayed.status == rs.SAFETY_CLEAR, replayed.reasons
    assert replayed.metadata["ground_probe_mode"] == "action_reachable"
    assert replayed.metadata["action_distance_m"] == pytest.approx(
        remaining_action, abs=1e-4
    )
    assert replayed.metadata["stopping_extension_m"] == pytest.approx(
        0.04, abs=1e-4
    )
    reachable = replayed.metadata["action_reachable_distance_m"]
    leading = (
        PARKING_FOOTPRINT.half_length
        + PARKING_FOOTPRINT.front_margin
    )
    assert reachable == pytest.approx(remaining_action + 0.04, abs=1e-4)
    distances = [
        diagnostic["predicted_distance"]
        for diagnostic in replayed.metadata["ground_probe_diagnostics"]
    ]
    assert distances == pytest.approx(
        [leading + 0.5 * reachable / 2.5,
         leading + 1.5 * reachable / 2.5,
         leading + 2.5 * reachable / 2.5],
        abs=1e-3,
    )
    assert all(distance < 3.0 for distance in distances)
    assert all(
        distance <= leading + reachable + 1e-4 for distance in distances
    )
    assert all(
        diagnostic["probe_reachable"] is True
        and diagnostic["action_distance"] == pytest.approx(
            remaining_action, abs=1e-4
        )
        for diagnostic in replayed.metadata["ground_probe_diagnostics"]
    )
    assert replayed.metadata["future_route_preview_diagnostic"] == {
        "evaluated": False,
        "nominal_ground_offsets_m": [0.5, 1.5, 2.5],
        "nominal_predicted_distances_m": [3.303, 4.303, 5.303],
        "note": (
            "Route-level preview geometry is diagnostic only when "
            "action_distance_m is supplied; unreachable far probes are "
            "not used as current-action danger and are re-evaluated as "
            "the reachable horizon advances."
        ),
    }
    corr = replayed.metadata["ground_geometry_corroboration"]
    assert corr["status"] == "CORROBORATED"
    assert corr["corroborated"] is True
    assert all(
        probe["ground_evidence_status"] == rs.GROUND_EVIDENCE_UNLABELED
        and probe["geometry_corroborated"] is True
        and probe["floor_z"] == pytest.approx(5.8012, abs=1e-4)
        for probe in replayed.metadata["ground_probes"]
    )
    assert replayed.metadata["max_ground_z"] == pytest.approx(5.95)

    # Corroborated NONE height still passes the original MAX_GROUND_Z check:
    # an elevated support plane above 5.95 blocks.
    elevated_state = dict(state, z=5.99)
    elevated = rs.check_reposition_dynamic_safety(
        session=_make_session(floor_hit_impl=_none_floor(6.0)),
        target=_target(),
        phase=phase,
        current_state=elevated_state,
        command=command,
        carla_module=_FAKE_CARLA,
        stop_distance_m=1.0,
        obstacle_clearance_m=0.20,
        floor_probe_z=7.0,
        max_ground_z=MAX_GROUND_Z,
        ego_geometry=_ego_geometry(),
        ego_hull_margin_m=0.0,
        action_distance_m=remaining_action,
    )
    assert elevated.status == rs.SAFETY_BLOCKED
    assert elevated.reason_code == "ground_too_high"
    assert elevated.metadata["max_ground_z"] == pytest.approx(5.95)

    # A real unlabeled structure/hazard (height far above the support plane)
    # is never promoted to floor and stays fail-closed.
    unconfirmed = rs.check_reposition_dynamic_safety(
        session=_make_session(floor_hit_impl=_none_floor(6.8)),
        target=_target(),
        phase=phase,
        current_state=state,
        command=command,
        carla_module=_FAKE_CARLA,
        stop_distance_m=1.0,
        obstacle_clearance_m=0.20,
        floor_probe_z=7.0,
        max_ground_z=MAX_GROUND_Z,
        ego_geometry=_ego_geometry(),
        ego_hull_margin_m=0.0,
        action_distance_m=remaining_action,
    )
    assert unconfirmed.status == rs.SAFETY_UNKNOWN
    assert unconfirmed.reason_code == "ground_unlabeled_not_corroborated"
