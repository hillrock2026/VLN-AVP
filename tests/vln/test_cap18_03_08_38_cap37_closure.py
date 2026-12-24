"""CAP-18.03-08-38: CAP37-1 stop-record integration and dynamic probe geometry.

Offline only. No CARLA server, Kernel Session/Permit/HMAC, Taichu call or
vehicle motion is created.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import reposition_safety as rs
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.route_control import MAX_GROUND_Z
from vln.parking.alignment import AlignmentBudget

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = REPO_ROOT / "scripts"
CAP31_PATH = REPO_ROOT / "tests" / "vln" / "test_cap18_03_08_31_restaging_dynamic_safety.py"
CAP35_PATH = REPO_ROOT / "tests" / "vln" / "test_cap18_03_08_35_restaging_entry_handoff.py"
CAP08_PATH = REPO_ROOT / "tests" / "vln" / "test_cap18_03_08_08_alignment_recovery.py"
CAP06_PATH = REPO_ROOT / "tests" / "vln" / "test_cap18_03_08_06_01_restage_lifecycle.py"


def _load(name: str, path: Path):
    import importlib.util

    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


CAP31 = _load("cap38_cap31_fixtures", CAP31_PATH)
CAP35 = _load("cap38_cap35_fixtures", CAP35_PATH)
CAP08 = _load("cap38_cap08_fixtures", CAP08_PATH)
CAP06 = _load("cap38_cap06_fixtures", CAP06_PATH)


def _stop_record(
    *,
    x=-4.0344,
    y=-17.049,
    z=5.7908,
    yaw_deg=-88.8152,
    verdict="BLOCKED",
    reason_code="swept_footprint_clearance_violation",
):
    return {
        "step": 0,
        "record_kind": "dynamic_safety_stop",
        "phase": "FORWARD_TO_STAGING",
        "round_index": 1,
        "reverse": False,
        "pose": {
            "x": x,
            "y": y,
            "z": z,
            "yaw_deg": yaw_deg,
            "yaw_rad": math.radians(yaw_deg),
            "speed_mps": 0.0,
            "frame": 1769438,
        },
        "travelled_m": 0.0,
        "command_not_applied": {
            "steer": -0.2068,
            "throttle": 0.4,
            "brake": 0.0,
            "reverse": False,
        },
        "dynamic_safety": {
            "status": verdict,
            "reason_code": reason_code,
            "reasons": [reason_code],
        },
    }


# --------------------------------------------------------------------------- #
# WP1: schema-aware stop-record pose extraction and lifecycle preservation
# --------------------------------------------------------------------------- #
def test_execution_record_trace_pose_extracts_flat_and_nested_pose():
    with CAP08._load_align("cap38_pose_extract") as align03:
        assert align03._execution_record_trace_pose(
            {"x": 1.5, "y": -2.5, "yaw_deg": 30.0}
        ) == pytest.approx((1.5, -2.5, math.radians(30.0)))
        assert align03._execution_record_trace_pose(_stop_record()) == pytest.approx(
            (-4.0344, -17.049, math.radians(-88.8152))
        )
        # The real nested schema also carries yaw_rad; yaw_deg remains primary.
        assert align03._execution_record_trace_pose(
            {
                "record_kind": "dynamic_safety_stop",
                "pose": {"x": 0.0, "y": 0.0, "yaw_rad": 0.25},
            }
        ) == pytest.approx((0.0, 0.0, 0.25))


@pytest.mark.parametrize(
    "bad_record",
    [
        {"record_kind": "dynamic_safety_stop"},
        {"record_kind": "dynamic_safety_stop", "pose": None},
        {"record_kind": "dynamic_safety_stop", "pose": []},
        {"record_kind": "dynamic_safety_stop", "pose": {"x": 1.0, "y": 2.0}},
        {
            "record_kind": "dynamic_safety_stop",
            "pose": {"x": None, "y": 2.0, "yaw_deg": 0.0},
        },
        {
            "record_kind": "dynamic_safety_stop",
            "pose": {"x": float("nan"), "y": 2.0, "yaw_deg": 0.0},
        },
        {
            "record_kind": "dynamic_safety_stop",
            "pose": {"x": True, "y": 2.0, "yaw_deg": 0.0},
        },
        {
            "record_kind": "dynamic_safety_stop",
            "pose": {"x": 1.0, "y": 2.0, "yaw_rad": float("inf")},
        },
        {"x": 1.0, "y": 2.0},
        {"x": 1.0, "y": 2.0, "yaw_deg": "0"},
        "not-a-mapping",
    ],
)
def test_execution_record_trace_pose_malformed_pose_fails_explicitly(bad_record):
    with CAP08._load_align("cap38_pose_malformed") as align03:
        with pytest.raises(ValueError, match="execution_record_malformed|must_be_finite"):
            align03._execution_record_trace_pose(bad_record)


def _fake_alignment_measurement():
    return SimpleNamespace(
        inside_allowed_region=True,
        reference_inside_bay=False,
        boundary_clearance_m=1.0,
        obstacle_clearance_m=1.0,
        lateral_error_m=0.0,
        heading_error_deg=0.0,
        longitudinal_error_m=0.0,
        stability=SimpleNamespace(stable=True),
        to_metadata=lambda: {
            "x": 0.0,
            "y": 0.0,
            "yaw_rad": 0.0,
            "lateral_error_m": 0.0,
            "heading_error_deg": 0.0,
            "longitudinal_error_m": 0.0,
        },
    )


def _run_post_reposition_stop(monkeypatch, tmp_path, *, execution_records):
    with CAP08._load_align("cap38_on_phase_stop") as align03:
        target = CAP06._target()
        measurement = CAP06._measurement(target)
        rounds: list[dict] = []
        trace_poses: list[tuple[float, float, float]] = []
        permits: list[tuple] = []
        state = CAP06._state()
        stop_record = _stop_record()

        execution = CAP06._execution(
            safety_stop=True,
            phase_success=False,
            stop_reason=(
                "dynamic_safety_blocked:"
                "swept_footprint_clearance_violation"
            ),
            travelled_m=0.0,
            stopped=True,
        )
        execution["records"] = execution_records
        execution["brake_attempted"] = True
        execution["stop_verified"] = True

        def fake_run_round_via_kernel(**kwargs):
            permits.append(kwargs)
            return {
                "ok": True,
                "phase_success": False,
                "moved_m": 0.0,
                "execution": execution,
                "kernel": {
                    "called": True,
                    "request_id": "permit-1",
                    "transaction": {
                        "request_id": "permit-1",
                        "status": "completed",
                        "stopped": True,
                    },
                },
            }

        monkeypatch.setattr(
            align03, "_run_round_via_kernel", fake_run_round_via_kernel
        )
        monkeypatch.setattr(
            align03,
            "plan_alignment_restage_round",
            lambda *args, **kwargs: CAP06._FakeRoute(),
        )
        monkeypatch.setattr(
            align03, "_preflight", lambda *args, **kwargs: {"ok": True}
        )
        monkeypatch.setattr(
            align03,
            "_measure",
            lambda *args, **kwargs: (measurement, state, []),
        )
        monkeypatch.setattr(
            align03,
            "verify_alignment",
            lambda *args, **kwargs: SimpleNamespace(
                completed=False,
                stage="ALIGNMENT_PENDING",
                reasons=[],
                to_metadata=lambda: {
                    "completed": False,
                    "stage": "ALIGNMENT_PENDING",
                },
            ),
        )
        monkeypatch.setattr(
            align03,
            "alignment_round_improved",
            lambda *args, **kwargs: (False, ("stub",)),
        )
        monkeypatch.setattr(
            align03, "measurement_terminal_violations", lambda *a, **k: ()
        )

        result = align03._run_post_reposition_alignment(
            session=SimpleNamespace(),
            ego=SimpleNamespace(),
            target=target,
            binding=None,
            measurement=measurement,
            collision_events=[],
            budget=AlignmentBudget(max_rounds=4),
            round_records=rounds,
            trace_poses=trace_poses,
            host_client=None,
            bridge=None,
            max_rounds=4,
            region_margin_m=0.0,
            max_lateral_worsening_m=None,
        )
    return result, rounds, trace_poses, permits, stop_record


def test_on_phase_dynamic_stop_preserves_blocked_verdict_no_next_permit(
    monkeypatch, tmp_path
):
    stop_record = _stop_record()
    result, rounds, trace_poses, permits, _ = _run_post_reposition_stop(
        monkeypatch, tmp_path, execution_records=[stop_record]
    )
    assert len(permits) == 1, "no next Permit may be requested after BLOCKED"
    assert result["ok"] is False
    assert result["loop_status"] == "RESTAGE_STOP"
    assert "phase_safety_stop:dynamic_safety_blocked:" in result["reason"]
    assert "swept_footprint_clearance_violation" in result["reason"]
    assert len(rounds) == 1
    record = rounds[0]
    assert record["execution"]["safety_stop"] is True
    assert record["execution"]["stop_reason"] == (
        "dynamic_safety_blocked:swept_footprint_clearance_violation"
    )
    assert record["execution"]["stopped"] is True
    assert record["execution"]["stop_verified"] is True
    assert record["phase_validity"]["ok"] is False
    assert record["phase_validity"]["safety_stop"] is True
    assert record["phase_validity"]["stopped"] is True
    assert record["kernel"]["transaction"]["status"] == "completed"
    assert record["budget_after"]["rounds_used"] == 1
    assert record["budget_after"]["distance_used_m"] == pytest.approx(0.0)
    assert trace_poses[-1] == pytest.approx(
        (-4.0344, -17.049, math.radians(-88.8152))
    )
    # Original stop record is retained untouched.
    assert record["execution"]["records"][0]["record_kind"] == "dynamic_safety_stop"
    assert record["execution"]["records"][0]["dynamic_safety"]["status"] == "BLOCKED"


def test_on_phase_malformed_nested_pose_fails_explicitly_no_next_permit(
    monkeypatch, tmp_path
):
    malformed = _stop_record()
    malformed["pose"] = {"x": 1.0}
    with pytest.raises(ValueError, match="dynamic_safety_stop_pose|pose\\.y"):
        _run_post_reposition_stop(
            monkeypatch, tmp_path, execution_records=[malformed]
        )


# --------------------------------------------------------------------------- #
# WP1: Alignment main SAFE_STOP preserves the original BLOCKED stop reason
# --------------------------------------------------------------------------- #
class _MainSession:
    def __init__(self, ego):
        self.ego = ego
        self.world = SimpleNamespace(
            get_map=lambda: SimpleNamespace(name="Carla/Maps/TestMap"),
            get_settings=lambda: SimpleNamespace(synchronous_mode=True),
            get_snapshot=lambda: SimpleNamespace(frame=100),
            get_blueprint_library=lambda: SimpleNamespace(
                find=lambda _name: SimpleNamespace(
                    set_attribute=lambda *args, **kwargs: None
                )
            ),
            spawn_actor=lambda *args, **kwargs: SimpleNamespace(
                listen=lambda cb: None
            ),
        )
        self.client = SimpleNamespace(get_server_version=lambda: "test")
        self.actors = []
        self.ticks = 0

    def tick(self, n=1):
        self.ticks += int(n)

    def brake_to_stop(self, ego, max_ticks=100):
        ego.apply_control(
            SimpleNamespace(throttle=0.0, brake=1.0, steer=0.0, reverse=False)
        )

    def sim_time(self):
        return 1.0


class _MainBridge:
    def __init__(self):
        self.endpoint = "tcp://127.0.0.1:1"
        self.token = "token"
        self.transactions = []
        self.handler = None

    def set_handler(self, handler):
        self.handler = handler

    def unresolved_execution_reason(self):
        return None


class _MainHost:
    def __init__(self):
        self.requests = []
        self.stderr_lines = []

    def close(self):
        pass


def _run_alignment_main(monkeypatch, tmp_path, execution_records):
    with CAP08._load_align("cap38_main_stop") as align03:
        target = SimpleNamespace(
            bay_id="bay03",
            slot_node_id="park_slot",
            target_id="bay03",
            approach_node_id="park_entry",
            footprint=PARKING_FOOTPRINT,
            tolerances=SimpleNamespace(stop_speed_mps=0.05),
            region_contains=lambda x, y: True,
            to_metadata=lambda: {"bay_id": "bay03"},
        )
        measurement = _fake_alignment_measurement()
        state = {
            "x": 0.0,
            "y": 0.0,
            "z": 5.8,
            "yaw_deg": 0.0,
            "yaw_rad": 0.0,
            "speed": 0.0,
            "frame": 100,
            "sim_time": 1.0,
        }
        verification = SimpleNamespace(
            completed=False,
            stage="ALIGNMENT_PENDING",
            reasons=[],
            to_metadata=lambda: {
                "completed": False,
                "stage": "ALIGNMENT_PENDING",
            },
        )
        feasibility = SimpleNamespace(
            ok=False,
            reasons=["stub"],
            to_metadata=lambda: {"ok": False, "reasons": ["stub"]},
        )
        plan = SimpleNamespace(
            phase="FORWARD_TO_STAGING",
            reverse=False,
            end_pose=(0.0, 0.0, 0.0),
            heading_target_rad=0.0,
            max_sim_seconds=10.0,
            max_distance_m=1.0,
            to_metadata=lambda: {"phase": "FORWARD_TO_STAGING"},
        )
        route = SimpleNamespace(
            status="SELECTED",
            ok=True,
            reason="",
            plan=plan,
            to_metadata=lambda: {"status": "SELECTED"},
        )
        auth_state = {"revoked": []}

        class _Auth:
            entry_authorization_id = "entry-auth-1"

            def to_metadata(self):
                return {"authorized": not auth_state["revoked"]}

            def is_active(self, **kwargs):
                return not auth_state["revoked"]

        auth = _Auth()

        def authorize(*args, **kwargs):
            return auth

        def consume(authorization, **kwargs):
            return authorization

        def revoke(authorization, reason):
            auth_state["revoked"].append(reason)
            return authorization

        monkeypatch.setattr(
            align03,
            "load_binding_artifact",
            lambda path: SimpleNamespace(
                bay_id="bay03",
                slot_node_id="park_slot",
                to_metadata=lambda: {"bay_id": "bay03"},
            ),
        )
        monkeypatch.setattr(
            align03,
            "approach_state_from_result",
            lambda result: SimpleNamespace(
                matches_binding=lambda binding: True,
                pose={"x": 0.0, "y": 0.0, "z": 5.8, "yaw": 0.0},
            ),
        )
        monkeypatch.setattr(
            align03,
            "require_target_profile",
            lambda bay, slot: SimpleNamespace(
                approach_node_id="park_entry",
                alignment_target=lambda **kwargs: target,
            ),
        )
        monkeypatch.setattr(
            align03,
            "_load_entry_precondition",
            lambda *args, **kwargs: (
                auth,
                {"observation_image_hashes": []},
            ),
        )
        monkeypatch.setattr(align03, "_load_obstacles", lambda path: ())
        monkeypatch.setattr(align03, "authorize_alignment", authorize)
        monkeypatch.setattr(
            align03, "consume_alignment_authorization", consume
        )
        monkeypatch.setattr(align03, "revoke_alignment_authorization", revoke)
        monkeypatch.setattr(
            align03,
            "_measure",
            lambda *args, **kwargs: (measurement, state, []),
        )
        monkeypatch.setattr(
            align03, "measure_alignment", lambda *args, **kwargs: measurement
        )
        monkeypatch.setattr(
            align03, "verify_alignment", lambda *args, **kwargs: verification
        )
        monkeypatch.setattr(
            align03,
            "_evaluate_entry_feasibility_live",
            lambda **kwargs: (feasibility, {"source": "fixture"}),
        )
        monkeypatch.setattr(
            align03,
            "plan_alignment_round",
            lambda *args, **kwargs: route,
        )
        monkeypatch.setattr(
            align03, "_preflight", lambda *args, **kwargs: {"ok": True}
        )
        monkeypatch.setattr(
            align03,
            "alignment_round_improved",
            lambda *args, **kwargs: (False, ("stub",)),
        )
        monkeypatch.setattr(
            align03, "measurement_terminal_violations", lambda *a, **k: ()
        )
        monkeypatch.setattr(
            align03,
            "alignment_overall_improved",
            lambda *args, **kwargs: (False, ("stub",)),
        )
        monkeypatch.setattr(
            align03, "validate_alignment_poses", lambda *args, **kwargs: []
        )
        monkeypatch.setattr(
            align03,
            "alignment_completion_succeeded",
            lambda **kwargs: False,
        )
        run_calls = []

        def fake_run_round(**kwargs):
            run_calls.append(kwargs)
            execution = CAP06._execution(
                safety_stop=True,
                phase_success=False,
                stop_reason=(
                    "dynamic_safety_blocked:"
                    "swept_footprint_clearance_violation"
                ),
                travelled_m=0.0,
                stopped=True,
            )
            execution["records"] = execution_records
            execution["stop_verified"] = True
            return {
                "ok": True,
                "phase_success": False,
                "moved_m": 0.0,
                "execution": execution,
                "kernel": {
                    "called": True,
                    "request_id": "permit-1",
                    "transaction": {
                        "request_id": "permit-1",
                        "status": "completed",
                    },
                },
            }

        monkeypatch.setattr(
            align03, "_run_round_via_kernel", fake_run_round
        )
        ego = CAP08.A02._TickEgo(
            None, x=0.0, y=0.0, yaw_deg=0.0, dx=0.0, dy=0.0
        )
        ego.world = SimpleNamespace(frame=100)
        session = _MainSession(ego)
        approach_path = tmp_path / "approach.json"
        approach_path.write_text(
            json.dumps(
                {
                    "goal_spec": {
                        "node_id": "park_entry",
                        "x": 0.0,
                        "y": 0.0,
                        "heading_rad": 0.0,
                    }
                }
            ),
            encoding="utf-8",
        )
        out_dir = tmp_path / "align-out"
        code = align03.main(
            [
                "--approach-result",
                str(approach_path),
                "--output-dir",
                str(out_dir),
            ],
            runtime={
                "session": session,
                "ego": ego,
                "bridge": _MainBridge(),
                "host_client": _MainHost(),
                "keep_runtime": True,
            },
        )
        result = json.loads(
            (out_dir / "result.json").read_text(encoding="utf-8")
        )
    return code, result, run_calls, auth_state


def test_alignment_main_dynamic_stop_preserves_blocked_and_stops(monkeypatch, tmp_path):
    stop_record = _stop_record()
    code, result, run_calls, auth_state = _run_alignment_main(
        monkeypatch, tmp_path, [stop_record]
    )
    assert code == 3
    assert result["status"] == "SAFE_STOP"
    assert result["decision"] == "SAFE_STOP"
    assert result["error"] == (
        "phase_safety_stop:dynamic_safety_blocked:"
        "swept_footprint_clearance_violation"
    ), result.get("traceback")
    assert len(run_calls) == 1, "no next Permit/round may be requested"
    assert result["rounds"][0]["execution"]["safety_stop"] is True
    assert result["rounds"][0]["execution"]["stop_reason"] == (
        "dynamic_safety_blocked:swept_footprint_clearance_violation"
    )
    assert result["rounds"][0]["kernel"]["transaction"]["status"] == "completed"
    assert result["rounds"][0]["dynamic_safety_stop_records"][0] == stop_record
    assert result["rounds"][0]["budget_after"]["distance_used_m"] == pytest.approx(0.0)
    assert result["rounds"][0]["budget_after"]["rounds_used"] == 1
    assert auth_state["revoked"], "authorization must be revoked on failure"
    assert result["alignment_authorization"]["authorized"] is False


def test_alignment_main_malformed_stop_pose_fails_closed_and_revokes(
    monkeypatch, tmp_path
):
    malformed = _stop_record()
    malformed["pose"] = {"x": 1.0, "y": 2.0}
    code, result, run_calls, auth_state = _run_alignment_main(
        monkeypatch, tmp_path, [malformed]
    )
    assert code == 3
    assert result["status"] == "SAFE_STOP"
    assert "ValueError: execution_record_malformed" in result["error"]
    assert len(run_calls) == 1
    assert auth_state["revoked"]


# --------------------------------------------------------------------------- #
# WP2: live ego geometry envelope and probe origin safety
# --------------------------------------------------------------------------- #
def _live_ego_bbox():
    return SimpleNamespace(
        location=SimpleNamespace(x=0.0, y=0.0, z=0.763),
        rotation=SimpleNamespace(pitch=0.20141, yaw=-0.000146, roll=0.003514),
        extent=SimpleNamespace(x=2.503, y=0.9405, z=0.7702),
    )


def _geometry_plan(
    *,
    x=0.0,
    y=0.0,
    z=5.8,
    yaw_deg=0.0,
    steer=0.0,
    reverse=False,
    ego_geometry=None,
    ego_hull_margin_m=rs.DEFAULT_EGO_HULL_MARGIN_M,
):
    return rs.build_safety_probe_plan(
        pose=CAP31._pose(x=x, y=y, z=z, yaw_deg=yaw_deg),
        footprint=PARKING_FOOTPRINT,
        command_steer=steer,
        command_reverse=reverse,
        stop_distance_m=1.0,
        ego_geometry=_live_ego_bbox() if ego_geometry is None else ego_geometry,
        ego_hull_margin_m=ego_hull_margin_m,
    )


def _local_xy(plan, point):
    yaw = plan.pose.yaw_rad
    dx = float(point[0]) - plan.pose.x
    dy = float(point[1]) - plan.pose.y
    c, s = math.cos(yaw), math.sin(yaw)
    return dx * c + dy * s, -dx * s + dy * c


def _outside_envelope(plan, point):
    lx, ly = _local_xy(plan, point)
    xmin, xmax, ymin, ymax = plan.origin_envelope_xy_m
    return (
        lx < xmin - 1e-9
        or lx > xmax + 1e-9
        or ly < ymin - 1e-9
        or ly > ymax + 1e-9
    )


def test_parse_ego_collision_envelope_pads_live_bbox():
    envelope = rs.parse_ego_collision_envelope(_live_ego_bbox())
    assert envelope.hull_margin_m == pytest.approx(rs.DEFAULT_EGO_HULL_MARGIN_M)
    assert envelope.local_x_max_m == pytest.approx(2.503 + 0.03, abs=5e-3)
    assert envelope.local_y_max_m == pytest.approx(0.9405 + 0.03, abs=5e-3)
    assert envelope.local_y_max_m > 0.9544


def test_parse_ego_collision_envelope_handles_nonzero_location_and_rotation():
    geometry = SimpleNamespace(
        location=SimpleNamespace(x=0.10, y=-0.05, z=0.70),
        rotation=SimpleNamespace(pitch=5.0, yaw=20.0, roll=-8.0),
        extent=SimpleNamespace(x=2.2, y=0.90, z=0.75),
    )
    envelope = rs.parse_ego_collision_envelope(
        geometry, hull_margin_m=0.04
    )
    padded = (2.24, 0.94, 0.79)
    yaw, pitch, roll = map(
        math.radians, (geometry.rotation.yaw, geometry.rotation.pitch, geometry.rotation.roll)
    )
    cy, sy = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cr, sr = math.cos(roll), math.sin(roll)
    matrix = (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )
    hx = sum(abs(matrix[0][j]) * padded[j] for j in range(3))
    hy = sum(abs(matrix[1][j]) * padded[j] for j in range(3))
    assert envelope.local_x_min_m == pytest.approx(0.10 - hx)
    assert envelope.local_x_max_m == pytest.approx(0.10 + hx)
    assert envelope.local_y_min_m == pytest.approx(-0.05 - hy)
    assert envelope.local_y_max_m == pytest.approx(-0.05 + hy)
    # Rotation widens the XY projection past the unrotated padded extents.
    assert hx > padded[0]


@pytest.mark.parametrize(
    "geometry",
    [
        None,
        {},
        {"location": {"x": 0, "y": 0, "z": 0}, "extent": {"x": 1, "y": 1, "z": 1}},
        SimpleNamespace(
            location=SimpleNamespace(x=0, y=0, z=0),
            rotation=SimpleNamespace(pitch=0, yaw=0, roll=0),
            extent=SimpleNamespace(x=0.0, y=1.0, z=1.0),
        ),
        SimpleNamespace(
            location=SimpleNamespace(x=0, y=0, z=0),
            rotation=SimpleNamespace(pitch=float("nan"), yaw=0, roll=0),
            extent=SimpleNamespace(x=1.0, y=1.0, z=1.0),
        ),
        SimpleNamespace(
            location=SimpleNamespace(x=5.0, y=0, z=0),
            rotation=SimpleNamespace(pitch=0, yaw=0, roll=0),
            extent=SimpleNamespace(x=1.0, y=1.0, z=1.0),
        ),
    ],
)
def test_parse_ego_collision_envelope_malformed_raises(geometry):
    with pytest.raises(ValueError):
        rs.parse_ego_collision_envelope(geometry)


@pytest.mark.parametrize("yaw_deg", [-90.0, -45.0, 0.0, 37.5, 90.0, 180.0])
@pytest.mark.parametrize("reverse", [False, True])
def test_probe_origins_outside_ego_envelope_left_right_and_yaw(
    yaw_deg, reverse
):
    plan = _geometry_plan(yaw_deg=yaw_deg, reverse=reverse)
    assert plan.origin_envelope_xy_m is not None
    for beam in plan.beams:
        assert _outside_envelope(plan, beam.origin), beam.ray_id
    # All origins are also strictly outside the observed CAP-37 collision
    # hit extent (local y up to 0.9544) on both sides.
    for beam in plan.beams:
        lx, ly = _local_xy(plan, beam.origin)
        if beam.kind == "radial":
            assert abs(ly) > 0.9544 or abs(lx) > 2.503 + 0.03


def test_cap37_radial_origins_are_outside_observed_self_hit_extent():
    plan = rs.build_safety_probe_plan(
        pose=CAP31._pose(
            x=-4.0344, y=-17.049, z=5.7908, yaw_deg=-88.8152, speed=0.0
        ),
        footprint=PARKING_FOOTPRINT,
        command_steer=-0.2068,
        command_reverse=False,
        stop_distance_m=1.0,
        ego_geometry=_live_ego_bbox(),
        ego_hull_margin_m=rs.DEFAULT_EGO_HULL_MARGIN_M,
    )
    for ray_id in ("radial_02_h0", "radial_02_h1", "radial_14_h0", "radial_14_h1"):
        beam = next(b for b in plan.beams if b.ray_id == ray_id)
        lx, ly = _local_xy(plan, beam.origin)
        assert ly > 0.9544, (ray_id, lx, ly)
        assert _outside_envelope(plan, beam.origin)


def test_probe_origins_different_z_and_transform_keep_envelope():
    plan_low = _geometry_plan(x=3.0, y=-2.0, z=5.0, yaw_deg=25.0)
    plan_high = _geometry_plan(x=3.0, y=-2.0, z=8.5, yaw_deg=25.0)
    assert [b.origin[2] - plan_low.pose.z for b in plan_low.beams] == pytest.approx(
        [b.origin[2] - plan_high.pose.z for b in plan_high.beams]
    )
    assert plan_low.beams[0].origin[2] == pytest.approx(5.0 + 0.35)
    assert plan_high.beams[0].origin[2] == pytest.approx(8.5 + 0.35)
    for beam in plan_low.beams + plan_high.beams:
        assert _outside_envelope(plan_low, beam.origin)


class _EgoSelfHitSession(CAP31._FakeSafetySession):
    """PhysX-like session: a hit at ray origin if origin is inside ego hull."""

    def __init__(self, hull_half_width=0.9544, hull_z_min=0.34, hull_z_max=0.81):
        super().__init__()
        self.hull_half_width = float(hull_half_width)
        self.hull_z_min = float(hull_z_min)
        self.hull_z_max = float(hull_z_max)
        self.hull_hits = 0

    def ray_hit(self, start, end):
        self.ray_calls += 1
        z = float(getattr(start, "z", 0.0))
        # Simple world-aligned ego hull for yaw 0 pose at origin.
        if (
            abs(float(start.x)) <= 2.503
            and abs(float(start.y)) <= self.hull_half_width
            and 5.0 + self.hull_z_min <= z <= 5.0 + self.hull_z_max
        ):
            self.hull_hits += 1
            return SimpleNamespace(
                location=SimpleNamespace(
                    x=float(start.x), y=float(start.y), z=z
                )
            )
        return super().ray_hit(start, end)


def test_live_geometry_avoids_self_hit_and_still_detects_real_obstacles():
    state = CAP31._state(z=5.0, yaw_deg=0.0)
    command = CAP31._command()
    self_hit = _EgoSelfHitSession()
    clear = rs.check_reposition_dynamic_safety(
        session=self_hit,
        target=CAP31._target(),
        phase=SimpleNamespace(phase_index=0, direction="FORWARD"),
        current_state=state,
        command=command,
        carla_module=CAP31._FAKE_CARLA,
        stop_distance_m=1.0,
        obstacle_clearance_m=0.20,
        floor_probe_z=7.0,
        max_ground_z=MAX_GROUND_Z,
        ego_geometry=_live_ego_bbox(),
    )
    assert self_hit.hull_hits == 0
    assert clear.status == rs.SAFETY_CLEAR

    side = CAP31._CircleObstacle(
        0.0,
        PARKING_FOOTPRINT.half_width + 0.08,
        radius=0.015,
        z_min=5.0 + 0.25,
        z_max=5.0 + 0.9,
    )
    blocked = rs.check_reposition_dynamic_safety(
        session=CAP31._FakeSafetySession([side]),
        target=CAP31._target(),
        phase=SimpleNamespace(phase_index=0, direction="FORWARD"),
        current_state=state,
        command=command,
        carla_module=CAP31._FAKE_CARLA,
        stop_distance_m=1.0,
        obstacle_clearance_m=0.20,
        floor_probe_z=7.0,
        max_ground_z=MAX_GROUND_Z,
        ego_geometry=_live_ego_bbox(),
    )
    assert blocked.status == rs.SAFETY_BLOCKED
    assert any(
        item["code"] == "swept_footprint_clearance_violation"
        for item in blocked.metadata["violations"]
    )

    forward = CAP31._CircleObstacle(
        PARKING_FOOTPRINT.half_length
        + PARKING_FOOTPRINT.front_margin
        + 0.25,
        0.0,
        radius=0.02,
    )
    forward_blocked = rs.check_reposition_dynamic_safety(
        session=CAP31._FakeSafetySession([forward]),
        target=CAP31._target(),
        phase=SimpleNamespace(phase_index=0, direction="FORWARD"),
        current_state=state,
        command=command,
        carla_module=CAP31._FAKE_CARLA,
        stop_distance_m=1.0,
        obstacle_clearance_m=0.20,
        floor_probe_z=7.0,
        max_ground_z=MAX_GROUND_Z,
        ego_geometry=_live_ego_bbox(),
    )
    assert forward_blocked.status == rs.SAFETY_BLOCKED


def test_unknown_or_malformed_geometry_fails_closed_unknown_without_rays():
    state = CAP31._state()
    command = CAP31._command()
    for geometry in (None, {}, {"location": {}, "extent": {}}):
        session = CAP31._FakeSafetySession()
        result = rs.check_reposition_dynamic_safety(
            session=session,
            target=CAP31._target(),
            phase=SimpleNamespace(phase_index=0, direction="FORWARD"),
            current_state=state,
            command=command,
            carla_module=CAP31._FAKE_CARLA,
            stop_distance_m=1.0,
            obstacle_clearance_m=0.20,
            floor_probe_z=7.0,
            max_ground_z=MAX_GROUND_Z,
            ego_geometry=geometry,
        )
        assert result.status == rs.SAFETY_UNKNOWN
        assert result.reason_code == "invalid_safety_inputs"
        assert session.ray_calls == 0
        assert session.floor_calls == 0


def test_driver_missing_ego_geometry_fails_closed_without_control(monkeypatch):
    with CAP31._load_align("cap38_missing_geometry_driver") as align03:
        session, ego, _events = CAP31._drive_harness(align03, dx=0.05)
        del ego.bounding_box
        phase = CAP31._phase_from_maneuver(CAP31._straight_maneuver(0.4))
        align03.nav01e.PARKING_STOP_DISTANCE_M = 1.0
        result = align03._drive_reposition_phase(
            session=session,
            ego=ego,
            target=CAP31._target(),
            phase=phase,
            baseline_collisions=0,
            collision_events=[],
            attempt_index=1,
        )
    assert ego.controls == []
    assert result["safety_stop"] is True
    assert result["stop_reason"].startswith("dynamic_safety_unknown:")
    assert result["records"][-1]["record_kind"] == "dynamic_safety_stop"
    assert result["records"][-1]["dynamic_safety"]["status"] == rs.SAFETY_UNKNOWN
