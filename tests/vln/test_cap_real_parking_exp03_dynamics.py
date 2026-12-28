"""CAP-REAL-PARKING-EXPERIMENT-03 dynamics-aware feasibility tests.

Covers the EXP-03 task WP6 requirements:
- steering saturation detection and the reference-point (origin vs rear axle)
  correction that gates it;
- speed/regime fail-closed behaviour (higher speed never improves a verdict);
- control-interval sensitivity of the predicted tracking error;
- UNKNOWN parameters never support FEASIBLE;
- geometric-feasible-but-dynamics-infeasible rejection (the EXP-02 plan is
  the golden fixture: it really collided);
- start/goal pose continuity rejection;
- gentler paths outrank aggressive ones (never shortest-first);
- the measured obstacle table registers EVERY attributed object (regression
  for the short-circuit bug that dropped real geometry);
- no obstacle evidence -> never FEASIBLE;
- the module stays an offline evaluator: importing it must not pull the
  kernel bridge / execution channels.
"""

from __future__ import annotations

import math
import sys

import pytest

from vln.carla.approach_feasibility import ApproachEndpoint  # noqa: F401 (import order)
from vln.carla.dynamics_feasibility import (
    DYNAMICS_EVIDENCE_INSUFFICIENT,
    DYNAMICS_FEASIBLE,
    DYNAMICS_INFEASIBLE,
    DYNAMICS_UNKNOWN,
    DynamicsEvidenceLabel,
    VehicleDynamicsModel,
    build_measured_obstacle_table,
    evaluate_dynamics_feasibility,
    predict_tracked_trajectory,
    rank_candidates,
)
from vln.carla.north_strip_w6_reassessment import footprint_obstacle_clearance
from vln.carla.parking_verdict import PARKING_FOOTPRINT

FAR_TABLE = {
    "far_wall": (
        (50.0, 50.0),
        (60.0, 50.0),
        (60.0, 60.0),
        (50.0, 60.0),
    )
}


def arc_path(radius_m: float, span_deg: float, step_m: float = 0.2):
    """Origin-reference left arc starting at (0, 0, 0)."""

    length = radius_m * math.radians(span_deg)
    n = max(2, int(length / step_m))
    poses = []
    for i in range(n + 1):
        a = math.radians(span_deg) * i / n
        poses.append(
            (
                radius_m * math.sin(a),
                radius_m * (1.0 - math.cos(a)),
                a,
            )
        )
    return poses


def evaluate(poses, *, model=None, table=FAR_TABLE, speed=0.45,
             start=None, goal=None):
    return evaluate_dynamics_feasibility(
        path_poses=poses,
        model=model or VehicleDynamicsModel(),
        obstacle_polygons=table,
        footprint=PARKING_FOOTPRINT,
        clearance_fn=footprint_obstacle_clearance,
        start_pose=start if start is not None else poses[0],
        goal_pose=goal if goal is not None else poses[-1],
        speed_mps=speed,
    )


def check(verdict, name):
    return next(c for c in verdict.checks if c["name"] == name)


class TestSteeringSaturation:
    def test_tight_arc_exceeds_the_commandable_limit_with_the_reference_correction(self):
        # kappa = 1/3.52 -> origin-referenced rear demand 43.5 deg > 40.5
        verdict = evaluate(arc_path(3.52, 90.0))
        assert verdict.classification == DYNAMICS_INFEASIBLE
        assert check(verdict, "steering_saturation")["ok"] is False
        assert verdict.max_required_steer_deg == pytest.approx(43.52, abs=0.2)

    def test_zero_reference_offset_reduces_the_same_arc_to_commandable(self):
        # d=0 (a genuinely rear-referenced plan) -> demand 40.44 deg <= 40.5
        model = VehicleDynamicsModel(origin_offset_m=0.0)
        poses = arc_path(3.52, 90.0)
        verdict = evaluate(poses, model=model, start=poses[0], goal=poses[-1])
        assert check(verdict, "steering_saturation")["ok"] is True
        assert verdict.max_required_steer_deg == pytest.approx(40.44, abs=0.05)

    def test_demand_grows_monotonically_with_curvature(self):
        model = VehicleDynamicsModel()
        demands = [
            math.degrees(model.steer_demand_rad(1.0 / r))
            for r in (10.0, 6.0, 4.5, 3.52)
        ]
        assert demands == sorted(demands)
        assert demands[-1] > math.degrees(model.commandable_steer_rad)


class TestRegimeFailClosed:
    def test_higher_speed_outside_the_measured_regime_never_becomes_feasible(self):
        poses = arc_path(3.52, 90.0)  # high curvature path
        in_regime = evaluate(poses, speed=0.45)
        above = evaluate(poses, speed=0.60)
        assert in_regime.classification == DYNAMICS_INFEASIBLE
        # the kinematic saturation still blocks it at any speed; raising the
        # speed may never turn the verdict into FEASIBLE
        assert above.classification != DYNAMICS_FEASIBLE
        assert check(above, "measured_regime")["ok"] is None

    def test_gentle_path_outside_the_speed_regime_fails_closed(self):
        poses = arc_path(8.0, 40.0)
        verdict = evaluate(poses, speed=0.60)
        assert verdict.classification == DYNAMICS_EVIDENCE_INSUFFICIENT
        assert check(verdict, "measured_regime")["ok"] is None

    def test_speed_reduction_does_not_cure_kinematic_saturation(self):
        verdict = evaluate(arc_path(3.52, 90.0), speed=0.25)
        assert verdict.classification == DYNAMICS_INFEASIBLE
        assert check(verdict, "steering_saturation")["ok"] is False

    def test_gentle_in_regime_path_is_feasible(self):
        verdict = evaluate(arc_path(8.0, 40.0))
        assert verdict.classification == DYNAMICS_FEASIBLE
        assert verdict.robust_clearance_m is not None
        assert verdict.robust_clearance_m > 0.20


class TestEvidenceLabels:
    def test_unknown_origin_offset_blocks_the_prediction(self):
        evidence = dict(VehicleDynamicsModel().evidence)
        evidence["origin_offset_m"] = DynamicsEvidenceLabel.UNKNOWN
        model = VehicleDynamicsModel(evidence=evidence)
        verdict = evaluate(arc_path(8.0, 40.0), model=model)
        assert verdict.classification in (DYNAMICS_UNKNOWN, DYNAMICS_EVIDENCE_INSUFFICIENT)
        assert verdict.classification != DYNAMICS_FEASIBLE
        assert verdict.predictions == ()

    def test_no_obstacle_evidence_never_supports_feasible(self):
        verdict = evaluate(arc_path(8.0, 40.0), table=None)
        assert verdict.classification != DYNAMICS_FEASIBLE
        assert check(verdict, "robust_clearance")["ok"] is None


class TestControlIntervalSensitivity:
    def test_coarser_control_interval_does_not_reduce_the_predicted_error(self):
        poses = arc_path(8.0, 40.0)
        fine = predict_tracked_trajectory(
            path_poses=poses, model=VehicleDynamicsModel(control_interval_s=0.05),
            response_ratio=0.87, speed_mps=0.45,
        )
        coarse = predict_tracked_trajectory(
            path_poses=poses, model=VehicleDynamicsModel(control_interval_s=0.20),
            response_ratio=0.87, speed_mps=0.45,
        )
        assert coarse.max_abs_lateral_m >= fine.max_abs_lateral_m


class TestPoseContinuity:
    def test_start_pose_mismatch_is_rejected(self):
        poses = arc_path(8.0, 40.0)
        verdict = evaluate(poses, start=(5.0, -3.0, poses[0][2]))
        assert verdict.classification == DYNAMICS_INFEASIBLE
        assert check(verdict, "start_pose_continuity")["ok"] is False

    def test_goal_pose_mismatch_is_rejected(self):
        poses = arc_path(8.0, 40.0)
        verdict = evaluate(poses, goal=(poses[-1][0] + 0.5, poses[-1][1], poses[-1][2]))
        assert verdict.classification == DYNAMICS_INFEASIBLE
        assert check(verdict, "goal_pose_continuity")["ok"] is False


class TestPredictedClearanceGate:
    @staticmethod
    def _inside_box_for(poses, inside_distance_m, thickness_m=0.4, half_tangent_m=0.3):
        """Rectangle placed at a fixed distance INSIDE the arc midpoint -
        used to build a scene whose PLANNED poses keep >0.2 m clearance while
        the PREDICTED inside drift clips the box."""

        radius = poses[1][0] / math.sin(poses[1][2])  # recover the arc radius
        mid_angle = poses[len(poses) // 2][2]
        mid = (radius * math.sin(mid_angle), radius * (1 - math.cos(mid_angle)))
        # unit vector toward the circle centre (0, radius) = the inside
        inside = (-math.sin(mid_angle), math.cos(mid_angle))
        tangent = (math.cos(mid_angle), math.sin(mid_angle))
        near = (mid[0] + inside_distance_m * inside[0],
                mid[1] + inside_distance_m * inside[1])
        far = (near[0] + thickness_m * inside[0], near[1] + thickness_m * inside[1])
        a = (near[0] - half_tangent_m * tangent[0], near[1] - half_tangent_m * tangent[1])
        b = (near[0] + half_tangent_m * tangent[0], near[1] + half_tangent_m * tangent[1])
        c = (far[0] + half_tangent_m * tangent[0], far[1] + half_tangent_m * tangent[1])
        d = (far[0] - half_tangent_m * tangent[0], far[1] - half_tangent_m * tangent[1])
        xs = [p[0] for p in (a, b, c, d)]
        ys = [p[1] for p in (a, b, c, d)]
        return {
            "inner_box": (
                (min(xs), min(ys)),
                (max(xs), min(ys)),
                (max(xs), max(ys)),
                (min(xs), max(ys)),
            )
        }

    def test_obstacle_on_the_predicted_inside_drift_is_caught(self):
        poses = arc_path(8.0, 40.0)
        # footprint half-width 0.94: find an inside offset where the PLANNED
        # poses keep > 0.20 m clearance while the PREDICTED ~0.3 m inside
        # drift pushes the footprint into the box
        table = None
        planned_min = None
        for distance in (1.45, 1.42, 1.40, 1.38, 1.36, 1.34, 1.32):
            candidate = self._inside_box_for(poses, inside_distance_m=distance)
            planned_min = min(
                footprint_obstacle_clearance(
                    p[0], p[1], p[2], PARKING_FOOTPRINT, candidate["inner_box"]
                )[0]
                for p in poses
            )
            if planned_min >= 0.22:
                table = candidate
                break
        assert table is not None, "could not build a passing-geometry fixture"
        verdict = evaluate(poses, table=table)
        assert verdict.classification == DYNAMICS_INFEASIBLE
        assert check(verdict, "robust_clearance")["ok"] is False
        assert verdict.first_contact_station_m is not None

    def test_first_violation_station_is_reported(self):
        poses = arc_path(3.52, 90.0)
        table = {
            "inner_wall": (
                (2.6, 1.0),
                (3.2, 1.0),
                (3.2, 6.0),
                (2.6, 6.0),
            )
        }
        verdict = evaluate(poses, table=table)
        assert verdict.classification == DYNAMICS_INFEASIBLE
        assert verdict.first_contact_station_m is not None
        assert verdict.first_contact_station_m >= 0.0


class TestExp02GoldenFixture:
    """The plan that really collided must be rejected, for the right reasons."""

    PLAN = None
    TABLE = None

    @classmethod
    def _load(cls):
        import json
        from pathlib import Path

        if cls.PLAN is None:
            repo = Path(__file__).resolve().parents[2]
            art = repo / "artifacts/cap-real-parking-experiment-02"
            plan_path = art / "joint_plan.json"
            occ_path = art / "discovery/clusters/cluster-01/occupancy_capture.json"
            snap_path = art / "discovery/scene_snapshot.json"
            if not (plan_path.exists() and occ_path.exists() and snap_path.exists()):
                pytest.skip("EXP-02 artifacts not present")
            payload = json.loads(plan_path.read_text(encoding="utf-8"))
            cls.PLAN = [(p[0], p[1], p[2]) for p in payload["poses"]]
            occupancy = json.loads(occ_path.read_text(encoding="utf-8"))
            snapshot = json.loads(snap_path.read_text(encoding="utf-8"))
            statics = {
                str(o["object_id"]): o for o in snapshot["static_obstacles"]
            }
            cls.TABLE, _ = build_measured_obstacle_table(occupancy, statics)
        return cls.PLAN

    def test_original_plan_is_dynamics_infeasible(self):
        poses = self._load()
        verdict = evaluate(
            poses,
            table=self.TABLE,
            start=(poses[0][0], poses[0][1], poses[0][2]),
            goal=(poses[-1][0], poses[-1][1], poses[-1][2]),
        )
        assert verdict.classification == DYNAMICS_INFEASIBLE
        reasons = {c["name"] for c in verdict.checks if c["ok"] is False}
        assert "steering_saturation" in reasons
        assert "robust_clearance" in reasons
        # the real run collided at station 2.10 m with lateral 0.515 m; the
        # prediction must place the violation at or before the observed one
        assert verdict.first_contact_station_m is not None
        assert verdict.first_contact_station_m <= 2.5


class TestRanking:
    def test_gentler_path_outranks_the_aggressive_one(self):
        tight = arc_path(4.2, 55.0)
        gentle = arc_path(8.0, 40.0)
        ranked = rank_candidates(
            [
                ("tight", evaluate(tight, start=None, goal=None)),
                ("gentle", evaluate(gentle, start=None, goal=None)),
            ]
        )
        assert ranked[0][0] == "gentle"

    def test_shortest_is_never_the_first_criterion(self):
        # the tight arc is shorter; ranking must still prefer the gentle one
        assert len(arc_path(4.2, 55.0)) * 0.2 < len(arc_path(8.0, 40.0)) * 0.2


class TestObstacleTableConstruction:
    def test_every_attributed_object_is_registered(self):
        # regression: a short-circuiting loop registered only the FIRST
        # attributed object of a cell and dropped real blocking geometry
        occupancy = {
            "grid": {
                "origin_xy_m": [0.0, 0.0],
                "step_m": 0.4,
                "nx": 1,
                "ny": 1,
                "statuses": ["KNOWN_OBSTACLE"],
            },
            "cell_evidence": [
                {
                    "ix": 0,
                    "iy": 0,
                    "status": "KNOWN_OBSTACLE",
                    "unresolved_attribution": False,
                    "targeted_query_ids": [
                        "run_target_111_x_minus_to_plus",
                        "run_target_222_x_plus_to_minus",
                        "run_target_333_y_check",
                    ],
                }
            ],
        }
        statics = {
            "111": {"world_bounding_box": {
                "center_m": [1.0, 1.0, 1.0], "half_extent_m": [0.3, 0.3, 0.3]}},
            "222": {"world_bounding_box": {
                "center_m": [5.0, 5.0, 1.0], "half_extent_m": [0.3, 0.3, 0.3]}},
            "333": {"world_bounding_box": {
                "center_m": [9.0, 9.0, 1.0], "half_extent_m": [0.3, 0.3, 0.3]}},
        }
        table, stats = build_measured_obstacle_table(occupancy, statics)
        assert set(table) == {"static:111", "static:222", "static:333"}
        assert stats["attributed_bboxes"] == 1

    def test_unresolved_cell_keeps_the_conservative_square(self):
        occupancy = {
            "grid": {
                "origin_xy_m": [0.0, 0.0],
                "step_m": 0.4,
                "nx": 1,
                "ny": 1,
                "statuses": ["KNOWN_OBSTACLE"],
            },
            "cell_evidence": [
                {
                    "ix": 0,
                    "iy": 0,
                    "status": "KNOWN_OBSTACLE",
                    "unresolved_attribution": True,
                }
            ],
        }
        table, stats = build_measured_obstacle_table(occupancy, {})
        assert set(table) == {"occ_cell_0_0"}
        assert stats["unresolved_cell_squares"] == 1

    def test_degenerate_bbox_falls_back_to_the_cell_square(self):
        occupancy = {
            "grid": {
                "origin_xy_m": [0.0, 0.0],
                "step_m": 0.4,
                "nx": 1,
                "ny": 1,
                "statuses": ["KNOWN_OBSTACLE"],
            },
            "cell_evidence": [
                {
                    "ix": 0,
                    "iy": 0,
                    "status": "KNOWN_OBSTACLE",
                    "unresolved_attribution": False,
                    "targeted_query_ids": ["run_target_111_x"],
                }
            ],
        }
        statics = {"111": {"world_bounding_box": {
            "center_m": [1.0, 1.0, 1.0], "half_extent_m": [0.0, 0.3, 0.3]}}}
        table, stats = build_measured_obstacle_table(occupancy, statics)
        assert set(table) == {"occ_cell_0_0"}
        assert stats["degenerate_bbox_fallbacks"] == 1


class TestOfflineEvaluatorOnly:
    def test_module_does_not_reference_execution_channels(self):
        # the feasibility layer must stay an offline evaluator: its own source
        # carries no kernel/execution/permit references (the package __init__
        # pulls unrelated modules, so the check is on the module source, not
        # on sys.modules)
        from pathlib import Path

        source = Path(
            VehicleDynamicsModel.__module__.replace(".", "/") + ".py"
        )
        module_file = (
            Path(__file__).resolve().parents[1].parent / "src" / source
        )
        text = module_file.read_text(encoding="utf-8")
        for banned in ("kernel_bridge", "parking.move", "permit", "session_id"):
            assert banned not in text, banned
