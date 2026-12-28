"""CAP-REAL-PARKING-EXPERIMENT-04-WP2 integration tests.

Covers the task F validation list against the REAL production entries:
- the runtime gate function ``verify_dynamic_plan_dynamics`` (navigate
  gates 1/3a/3b all call it);
- the production planner ``plan_dynamic_joint_connector`` over the REAL
  EXP-02 evidence artifacts;
- the production search ``run_search`` with the unified reference frame;
- the blueprint registry (``resolve_vehicle_dynamics_model``) and the
  reference-point conversions.

No test relaxes a safety threshold; every rejection path fails closed.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from vln.carla.approach_feasibility import ApproachEndpoint
from vln.carla.dynamics_feasibility import (
    DYNAMICS_FEASIBLE,
    DYNAMICS_INFEASIBLE,
    VehicleDynamicsModel,
    evaluate_dynamics_feasibility,
    origin_pose_to_bbox_center_pose,
    origin_pose_to_rear_pose,
    rank_candidates,
    rear_pose_to_origin_pose,
    resolve_vehicle_dynamics_model,
    vehicle_model_identity_digest,
    verify_dynamic_plan_dynamics,
)
from vln.carla.dynamic_connector_planning import (
    DYNAMIC_JOINT_SEARCH_CONFIG,
    OUT_OF_DOMAIN,
    plan_dynamic_joint_connector,
    write_dynamic_joint_plan,
)
from vln.carla.north_strip_w6_reassessment import (
    Boundary,
    Obstacle,
    W6Inputs,
    footprint_obstacle_clearance,
)
from vln.carla.north_w6_connector_search import (
    CellGrid,
    SearchInputs,
    run_search,
    sample_primitives,
)
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.parking.alignment import AlignmentTolerances
from vln.carla.north_strip_approach_feasibility import ApproachStart
from vln.carla.target_slot_geometry import ObservedEnvelope

REPO = Path(__file__).resolve().parents[2]
EXP02 = REPO / "artifacts/cap-real-parking-experiment-02"

FAR_TABLE = {
    "far_reference": (
        (500.0, 500.0),
        (501.0, 500.0),
        (501.0, 501.0),
        (500.0, 501.0),
    )
}


def _verify(payload, *, expected_blueprint=None):
    return verify_dynamic_plan_dynamics(
        payload,
        expected_blueprint_id=expected_blueprint,
        footprint=PARKING_FOOTPRINT,
        clearance_fn=footprint_obstacle_clearance,
    )


def _exp02_plan():
    path = EXP02 / "joint_plan.json"
    if not path.exists():
        pytest.skip("EXP-02 artifacts not present")
    return json.loads(path.read_text(encoding="utf-8"))


def _exp02_evidence():
    record_path = EXP02 / "bridge_record.json"
    occ_path = EXP02 / "discovery/clusters/cluster-01/occupancy_capture.json"
    snap_path = EXP02 / "discovery/scene_snapshot.json"
    for p in (record_path, occ_path, snap_path):
        if not p.exists():
            pytest.skip("EXP-02 artifacts not present")
    from datetime import datetime

    record = json.loads(record_path.read_text(encoding="utf-8"))
    occ = json.loads(occ_path.read_text(encoding="utf-8"))
    snap = json.loads(snap_path.read_text(encoding="utf-8"))
    statics = {str(o["object_id"]): o for o in snap["static_obstacles"]}
    capture = datetime.fromisoformat(
        record["evidence"]["occupancy_captured_at_utc"]
    )
    return record, occ, statics, capture


# ---------------------------------------------------------------------------
# F.1 - the original EXP-02 connector must be rejected
# ---------------------------------------------------------------------------

class TestExp02ConnectorRejection:
    def test_original_plan_has_no_dynamics_evidence_and_is_rejected(self):
        check = _verify(_exp02_plan())
        assert check["ok"] is False
        assert any("no dynamics evidence" in r for r in check["reasons"])

    def test_self_declared_feasible_block_still_rejected_by_recompute(self):
        payload = _exp02_plan()
        model = resolve_vehicle_dynamics_model("vehicle.dodge.charger")
        payload["dynamics"] = {
            "schema": "vln.carla.dynamic_plan_dynamics.v1",
            "blueprint_id": "vehicle.dodge.charger",
            "model_identity_digest": vehicle_model_identity_digest(model),
            "eval_speed_mps": 0.45,
            "classification": DYNAMICS_FEASIBLE,
            "verdict": {"robust_clearance_m": 0.5},
        }
        check = _verify(payload)
        assert check["ok"] is False
        assert check["recomputed_classification"] == DYNAMICS_INFEASIBLE
        assert any("steering_saturation" in r for r in check["reasons"])
        assert any("robust_clearance" in r for r in check["reasons"])

    def test_production_builder_over_exp02_evidence_rejects_all_candidates(
        self,
    ):
        record, occ, statics, capture = _exp02_evidence()
        result = plan_dynamic_joint_connector(
            discovery_record=record,
            origin_start_pose=(-9.3, -18.5, -1.5707963267948966),
            side_constraint="RIGHT",
            occupancy_payload=occ,
            static_obstacles=statics,
            vehicle_blueprint_id="vehicle.dodge.charger",
            now_utc=capture,
        )
        # EXP-04-WP3-A: with the actor-origin reference frame the r=3.52
        # family saturates the corrected steering demand and is rejected AT
        # THE SEARCH LAYER (before dynamics evaluation) - the same arcs the
        # legacy frame let through at 40.44 deg now measure >40.5 deg
        assert result.status == "NO_GEOMETRIC_CANDIDATE"
        assert result.selected is None
        assert result.plan_payload is None
        assert result.candidates == ()
        assert any(
            key.startswith("steering_limit_exceeded")
            for key in result.evaluation_rejections
        ), "evaluation rejections must record the corrected steering gate"
        assert any(
            "no geometrically feasible" in note for note in result.notes
        )
        with pytest.raises(ValueError, match="no plan payload"):
            write_dynamic_joint_plan(result, "/tmp/should_not_be_written.json")


# ---------------------------------------------------------------------------
# F.2 - reference-point conversions are independently verifiable
# ---------------------------------------------------------------------------

class TestReferenceConversions:
    def test_rear_to_origin_relation_is_geometrically_exact(self):
        rear = (-9.3, -18.5, math.radians(-90.0))
        d = 1.548
        origin = rear_pose_to_origin_pose(rear, origin_offset_m=d)
        # the origin rides d metres AHEAD along the heading
        assert origin[0] == pytest.approx(rear[0] + d * math.cos(rear[2]))
        assert origin[1] == pytest.approx(rear[1] + d * math.sin(rear[2]))
        assert origin[2] == rear[2]
        # round trip
        back = origin_pose_to_rear_pose(origin, origin_offset_m=d)
        assert back[0] == pytest.approx(rear[0], abs=1e-12)
        assert back[1] == pytest.approx(rear[1], abs=1e-12)

    def test_conversion_distance_is_the_calibrated_offset(self):
        rear = (1.0, 2.0, 0.7)
        origin = rear_pose_to_origin_pose(rear, origin_offset_m=1.548)
        assert math.hypot(origin[0] - rear[0], origin[1] - rear[1]) == pytest.approx(
            1.548
        )

    def test_bbox_center_fails_closed_when_unknown(self):
        with pytest.raises(ValueError, match="UNKNOWN"):
            origin_pose_to_bbox_center_pose(
                (0.0, 0.0, 0.0), bbox_center_offset_m=None
            )

    def test_negative_offset_is_rejected(self):
        with pytest.raises(ValueError):
            rear_pose_to_origin_pose((0, 0, 0), origin_offset_m=-1.0)


# ---------------------------------------------------------------------------
# F.3 (EXP-04-WP3-A) - the search audited footprint rides the path pose
# ---------------------------------------------------------------------------

class TestSearchGeometryPlacement:
    """EXP-04-WP3-A rewrite: the audited footprint rides the path pose.

    The production controller drives the ACTOR ORIGIN onto the planned
    poses, so the nominal execution position of the vehicle geometry IS the
    path pose. The former WP2 "+1.548 m ahead" audit placement is removed;
    the declared offset now enters the STEERING-DEMAND gate through the
    origin->rear curvature transformation.
    """

    def _exp02_placement_inputs(self, occ, *, offset):
        grid = occ["grid"]
        origin = grid["origin_xy_m"]
        cells = CellGrid(
            origin_x=float(origin[0]),
            origin_y=float(origin[1]),
            step_m=float(grid["step_m"]),
            nx=int(grid["nx"]),
            ny=int(grid["ny"]),
            statuses=tuple(str(s) for s in grid["statuses"]),
        )
        x0, x1, y0, y1 = cells.coverage_bounds
        w6 = W6Inputs(
            evidence_dir=None,
            start=ApproachStart(
                start_id="t",
                x=-9.3, y=-18.5, yaw_rad=math.radians(-90),
                source="t",
            ),
            endpoints=(
                ApproachEndpoint(
                    endpoint_id="t",
                    x=-3.282828, y=-21.6, yaw_rad=0.0,
                    standoff_m=0.6, lateral_m=0.0, source="t",
                ),
            ),
            known_obstacles=(
                Obstacle(
                    object_id="far_reference",
                    name="far",
                    x_span_m=(500.0, 501.0),
                    y_span_m=(500.0, 501.0),
                    z_span_m=(0.0, 4.0),
                    status="KNOWN_OBSTACLE",
                    source_path="test",
                    source_pointer="test",
                    ray_confirmed=True,
                ),
            ),
            unknown_obstacles=(),
            envelope=ObservedEnvelope(x0, x1, y0, y1),
            target_center_xy=(-3.282828, -21.6),
            target_heading_rad=0.0,
            edge_y_m=0.0,
            swept_band_y_m=None,
            swept_band_x_m=None,
            west_wall=Boundary(
                boundary_id="w", source="t",
                start=(-20.0, y0), end=(-20.0, y1),
                required_clearance_m=0.2, is_collision_boundary=True,
            ),
            south_line=Boundary(
                boundary_id="s", source="t",
                start=(x0, y0), end=(x1, y0),
                required_clearance_m=0.0, is_collision_boundary=False,
            ),
            east_visual_boundary=Boundary(
                boundary_id="e", source="t",
                start=(x1, y0), end=(x1, y1),
                required_clearance_m=0.0, is_collision_boundary=False,
            ),
            wheel_stop_polygon=(
                (0.0, 15.0), (1.0, 15.0), (1.0, 16.0), (0.0, 16.0),
            ),
            footprint=PARKING_FOOTPRINT,
            tolerances=AlignmentTolerances(),
            wheelbase_m=3.0,
            max_steer_rad=math.radians(45.0),
            stripped_north_segment_note="t",
            vehicle_origin_offset_m=offset,
        )
        return SearchInputs(
            w6=w6, cells=cells, corridor_geometry={}, source_hashes={}
        )

    def test_footprint_audit_stays_at_the_path_pose_under_any_offset(self):
        record, occ, statics, _capture = _exp02_evidence()
        legacy = _evaluate_first(self._exp02_placement_inputs(occ, offset=None))
        corrected = _evaluate_first(self._exp02_placement_inputs(occ, offset=1.548))
        assert legacy is not None and corrected is not None
        # the WP2 vehicle_geometry fields are gone: the audit records the
        # path pose itself under every frame
        for evaluation in (legacy, corrected):
            if evaluation.worst_known_pose is not None:
                worst = evaluation.worst_known_pose
                assert "vehicle_geometry_x_m" not in worst
                assert "vehicle_geometry_y_m" not in worst
                assert set(worst) >= {
                    "pose_index", "station_m", "x_m", "y_m", "yaw_deg",
                    "obstacle_id", "clearance_m",
                }

    def test_offset_applies_to_the_steering_gate_not_the_geometry(self):
        record, occ, statics, _capture = _exp02_evidence()
        # legacy demand: the r=3.52 family passes the 40.5 deg gate - this is
        # exactly how the EXP-02 saturation arc slipped through the search
        legacy_result = run_search(
            self._exp02_placement_inputs(occ, offset=None),
            DYNAMIC_JOINT_SEARCH_CONFIG,
        )
        legacy_feasible = [
            e for e in legacy_result.candidates
            if e.classification == "FEASIBLE_UNDER_KNOWN_GEOMETRY"
        ]
        assert legacy_feasible
        # feasible family demands sit just under the cap in the classic
        # (rear-referenced) formula - this is exactly the EXP-02 blind spot
        assert max(
            e.max_required_steer_deg for e in legacy_feasible
        ) == pytest.approx(40.44, abs=0.05)
        # corrected demand: the same family is steering-rejected because the
        # ORIGIN cannot follow r=3.52 within the commandable limit
        corrected_result = run_search(
            self._exp02_placement_inputs(occ, offset=1.548),
            DYNAMIC_JOINT_SEARCH_CONFIG,
        )
        corrected_feasible = [
            e for e in corrected_result.candidates
            if e.classification == "FEASIBLE_UNDER_KNOWN_GEOMETRY"
        ]
        assert not corrected_feasible
        rejected = [
            e for e in corrected_result.candidates
            if any(
                f.startswith("steering_limit_exceeded")
                for f in e.hard_failures
            )
        ]
        assert rejected
        assert all(e.max_required_steer_deg > 40.5 for e in rejected)


def _evaluate_first(inputs):
    """Run the production search and return the first candidate evaluation
    that produced a worst_known_pose record (any classification)."""

    result = run_search(inputs, DYNAMIC_JOINT_SEARCH_CONFIG)
    for evaluation in result.candidates:
        if evaluation.worst_known_pose is not None:
            return evaluation
    return None


# ---------------------------------------------------------------------------
# F.4/F.5/F.6 - saturation, predictions and robust clearance in production
# ---------------------------------------------------------------------------

class TestProductionEvaluationContent:
    def test_exp02_poses_carry_predictions_and_violations(self):
        # the EXP-02 connector poses (rear-referenced arcs that the
        # controller drives the ORIGIN onto) evaluated by the production
        # dynamics evaluator: saturation + robust-clearance violations with
        # the closed-loop predictions attached (the WP3-A search layer now
        # rejects the same arcs earlier, so this test runs the evaluator
        # directly over the recorded plan)
        payload = _exp02_plan()
        poses = [tuple(p) for p in payload["poses"]]
        verdict = evaluate_dynamics_feasibility(
            path_poses=poses,
            model=resolve_vehicle_dynamics_model("vehicle.dodge.charger"),
            obstacle_polygons=_rebuild_exp02_obstacles(payload),
            footprint=PARKING_FOOTPRINT,
            clearance_fn=footprint_obstacle_clearance,
            speed_mps=0.45,
        )
        metadata = verdict.to_metadata()
        assert verdict.classification == DYNAMICS_INFEASIBLE
        # closed-loop predictions reached the production evaluation
        assert len(metadata["predictions"]) == 2
        assert all(p["max_abs_lateral_m"] > 0.3 for p in metadata["predictions"])
        # first-contact station matches the EXP-03 recomputation
        assert metadata["robust_clearance_m"] == pytest.approx(0.0)
        assert metadata["first_contact_station_m"] == pytest.approx(0.512, abs=0.02)


def _rebuild_exp02_obstacles(payload):
    table = payload["known_obstacle_table"]["obstacles"]
    polygons = {}
    for entry in table:
        x0, x1 = entry["x_span_m"]
        y0, y1 = entry["y_span_m"]
        polygons[entry["object_id"]] = (
            (x0, y0), (x1, y0), (x1, y1), (x0, y1),
        )
    return polygons


# ---------------------------------------------------------------------------
# F.7/F.8 - unknown vehicles and cross-vehicle parameter isolation
# ---------------------------------------------------------------------------

class TestBlueprintBinding:
    def test_only_the_calibrated_blueprint_resolves(self):
        assert resolve_vehicle_dynamics_model("vehicle.dodge.charger") is not None
        for unknown in ("vehicle.tesla.model3", "vehicle.audi.a2", "some.other.car"):
            assert resolve_vehicle_dynamics_model(unknown) is None

    def test_unknown_blueprint_is_out_of_domain_never_charger_fallback(self):
        record, occ, statics, capture = _exp02_evidence()
        result = plan_dynamic_joint_connector(
            discovery_record=record,
            origin_start_pose=(-9.3, -18.5, -1.5707963267948966),
            side_constraint="RIGHT",
            occupancy_payload=occ,
            static_obstacles=statics,
            vehicle_blueprint_id="vehicle.tesla.model3",
            now_utc=capture,
        )
        assert result.status == OUT_OF_DOMAIN
        assert result.model is None
        assert result.candidates == ()
        assert result.plan_payload is None
        assert any("OUT_OF_DOMAIN" in note for note in result.notes)

    def test_plan_for_another_vehicle_is_rejected_at_admission(self):
        payload = _exp02_plan()
        payload["dynamics"] = {
            "schema": "vln.carla.dynamic_plan_dynamics.v1",
            "blueprint_id": "vehicle.tesla.model3",
            "model_identity_digest": "0" * 64,
            "eval_speed_mps": 0.45,
            "classification": DYNAMICS_FEASIBLE,
        }
        check = _verify(
            payload, expected_blueprint="vehicle.tesla.model3"
        )
        assert check["ok"] is False
        assert any("no calibrated dynamics model" in r for r in check["reasons"])

    def test_live_blueprint_mismatch_is_rejected(self):
        payload = _exp02_plan()
        payload["dynamics"] = {
            "schema": "vln.carla.dynamic_plan_dynamics.v1",
            "blueprint_id": "vehicle.dodge.charger",
            "model_identity_digest": "0" * 64,
            "eval_speed_mps": 0.45,
            "classification": DYNAMICS_FEASIBLE,
        }
        check = _verify(
            payload, expected_blueprint="vehicle.tesla.model3"
        )
        assert check["ok"] is False
        assert any(
            "execution vehicle is 'vehicle.tesla.model3'" in r
            for r in check["reasons"]
        )


# ---------------------------------------------------------------------------
# F.9 - parameter identity mismatch
# ---------------------------------------------------------------------------

class TestModelIdentity:
    def test_digest_mismatch_rejects_the_plan(self):
        payload = _exp02_plan()
        payload["known_obstacle_table"] = {
            "obstacles": [
                {
                    "object_id": "far",
                    "x_span_m": [500.0, 501.0],
                    "y_span_m": [500.0, 501.0],
                }
            ]
        }
        payload["dynamics"] = {
            "schema": "vln.carla.dynamic_plan_dynamics.v1",
            "blueprint_id": "vehicle.dodge.charger",
            "model_identity_digest": "f" * 64,
            "eval_speed_mps": 0.45,
            "classification": DYNAMICS_FEASIBLE,
            "verdict": {"robust_clearance_m": 0.5},
        }
        check = _verify(payload)
        assert check["ok"] is False
        assert any("model identity mismatch" in r for r in check["reasons"])

    def test_valid_fixture_plan_round_trips_the_digest(self):
        # the wp_rca02a fixture generator path: straight plan + real evidence
        from tests.vln.test_wp_rca02a_dynamic_joint_only import (  # noqa: PLC0415
            _write_plan,
            _write_binding,
        )
        import tempfile

        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            plan_path = _write_plan(tmp_path)
            payload = json.loads(plan_path.read_text(encoding="utf-8"))
            check = _verify(payload)
            assert check["ok"] is True, check["reasons"]
            assert check["recomputed_classification"] == DYNAMICS_FEASIBLE


# ---------------------------------------------------------------------------
# F.10 - evaluator exceptions fail closed
# ---------------------------------------------------------------------------

class TestFailClosedOnEvaluatorError:
    def test_verify_reports_evaluation_error_and_never_promotes(self, monkeypatch):
        import vln.carla.dynamics_feasibility as dynamics_module

        def boom(**kwargs):
            raise RuntimeError("synthetic evaluator failure")

        monkeypatch.setattr(
            dynamics_module, "evaluate_dynamics_feasibility", boom
        )
        payload = _exp02_plan()
        payload["known_obstacle_table"] = {
            "obstacles": [
                {
                    "object_id": "far",
                    "x_span_m": [500.0, 501.0],
                    "y_span_m": [500.0, 501.0],
                }
            ]
        }
        payload["dynamics"] = {
            "schema": "vln.carla.dynamic_plan_dynamics.v1",
            "blueprint_id": "vehicle.dodge.charger",
            "model_identity_digest": vehicle_model_identity_digest(
                resolve_vehicle_dynamics_model("vehicle.dodge.charger")
            ),
            "eval_speed_mps": 0.45,
            "classification": DYNAMICS_FEASIBLE,
        }
        check = _verify(payload)
        assert check["ok"] is False
        assert any("evaluation_error" in r for r in check["reasons"])


# ---------------------------------------------------------------------------
# F.11 - existing gates stay effective (occupancy/geometry/identity)
# ---------------------------------------------------------------------------

class TestExistingGatesPreserved:
    def test_w6inputs_offset_defaults_to_legacy_none(self):
        record, occ, statics, capture = _exp02_evidence()
        grid = occ["grid"]
        origin = grid["origin_xy_m"]
        cells = CellGrid(
            origin_x=float(origin[0]),
            origin_y=float(origin[1]),
            step_m=float(grid["step_m"]),
            nx=int(grid["nx"]),
            ny=int(grid["ny"]),
            statuses=tuple(str(s) for s in grid["statuses"]),
        )
        from vln.carla.approach_feasibility import ApproachEndpoint

        w6 = W6Inputs(
            evidence_dir=None,
            start=ApproachStart(
                start_id="t", x=0.0, y=0.0, yaw_rad=0.0, source="t"
            ),
            endpoints=(
                ApproachEndpoint(
                    endpoint_id="t", x=8.0, y=0.0, yaw_rad=0.0,
                    standoff_m=0.6, lateral_m=0.0, source="t",
                ),
            ),
            known_obstacles=(),
            unknown_obstacles=(),
            envelope=ObservedEnvelope(-20.0, 20.0, -20.0, 20.0),
            target_center_xy=(8.0, 0.0),
            target_heading_rad=0.0,
            edge_y_m=0.0,
            swept_band_y_m=None,
            swept_band_x_m=None,
            west_wall=Boundary(
                boundary_id="w", source="t",
                start=(-15.0, -20.0), end=(-15.0, 20.0),
                required_clearance_m=0.2, is_collision_boundary=True,
            ),
            south_line=Boundary(
                boundary_id="s", source="t",
                start=(-20.0, -19.0), end=(20.0, -19.0),
                required_clearance_m=0.0, is_collision_boundary=False,
            ),
            east_visual_boundary=Boundary(
                boundary_id="e", source="t",
                start=(19.0, -20.0), end=(19.0, 20.0),
                required_clearance_m=0.0, is_collision_boundary=False,
            ),
            wheel_stop_polygon=(
                (0.0, 15.0), (1.0, 15.0), (1.0, 16.0), (0.0, 16.0),
            ),
            footprint=PARKING_FOOTPRINT,
            tolerances=AlignmentTolerances(),
            wheelbase_m=3.0,
            max_steer_rad=math.radians(45.0),
            stripped_north_segment_note="legacy",
        )
        # legacy construction (no offset): the field defaults to None and
        # the metadata keeps the legacy placement contract
        assert w6.vehicle_origin_offset_m is None
        assert w6.to_metadata()["vehicle_origin_offset_m"] is None
        with pytest.raises(ValueError):
            W6Inputs(
                evidence_dir=None,
                start=w6.start,
                endpoints=w6.endpoints,
                known_obstacles=(),
                unknown_obstacles=(),
                envelope=w6.envelope,
                target_center_xy=w6.target_center_xy,
                target_heading_rad=0.0,
                edge_y_m=0.0,
                swept_band_y_m=None,
                swept_band_x_m=None,
                west_wall=w6.west_wall,
                south_line=w6.south_line,
                east_visual_boundary=w6.east_visual_boundary,
                wheel_stop_polygon=w6.wheel_stop_polygon,
                footprint=PARKING_FOOTPRINT,
                tolerances=AlignmentTolerances(),
                wheelbase_m=3.0,
                max_steer_rad=math.radians(45.0),
                stripped_north_segment_note="bad",
                vehicle_origin_offset_m=-0.1,
            )

    def test_dynamics_block_cannot_skip_the_evidence_requirements(self):
        # a dynamics block with a missing obstacle table cannot verify:
        # "missing obstacle evidence" is fail-closed, never assumed clear
        payload = _exp02_plan()
        payload.pop("known_obstacle_table", None)
        payload["dynamics"] = {
            "schema": "vln.carla.dynamic_plan_dynamics.v1",
            "blueprint_id": "vehicle.dodge.charger",
            "model_identity_digest": "0" * 64,
            "eval_speed_mps": 0.45,
            "classification": DYNAMICS_FEASIBLE,
        }
        check = _verify(payload)
        assert check["ok"] is False
        assert any("obstacle table" in r for r in check["reasons"])


# ---------------------------------------------------------------------------
# F.12 + selection capability - dynamics-aware candidate selection
# ---------------------------------------------------------------------------

class TestDynamicsAwareSelection:
    def test_gentler_candidate_wins_when_both_are_feasible(self):
        # two synthetic origin paths the vehicle CAN track; the production
        # rank must prefer the gentler one (robust clearance sufficiency,
        # then lower curvature - never path length)
        def arc(radius, span_deg, n=40):
            return tuple(
                (
                    radius * math.sin(math.radians(span_deg) * i / n),
                    radius * (1 - math.cos(math.radians(span_deg) * i / n)),
                    math.radians(span_deg) * i / n,
                )
                for i in range(n + 1)
            )

        gentle = arc(8.0, 40.0)
        tighter = arc(5.0, 60.0)
        verdicts = []
        for name, poses in (("tighter", tighter), ("gentle", gentle)):
            verdicts.append(
                (
                    name,
                    evaluate_dynamics_feasibility(
                        path_poses=poses,
                        model=resolve_vehicle_dynamics_model(
                            "vehicle.dodge.charger"
                        ),
                        obstacle_polygons=FAR_TABLE,
                        footprint=PARKING_FOOTPRINT,
                        clearance_fn=footprint_obstacle_clearance,
                        speed_mps=0.45,
                    ),
                )
            )
        ranked = rank_candidates(verdicts)
        assert ranked[0][0] == "gentle"
