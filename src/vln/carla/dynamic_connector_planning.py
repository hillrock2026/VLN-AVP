"""Production dynamics-aware dynamic Joint-Only connector planning.

CAP-REAL-PARKING-EXPERIMENT-04-WP2. This module is the PRODUCTION candidate
generation entry for dynamic discovered parking targets: it bridges the
discovery record over fresh occupancy evidence, runs the production
connector search with the unified actor-origin reference frame (the
vehicle geometry footprint is audited at the path pose, where the
controller really drives it), evaluates every geometrically feasible
candidate with :func:`evaluate_dynamics_feasibility`, rejects
INFEASIBLE / UNKNOWN / OUT_OF_DOMAIN / EVALUATION_ERROR candidates,
ranks the remainder and assembles the joint plan payload WITH the dynamics
evidence bound to the calibrated vehicle blueprint.

The runtime side (:func:`vln.carla.dynamics_feasibility.
verify_dynamic_plan_dynamics`) re-verifies the same evidence at the
navigation gates before any motion authorization - a plan file is never
trusted just because the planner once said FEASIBLE.

Reference frames (EXP-04-WP3-A):
    * the planned path poses are ACTOR-ORIGIN reference: the production
      motion loop reads the live ego (actor-origin) state and drives it
      onto the planned poses, so the nominal execution position of the
      vehicle geometry IS the path pose;
    * all footprint/clearance audits therefore place the production
      origin-symmetric footprint AT the path pose (the nominal execution
      position - the tracking error around it is covered by the dynamics
      evaluator's robust-clearance gate);
    * the calibrated origin->rear offset (1.548 m on the Dodge Charger,
      EXP-02) enters the STEERING-DEMAND gate through the rigid-body
      curvature transformation k_rear = k_origin / sqrt(1-(d*k_origin)^2);
      the classic atan(L*k) demand understates an origin-referenced arc
      and is what let the EXP-02 saturation arc through;
    * the plan ``start_pose`` is the actor-origin spawn pose - the
      live-start contract of the joint executor compares the live actor
      origin against it (unchanged).

This module performs no motion, no Kernel interaction and no threshold
changes: every gate it applies is at least as strict as the pre-EXP-04
chain, and the dynamics layer only ever rejects.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from datetime import datetime
from typing import Any, Mapping, Optional, Sequence

from vln.carla.steering_calibration import (  # noqa: E402
    CALIBRATION_MIN_HIGH_COMMAND_SAMPLES,
)
from vln.carla.dynamics_feasibility import (
    DYNAMICS_EVIDENCE_INSUFFICIENT,
    DYNAMICS_FEASIBLE,
    DYNAMICS_INFEASIBLE,
    DYNAMICS_UNKNOWN,
    DynamicsFeasibilityVerdict,
    VehicleDynamicsModel,
    build_measured_obstacle_table,
    evaluate_dynamics_feasibility,
    rank_candidates,
    resolve_vehicle_dynamics_model,
    vehicle_model_identity_digest,
)
from vln.carla.dynamic_target_bridge import (
    BridgeRejected,
    bridge_discovery_target,
)
from vln.carla.joint_execution import terminal_kind_from_path
from vln.carla.north_strip_approach_feasibility import ApproachStart
from vln.carla.north_strip_w6_reassessment import (
    Boundary,
    Obstacle,
    W6Inputs,
    footprint_obstacle_clearance,
)
from vln.carla.north_w6_connector_search import (
    CellGrid,
    SearchConfig,
    SearchInputs,
    run_search,
    sample_primitives,
)
from vln.carla.parking_entities import EgoPose2D
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.route_control import MAX_STEER_EFF, WHEELBASE
from vln.carla.target_slot_geometry import ObservedEnvelope
from vln.parking.alignment import AlignmentTolerances

__all__ = [
    "PLANNED",
    "NO_FEASIBLE_CANDIDATE",
    "NO_GEOMETRIC_CANDIDATE",
    "BRIDGE_REJECTED",
    "OUT_OF_DOMAIN",
    "DynamicConnectorCandidate",
    "DynamicConnectorPlanningResult",
    "DYNAMIC_JOINT_SEARCH_CONFIG",
    "plan_dynamic_joint_connector",
    "write_dynamic_joint_plan",
]


PLANNED = "PLANNED"
NO_FEASIBLE_CANDIDATE = "NO_FEASIBLE_CANDIDATE"
NO_GEOMETRIC_CANDIDATE = "NO_GEOMETRIC_CANDIDATE"
BRIDGE_REJECTED = "BRIDGE_REJECTED"
OUT_OF_DOMAIN = "OUT_OF_DOMAIN"

#: The production connector search configuration. EXP-04-WP3-B expands the
#: candidate family space: radii at and above the corrected steering bound
#: (r >= 3.8385 m for the Charger's d=1.548 origin offset, the WP3-A
#: origin-tracking demand), the left-left S family (LALAL_LL splits), wider
#: left-right splits and non-zero leading straights. Sub-bound radii are
#: KEPT on purpose: their construction closes on legacy geometry and the
#: corrected steering gate rejects them - reviewable evidence of why the
#: EXP-02 family is no longer admissible. No clearance, boundary,
#: wheel-stop, UNKNOWN or dynamics threshold is relaxed by this expansion;
#: every gate is unchanged and only ADDITIONAL candidates are generated.
DYNAMIC_JOINT_SEARCH_CONFIG = SearchConfig(
    straight_family=True,
    s_family_angles_deg=(7.5, 10.0, 15.0, 20.0, 25.0, 30.0),
    s_family_radii_m=(3.85, 4.00, 4.50, 6.00),
    lal_radii_m=(3.10, 3.85, 4.00, 4.50),
    # both LAL tangent solutions: "long" is the outer-tangent construction
    # (leading line + large complementary arc) - the only single-arc family
    # that reaches a same-side re-entry target such as the west bays
    lal_turn_modes=("short", "long"),
    lal_lal_radii_m=(
        3.52, 3.60, 3.80, 3.85, 4.00, 4.25, 4.50, 5.00, 6.00,
    ),
    lal_lal_leading_straight_m=(0.0, 0.25, 0.5, 1.0, 1.5, 2.0),
    lal_lal_angle_sets_deg=(
        ("LALAL_LR", 100.0, -10.0),
        ("LALAL_LR", 105.0, -15.0),
        ("LALAL_LR", 110.0, -20.0),
        ("LALAL_LR", 115.0, -25.0),
        ("LALAL_LR", 95.0, -5.0),
        ("LALAL_LR", 120.0, -30.0),
        ("LALAL_LR", 135.0, -45.0),
        ("LALAL_LR", 150.0, -60.0),
        ("LALAL_LL", 75.0, 15.0),
        ("LALAL_LL", 60.0, 30.0),
        ("LALAL_LL", 45.0, 45.0),
        ("LALAL_LL", 30.0, 60.0),
        ("LALAL_RR", -135.0, -135.0),
        # EXP-04-WP3-B net -90 deg families: mirror the LR/LL splits so a
        # target on the other side of the lane (entry heading 180 deg from a
        # south-facing spawn) is reachable at all. Same radii gates, same
        # audit, same dynamics evaluator - pure family-space completion.
        ("LALAL_RL", -100.0, 10.0),
        ("LALAL_RL", -105.0, 15.0),
        ("LALAL_RL", -110.0, 20.0),
        ("LALAL_RL", -115.0, 25.0),
        ("LALAL_RL", -95.0, 5.0),
        ("LALAL_RL", -120.0, 30.0),
        ("LALAL_RL", -135.0, 45.0),
        ("LALAL_RL", -150.0, 60.0),
        ("LALAL_RR", -45.0, -45.0),
        ("LALAL_RR", -30.0, -60.0),
        ("LALAL_RR", -60.0, -30.0),
        # net-0 S splits for same-heading pairs: an already-aligned spawn can
        # still need a steering-exciting connector (the Entry stage demands
        # fresh closed-loop high-command steering evidence; a pure straight
        # approach exercises none and forces a forward calibration maneuver
        # that is geometrically impossible at a nose-in staging - EXP-05).
        ("LALAL_LR", 10.0, -10.0),
        ("LALAL_LR", 15.0, -15.0),
        ("LALAL_LR", 20.0, -20.0),
        ("LALAL_LR", 25.0, -25.0),
        ("LALAL_LR", 30.0, -30.0),
    ),
)


def _predicted_high_command_samples(
    primitives, model: VehicleDynamicsModel, speed_mps: float
) -> int:
    """Predicted closed-loop steering samples at |command| >= 0.6.

    The production Entry stage demands fresh closed-loop steering evidence
    (CALIBRATION_MIN_HIGH_COMMAND_SAMPLES samples at |command| >=
    CALIBRATION_MIN_HIGH_COMMAND). A connector whose execution cannot
    produce them forces the forward calibration maneuver, which is
    geometrically impossible at a nose-in staging (EXP-05 attempt 6) - so
    evidence sufficiency is an executability property of the candidate, not
    a preference.
    """

    from vln.carla.steering_calibration import (
        CALIBRATION_MIN_HIGH_COMMAND,
        CALIBRATION_STEP_SIM_SECONDS,
    )

    dt = model.control_interval_s
    count = 0
    for primitive in primitives:
        if primitive.kind != "ARC" or primitive.radius_m is None:
            continue
        demand = model.steer_demand_rad(1.0 / float(primitive.radius_m))
        command = float(model.steer_command_limit) * (
            math.tan(demand) / math.tan(model.commandable_steer_rad)
        )
        if command + 1e-9 >= CALIBRATION_MIN_HIGH_COMMAND:
            # Ramp allowance: the closed-loop command climbs into/out of the
            # 0.6 band over the arc boundaries and the first arc starts from
            # rest (low-speed samples are excluded). EXP-05 attempt 10
            # measured 43 high-command samples from a 2.09 m three-arc S the
            # naive length model predicted at 93; the per-arc 0.45 m
            # discount reproduces that observation conservatively.
            usable_arc_m = float(primitive.length_m) - 0.45
            if usable_arc_m > 0.0:
                count += int(usable_arc_m / (float(speed_mps) * dt))
    return count


@dataclass(frozen=True)
class DynamicConnectorCandidate:
    """One evaluated connector candidate: search + dynamics evidence."""

    endpoint_id: str
    staging_pose: tuple[float, float, float]
    poses: tuple[tuple[float, float, float], ...]
    search_classification: str
    search_evaluation: Mapping[str, Any]
    dynamics_verdict: Optional[DynamicsFeasibilityVerdict]
    evaluation_status: str
    evaluation_error: Optional[str] = None

    def to_metadata(self) -> dict:
        return {
            "endpoint_id": self.endpoint_id,
            "staging_pose": {
                "x": round(self.staging_pose[0], 6),
                "y": round(self.staging_pose[1], 6),
                "yaw_rad": round(self.staging_pose[2], 9),
            },
            "pose_count": len(self.poses),
            "search_classification": self.search_classification,
            "search": self.search_evaluation,
            "dynamics_status": self.evaluation_status,
            "dynamics_error": self.evaluation_error,
            "dynamics": (
                None
                if self.dynamics_verdict is None
                else self.dynamics_verdict.to_metadata()
            ),
        }


@dataclass(frozen=True)
class DynamicConnectorPlanningResult:
    status: str
    vehicle_blueprint_id: str
    model: Optional[VehicleDynamicsModel]
    bridge: Optional[Mapping[str, Any]] = None
    obstacle_table_stats: Optional[Mapping[str, Any]] = None
    candidates: tuple[DynamicConnectorCandidate, ...] = ()
    selected: Optional[DynamicConnectorCandidate] = None
    plan_payload: Optional[dict] = None
    search_rejections: Mapping[str, int] = field(default_factory=dict)
    evaluation_rejections: Mapping[str, int] = field(default_factory=dict)
    notes: tuple[str, ...] = ()

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.dynamic_connector_planning.v1",
            "status": self.status,
            "vehicle_blueprint_id": self.vehicle_blueprint_id,
            "model": None if self.model is None else self.model.to_metadata(),
            "model_identity_digest": (
                None if self.model is None
                else vehicle_model_identity_digest(self.model)
            ),
            "bridge": dict(self.bridge) if self.bridge else None,
            "obstacle_table_stats": dict(self.obstacle_table_stats or {}),
            "candidate_count": len(self.candidates),
            "candidates": [c.to_metadata() for c in self.candidates],
            "selected": None if self.selected is None else self.selected.endpoint_id,
            "search_rejections": dict(self.search_rejections),
            "evaluation_rejections": dict(self.evaluation_rejections),
            "notes": list(self.notes),
        }


def _load_cells(occupancy_payload: Mapping[str, Any]) -> CellGrid:
    grid = occupancy_payload["grid"]
    origin = grid["origin_xy_m"]
    return CellGrid(
        origin_x=float(origin[0]),
        origin_y=float(origin[1]),
        step_m=float(grid["step_m"]),
        nx=int(grid["nx"]),
        ny=int(grid["ny"]),
        statuses=tuple(str(item) for item in grid["statuses"]),
    )


def _boundary_inputs(
    cells: CellGrid,
    *,
    staging: tuple[float, float, float],
    bay_center: tuple[float, float],
    bay_heading_deg: float,
    bay_length_m: float,
    bay_width_m: float,
    start_pose: tuple[float, float, float],
    origin_offset_m: float,
    known_obstacles: tuple[Obstacle, ...],
    endpoint_id: str,
) -> SearchInputs:
    """SearchInputs with the unified actor-origin reference frame.

    Same conservative scene-derived boundaries as the historical dynamic
    planning path (EXP-02): west wall from the grid's own obstacle cells,
    wheel stop at the bridged bay's closed end, coverage edges as
    bookkeeping. The path poses are actor-origin reference (the controller
    drives the origin onto them), so the footprint audit places the vehicle
    geometry at the path poses; ``vehicle_origin_offset_m`` supplies the
    origin->rear curvature transformation for the steering-demand gate.
    """

    x0, x1, y0, y1 = cells.coverage_bounds
    obstacle_centers = [
        cells.center(ix, iy)
        for iy in range(cells.ny)
        for ix in range(cells.nx)
        if cells.status(ix, iy) == "KNOWN_OBSTACLE"
    ]
    west_obstacles = [c for c in obstacle_centers if c[0] < (x0 + x1) / 2 - 5.0]
    west_x = (
        max(c[0] for c in west_obstacles) + 0.5 * cells.step_m + 0.2
        if west_obstacles
        else x0
    )
    west_wall = Boundary(
        boundary_id="fresh_grid_west_obstacle_face",
        source="east face of the westernmost KNOWN_OBSTACLE cells + clearance",
        start=(west_x, y0),
        end=(west_x, y1),
        required_clearance_m=AlignmentTolerances().obstacle_clearance_m,
        is_collision_boundary=True,
    )
    south = Boundary(
        boundary_id="coverage_south_edge",
        source="fresh grid coverage bounds, non-collision bookkeeping",
        start=(x0, y0),
        end=(x1, y0),
        required_clearance_m=0.0,
        is_collision_boundary=False,
    )
    east = Boundary(
        boundary_id="coverage_east_edge",
        source="fresh grid coverage bounds, non-collision bookkeeping",
        start=(x1, y0),
        end=(x1, y1),
        required_clearance_m=0.0,
        is_collision_boundary=False,
    )
    yaw = math.radians(bay_heading_deg)
    forward = (math.cos(yaw), math.sin(yaw))
    left = (-forward[1], forward[0])
    stop_face_x = bay_center[0] + forward[0] * (bay_length_m / 2.0)
    stop_face_y = bay_center[1] + forward[1] * (bay_length_m / 2.0)
    half_w = bay_width_m / 2.0 + 0.5
    wheel_stop = (
        (stop_face_x + left[0] * (-half_w), stop_face_y + left[1] * (-half_w)),
        (stop_face_x + left[0] * (half_w), stop_face_y + left[1] * (half_w)),
        (stop_face_x + forward[0] * 0.2 + left[0] * (half_w),
         stop_face_y + forward[1] * 0.2 + left[1] * (half_w)),
        (stop_face_x + forward[0] * 0.2 + left[0] * (-half_w),
         stop_face_y + forward[1] * 0.2 + left[1] * (-half_w)),
    )
    from vln.carla.approach_feasibility import ApproachEndpoint

    w6 = W6Inputs(
        evidence_dir=None,
        start=ApproachStart(
            start_id="dynamic_origin_start",
            x=start_pose[0],
            y=start_pose[1],
            yaw_rad=start_pose[2],
            source="dynamic connector planning start (actor-origin reference)",
        ),
        endpoints=(
            ApproachEndpoint(
                endpoint_id=endpoint_id,
                x=staging[0],
                y=staging[1],
                yaw_rad=staging[2],
                standoff_m=0.6,
                lateral_m=0.0,
                source="bridge staging tolerance grid",
            ),
        ),
        known_obstacles=known_obstacles,
        unknown_obstacles=(),
        envelope=ObservedEnvelope(x0, x1, y0, y1),
        target_center_xy=(staging[0], staging[1]),
        target_heading_rad=staging[2],
        edge_y_m=staging[1],
        swept_band_y_m=None,
        swept_band_x_m=None,
        west_wall=west_wall,
        south_line=south,
        east_visual_boundary=east,
        wheel_stop_polygon=wheel_stop,
        footprint=PARKING_FOOTPRINT,
        tolerances=AlignmentTolerances(),
        wheelbase_m=WHEELBASE,
        max_steer_rad=MAX_STEER_EFF,
        stripped_north_segment_note=(
            "dynamics-aware dynamic connector planning over fresh occupancy"
        ),
        vehicle_origin_offset_m=origin_offset_m,
    )
    return SearchInputs(
        w6=w6,
        cells=cells,
        corridor_geometry={},
        source_hashes={},
    )


def plan_dynamic_joint_connector(
    *,
    discovery_record: Mapping[str, Any],
    origin_start_pose: Sequence[float],
    side_constraint: str,
    occupancy_payload: Mapping[str, Any],
    static_obstacles: Mapping[str, Mapping[str, Any]],
    vehicle_blueprint_id: str,
    now_utc: datetime,
    search_config: Optional[SearchConfig] = None,
    staging_offsets_m: Sequence[float] = (-0.1, 0.0, 0.1),
    standoff_offsets_m: Sequence[float] = (-0.05, 0.0, 0.05),
    eval_speed_mps: float = 0.45,
    pose_xy_decimals: int = 6,
    pose_yaw_decimals: int = 9,
) -> DynamicConnectorPlanningResult:
    """Dynamics-aware production planning for one dynamic parking target.

    Fail-closed everywhere: unknown vehicle -> OUT_OF_DOMAIN (no charger
    fallback); stale evidence -> the bridge rejects; geometric candidates
    are dynamics-evaluated and only DYNAMICS_FEASIBLE survivors are ranked;
    no candidate -> explicit NO_FEASIBLE_CANDIDATE / NO_GEOMETRIC_CANDIDATE
    (thresholds are never relaxed to manufacture a plan).
    """

    notes: list[str] = []
    model = resolve_vehicle_dynamics_model(vehicle_blueprint_id)
    if model is None:
        notes.append(
            f"vehicle blueprint {vehicle_blueprint_id!r} has no calibrated "
            "dynamics model; charger parameters are never applied to "
            "another vehicle (OUT_OF_DOMAIN)"
        )
        return DynamicConnectorPlanningResult(
            status=OUT_OF_DOMAIN,
            vehicle_blueprint_id=vehicle_blueprint_id,
            model=None,
            notes=tuple(notes),
        )

    try:
        bridged = bridge_discovery_target(
            discovery_record,
            ego=EgoPose2D(
                x=float(origin_start_pose[0]),
                y=float(origin_start_pose[1]),
                yaw_deg=math.degrees(float(origin_start_pose[2])),
            ),
            side_constraint=side_constraint,
            now_utc=now_utc,
        )
    except (BridgeRejected, ValueError) as error:
        notes.append(f"bridge rejected the fresh evidence: {error}")
        return DynamicConnectorPlanningResult(
            status=BRIDGE_REJECTED,
            vehicle_blueprint_id=vehicle_blueprint_id,
            model=model,
            notes=tuple(notes),
        )

    bridge_meta = {
        "bay_id": bridged.bay_id,
        "source_target_id": bridged.source_target_id,
        "snapshot_id": bridged.snapshot_id,
        "mouth_xy": list(bridged.mouth_xy),
        "entry_heading_deg": bridged.entry_heading_deg,
        "standoff_m": bridged.standoff_m,
    }

    obstacle_table, table_stats = build_measured_obstacle_table(
        occupancy_payload, static_obstacles
    )
    known_obstacles = tuple(
        Obstacle(
            object_id=pid,
            name=pid,
            x_span_m=(min(p[0] for p in poly), max(p[0] for p in poly)),
            y_span_m=(min(p[1] for p in poly), max(p[1] for p in poly)),
            z_span_m=(0.0, 4.0),
            status="KNOWN_OBSTACLE",
            source_path="discovery occupancy + scene snapshot",
            source_pointer=pid,
            ray_confirmed=True,
        )
        for pid, poly in obstacle_table.items()
    )

    cells = _load_cells(occupancy_payload)
    geometry = discovery_record["geometry"]
    bay_center = tuple(geometry["center_xy_m"])
    bay_length = float(geometry["length_m"])
    bay_width = float(geometry["width_m"])
    heading = math.radians(bridged.entry_heading_deg)
    forward = (math.cos(heading), math.sin(heading))
    left = (-forward[1], forward[0])
    outward = (-forward[0], -forward[1])
    base_x = bridged.mouth_xy[0] + outward[0] * bridged.standoff_m
    base_y = bridged.mouth_xy[1] + outward[1] * bridged.standoff_m

    config = search_config or DYNAMIC_JOINT_SEARCH_CONFIG
    histogram: dict[str, int] = {}
    evaluation_histogram: dict[str, int] = {}
    geometric_feasible: list[tuple[Any, tuple[float, float, float], str]] = []
    # The standoff (entry-axis) offsets must stay inside the Alignment
    # longitudinal tolerance (0.08 m): the alignment correctives cannot fix a
    # pure longitudinal miss (REVERSE_ALIGN improves heading only and
    # FORWARD_TO_STAGING from ahead of the line crosses the bay boundary),
    # so a staging delivered 0.1 m forward of the reference is uncorrectable
    # by design. The lateral grid keeps the coarser +/-0.1 m (lateral
    # tolerance 0.15 m).
    for ds in standoff_offsets_m:
        for dl in staging_offsets_m:
            ex = base_x + outward[0] * ds + left[0] * dl
            ey = base_y + outward[1] * ds + left[1] * dl
            endpoint_id = f"{bridged.bay_id}_mouth_s{ds:+.3f}_l{dl:+.3f}"
            inputs = _boundary_inputs(
                cells,
                staging=(ex, ey, heading),
                bay_center=bay_center,
                bay_heading_deg=bridged.entry_heading_deg,
                bay_length_m=bay_length,
                bay_width_m=bay_width,
                start_pose=(
                    float(origin_start_pose[0]),
                    float(origin_start_pose[1]),
                    float(origin_start_pose[2]),
                ),
                origin_offset_m=model.origin_offset_m,
                known_obstacles=known_obstacles,
                endpoint_id=endpoint_id,
            )
            result = run_search(inputs, config)
            for key, count in result.generation_rejections.items():
                histogram[key] = histogram.get(key, 0) + count
            for evaluation in result.candidates:
                if evaluation.classification != "FEASIBLE_UNDER_KNOWN_GEOMETRY":
                    # evaluation-phase rejection reasons are reviewable
                    # evidence (task: honest failure causes), never hidden
                    evaluation_histogram[evaluation.classification] = (
                        evaluation_histogram.get(evaluation.classification, 0) + 1
                    )
                    for failure in evaluation.hard_failures:
                        evaluation_histogram[failure] = (
                            evaluation_histogram.get(failure, 0) + 1
                        )
                    continue
                high_command = _predicted_high_command_samples(
                    evaluation.candidate.primitives, model, eval_speed_mps
                )
                if high_command < CALIBRATION_MIN_HIGH_COMMAND_SAMPLES:
                    # The Entry stage's closed-loop steering-evidence gate
                    # cannot be satisfied by executing this candidate, so it
                    # is not an executable plan (see
                    # _predicted_high_command_samples). Reviewable, never
                    # silent.
                    evaluation_histogram[
                        f"steering_evidence_insufficient:{high_command}<"
                        f"{CALIBRATION_MIN_HIGH_COMMAND_SAMPLES}"
                    ] = (
                        evaluation_histogram.get(
                            f"steering_evidence_insufficient:{high_command}<"
                            f"{CALIBRATION_MIN_HIGH_COMMAND_SAMPLES}",
                            0,
                        )
                        + 1
                    )
                    continue
                geometric_feasible.append((evaluation, (ex, ey, heading), endpoint_id))

    if not geometric_feasible:
        notes.append(
            "no geometrically feasible connector in the searched family; "
            "the honest result is NO_GEOMETRIC_CANDIDATE, never a relaxed gate"
        )
        return DynamicConnectorPlanningResult(
            status=NO_GEOMETRIC_CANDIDATE,
            vehicle_blueprint_id=vehicle_blueprint_id,
            model=model,
            bridge=bridge_meta,
            obstacle_table_stats=table_stats,
            search_rejections=histogram,
            evaluation_rejections=evaluation_histogram,
            notes=tuple(notes),
        )

    candidates: list[DynamicConnectorCandidate] = []
    for evaluation, staging, endpoint_id in geometric_feasible:
        sampled = sample_primitives(evaluation.candidate.primitives, 0.10)
        poses = tuple(
            (
                round(p.x, pose_xy_decimals),
                round(p.y, pose_xy_decimals),
                round(p.yaw_rad, pose_yaw_decimals),
            )
            for p in sampled
        )
        try:
            verdict = evaluate_dynamics_feasibility(
                path_poses=poses,
                model=model,
                obstacle_polygons=obstacle_table,
                footprint=PARKING_FOOTPRINT,
                clearance_fn=footprint_obstacle_clearance,
                speed_mps=eval_speed_mps,
            )
            status = verdict.classification
            error = None
        except Exception as exc:  # evaluation failure is never a pass
            verdict = None
            status = "EVALUATION_ERROR"
            error = f"{type(exc).__name__}: {exc}"
        candidates.append(
            DynamicConnectorCandidate(
                endpoint_id=endpoint_id,
                staging_pose=staging,
                poses=poses,
                search_classification=evaluation.classification,
                search_evaluation=evaluation.to_metadata(),
                dynamics_verdict=verdict,
                evaluation_status=status,
                evaluation_error=error,
            )
        )

    feasible = [
        c for c in candidates if c.evaluation_status == DYNAMICS_FEASIBLE
    ]
    if not feasible:
        statuses = sorted({c.evaluation_status for c in candidates})
        notes.append(
            "every geometrically feasible candidate is dynamics-rejected: "
            + ", ".join(statuses)
        )
        return DynamicConnectorPlanningResult(
            status=NO_FEASIBLE_CANDIDATE,
            vehicle_blueprint_id=vehicle_blueprint_id,
            model=model,
            bridge=bridge_meta,
            obstacle_table_stats=table_stats,
            candidates=tuple(candidates),
            search_rejections=histogram,
            evaluation_rejections=evaluation_histogram,
            notes=tuple(notes),
        )

    ranked = rank_candidates(
        [(c.endpoint_id + f":{c.dynamics_verdict.robust_clearance_m:.4f}", c.dynamics_verdict)
         for c in feasible]
    )
    # rank_candidates sorts (name, verdict); recover the candidate objects
    feasible_by_key = {
        (c.endpoint_id, round(c.dynamics_verdict.robust_clearance_m, 4)): c
        for c in feasible
    }
    selected = None
    for name, _verdict in ranked:
        endpoint_id, _robust = name.rsplit(":", 1)
        key = (endpoint_id, round(float(_robust), 4))
        if key in feasible_by_key:
            selected = feasible_by_key[key]
            break
    assert selected is not None, "ranking lost the candidate objects"

    terminal = terminal_kind_from_path(
        [tuple(pose) for pose in selected.poses]
    ).get("kind")
    digest = vehicle_model_identity_digest(model)
    plan_payload = {
        "schema": "vln.carla.joint_connector_execution.v1",
        "candidate_id": f"{bridged.bay_id}:joint-c1",
        "endpoint_id": selected.endpoint_id,
        "connector_planner": "vln.connector.north_w6_connector_search",
        "terminal_kind": str(terminal),
        "start_pose": {
            "x": round(float(origin_start_pose[0]), pose_xy_decimals),
            "y": round(float(origin_start_pose[1]), pose_xy_decimals),
            "yaw_rad": round(float(origin_start_pose[2]), pose_yaw_decimals),
        },
        "staging_pose": {
            "x": round(selected.staging_pose[0], pose_xy_decimals),
            "y": round(selected.staging_pose[1], pose_xy_decimals),
            "yaw_rad": round(selected.staging_pose[2], pose_yaw_decimals),
        },
        "poses": [list(p) for p in selected.poses],
        "source": (
            "dynamics-aware production connector planning "
            "(vln.carla.dynamic_connector_planning) over fresh authorized "
            "discovery occupancy; rear-axle reference with the calibrated "
            f"vehicle geometry offset for {vehicle_blueprint_id}"
        ),
        "search_provenance": {
            "occupancy_snapshot_id": bridged.snapshot_id,
            "record_target_id": bridged.source_target_id,
            "search_candidate_id": selected.search_evaluation["candidate_id"],
            "family": selected.search_evaluation["family"],
            "path_length_m": selected.search_evaluation["path_length_m"],
            "classification": selected.search_classification,
            "min_known_clearance_m": selected.search_evaluation[
                "min_known_clearance_m"
            ],
            "min_boundary_clearance_m": selected.search_evaluation[
                "min_boundary_clearance_m"
            ],
            "max_required_steer_deg": selected.search_evaluation[
                "max_required_steer_deg"
            ],
            "unknown_pose_count": selected.search_evaluation[
                "unknown_pose_count"
            ],
            "primitives": selected.search_evaluation["primitives"],
            "geometric_feasible_count": len(geometric_feasible),
            "rejection_histogram": histogram,
            "vehicle_origin_offset_m": model.origin_offset_m,
            "reference_frame": (
                "path poses are actor-origin reference (the production "
                "controller drives the vehicle origin onto them); the "
                "footprint audit places the vehicle geometry at the path "
                "pose; the origin offset applies only to the "
                "steering-demand gate via k_rear = k_origin / "
                "sqrt(1 - (d*k_origin)^2)"
            ),
        },
        "known_obstacle_table": {
            "construction": (
                "ray-attributed KNOWN_OBSTACLE cells -> measured world "
                "bounding box of the attributed static object; "
                "unresolved-attribution or degenerate-bbox cells -> full "
                "conservative cell square; no synthetic geometry"
            ),
            "stats": table_stats,
            "required_clearance_m": AlignmentTolerances().obstacle_clearance_m,
            "obstacles": [o.to_metadata() for o in known_obstacles],
        },
        "dynamics": {
            "schema": "vln.carla.dynamic_plan_dynamics.v1",
            "blueprint_id": vehicle_blueprint_id,
            "model_identity_digest": digest,
            "eval_speed_mps": eval_speed_mps,
            "classification": selected.dynamics_verdict.classification,
            "verdict": selected.dynamics_verdict.to_metadata(),
            "evidence": (
                "produced by vln.carla.dynamic_connector_planning over the "
                "plan's own poses and embedded measured obstacle table; the "
                "runtime gate re-verifies this evidence before motion"
            ),
        },
        "bridge_validation_note": (
            "the live CLI re-validates freshness and identity at bridge time"
        ),
    }
    return DynamicConnectorPlanningResult(
        status=PLANNED,
        vehicle_blueprint_id=vehicle_blueprint_id,
        model=model,
        bridge=bridge_meta,
        obstacle_table_stats=table_stats,
        candidates=tuple(candidates),
        selected=selected,
        plan_payload=plan_payload,
        search_rejections=histogram,
        evaluation_rejections=evaluation_histogram,
        notes=tuple(notes),
    )


def write_dynamic_joint_plan(
    result: DynamicConnectorPlanningResult, path: "str | Any"
) -> "Any":
    """Write the selected plan; fail closed without a feasible selection."""

    import json
    from pathlib import Path

    if result.plan_payload is None:
        raise ValueError(
            f"planning status {result.status} has no plan payload to write; "
            "only a DYNAMICS_FEASIBLE selection may become a plan file"
        )
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(
        json.dumps(result.plan_payload, indent=1, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )
    return target
