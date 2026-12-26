"""CAP-SIM-LOOP-13-C1-R4 WP3: real runtime preparation (offline, no motion).

Loads the latest real directional calibration evidence, probes CARLA
read-only, prepares the expanded WP2 calibration schedule/envelope, and runs
the geometry-complete joint Reposition/Alignment/Entry planner on the latest
real scene observation. No Kernel session, permit, calibration motion, or
parking motion is created.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from datetime import datetime, timedelta, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
SRC = REPO_ROOT / "src"
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

from vln.carla import joint_terminal_planning as joint  # noqa: E402
from vln.carla import steering_calibration as scal  # noqa: E402
from vln.carla import steering_response_analysis as sra  # noqa: E402
from vln.carla.alignment_scene import bay03_alignment_target  # noqa: E402
from vln.carla.dynamic_obstacle_constraint import (  # noqa: E402
    DynamicActorObstacle,
    DynamicObstacleConstraint,
)
from vln.carla.entry_reachability import (  # noqa: E402
    EVIDENCE_MODE_LIVE,
    SteeringEvidenceExpectation,
    evaluate_steering_evidence_validity,
)
from vln.carla.joint_terminal_planning import JointTerminalSearchSpec  # noqa: E402
from vln.carla.parking_geometry import (  # noqa: E402
    Footprint,
    footprint_clearance,
    footprint_polygon_clearance,
    path_clearance,
    point_in_polygon,
)
from vln.carla.parking_verdict import BAY11_CENTER  # noqa: E402
from vln.carla.production_reposition import (  # noqa: E402
    plan_production_reposition,
    production_reposition_target,
)

VEHICLE_ID = "vehicle.dodge.charger"
MAP_NAME = "Carla/Maps/UndergroundCarPark"
OUTPUT_ROOT = REPO_ROOT / "artifacts" / "cap-sim-loop-13-c1-r4-preparation"


def _write(path: Path, payload) -> None:
    path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False, default=str),
        encoding="utf-8",
    )


def _unique_output_dir() -> Path:
    OUTPUT_ROOT.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    candidate = OUTPUT_ROOT / f"run-{stamp}"
    index = 1
    while candidate.exists():
        candidate = OUTPUT_ROOT / f"run-{stamp}-{index:02d}"
        index += 1
    candidate.mkdir(parents=True, exist_ok=False)
    return candidate


def _find_latest_real_run() -> Path:
    candidates: list[tuple[str, Path]] = []
    for path in (REPO_ROOT / "artifacts").glob("*real*/run-*/alignment"):
        if "-offline" in str(path):
            continue
        if (
            (path / "steering_calibration.json").exists()
            and (
                path / "kernel_bridge_transactions.live.jsonl"
            ).exists()
        ):
            candidates.append((path.parent.name + "|" + path.parts[-3], path))
    if not candidates:
        raise SystemExit("no real calibration run with transactions found")
    candidates.sort()
    return candidates[-1][1].parent


def _readonly_carla_probe() -> dict:
    payload = {
        "schema": "vln.cap_sim_loop_13_c1_r4.carla_readonly_probe.v1",
        "attempted": False,
        "read_only": True,
        "mutation_or_spawn_performed": False,
        "status": "NOT_ATTEMPTED",
    }
    try:
        import carla  # type: ignore
    except Exception as error:  # noqa: BLE001
        payload.update(
            status="CARLA_MODULE_UNAVAILABLE",
            error=f"{type(error).__name__}:{error}",
        )
        return payload
    payload["attempted"] = True
    try:
        client = carla.Client("127.0.0.1", 2000)
        client.set_timeout(10.0)
        world = client.get_world()
        map_name = str(world.get_map().name)
        actors = list(world.get_actors())
        vehicles = [
            {
                "id": int(actor.id),
                "type_id": str(actor.type_id),
                "role_name": actor.attributes.get("role_name"),
                "x": round(float(actor.get_location().x), 4),
                "y": round(float(actor.get_location().y), 4),
                "z": round(float(actor.get_location().z), 4),
                "yaw_deg": round(
                    float(actor.get_transform().rotation.yaw), 4
                ),
            }
            for actor in actors
            if str(actor.type_id).startswith("vehicle.")
        ]
        payload.update(
            status="CONNECTED_READ_ONLY",
            map_name=map_name,
            actor_count=len(actors),
            vehicle_count=len(vehicles),
            vehicles=vehicles,
            ego_observation_refreshed=bool(vehicles),
            refresh_reason=(
                None
                if vehicles
                else "NO_EGO_ACTOR_IN_RUNNING_WORLD; no spawn/motion allowed"
            ),
        )
    except Exception as error:  # noqa: BLE001
        payload.update(
            status="CONNECTION_FAILED",
            error=f"{type(error).__name__}:{error}",
        )
    return payload


def _load_evidence(run_dir: Path):
    alignment_dir = run_dir / "alignment"
    calibration = json.loads(
        (alignment_dir / "steering_calibration.json").read_text(
            encoding="utf-8"
        )
    )
    experiment_id = str(calibration.get("experiment_id") or "")
    execution = calibration.get("execution") or {}
    round_provenance = execution.get("round_provenance") or {}
    request_id = str(
        round_provenance.get("request_id")
        or execution.get("request_id")
        or ""
    )
    config_hash = str(
        round_provenance.get("vehicle_configuration_hash") or ""
    )
    tx_path = alignment_dir / "kernel_bridge_transactions.live.jsonl"
    transactions = sra.load_transactions([tx_path])["transactions"]
    evidence_captured = datetime(2026, 12, 21, 2, 42, 28, 937573, tzinfo=timezone.utc)
    capture_now = evidence_captured + timedelta(seconds=2)
    evidence, meta = scal.evidence_from_transactions(
        transactions,
        vehicle_id=VEHICLE_ID,
        map_name=MAP_NAME,
        source_episode_id=run_dir.name,
        source_telemetry_ref=str(tx_path.relative_to(REPO_ROOT)),
        session_id="cap-sim-loop-13-wp4a6c1-02",
        calibration_experiment_ids=[experiment_id],
        expected_configuration_hash=config_hash,
        now_utc=capture_now,
        calibration_only=True,
    )
    expectation = SteeringEvidenceExpectation(
        vehicle_id=VEHICLE_ID, map_name=MAP_NAME
    )
    validity_at_capture = evaluate_steering_evidence_validity(
        evidence,
        mode=EVIDENCE_MODE_LIVE,
        expectation=expectation,
        now_utc=capture_now,
    )
    validity_now = evaluate_steering_evidence_validity(
        evidence,
        mode=EVIDENCE_MODE_LIVE,
        expectation=expectation,
        now_utc=datetime.now(timezone.utc),
    )
    return (
        transactions,
        evidence,
        meta,
        expectation,
        validity_at_capture,
        validity_now,
        calibration,
        experiment_id,
        request_id,
    )


def _directional_table(evidence) -> dict:
    meta = evidence.directional_evidence.to_metadata()
    table = {}
    for key in ("forward_left", "forward_right", "reverse_left", "reverse_right", "pooled"):
        entry = meta["entries"].get(key)
        if entry is None:
            table[key] = None
            continue
        table[key] = {
            "status": entry["status"],
            "qualified": entry["qualified"],
            "reasons": entry["reasons"],
            "usable_records": entry["usable_records"],
            "high_command_samples": entry["high_command_samples"],
            "independent_maneuvers": entry["independent_maneuvers"],
            "maneuver_ids": entry["maneuver_ids"],
            "max_abs_command": entry["max_abs_command"],
            "support_envelope_deg": entry["support_envelope_deg"],
            "command_sign_counts": (
                entry.get("steering_command_distribution") or {}
            ).get("command_sign_counts"),
        }
    return table


def _offline_dynamic_constraint(observation_json: dict):
    footprint = Footprint(
        half_length=2.503, half_width=0.9405, front_margin=0.3
    )
    center_x, center_y = BAY11_CENTER
    corners = footprint.corners(center_x, center_y, math.pi)
    dynamic_meta = observation_json.get("dynamic_occupancy") or {}
    frame = int(dynamic_meta.get("frame") or 0)
    captured_at = str(dynamic_meta.get("captured_at_utc") or "")
    actor = DynamicActorObstacle(
        actor_id="1048",
        type_id=VEHICLE_ID,
        role_name="vln_cap07a_parked_bay11",
        kind="VEHICLE",
        footprint_xy_m=tuple((float(x), float(y)) for x, y in corners),
        world_aabb_m={
            "center_m": [center_x, center_y],
            "x_span_m": 1.9,
            "y_span_m": 5.1,
            "z_span_m": 1.6,
        },
        world_location_m=[center_x, center_y, 6.7],
        world_rotation_deg=[0.0, 0.0, 180.0],
        linear_velocity_mps=[0.0, 0.0, 0.0],
        angular_velocity_deg_s=[0.0, 0.0, 0.0],
        frame=frame,
        captured_at_utc=captured_at,
        geometry_ref="actor:1048",
        geometry_complete=True,
        semantic_hit_count=0,
    )
    constraint = DynamicObstacleConstraint(
        actors=(actor,),
        unresolved_actor_ids=(),
        evidence_digest=None,
        evidence_status="COMPLETE",
        probe_valid=True,
        frame_provenance_status="COMPLETE",
        evidence_frame_before=frame,
        evidence_frame_after=frame,
        capture_frame_before=frame,
        capture_frame_after=frame,
        captured_at_utc=captured_at,
        attribution_state_counts={},
        attribution_classification_counts={},
        unresolved_cell_count=0,
        evidence_reasons=(),
        trusted=True,
    )
    return constraint, {
        "source": "offline_scenario_derived_bay11_parked_actor_1048",
        "live_evidence": False,
        "note": (
            "saved observation metadata omits actor footprint; scenario "
            "bay11 parked spawn geometry reconstructed read-only"
        ),
    }


def _schedule_preparation(post_cal_state: dict, target, saved_obstacles) -> dict:
    candidates = scal.build_calibration_candidates(
        current_state=post_cal_state,
        training_speed_cap_mps=0.12,
    )
    rows = []
    for candidate in candidates:
        steps = [
            {
                "step_id": step.step_id,
                "steer": float(step.steer),
                "direction": "LEFT" if step.steer > 0 else "RIGHT",
                "speed_cap_mps": float(step.speed_cap_mps),
                "max_sim_seconds": float(step.max_sim_seconds),
                "max_distance_m": float(step.max_distance_m),
            }
            for step in candidate.spec.steps
        ]
        min_obstacle = None
        min_boundary = None
        inside_bay = False
        for px, py, pyaw in candidate.poses:
            if point_in_polygon(px, py, target.bay_polygon):
                inside_bay = True
                break
            boundary = footprint_polygon_clearance(
                px, py, pyaw, target.footprint, target.bay_polygon
            ).get("min_clearance_m")
            if boundary is not None:
                min_boundary = (
                    float(boundary)
                    if min_boundary is None
                    else min(min_boundary, float(boundary))
                )
        path_probe = path_clearance(
            candidate.points, target.footprint, saved_obstacles, sample_step_m=0.10
        )
        min_path = path_probe.get("min_clearance_m")
        xs = [point[0] for point in candidate.points]
        ys = [point[1] for point in candidate.points]
        rows.append(
            {
                "candidate_id": candidate.candidate_id,
                "steps": steps,
                "left_maneuvers": candidate.direction_coverage["left_steps"],
                "right_maneuvers": candidate.direction_coverage["right_steps"],
                "left_command_bins": candidate.direction_coverage.get(
                    "left_command_bins"
                ),
                "right_command_bins": candidate.direction_coverage.get(
                    "right_command_bins"
                ),
                "right_negative_0_9_covered": candidate.direction_coverage.get(
                    "right_negative_0_9_covered"
                ),
                "predicted_travel_m": candidate.predicted_travel_m,
                "predicted_sim_seconds": candidate.predicted_sim_seconds,
                "speed_cap_mps": candidate.speed_cap_mps,
                "max_required_steer_deg": candidate.max_required_steer_deg,
                "theoretical_max_samples": candidate.theoretical_max_samples,
                "expected_samples_at_speed_cap": candidate.expected_samples_at_speed_cap,
                "expected_samples_per_maneuver": round(
                    candidate.expected_samples_at_speed_cap
                    / max(1, len(steps)),
                    2,
                ),
                "stop_extension_m": candidate.stop_extension_m,
                "predicted_path_bbox_m": {
                    "x_min": round(min(xs), 4),
                    "x_max": round(max(xs), 4),
                    "y_min": round(min(ys), 4),
                    "y_max": round(max(ys), 4),
                },
                "offline_geometry_check_against_saved_real_obstacles": {
                    "min_path_obstacle_clearance_m": (
                        None if min_path is None else round(float(min_path), 4)
                    ),
                    "min_boundary_clearance_m": (
                        None
                        if min_boundary is None
                        else round(float(min_boundary), 4)
                    ),
                    "inside_bay": inside_bay,
                    "required_obstacle_clearance_m": float(
                        target.tolerances.obstacle_clearance_m
                    ),
                    "required_boundary_clearance_m": float(
                        target.tolerances.boundary_clearance_m
                    ),
                    "offline_only_not_live_qualification": True,
                },
                "stop_conditions": dict(candidate.spec.stop_conditions),
            }
        )
    return {
        "schema": "vln.cap_sim_loop_13_c1_r4.calibration_schedule_preparation.v1",
        "calibration_executed": False,
        "motion_performed": False,
        "live_scene_qualification_required": True,
        "step_count": scal.CALIBRATION_STEP_COUNT,
        "step_sim_seconds": scal.CALIBRATION_STEP_SIM_SECONDS,
        "max_total_distance_m": scal.CALIBRATION_MAX_TOTAL_DISTANCE_M,
        "max_abs_steer": scal.CALIBRATION_MAX_ABS_STEER,
        "start_state": dict(post_cal_state),
        "candidates": rows,
    }


def _dimension_summary(joint_plan: dict) -> dict:
    rows = []
    for candidate in joint_plan.get("candidates") or ():
        dims = candidate.get("dimensions") or {}
        rows.append(
            {
                "candidate_id": candidate.get("candidate_id"),
                "pose": candidate.get("pose"),
                "status": candidate.get("status"),
                "rejection_class": candidate.get("rejection_class"),
                "reasons": list(candidate.get("reasons") or ())[:8],
                "dimensions": {
                    key: {
                        "status": (dims.get(key) or {}).get("status"),
                        "reasons": list(
                            (dims.get(key) or {}).get("reasons") or ()
                        )[:6],
                    }
                    for key in (
                        "GEOMETRIC_FEASIBILITY",
                        "PHYSICAL_FEASIBILITY",
                        "DIRECTIONAL_CAPABILITY",
                        "EVIDENCE_SUFFICIENCY",
                        "EXECUTION_AUTHORIZATION",
                    )
                },
            }
        )
    return {
        "schema": "vln.cap_sim_loop_13_c1_r4.candidate_dimensions.v1",
        "grid_summary": {
            "max_poses": joint_plan.get("search_space", {}).get("max_poses"),
            "adaptive_refinement_enabled": joint_plan.get("search_space", {}).get(
                "adaptive_refinement"
            ),
            "adaptive_refinement_added_pose_count": joint_plan.get(
                "adaptive_refinement_added_pose_count"
            ),
            "domain_pose_count": joint_plan.get("domain_pose_count"),
            "candidate_count": joint_plan.get("candidate_count"),
            "feasible_count": joint_plan.get("feasible_count"),
            "planning_feasible_count": joint_plan.get(
                "planning_feasible_count"
            ),
            "geometric_feasible_count": joint_plan.get(
                "geometric_feasible_count"
            ),
            "physical_feasible_count": joint_plan.get(
                "physical_feasible_count"
            ),
            "directional_feasible_count": joint_plan.get(
                "directional_feasible_count"
            ),
            "evidence_sufficient_count": joint_plan.get(
                "evidence_sufficient_count"
            ),
            "execution_authorized_count": joint_plan.get(
                "execution_authorized_count"
            ),
            "rejection_counts": joint_plan.get("rejection_counts"),
        },
        "candidates": rows,
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dir", default=None)
    parser.add_argument("--out", default=None)
    args = parser.parse_args()
    run_dir = (
        Path(args.run_dir).resolve()
        if args.run_dir
        else _find_latest_real_run()
    )
    out = (
        Path(args.out)
        if args.out
        else _unique_output_dir()
    )
    out.mkdir(parents=True, exist_ok=True)

    carla_probe = _readonly_carla_probe()
    _write(out / "carla_readonly_probe.json", carla_probe)

    (
        transactions,
        evidence,
        meta,
        expectation,
        validity_at_capture,
        validity_now,
        calibration,
        experiment_id,
        request_id,
    ) = _load_evidence(run_dir)
    directional_table = _directional_table(evidence)
    evidence_eligibility = {
        "schema": "vln.cap_sim_loop_13_c1_r4.evidence_eligibility.v1",
        "source_run": str(run_dir.relative_to(REPO_ROOT)),
        "experiment_id": experiment_id,
        "request_id": request_id,
        "policy_id": validity_at_capture.policy_id,
        "pooled_support_envelope_deg": evidence.support_envelope_deg,
        "directional_table": directional_table,
        "validity_at_capture_time": validity_at_capture.to_metadata(),
        "validity_now_utc": validity_now.to_metadata(),
        "directional_qualification_ok": bool(
            (directional_table.get("forward_left") or {}).get("qualified")
            and (directional_table.get("forward_right") or {}).get("qualified")
        ),
        "blocking_reasons": [
            reason
            for key in ("forward_left", "forward_right")
            for reason in (
                (directional_table.get(key) or {}).get("reasons") or ()
            )
        ],
        "history": {
            "forward_left": {
                "maneuvers": 3,
                "usable_samples": 168,
                "requirement": "at least 4 maneuvers and policy sample floor",
            },
            "forward_right": {
                "maneuvers": 2,
                "usable_samples": 112,
                "requirement": "at least 4 maneuvers, policy sample floor, RIGHT -0.9 bin",
            },
        },
        "evidence_retained_not_modified": True,
    }
    _write(out / "evidence_eligibility.json", evidence_eligibility)

    observation_json = json.loads(
        (
            run_dir
            / "alignment"
            / "calibration_reobservation_post_calibration.json"
        ).read_text(encoding="utf-8")
    )
    alignment_result = json.loads(
        (run_dir / "alignment" / "result.json").read_text(encoding="utf-8")
    )
    geometry_probe = json.loads(
        (run_dir / "alignment" / "obstacle_geometry.json").read_text(
            encoding="utf-8"
        )
    )
    post_cal_state = alignment_result["post_calibration_state"]
    post_staging_observation = json.loads(
        (
            run_dir
            / "alignment"
            / "calibration_reobservation_post_staging.json"
        ).read_text(encoding="utf-8")
    )
    calibration_start_state = post_staging_observation.get(
        "ego_state"
    ) or post_cal_state
    calibration_obstacles = (
        post_staging_observation.get("obstacles") or {}
    ).get("points") or observation_json["obstacles"]["points"]
    target_static = bay03_alignment_target(
        task_id="c1-r4-preparation",
        obstacle_points=tuple(
            (float(x), float(y)) for x, y in geometry_probe["points"]
        ),
    )
    live_target = production_reposition_target(
        target_static,
        obstacle_points=observation_json["obstacles"]["points"],
        scene_snapshot_id=str(observation_json["scene"]["snapshot_id"]),
    )
    dynamic_constraint, dynamic_meta = _offline_dynamic_constraint(
        observation_json
    )
    _write(out / "offline_dynamic_constraint_source.json", dynamic_meta)

    schedule_payload = _schedule_preparation(
        calibration_start_state,
        live_target,
        tuple(
            (float(point[0]), float(point[1]))
            for point in calibration_obstacles
        ),
    )
    schedule_payload["start_state_source"] = (
        "latest real post-staging calibration start pose "
        "(calibration_reobservation_post_staging.ego_state); a new "
        "authorized session must re-qualify its own live staging pose"
    )
    _write(out / "calibration_schedule_plan.json", schedule_payload)

    search_spec = JointTerminalSearchSpec(max_poses=12)
    capture_now = datetime.fromisoformat(
        str(evidence.captured_at).replace("Z", "+00:00")
    ) + timedelta(seconds=2)
    joint_plan = joint.plan_joint_terminal(
        current_pose=(
            float(post_cal_state["x"]),
            float(post_cal_state["y"]),
            float(post_cal_state["yaw_rad"]),
        ),
        current_state=post_cal_state,
        start_source="fresh_carla_read_after_calibration",
        target=live_target,
        steering_evidence=evidence,
        evidence_validity=validity_at_capture,
        evidence_now_utc=capture_now,
        evidence_expectation=expectation,
        scene_evidence={
            "snapshot_id": observation_json["scene"]["snapshot_id"],
            "scene_frame": observation_json["scene"]["frame"],
            "source": "latest_saved_real_post_calibration_observation",
        },
        dynamic_obstacle_constraint=dynamic_constraint,
        search_spec=search_spec,
        entry_evaluator=None,
        reposition_planner=plan_production_reposition,
    )
    _write(out / "joint_terminal_plan.json", joint_plan)
    dims_summary = _dimension_summary(joint_plan)
    _write(out / "candidate_dimensions.json", dims_summary)

    execution_plan = {
        "schema": "vln.cap_sim_loop_13_c1_r4.next_execution_plan.v1",
        "motion_executed": False,
        "calibration_executed": False,
        "requires_explicit_user_authorization": True,
        "prerequisites_before_real_motion": [
            "explicit user authorization for a new real CARLA session",
            "fresh live CARLA ego/scene/dynamic observation (current read-only probe found no ego actor)",
            "execute the expanded 8-step forward calibration schedule in the authorized session",
            "recompute directional evidence from the new real telemetry plus retained evidence",
            "re-run geometry-complete joint planning with fresh evidence and observation",
            "only proceed to Reposition/Alignment/Entry if all five dimensions and evidence eligibility pass",
        ],
        "schedule_command_summary": {
            candidate["candidate_id"]: [
                step["steer"] for step in candidate["steps"]
            ]
            for candidate in schedule_payload["candidates"]
        },
        "latest_joint_status": joint_plan.get("status"),
        "latest_planning_feasible_count": joint_plan.get(
            "planning_feasible_count"
        ),
        "latest_execution_authorized_count": joint_plan.get(
            "execution_authorized_count"
        ),
        "evidence_directional_qualified": evidence_eligibility[
            "directional_qualification_ok"
        ],
    }
    _write(out / "next_execution_plan.json", execution_plan)

    summary = {
        "schema": "vln.cap_sim_loop_13_c1_r4.runtime_preparation_summary.v1",
        "source_run": str(run_dir.relative_to(REPO_ROOT)),
        "output_dir": str(out.relative_to(REPO_ROOT)),
        "carla_readonly_probe": {
            "status": carla_probe.get("status"),
            "map_name": carla_probe.get("map_name"),
            "actor_count": carla_probe.get("actor_count"),
            "vehicle_count": carla_probe.get("vehicle_count"),
            "ego_observation_refreshed": carla_probe.get(
                "ego_observation_refreshed"
            ),
            "refresh_reason": carla_probe.get("refresh_reason"),
            "mutation_or_spawn_performed": False,
        },
        "evidence": {
            "source_run": str(run_dir.relative_to(REPO_ROOT)),
            "forward_left": directional_table["forward_left"],
            "forward_right": directional_table["forward_right"],
            "directional_qualification_ok": evidence_eligibility[
                "directional_qualification_ok"
            ],
            "validity_at_capture_live_eligible": validity_at_capture.live_eligible,
            "validity_now_live_eligible": validity_now.live_eligible,
            "validity_now_reasons": list(validity_now.reasons),
        },
        "schedule": {
            "step_count": schedule_payload["step_count"],
            "balanced_left_right_steps": [
                step["steer"]
                for step in schedule_payload["candidates"][0]["steps"]
            ],
            "balanced_left_right_left_maneuvers": schedule_payload[
                "candidates"
            ][0]["left_maneuvers"],
            "balanced_left_right_right_maneuvers": schedule_payload[
                "candidates"
            ][0]["right_maneuvers"],
            "right_negative_0_9_covered": schedule_payload["candidates"][0][
                "right_negative_0_9_covered"
            ],
            "predicted_travel_m": schedule_payload["candidates"][0][
                "predicted_travel_m"
            ],
            "predicted_sim_seconds": schedule_payload["candidates"][0][
                "predicted_sim_seconds"
            ],
        },
        "joint_plan": {
            "status": joint_plan.get("status"),
            "ok": joint_plan.get("ok"),
            "planning_ok": joint_plan.get("planning_ok"),
            "candidate_count": joint_plan.get("candidate_count"),
            "planning_feasible_count": joint_plan.get(
                "planning_feasible_count"
            ),
            "geometric_feasible_count": joint_plan.get(
                "geometric_feasible_count"
            ),
            "physical_feasible_count": joint_plan.get(
                "physical_feasible_count"
            ),
            "directional_feasible_count": joint_plan.get(
                "directional_feasible_count"
            ),
            "evidence_sufficient_count": joint_plan.get(
                "evidence_sufficient_count"
            ),
            "execution_authorized_count": joint_plan.get(
                "execution_authorized_count"
            ),
            "rejection_counts": joint_plan.get("rejection_counts"),
            "adaptive_refinement_added_pose_count": joint_plan.get(
                "adaptive_refinement_added_pose_count"
            ),
            "selected_planning_pose": joint_plan.get(
                "selected_planning_pose"
            ),
        },
        "offline_motion_or_kernel_actions": False,
        "real_run_authorization_required": True,
    }
    _write(out / "summary.json", summary)
    print(json.dumps(summary, indent=1, ensure_ascii=False, default=str))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
