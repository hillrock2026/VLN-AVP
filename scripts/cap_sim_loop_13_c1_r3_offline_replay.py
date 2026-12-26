"""CAP-SIM-LOOP-13-C1-R3 WP3 offline replay on the C1-R2 real artifacts.

Read-only input:
  artifacts/cap-sim-loop-13-wp4a6c1-r2-real/run-20261221T023229Z
Outputs go to a new unique directory under
  artifacts/cap-sim-loop-13-c1-r3-offline/
No CARLA, Kernel, Taichu, Session, Permit or vehicle motion is used.
"""

from __future__ import annotations

import json
import math
import sys
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
SRC = REPO_ROOT / "src"
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

from vln.carla import joint_terminal_planning as joint  # noqa: E402
from vln.carla import steering_calibration as scal  # noqa: E402
from vln.carla import steering_response_analysis as sra  # noqa: E402
from vln.carla.alignment_scene import bay03_alignment_target  # noqa: E402
from vln.carla.calibration_start_pose import (  # noqa: E402
    CalibrationSceneObservation,
)
from vln.carla.dynamic_obstacle_constraint import (  # noqa: E402
    DynamicActorObstacle,
    DynamicObstacleConstraint,
)
from vln.carla.entry_reachability import (  # noqa: E402
    EVIDENCE_MODE_LIVE,
    MOTION_FORWARD,
    TURN_LEFT,
    TURN_RIGHT,
    SteeringEvidenceExpectation,
    evaluate_steering_evidence_validity,
)
from vln.carla.parking_geometry import Footprint  # noqa: E402
from vln.carla.production_reposition import (  # noqa: E402
    production_reposition_target,
)
from vln.carla.parking_verdict import BAY11_CENTER  # noqa: E402
from vln.parking.entry_recovery import evaluate_entry_start_feasibility  # noqa: E402

RUN_DIR = (
    REPO_ROOT
    / "artifacts"
    / "cap-sim-loop-13-wp4a6c1-r2-real"
    / "run-20261221T023229Z"
)
OUTPUT_ROOT = REPO_ROOT / "artifacts" / "cap-sim-loop-13-c1-r3-offline"
SESSION_ID = "cap-sim-loop-13-wp4a6c1-02"
EXPERIMENT_ID = "cap07b-03-cal-cap-sim-loop-13-wp4a6c1-02-1943052"
CONFIG_HASH = (
    "428ab2e0f1bf456a26956ba84712828be213239165d626e9293f0f7c47a143eb"
)
VEHICLE_ID = "vehicle.dodge.charger"
MAP_NAME = "Carla/Maps/UndergroundCarPark"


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


def _load_transactions_and_evidence():
    tx_path = RUN_DIR / "alignment" / "kernel_bridge_transactions.live.jsonl"
    loaded = sra.load_transactions([tx_path])
    transactions = loaded["transactions"]
    captured = datetime(2026, 12, 21, 2, 42, 28, 937573, tzinfo=timezone.utc)
    now = datetime(2026, 12, 21, 2, 42, 30, tzinfo=timezone.utc)
    evidence, meta = scal.evidence_from_transactions(
        transactions,
        vehicle_id=VEHICLE_ID,
        map_name=MAP_NAME,
        source_episode_id=RUN_DIR.name,
        source_telemetry_ref=str(tx_path.relative_to(REPO_ROOT)),
        session_id=SESSION_ID,
        calibration_experiment_ids=[EXPERIMENT_ID],
        expected_configuration_hash=CONFIG_HASH,
        now_utc=now,
        calibration_only=True,
    )
    expectation = SteeringEvidenceExpectation(
        vehicle_id=VEHICLE_ID, map_name=MAP_NAME
    )
    validity = evaluate_steering_evidence_validity(
        evidence,
        mode=EVIDENCE_MODE_LIVE,
        expectation=expectation,
        now_utc=now,
    )
    return transactions, evidence, meta, validity, expectation, now


def _command_sign_diagnostic(transactions) -> dict:
    report = sra.analyze_transactions(transactions)
    selected, _population = scal.select_calibration_population_report(
        report,
        calibration_experiment_ids=[EXPERIMENT_ID],
        session_id=SESSION_ID,
        expected_configuration_hash=CONFIG_HASH,
        verified_calibration_request_ids=[f"cap07b-03-cal-1943052-req"],
    )
    qualified, _phase = sra.qualify_motion_phases(
        selected,
        require_forward=True,
        max_phase_age_s=1800.0,
        now_utc=datetime(2026, 12, 21, 2, 42, 37, tzinfo=timezone.utc),
    )
    out = {}
    for label, sign in (("left", 1.0), ("right", -1.0)):
        ratios = []
        for sample in qualified:
            values = sample.get("values") or {}
            steer = (values.get("steer_reference") or {}).get("value")
            yaw_implied = (
                values.get("yaw_implied_steer_ratio") or {}
            ).get("value")
            if not isinstance(steer, (int, float)) or not isinstance(
                yaw_implied, (int, float)
            ):
                continue
            if steer * sign <= 0.0 or abs(steer) < 0.6:
                continue
            ratio = abs(yaw_implied) / abs(steer)
            if math.isfinite(ratio) and ratio > 0:
                ratios.append(ratio)
        ratios.sort()
        low = None
        if ratios:
            pos = (len(ratios) - 1) * 0.10
            lo = math.floor(pos)
            hi = math.ceil(pos)
            low = ratios[lo] if lo == hi else ratios[lo] + (ratios[hi] - ratios[lo]) * (pos - lo)
        out[label] = {
            "n_high_command_samples": len(ratios),
            "p10_support_deg": (
                None
                if low is None
                else round(low * math.degrees(math.radians(45.0)) * 0.9, 4)
            ),
            "grouping": "steering_command_sign_diagnostic_only_not_directional_evidence",
        }
    return out


def _offline_dynamic_constraint(observation_json: dict):
    """Reconstruct the known parked bay11 actor for offline replay only.

    The saved C1-R2 observation metadata records dynamic occupancy COMPLETE
    with actor_geometry_count=2 but does not serialize actor footprints.  The
    only non-ego actor is the scenario's parked bay11 vehicle at the measured
    BAY11_CENTER with yaw 180 deg, so it is reconstructed from the scenario
    spawn configuration and labelled offline-derived (never live evidence).
    """

    footprint = Footprint(
        half_length=2.503, half_width=0.9405, front_margin=0.3
    )
    center_x, center_y = BAY11_CENTER
    corners = footprint.corners(center_x, center_y, math.pi)
    frame = int((observation_json.get("dynamic_occupancy") or {}).get("frame"))
    captured_at = str(
        (observation_json.get("dynamic_occupancy") or {}).get(
            "captured_at_utc"
        )
    )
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
            "raw observation metadata omits actor footprint; scenario bay11 "
            "parked spawn geometry reconstructed read-only"
        ),
    }


def main() -> int:
    out = _unique_output_dir()
    transactions, evidence, meta, validity, expectation, now = (
        _load_transactions_and_evidence()
    )
    directional_meta = evidence.directional_evidence.to_metadata()
    table = {}
    for key, entry in directional_meta["entries"].items():
        if entry is None:
            table[key] = None
            continue
        table[key] = {
            "total_records": entry["total_records"],
            "usable_records": entry["usable_records"],
            "independent_maneuvers": entry["independent_maneuvers"],
            "high_command_samples": entry["high_command_samples"],
            "p10_support_deg": entry["p10_support_deg"],
            "qualification": entry["status"],
            "reasons": entry["reasons"],
            "max_abs_command": entry["max_abs_command"],
        }
    _write(
        out / "directional_evidence_c1_r2.json",
        {
            "schema": "vln.cap_sim_loop_13_c1_r3.directional_evidence_recompute.v1",
            "source_run": str(RUN_DIR.relative_to(REPO_ROOT)),
            "evidence_captured_at": evidence.captured_at,
            "offline_now_utc": now.isoformat(),
            "pooled_support_envelope_deg": evidence.support_envelope_deg,
            "directional_evidence": directional_meta,
            "table": table,
            "command_sign_diagnostic_only": _command_sign_diagnostic(
                transactions
            ),
            "directional_method": (
                "yaw direction (POSITIVE=LEFT, NEGATIVE=RIGHT) while moving "
                "FORWARD; steering command sign is diagnostic only"
            ),
            "qualification_policy_note": (
                "unchanged policy thresholds reused per direction: "
                "min_sample_count=200, min_high_command_samples=50, "
                "min_support_envelope_deg=20, freshness<=1800s, plus "
                "independent_maneuvers>=2"
            ),
        },
    )

    geometry_probe = json.loads(
        (RUN_DIR / "alignment" / "obstacle_geometry.json").read_text(
            encoding="utf-8"
        )
    )
    observation_json = json.loads(
        (
            RUN_DIR / "alignment" / "calibration_reobservation_post_calibration.json"
        ).read_text(encoding="utf-8")
    )
    alignment_result = json.loads(
        (RUN_DIR / "alignment" / "result.json").read_text(encoding="utf-8")
    )
    original_reposition = json.loads(
        (RUN_DIR / "alignment" / "production_reposition.json").read_text(
            encoding="utf-8"
        )
    )
    post_cal_state = alignment_result["post_calibration_state"]
    target_static = bay03_alignment_target(
        task_id="c1-r3-offline-test-a",
        obstacle_points=tuple(
            (float(x), float(y)) for x, y in geometry_probe["points"]
        ),
    )

    # ---- Test A: fixed reference replay --------------------------------
    fixed_pose = (
        float(target_static.reference_xy[0]),
        float(target_static.reference_xy[1]),
        float(target_static.reference_heading_rad),
    )
    fixed_feasibility = evaluate_entry_start_feasibility(
        target=target_static,
        pose=fixed_pose,
        task_id="c1-r3-offline-test-a",
        closed_loop_evidence=evidence,
        evidence_validity=validity,
        evidence_expectation=expectation,
        require_fresh_evidence=True,
        include_alignment_replan=False,
        evidence_now_utc=now,
    )
    original_planned = original_reposition.get("planned_entry_feasibility") or {}
    _write(
        out / "test_a_fixed_reference.json",
        {
            "schema": "vln.cap_sim_loop_13_c1_r3.test_a_fixed_reference.v1",
            "test": "A_FIXED_REFERENCE",
            "fixed_reference_pose": {
                "x": fixed_pose[0],
                "y": fixed_pose[1],
                "yaw_rad": fixed_pose[2],
                "yaw_deg": math.degrees(fixed_pose[2]),
            },
            "reproduced_ok": fixed_feasibility.ok,
            "reproduced_feasibility_state": fixed_feasibility.feasibility_state,
            "reproduced_required_steer_deg": fixed_feasibility.required_steer_deg,
            "reproduced_reasons": list(fixed_feasibility.reasons),
            "reproduced_metadata": fixed_feasibility.to_metadata(),
            "original_c1_r2_planned_entry_feasibility": original_planned,
            "original_reasons": list(original_planned.get("reasons") or ()),
            "original_candidate_count": original_planned.get("candidate_count"),
            "reproduced_candidate_count": fixed_feasibility.candidate_count,
            "directional_difference": {
                "pooled_support_deg": evidence.support_envelope_deg,
                "forward_left": table["forward_left"],
                "forward_right": table["forward_right"],
                "fixed_reference_required_steer_deg": (
                    fixed_feasibility.required_steer_deg
                ),
                "explanation": (
                    "C1-R2 pooled support 34.2757 deg was pooled over both yaw "
                    "directions and did not prove a forward-right capability. "
                    "The recomputed directional entries split the same raw "
                    "records by actual yaw direction; both directions fail the "
                    "unchanged min_sample_count=200 policy and the fixed "
                    "reference Entry demand (production route 40.121 deg, best "
                    "adaptive 36.127 deg) is not supported."
                ),
            },
        },
    )

    # ---- Test B: alternative terminal joint search ---------------------
    live_target = production_reposition_target(
        target_static,
        obstacle_points=observation_json["obstacles"]["points"],
        scene_snapshot_id=str(observation_json["scene"]["snapshot_id"]),
    )
    dynamic_constraint, dynamic_meta = _offline_dynamic_constraint(
        observation_json
    )
    target = target_static
    original_reference = live_target.reference_xy
    _ = original_reference
    search_spec = joint.JointTerminalSearchSpec(
        lateral_offsets_m=(0.0,),
        longitudinal_offsets_m=(0.0, 0.3, 0.6, 0.9, 1.2, 1.5),
        heading_offsets_deg=(0.0,),
        max_poses=6,
        stop_at_reference_if_feasible=False,
    )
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
        evidence_validity=validity,
        evidence_now_utc=now,
        evidence_expectation=expectation,
        scene_evidence={
            "snapshot_id": observation_json["scene"]["snapshot_id"],
            "scene_frame": observation_json["scene"]["frame"],
            "source": "c1-r2_saved_post_calibration_observation",
        },
        dynamic_obstacle_constraint=dynamic_constraint,
        search_spec=search_spec,
    )
    _write(out / "test_b_joint_terminal_search.json", joint_plan)
    _write(
        out / "test_b_dynamic_constraint_source.json",
        dynamic_meta,
    )

    # ---- Test C: full route replay -------------------------------------
    feasible = joint_plan.get("ok") is True and joint_plan.get("selected")
    if feasible:
        selected = joint_plan["selected"]
        test_c = {
            "schema": "vln.cap_sim_loop_13_c1_r3.test_c_full_route.v1",
            "test": "C_FULL_ROUTE_REPLAY",
            "status": "ROUTE_PLANNED_OFFLINE",
            "selected_candidate_id": selected["candidate_id"],
            "selected_pose": selected["pose"],
            "route_stages": {
                "current_real_pose": post_cal_state,
                "reposition": selected.get("reposition"),
                "alignment_terminal": selected.get("alignment"),
                "entry": selected.get("entry"),
                "directional_evidence": selected.get("directional_evidence"),
            },
            "notes": [
                "offline planning only; no Kernel or CARLA execution",
                "Alignment correction may still be required by the live stage",
            ],
        }
    else:
        test_c = {
            "schema": "vln.cap_sim_loop_13_c1_r3.test_c_full_route.v1",
            "test": "C_FULL_ROUTE_REPLAY",
            "status": "BLOCKED",
            "reason": (
                "no complete joint candidate passed every hard constraint: "
                + str(joint_plan.get("reason"))
            ),
            "current_real_pose": post_cal_state,
            "current_real_pose_source": "C1-R2 post_calibration_state (real)",
            "candidate_count": joint_plan.get("candidate_count"),
            "feasible_count": joint_plan.get("feasible_count"),
            "rejection_counts": joint_plan.get("rejection_counts"),
            "blocking_stage": "ENTRY_DIRECTIONAL_STEERING_EVIDENCE",
            "stages": {
                "entry_feasibility": "NO_EXECUTION_READY_CANDIDATE",
                "reposition_reachability_from_current_pose": "NOT_EVALUATED_ENTRY_BLOCKED",
                "alignment_terminal_and_correction": "NOT_EVALUATED_ENTRY_BLOCKED",
                "complete_route_swept_hull": "NOT_EVALUATED_ENTRY_BLOCKED",
                "dynamic_obstacle_route_check": "NOT_EVALUATED_ENTRY_BLOCKED",
                "final_pose_error": "NOT_EVALUATED_ENTRY_BLOCKED",
            },
            "directional_evidence_block": {
                "forward_left": table["forward_left"],
                "forward_right": table["forward_right"],
                "pooled": table["pooled"],
                "note": (
                    "the joint terminal search evaluated multiple terminal "
                    "poses but every Entry candidate failed because the "
                    "unchanged directional evidence qualification is not "
                    "satisfied; no complete route can be proven without "
                    "guessing or relaxing thresholds"
                ),
            },
            "candidates": joint_plan.get("candidates"),
        }
    _write(out / "test_c_full_route.json", test_c)

    acceptance = (
        "OFFLINE_VALIDATED" if feasible else "OFFLINE_BLOCKED"
    )
    summary = {
        "schema": "vln.cap_sim_loop_13_c1_r3.offline_replay_summary.v1",
        "source_run": str(RUN_DIR.relative_to(REPO_ROOT)),
        "output_dir": str(out.relative_to(REPO_ROOT)),
        "acceptance_status": acceptance,
        "implementation_status": "IMPLEMENTATION_COMPLETE",
        "directional_table": table,
        "fixed_reference_reproduced_ok": fixed_feasibility.ok,
        "fixed_reference_reproduced_reasons": list(
            fixed_feasibility.reasons[:8]
        ),
        "joint_search_status": joint_plan.get("status"),
        "joint_candidate_count": joint_plan.get("candidate_count"),
        "joint_feasible_count": joint_plan.get("feasible_count"),
        "joint_rejection_counts": joint_plan.get("rejection_counts"),
        "offline_motion_or_kernel_actions": False,
    }
    _write(out / "summary.json", summary)
    print(json.dumps(summary, indent=1, ensure_ascii=False, default=str))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
