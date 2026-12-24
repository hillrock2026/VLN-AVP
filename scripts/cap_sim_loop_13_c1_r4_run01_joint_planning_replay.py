"""CAP-SIM-LOOP-13-C1-R4 RUN-01 offline joint planning replay after stop.

Uses only the real fresh post-staging observation, the real stopped Ego pose
from the calibration transaction and the independently recalculated partial
telemetry evidence. No motion, Kernel session or permit is created.
"""

from __future__ import annotations

import json
import math
import sys
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

from vln.carla import joint_terminal_planning as joint  # noqa: E402
from vln.carla import steering_response_analysis as sra  # noqa: E402
from vln.carla import steering_calibration as scal  # noqa: E402
from vln.carla.alignment_scene import bay03_alignment_target  # noqa: E402
from vln.carla.dynamic_obstacle_constraint import (  # noqa: E402
    DynamicActorObstacle,
    DynamicObstacleConstraint,
)
from vln.carla.entry_reachability import (  # noqa: E402
    ClosedLoopEvidence,
    EVIDENCE_MODE_LIVE,
    EVIDENCE_QUALITY_REAL,
    SteeringEvidenceExpectation,
    directional_evidence_from_samples,
    evaluate_steering_evidence_validity,
)
from vln.carla.parking_geometry import Footprint  # noqa: E402
from vln.carla.parking_verdict import BAY11_CENTER  # noqa: E402
from vln.carla.production_reposition import (  # noqa: E402
    plan_production_reposition,
)

RUN_DIR = (
    REPO_ROOT
    / "artifacts"
    / "cap-sim-loop-13-c1-r4-run-01"
    / "run-20261221T145321Z"
)
ALIGN = RUN_DIR / "alignment"
TX_PATH = ALIGN / "kernel_bridge_transactions.jsonl"
VEHICLE_ID = "vehicle.dodge.charger"
MAP_NAME = "Carla/Maps/UndergroundCarPark"


def _write(path: Path, payload) -> None:
    path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False, default=str),
        encoding="utf-8",
    )


def _partial_evidence(now: datetime):
    txs = [
        json.loads(line)
        for line in TX_PATH.open(encoding="utf-8")
        if line.strip()
    ]
    cal = [
        t
        for t in txs
        if str(t.get("request_id", "")) == "cap07b-03-cal-1944521-req"
    ]
    report = sra.analyze_transactions(cal, source_files=[str(TX_PATH)])
    qualified, phase_audit = sra.qualify_motion_phases(
        report, require_forward=True, max_phase_age_s=1800.0, now_utc=now
    )
    directional = directional_evidence_from_samples(
        qualified,
        now_utc=now,
        source_id="paired_telemetry_analysis",
        source_episode_id=RUN_DIR.name,
        source_telemetry_ref=str(TX_PATH),
        min_high_command=0.6,
    )
    ratios: list[float] = []
    speeds: list[float] = []
    commands: list[float] = []
    for sample in qualified:
        values = sample.get("values") or {}
        steer = (values.get("steer_reference") or {}).get("value")
        yaw_implied = (values.get("yaw_implied_steer_ratio") or {}).get(
            "value"
        )
        if (
            isinstance(steer, (int, float))
            and isinstance(yaw_implied, (int, float))
            and abs(steer) > 1e-9
        ):
            ratio = abs(yaw_implied) / abs(steer)
            if ratio > 0:
                ratios.append(ratio)
            commands.append(abs(steer))
        speed = (values.get("speed_horizontal_pre_mps") or {}).get("value")
        if isinstance(speed, (int, float)):
            speeds.append(float(speed))
    ratios.sort()
    low = sra.quantile(ratios, 0.10) or 0.0
    median = sra.quantile(ratios, 0.50) or 0.0
    high = sra.quantile(ratios, 0.90) or 0.0
    evidence = ClosedLoopEvidence(
        source_id="paired_telemetry_analysis",
        provenance=(str(TX_PATH),),
        quality=EVIDENCE_QUALITY_REAL,
        vehicle=VEHICLE_ID,
        map_name=MAP_NAME,
        speed_range_mps=(
            min(speeds) if speeds else 0.0,
            max(speeds) if speeds else 0.0,
        ),
        sample_count=len(ratios),
        high_command_sample_count=sum(
            1 for value in commands if value >= 0.6
        ),
        response_ratio_low=low,
        response_ratio_median=median,
        response_ratio_high=high,
        max_observed_command=max(commands) if commands else 0.0,
        notes=(
            "fresh partial C1-R4 RUN-01 raw telemetry; calibration "
            "safety-stopped at cal_s3 ground_too_high"
        ),
        scope_notes="partial run only; not live eligible",
        captured_at=max(
            str((sample.get("provenance") or {}).get("received_utc") or "")
            for sample in qualified
        ),
        source_episode_id=RUN_DIR.name,
        source_telemetry_ref=str(TX_PATH),
        measurement_method="paired_telemetry_analysis",
        support_envelope_deg=low * 45.0 * 0.9,
        directional_evidence=directional,
    )
    validity = evaluate_steering_evidence_validity(
        evidence,
        mode=EVIDENCE_MODE_LIVE,
        expectation=SteeringEvidenceExpectation(
            vehicle_id=VEHICLE_ID, map_name=MAP_NAME
        ),
        now_utc=now,
    )
    return evidence, validity, phase_audit


def _offline_dynamic_constraint(observation: dict, actor_id: str):
    footprint = Footprint(
        half_length=2.503, half_width=0.9405, front_margin=0.3
    )
    cx, cy = BAY11_CENTER
    corners = footprint.corners(cx, cy, math.pi)
    meta = observation.get("dynamic_occupancy") or {}
    frame = int(meta.get("frame") or 0)
    captured = str(meta.get("captured_at_utc") or "")
    actor = DynamicActorObstacle(
        actor_id=str(actor_id),
        type_id=VEHICLE_ID,
        role_name="vln_cap07a_parked_bay11",
        kind="VEHICLE",
        footprint_xy_m=tuple((float(x), float(y)) for x, y in corners),
        world_aabb_m={
            "center_m": [cx, cy],
            "x_span_m": 1.9,
            "y_span_m": 5.1,
            "z_span_m": 1.6,
        },
        world_location_m=[cx, cy, 6.7],
        world_rotation_deg=[0.0, 0.0, 180.0],
        linear_velocity_mps=[0.0, 0.0, 0.0],
        angular_velocity_deg_s=[0.0, 0.0, 0.0],
        frame=frame,
        captured_at_utc=captured,
        geometry_ref=f"actor:{actor_id}",
        geometry_complete=True,
        semantic_hit_count=0,
    )
    return DynamicObstacleConstraint(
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
        captured_at_utc=captured,
        attribution_state_counts={},
        attribution_classification_counts={},
        unresolved_cell_count=0,
        evidence_reasons=(),
        trusted=True,
    )


def main() -> int:
    now = datetime.now(timezone.utc)
    observation = json.loads(
        (ALIGN / "calibration_reobservation_post_staging.json").read_text(
            encoding="utf-8"
        )
    )
    result = json.loads((RUN_DIR / "result.json").read_text(encoding="utf-8"))
    txs = [
        json.loads(line)
        for line in TX_PATH.open(encoding="utf-8")
        if line.strip()
    ]
    tx = next(
        t
        for t in txs
        if str(t.get("request_id", "")) == "cap07b-03-cal-1944521-req"
    )
    post_full = tx["vehicle"]["post_full"]
    current_state = {
        "x": float(post_full["x"]),
        "y": float(post_full["y"]),
        "yaw_rad": float(post_full["yaw_rad"]),
        "yaw_deg": float(post_full["yaw_deg"]),
        "z": float(post_full.get("z", 5.79)),
        "speed": float(post_full.get("speed", 0.0)),
        "frame": post_full.get("frame"),
        "sim_time": post_full.get("sim_time"),
    }
    evidence, validity, phase_audit = _partial_evidence(now)
    target = bay03_alignment_target(
        task_id="c1-r4-run01-planning",
        obstacle_points=tuple(
            (float(x), float(y))
            for x, y in observation["obstacles"]["points"]
        ),
    )
    parked = result.get("parked_obstacle") or {}
    dynamic_constraint = _offline_dynamic_constraint(
        observation, str(parked.get("actor_id") or "1060")
    )
    spec = joint.JointTerminalSearchSpec(
        max_poses=1, adaptive_refinement=False
    )
    plan = joint.plan_joint_terminal(
        current_pose=(
            current_state["x"],
            current_state["y"],
            current_state["yaw_rad"],
        ),
        current_state=current_state,
        start_source="fresh_carla_read_after_calibration_stop",
        target=target,
        steering_evidence=evidence,
        evidence_validity=validity,
        evidence_now_utc=now,
        evidence_expectation=SteeringEvidenceExpectation(
            vehicle_id=VEHICLE_ID, map_name=MAP_NAME
        ),
        scene_evidence={
            "snapshot_id": observation["scene"]["snapshot_id"],
            "scene_frame": observation["scene"]["frame"],
            "captured_at_utc": observation["scene"]["captured_at_utc"],
            "source": "real_run01_post_staging_reobservation",
        },
        dynamic_obstacle_constraint=dynamic_constraint,
        search_spec=spec,
        entry_evaluator=None,
        reposition_planner=plan_production_reposition,
    )
    metadata = {
        "schema": (
            "vln.cap_sim_loop_13_c1_r4.run01_joint_planning_replay.v1"
        ),
        "calibration_complete": False,
        "planning_replay_only": True,
        "bounded_replay_note": (
            "calibration stopped early (ground_too_high); this is a bounded "
            "3-pose offline replay for dimension/rejection evidence only, "
            "not an execution-authorized live planning pass"
        ),
        "motion_or_kernel_actions_performed": False,
        "current_state": current_state,
        "current_state_source": (
            "real calibration transaction post_full stop state"
        ),
        "scene_observation_source": (
            "real calibration_reobservation_post_staging.json "
            "(fresh live scene before calibration motion)"
        ),
        "partial_evidence_validity": validity.to_metadata(),
        "phase_audit": {
            "qualified_samples": phase_audit.get("qualified_samples"),
            "exclusion_counts": phase_audit.get("exclusion_counts"),
        },
        "joint_plan": plan,
    }
    _write(ALIGN / "joint_terminal_plan_after_stop.json", metadata)
    print(
        json.dumps(
            {
                "status": plan.get("status"),
                "ok": plan.get("ok"),
                "planning_ok": plan.get("planning_ok"),
                "candidate_count": plan.get("candidate_count"),
                "planning_feasible_count": plan.get("planning_feasible_count"),
                "geometric_feasible_count": plan.get(
                    "geometric_feasible_count"
                ),
                "physical_feasible_count": plan.get(
                    "physical_feasible_count"
                ),
                "directional_feasible_count": plan.get(
                    "directional_feasible_count"
                ),
                "evidence_sufficient_count": plan.get(
                    "evidence_sufficient_count"
                ),
                "execution_authorized_count": plan.get(
                    "execution_authorized_count"
                ),
                "rejection_counts": plan.get("rejection_counts"),
                "out": str(ALIGN / "joint_terminal_plan_after_stop.json"),
            },
            ensure_ascii=False,
            indent=1,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
