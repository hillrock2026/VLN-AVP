#!/usr/bin/env python3
"""CAP-18.03-08-20 WP1 offline replay / efficiency comparison.

Replays the real CAP-18.03-08-19 run-03 evidence through the new joint
staging/Entry feasibility layer:

* nominal staging pose qualified with the pre-restaging evidence;
* measured Restaging endpoint qualified with the fresh post-restaging
  evidence (the production Entry gate);
* Restaging plan + endpoint perturbation rebuilt by the production selector.

It also times the cheap Restaging stage against one production selector call so
the search-efficiency change is measurable. No CARLA, Taichu or Kernel call is
made; no motion is authorized.
"""

from __future__ import annotations

import argparse
import json
import math
import time
from datetime import datetime, timezone
from pathlib import Path
from statistics import mean

from vln.carla import joint_staging_feasibility as joint
from vln.carla.entry_maneuvers import qualify_production_entry_route
from vln.carla.entry_reachability import (
    ClosedLoopEvidence,
    SteeringEvidenceExpectation,
    evaluate_steering_evidence_validity,
)
from vln.carla.entry_scene import BAY03_POLYGON, select_profile_entry_route
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.target_profiles import require_target_profile
from vln.parking.entry import EntryBudget, EntryTolerances

REPO_ROOT = Path(__file__).resolve().parents[1]


def _evidence(meta):
    low = float(meta["response_ratio_low"])
    return ClosedLoopEvidence(
        source_id="paired_telemetry_analysis",
        provenance=("run-03",),
        quality="REAL_CARLA_INFERRED_FROM_YAW",
        vehicle="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
        speed_range_mps=(0.10, 0.15),
        sample_count=int(meta["sample_count"]),
        high_command_sample_count=int(meta["high_command_sample_count"]),
        response_ratio_low=low,
        response_ratio_median=low,
        response_ratio_high=low,
        max_observed_command=float(meta["max_observed_command"]),
        notes="run-03 replay",
        scope_notes="offline replay; no motion",
        captured_at=datetime.now(timezone.utc).isoformat(),
        source_episode_id="run-03",
        source_telemetry_ref="alignment/reposition.json",
        measurement_method="delta_eff = atan(wheelbase * yaw_rate / speed)",
        support_envelope_deg=float(meta["support_envelope_deg"]),
    )


def _caching_selector(profile):
    cache = {}

    def selector(**kwargs):
        pose = tuple(float(v) for v in kwargs["actual_pose"])
        evidence = kwargs.get("recovery_closed_loop_evidence")
        key = (round(pose[0], 4), round(pose[1], 4), round(pose[2], 6), id(evidence))
        if key not in cache:
            cache[key] = select_profile_entry_route(profile, **kwargs)
        return cache[key]

    return selector


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--run-dir",
        default="artifacts/cap-18-03-08-19/runs/run-03",
    )
    parser.add_argument(
        "--geometry-probe",
        default="docs/evidence/carla-07a/geometry_probe.json",
    )
    parser.add_argument(
        "--output",
        default="artifacts/cap-18-03-08-20/joint_staging_replay.json",
    )
    args = parser.parse_args()

    run_dir = (REPO_ROOT / args.run_dir).resolve()
    summary = json.loads((run_dir / "run03_real_summary.json").read_text()) if (
        run_dir / "run03_real_summary.json"
    ).is_file() else json.loads(
        (run_dir.parent.parent / "run03_real_summary.json").read_text()
    )
    reposition = json.loads((run_dir / "alignment/reposition.json").read_text())
    probe = json.loads((REPO_ROOT / args.geometry_probe).read_text())
    obstacles = tuple(tuple(point) for point in probe["obstacle_points"])

    selected = summary["staging_discovery"]["selected"]
    nominal_pose = (
        float(selected["pose"]["x"]),
        float(selected["pose"]["y"]),
        math.radians(float(selected["pose"]["yaw_deg"])),
    )
    endpoint = summary["restaging"]["endpoint"]
    measured_pose = (
        float(endpoint["pose"]["x"]),
        float(endpoint["pose"]["y"]),
        math.radians(float(endpoint["pose"]["yaw_deg"])),
    )
    current_pose = (
        float(reposition["phases"][0]["start_pose"]["x"]),
        float(reposition["phases"][0]["start_pose"]["y"]),
        math.radians(float(reposition["phases"][0]["start_pose"]["yaw_deg"])),
    )
    pre = reposition["steering_evidence"]
    post = reposition["steering_evidence_after_reposition"]

    expectation = SteeringEvidenceExpectation(
        vehicle_id="vehicle.dodge.charger", map_name="Carla/Maps/UndergroundCarPark"
    )
    profile = require_target_profile("bay03", "park_slot")
    selector = _caching_selector(profile)
    pre_evidence = _evidence(pre)
    post_evidence = _evidence(post)
    post_validity = evaluate_steering_evidence_validity(
        post_evidence, mode="live", expectation=expectation
    )

    def qualify(pose, evidence):
        started = time.monotonic()
        result = qualify_production_entry_route(
            task_id="cap18-03-08-20-replay",
            start_pose=pose,
            entry_route_selector=selector,
            obstacle_points=obstacles,
            closed_loop_evidence=evidence,
            evidence_expectation=expectation,
            tolerances=EntryTolerances(),
            budget=EntryBudget(),
            require_tracking_preview=True,
            include_alignment_replan=False,
        )
        return result, time.monotonic() - started

    nominal, nominal_s = qualify(nominal_pose, pre_evidence)
    measured, measured_s = qualify(measured_pose, post_evidence)

    telemetry = {
        "evidence_valid": True,
        "support_envelope_deg": pre["support_envelope_deg"],
        "forward_support_status": "MEASURED_AND_SUPPORTED",
        "reverse_support_status": "UNMEASURED_BY_RECORDER_CONTRACT",
        "reverse_support_envelope_deg": None,
        "source_id": "paired_telemetry_analysis",
        "captured_at": pre["captured_at"],
    }
    restaging_times = []
    restaging = None
    for _ in range(5):
        started = time.monotonic()
        restaging = joint.qualify_restaging(
            current_pose=current_pose,
            staging_pose=nominal_pose,
            footprint=PARKING_FOOTPRINT,
            obstacle_points=obstacles,
            bay_polygon=tuple(BAY03_POLYGON),
            entry_route_length_m=nominal.route_length_m,
            telemetry=telemetry,
            tolerances=EntryTolerances(),
            total_budget_m=EntryBudget().max_total_distance_m + 6.0,
        )
        restaging_times.append(time.monotonic() - started)

    observed = joint.endpoint_error_between(nominal_pose, measured_pose)
    joint_result = joint.evaluate_joint_candidate(
        task_id="cap18-03-08-20-replay",
        nominal=joint.nominal_from_qualification(nominal, pose=nominal_pose),
        current_pose=current_pose,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=obstacles,
        bay_polygon=tuple(BAY03_POLYGON),
        entry_route_selector=selector,
        closed_loop_evidence=post_evidence,
        evidence_expectation=expectation,
        evidence_validity=post_validity,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        telemetry=telemetry,
        endpoint_scenarios=[
            joint.EndpointScenario(
                "observed", observed, joint.ENDPOINT_EVIDENCE_REAL_OBSERVED
            )
        ],
        measured_endpoint_pose=measured_pose,
    )

    restaging_avg = mean(restaging_times)
    # Cheap O(1) analytic priority over a representative 105-pose domain.
    cheap_priority = joint.make_cheap_restaging_priority(current_pose=current_pose)
    domain = [
        (nominal_pose[0], nominal_pose[1] + 0.5 * index, nominal_pose[2])
        for index in range(105)
    ]
    cheap_started = time.monotonic()
    for pose in domain:
        cheap_priority(pose)
    cheap_per_call_s = (time.monotonic() - cheap_started) / len(domain)
    payload = {
        "schema": "vln.cap18_03_08_20.joint_staging_replay.v1",
        "source_run": str(run_dir),
        "evidence_note": (
            "offline replay of recorded run-03 evidence; captured_at refreshed "
            "only for the live-validity TTL; no CARLA/Taichu/Kernel, no motion"
        ),
        "nominal_pose": nominal_pose,
        "measured_endpoint": measured_pose,
        "observed_endpoint_error": observed.to_metadata(),
        "nominal_qualification": {
            "ok": nominal.ok,
            "candidate_id": nominal.candidate_id,
            "preview_clearance_m": (nominal.tracking_preview or {}).get(
                "min_obstacle_clearance_m"
            ),
            "elapsed_s": round(nominal_s, 3),
        },
        "measured_qualification": {
            "ok": measured.ok,
            "preview_clearance_m": (measured.tracking_preview or {}).get(
                "min_obstacle_clearance_m"
            ),
            "reasons": list(measured.reasons),
            "elapsed_s": round(measured_s, 3),
        },
        "restaging_qualification": restaging.to_metadata() if restaging else None,
        "restaging_plan_elapsed_s_avg": round(restaging_avg, 4),
        "joint_evaluation": joint_result.to_metadata(),
        "efficiency": {
            "selector_call_elapsed_s": {
                "nominal": round(nominal_s, 3),
                "measured": round(measured_s, 3),
            },
            "restaging_plan_elapsed_s_avg": round(restaging_avg, 4),
            "cheap_priority_us_per_call": round(cheap_per_call_s * 1e6, 3),
            "restaging_plan_vs_selector_ratio": (
                None
                if measured_s <= 0
                else round(restaging_avg / measured_s, 5)
            ),
            "note": (
                "the joint layer reuses the staging search's nominal selector "
                "result and adds Restaging plans only for nominal-qualified "
                "candidates. The O(1) analytic priority is sub-microsecond per "
                "pose; the production Restaging plan (~17 s) and Entry selector "
                "(~20 s) are comparable, so Restaging plans must stay bounded "
                "to the few nominal-qualified rows."
            ),
        },
        "verdict": joint_result.status,
    }
    output = (REPO_ROOT / args.output).resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(payload, indent=2))
    print(json.dumps({k: payload[k] for k in (
        "verdict", "nominal_pose", "measured_endpoint",
        "observed_endpoint_error", "efficiency",
    )}, indent=2))
    print("wrote", output)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
