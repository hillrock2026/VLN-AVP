"""Phase D: held-out validation and development acceptance.

Validation compares a generated candidate against archived trajectories that
were not used for discovery. It is an offline replay comparison: it proves the
learned specification explains held-out motion and that its safety gates were
not relaxed. It does not prove that the profile can be executed in a new scene,
so an accepted candidate is explicitly *not* production-ready.
"""

from __future__ import annotations

from typing import Any, Iterable, Mapping, Optional

from .analysis import cluster_analyses
from .discovery import analysis_metrics
from .expressions import ExpressionError, evaluate_condition, evaluate_expression
from .generation import PRODUCTION_SAFETY_GATES
from .interpreter import (
    PROFILE_STATUS_READY,
    build_variables,
    resolve_profile,
)
from .schema import SCHEMA_VALIDATION, sha256_payload, utc_now

MIN_VALIDATION_CLUSTERS = 2

#: Collision-evidence outcomes. Only a well-formed record may be read as
#: "no collision happened"; an absent or malformed record is never silently
#: treated as zero collisions.
COLLISION_EVIDENCE_CLEAR = "COMPLETE_NO_COLLISION"
COLLISION_EVIDENCE_COLLISION = "COMPLETE_COLLISION"
COLLISION_EVIDENCE_MISSING = "MISSING"
COLLISION_EVIDENCE_UNVERIFIABLE = "UNVERIFIABLE"
_VERIFIABLE_COLLISION_EVIDENCE = {
    COLLISION_EVIDENCE_CLEAR,
    COLLISION_EVIDENCE_COLLISION,
}

#: Tolerances describe how far a held-out execution may depart from the
#: profile before the behaviour is considered a different pattern. They are
#: comparison tolerances, not motion-safety gates.
TOLERANCES = {
    "arc1_turn_deg": 12.0,
    "arc2_turn_deg": 10.0,
    "arc1_length_m": 0.60,
    "arc2_length_m": 0.75,
    "coarse_turn_deg": 12.0,
    "coarse_path_length_m": 1.25,
    "entry_depth_fraction": 0.05,
    "cusp_cap_margin_m": 0.20,
    "speed_overshoot_mps": 0.06,
    "final_heading_deg": PRODUCTION_SAFETY_GATES["heading_tolerance_deg"],
}


def _evidence_from_analysis(analysis: Mapping[str, Any]) -> dict:
    environment = analysis.get("environment") or {}
    geometry = {
        "width_m": environment.get("bay_width_m"),
        "depth_m": environment.get("bay_depth_m"),
        "heading_deg": environment.get("target_heading_deg"),
        "entry_depth_m": (
            environment.get("bay_depth_m") * environment.get("entry_depth_fraction")
            if environment.get("bay_depth_m") is not None
            and environment.get("entry_depth_fraction") is not None
            else None
        ),
        "entry_depth_fraction": environment.get("entry_depth_fraction"),
        "center_xy_m": environment.get("geometry_center_xy_m"),
        "mouth_center_xy_m": environment.get("mouth_center_xy_m"),
        "target_pose": environment.get("target_pose"),
    }
    return {
        "bay_geometry": geometry,
        "staging_pose": environment.get("start_pose"),
        "vehicle": environment.get("vehicle"),
    }


def _check(code: str, passed: Optional[bool], detail: str, **extra: Any) -> dict:
    return {
        "code": code,
        "status": "PASS" if passed is True else ("PENDING" if passed is None else "FAIL"),
        "detail": detail,
        **extra,
    }


def _collision_evidence(outcome: Any) -> dict:
    """Classify the archived collision record without inventing a verdict.

    ``None`` from the archive means the collision list was absent or not a
    list. That is missing evidence, not proof of zero collisions. A record
    whose count is not a non-negative integer is unverifiable and likewise
    cannot support a positive validation result.
    """

    if not isinstance(outcome, Mapping) or "collision_event_count" not in outcome:
        return {
            "status": COLLISION_EVIDENCE_MISSING,
            "count": None,
            "detail": "archived outcome has no collision_event_count field",
        }
    raw = outcome.get("collision_event_count")
    if raw is None:
        return {
            "status": COLLISION_EVIDENCE_MISSING,
            "count": None,
            "detail": "archived collision record is absent",
        }
    if isinstance(raw, bool) or not isinstance(raw, int) or raw < 0:
        return {
            "status": COLLISION_EVIDENCE_UNVERIFIABLE,
            "count": None,
            "detail": f"collision_event_count is not a non-negative integer: {raw!r}",
        }
    return {
        "status": (
            COLLISION_EVIDENCE_CLEAR if raw == 0 else COLLISION_EVIDENCE_COLLISION
        ),
        "count": raw,
        "detail": f"archived collision record reports {raw} collision event(s)",
    }


def _global_checks(
    candidate: Mapping[str, Any],
    validation_clusters: list[dict],
    discovery_fingerprints: set[str],
    discovery_scene_groups: set[str],
) -> list[dict]:
    checks: list[dict] = []
    checks.append(
        _check(
            "INDEPENDENT_HELD_OUT_CLUSTERS",
            len(validation_clusters) >= MIN_VALIDATION_CLUSTERS,
            f"{len(validation_clusters)} independent held-out clusters; "
            f"at least {MIN_VALIDATION_CLUSTERS} required",
        )
    )
    validation_groups = {
        str(cluster["representative"].get("scene_group")) for cluster in validation_clusters
    }
    overlap = sorted(validation_groups & discovery_scene_groups)
    checks.append(
        _check(
            "SCENE_GROUPS_DISJOINT",
            not overlap,
            "held-out scene groups are disjoint from discovery groups",
            overlap=overlap,
        )
    )
    validation_fingerprints = {
        str(cluster["representative"].get("entry_fingerprint"))
        for cluster in validation_clusters
        if cluster["representative"].get("entry_fingerprint")
    }
    fingerprint_overlap = sorted(validation_fingerprints & discovery_fingerprints)
    checks.append(
        _check(
            "TRAJECTORIES_DISJOINT",
            not fingerprint_overlap,
            "held-out trajectory fingerprints are disjoint from discovery fingerprints",
            overlap=fingerprint_overlap,
        )
    )
    scan = candidate.get("safety_scan") or {}
    checks.append(
        _check(
            "NO_SCENE_CONSTANTS_IN_CANDIDATE",
            bool(scan.get("ok")),
            "candidate contract/parameters contain no scene ID or absolute coordinate",
            leaks=list(scan.get("leaks") or []),
        )
    )
    gates = candidate.get("safety_gates") or {}
    gate_ok = True
    gate_details = []
    for name, expected in PRODUCTION_SAFETY_GATES.items():
        payload = gates.get(name)
        value = payload.get("value") if isinstance(payload, Mapping) else payload
        matches = value is not None and abs(float(value) - float(expected)) <= 1e-9
        gate_ok = gate_ok and matches
        gate_details.append({"gate": name, "candidate": value, "production": expected, "matches": matches})
    checks.append(
        _check(
            "SAFETY_GATES_UNCHANGED",
            gate_ok,
            "every clearance/speed gate equals the existing production value",
            gates=gate_details,
        )
    )
    checks.append(
        _check(
            "PRODUCTION_NOT_AUTHORIZED",
            candidate.get("production_authorized") is False,
            "candidate cannot claim production authorization",
        )
    )
    spec = candidate.get("maneuver_spec") or {}
    expression_problems = []
    variables = {
        "bay_width_m": 2.5,
        "bay_depth_m": 10.0,
        "entry_depth_m": 5.0,
        "entry_depth_fraction": 0.5,
        "target_heading_deg": 180.0,
        "entry_heading_deg": 180.0,
        "vehicle_length_m": 5.0,
        "vehicle_width_m": 1.9,
        "vehicle_half_length_m": 2.5,
        "vehicle_half_width_m": 0.95,
        "initial_heading_offset_deg": 90.0,
        "staging_lateral_offset_m": 4.0,
    }
    parameters = spec.get("parameter_schema") or []
    for parameter in parameters:
        try:
            value = evaluate_expression(str(parameter.get("expr")), variables)
        except ExpressionError as error:
            expression_problems.append({"parameter": parameter.get("name"), "error": str(error)})
            continue
        variables[str(parameter.get("name"))] = value
    for condition in (spec.get("applicability") or {}).get("conditions", []):
        try:
            evaluate_condition(str(condition.get("expr")), variables)
        except ExpressionError as error:
            expression_problems.append({"condition": condition.get("code"), "error": str(error)})
    checks.append(
        _check(
            "EXPRESSIONS_WELL_FORMED",
            not expression_problems,
            "all generated expressions parse and evaluate in the trusted interpreter",
            problems=expression_problems,
        )
    )
    return checks


def _cluster_checks(
    candidate: Mapping[str, Any],
    cluster: Mapping[str, Any],
) -> dict:
    analysis = cluster["representative"]
    metrics = analysis_metrics(analysis)
    evidence = _evidence_from_analysis(analysis)
    resolution = resolve_profile(
        candidate["maneuver_spec"],
        build_variables(**evidence),
    )
    parameters = resolution["parameters"]
    outcome = analysis.get("outcome") or {}
    final = analysis.get("final_measurement") or {}
    checks: list[dict] = []
    checks.append(
        _check(
            "APPLICABILITY_SATISFIED",
            resolution["status"] == PROFILE_STATUS_READY,
            f"profile resolution status {resolution['status']}",
            resolution_status=resolution["status"],
            missing_evidence=resolution["missing_evidence"],
            inapplicable=resolution["inapplicable_conditions"],
        )
    )
    turns = analysis["maneuver"]["coarse"]["turn_strokes"]
    pattern_ok = (
        len(turns) >= 2
        and len(analysis["maneuver"]["terminal"]["reverse_strokes"]) >= 1
        and len(analysis["maneuver"]["terminal"]["forward_cusp_strokes"]) >= 1
    )
    checks.append(
        _check(
            "BEHAVIOR_PATTERN_PRESENT",
            pattern_ok,
            "two forward turning strokes followed by reverse/forward cusp strokes",
            coarse_turn_count=len(turns),
            reverse_strokes=len(analysis["maneuver"]["terminal"]["reverse_strokes"]),
            forward_cusp_strokes=len(analysis["maneuver"]["terminal"]["forward_cusp_strokes"]),
        )
    )
    for key in ("arc1_turn_deg", "arc2_turn_deg", "arc1_length_m", "arc2_length_m", "coarse_turn_deg", "coarse_path_length_m"):
        observed = metrics.get(key)
        predicted = parameters.get(key)
        tolerance = TOLERANCES[key]
        if observed is None or predicted is None:
            checks.append(_check(f"{key.upper()}_WITHIN_TOLERANCE", None, "observation or prediction missing"))
            continue
        error = abs(float(observed) - float(predicted))
        checks.append(
            _check(
                f"{key.upper()}_WITHIN_TOLERANCE",
                error <= tolerance,
                f"observed {observed:.3f}, predicted {predicted:.3f}, error {error:.3f} <= {tolerance}",
                observed=round(float(observed), 6),
                predicted=round(float(predicted), 6),
                error=round(error, 6),
                tolerance=tolerance,
            )
        )
    observed_fraction = metrics.get("entry_depth_fraction")
    predicted_fraction = parameters.get("entry_depth_fraction")
    fraction_error = (
        abs(float(observed_fraction) - float(predicted_fraction))
        if observed_fraction is not None and predicted_fraction is not None
        else None
    )
    checks.append(
        _check(
            "ENTRY_DEPTH_FRACTION_MATCHES",
            None if fraction_error is None else fraction_error <= TOLERANCES["entry_depth_fraction"],
            "measured target depth fraction matches the resolved profile",
            observed=observed_fraction,
            predicted=predicted_fraction,
            error=None if fraction_error is None else round(fraction_error, 6),
        )
    )
    reverse_lengths = list(metrics.get("terminal_reverse_lengths_m") or [])
    forward_lengths = list(metrics.get("terminal_forward_lengths_m") or [])
    reverse_cap = parameters.get("reverse_stroke_cap_m")
    forward_cap = parameters.get("forward_stroke_cap_m")
    second_reverse_cap = parameters.get("second_reverse_cap_m")
    second_forward_cap = parameters.get("second_forward_cap_m")
    cap_margin = TOLERANCES["cusp_cap_margin_m"]
    reverse_ok = bool(reverse_cap is not None) and all(
        value <= reverse_cap + cap_margin for value in reverse_lengths
    )
    forward_ok = bool(forward_cap is not None) and all(
        value <= forward_cap + cap_margin for value in forward_lengths
    )
    later_ok = True
    if len(reverse_lengths) > 1 and second_reverse_cap is not None:
        later_ok = later_ok and all(
            value <= second_reverse_cap + cap_margin for value in reverse_lengths[1:]
        )
    if len(forward_lengths) > 1 and second_forward_cap is not None:
        later_ok = later_ok and all(
            value <= second_forward_cap + cap_margin for value in forward_lengths[1:]
        )
    checks.append(
        _check(
            "CUSP_LENGTHS_WITHIN_CAPS",
            reverse_ok and forward_ok and later_ok,
            "observed cusp strokes stay inside the resolved caps",
            reverse_lengths=reverse_lengths,
            forward_lengths=forward_lengths,
            reverse_cap=reverse_cap,
            forward_cap=forward_cap,
        )
    )
    max_reverse = parameters.get("max_reverse_strokes")
    max_forward = parameters.get("max_forward_cusp_strokes")
    count_ok = (
        max_reverse is not None
        and max_forward is not None
        and len(reverse_lengths) <= int(max_reverse)
        and len(forward_lengths) <= int(max_forward)
    )
    checks.append(
        _check(
            "CUSP_COUNT_WITHIN_LIMIT",
            count_ok,
            "observed cusp stroke count stays inside the profile limit",
            reverse_count=len(reverse_lengths),
            forward_count=len(forward_lengths),
            max_reverse=max_reverse,
            max_forward=max_forward,
        )
    )
    observed_reverse_speed = metrics.get("terminal_reverse_max_speed_mps")
    observed_forward_speed = metrics.get("terminal_forward_max_speed_mps")
    speed_ok = (
        (observed_reverse_speed is None or observed_reverse_speed <= PRODUCTION_SAFETY_GATES["reverse_speed_cap_mps"] + TOLERANCES["speed_overshoot_mps"])
        and (observed_forward_speed is None or observed_forward_speed <= PRODUCTION_SAFETY_GATES["forward_speed_cap_mps"] + TOLERANCES["speed_overshoot_mps"])
    )
    checks.append(
        _check(
            "TERMINAL_SPEED_WITHIN_PRODUCTION_GATE",
            speed_ok,
            "observed peaks stay within the production command cap plus control overshoot",
            reverse_peak=observed_reverse_speed,
            forward_peak=observed_forward_speed,
            reverse_gate=PRODUCTION_SAFETY_GATES["reverse_speed_cap_mps"],
            forward_gate=PRODUCTION_SAFETY_GATES["forward_speed_cap_mps"],
        )
    )
    heading_error = final.get("heading_error_deg")
    checks.append(
        _check(
            "FINAL_HEADING_ERROR_WITHIN_ENTRY_TOLERANCE",
            None if heading_error is None else abs(float(heading_error)) <= TOLERANCES["final_heading_deg"],
            "final entry heading error stays inside the existing entry tolerance",
            observed=heading_error,
        )
    )
    evidence = _collision_evidence(outcome)
    evidence_verifiable = evidence["status"] in _VERIFIABLE_COLLISION_EVIDENCE
    checks.append(
        _check(
            "COLLISION_EVIDENCE_VERIFIABLE",
            True if evidence_verifiable else None,
            "collision evidence is present and well formed"
            if evidence_verifiable
            else evidence["detail"],
            evidence_status=evidence["status"],
            collision_event_count=evidence["count"],
        )
    )
    checks.append(
        _check(
            "NO_COLLISION_RECORDED",
            None if not evidence_verifiable else evidence["count"] == 0,
            "no collision event is recorded"
            if evidence["status"] == COLLISION_EVIDENCE_CLEAR
            else evidence["detail"],
            evidence_status=evidence["status"],
            collision_event_count=evidence["count"],
        )
    )
    entry_completed = outcome.get("entry_completed")
    if entry_completed is not True:
        entry_passed: Optional[bool] = False
    elif not evidence_verifiable:
        entry_passed = None
    else:
        entry_passed = evidence["count"] == 0
    checks.append(
        _check(
            "ENTRY_OUTCOME_POSITIVE",
            entry_passed,
            "held-out entry completed with verified clear collision evidence"
            if entry_passed is True
            else "held-out entry completion is not established"
            if entry_completed is not True
            else "held-out entry outcome cannot be certified from the archived evidence"
            if entry_passed is None
            else "held-out entry recorded a collision event",
            entry_status=outcome.get("entry_status"),
            entry_decision=outcome.get("entry_decision"),
            collision_evidence_status=evidence["status"],
            collision_event_count=evidence["count"],
        )
    )
    return {
        "cluster_id": cluster["cluster_id"],
        "episode_ids": list(cluster["episode_ids"]),
        "analysis_id": analysis["analysis_id"],
        "scene_group": analysis.get("scene_group"),
        "resolved_parameters": parameters,
        "profile_status": resolution["status"],
        "observations": {
            "arc1_turn_deg": metrics.get("arc1_turn_deg"),
            "arc2_turn_deg": metrics.get("arc2_turn_deg"),
            "arc1_length_m": metrics.get("arc1_length_m"),
            "arc2_length_m": metrics.get("arc2_length_m"),
            "coarse_turn_deg": metrics.get("coarse_turn_deg"),
            "coarse_path_length_m": metrics.get("coarse_path_length_m"),
            "terminal_reverse_lengths_m": reverse_lengths,
            "terminal_forward_lengths_m": forward_lengths,
            "terminal_reverse_max_speed_mps": observed_reverse_speed,
            "terminal_forward_max_speed_mps": observed_forward_speed,
            "entry_depth_fraction": observed_fraction,
            "final_distance_to_target_m": final.get("distance_to_target_m"),
            "final_heading_error_deg": heading_error,
        },
        "checks": checks,
        "collision_evidence": evidence,
        "ok": all(check["status"] == "PASS" for check in checks),
    }


def validate_candidate(
    candidate: Mapping[str, Any],
    validation_analyses: Iterable[Mapping[str, Any]],
    *,
    discovery_fingerprints: Iterable[str],
    discovery_scene_groups: Iterable[str],
    min_clusters: int = MIN_VALIDATION_CLUSTERS,
) -> dict:
    analyses = list(validation_analyses)
    valid = [item for item in analyses if item["validity"]["ok"]]
    invalid = [item for item in analyses if not item["validity"]["ok"]]
    clusters = cluster_analyses(valid)
    global_checks = _global_checks(
        candidate,
        clusters,
        set(str(item) for item in discovery_fingerprints if item),
        set(str(item) for item in discovery_scene_groups if item),
    )
    per_cluster = [_cluster_checks(candidate, cluster) for cluster in clusters]
    all_checks = list(global_checks)
    for row in per_cluster:
        all_checks.extend(row["checks"])
    ok = (
        all(check["status"] == "PASS" for check in all_checks)
        and len(clusters) >= min_clusters
    )
    pending_evidence = any(check["status"] == "PENDING" for check in all_checks)
    failed = any(check["status"] == "FAIL" for check in all_checks)
    if ok:
        status_recommendation = "ACCEPTED"
    elif failed:
        status_recommendation = "GENERATED"
    elif pending_evidence:
        status_recommendation = "PENDING_EVIDENCE"
    else:
        status_recommendation = "GENERATED"
    blockers = [
        "no authorized real-motion execution of the learned profile",
        "no held-out real execution with a different target geometry envelope",
        "no PRODUCTION_READY transition without human authorization evidence",
        "existing entry motion contract does not yet consume entry_maneuver_profile",
    ]
    report = {
        "schema": SCHEMA_VALIDATION,
        "created_at_utc": utc_now(),
        "candidate_sha256": candidate.get("candidate_sha256"),
        "skill_id": candidate.get("skill_id"),
        "version": candidate.get("version"),
        "validation_scope": "offline replay comparison against archived trajectories",
        "ok": ok,
        "status_recommendation": status_recommendation,
        "evidence_status": {
            "collision": (
                "PENDING"
                if any(
                    check["code"] == "COLLISION_EVIDENCE_VERIFIABLE"
                    and check["status"] == "PENDING"
                    for check in all_checks
                )
                else "COMPLETE"
            )
        },
        "production_ready": False,
        "production_blockers": blockers,
        "held_out": {
            "episode_count": len(analyses),
            "valid_episodes": len(valid),
            "incomplete_episodes": [
                {
                    "episode_id": item["episode_id"],
                    "reasons": list(item["validity"].get("reasons") or []),
                }
                for item in invalid
            ],
            "independent_clusters": len(clusters),
            "scene_groups": sorted(
                {str(cluster["representative"].get("scene_group")) for cluster in clusters}
            ),
        },
        "global_checks": global_checks,
        "clusters": per_cluster,
        "checks": all_checks,
        "tolerances": dict(TOLERANCES),
        "limitations": [
            "Offline comparison, not a new CARLA execution.",
            "A passing candidate is development-validated (ACCEPTED), not PRODUCTION_READY.",
            "Replay-equivalent archives are clustered and counted once.",
            "Absolute coordinate and bay-ID leakage is scanned in the candidate core, not in provenance paths.",
        ],
    }
    report["validation_sha256"] = sha256_payload(
        {
            "candidate": report["candidate_sha256"],
            "ok": report["ok"],
            "checks": report["checks"],
            "clusters": [
                {"cluster_id": row["cluster_id"], "ok": row["ok"]}
                for row in report["clusters"]
            ],
        }
    )
    return report