"""CAP-LEARN-02-04-01: behavior-scoped similarity and skill discovery.

The canonical feature records produced by :mod:`vln.learning.trajectory_skills.features`
are grouped by behaviour semantics first. A trajectory never crosses a
behaviour type, a motion class (motion / non-motion / observation), an outcome
family or an observed phase boundary. Only then is an explicit, weighted,
scale-normalised distance computed over the dimensions a behaviour actually
records.

The output is descriptive. It never registers a skill, never marks a candidate
``PRODUCTION_READY`` and never claims cross-scene generalisation from the two
real CAP-LEARN-02-02 episodes.
"""

from __future__ import annotations

import math
from itertools import combinations
from pathlib import Path
from typing import Any, Iterable, Mapping, Optional

from .features import (
    MOTION_CLASS_MOTION,
    MOTION_CLASS_NON_MOTION,
    MOTION_CLASS_OBSERVATION,
    OUTCOME_BLOCKED,
    OUTCOME_FAILED,
    OUTCOME_PARTIAL,
    OUTCOME_SAFE_STOP,
    OUTCOME_SUCCESS,
    extract_dataset_features,
)
from .schema import (
    CALC_DISCOVERY_ALGORITHM,
    CALC_DISCOVERY_VERSION,
    SCHEMA_BEHAVIOR_DISCOVERY,
    SCHEMA_BEHAVIOR_SKILL_CANDIDATES,
    numeric_envelope,
    sha256_payload,
    utc_now,
    write_json_atomic,
)

DEFAULT_MERGE_DISTANCE = 0.30

#: Normalised similarity dimensions. A ``None`` value means "not recorded";
#: the dimension is skipped for that pair and never coerced to zero.
_DIMENSION_WEIGHTS = {
    "path_length": 1.0,
    "straightness": 1.0,
    "abs_heading_change": 1.0,
    "heading_excursion": 0.75,
    "duration": 0.5,
    "lateral_ratio": 0.75,
    "max_speed": 0.75,
    "steer_mean": 1.0,
    "reverse_fraction": 0.5,
    "boundary_clearance": 0.75,
    "obstacle_clearance": 0.75,
    "bay_penetration": 0.5,
}
_AVAILABILITY_WEIGHTS = {
    "per_sample_control_availability": 0.35,
    "environment_availability": 0.25,
}
_SUBSTANTIVE_DIMENSIONS = tuple(_DIMENSION_WEIGHTS)

#: Hard incompatibility gates. They are deliberately explicit so a merge can
#: always be explained (or refused) without relying on a single scalar.
CONTROL_DIRECTION_TOLERANCE = 0.5
BOUNDARY_ENVELOPE_TOLERANCE_M = 0.5
OBSTACLE_ENVELOPE_TOLERANCE_M = 1.0

_FAILURE_FAMILIES = {OUTCOME_PARTIAL, OUTCOME_FAILED, OUTCOME_SAFE_STOP, OUTCOME_BLOCKED}

EVIDENCE_SINGLE_OBSERVATION = "SINGLE_OBSERVATION"
EVIDENCE_SINGLE_EPISODE_MULTI_TRANSACTION = "SINGLE_EPISODE_MULTI_TRANSACTION"
EVIDENCE_CROSS_EPISODE = "CROSS_EPISODE"
EVIDENCE_CROSS_EPISODE_SAME_CONTENT = "CROSS_EPISODE_SAME_CONTENT"

CONFIDENCE_LOW = "LOW"
CONFIDENCE_MEDIUM = "MEDIUM"
CONFIDENCE_HIGH = "HIGH"

CANDIDATE_DISCOVERED = "DISCOVERED"
CANDIDATE_PENDING = "PENDING_EVIDENCE"
CANDIDATE_BLOCKED = "BLOCKED"

_MIN_DISCOVERED_EPISODES = 2


class DiscoveryInputError(ValueError):
    """The canonical dataset cannot be discovered from."""


def _clamp(value: float, low: float = 0.0, high: float = 1.0) -> float:
    return max(low, min(high, value))


def _log_norm(value: Optional[float], scale: float) -> Optional[float]:
    if value is None:
        return None
    return _clamp(math.log1p(max(float(value), 0.0)) / math.log1p(scale))


def _similarity_values(feature: Mapping[str, Any]) -> dict[str, Optional[float]]:
    geometry = feature["geometry"]
    control = feature["control"]["per_sample"]
    environment = feature["environment"]["samples"]
    path = geometry.get("path_length_m")
    if path is None:
        path = geometry.get("recorded_moved_m")
    steer_mean = control["steer"]["mean"] if control.get("steer") else None
    boundary = environment["boundary_clearance_m"]["min"] if environment["boundary_clearance_m"]["available"] else None
    obstacle = environment["obstacle_clearance_m"]["min"] if environment["obstacle_clearance_m"]["available"] else None
    penetration = environment["bay_penetration_m"]["max"] if environment["bay_penetration_m"]["available"] else None
    heading_change = geometry.get("heading_change_deg")
    excursion = geometry.get("heading_excursion_deg")
    return {
        "path_length": _log_norm(path, 25.0),
        "straightness": geometry.get("straightness"),
        "abs_heading_change": None if heading_change is None else _clamp(abs(heading_change) / 180.0),
        "heading_excursion": None if excursion is None else _clamp(excursion / 180.0),
        "duration": _log_norm(geometry.get("duration_s"), 120.0),
        "lateral_ratio": geometry.get("lateral_deviation_ratio"),
        "max_speed": None if geometry.get("max_speed_mps") is None else _clamp(geometry["max_speed_mps"] / 1.0),
        "steer_mean": None if steer_mean is None else _clamp(steer_mean, -1.0, 1.0),
        "reverse_fraction": geometry.get("reverse_fraction"),
        "boundary_clearance": None if boundary is None else _clamp(boundary / 2.0),
        "obstacle_clearance": None if obstacle is None else _clamp(obstacle / 5.0),
        "bay_penetration": None if penetration is None else _clamp(penetration / 2.0),
    }


def _availability(feature: Mapping[str, Any]) -> dict[str, float]:
    return {
        "per_sample_control_availability": 1.0
        if feature["control"]["per_sample"]["available"]
        else 0.0,
        "environment_availability": 1.0
        if feature["environment"]["evidence_present"]
        else 0.0,
    }


def _control_mean(feature: Mapping[str, Any]) -> Optional[float]:
    control = feature["control"]["per_sample"]
    if not control["available"] or not control.get("steer"):
        return None
    return control["steer"]["mean"]


def _boundary_min(feature: Mapping[str, Any]) -> Optional[float]:
    entry = feature["environment"]["samples"]["boundary_clearance_m"]
    return entry["min"] if entry["available"] else None


def _obstacle_min(feature: Mapping[str, Any]) -> Optional[float]:
    entry = feature["environment"]["samples"]["obstacle_clearance_m"]
    return entry["min"] if entry["available"] else None


def compatibility_blockers(first: Mapping[str, Any], second: Mapping[str, Any]) -> list[str]:
    """Return the hard gates that forbid grouping two behaviours."""

    blockers: list[str] = []
    if first["identity"]["behavior_type"] != second["identity"]["behavior_type"]:
        blockers.append("behavior_type_mismatch")
    if first["motion_class"] != second["motion_class"]:
        blockers.append("motion_class_mismatch")
    if first["execution"]["outcome_family"] != second["execution"]["outcome_family"]:
        blockers.append("outcome_family_mismatch")
    phase_a = first["identity"]["phase"]
    phase_b = second["identity"]["phase"]
    if phase_a is not None and phase_b is not None and phase_a != phase_b:
        blockers.append("phase_mismatch")
    steer_a, steer_b = _control_mean(first), _control_mean(second)
    if steer_a is not None and steer_b is not None and abs(steer_a - steer_b) > CONTROL_DIRECTION_TOLERANCE:
        blockers.append("control_input_mismatch")
    boundary_a, boundary_b = _boundary_min(first), _boundary_min(second)
    if (
        boundary_a is not None
        and boundary_b is not None
        and abs(boundary_a - boundary_b) > BOUNDARY_ENVELOPE_TOLERANCE_M
    ):
        blockers.append("boundary_envelope_mismatch")
    obstacle_a, obstacle_b = _obstacle_min(first), _obstacle_min(second)
    if (
        obstacle_a is not None
        and obstacle_b is not None
        and abs(obstacle_a - obstacle_b) > OBSTACLE_ENVELOPE_TOLERANCE_M
    ):
        blockers.append("obstacle_envelope_mismatch")
    return blockers


def pair_distance(first: Mapping[str, Any], second: Mapping[str, Any]) -> Optional[dict]:
    """Weighted, scale-normalised distance with per-dimension contributions.

    Returns ``None`` when the two records are not comparable: either a hard
    gate fired, or they share no recorded substantive dimension. Missing
    dimensions are skipped, never treated as zero.
    """

    blockers = compatibility_blockers(first, second)
    if blockers:
        return {"distance": None, "blockers": blockers, "contributions": {}, "compared": [], "missing": []}
    values_a = _similarity_values(first)
    values_b = _similarity_values(second)
    availability_a = _availability(first)
    availability_b = _availability(second)
    contributions: dict[str, float] = {}
    compared: list[str] = []
    missing: list[str] = []
    total_weight = 0.0
    total = 0.0
    substantive = 0
    for name in _SUBSTANTIVE_DIMENSIONS:
        value_a = values_a.get(name)
        value_b = values_b.get(name)
        if value_a is None or value_b is None:
            missing.append(name)
            continue
        weight = _DIMENSION_WEIGHTS[name]
        delta = abs(value_a - value_b)
        contribution = weight * delta * delta
        contributions[name] = round(contribution, 9)
        compared.append(name)
        substantive += 1
        total_weight += weight
        total += contribution
    for name, weight in _AVAILABILITY_WEIGHTS.items():
        delta = abs(availability_a[name] - availability_b[name])
        contribution = weight * delta * delta
        contributions[name] = round(contribution, 9)
        total_weight += weight
        total += contribution
    if substantive == 0 or total_weight <= 0.0:
        return {
            "distance": None,
            "blockers": ["no_comparable_features"],
            "contributions": contributions,
            "compared": compared,
            "missing": missing,
        }
    return {
        "distance": round(math.sqrt(total / total_weight), 9),
        "blockers": [],
        "contributions": contributions,
        "compared": compared,
        "missing": missing,
    }


def _complete_link_distance(
    cluster_a: list[Mapping[str, Any]], cluster_b: list[Mapping[str, Any]]
) -> tuple[Optional[float], list[str]]:
    worst: Optional[float] = None
    blockers: list[str] = []
    for first in cluster_a:
        for second in cluster_b:
            result = pair_distance(first, second)
            if result is None or result["distance"] is None:
                return None, result["blockers"] if result else ["no_comparable_features"]
            worst = result["distance"] if worst is None else max(worst, result["distance"])
    return worst, blockers


def _cluster_id(members: Iterable[Mapping[str, Any]]) -> str:
    return "bcl-" + sha256_payload(
        {
            "algorithm": CALC_DISCOVERY_VERSION,
            "member_ids": sorted(member["feature_id"] for member in members),
        }
    )[:16]


def _cluster_features(features: list[Mapping[str, Any]], merge_distance: float) -> list[list[Mapping[str, Any]]]:
    ordered = sorted(
        features,
        key=lambda item: (
            str(item["identity"]["behavior_type"]),
            item["motion_class"],
            str(item["identity"]["episode_id"]),
            item["identity"]["segment_index"] if item["identity"]["segment_index"] is not None else -1,
            item["feature_id"],
        ),
    )
    clusters: list[list[Mapping[str, Any]]] = [[feature] for feature in ordered]
    while True:
        best: Optional[tuple[float, str, int, int]] = None
        for left in range(len(clusters)):
            for right in range(left + 1, len(clusters)):
                if clusters[left][0]["identity"]["behavior_type"] != clusters[right][0]["identity"]["behavior_type"]:
                    continue
                if clusters[left][0]["motion_class"] != clusters[right][0]["motion_class"]:
                    continue
                distance, _ = _complete_link_distance(clusters[left], clusters[right])
                if distance is None or distance > merge_distance:
                    continue
                key = (
                    distance,
                    min(
                        min(member["feature_id"] for member in clusters[left]),
                        min(member["feature_id"] for member in clusters[right]),
                    ),
                    left,
                    right,
                )
                if best is None or key < best:
                    best = key
        if best is None:
            break
        _, _, left, right = best
        clusters[left] = clusters[left] + clusters[right]
        del clusters[right]
    return clusters


def _member_ref(feature: Mapping[str, Any]) -> dict:
    identity = feature["identity"]
    return {
        "feature_id": feature["feature_id"],
        "episode_id": identity["episode_id"],
        "episode_ref": identity["episode_ref"],
        "scene_id": identity["scene_id"],
        "behavior_type": identity["behavior_type"],
        "motion_class": feature["motion_class"],
        "phase": identity["phase"],
        "segment_index": identity["segment_index"],
        "transaction_index": identity["transaction_index"],
        "request_id": identity["request_id"],
        "trajectory_ref": feature["provenance"]["trajectory_ref"],
        "trajectory_fingerprint": feature["provenance"]["trajectory_fingerprint"],
        "trajectory_content_sha256": feature["provenance"]["trajectory_content_sha256"],
        "source_record_refs": list(feature["provenance"]["source_record_refs"]),
        "observation_refs": list(feature["provenance"]["observation_refs"]),
        "execution_outcome": feature["execution"]["execution_outcome"],
        "outcome_family": feature["execution"]["outcome_family"],
    }


def _representative(members: list[Mapping[str, Any]]) -> tuple[Mapping[str, Any], Optional[float]]:
    if len(members) == 1:
        return members[0], None
    scores: list[tuple[float, str, Mapping[str, Any]]] = []
    for member in members:
        distances: list[float] = []
        for other in members:
            if other is member:
                continue
            result = pair_distance(member, other)
            if result is None or result["distance"] is None:
                distances.append(1.0)
            else:
                distances.append(result["distance"])
        scores.append((sum(distances) / len(distances), member["feature_id"], member))
    scores.sort(key=lambda item: (item[0], item[1]))
    return scores[0][2], round(scores[0][0], 6)


def _dispersion(members: list[Mapping[str, Any]]) -> tuple[Optional[float], Optional[float]]:
    if len(members) < 2:
        return None, None
    distances: list[float] = []
    for first, second in combinations(members, 2):
        result = pair_distance(first, second)
        if result is None or result["distance"] is None:
            return None, None
        distances.append(result["distance"])
    dispersion = sum(distances) / len(distances)
    return round(dispersion, 6), round(1.0 - dispersion, 6)


def _centroid(members: list[Mapping[str, Any]]) -> dict:
    centroid: dict[str, dict] = {}
    for name in _SUBSTANTIVE_DIMENSIONS:
        values = [
            _similarity_values(member)[name]
            for member in members
            if _similarity_values(member).get(name) is not None
        ]
        if values:
            centroid[name] = {
                "count": len(values),
                "mean": round(sum(values) / len(values), 6),
                "min": round(min(values), 6),
                "max": round(max(values), 6),
                "member_count": len(members),
            }
        else:
            centroid[name] = {
                "count": 0,
                "mean": None,
                "min": None,
                "max": None,
                "member_count": len(members),
            }
    return centroid


def _feature_envelopes(members: list[Mapping[str, Any]]) -> dict:
    geometry = [member["geometry"] for member in members]
    environment = [member["environment"]["samples"] for member in members]
    metrics: dict[str, list[float]] = {
        "path_length_m": [item.get("path_length_m") for item in geometry],
        "displacement_m": [item.get("displacement_m") for item in geometry],
        "heading_change_deg": [item.get("heading_change_deg") for item in geometry],
        "duration_s": [item.get("duration_s") for item in geometry],
        "mean_speed_mps": [item.get("mean_speed_mps") for item in geometry],
        "max_speed_mps": [item.get("max_speed_mps") for item in geometry],
        "start_x_m": [item["start_pose"]["x"] if item.get("start_pose") else None for item in geometry],
        "start_y_m": [item["start_pose"]["y"] if item.get("start_pose") else None for item in geometry],
        "start_yaw_deg": [item["start_pose"]["yaw_deg"] if item.get("start_pose") else None for item in geometry],
        "end_x_m": [item["end_pose"]["x"] if item.get("end_pose") else None for item in geometry],
        "end_y_m": [item["end_pose"]["y"] if item.get("end_pose") else None for item in geometry],
        "end_yaw_deg": [item["end_pose"]["yaw_deg"] if item.get("end_pose") else None for item in geometry],
        "min_boundary_clearance_m": [
            item["boundary_clearance_m"]["min"] if item["boundary_clearance_m"]["available"] else None
            for item in environment
        ],
        "min_obstacle_clearance_m": [
            item["obstacle_clearance_m"]["min"] if item["obstacle_clearance_m"]["available"] else None
            for item in environment
        ],
        "max_bay_penetration_m": [
            item["bay_penetration_m"]["max"] if item["bay_penetration_m"]["available"] else None
            for item in environment
        ],
    }
    envelopes: dict[str, dict] = {}
    for name, values in metrics.items():
        envelope = numeric_envelope([value for value in values if value is not None])
        if envelope is not None:
            envelopes[name] = envelope
    return envelopes


def _evidence_sufficiency(members: list[Mapping[str, Any]]) -> tuple[str, dict, dict]:
    episodes = sorted({str(member["identity"]["episode_id"]) for member in members})
    transactions = sorted(
        {
            str(member["provenance"]["transaction_key"])
            for member in members
            if member["provenance"]["transaction_key"] is not None
        }
    )
    fingerprints = sorted(
        {
            str(member["provenance"]["trajectory_fingerprint"])
            for member in members
            if member["provenance"]["trajectory_fingerprint"] is not None
        }
    )
    if len(episodes) >= 2:
        if len(fingerprints) == 1:
            sufficiency = EVIDENCE_CROSS_EPISODE_SAME_CONTENT
        else:
            sufficiency = EVIDENCE_CROSS_EPISODE
    elif len(transactions) >= 2:
        sufficiency = EVIDENCE_SINGLE_EPISODE_MULTI_TRANSACTION
    else:
        sufficiency = EVIDENCE_SINGLE_OBSERVATION
    counts = {
        "episode_count": len(episodes),
        "transaction_count": len(transactions),
        "observation_count": sum(
            1 for member in members if member["provenance"]["transaction_key"] is None
        ),
        "unique_trajectory_fingerprints": len(fingerprints),
        "episode_ids": episodes,
        "transaction_keys": transactions,
        "trajectory_fingerprints": fingerprints,
    }
    return sufficiency, counts, {"episodes": episodes, "transactions": transactions}


def _cluster_limitations(
    members: list[Mapping[str, Any]], sufficiency: str, counts: Mapping[str, Any]
) -> list[str]:
    limitations: list[str] = []
    if counts["episode_count"] < _MIN_DISCOVERED_EPISODES:
        limitations.append("no_cross_episode_support")
    if len(members) == 1:
        limitations.append("single_trajectory_observation")
    if sufficiency == EVIDENCE_CROSS_EPISODE_SAME_CONTENT:
        limitations.append("cross_episode_reuses_same_trajectory_content")
    if any(member["motion_class"] != MOTION_CLASS_MOTION for member in members):
        limitations.append("non_motion_behavior_not_a_motion_skill")
    families = {member["execution"]["outcome_family"] for member in members}
    if OUTCOME_SUCCESS not in families:
        limitations.append("no_successful_execution_observed")
    if families and families <= _FAILURE_FAMILIES:
        limitations.append("failure_boundary_evidence_only")
    if not any(member["control"]["per_sample"]["available"] for member in members):
        limitations.append("per_sample_control_unavailable")
    if not any(member["environment"]["evidence_present"] for member in members):
        limitations.append("environment_evidence_unavailable")
    if len({str(member["identity"]["scene_id"]) for member in members}) <= 1:
        limitations.append("single_scene_evidence")
    if not any(
        (member["execution"]["episode_outcome"] or {}).get("parking_completed") is True
        for member in members
    ):
        limitations.append("no_parking_completion_evidence")
    if any(member["evidence_conflicts"] for member in members):
        limitations.append("recorded_evidence_conflict_present")
    return limitations


def _confidence(sufficiency: str, episode_count: int, member_count: int) -> str:
    if sufficiency != EVIDENCE_CROSS_EPISODE:
        return CONFIDENCE_LOW
    if episode_count >= 3 and member_count >= 3:
        return CONFIDENCE_HIGH
    return CONFIDENCE_MEDIUM


def _candidate_status(
    sufficiency: str, families: set[str]
) -> tuple[str, list[str]]:
    reasons: list[str] = []
    if sufficiency == EVIDENCE_CROSS_EPISODE:
        if OUTCOME_SUCCESS in families:
            return CANDIDATE_DISCOVERED, ["cross_episode_independent_episodes", "success_outcome_observed"]
        if families & _FAILURE_FAMILIES:
            return CANDIDATE_BLOCKED, ["cross_episode_failure_boundary_only"]
        return CANDIDATE_PENDING, ["cross_episode_outcome_unknown"]
    if sufficiency == EVIDENCE_CROSS_EPISODE_SAME_CONTENT:
        if families & _FAILURE_FAMILIES and OUTCOME_SUCCESS not in families:
            return CANDIDATE_BLOCKED, [
                "cross_episode_evidence_reuses_same_trajectory_content",
                "failure_boundary_only",
            ]
        reasons.append("cross_episode_evidence_reuses_same_trajectory_content")
    if sufficiency == EVIDENCE_SINGLE_EPISODE_MULTI_TRANSACTION:
        reasons.append("single_episode_multiple_transactions")
    else:
        reasons.append("single_episode_or_single_observation")
    reasons.append("cross_episode_generalization_not_established")
    return CANDIDATE_PENDING, reasons


def _candidate_parameters(members: list[Mapping[str, Any]], envelopes: Mapping[str, Any]) -> tuple[list[dict], dict]:
    parameter_names = (
        "path_length_m",
        "displacement_m",
        "heading_change_deg",
        "duration_s",
        "mean_speed_mps",
        "max_speed_mps",
        "min_boundary_clearance_m",
        "min_obstacle_clearance_m",
        "max_bay_penetration_m",
    )
    units = {
        "path_length_m": "m",
        "displacement_m": "m",
        "heading_change_deg": "deg",
        "duration_s": "s",
        "mean_speed_mps": "m/s",
        "max_speed_mps": "m/s",
        "min_boundary_clearance_m": "m",
        "min_obstacle_clearance_m": "m",
        "max_bay_penetration_m": "m",
    }
    parameterizable: list[dict] = []
    ranges: dict[str, dict] = {}
    for name in parameter_names:
        envelope = envelopes.get(name)
        if envelope is None:
            continue
        parameterizable.append(
            {
                "name": name,
                "unit": units[name],
                "available_member_count": envelope["count"],
                "member_count": len(members),
                "observed": dict(envelope),
                "source": "member_feature_values_only",
            }
        )
        ranges[name] = {
            "min": envelope["min"],
            "max": envelope["max"],
            "median": envelope["median"],
            "unit": units[name],
            "observed_member_count": envelope["count"],
            "range_from_singleton": envelope["count"] == 1,
        }
    return parameterizable, ranges


def _preconditions(members: list[Mapping[str, Any]]) -> list[dict]:
    conditions: list[dict] = []
    behavior_type = members[0]["identity"]["behavior_type"]
    conditions.append(
        {
            "kind": "behavior_type",
            "value": behavior_type,
            "evidence_count": len(members),
        }
    )
    motion_class = members[0]["motion_class"]
    conditions.append(
        {
            "kind": "motion_class",
            "value": motion_class,
            "evidence_count": sum(1 for member in members if member["motion_class"] == motion_class),
        }
    )
    phases = {member["identity"]["phase"] for member in members}
    if len(phases) == 1 and None not in phases:
        conditions.append(
            {"kind": "phase", "value": next(iter(phases)), "evidence_count": len(members)}
        )
    targets = {member["identity"]["target_id"] for member in members}
    if len(targets) == 1 and None not in targets:
        conditions.append(
            {
                "kind": "target_identity",
                "value": next(iter(targets)),
                "evidence_count": len(members),
                "scene_specific": True,
            }
        )
    control_count = sum(1 for member in members if member["control"]["per_sample"]["available"])
    if control_count:
        conditions.append(
            {
                "kind": "per_sample_control_recorded",
                "value": control_count == len(members),
                "evidence_count": control_count,
            }
        )
    start_pose_count = sum(1 for member in members if member["geometry"].get("start_pose") is not None)
    if start_pose_count:
        conditions.append(
            {
                "kind": "start_pose_recorded",
                "value": start_pose_count == len(members),
                "evidence_count": start_pose_count,
            }
        )
    return conditions


def _postconditions(members: list[Mapping[str, Any]]) -> dict:
    outcomes: dict[str, int] = {}
    episode_outcomes: dict[str, int] = {}
    parking_completed: dict[str, int] = {"true": 0, "false": 0, "unknown": 0}
    footprint_inside = 0
    for member in members:
        raw = member["execution"]["execution_outcome"]
        key = "UNKNOWN" if raw is None else str(raw)
        outcomes[key] = outcomes.get(key, 0) + 1
        episode = member["execution"]["episode_outcome"] or {}
        run_status = episode.get("runner_terminal_state") or episode.get("run_status")
        key = "UNKNOWN" if run_status is None else str(run_status)
        episode_outcomes[key] = episode_outcomes.get(key, 0) + 1
        completed = episode.get("parking_completed")
        parking_completed["true" if completed is True else "false" if completed is False else "unknown"] += 1
        footprint = member["environment"]["samples"]["footprint_inside_bay"]
        footprint_inside += footprint["true_count"]
    return {
        "outcome_counts": outcomes,
        "episode_outcome_counts": episode_outcomes,
        "parking_completed_counts": parking_completed,
        "footprint_inside_bay_true_sample_count": footprint_inside,
    }


def _safety_constraints(members: list[Mapping[str, Any]]) -> dict:
    states: set[str] = set()
    reasons: set[str] = set()
    conflicts: list[dict] = []
    unknown_fields: set[str] = set()
    boundaries: list[float] = []
    obstacles: list[float] = []
    for member in members:
        states.update(member["environment"]["recorded_safety_states"])
        reasons.update(member["environment"]["recorded_outcome_reasons"])
        unknown_fields.update(member["environment"]["unknown_fields"])
        for conflict in member["evidence_conflicts"]:
            conflicts.append({"feature_id": member["feature_id"], **conflict})
        boundary = _boundary_min(member)
        obstacle = _obstacle_min(member)
        if boundary is not None:
            boundaries.append(boundary)
        if obstacle is not None:
            obstacles.append(obstacle)
    return {
        "recorded_safety_states": sorted(states),
        "recorded_outcome_reasons": sorted(reasons),
        "min_recorded_boundary_clearance_m": round(min(boundaries), 6) if boundaries else None,
        "min_recorded_obstacle_clearance_m": round(min(obstacles), 6) if obstacles else None,
        "unknown_environment_fields": sorted(unknown_fields),
        "evidence_conflicts": conflicts,
        "failure_boundary_observed": any(
            member["execution"]["outcome_family"] in _FAILURE_FAMILIES for member in members
        ),
    }


def build_candidate(cluster: Mapping[str, Any], members: list[Mapping[str, Any]]) -> dict:
    envelopes = cluster["feature_envelopes"]
    parameterizable, ranges = _candidate_parameters(members, envelopes)
    sufficiency = cluster["evidence"]["sufficiency"]
    families = {member["execution"]["outcome_family"] for member in members}
    status, reasons = _candidate_status(sufficiency, families)
    motion_class = cluster["motion_class"]
    if motion_class == MOTION_CLASS_MOTION:
        if OUTCOME_SUCCESS in families:
            kind = "MOTION_SKILL"
        else:
            kind = "MOTION_FAILURE_BOUNDARY"
    elif motion_class == MOTION_CLASS_OBSERVATION:
        kind = "OBSERVATION_BEHAVIOR"
    else:
        kind = "NON_MOTION_BEHAVIOR"
    promotion = status == CANDIDATE_DISCOVERED and kind == "MOTION_SKILL"
    candidate_id = "bsc-" + sha256_payload(
        {
            "cluster_id": cluster["cluster_id"],
            "behavior_type": cluster["behavior_type"],
            "algorithm": CALC_DISCOVERY_VERSION,
        }
    )[:16]
    return {
        "candidate_id": candidate_id,
        "cluster_id": cluster["cluster_id"],
        "behavior_type": cluster["behavior_type"],
        "motion_class": motion_class,
        "candidate_kind": kind,
        "status": status,
        "status_reasons": reasons,
        "promotion_eligible_for_skill_contract": promotion,
        "member_feature_refs": [
            {
                "feature_id": member["feature_id"],
                "episode_id": member["identity"]["episode_id"],
                "segment_index": member["identity"]["segment_index"],
                "transaction_index": member["identity"]["transaction_index"],
                "trajectory_ref": member["provenance"]["trajectory_ref"],
            }
            for member in members
        ],
        "parameterizable_features": parameterizable,
        "candidate_parameter_ranges": ranges,
        "possible_preconditions": _preconditions(members),
        "observed_postconditions": _postconditions(members),
        "safety_constraints_and_failure_boundaries": _safety_constraints(members),
        "execution_outcomes": {
            "raw_outcome_counts": _postconditions(members)["outcome_counts"],
            "outcome_families": sorted(families),
        },
        "supporting_episodes": cluster["evidence"]["episode_ids"],
        "supporting_transactions": cluster["evidence"]["transaction_keys"],
        "evidence": {
            "level": sufficiency,
            "confidence": cluster["evidence"]["confidence"],
            "episode_count": cluster["evidence"]["episode_count"],
            "transaction_count": cluster["evidence"]["transaction_count"],
            "observation_count": cluster["evidence"]["observation_count"],
        },
        "limitations": list(cluster["limitations"]),
        "handoff": {
            "next_task": "CAP-LEARN-02-04-02",
            "generation_api": "vln.learning.trajectory_skills.generation.generate_candidate",
            "contract_type": "vln.skills.contract.SkillContract",
            "registry": "vln.skills.registry.SkillRegistry",
            "skill_library": "vln.learning.trajectory_skills.library.LearnedSkillLibrary",
            "registration_performed": False,
            "production_ready": False,
        },
    }


def _cluster_record(cluster: list[Mapping[str, Any]]) -> tuple[dict, list[Mapping[str, Any]]]:
    members = sorted(
        cluster,
        key=lambda item: (
            str(item["identity"]["episode_id"]),
            item["identity"]["segment_index"] if item["identity"]["segment_index"] is not None else -1,
            item["feature_id"],
        ),
    )
    representative, representative_score = _representative(members)
    dispersion, similarity = _dispersion(members)
    sufficiency, evidence, _ = _evidence_sufficiency(members)
    confidence = _confidence(sufficiency, evidence["episode_count"], len(members))
    limitations = _cluster_limitations(members, sufficiency, evidence)
    families = sorted({member["execution"]["outcome_family"] for member in members})
    record = {
        "cluster_id": _cluster_id(members),
        "behavior_type": members[0]["identity"]["behavior_type"],
        "motion_class": members[0]["motion_class"],
        "member_count": len(members),
        "members": [_member_ref(member) for member in members],
        "episode_count": evidence["episode_count"],
        "transaction_count": evidence["transaction_count"],
        "observation_count": evidence["observation_count"],
        "unique_trajectory_fingerprints": evidence["unique_trajectory_fingerprints"],
        "episode_ids": evidence["episode_ids"],
        "transaction_keys": evidence["transaction_keys"],
        "outcome_families": families,
        "representative_feature_id": representative["feature_id"],
        "representative_feature": {
            "feature_id": representative["feature_id"],
            "episode_id": representative["identity"]["episode_id"],
            "path_length_m": representative["geometry"]["path_length_m"],
            "heading_change_deg": representative["geometry"]["heading_change_deg"],
            "execution_outcome": representative["execution"]["execution_outcome"],
            "outcome_family": representative["execution"]["outcome_family"],
            "mean_triangulation_distance": representative_score,
        },
        "centroid_normalized": _centroid(members),
        "feature_envelopes": _feature_envelopes(members),
        "dispersion": dispersion,
        "intra_cluster_similarity": similarity,
        "evidence": {
            "sufficiency": sufficiency,
            "confidence": confidence,
            "episode_count": evidence["episode_count"],
            "transaction_count": evidence["transaction_count"],
            "observation_count": evidence["observation_count"],
            "episode_ids": evidence["episode_ids"],
            "transaction_keys": evidence["transaction_keys"],
            "unique_trajectory_fingerprints": evidence["unique_trajectory_fingerprints"],
        },
        "limitations": limitations,
    }
    return record, members


def _behavior_summary(features: list[Mapping[str, Any]], clusters: list[dict]) -> dict:
    summary: dict[str, dict] = {}
    for feature in features:
        behavior = feature["identity"]["behavior_type"]
        entry = summary.setdefault(
            behavior,
            {
                "feature_count": 0,
                "motion_feature_count": 0,
                "non_motion_feature_count": 0,
                "observation_feature_count": 0,
                "outcome_counts": {},
                "episode_ids": set(),
                "cluster_ids": set(),
            },
        )
        entry["feature_count"] += 1
        if feature["motion_class"] == MOTION_CLASS_MOTION:
            entry["motion_feature_count"] += 1
        elif feature["motion_class"] == MOTION_CLASS_OBSERVATION:
            entry["observation_feature_count"] += 1
        else:
            entry["non_motion_feature_count"] += 1
        outcome = feature["execution"]["outcome_family"]
        entry["outcome_counts"][outcome] = entry["outcome_counts"].get(outcome, 0) + 1
        entry["episode_ids"].add(str(feature["identity"]["episode_id"]))
    for cluster in clusters:
        for behavior in {member["behavior_type"] for member in cluster["members"]}:
            summary.setdefault(
                behavior,
                {
                    "feature_count": 0,
                    "motion_feature_count": 0,
                    "non_motion_feature_count": 0,
                    "observation_feature_count": 0,
                    "outcome_counts": {},
                    "episode_ids": set(),
                    "cluster_ids": set(),
                },
            )["cluster_ids"].add(cluster["cluster_id"])
    for entry in summary.values():
        entry["episode_ids"] = sorted(entry["episode_ids"])
        entry["cluster_ids"] = sorted(entry["cluster_ids"])
    return {key: summary[key] for key in sorted(summary)}


def discover_from_dataset(dataset: Mapping[str, Any], *, merge_distance: float = DEFAULT_MERGE_DISTANCE) -> dict:
    features = list(dataset["features"])
    if not features:
        raise DiscoveryInputError("canonical dataset contains no behavior features")
    if merge_distance <= 0.0:
        raise DiscoveryInputError("merge distance must be positive")

    usable = [feature for feature in features if feature["quality"]["usable_for_similarity"]]
    ungrouped = [
        {
            "feature_id": feature["feature_id"],
            "episode_id": feature["identity"]["episode_id"],
            "behavior_type": feature["identity"]["behavior_type"],
            "reasons": feature["quality"]["issues"] or ["not_usable_for_similarity"],
            "trajectory_ref": feature["provenance"]["trajectory_ref"],
        }
        for feature in features
        if not feature["quality"]["usable_for_similarity"]
    ]
    if not usable:
        raise DiscoveryInputError("no canonical behavior is usable for similarity")

    clusters_raw = _cluster_features(usable, merge_distance)
    clusters: list[dict] = []
    members_by_cluster: dict[str, list[Mapping[str, Any]]] = {}
    for raw in clusters_raw:
        record, members = _cluster_record(raw)
        clusters.append(record)
        members_by_cluster[record["cluster_id"]] = members
    clusters.sort(key=lambda item: (item["behavior_type"], item["motion_class"], item["cluster_id"]))

    candidates = [build_candidate(cluster, members_by_cluster[cluster["cluster_id"]]) for cluster in clusters]
    candidates.sort(key=lambda item: (item["behavior_type"], item["motion_class"], item["candidate_id"]))
    for cluster in clusters:
        cluster["candidate_ids"] = [
            candidate["candidate_id"]
            for candidate in candidates
            if candidate["cluster_id"] == cluster["cluster_id"]
        ]

    status_counts: dict[str, int] = {}
    for candidate in candidates:
        status_counts[candidate["status"]] = status_counts.get(candidate["status"], 0) + 1
    family_counts: dict[str, int] = {}
    for feature in features:
        family = feature["execution"]["outcome_family"]
        family_counts[family] = family_counts.get(family, 0) + 1

    limitations: list[str] = []
    episode_ids = {str(summary["episode_id"]) for summary in dataset["episodes"]}
    scene_ids = {str(summary.get("scene_id")) for summary in dataset["episodes"]}
    if len(episode_ids) < 2:
        limitations.append("fewer_than_two_real_episodes")
    if len(scene_ids) <= 1:
        limitations.append("single_scene_family_cross_scene_generalization_unproven")
    if not any(summary["episode_outcome"].get("parking_completed") is True for summary in dataset["episodes"]):
        limitations.append("no_episode_reports_parking_completed")
    if status_counts.get(CANDIDATE_DISCOVERED, 0) == 0:
        limitations.append("no_candidate_reaches_discovered_status")
    limitations.append("discovery_is_descriptive_not_production_ready")

    return {
        "schema": SCHEMA_BEHAVIOR_DISCOVERY,
        "created_at_utc": utc_now(),
        "algorithm": CALC_DISCOVERY_ALGORITHM,
        "algorithm_version": CALC_DISCOVERY_VERSION,
        "parameters": {
            "max_merge_distance": merge_distance,
            "linkage": "complete",
            "dimension_weights": dict(_DIMENSION_WEIGHTS),
            "availability_weights": dict(_AVAILABILITY_WEIGHTS),
            "hard_gates": {
                "behavior_type_mismatch": True,
                "motion_class_mismatch": True,
                "outcome_family_mismatch": True,
                "phase_mismatch": "when both phases recorded",
                "control_direction_tolerance": CONTROL_DIRECTION_TOLERANCE,
                "boundary_envelope_tolerance_m": BOUNDARY_ENVELOPE_TOLERANCE_M,
                "obstacle_envelope_tolerance_m": OBSTACLE_ENVELOPE_TOLERANCE_M,
                "missing_values": "skipped, never zero-filled",
                "minimum_substantive_dimensions": 1,
            },
            "min_episodes_for_discovered": _MIN_DISCOVERED_EPISODES,
        },
        "input": {
            "input_root": dataset["input_root"],
            "canonical_index_schema": dataset["canonical_index_schema"],
            "dataset_sha256": dataset["dataset_sha256"],
            "episode_count": dataset["episode_count"],
            "behavior_feature_count": dataset["behavior_feature_count"],
        },
        "summary": {
            "episode_count": dataset["episode_count"],
            "behavior_feature_count": dataset["behavior_feature_count"],
            "usable_feature_count": len(usable),
            "ungrouped_feature_count": len(ungrouped),
            "cluster_count": len(clusters),
            "candidate_count": len(candidates),
            "candidate_status_counts": status_counts,
            "outcome_family_counts": family_counts,
            "behavior_summary": _behavior_summary(features, clusters),
        },
        "episodes": dataset["episodes"],
        "clusters": clusters,
        "ungrouped": ungrouped,
        "candidates": candidates,
        "limitations": limitations,
    }


def run_behavior_discovery(
    input_root: str | Path,
    output_root: str | Path,
    *,
    merge_distance: float = DEFAULT_MERGE_DISTANCE,
) -> dict:
    """Extract features, discover behaviours and write JSON artifacts."""

    output = Path(output_root).resolve()
    dataset = extract_dataset_features(input_root)
    discovery = discover_from_dataset(dataset, merge_distance=merge_distance)
    candidates = discovery.pop("candidates")

    features_payload = {
        "schema": dataset["schema"],
        "created_at_utc": utc_now(),
        "input_root": dataset["input_root"],
        "canonical_index_schema": dataset["canonical_index_schema"],
        "dataset_sha256": dataset["dataset_sha256"],
        "episode_count": dataset["episode_count"],
        "behavior_feature_count": dataset["behavior_feature_count"],
        "episodes": dataset["episodes"],
        "features": dataset["features"],
    }
    discovery_payload = dict(discovery)
    discovery_payload["candidate_ids"] = [candidate["candidate_id"] for candidate in candidates]
    candidates_payload = {
        "schema": SCHEMA_BEHAVIOR_SKILL_CANDIDATES,
        "created_at_utc": utc_now(),
        "algorithm": CALC_DISCOVERY_ALGORITHM,
        "algorithm_version": CALC_DISCOVERY_VERSION,
        "input_root": dataset["input_root"],
        "dataset_sha256": dataset["dataset_sha256"],
        "candidates": candidates,
        "limitations": [
            item
            for item in discovery["limitations"]
            if item != "discovery_is_descriptive_not_production_ready"
        ]
        + ["candidates_are_handoff_records_only; no SkillContract or registry entry was created"],
    }
    paths = {
        "features": write_json_atomic(output / "features.json", features_payload),
        "discovery": write_json_atomic(output / "discovery.json", discovery_payload),
        "candidates": write_json_atomic(output / "candidates.json", candidates_payload),
    }
    return {
        "output_root": str(output),
        "paths": {name: str(path) for name, path in paths.items()},
        "summary": discovery["summary"],
        "limitations": discovery_payload["limitations"],
    }