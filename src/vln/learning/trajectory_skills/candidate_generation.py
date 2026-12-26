"""CAP-LEARN-02-04-02-01: discovery candidate -> Skill Contract candidate.

This module reads the CAP-LEARN-02-04-01 artifacts (``features.json``,
``discovery.json``, ``candidates.json``) and produces declarative Skill
Contract candidates that map onto the existing
:class:`vln.skills.contract.SkillContract` structure.

It deliberately does not register a skill, build a SkillGraph, grant Kernel
authorization or execute anything. Contract status is evidence-only:

* motion behaviours become ``SkillMode.MOTION`` contracts with
  ``SkillStatus.UNAVAILABLE`` and the existing ``parking.move`` Kernel
  capability name (no dispatch, no authorization);
* observation and non-motion behaviours become ``SkillMode.OBSERVE`` contracts
  with ``SkillStatus.DECLARED``; they never carry a Kernel capability.

Observed parameter ranges are descriptive. They are never promoted to
validated or safe operating ranges, and a recorded ``0.0`` clearance is kept
as a measurement, not a safety threshold.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any, Mapping, Optional

from vln.skills.contract import (
    FailureState,
    PortSpec,
    Requirement,
    SkillContract,
    SkillContractError,
    SkillMode,
    SkillStatus,
    TerminalRole,
)

from .expressions import ExpressionError, evaluate_condition, expression_names
from .features import (
    FEATURE_COLLECTION_SCHEMA,
    MOTION_CLASS_MOTION,
    MOTION_CLASS_NON_MOTION,
    MOTION_CLASS_OBSERVATION,
    OUTCOME_BLOCKED,
    OUTCOME_PARTIAL,
    OUTCOME_SAFE_STOP,
    OUTCOME_SUCCESS,
    OUTCOME_UNKNOWN,
    TRAJECTORY_INPUT_SCHEMA,
)
from .schema import (
    CONTRACT_GENERATION_ALGORITHM,
    CONTRACT_GENERATION_VERSION,
    SCHEMA_BEHAVIOR_DISCOVERY,
    SCHEMA_BEHAVIOR_SKILL_CANDIDATES,
    SCHEMA_CANDIDATE_GENERATION_REPORT,
    SCHEMA_CANONICAL_EPISODE,
    SCHEMA_CONTRACT_CANDIDATE,
    canonical_json,
    median,
    read_json,
    sha256_payload,
    utc_now,
    write_json_atomic,
)

CONTRACT_VERSION = "0.1.0"
KERNEL_CAPABILITY = "parking.move"
NEXT_TASK = "CAP-LEARN-02-04-02-02"
SOURCE_STATUSES = ("DISCOVERED", "PENDING_EVIDENCE", "BLOCKED")
GENERATION_STATUSES = ("DISCOVERED", "PENDING_EVIDENCE", "BLOCKED")

BEHAVIOR_STAGE = {
    "APPROACH": "approach",
    "ALIGNMENT": "alignment",
    "ENTRY": "entry",
    "POSE_REFINEMENT": "refinement",
    "REOBSERVATION": "observation",
    "RECOVERY": "recovery",
}

_METRIC_ACCESSORS = {
    "path_length_m": lambda feature: feature["geometry"].get("path_length_m"),
    "displacement_m": lambda feature: feature["geometry"].get("displacement_m"),
    "heading_change_deg": lambda feature: feature["geometry"].get("heading_change_deg"),
    "duration_s": lambda feature: feature["geometry"].get("duration_s"),
    "mean_speed_mps": lambda feature: feature["geometry"].get("mean_speed_mps"),
    "max_speed_mps": lambda feature: feature["geometry"].get("max_speed_mps"),
    "min_boundary_clearance_m": lambda feature: _environment_min(feature, "boundary_clearance_m"),
    "min_obstacle_clearance_m": lambda feature: _environment_min(feature, "obstacle_clearance_m"),
    "max_bay_penetration_m": lambda feature: _environment_max(feature, "bay_penetration_m"),
}
_PARAMETER_UNITS = {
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
_ENVIRONMENT_FIELDS = (
    "obstacle_clearance_m",
    "boundary_clearance_m",
    "safety_min_hit_m",
    "bay_penetration_m",
    "distance_to_slot_m",
    "heading_error_deg",
    "cross_track_m",
    "footprint_inside_bay",
)


class CandidateGenerationError(ValueError):
    """Input artifacts cannot be bound into contract candidates."""


# ----------------------------------------------------------------------
# Loading and binding
# ----------------------------------------------------------------------


def _environment_min(feature: Mapping[str, Any], name: str) -> Optional[float]:
    entry = feature["environment"]["samples"].get(name) or {}
    return entry.get("min") if entry.get("available") else None


def _environment_max(feature: Mapping[str, Any], name: str) -> Optional[float]:
    entry = feature["environment"]["samples"].get(name) or {}
    return entry.get("max") if entry.get("available") else None


def _load_artifact(path: Path, schema: str, label: str) -> dict:
    payload = read_json(path)
    if not isinstance(payload, Mapping):
        raise CandidateGenerationError(f"{label} is missing or unreadable: {path}")
    if payload.get("schema") != schema:
        raise CandidateGenerationError(
            f"{label} schema mismatch at {path}: {payload.get('schema')!r}"
        )
    return dict(payload)


def _load_episode_records(
    features: Mapping[str, Any], canonical_root: Path
) -> dict[str, dict]:
    episodes = features.get("episodes")
    if not isinstance(episodes, list) or not episodes:
        raise CandidateGenerationError("features.json has no episode summaries")
    records: dict[str, dict] = {}
    for summary in episodes:
        if not isinstance(summary, Mapping):
            raise CandidateGenerationError("features.json episode summary is not an object")
        episode_id = summary.get("episode_id")
        episode_ref = summary.get("episode_ref")
        if not isinstance(episode_id, str) or not episode_id:
            raise CandidateGenerationError("features.json episode summary has no episode_id")
        if not isinstance(episode_ref, str) or not episode_ref:
            raise CandidateGenerationError(f"episode {episode_id!r} has no episode_ref")
        path = canonical_root / episode_ref
        record = read_json(path)
        if not isinstance(record, Mapping):
            raise CandidateGenerationError(f"canonical episode is missing: {path}")
        if record.get("schema") != SCHEMA_CANONICAL_EPISODE:
            raise CandidateGenerationError(
                f"canonical episode schema mismatch at {path}: {record.get('schema')!r}"
            )
        if record.get("episode_id") != episode_id:
            raise CandidateGenerationError(
                f"episode identity mismatch at {path}: {record.get('episode_id')!r}"
            )
        records[episode_id] = dict(record)
    return records


def load_discovery_bundle(input_root: str | Path) -> dict:
    """Load and cross-check the three CAP-LEARN-02-04-01 artifacts."""

    root = Path(input_root).resolve()
    if not root.is_dir():
        raise CandidateGenerationError(f"discovery input root does not exist: {root}")
    features = _load_artifact(root / "features.json", FEATURE_COLLECTION_SCHEMA, "features.json")
    discovery = _load_artifact(root / "discovery.json", SCHEMA_BEHAVIOR_DISCOVERY, "discovery.json")
    candidates_payload = _load_artifact(
        root / "candidates.json", SCHEMA_BEHAVIOR_SKILL_CANDIDATES, "candidates.json"
    )

    feature_rows = features.get("features")
    if not isinstance(feature_rows, list) or not feature_rows:
        raise CandidateGenerationError("features.json contains no features")
    if features.get("behavior_feature_count") != len(feature_rows):
        raise CandidateGenerationError(
            "features.json behavior_feature_count does not match its feature list"
        )
    features_by_id: dict[str, dict] = {}
    for feature in feature_rows:
        if not isinstance(feature, Mapping):
            raise CandidateGenerationError("features.json feature entry is not an object")
        feature_id = feature.get("feature_id")
        if not isinstance(feature_id, str) or not feature_id:
            raise CandidateGenerationError("feature entry has no feature_id")
        if feature_id in features_by_id:
            raise CandidateGenerationError(f"duplicate feature_id {feature_id!r}")
        features_by_id[feature_id] = dict(feature)

    dataset_sha = features.get("dataset_sha256")
    if not isinstance(dataset_sha, str) or not dataset_sha:
        raise CandidateGenerationError("features.json has no dataset_sha256")
    if discovery.get("input", {}).get("dataset_sha256") != dataset_sha:
        raise CandidateGenerationError(
            "discovery.json dataset_sha256 does not match features.json"
        )
    if candidates_payload.get("dataset_sha256") != dataset_sha:
        raise CandidateGenerationError(
            "candidates.json dataset_sha256 does not match features.json"
        )

    clusters = discovery.get("clusters")
    if not isinstance(clusters, list):
        raise CandidateGenerationError("discovery.json has no cluster list")
    clusters_by_id: dict[str, dict] = {}
    for cluster in clusters:
        cluster_id = cluster.get("cluster_id") if isinstance(cluster, Mapping) else None
        if not isinstance(cluster_id, str) or not cluster_id:
            raise CandidateGenerationError("discovery cluster has no cluster_id")
        if cluster_id in clusters_by_id:
            raise CandidateGenerationError(f"duplicate cluster_id {cluster_id!r}")
        clusters_by_id[cluster_id] = dict(cluster)

    candidate_rows = candidates_payload.get("candidates")
    if not isinstance(candidate_rows, list) or not candidate_rows:
        raise CandidateGenerationError("candidates.json contains no candidates")
    candidate_ids: set[str] = set()
    for candidate in candidate_rows:
        candidate_id = candidate.get("candidate_id") if isinstance(candidate, Mapping) else None
        if not isinstance(candidate_id, str) or not candidate_id:
            raise CandidateGenerationError("candidate has no candidate_id")
        if candidate_id in candidate_ids:
            raise CandidateGenerationError(f"duplicate candidate_id {candidate_id!r}")
        candidate_ids.add(candidate_id)
    if discovery.get("summary", {}).get("candidate_count") not in (None, len(candidate_rows)):
        raise CandidateGenerationError(
            "discovery.json candidate_count does not match candidates.json"
        )

    canonical_root_raw = features.get("input_root")
    if not isinstance(canonical_root_raw, str) or not canonical_root_raw:
        raise CandidateGenerationError("features.json has no input_root")
    canonical_root = Path(canonical_root_raw)
    if not canonical_root.is_dir():
        raise CandidateGenerationError(
            f"canonical root referenced by features.json does not exist: {canonical_root}"
        )
    episode_records = _load_episode_records(features, canonical_root)
    episode_refs = {
        summary["episode_id"]: summary["episode_ref"] for summary in features["episodes"]
    }

    return {
        "root": root,
        "features_payload": features,
        "features": [features_by_id[feature_id] for feature_id in sorted(features_by_id)],
        "features_by_id": features_by_id,
        "discovery": discovery,
        "clusters_by_id": clusters_by_id,
        "candidates": [dict(item) for item in candidate_rows],
        "dataset_sha256": dataset_sha,
        "canonical_root": canonical_root,
        "episode_records": episode_records,
        "episode_refs": episode_refs,
    }


def _verify_feature(
    feature: Mapping[str, Any],
    bundle: Mapping[str, Any],
    cache: dict[str, dict],
) -> dict:
    feature_id = feature["feature_id"]
    if feature_id in cache:
        return cache[feature_id]
    errors: list[dict] = []
    warnings: list[dict] = []
    identity = feature.get("identity") or {}
    provenance = feature.get("provenance") or {}
    canonical_root = bundle["canonical_root"]
    episode_id = identity.get("episode_id")
    if episode_id not in bundle["episode_records"]:
        errors.append(
            {"code": "episode_not_found", "detail": f"feature {feature_id}: {episode_id!r}"}
        )
    else:
        record = bundle["episode_records"][episode_id]
        if identity.get("episode_ref") != bundle["episode_refs"].get(episode_id):
            errors.append(
                {
                    "code": "episode_ref_conflict",
                    "detail": f"feature {feature_id}: {identity.get('episode_ref')!r}",
                }
            )
        record_identity = record.get("identity") if isinstance(record.get("identity"), Mapping) else {}
        for name in ("scene_id", "graph_id", "target_id"):
            expected = identity.get(name)
            actual = record_identity.get(name)
            if expected is not None and actual is not None and expected != actual:
                errors.append(
                    {
                        "code": "episode_identity_conflict",
                        "detail": f"feature {feature_id} {name}: {expected!r} != {actual!r}",
                    }
                )

    trajectory_status = "NOT_APPLICABLE"
    trajectory_ref = provenance.get("trajectory_ref")
    fingerprint = provenance.get("trajectory_fingerprint")
    if trajectory_ref is None:
        if feature.get("motion_class") == MOTION_CLASS_MOTION:
            errors.append(
                {
                    "code": "motion_feature_without_trajectory",
                    "detail": f"feature {feature_id}",
                }
            )
        if fingerprint is not None:
            errors.append(
                {
                    "code": "fingerprint_without_trajectory",
                    "detail": f"feature {feature_id}",
                }
            )
    else:
        path = canonical_root / trajectory_ref
        payload = read_json(path)
        if not isinstance(payload, Mapping):
            errors.append(
                {
                    "code": "trajectory_missing",
                    "detail": f"feature {feature_id}: {path}",
                }
            )
        else:
            if payload.get("schema") != TRAJECTORY_INPUT_SCHEMA:
                errors.append(
                    {
                        "code": "trajectory_schema_mismatch",
                        "detail": f"feature {feature_id}: {payload.get('schema')!r}",
                    }
                )
            if payload.get("fingerprint") != fingerprint:
                errors.append(
                    {
                        "code": "trajectory_fingerprint_mismatch",
                        "detail": f"feature {feature_id}: {payload.get('fingerprint')!r}",
                    }
                )
            samples = payload.get("samples")
            if not isinstance(samples, list):
                errors.append(
                    {"code": "trajectory_samples_missing", "detail": f"feature {feature_id}"}
                )
            else:
                content_sha = sha256_payload(
                    {"fingerprint": payload.get("fingerprint"), "samples": samples}
                )
                if content_sha != provenance.get("trajectory_content_sha256"):
                    errors.append(
                        {
                            "code": "trajectory_content_mismatch",
                            "detail": f"feature {feature_id}",
                        }
                    )
                expected_count = (feature.get("geometry") or {}).get("sample_count")
                if expected_count is not None and expected_count != len(samples):
                    warnings.append(
                        {
                            "code": "trajectory_sample_count_differs",
                            "detail": f"feature {feature_id}: {expected_count} != {len(samples)}",
                        }
                    )
                trajectory_status = "VERIFIED"

    if feature.get("motion_class") == MOTION_CLASS_MOTION:
        if provenance.get("transaction_key") is None:
            errors.append(
                {
                    "code": "motion_feature_without_transaction_identity",
                    "detail": f"feature {feature_id}",
                }
            )
        if not provenance.get("source_record_refs"):
            errors.append(
                {
                    "code": "motion_feature_without_source_records",
                    "detail": f"feature {feature_id}",
                }
            )
    if feature.get("motion_class") == MOTION_CLASS_OBSERVATION and not provenance.get("observation_refs"):
        errors.append(
            {
                "code": "observation_without_observation_refs",
                "detail": f"feature {feature_id}",
            }
        )

    result = {
        "feature_id": feature_id,
        "episode_id": episode_id,
        "ok": not errors,
        "errors": errors,
        "warnings": warnings,
        "trajectory_status": trajectory_status,
    }
    cache[feature_id] = result
    return result


def bind_candidate(candidate: Mapping[str, Any], bundle: Mapping[str, Any], cache: dict[str, dict]) -> dict:
    """Verify one discovery candidate against features, episodes and trajectories."""

    errors: list[dict] = []
    warnings: list[dict] = []
    candidate_id = candidate.get("candidate_id")
    cluster_id = candidate.get("cluster_id")
    cluster = bundle["clusters_by_id"].get(cluster_id)
    if cluster is None:
        errors.append(
            {"code": "cluster_not_found", "detail": f"candidate {candidate_id}: {cluster_id!r}"}
        )
    else:
        cluster_candidates = cluster.get("candidate_ids")
        if isinstance(cluster_candidates, list) and candidate_id not in cluster_candidates:
            errors.append(
                {
                    "code": "candidate_not_listed_in_cluster",
                    "detail": f"candidate {candidate_id} cluster {cluster_id}",
                }
            )
    if candidate.get("status") not in SOURCE_STATUSES:
        errors.append(
            {
                "code": "invalid_source_status",
                "detail": f"candidate {candidate_id}: {candidate.get('status')!r}",
            }
        )

    refs = candidate.get("member_feature_refs")
    if not isinstance(refs, list) or not refs:
        errors.append(
            {"code": "candidate_without_members", "detail": f"candidate {candidate_id}"}
        )
        refs = []
    features: list[dict] = []
    seen: set[str] = set()
    for ref in refs:
        feature_id = ref.get("feature_id") if isinstance(ref, Mapping) else None
        if not isinstance(feature_id, str) or not feature_id:
            errors.append(
                {"code": "member_ref_without_feature_id", "detail": f"candidate {candidate_id}"}
            )
            continue
        if feature_id in seen:
            errors.append(
                {"code": "duplicate_member_ref", "detail": f"candidate {candidate_id}: {feature_id}"}
            )
            continue
        seen.add(feature_id)
        feature = bundle["features_by_id"].get(feature_id)
        if feature is None:
            errors.append(
                {"code": "member_feature_missing", "detail": f"candidate {candidate_id}: {feature_id}"}
            )
            continue
        features.append(feature)
        if isinstance(ref, Mapping):
            if ref.get("episode_id") != feature["identity"].get("episode_id"):
                errors.append(
                    {
                        "code": "member_episode_conflict",
                        "detail": f"candidate {candidate_id}: {feature_id}",
                    }
                )
            if ref.get("segment_index") != feature["identity"].get("segment_index"):
                errors.append(
                    {
                        "code": "member_segment_conflict",
                        "detail": f"candidate {candidate_id}: {feature_id}",
                    }
                )

    if cluster is not None:
        cluster_members = cluster.get("members")
        cluster_ids = {
            member.get("feature_id")
            for member in (cluster_members or [])
            if isinstance(member, Mapping)
        }
        if cluster_ids != seen:
            errors.append(
                {
                    "code": "candidate_cluster_members_mismatch",
                    "detail": f"candidate {candidate_id}",
                }
            )

    for feature in features:
        check = _verify_feature(feature, bundle, cache)
        errors.extend(check["errors"])
        warnings.extend(check["warnings"])
        if feature["identity"].get("behavior_type") != candidate.get("behavior_type"):
            errors.append(
                {
                    "code": "candidate_behavior_conflict",
                    "detail": f"candidate {candidate_id}: {feature['feature_id']}",
                }
            )
        if feature.get("motion_class") != candidate.get("motion_class"):
            errors.append(
                {
                    "code": "candidate_motion_class_conflict",
                    "detail": f"candidate {candidate_id}: {feature['feature_id']}",
                }
            )

    if cluster is not None:
        if cluster.get("behavior_type") != candidate.get("behavior_type"):
            errors.append(
                {
                    "code": "cluster_behavior_conflict",
                    "detail": f"candidate {candidate_id}",
                }
            )
        if cluster.get("motion_class") != candidate.get("motion_class"):
            errors.append(
                {
                    "code": "cluster_motion_class_conflict",
                    "detail": f"candidate {candidate_id}",
                }
            )

    episodes = sorted({str(feature["identity"]["episode_id"]) for feature in features})
    transactions = sorted(
        {
            str(feature["provenance"]["transaction_key"])
            for feature in features
            if feature["provenance"].get("transaction_key") is not None
        }
    )
    expected_evidence = candidate.get("evidence") or {}
    if expected_evidence.get("episode_count") not in (None, len(episodes)):
        errors.append(
            {
                "code": "candidate_episode_count_mismatch",
                "detail": f"candidate {candidate_id}",
            }
        )
    if expected_evidence.get("transaction_count") not in (None, len(transactions)):
        errors.append(
            {
                "code": "candidate_transaction_count_mismatch",
                "detail": f"candidate {candidate_id}",
            }
        )
    if sorted(map(str, candidate.get("supporting_episodes") or [])) != episodes:
        errors.append(
            {
                "code": "candidate_supporting_episode_mismatch",
                "detail": f"candidate {candidate_id}",
            }
        )
    if sorted(map(str, candidate.get("supporting_transactions") or [])) != transactions:
        errors.append(
            {
                "code": "candidate_supporting_transaction_mismatch",
                "detail": f"candidate {candidate_id}",
            }
        )

    known_params = set(_METRIC_ACCESSORS)
    for parameter in candidate.get("parameterizable_features") or []:
        name = parameter.get("name") if isinstance(parameter, Mapping) else None
        if name not in known_params:
            errors.append(
                {
                    "code": "unknown_parameter",
                    "detail": f"candidate {candidate_id}: {name!r}",
                }
            )
            continue
        if not any(_METRIC_ACCESSORS[name](feature) is not None for feature in features):
            errors.append(
                {
                    "code": "parameter_without_observed_values",
                    "detail": f"candidate {candidate_id}: {name}",
                }
            )

    content_episodes: dict[str, set[str]] = {}
    fingerprint_episodes: dict[str, set[str]] = {}
    for feature in features:
        provenance = feature["provenance"]
        content_sha = provenance.get("trajectory_content_sha256")
        fingerprint = provenance.get("trajectory_fingerprint")
        episode_id = str(feature["identity"]["episode_id"])
        if content_sha:
            content_episodes.setdefault(content_sha, set()).add(episode_id)
        if fingerprint:
            fingerprint_episodes.setdefault(str(fingerprint), set()).add(episode_id)
    shared_content = any(len(episodes) > 1 for episodes in content_episodes.values())
    shared_fingerprint = any(len(episodes) > 1 for episodes in fingerprint_episodes.values())
    if shared_content or shared_fingerprint:
        warnings.append(
            {
                "code": "shared_trajectory_content_across_episodes",
                "detail": f"candidate {candidate_id}",
            }
        )

    return {
        "candidate_id": candidate_id,
        "ok": not errors,
        "errors": errors,
        "warnings": warnings,
        "features": features,
        "episodes": episodes,
        "transactions": transactions,
        "shared_trajectory_content": shared_content,
        "shared_fingerprint": shared_fingerprint,
        "trajectory_checks": {
            feature["feature_id"]: cache.get(feature["feature_id"], {}).get("trajectory_status")
            for feature in features
        },
    }


# ----------------------------------------------------------------------
# Contract candidate construction
# ----------------------------------------------------------------------


def _parameter_records(features: list[Mapping[str, Any]], candidate: Mapping[str, Any]) -> list[dict]:
    records: list[dict] = []
    names = [
        item.get("name")
        for item in (candidate.get("parameterizable_features") or [])
        if isinstance(item, Mapping)
    ]
    for name in sorted(set(names)):
        accessor = _METRIC_ACCESSORS[name]
        source_refs = [
            feature["feature_id"] for feature in features if accessor(feature) is not None
        ]
        values = [float(accessor(feature)) for feature in features if accessor(feature) is not None]
        if not values:
            continue
        observed_min = min(values)
        observed_max = max(values)
        representative = median(values)
        variation = observed_max > observed_min
        evidence_status = (
            "SINGLE_OBSERVATION"
            if len(values) == 1
            else "OBSERVED_VARIATION"
            if variation
            else "NO_OBSERVED_VARIATION"
        )
        records.append(
            {
                "name": name,
                "type": "number",
                "unit": _PARAMETER_UNITS[name],
                "observed_min": round(observed_min, 6),
                "observed_max": round(observed_max, 6),
                "observed_representative": round(float(representative), 6),
                "observed_member_count": len(values),
                "member_count": len(features),
                "source_feature_refs": source_refs,
                "parameterizable": bool(variation and len(values) >= 2),
                "evidence_sufficient_for_range": bool(variation and len(values) >= 2),
                "evidence_status": evidence_status,
                "range_kind": "observed_only",
                "validated_range": None,
                "safe_operating_range": None,
                "safety_interpretation": "NOT_ESTABLISHED",
            }
        )
    return records


def _control_records(features: list[Mapping[str, Any]]) -> dict:
    per_sample_fields: dict[str, dict] = {}
    for name in ("throttle", "brake", "steer"):
        stats = [
            feature["control"]["per_sample"].get(name)
            for feature in features
            if feature["control"]["per_sample"].get(name) is not None
        ]
        if not stats:
            per_sample_fields[name] = {
                "availability": "UNAVAILABLE",
                "observed_feature_count": 0,
                "member_count": len(features),
                "observed_min": None,
                "observed_max": None,
                "observed_mean_of_means": None,
                "source": "per_sample_rows",
            }
            continue
        per_sample_fields[name] = {
            "availability": "AVAILABLE",
            "observed_feature_count": len(stats),
            "member_count": len(features),
            "observed_min": round(min(item["min"] for item in stats), 6),
            "observed_max": round(max(item["max"] for item in stats), 6),
            "observed_mean_of_means": round(
                sum(item["mean"] for item in stats) / len(stats), 6
            ),
            "source": "per_sample_rows",
        }
    segment_fields: dict[str, dict] = {}
    for name in ("throttle", "brake", "steer", "speed_mps"):
        stats = [
            feature["control"]["segment"]["fields"].get(name)
            for feature in features
            if feature["control"]["segment"]["fields"].get(name) is not None
        ]
        if not stats:
            segment_fields[name] = {
                "availability": "UNAVAILABLE",
                "observed_feature_count": 0,
                "member_count": len(features),
                "observed_min": None,
                "observed_max": None,
                "source": "segment_summary",
            }
            continue
        segment_fields[name] = {
            "availability": "AVAILABLE",
            "observed_feature_count": len(stats),
            "member_count": len(features),
            "observed_min": round(
                min(value for item in stats if (value := item.get("min")) is not None), 6
            ),
            "observed_max": round(
                max(value for item in stats if (value := item.get("max")) is not None), 6
            ),
            "source": "segment_summary",
            "is_time_series": False,
        }
    per_sample_available = any(
        item["availability"] == "AVAILABLE" for item in per_sample_fields.values()
    )
    segment_available = any(
        item["availability"] == "AVAILABLE" for item in segment_fields.values()
    )
    notes = [
        "segment summary statistics are not per-sample control curves",
    ]
    if per_sample_available:
        notes.append("per-sample throttle/brake/steer rows are available exactly where listed")
    if segment_available and not per_sample_available:
        notes.append("per-sample control is unavailable; only segment summary exists")
    return {
        "per_sample": {
            "available": per_sample_available,
            "fields": per_sample_fields,
            "source": "per_sample_rows",
        },
        "segment_summary": {
            "available": segment_available,
            "fields": segment_fields,
            "source": "segment_summary",
            "is_time_series": False,
        },
        "notes": notes,
    }


def _motion_direction(features: list[Mapping[str, Any]]) -> str:
    values = [
        feature["geometry"]["reverse_fraction"]
        for feature in features
        if feature["geometry"].get("reverse_fraction") is not None
    ]
    if not values:
        return "UNKNOWN"
    if all(abs(value) < 1e-9 for value in values):
        return "FORWARD_OBSERVED"
    if all(abs(value - 1.0) < 1e-9 for value in values):
        return "REVERSE_OBSERVED"
    return "MIXED_OBSERVED"


def _outcome_counts(features: list[Mapping[str, Any]]) -> dict:
    raw: dict[str, int] = {}
    families: dict[str, int] = {}
    for feature in features:
        outcome = feature["execution"].get("execution_outcome")
        key = "UNKNOWN" if outcome is None else str(outcome)
        raw[key] = raw.get(key, 0) + 1
        family = feature["execution"].get("outcome_family") or OUTCOME_UNKNOWN
        families[family] = families.get(family, 0) + 1
    return {"raw_outcome_counts": raw, "outcome_family_counts": families}


def _description(candidate: Mapping[str, Any], features: list[Mapping[str, Any]]) -> dict:
    behavior = candidate.get("behavior_type")
    motion_class = candidate.get("motion_class")
    family_counts = _outcome_counts(features)["outcome_family_counts"]
    purpose = {
        "APPROACH": "Move the ego vehicle along an approach route toward a staging pose.",
        "ENTRY": "Enter a target bay from the staging pose.",
        "ALIGNMENT": "Satisfy pre-defined alignment pose thresholds.",
        "POSE_REFINEMENT": "Refine the parked pose inside the target bay.",
        "REOBSERVATION": "Re-observe the scene or target to repair missing or conflicting evidence.",
        "RECOVERY": "Recover from a blocked route or failed observation.",
    }.get(behavior, "Unclassified observed behaviour.")
    observed = []
    if motion_class == MOTION_CLASS_MOTION:
        observed.append("recorded vehicle motion over the member trajectories")
    elif motion_class == MOTION_CLASS_OBSERVATION:
        observed.append("observation/recovery evidence without vehicle motion")
    else:
        observed.append("a non-motion behaviour record with zero or unavailable motion evidence")
    observed.extend(f"observed outcome {family} x{count}" for family, count in sorted(family_counts.items()))
    if family_counts.get(OUTCOME_PARTIAL):
        purpose = (
            f"{purpose} The observed record is PARTIAL: this candidate describes only the "
            "executed portion and does not claim a completed entry."
        )
    elif family_counts.get(OUTCOME_SAFE_STOP) or family_counts.get(OUTCOME_BLOCKED):
        purpose = (
            f"{purpose} The observed record ended in SAFE_STOP/BLOCKED: this candidate "
            "describes the stop boundary or refusal, not a successful motion."
        )
    elif motion_class != MOTION_CLASS_MOTION and behavior == "ALIGNMENT":
        purpose = (
            f"{purpose} The observed record satisfied the condition without motion; no "
            "active alignment motion is claimed."
        )
    not_established = [
        "cross_scene_generalization",
        "validated_parameter_range",
        "safe_operating_range",
        "parking_completion",
    ]
    if family_counts.get(OUTCOME_PARTIAL):
        not_established.append("complete_entry_success")
    if family_counts.get(OUTCOME_SAFE_STOP) or family_counts.get(OUTCOME_BLOCKED):
        not_established.append("successful_motion_contract")
    if motion_class != MOTION_CLASS_MOTION:
        not_established.append("vehicle_motion_capability")
    return {
        "purpose": purpose,
        "observed_capability": observed,
        "evidence_scope": {
            "episode_count": len({feature["identity"]["episode_id"] for feature in features}),
            "transaction_count": len(
                {
                    feature["provenance"]["transaction_key"]
                    for feature in features
                    if feature["provenance"].get("transaction_key") is not None
                }
            ),
            "source_candidate_status": candidate.get("status"),
            "evidence_level": (candidate.get("evidence") or {}).get("level"),
            "confidence": (candidate.get("evidence") or {}).get("confidence"),
        },
        "not_established": not_established,
        "observed_semantics": {
            "motion_completion_claimed": bool(
                motion_class == MOTION_CLASS_MOTION and family_counts.get(OUTCOME_SUCCESS)
            ),
            "partial_observed": bool(family_counts.get(OUTCOME_PARTIAL)),
            "safe_stop_or_blocked_observed": bool(
                family_counts.get(OUTCOME_SAFE_STOP) or family_counts.get(OUTCOME_BLOCKED)
            ),
            "vehicle_motion_observed": motion_class == MOTION_CLASS_MOTION,
        },
    }


def _preconditions(
    candidate: Mapping[str, Any], features: list[Mapping[str, Any]], parameters: list[dict]
) -> dict:
    behavior = candidate.get("behavior_type")
    motion_class = candidate.get("motion_class")
    phases = {feature["identity"]["phase"] for feature in features}
    targets = {feature["identity"]["target_id"] for feature in features}
    observed: list[dict] = [
        {
            "code": "observed_behavior_semantics",
            "value": {
                "behavior_type": behavior,
                "motion_class": motion_class,
                "candidate_kind": candidate.get("candidate_kind"),
            },
            "evidence_status": "OBSERVED",
            "evidence_feature_refs": [feature["feature_id"] for feature in features],
            "scope": "descriptive_evidence_only",
        }
    ]
    if len(phases) == 1 and None not in phases:
        observed.append(
            {
                "code": "phase_observed",
                "value": next(iter(phases)),
                "evidence_status": "OBSERVED",
                "evidence_feature_refs": [feature["feature_id"] for feature in features],
                "scope": "descriptive_evidence_only",
            }
        )
    if len(targets) == 1 and None not in targets:
        observed.append(
            {
                "code": "target_identity_observed",
                "value": next(iter(targets)),
                "evidence_status": "OBSERVED",
                "scene_specific": True,
                "evidence_feature_refs": [feature["feature_id"] for feature in features],
                "scope": "observed_scene_only",
            }
        )
    start_pose_refs = [
        feature["feature_id"]
        for feature in features
        if feature["geometry"].get("start_pose") is not None
    ]
    end_pose_refs = [
        feature["feature_id"]
        for feature in features
        if feature["geometry"].get("end_pose") is not None
    ]
    observed.append(
        {
            "code": "ego_state_evidence",
            "evidence_status": "OBSERVED" if start_pose_refs or end_pose_refs else "UNAVAILABLE",
            "value": {
                "start_pose_observed_count": len(start_pose_refs),
                "end_pose_observed_count": len(end_pose_refs),
                "motion_class": motion_class,
                "start_poses": [
                    feature["geometry"]["start_pose"]
                    for feature in features
                    if feature["geometry"].get("start_pose") is not None
                ],
            },
            "evidence_feature_refs": sorted(set(start_pose_refs) | set(end_pose_refs)),
            "scope": "observed_scene_poses_only; not a required pose for a new scene",
        }
    )
    observed.append(
        {
            "code": "start_pose_evidence",
            "evidence_status": "OBSERVED" if start_pose_refs else "UNAVAILABLE",
            "evidence_feature_refs": start_pose_refs,
            "observed_member_count": len(start_pose_refs),
            "member_count": len(features),
            "scope": "descriptive_evidence_only",
        }
    )
    control_refs = [
        feature["feature_id"]
        for feature in features
        if feature["control"]["per_sample"]["available"]
    ]
    observed.append(
        {
            "code": "per_sample_control_evidence",
            "evidence_status": "OBSERVED" if control_refs else "UNAVAILABLE",
            "evidence_feature_refs": control_refs,
            "observed_member_count": len(control_refs),
            "member_count": len(features),
            "scope": "descriptive_evidence_only",
        }
    )

    environment: list[dict] = []
    for name in _ENVIRONMENT_FIELDS:
        refs = [
            feature["feature_id"]
            for feature in features
            if (feature["environment"]["samples"].get(name) or {}).get("available")
        ]
        environment.append(
            {
                "field": name,
                "evidence_status": "OBSERVED" if refs else "UNAVAILABLE",
                "evidence_feature_refs": refs,
                "observed_member_count": len(refs),
                "member_count": len(features),
            }
        )
    unknown = [item["field"] for item in environment if item["evidence_status"] == "UNAVAILABLE"]

    requirement_codes = [
        "observed_behavior_evidence_available",
        "observed_scene_evidence_available",
    ]
    if len(start_pose_refs) == len(features):
        requirement_codes.append("start_pose_observed")
    if len(control_refs) == len(features):
        requirement_codes.append("per_sample_control_observed")
    return {
        "scope": "observed_evidence_only; no unobserved precondition is claimed",
        "observed_conditions": observed,
        "required_environment_evidence": environment,
        "unknown_or_unavailable_environment": unknown,
        "parameter_evidence": [
            {
                "name": parameter["name"],
                "evidence_status": parameter["evidence_status"],
                "parameterizable": parameter["parameterizable"],
            }
            for parameter in parameters
        ],
        "contract_requirement_codes": requirement_codes,
    }


def _postconditions(
    candidate: Mapping[str, Any], features: list[Mapping[str, Any]]
) -> dict:
    behavior = candidate.get("behavior_type")
    motion_class = candidate.get("motion_class")
    counts = _outcome_counts(features)
    families = counts["outcome_family_counts"]
    motion_success = motion_class == MOTION_CLASS_MOTION and families.get(OUTCOME_SUCCESS, 0) > 0
    complete_behavior_success = bool(
        motion_success and families.get(OUTCOME_SUCCESS, 0) == len(features)
    )
    end_poses = [
        feature["geometry"]["end_pose"]
        for feature in features
        if feature["geometry"].get("end_pose") is not None
    ]
    final_pose = None
    if end_poses:
        final_pose = {
            "observed_member_count": len(end_poses),
            "member_count": len(features),
            "x_m": {
                "min": round(min(item["x"] for item in end_poses), 6),
                "max": round(max(item["x"] for item in end_poses), 6),
            },
            "y_m": {
                "min": round(min(item["y"] for item in end_poses), 6),
                "max": round(max(item["y"] for item in end_poses), 6),
            },
            "yaw_deg": {
                "min": round(min(item["yaw_deg"] for item in end_poses if item["yaw_deg"] is not None), 6)
                if any(item["yaw_deg"] is not None for item in end_poses)
                else None,
                "max": round(max(item["yaw_deg"] for item in end_poses if item["yaw_deg"] is not None), 6)
                if any(item["yaw_deg"] is not None for item in end_poses)
                else None,
            },
            "scope": "scene_specific_observed_pose; not a target pose",
        }
    parking_states = [
        (feature["execution"].get("episode_outcome") or {}).get("parking_completed")
        for feature in features
    ]
    parking_completed = "OBSERVED_TRUE" if any(state is True for state in parking_states) else "NOT_OBSERVED"
    recovery_observed = any(
        str(feature["execution"].get("outcome_reason") or "").upper() == "RECOVERED"
        or str((feature["execution"].get("kernel_feedback") or {}).get("status") or "").upper()
        == "RECOVERED"
        for feature in features
    )
    observed_recovery_states = sorted(
        {
            str(value)
            for feature in features
            for value in (
                feature["execution"].get("outcome_reason"),
                (feature["execution"].get("kernel_feedback") or {}).get("status"),
            )
            if value is not None and str(value).upper() == "RECOVERED"
        }
    )
    stop_reasons = sorted(
        {
            str(feature["execution"].get("node_failure_reason"))
            for feature in features
            if feature["execution"].get("node_failure_reason") is not None
        }
        | {
            str(feature["execution"].get("outcome_reason"))
            for feature in features
            if feature["execution"].get("outcome_reason") is not None
            and families.get(OUTCOME_SAFE_STOP)
        }
    )
    entry_completion = "NOT_APPLICABLE"
    if behavior == "ENTRY":
        entry_success = all(family == OUTCOME_SUCCESS for family in families)
        entry_completion = "OBSERVED_COMPLETE" if entry_success else "NOT_COMPLETED"
    observed_codes = ["outcome_recorded"]
    if complete_behavior_success:
        observed_codes.append("observed_motion_behavior_completed")
    if families.get(OUTCOME_PARTIAL):
        observed_codes.append("partial_outcome_retained_not_promoted")
    if families.get(OUTCOME_SAFE_STOP):
        observed_codes.append("safe_stop_boundary_recorded")
    if motion_class == MOTION_CLASS_OBSERVATION:
        observed_codes.append("observation_evidence_recorded")
    if recovery_observed:
        observed_codes.append("recovery_observed")
    return {
        "observed_outcome_counts": counts["raw_outcome_counts"],
        "outcome_family_counts": families,
        "complete_behavior_success": complete_behavior_success,
        "motion_success_observed": motion_success,
        "parking_completed": parking_completed,
        "entry_completion": entry_completion,
        "recovery_observed": recovery_observed,
        "observed_recovery_states": observed_recovery_states,
        "stop_reasons": stop_reasons,
        "final_pose_observed": final_pose,
        "observed_postcondition_codes": observed_codes,
        "unproven": [
            "parking_completion",
            "cross_scene_generalization",
            "validated_parameter_range",
        ],
    }


def _safety_constraints(
    candidate: Mapping[str, Any], features: list[Mapping[str, Any]]
) -> dict:
    def aggregate_min(name: str) -> Optional[dict]:
        values = [
            _environment_min(feature, name)
            for feature in features
            if _environment_min(feature, name) is not None
        ]
        return {
            "observed_min": round(min(values), 6) if values else None,
            "observed_max": round(max(values), 6) if values else None,
            "observed_feature_count": len(values),
            "member_count": len(features),
            "usable_as_safety_threshold": False,
        }

    boundary = aggregate_min("boundary_clearance_m")
    obstacle = aggregate_min("obstacle_clearance_m")
    safety_hit = aggregate_min("safety_min_hit_m")
    penetration = [
        _environment_max(feature, "bay_penetration_m")
        for feature in features
        if _environment_max(feature, "bay_penetration_m") is not None
    ]
    footprint_true = sum(
        feature["environment"]["samples"]["footprint_inside_bay"]["true_count"]
        for feature in features
    )
    states = sorted(
        {
            str(state)
            for feature in features
            for state in feature["environment"].get("recorded_safety_states") or []
        }
    )
    outcome_reasons = sorted(
        {
            str(reason)
            for feature in features
            for reason in feature["environment"].get("recorded_outcome_reasons") or []
        }
    )
    unknown = sorted(
        {
            str(field)
            for feature in features
            for field in feature["environment"].get("unknown_fields") or []
        }
    )
    conflicts = [
        {"feature_id": feature["feature_id"], **conflict}
        for feature in features
        for conflict in feature.get("evidence_conflicts") or []
    ]
    boundary_note = None
    if boundary["observed_min"] is not None:
        if boundary["observed_min"] <= 0.0:
            boundary_note = (
                "recorded boundary clearance reaches 0.0 (footprint contact or zero-clearance "
                "sample); this is a measurement, not a safe distance and not an acceptance gate"
            )
        else:
            boundary_note = (
                "boundary clearance is an observed measurement only; no safe threshold is inferred"
            )
    return {
        "observed_clearance": {
            "boundary_clearance_m": boundary,
            "obstacle_clearance_m": obstacle,
            "safety_min_hit_m": safety_hit,
        },
        "boundary_clearance_interpretation": boundary_note,
        "observed_bay_penetration_m_max": round(max(penetration), 6) if penetration else None,
        "footprint_inside_bay_true_sample_count": footprint_true,
        "recorded_safety_states": states,
        "recorded_outcome_reasons": outcome_reasons,
        "evidence_conflicts": conflicts,
        "unknown_environment_fields": unknown,
        "validated_safe_thresholds": "NOT_ESTABLISHED",
        "inferred_safety_thresholds": [],
        "safe_operating_envelope": "UNKNOWN",
        "policy": (
            "Observed ranges are descriptive. A clearance value of 0.0 is not a safe "
            "distance, UNKNOWN evidence is not CLEAR and no threshold is promoted "
            "without independent validation."
        ),
    }


def _evidence(candidate: Mapping[str, Any], bind: Mapping[str, Any], features: list[Mapping[str, Any]]) -> dict:
    episodes: dict[str, dict] = {}
    transaction_refs: list[dict] = []
    trajectory_refs: list[dict] = []
    for feature in features:
        identity = feature["identity"]
        provenance = feature["provenance"]
        episode_id = identity["episode_id"]
        entry = episodes.setdefault(
            episode_id,
            {
                "episode_id": episode_id,
                "episode_ref": identity.get("episode_ref"),
                "scene_id": identity.get("scene_id"),
                "graph_id": identity.get("graph_id"),
                "target_id": identity.get("target_id"),
                "feature_ids": [],
                "transaction_keys": [],
            },
        )
        entry["feature_ids"].append(feature["feature_id"])
        if provenance.get("transaction_key") is not None:
            entry["transaction_keys"].append(provenance["transaction_key"])
            transaction_refs.append(
                {
                    "episode_id": episode_id,
                    "transaction_key": provenance["transaction_key"],
                    "segment_index": identity.get("segment_index"),
                    "trajectory_ref": provenance.get("trajectory_ref"),
                }
            )
        trajectory_refs.append(
            {
                "episode_id": episode_id,
                "feature_id": feature["feature_id"],
                "trajectory_ref": provenance.get("trajectory_ref"),
                "trajectory_fingerprint": provenance.get("trajectory_fingerprint"),
                "trajectory_content_sha256": provenance.get("trajectory_content_sha256"),
            }
        )
    for entry in episodes.values():
        entry["feature_ids"] = sorted(entry["feature_ids"])
        entry["transaction_keys"] = sorted(set(entry["transaction_keys"]))
    source = candidate.get("evidence") or {}
    return {
        "episodes": [episodes[key] for key in sorted(episodes)],
        "episode_refs": sorted({entry["episode_ref"] for entry in episodes.values()}),
        "scene_refs": sorted(
            {entry["scene_id"] for entry in episodes.values() if entry["scene_id"] is not None}
        ),
        "transaction_refs": sorted(
            transaction_refs, key=lambda item: (item["episode_id"], str(item["transaction_key"]))
        ),
        "trajectory_refs": sorted(
            trajectory_refs, key=lambda item: (item["episode_id"], str(item["feature_id"]))
        ),
        "feature_refs": sorted(feature["feature_id"] for feature in features),
        "outcome_counts": _outcome_counts(features),
        "source_evidence_level": source.get("level"),
        "source_confidence": source.get("confidence"),
        "source_episode_count": source.get("episode_count"),
        "source_transaction_count": source.get("transaction_count"),
        "shared_trajectory_content_across_episodes": bind["shared_trajectory_content"],
        "provenance_note": (
            "Every episode/transaction keeps independent provenance even when trajectory "
            "content or fingerprint is identical."
        ),
    }


def _contract_identity(candidate: Mapping[str, Any]) -> tuple[str, str]:
    kind = str(candidate.get("candidate_kind") or "behavior")
    behavior = str(candidate.get("behavior_type") or "unknown").lower()
    cluster_id = str(candidate.get("cluster_id") or "")
    suffix = "".join(char for char in cluster_id.split("-")[-1] if char.isalnum())[:8] or "unknown"
    skill_id = f"vln.learned.behavior.{behavior}.{kind.lower()}.{suffix}"
    contract_candidate_id = "scc-" + sha256_payload(
        {
            "source_candidate_id": candidate.get("candidate_id"),
            "cluster_id": cluster_id,
            "behavior_type": candidate.get("behavior_type"),
            "candidate_kind": candidate.get("candidate_kind"),
            "algorithm": CONTRACT_GENERATION_VERSION,
        }
    )[:16]
    return contract_candidate_id, skill_id


def _contract_spec(
    candidate: Mapping[str, Any],
    description: Mapping[str, Any],
    preconditions: Mapping[str, Any],
    postconditions: Mapping[str, Any],
    safety: Mapping[str, Any],
    parameters: list[dict],
    evidence: Mapping[str, Any],
    proposed_skill_id: str,
    cluster_id: str,
) -> dict:
    motion = candidate.get("motion_class") == MOTION_CLASS_MOTION
    behavior = str(candidate.get("behavior_type") or "UNKNOWN")
    observed_codes = postconditions.get("observed_postcondition_codes") or []
    postcondition_codes = []
    for code in observed_codes:
        postcondition_codes.append(
            {
                "code": str(code),
                "description": "Observed in archived evidence only; not a validated production guarantee.",
            }
        )
    postcondition_codes.extend(
        [
            {
                "code": "observed_range_only",
                "description": "Parameters are observed envelopes; validated/safe ranges are NOT_ESTABLISHED.",
            },
            {
                "code": "no_parking_completion_claim",
                "description": "This candidate does not claim parking completion or a completion gate.",
            },
        ]
    )
    unique_postconditions = []
    seen = set()
    for item in postcondition_codes:
        if item["code"] in seen:
            continue
        seen.add(item["code"])
        unique_postconditions.append(item)

    failure_states = {
        FailureState.OK,
        FailureState.UNKNOWN,
        FailureState.INVALID_INPUT,
        FailureState.EXECUTION_FAILED,
        FailureState.PENDING_EVIDENCE,
    }
    if postconditions["outcome_family_counts"].get(OUTCOME_SAFE_STOP):
        failure_states.add(FailureState.SAFE_STOP)
    if postconditions["outcome_family_counts"].get(OUTCOME_BLOCKED):
        failure_states.add(FailureState.BLOCKED)
    if OUTCOME_PARTIAL in postconditions["outcome_family_counts"] and motion:
        failure_states.add(FailureState.UNKNOWN)
    if motion:
        failure_states.add(FailureState.AWAITING_KERNEL_AUTHORIZATION)

    input_schema = [
        {
            "name": "scene_observation",
            "type": "object",
            "required": True,
            "description": "Measured scene evidence captured before execution.",
        }
    ]
    if motion:
        input_schema.append(
            {
                "name": "staging_pose",
                "type": "pose",
                "required": False,
                "description": "Observed start pose; optional until a measured staging pose is bound.",
            }
        )
    output_schema = [
        {
            "name": "motion_result" if motion else "observation",
            "type": "object" if motion else "observation",
            "required": True,
            "description": (
                "Motion outcome and failure state."
                if motion
                else "Observation or condition-satisfaction result."
            ),
        }
    ]
    metadata = {
        "learning": {
            "algorithm": CONTRACT_GENERATION_ALGORITHM,
            "algorithm_version": CONTRACT_GENERATION_VERSION,
            "source_candidate_id": candidate.get("candidate_id"),
            "source_cluster_id": cluster_id,
            "source_status": candidate.get("status"),
            "dataset_sha256": evidence.get("dataset_sha256"),
            "next_task": NEXT_TASK,
        },
        "candidate_lifecycle": {
            "source_status": candidate.get("status"),
            "production_eligible": False,
            "kernel_authorization_granted": False,
            "registered": False,
            "contract_candidate_only": True,
        },
        "observed_parameter_ranges": {
            item["name"]: {
                "min": item["observed_min"],
                "max": item["observed_max"],
                "parameterizable": item["parameterizable"],
                "kind": "observed_only",
            }
            for item in parameters
        },
        "safety_interpretation": {
            "validated_safe_thresholds": safety["validated_safe_thresholds"],
            "safe_operating_envelope": safety["safe_operating_envelope"],
            "inferred_safety_thresholds": safety["inferred_safety_thresholds"],
        },
        "description": {
            "purpose": description["purpose"],
            "not_established": list(description["not_established"]),
        },
    }
    return {
        "skill_id": proposed_skill_id,
        "name": f"Observed {behavior} behavior ({candidate.get('candidate_kind')})",
        "version": CONTRACT_VERSION,
        "description": (
            f"{description['purpose']} Candidate generated from archived execution evidence; "
            "not registered, not production eligible and not Kernel-authorized."
        ),
        "input_schema": input_schema,
        "output_schema": output_schema,
        "preconditions": [
            {
                "code": code,
                "description": "Observed evidence condition; descriptive only.",
            }
            for code in preconditions.get("contract_requirement_codes") or []
        ],
        "postconditions": unique_postconditions,
        "failure_states": sorted(failure_states),
        "required_capabilities": [],
        "execution_mode": "motion" if motion else "observe",
        "status": "unavailable" if motion else "declared",
        "existing_stage": BEHAVIOR_STAGE.get(behavior),
        "terminal_role": "none",
        "kernel_capability": KERNEL_CAPABILITY if motion else None,
        "implementation_reference": "",
        "metadata": metadata,
    }


def _structural_check(spec: Mapping[str, Any]) -> tuple[Optional[SkillContract], dict]:
    checks: dict[str, Any] = {}
    contract: Optional[SkillContract] = None
    try:
        contract = SkillContract(
            skill_id=spec["skill_id"],
            name=spec["name"],
            version=spec["version"],
            description=spec["description"],
            input_schema=tuple(
                PortSpec(
                    name=item["name"],
                    type=item["type"],
                    required=bool(item.get("required", True)),
                    description=item.get("description", ""),
                )
                for item in spec["input_schema"]
            ),
            output_schema=tuple(
                PortSpec(
                    name=item["name"],
                    type=item["type"],
                    required=bool(item.get("required", True)),
                    description=item.get("description", ""),
                )
                for item in spec["output_schema"]
            ),
            preconditions=tuple(
                Requirement(code=item["code"], description=item.get("description", ""))
                for item in spec["preconditions"]
            ),
            postconditions=tuple(
                Requirement(code=item["code"], description=item.get("description", ""))
                for item in spec["postconditions"]
            ),
            failure_states=frozenset(spec["failure_states"]),
            required_capabilities=tuple(spec["required_capabilities"]),
            execution_mode=spec["execution_mode"],
            implementation_reference=spec["implementation_reference"],
            implementation=None,
            status=spec["status"],
            existing_stage=spec["existing_stage"],
            terminal_role=spec["terminal_role"],
            kernel_capability=spec["kernel_capability"],
            metadata=spec["metadata"],
        )
        checks["constructs_skill_contract"] = True
    except (SkillContractError, KeyError, TypeError) as error:
        checks["constructs_skill_contract"] = False
        checks["error"] = str(error)
    checks["required_failure_states_present"] = {
        FailureState.OK,
        FailureState.INVALID_INPUT,
        FailureState.EXECUTION_FAILED,
    } <= set(spec["failure_states"])
    checks["motion_declares_kernel_capability"] = (
        spec["execution_mode"] != SkillMode.MOTION or bool(spec["kernel_capability"])
    )
    checks["observe_has_no_kernel_capability"] = (
        spec["execution_mode"] != SkillMode.OBSERVE or spec["kernel_capability"] is None
    )
    checks["has_input_ports"] = bool(spec["input_schema"])
    checks["has_output_ports"] = bool(spec["output_schema"])
    checks["manifest_serializable"] = False
    manifest = None
    if contract is not None:
        try:
            manifest = contract.to_manifest()
            canonical_json(manifest)
            checks["manifest_serializable"] = True
        except Exception as error:  # pragma: no cover - defensive only
            checks["manifest_error"] = str(error)
    checks["all_structural_checks_pass"] = all(
        value is True
        for key, value in checks.items()
        if key != "error" and key != "manifest_error"
    )
    return contract, {"checks": checks, "manifest": manifest}


def _observed_expression_checks(parameters: list[dict]) -> list[dict]:
    checks: list[dict] = []
    for parameter in parameters:
        if not parameter.get("parameterizable"):
            continue
        name = parameter["name"]
        low = format(parameter["observed_min"], ".6f")
        high = format(parameter["observed_max"], ".6f")
        expression = f"{name} >= {low} and {name} <= {high}"
        try:
            names = sorted(expression_names(expression))
            at_representative = evaluate_condition(
                expression, {name: parameter["observed_representative"]}
            )
            at_min = evaluate_condition(expression, {name: parameter["observed_min"]})
            at_max = evaluate_condition(expression, {name: parameter["observed_max"]})
            below = evaluate_condition(expression, {name: parameter["observed_min"] - 1.0})
            checks.append(
                {
                    "parameter": name,
                    "expression": expression,
                    "expression_kind": "observed_envelope_only",
                    "safety_gate": False,
                    "variable_names": names,
                    "whitelisted_names_only": names == [name],
                    "at_representative": at_representative,
                    "at_min": at_min,
                    "at_max": at_max,
                    "below_min": below,
                    "ok": at_representative is True
                    and at_min is True
                    and at_max is True
                    and below is False,
                }
            )
        except ExpressionError as error:
            checks.append(
                {
                    "parameter": name,
                    "expression": expression,
                    "ok": False,
                    "error": str(error),
                }
            )
    return checks


def _limitations(
    candidate: Mapping[str, Any],
    features: list[Mapping[str, Any]],
    evidence: Mapping[str, Any],
    safety: Mapping[str, Any],
    postconditions: Mapping[str, Any],
) -> list[str]:
    limitations = list(candidate.get("limitations") or [])
    limitations.extend(
        [
            "contract_candidate_is_evidence_only_not_registered",
            "production_eligible_false",
            "kernel_authorization_not_granted",
            "observed_ranges_are_not_validated_or_safe_ranges",
        ]
    )
    if len(evidence["episodes"]) < 2:
        limitations.append("no_cross_episode_generalization")
    if evidence.get("shared_trajectory_content_across_episodes"):
        limitations.append("shared_trajectory_content_across_episodes")
    if candidate.get("motion_class") == MOTION_CLASS_MOTION and not any(
        feature["control"]["per_sample"]["available"] for feature in features
    ):
        limitations.append("per_sample_control_unavailable")
    if postconditions.get("complete_behavior_success") is not True:
        limitations.append("complete_behavior_success_not_established")
    if postconditions.get("parking_completed") != "OBSERVED_TRUE":
        limitations.append("parking_completion_not_observed")
    if safety.get("unknown_environment_fields"):
        limitations.append("environment_evidence_incomplete")
    if (
        safety.get("observed_clearance", {}).get("boundary_clearance_m", {}).get("observed_min")
        == 0.0
    ):
        limitations.append("zero_boundary_clearance_is_measurement_not_threshold")
    return list(dict.fromkeys(limitations))


def generate_contract_candidate(
    candidate: Mapping[str, Any],
    bundle: Mapping[str, Any],
    bind: Mapping[str, Any],
) -> dict:
    """Build one contract candidate, or a BLOCKED record when binding failed."""

    source_status = candidate.get("status")
    contract_candidate_id, proposed_skill_id = _contract_identity(candidate)
    if not bind["ok"]:
        return {
            "schema": SCHEMA_CONTRACT_CANDIDATE,
            "created_at_utc": utc_now(),
            "contract_candidate_id": contract_candidate_id,
            "source_candidate_id": candidate.get("candidate_id"),
            "source_cluster_id": candidate.get("cluster_id"),
            "proposed_skill_id": proposed_skill_id,
            "behavior_type": candidate.get("behavior_type"),
            "motion_class": candidate.get("motion_class"),
            "candidate_kind": candidate.get("candidate_kind"),
            "version": CONTRACT_VERSION,
            "status": "BLOCKED",
            "source_status": source_status,
            "status_reasons": ["binding_failed"],
            "input_dataset_sha256": bundle["dataset_sha256"],
            "source_artifact_root": str(bundle["root"]),
            "production_eligible": False,
            "kernel_authorization_granted": False,
            "binding": {
                "ok": False,
                "errors": bind["errors"],
                "warnings": bind["warnings"],
                "trajectory_checks": bind["trajectory_checks"],
            },
            "contract_spec": None,
            "contract_manifest": None,
            "structural_compatibility": {
                "checks": {"constructs_skill_contract": False},
                "validator_target": "vln.skills.validator.SkillGraphValidator",
                "registry_registration_performed": False,
            },
            "limitations": ["candidate_contract_not_generated_due_to_binding_failure"],
        }

    features = bind["features"]
    parameters = _parameter_records(features, candidate)
    description = _description(candidate, features)
    preconditions = _preconditions(candidate, features, parameters)
    postconditions = _postconditions(candidate, features)
    safety = _safety_constraints(candidate, features)
    evidence = _evidence(candidate, bind, features)
    evidence["dataset_sha256"] = bundle["dataset_sha256"]
    motion = candidate.get("motion_class") == MOTION_CLASS_MOTION
    control = _control_records(features)
    motion_contract = {
        "produces_vehicle_motion": motion,
        "motion_class": candidate.get("motion_class"),
        "direction": _motion_direction(features) if motion else "NOT_APPLICABLE",
        "geometry": {
            item["name"]: {
                "observed_min": item["observed_min"],
                "observed_max": item["observed_max"],
                "unit": item["unit"],
            }
            for item in parameters
            if item["name"]
            in (
                "path_length_m",
                "displacement_m",
                "heading_change_deg",
                "duration_s",
                "mean_speed_mps",
                "max_speed_mps",
            )
        },
        "control": control,
        "kernel_capability": KERNEL_CAPABILITY if motion else None,
        "kernel_authorization_granted": False,
        "dispatch_declared": False,
    }
    spec = _contract_spec(
        candidate,
        description,
        preconditions,
        postconditions,
        safety,
        parameters,
        evidence,
        proposed_skill_id,
        candidate.get("cluster_id"),
    )
    contract, structural = _structural_check(spec)
    expressions = _observed_expression_checks(parameters)
    limitations = _limitations(candidate, features, evidence, safety, postconditions)
    status = source_status if source_status in GENERATION_STATUSES else "BLOCKED"
    record = {
        "schema": SCHEMA_CONTRACT_CANDIDATE,
        "created_at_utc": utc_now(),
        "contract_candidate_id": contract_candidate_id,
        "source_candidate_id": candidate.get("candidate_id"),
        "source_cluster_id": candidate.get("cluster_id"),
        "proposed_skill_id": proposed_skill_id,
        "behavior_type": candidate.get("behavior_type"),
        "motion_class": candidate.get("motion_class"),
        "candidate_kind": candidate.get("candidate_kind"),
        "version": CONTRACT_VERSION,
        "status": status,
        "source_status": source_status,
        "status_reasons": list(candidate.get("status_reasons") or []),
        "input_dataset_sha256": bundle["dataset_sha256"],
        "source_artifact_root": str(bundle["root"]),
        "production_eligible": False,
        "kernel_authorization_granted": False,
        "binding": {
            "ok": True,
            "errors": [],
            "warnings": bind["warnings"],
            "trajectory_checks": bind["trajectory_checks"],
        },
        "description": description,
        "parameters": parameters,
        "parameter_ranges": {
            "observed": {
                item["name"]: {
                    "min": item["observed_min"],
                    "max": item["observed_max"],
                    "parameterizable": item["parameterizable"],
                    "observed_member_count": item["observed_member_count"],
                    "range_from_singleton": (
                        item["observed_member_count"] == 1
                        or item["observed_min"] == item["observed_max"]
                    ),
                }
                for item in parameters
            },
            "validated": "NOT_ESTABLISHED",
            "safe_operating": "NOT_ESTABLISHED",
        },
        "preconditions": preconditions,
        "postconditions": postconditions,
        "motion_contract": motion_contract,
        "safety_constraints": safety,
        "evidence": evidence,
        "observed_envelope_expressions": expressions,
        "contract_spec": spec,
        "contract_manifest": structural["manifest"],
        "structural_compatibility": {
            "checks": structural["checks"],
            "validator_target": "vln.skills.validator.SkillGraphValidator",
            "expression_checks": expressions,
            "all_expressions_whitelisted": all(
                item.get("whitelisted_names_only") is True for item in expressions
            ),
            "full_validator_run": False,
            "registry_registration_performed": False,
            "note": (
                "SkillContract construction and expression parsing only; graph validation, "
                "library handoff and registration belong to CAP-LEARN-02-04-02-02."
            ),
        },
        "limitations": limitations,
        "handoff": {
            "next_task": NEXT_TASK,
            "validator": "vln.skills.validator.SkillGraphValidator",
            "contract_type": "vln.skills.contract.SkillContract",
            "skill_library": "vln.learning.trajectory_skills.library.LearnedSkillLibrary",
            "registration_performed": False,
            "production_ready": False,
        },
    }
    return record


# ----------------------------------------------------------------------
# Orchestration
# ----------------------------------------------------------------------


def generate_contract_candidates(input_root: str | Path, output_root: str | Path) -> dict:
    """Generate all contract candidates and write the three output artifacts."""

    output = Path(output_root).resolve()
    bundle = load_discovery_bundle(input_root)
    cache: dict[str, dict] = {}
    records: list[dict] = []
    bindings: list[dict] = []
    for candidate in bundle["candidates"]:
        bind = bind_candidate(candidate, bundle, cache)
        bindings.append(
            {
                "candidate_id": candidate.get("candidate_id"),
                "cluster_id": candidate.get("cluster_id"),
                "behavior_type": candidate.get("behavior_type"),
                "motion_class": candidate.get("motion_class"),
                "ok": bind["ok"],
                "errors": bind["errors"],
                "warnings": bind["warnings"],
                "episode_count": len(bind["episodes"]),
                "transaction_count": len(bind["transactions"]),
            }
        )
        records.append(generate_contract_candidate(candidate, bundle, bind))
    records.sort(key=lambda item: str(item["source_candidate_id"]))

    status_counts: dict[str, int] = {}
    behavior_counts: dict[str, int] = {}
    for record in records:
        status_counts[record["status"]] = status_counts.get(record["status"], 0) + 1
        behavior_counts[str(record["behavior_type"])] = behavior_counts.get(str(record["behavior_type"]), 0) + 1
    generated = [record for record in records if record["contract_spec"] is not None]
    structural_ok = [
        record
        for record in generated
        if record["structural_compatibility"]["checks"].get("all_structural_checks_pass") is True
    ]
    expression_checks = [
        check
        for record in generated
        for check in record["observed_envelope_expressions"]
    ]
    blocked = [record for record in records if record["contract_spec"] is None]
    limitations = [
        "candidates_are_evidence_only_and_not_registered",
        "no_skill_library_or_registry_handoff_performed",
        "no_kernel_authorization_granted",
        "observed_ranges_are_not_validated_or_safe_ranges",
        "full_validator_run_deferred_to_CAP-LEARN-02-04-02-02",
    ]
    report = {
        "schema": SCHEMA_CANDIDATE_GENERATION_REPORT,
        "created_at_utc": utc_now(),
        "algorithm": CONTRACT_GENERATION_ALGORITHM,
        "algorithm_version": CONTRACT_GENERATION_VERSION,
        "input": {
            "root": str(bundle["root"]),
            "dataset_sha256": bundle["dataset_sha256"],
            "canonical_root": str(bundle["canonical_root"]),
            "episode_count": len(bundle["episode_records"]),
            "feature_count": len(bundle["features"]),
            "cluster_count": len(bundle["clusters_by_id"]),
            "candidate_count": len(bundle["candidates"]),
        },
        "binding": {
            "ok_count": sum(1 for item in bindings if item["ok"]),
            "blocked_count": sum(1 for item in bindings if not item["ok"]),
            "per_candidate": bindings,
        },
        "generation": {
            "generated_count": len(generated),
            "blocked_count": len(blocked),
            "status_counts": status_counts,
            "behavior_counts": behavior_counts,
            "motion_candidate_count": sum(
                1 for record in generated if record["motion_contract"]["produces_vehicle_motion"]
            ),
            "observation_candidate_count": sum(
                1 for record in generated if record["motion_class"] == MOTION_CLASS_OBSERVATION
            ),
            "non_motion_candidate_count": sum(
                1 for record in generated if record["motion_class"] == MOTION_CLASS_NON_MOTION
            ),
        },
        "compatibility": {
            "contracts_constructible": len(structural_ok),
            "contracts_failed": len(generated) - len(structural_ok),
            "all_contracts_constructible": len(structural_ok) == len(generated) and bool(generated),
            "expression_check_count": len(expression_checks),
            "all_expressions_whitelisted": all(
                check.get("whitelisted_names_only") is True for check in expression_checks
            ),
            "validator_target": "vln.skills.validator.SkillGraphValidator",
            "full_validator_run": False,
            "registry_registration_performed": False,
            "skill_contract_version": CONTRACT_VERSION,
            "mapping": {
                "motion_behaviors": (
                    "SkillMode.MOTION + SkillStatus.UNAVAILABLE + kernel_capability=parking.move; "
                    "no implementation, dispatch or authorization"
                ),
                "observation_behaviors": (
                    "SkillMode.OBSERVE + SkillStatus.DECLARED + no kernel_capability"
                ),
                "non_motion_behaviors": (
                    "SkillMode.OBSERVE condition-satisfaction record + SkillStatus.DECLARED; "
                    "not mapped to a motion skill"
                ),
                "structural_differences": [
                    "PARTIAL is not a member of FailureState; it is retained in "
                    "postconditions/metadata and never coerced to OK",
                    "library.contract_from_spec is hard-wired to the trusted entry "
                    "interpreter and cannot accept these evidence-only candidates; "
                    "02-04-02-02 needs a generalized adapter or direct SkillContract "
                    "construction",
                    "observation and non-motion behaviours use SkillMode.OBSERVE and "
                    "are not mapped to a motion skill",
                ],
                "note": (
                    "No SkillGraph validation, library handoff or registration is performed "
                    "by this task."
                ),
            },
        },
        "outputs": {
            "contract_candidates": "contract_candidates.json",
            "report": "candidate_generation_report.json",
            "markdown_report": "REPORT.md",
        },
        "limitations": limitations,
    }
    artifacts = {
        "contract_candidates": {
            "schema": SCHEMA_CONTRACT_CANDIDATE,
            "created_at_utc": utc_now(),
            "algorithm": CONTRACT_GENERATION_ALGORITHM,
            "algorithm_version": CONTRACT_GENERATION_VERSION,
            "input_dataset_sha256": bundle["dataset_sha256"],
            "source_artifact_root": str(bundle["root"]),
            "candidates": records,
        },
        "report": report,
    }
    write_json_atomic(output / "contract_candidates.json", artifacts["contract_candidates"])
    write_json_atomic(output / "candidate_generation_report.json", report)
    output.mkdir(parents=True, exist_ok=True)
    (output / "REPORT.md").write_text(_render_markdown(records, report), encoding="utf-8")
    return {
        "output_root": str(output),
        "paths": {
            "contract_candidates": str(output / "contract_candidates.json"),
            "report": str(output / "candidate_generation_report.json"),
            "markdown_report": str(output / "REPORT.md"),
        },
        "summary": {
            "candidate_count": len(records),
            "generated_count": len(generated),
            "blocked_count": len(blocked),
            "status_counts": status_counts,
            "all_contracts_constructible": report["compatibility"]["all_contracts_constructible"],
        },
        "report": report,
    }


def _render_markdown(records: list[Mapping[str, Any]], report: Mapping[str, Any]) -> str:
    lines = [
        "# CAP-LEARN-02-04-02-01 — Discovery-to-Skill Contract Candidates",
        "",
        f"- Algorithm: `{report['algorithm']}` v{report['algorithm_version']}",
        f"- Input root: `{report['input']['root']}`",
        f"- Dataset sha256: `{report['input']['dataset_sha256']}`",
        f"- Episodes: {report['input']['episode_count']}; features: {report['input']['feature_count']}; "
        f"discovery candidates: {report['input']['candidate_count']}",
        "",
        "Evidence-only output. No Skill Library registration, registry publication, "
        "SkillGraph execution or Kernel authorization was performed.",
        "",
        "## Candidates",
        "",
        "| source candidate | behavior | motion class | kind | source status | contract status | mode | skill id |",
        "|---|---|---|---|---|---|---|---|",
    ]
    for record in records:
        spec = record.get("contract_spec") or {}
        lines.append(
            "| {cid} | {behavior} | {motion} | {kind} | {source} | {status} | {mode} | {skill} |".format(
                cid=record.get("source_candidate_id"),
                behavior=record.get("behavior_type"),
                motion=record.get("motion_class"),
                kind=record.get("candidate_kind"),
                source=record.get("source_status"),
                status=record.get("status"),
                mode=spec.get("execution_mode", "n/a"),
                skill=record.get("proposed_skill_id"),
            )
        )
    lines.extend(["", "## Observed parameters", ""])
    for record in records:
        parameters = record.get("parameters") or []
        if not parameters:
            lines.append(
                f"- `{record.get('source_candidate_id')}` ({record.get('behavior_type')} / "
                f"{record.get('motion_class')}): no parameterizable features observed."
            )
            continue
        summary = ", ".join(
            f"{item['name']} [{item['observed_min']}, {item['observed_max']}]"
            f" parameterizable={str(item['parameterizable']).lower()}"
            for item in parameters
        )
        lines.append(
            f"- `{record.get('source_candidate_id')}` ({record.get('behavior_type')} / "
            f"{record.get('motion_class')}): {summary}"
        )
    lines.extend(
        [
            "",
            "All ranges are **observed-only**. Validated and safe operating ranges are "
            "`NOT_ESTABLISHED`; a clearance of `0.0` is a measurement, not an acceptance threshold.",
            "",
            "## Outcome semantics",
            "",
        ]
    )
    for record in records:
        post = record.get("postconditions") or {}
        if not post:
            lines.append(f"- `{record.get('source_candidate_id')}`: binding failed; no contract/postcondition generated.")
            continue
        lines.append(
            f"- `{record.get('source_candidate_id')}`: outcomes={post.get('observed_outcome_counts')}; "
            f"complete_behavior_success={post.get('complete_behavior_success')}; "
            f"parking_completed={post.get('parking_completed')}; "
            f"entry_completion={post.get('entry_completion')}."
        )
    lines.extend(
        [
            "",
            "## Compatibility",
            "",
            f"- Contracts constructible: {report['compatibility']['contracts_constructible']} "
            f"(failed {report['compatibility']['contracts_failed']}).",
            f"- Observed-envelope expressions checked: {report['compatibility']['expression_check_count']}; "
            f"all whitelisted: {report['compatibility']['all_expressions_whitelisted']}.",
            "- Motion behaviours map to `execution_mode=motion`, `status=unavailable`, "
            "`kernel_capability=parking.move`; observation/non-motion behaviours map to "
            "`execution_mode=observe` and never carry a Kernel capability.",
            "- Structural differences: PARTIAL is retained in postconditions/metadata because the "
            "existing failure vocabulary has no PARTIAL; the existing `contract_from_spec` adapter is "
            "entry-interpreter-specific and needs generalization in 02-04-02-02.",
            "- Full SkillGraphValidator run, Library handoff and registration are deferred to "
            "CAP-LEARN-02-04-02-02.",
            "",
            "## Artifacts",
            "",
            "- `contract_candidates.json`",
            "- `candidate_generation_report.json`",
            "- `REPORT.md`",
            "",
            "## Limitations",
            "",
        ]
    )
    lines.extend(f"- `{item}`" for item in report["limitations"])
    lines.append("")
    return "\n".join(lines)