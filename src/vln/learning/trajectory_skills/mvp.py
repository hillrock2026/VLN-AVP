"""CAP-LEARN-02-05-MVP: a minimal, runnable cross-scene skill-learning loop.

This module only wires the already accepted CAP-LEARN stages together:

    canonical episode normalization   (CAP-LEARN-02-03, ingest.normalize_episode)
    behavior features + discovery     (CAP-LEARN-02-04-01, behavior_discovery)
    evidence-only contract candidates (CAP-LEARN-02-04-02-01, candidate_generation)
    contract structural validation    (CAP-LEARN-02-04-02-02, contract_validation)

It adds the missing minimum for this increment: a scene-group split that keeps a
whole scene out of discovery, a held-out cross-scene evaluation, a small
versioned JSON registry, and evidence-first retrieval/instantiation that returns
an explicit reason instead of copying source-scene values.

No module here imports CARLA, starts a Kernel session or moves a vehicle.
"""

from __future__ import annotations

import copy
import json
import shutil
import subprocess
from collections import Counter, defaultdict
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Iterable, Mapping, Optional, Sequence

from .behavior_discovery import (
    DEFAULT_MERGE_DISTANCE,
    compatibility_blockers,
    pair_distance,
    run_behavior_discovery,
)
from .candidate_generation import generate_contract_candidates
from .contract_validation import (
    VALIDATION_CONTRACT_INVALID,
    VALIDATION_GRAPH_INVALID,
    VALIDATION_VALIDATED,
    VALIDATION_VALIDATED_WITH_NOTES,
    validate_contract_candidates,
)
from .features import extract_dataset_features
from .ingest import (
    BEHAVIOR_ALIGNMENT,
    BEHAVIOR_APPROACH,
    BEHAVIOR_ENTRY,
    BEHAVIOR_POSE_REFINEMENT,
    BEHAVIOR_REOBSERVATION,
    STAGE_NAMES,
    EpisodeArchive,
    discover_episode_archives,
    ingest_canonical,
    normalize_episode,
)
from .schema import (
    SCHEMA_CANONICAL_EPISODE,
    SCHEMA_CANONICAL_INDEX,
    read_json,
    sha256_payload,
    utc_now,
    write_json_atomic,
)

__all__ = [
    "DATA_KIND_REAL",
    "DATA_KIND_REPLAY",
    "DATA_KIND_SYNTHETIC",
    "MVP_STATUS_CROSS_SCENE_VALIDATED",
    "MVP_STATUS_SCENE_SPECIFIC",
    "MVP_STATUS_VALIDATION_FAILED",
    "MVP_STATUS_INSUFFICIENT_EVIDENCE",
    "MVP_STATUS_INSUFFICIENT_SCENE_DIVERSITY",
    "MvpError",
    "build_canonical_dataset",
    "build_registry",
    "cross_scene_validate_contracts",
    "filter_canonical_root",
    "plan_scene_split",
    "retrieve_for_scene",
    "run_mvp",
]

DATA_KIND_REAL = "REAL_CARLA_EPISODE"
DATA_KIND_REPLAY = "REPLAY_OR_DERIVED_DATA"
DATA_KIND_SYNTHETIC = "SYNTHETIC_TEST_FIXTURE"

MVP_STATUS_CROSS_SCENE_VALIDATED = "CROSS_SCENE_VALIDATED"
MVP_STATUS_SCENE_SPECIFIC = "SCENE_SPECIFIC"
MVP_STATUS_VALIDATION_FAILED = "VALIDATION_FAILED"
MVP_STATUS_INSUFFICIENT_EVIDENCE = "INSUFFICIENT_EVIDENCE"
MVP_STATUS_INSUFFICIENT_SCENE_DIVERSITY = "INSUFFICIENT_SCENE_DIVERSITY"

MVP_STATUSES = (
    MVP_STATUS_CROSS_SCENE_VALIDATED,
    MVP_STATUS_SCENE_SPECIFIC,
    MVP_STATUS_VALIDATION_FAILED,
    MVP_STATUS_INSUFFICIENT_EVIDENCE,
    MVP_STATUS_INSUFFICIENT_SCENE_DIVERSITY,
)

BEHAVIOR_TYPES = (
    BEHAVIOR_APPROACH,
    BEHAVIOR_ALIGNMENT,
    BEHAVIOR_ENTRY,
    BEHAVIOR_POSE_REFINEMENT,
    BEHAVIOR_REOBSERVATION,
)

REGISTRY_SCHEMA = "vln.learning.cross_scene_skill_registry.v1"
SPLIT_SCHEMA = "vln.learning.cross_scene_split.v1"
CROSS_SCENE_SCHEMA = "vln.learning.cross_scene_validation.v1"
RETRIEVAL_SCHEMA = "vln.learning.skill_retrieval.v1"
RUN_SCHEMA = "vln.learning.learn05_mvp_run.v1"

DEFAULT_RUNS_ROOT = "artifacts/learning/cap-learn-02-05-mvp"
DEFAULT_HOLDOUT_SCENE: Optional[str] = None


class MvpError(ValueError):
    pass


def _nonblank(value: Any, name: str) -> str:
    if type(value) is not str or not value.strip():
        raise MvpError(f"{name} must be a non-blank string")
    return value


def _jsonable(value: Any) -> Any:
    if value is None or isinstance(value, (bool, int, float, str)):
        return value
    if isinstance(value, Mapping):
        return {str(key): _jsonable(item) for key, item in value.items()}
    if isinstance(value, (list, tuple, set, frozenset)):
        return [_jsonable(item) for item in value]
    to_dict = getattr(value, "to_dict", None)
    if callable(to_dict):
        return _jsonable(to_dict())
    return str(value)


def _code_version(repo_root: Path) -> dict:
    version: dict[str, Any] = {"repo_root": str(repo_root)}
    try:
        version["git_head"] = subprocess.check_output(
            ["git", "rev-parse", "HEAD"], cwd=repo_root, text=True, stderr=subprocess.DEVNULL
        ).strip()
        status = subprocess.check_output(
            ["git", "status", "--porcelain"], cwd=repo_root, text=True, stderr=subprocess.DEVNULL
        )
        version["dirty"] = bool(status.strip())
    except Exception as exc:  # noqa: BLE001 - provenance only
        version["git_error"] = f"{type(exc).__name__}: {exc}"
    return version


# --------------------------------------------------------------------------- #
# Episode data-kind classification and scene keys
# --------------------------------------------------------------------------- #


def classify_episode_data_kind(source_dir: Any, episode_id: str) -> str:
    """Classify the archive provenance; never promote fixtures/replays to real."""

    text = f"{source_dir}/{episode_id}".lower()
    if any(token in text for token in ("/tmp/", "pytest", "fixture", "/test_")):
        return DATA_KIND_SYNTHETIC
    if "replay" in text or "replayed" in text:
        return DATA_KIND_REPLAY
    path = Path(str(source_dir))
    if path.is_file():
        path = path.parent
    if path.is_dir() and (path / "result.json").is_file():
        if any((path / stage).is_dir() for stage in STAGE_NAMES):
            return DATA_KIND_REAL
        # A run-level archive without stage dirs is still real evidence, but it
        # cannot contribute motion behaviors; keep it real and let the segment
        # counts show the missing stages.
        return DATA_KIND_REAL
    return DATA_KIND_REPLAY


def scene_key_from_identity(identity: Mapping[str, Any]) -> tuple[str, str]:
    """Return a stable scene key and where it came from.

    Some real archives have no ``episode.json`` and therefore no ``scene_id``.
    Their measured ``scenario_id``/``start_node`` pair is the existing scene
    convention, so it is used only as a fallback and recorded as such.
    """

    scene_id = identity.get("scene_id")
    if isinstance(scene_id, str) and scene_id.strip():
        return scene_id, "identity.scene_id"
    scenario = identity.get("scenario_id")
    start = identity.get("start_node")
    if isinstance(scenario, str) and scenario.strip():
        return f"{scenario}:{start or 'unknown'}", "scenario_id+start_node"
    target = identity.get("target_id") or identity.get("target_bay")
    if isinstance(target, str) and target.strip():
        return f"target:{target}", "target_id"
    return "scene:unknown", "unknown"


def _episode_source_dir(record: Mapping[str, Any], index_row: Mapping[str, Any]) -> str:
    source = record.get("source") if isinstance(record.get("source"), Mapping) else {}
    for key in ("episode_root", "source_dir", "episode"):
        value = source.get(key)
        if isinstance(value, str) and value:
            return value
    return str(index_row.get("source_dir") or "")


# --------------------------------------------------------------------------- #
# Canonical dataset construction / filtering
# --------------------------------------------------------------------------- #


def _write_trajectories(
    output: Path,
    behaviors: Sequence[Mapping[str, Any]],
    trajectories: Mapping[str, Sequence[Mapping[str, Any]]],
) -> None:
    behavior_by_fingerprint = {
        behavior.get("trajectory_fingerprint"): behavior.get("behavior_type")
        for behavior in behaviors
        if behavior.get("trajectory_fingerprint")
    }
    for fingerprint, samples in trajectories.items():
        behavior_type = behavior_by_fingerprint.get(fingerprint) or "UNKNOWN"
        target = output / "trajectories" / "behaviors" / behavior_type / f"{fingerprint}.json"
        if target.exists():
            continue
        write_json_atomic(
            target,
            {
                "schema": "vln.learning.behavior_trajectory.v1",
                "behavior_type": behavior_type,
                "fingerprint": fingerprint,
                "sample_count": len(samples),
                "samples": list(samples),
            },
        )


def _rebuild_canonical_index(output: Path, *, evidence_root: Path, repo_root: Path) -> dict:
    index_path = output / "index.json"
    existing = read_json(index_path, default={}) or {}
    source_dirs = {
        row.get("episode_id"): row.get("source_dir") for row in existing.get("episodes", [])
    }
    episodes: list[dict] = []
    for path in sorted((output / "episodes").glob("*.json")):
        record = read_json(path, default=None)
        if not isinstance(record, Mapping):
            continue
        episode_id = str(record.get("episode_id"))
        if not episode_id:
            continue
        source_dir = _episode_source_dir(record, {"source_dir": source_dirs.get(episode_id)})
        data_kind = classify_episode_data_kind(source_dir, episode_id)
        scene_id, scene_source = scene_key_from_identity(record.get("identity") or {})
        identity = dict(record.get("identity") or {})
        identity["scene_id"] = scene_id
        identity["scene_id_source"] = scene_source
        record = {**record, "identity": identity, "data_kind": data_kind, "source_kind": data_kind}
        write_json_atomic(path, record)
        reconciliation = record.get("reconciliation") or {}
        behavior_counts: Counter[str] = Counter()
        for behavior in record.get("behaviors") or []:
            behavior_counts[str(behavior.get("behavior_type"))] += 1
        outcome = record.get("outcomes", {}).get("episode", {})
        episodes.append(
            {
                "episode_id": episode_id,
                "source_dir": source_dir,
                "scene_id": scene_id,
                "scene_id_source": scene_source,
                "data_kind": data_kind,
                "target_identity": identity.get("target_id") or identity.get("target_bay"),
                "graph_id": identity.get("graph_id"),
                "episode_outcome": outcome.get("runner_terminal_state") or outcome.get("run_status"),
                "parking_completed": outcome.get("parking_completed"),
                "raw_record_count": reconciliation.get("raw_record_count", 0),
                "unique_source_record_count": reconciliation.get("unique_source_record_count", 0),
                "motion_transaction_count": reconciliation.get("motion_transaction_count", 0),
                "normalized_segment_count": reconciliation.get("normalized_segment_count", len(behavior_counts)),
                "duplicate_record_count": reconciliation.get("duplicate_record_count", 0),
                "behavior_segment_counts": dict(sorted(behavior_counts.items())),
                "episode_ref": f"episodes/{episode_id}.json",
                "limitations": list(record.get("limitations") or []),
            }
        )
    behavior_totals: Counter[str] = Counter()
    fingerprint_counts: Counter[tuple[str, str]] = Counter()
    totals = Counter()
    for row in episodes:
        behavior_totals.update(row["behavior_segment_counts"])
        totals.update(
            {
                key: row[key]
                for key in (
                    "raw_record_count",
                    "unique_source_record_count",
                    "motion_transaction_count",
                    "normalized_segment_count",
                    "duplicate_record_count",
                )
            }
        )
        record = read_json(output / row["episode_ref"], default={}) or {}
        for behavior in record.get("behaviors") or []:
            fingerprint = behavior.get("trajectory_fingerprint")
            if fingerprint:
                fingerprint_counts[(str(behavior.get("behavior_type")), str(fingerprint))] += 1
    index = {
        "schema": SCHEMA_CANONICAL_INDEX,
        "created_at_utc": utc_now(),
        "evidence_root": str(evidence_root),
        "repo_root": str(repo_root),
        "episode_count": len(episodes),
        "behavior_segment_count": sum(behavior_totals.values()),
        "motion_transaction_count": totals["motion_transaction_count"],
        "raw_record_count": totals["raw_record_count"],
        "unique_source_record_count": totals["unique_source_record_count"],
        "duplicate_record_count": totals["duplicate_record_count"],
        "behavior_totals": dict(sorted(behavior_totals.items())),
        "unique_behavior_fingerprints": len(fingerprint_counts),
        "duplicate_behavior_segments": sum(count - 1 for count in fingerprint_counts.values()),
        "data_kind_counts": dict(Counter(row["data_kind"] for row in episodes)),
        "scene_group_counts": dict(Counter(row["scene_id"] for row in episodes)),
        "episodes": episodes,
    }
    write_json_atomic(index_path, index)
    return index


def build_canonical_dataset(
    evidence_root: str | Path,
    output_root: str | Path,
    *,
    explicit_episode_roots: Sequence[str | Path] = (),
    repo_root: str | Path | None = None,
) -> dict:
    """Normalize standard episode roots and explicitly selected real archives.

    Standard roots are handled by the accepted CAP-LEARN-02-03
    :func:`ingest_canonical`. Explicit roots cover real production archives that
    predate ``episode.json``; they are normalized by the same
    :func:`normalize_episode` and are never synthesized.
    """

    evidence = Path(evidence_root).resolve()
    output = Path(output_root).resolve()
    repo = Path(repo_root).resolve() if repo_root is not None else Path(__file__).resolve().parents[4]
    if output.exists() and any(output.iterdir()):
        raise MvpError(f"canonical output already exists and is not empty: {output}")
    output.mkdir(parents=True, exist_ok=True)
    index = ingest_canonical(evidence, output, repo_root=repo)

    existing_ids = {row.get("episode_id") for row in index.get("episodes", [])}
    explicit_rows: dict[str, str] = {}
    for raw_root in explicit_episode_roots:
        root = Path(raw_root).resolve()
        if not (root / "result.json").is_file():
            raise MvpError(f"explicit episode root has no result.json: {root}")
        stage_dirs = {
            name: root / name
            for name in STAGE_NAMES
            if (root / name).is_dir() and any((root / name).iterdir())
        }
        record, trajectories = normalize_episode(
            EpisodeArchive(root, stage_dirs), repo_root=repo
        )
        episode_id = str(record.get("episode_id"))
        if episode_id in existing_ids:
            continue
        write_json_atomic(output / "episodes" / f"{episode_id}.json", record)
        _write_trajectories(output, record.get("behaviors") or [], trajectories)
        explicit_rows[episode_id] = str(root)
        existing_ids.add(episode_id)

    rebuilt = _rebuild_canonical_index(output, evidence_root=evidence, repo_root=repo)
    if explicit_rows:
        for row in rebuilt["episodes"]:
            if row["episode_id"] in explicit_rows:
                row["source_dir"] = explicit_rows[row["episode_id"]]
                row["data_kind"] = classify_episode_data_kind(
                    row["source_dir"], row["episode_id"]
                )
                record = read_json(output / row["episode_ref"], default=None)
                if isinstance(record, dict):
                    record["data_kind"] = row["data_kind"]
                    record["source_kind"] = row["data_kind"]
                    write_json_atomic(output / row["episode_ref"], record)
        rebuilt["data_kind_counts"] = dict(
            Counter(row["data_kind"] for row in rebuilt["episodes"])
        )
        write_json_atomic(output / "index.json", rebuilt)
    return rebuilt


def _copy_json(source: Path, target: Path) -> None:
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(source, target)


def filter_canonical_root(
    canonical_root: str | Path, output_root: str | Path, episode_ids: Iterable[str]
) -> dict:
    """Write a filtered canonical root (index + episodes + referenced trajectories)."""

    source = Path(canonical_root).resolve()
    output = Path(output_root).resolve()
    selected = set(episode_ids)
    if output.exists() and any(output.iterdir()):
        raise MvpError(f"filtered canonical output already exists: {output}")
    output.mkdir(parents=True, exist_ok=True)
    index = read_json(source / "index.json", default=None)
    if not isinstance(index, Mapping):
        raise MvpError(f"not a canonical root: {source}")
    rows = [row for row in index.get("episodes", []) if row.get("episode_id") in selected]
    if len(rows) != len(selected):
        missing = sorted(selected - {row.get("episode_id") for row in rows})
        raise MvpError(f"episodes not present in canonical root: {missing}")
    behavior_totals: Counter[str] = Counter()
    data_kinds: Counter[str] = Counter()
    for row in rows:
        record = read_json(source / row["episode_ref"], default=None)
        if not isinstance(record, Mapping):
            raise MvpError(f"missing canonical episode record: {row['episode_ref']}")
        _copy_json(source / row["episode_ref"], output / row["episode_ref"])
        for behavior in record.get("behaviors") or []:
            ref = behavior.get("trajectory_ref")
            if isinstance(ref, str) and ref:
                source_ref = source / ref
                if source_ref.is_file():
                    _copy_json(source_ref, output / ref)
            behavior_totals[str(behavior.get("behavior_type"))] += 1
        data_kinds[str(row.get("data_kind"))] += 1
    filtered = {
        **index,
        "created_at_utc": utc_now(),
        "episode_count": len(rows),
        "behavior_segment_count": sum(behavior_totals.values()),
        "behavior_totals": dict(sorted(behavior_totals.items())),
        "data_kind_counts": dict(data_kinds),
        "scene_group_counts": dict(Counter(row.get("scene_id") for row in rows)),
        "episodes": rows,
    }
    write_json_atomic(output / "index.json", filtered)
    return filtered


# --------------------------------------------------------------------------- #
# Scene split / leakage checks
# --------------------------------------------------------------------------- #


def _episode_fingerprints(record: Mapping[str, Any]) -> set[tuple[str, str]]:
    return {
        (str(behavior.get("behavior_type")), str(behavior.get("trajectory_fingerprint")))
        for behavior in record.get("behaviors") or []
        if behavior.get("trajectory_fingerprint")
    }


def plan_scene_split(
    canonical_root: str | Path,
    index: Mapping[str, Any],
    *,
    holdout_scenes: Sequence[str] = (),
    train_scenes: Sequence[str] = (),
    require_real: bool = True,
) -> dict:
    """Split whole scene groups; never split an episode or scene across sets."""

    root = Path(canonical_root).resolve()
    groups: dict[str, dict] = defaultdict(
        lambda: {"episode_ids": [], "real_episode_ids": [], "data_kinds": Counter()}
    )
    normalized_rows: list[dict] = []
    for row in index.get("episodes", []):
        scene = row.get("scene_id")
        kind = row.get("data_kind")
        if not kind:
            record = read_json(root / row["episode_ref"], default={}) or {}
            source_dir = _episode_source_dir(record, row)
            classified_source = source_dir or str(root)
            if not Path(classified_source).is_absolute():
                classified_source = str(root / classified_source)
            kind = classify_episode_data_kind(classified_source, row["episode_id"])
            row = {**row, "data_kind": kind, "source_dir": source_dir}
        if not scene:
            record = read_json(root / row["episode_ref"], default={}) or {}
            scene, _ = scene_key_from_identity(record.get("identity") or {})
        scene = str(scene)
        kind = str(kind)
        row = {**row, "scene_id": scene, "data_kind": kind}
        normalized_rows.append(row)
        groups[scene]["episode_ids"].append(row["episode_id"])
        groups[scene]["data_kinds"][kind] += 1
        if kind == DATA_KIND_REAL:
            groups[scene]["real_episode_ids"].append(row["episode_id"])
    usable = {
        scene: group
        for scene, group in groups.items()
        if group["real_episode_ids"] or not require_real
    }
    if holdout_scenes:
        selected_holdout = list(holdout_scenes)
    else:
        candidates = [
            scene for scene in usable if require_real and groups[scene]["real_episode_ids"]
        ]
        if require_real:
            candidates = [
                scene
                for scene in candidates
                if len(groups[scene]["real_episode_ids"]) > 0
            ]
        selected_holdout = (
            [min(candidates, key=lambda scene: (len(groups[scene]["real_episode_ids"]), scene))]
            if candidates
            else []
        )
    if train_scenes:
        selected_train = list(train_scenes)
    else:
        selected_train = sorted(set(usable) - set(selected_holdout))
    unknown = (set(selected_train) | set(selected_holdout)) - set(groups)
    if unknown:
        raise MvpError(f"unknown scene ids: {sorted(unknown)}")

    def _ids(scenes: Iterable[str]) -> list[str]:
        values: list[str] = []
        for scene in scenes:
            if require_real:
                values.extend(groups[scene]["real_episode_ids"])
            else:
                values.extend(groups[scene]["episode_ids"])
        return sorted(set(values))

    train_episode_ids = _ids(selected_train)
    holdout_episode_ids = _ids(selected_holdout)
    all_ids = {row["episode_id"] for row in normalized_rows}
    excluded_ids = sorted(all_ids - set(train_episode_ids) - set(holdout_episode_ids))

    train_fingerprints: set[tuple[str, str]] = set()
    holdout_fingerprints: set[tuple[str, str]] = set()
    for row in normalized_rows:
        record = read_json(root / row["episode_ref"], default={}) or {}
        if row["episode_id"] in train_episode_ids:
            train_fingerprints |= _episode_fingerprints(record)
        if row["episode_id"] in holdout_episode_ids:
            holdout_fingerprints |= _episode_fingerprints(record)
    overlap = sorted(train_fingerprints & holdout_fingerprints)

    dataset_status = "OK"
    reasons: list[str] = []
    real_scenes = [scene for scene, group in groups.items() if group["real_episode_ids"]]
    diversity_insufficient = len(real_scenes if require_real else groups) < 2
    if diversity_insufficient:
        dataset_status = MVP_STATUS_INSUFFICIENT_SCENE_DIVERSITY
        reasons.append("fewer_than_two_independent_scene_groups")
    if not train_episode_ids or not holdout_episode_ids:
        if not diversity_insufficient:
            dataset_status = MVP_STATUS_INSUFFICIENT_EVIDENCE
        reasons.append("train_or_holdout_empty")
    if set(train_episode_ids) & set(holdout_episode_ids):
        dataset_status = MVP_STATUS_INSUFFICIENT_EVIDENCE
        reasons.append("episode_overlap")
    if set(selected_train) & set(selected_holdout):
        dataset_status = MVP_STATUS_INSUFFICIENT_EVIDENCE
        reasons.append("scene_overlap")
    if overlap:
        dataset_status = MVP_STATUS_INSUFFICIENT_EVIDENCE
        reasons.append("trajectory_fingerprint_overlap")

    return {
        "schema": SPLIT_SCHEMA,
        "created_at_utc": utc_now(),
        "require_real_episodes": require_real,
        "dataset_status": dataset_status,
        "reasons": reasons,
        "scene_groups": {
            scene: {
                "episode_ids": group["episode_ids"],
                "real_episode_ids": group["real_episode_ids"],
                "data_kind_counts": dict(group["data_kinds"]),
            }
            for scene, group in sorted(groups.items())
        },
        "train": {
            "scene_ids": sorted(selected_train),
            "episode_ids": train_episode_ids,
            "data_kinds": dict(
                Counter(
                    row.get("data_kind")
                    for row in normalized_rows
                    if row["episode_id"] in set(train_episode_ids)
                )
            ),
        },
        "holdout": {
            "scene_ids": sorted(selected_holdout),
            "episode_ids": holdout_episode_ids,
            "data_kinds": dict(
                Counter(
                    row.get("data_kind")
                    for row in normalized_rows
                    if row["episode_id"] in set(holdout_episode_ids)
                )
            ),
        },
        "excluded_episode_ids": excluded_ids,
        "leakage_checks": {
            "episode_ids_disjoint": not bool(set(train_episode_ids) & set(holdout_episode_ids)),
            "scene_ids_disjoint": not bool(set(selected_train) & set(selected_holdout)),
            "trajectory_fingerprints_disjoint": not overlap,
            "overlapping_trajectory_fingerprints": overlap[:20],
            "holdout_episodes_used_in_train": False,
        },
    }


# --------------------------------------------------------------------------- #
# Cross-scene validation
# --------------------------------------------------------------------------- #


def _holdout_by_behavior(features: Sequence[Mapping[str, Any]]) -> dict[str, list[Mapping[str, Any]]]:
    grouped: dict[str, list[Mapping[str, Any]]] = defaultdict(list)
    for feature in features:
        grouped[str(feature.get("identity", {}).get("behavior_type"))].append(feature)
    return grouped


def _feature_field_available(feature: Mapping[str, Any], code: str) -> bool:
    if code == "observed_behavior_evidence_available":
        return True
    if code == "observed_scene_evidence_available":
        return bool((feature.get("environment") or {}).get("evidence_present"))
    if code == "start_pose_observed":
        return (feature.get("geometry") or {}).get("start_pose") is not None
    if code == "per_sample_control_observed":
        return bool(((feature.get("control") or {}).get("per_sample") or {}).get("available"))
    if code == "target_identity_observed":
        return bool((feature.get("identity") or {}).get("target_id"))
    return True


def _scene_specific_conditions(contract: Mapping[str, Any]) -> list[dict]:
    observed = (contract.get("preconditions") or {}).get("observed_conditions") or []
    return [
        dict(item)
        for item in observed
        if isinstance(item, Mapping) and item.get("scene_specific") is True
    ]


def _source_feature_ids(contract: Mapping[str, Any]) -> list[str]:
    evidence = contract.get("evidence") if isinstance(contract.get("evidence"), Mapping) else {}
    values = evidence.get("feature_refs") or []
    return [str(value) for value in values if value]


def _source_scene_ids(contract: Mapping[str, Any]) -> list[str]:
    evidence = contract.get("evidence") if isinstance(contract.get("evidence"), Mapping) else {}
    scenes = set()
    for episode in evidence.get("episodes") or []:
        if isinstance(episode, Mapping) and episode.get("scene_id"):
            scenes.add(str(episode["scene_id"]))
    for scene in evidence.get("scene_refs") or []:
        if scene:
            scenes.add(str(scene))
    return sorted(scenes)


def _source_episode_ids(contract: Mapping[str, Any]) -> list[str]:
    evidence = contract.get("evidence") if isinstance(contract.get("evidence"), Mapping) else {}
    return sorted(
        {
            str(episode["episode_id"])
            for episode in evidence.get("episodes") or []
            if isinstance(episode, Mapping) and episode.get("episode_id")
        }
    )


def cross_scene_validate_contracts(
    contracts: Sequence[Mapping[str, Any]],
    validation_results: Sequence[Mapping[str, Any]],
    train_features: Mapping[str, Any],
    holdout_features: Mapping[str, Any],
    split: Mapping[str, Any],
    *,
    merge_distance: float = DEFAULT_MERGE_DISTANCE,
    require_real_holdout: bool = True,
) -> dict:
    """Evaluate each train-only contract against a whole-scene holdout."""

    feature_by_id = {
        str(feature.get("feature_id")): feature
        for feature in (train_features.get("features") or [])
        if feature.get("feature_id")
    }
    holdout_grouped = _holdout_by_behavior(holdout_features.get("features") or [])
    validation_by_id = {
        str(result.get("contract_candidate_id")): result
        for result in validation_results
        if result.get("contract_candidate_id")
    }
    dataset_status = str(split.get("dataset_status") or "OK")
    holdout_scene_ids = set(split.get("holdout", {}).get("scene_ids") or [])
    holdout_real = any(
        kind == DATA_KIND_REAL
        for kind in (split.get("holdout", {}).get("data_kinds") or {})
    )

    results: list[dict] = []
    for contract in contracts:
        behavior_type = str(contract.get("behavior_type"))
        contract_id = str(contract.get("contract_candidate_id"))
        skill_id = str(
            (contract.get("contract_spec") or {}).get("skill_id")
            or contract.get("proposed_skill_id")
            or ""
        )
        validation = validation_by_id.get(contract_id) or {}
        contract_checks = validation.get("contract_checks") or {}
        validation_status = str(validation.get("status") or "")
        contract_status = str(contract.get("status") or "")
        structural_ok = bool(contract_checks.get("ok")) and validation_status in {
            VALIDATION_VALIDATED,
            VALIDATION_VALIDATED_WITH_NOTES,
        }
        source_features = [
            feature_by_id[feature_id]
            for feature_id in _source_feature_ids(contract)
            if feature_id in feature_by_id
        ]
        source_scenes = _source_scene_ids(contract)
        source_episodes = _source_episode_ids(contract)
        candidates = holdout_grouped.get(behavior_type, [])
        scene_specific = _scene_specific_conditions(contract)

        reasons: list[str] = []
        holdout_scene_results: dict[str, dict] = {}
        best_pair: Optional[dict] = None
        best_feature: Optional[Mapping[str, Any]] = None

        if not structural_ok:
            if contract_status == "BLOCKED" or validation_status not in {
                VALIDATION_CONTRACT_INVALID,
                VALIDATION_GRAPH_INVALID,
            }:
                status = MVP_STATUS_INSUFFICIENT_EVIDENCE
                reasons.append(
                    f"contract_not_constructible:{contract_status or validation_status or 'missing'}"
                )
                for reason in contract.get("status_reasons") or []:
                    reasons.append(f"contract_reason:{reason}")
            else:
                status = MVP_STATUS_VALIDATION_FAILED
                reasons.append(f"contract_validation:{validation_status}")
                for issue in contract_checks.get("errors") or []:
                    if isinstance(issue, Mapping):
                        reasons.append(f"contract_error:{issue.get('code')}")
        elif dataset_status != "OK":
            status = MVP_STATUS_INSUFFICIENT_EVIDENCE
            reasons.extend(split.get("reasons") or [dataset_status])
        elif require_real_holdout and not holdout_real:
            status = MVP_STATUS_INSUFFICIENT_SCENE_DIVERSITY
            reasons.append("holdout_has_no_real_carla_episode")
        elif not candidates:
            status = MVP_STATUS_SCENE_SPECIFIC
            reasons.append("behavior_absent_in_holdout_scenes")
        elif not source_features:
            status = MVP_STATUS_INSUFFICIENT_EVIDENCE
            reasons.append("source_features_missing")
        else:
            blockers_seen: set[str] = set()
            comparable_seen = False
            for holdout_feature in candidates:
                scene_id = str(holdout_feature.get("identity", {}).get("scene_id"))
                scene_best: Optional[dict] = None
                for source_feature in source_features:
                    blockers = compatibility_blockers(source_feature, holdout_feature)
                    if blockers:
                        blockers_seen.update(str(item) for item in blockers)
                        continue
                    distance = pair_distance(source_feature, holdout_feature)
                    if not distance or distance.get("distance") is None:
                        blockers_seen.update(
                            str(item) for item in (distance or {}).get("blockers") or []
                        )
                        continue
                    comparable_seen = True
                    record = {
                        "holdout_feature_id": holdout_feature.get("feature_id"),
                        "source_feature_id": source_feature.get("feature_id"),
                        "distance": distance.get("distance"),
                        "compared": distance.get("compared"),
                        "missing": distance.get("missing"),
                        "holdout_episode_id": holdout_feature.get("identity", {}).get("episode_id"),
                        "source_episode_id": source_feature.get("identity", {}).get("episode_id"),
                    }
                    if scene_best is None or record["distance"] < scene_best["distance"]:
                        scene_best = record
                    if best_pair is None or record["distance"] < best_pair["distance"]:
                        best_pair = record
                        best_feature = holdout_feature
                holdout_scene_results[scene_id] = {
                    "scene_id": scene_id,
                    "episode_ids": sorted(
                        {
                            str(feature.get("identity", {}).get("episode_id"))
                            for feature in candidates
                            if feature.get("identity", {}).get("scene_id") == scene_id
                        }
                    ),
                    "feature_count": sum(
                        1
                        for feature in candidates
                        if feature.get("identity", {}).get("scene_id") == scene_id
                    ),
                    "semantic_pair": scene_best,
                    "semantic_status": (
                        "COMPATIBLE"
                        if scene_best and scene_best["distance"] <= merge_distance
                        else "SIMILARITY_ABOVE_THRESHOLD"
                        if scene_best
                        else "NO_COMPATIBLE_PAIR"
                    ),
                    "semantic_blockers": sorted(blockers_seen),
                }
            if best_pair is None:
                if blockers_seen:
                    status = MVP_STATUS_VALIDATION_FAILED
                    reasons.extend(sorted(blockers_seen)[:8])
                elif comparable_seen:
                    status = MVP_STATUS_INSUFFICIENT_EVIDENCE
                    reasons.append("no_comparable_feature_dimensions")
                else:
                    status = MVP_STATUS_INSUFFICIENT_EVIDENCE
                    reasons.append("no_comparable_holdout_pair")
            elif best_pair["distance"] > merge_distance:
                status = MVP_STATUS_INSUFFICIENT_EVIDENCE
                reasons.append("similarity_above_merge_distance")
            elif scene_specific:
                status = MVP_STATUS_SCENE_SPECIFIC
                reasons.extend(
                    f"source_scene_specific:{item.get('code')}={item.get('value')}"
                    for item in scene_specific
                )
            else:
                parameter_evidence = _parameter_evidence(contract, best_feature)
                if not parameter_evidence["ok"]:
                    status = MVP_STATUS_INSUFFICIENT_EVIDENCE
                    reasons.extend(parameter_evidence["reasons"])
                else:
                    status = MVP_STATUS_CROSS_SCENE_VALIDATED
                    reasons.append("semantic_and_parameter_evidence_compatible")

        parameter_evidence = _parameter_evidence(contract, best_feature)
        results.append(
            {
                "contract_candidate_id": contract_id,
                "skill_id": skill_id,
                "version": str(contract.get("version") or ""),
                "behavior_type": behavior_type,
                "motion_class": contract.get("motion_class"),
                "candidate_kind": contract.get("candidate_kind"),
                "source_candidate_id": contract.get("source_candidate_id"),
                "source_cluster_id": contract.get("source_cluster_id"),
                "source_episode_ids": source_episodes,
                "source_scene_ids": source_scenes,
                "source_feature_ids": _source_feature_ids(contract),
                "contract_status": contract_status,
                "contract_validation_status": validation_status,
                "contract_validation_ok": structural_ok,
                "contract_validation_errors": list(contract_checks.get("errors") or []),
                "binding": contract.get("binding"),
                "scene_specific_conditions": scene_specific,
                "holdout_scene_ids": sorted(holdout_scene_ids),
                "holdout_scene_results": holdout_scene_results,
                "best_holdout_pair": best_pair,
                "merge_distance": merge_distance,
                "parameter_evidence": parameter_evidence,
                "status": status,
                "reasons": list(dict.fromkeys(str(reason) for reason in reasons)),
                "production_eligible": False,
                "kernel_authorization_granted": False,
                "motion_authorized": False,
                "contract": dict(contract),
            }
        )

    return {
        "schema": CROSS_SCENE_SCHEMA,
        "created_at_utc": utc_now(),
        "dataset_status": dataset_status,
        "require_real_holdout": require_real_holdout,
        "train_scene_ids": list(split.get("train", {}).get("scene_ids") or []),
        "holdout_scene_ids": sorted(holdout_scene_ids),
        "leakage_checks": dict(split.get("leakage_checks") or {}),
        "merge_distance": merge_distance,
        "status_counts": dict(Counter(result["status"] for result in results)),
        "results": results,
    }


def _parameter_evidence(
    contract: Mapping[str, Any], best_feature: Optional[Mapping[str, Any]]
) -> dict:
    parameters = list(contract.get("parameters") or [])
    if best_feature is None:
        return {
            "status": "NOT_EVALUATED",
            "ok": False,
            "reasons": ["no_holdout_feature"],
            "parameters": [],
            "missing_required_fields": [],
        }
    if not parameters:
        required_codes = list(
            (contract.get("preconditions") or {}).get("contract_requirement_codes") or []
        )
        missing = [
            code
            for code in required_codes
            if not _feature_field_available(best_feature, str(code))
        ]
        return {
            "status": "NO_PARAMETERS" if not missing else "MISSING_EVIDENCE",
            "ok": not missing,
            "reasons": [f"missing_required_field:{code}" for code in missing],
            "parameters": [],
            "required_contract_codes": required_codes,
            "missing_required_fields": missing,
        }
    parameterizable = [
        parameter
        for parameter in parameters
        if parameter.get("parameterizable") is True
        and parameter.get("validated_range") not in (None, {}, [])
    ]
    reasons: list[str] = []
    if not parameterizable:
        reasons.append("observed_only_ranges_are_not_parameterizable")
        reasons.append("no_validated_parameter_range")
    if not contract.get("observed_envelope_expressions"):
        reasons.append("no_generated_parameter_expression")
    required_codes = list(
        (contract.get("preconditions") or {}).get("contract_requirement_codes") or []
    )
    missing = [
        code for code in required_codes if not _feature_field_available(best_feature, str(code))
    ]
    if missing:
        reasons.extend(f"missing_required_field:{code}" for code in missing)
    return {
        "status": (
            "PARAMETERIZABLE"
            if parameterizable and not missing
            else "NOT_PARAMETERIZABLE"
        ),
        "ok": bool(parameterizable) and not missing,
        "reasons": list(dict.fromkeys(reasons)),
        "parameters": parameters,
        "required_contract_codes": required_codes,
        "missing_required_fields": missing,
        "target_measurements_used": {
            "feature_id": best_feature.get("feature_id"),
            "episode_id": (best_feature.get("identity") or {}).get("episode_id"),
            "scene_id": (best_feature.get("identity") or {}).get("scene_id"),
        },
    }


# --------------------------------------------------------------------------- #
# Minimal versioned registry
# --------------------------------------------------------------------------- #


def _history_entry(run_id: str, result: Mapping[str, Any]) -> dict:
    return {
        "run_id": run_id,
        "at_utc": utc_now(),
        "status": result.get("status"),
        "reasons": list(result.get("reasons") or []),
        "contract_validation_status": result.get("contract_validation_status"),
        "holdout_scene_ids": list(result.get("holdout_scene_ids") or []),
        "source_episode_ids": list(result.get("source_episode_ids") or []),
        "source_scene_ids": list(result.get("source_scene_ids") or []),
        "production_eligible": False,
    }


def build_registry(
    cross_scene: Mapping[str, Any],
    *,
    run_id: str,
    existing_path: str | Path | None = None,
) -> dict:
    """Merge cross-scene results into a versioned JSON registry."""

    existing = (
        read_json(existing_path, default=None)
        if existing_path is not None and Path(existing_path).is_file()
        else None
    )
    if existing is not None and existing.get("schema") != REGISTRY_SCHEMA:
        raise MvpError(f"not a cross-scene skill registry: {existing_path}")
    registry = (
        copy.deepcopy(existing)
        if isinstance(existing, Mapping)
        else {
            "schema": REGISTRY_SCHEMA,
            "created_at_utc": utc_now(),
            "skills": {},
        }
    )
    for result in cross_scene.get("results") or []:
        skill_id = str(result.get("skill_id") or "")
        version = str(result.get("version") or "")
        if not skill_id or not version:
            continue
        base_key = f"{skill_id}@{version}"
        key = base_key
        record = registry["skills"].get(key)
        if record is not None and record.get("contract_candidate_id") != result.get(
            "contract_candidate_id"
        ):
            key = f"{base_key}#{result.get('contract_candidate_id')}"
            record = registry["skills"].get(key)
        history = list(record.get("history") or []) if record else []
        history.append(_history_entry(run_id, result))
        registry["skills"][key] = {
            "key": key,
            "skill_id": skill_id,
            "version": version,
            "behavior_type": result.get("behavior_type"),
            "motion_class": result.get("motion_class"),
            "candidate_kind": result.get("candidate_kind"),
            "contract_candidate_id": result.get("contract_candidate_id"),
            "source_candidate_id": result.get("source_candidate_id"),
            "source_cluster_id": result.get("source_cluster_id"),
            "source_episode_ids": list(result.get("source_episode_ids") or []),
            "source_scene_ids": list(result.get("source_scene_ids") or []),
            "source_feature_ids": list(result.get("source_feature_ids") or []),
            "contract_validation_status": result.get("contract_validation_status"),
            "validation_status": result.get("status"),
            "reason": list(result.get("reasons") or []),
            "parameter_evidence": result.get("parameter_evidence"),
            "holdout_scene_results": result.get("holdout_scene_results"),
            "production_eligible": False,
            "kernel_authorization_granted": False,
            "motion_authorized": False,
            "contract": result.get("contract"),
            "history": history,
            "latest_run_id": run_id,
        }
    registry["updated_at_utc"] = utc_now()
    registry["latest_run_id"] = run_id
    return registry


def save_registry(registry: Mapping[str, Any], path: str | Path) -> Path:
    return write_json_atomic(path, dict(registry))


def query_registry(
    registry: Mapping[str, Any],
    *,
    behavior_type: Optional[str] = None,
    status: Optional[str] = None,
) -> list[dict]:
    rows = []
    for record in (registry.get("skills") or {}).values():
        if behavior_type is not None and record.get("behavior_type") != behavior_type:
            continue
        if status is not None and record.get("validation_status") != status:
            continue
        rows.append(dict(record))
    return sorted(rows, key=lambda item: item["key"])


# --------------------------------------------------------------------------- #
# Retrieval / instantiation
# --------------------------------------------------------------------------- #


def _target_features_by_behavior(
    features: Sequence[Mapping[str, Any]], scene_id: str
) -> dict[str, list[Mapping[str, Any]]]:
    grouped: dict[str, list[Mapping[str, Any]]] = defaultdict(list)
    for feature in features:
        identity = feature.get("identity") or {}
        if identity.get("scene_id") != scene_id:
            continue
        grouped[str(identity.get("behavior_type"))].append(feature)
    return grouped


def retrieve_for_scene(
    registry: Mapping[str, Any],
    *,
    target_scene_id: str,
    target_features: Sequence[Mapping[str, Any]],
    required_behaviors: Sequence[str] = (),
) -> dict:
    """Evidence-first retrieval. Never copies source-scene parameter values."""

    behaviors = list(required_behaviors) or sorted(
        {
            str(record.get("behavior_type"))
            for record in (registry.get("skills") or {}).values()
            if record.get("behavior_type")
        }
    )
    grouped = _target_features_by_behavior(target_features, target_scene_id)
    results: list[dict] = []
    for behavior in behaviors:
        candidates = query_registry(registry, behavior_type=behavior)
        evaluated = []
        for record in candidates:
            status = str(record.get("validation_status"))
            source_scenes = list(record.get("source_scene_ids") or [])
            applicable = status == MVP_STATUS_CROSS_SCENE_VALIDATED or (
                status == MVP_STATUS_SCENE_SPECIFIC and target_scene_id in source_scenes
            )
            reasons: list[str] = []
            if status == MVP_STATUS_SCENE_SPECIFIC and target_scene_id not in source_scenes:
                reasons.append("scene_specific_scope")
            elif status == MVP_STATUS_VALIDATION_FAILED:
                reasons.append("validation_failed")
            elif status == MVP_STATUS_INSUFFICIENT_EVIDENCE:
                reasons.append("insufficient_evidence")
            elif status == MVP_STATUS_INSUFFICIENT_SCENE_DIVERSITY:
                reasons.append("insufficient_scene_diversity")
            parameterization = {
                "status": "NOT_ATTEMPTED",
                "parameters": {},
                "reasons": [],
            }
            usable = False
            if applicable:
                target_feature = (grouped.get(behavior) or [None])[0]
                if target_feature is None:
                    parameterization = {
                        "status": "MISSING_TARGET_EVIDENCE",
                        "parameters": {},
                        "reasons": ["no_target_behavior_feature"],
                    }
                else:
                    evidence = _parameter_evidence(record.get("contract") or {}, target_feature)
                    parameterization = {
                        "status": evidence["status"],
                        "parameters": (
                            {}
                            if evidence["status"] in {"NO_PARAMETERS", "PARAMETERIZABLE"}
                            else {}
                        ),
                        "observed_parameter_ranges": {
                            parameter.get("name"): {
                                "observed_min": parameter.get("observed_min"),
                                "observed_max": parameter.get("observed_max"),
                                "validated_range": parameter.get("validated_range"),
                            }
                            for parameter in evidence.get("parameters") or []
                        },
                        "reasons": evidence["reasons"],
                        "missing_required_fields": evidence.get("missing_required_fields", []),
                        "target_measurements_used": evidence.get("target_measurements_used"),
                    }
                    usable = evidence["ok"]
                    if evidence["ok"]:
                        parameterization["parameters"] = {
                            parameter.get("name"): "TARGET_MEASUREMENT_REQUIRED"
                            for parameter in evidence.get("parameters") or []
                        }
            evaluated.append(
                {
                    "key": record.get("key"),
                    "skill_id": record.get("skill_id"),
                    "version": record.get("version"),
                    "validation_status": status,
                    "source_scene_ids": source_scenes,
                    "applicable": applicable,
                    "usable": usable,
                    "match_reasons": (
                        ["cross_scene_validated"]
                        if status == MVP_STATUS_CROSS_SCENE_VALIDATED
                        else ["source_scene_match"]
                        if applicable
                        else []
                    ),
                    "not_applicable_reasons": reasons,
                    "parameterization": parameterization,
                    "production_eligible": False,
                }
            )
        priority = {
            MVP_STATUS_CROSS_SCENE_VALIDATED: 0,
            MVP_STATUS_SCENE_SPECIFIC: 1,
            MVP_STATUS_INSUFFICIENT_EVIDENCE: 2,
            MVP_STATUS_VALIDATION_FAILED: 3,
            MVP_STATUS_INSUFFICIENT_SCENE_DIVERSITY: 4,
        }
        evaluated.sort(
            key=lambda item: (
                0 if item["usable"] else 1,
                priority.get(item["validation_status"], 9),
                item["key"],
            )
        )
        selected = next((item for item in evaluated if item["usable"]), None)
        applicable_any = any(item["applicable"] for item in evaluated)
        results.append(
            {
                "behavior_type": behavior,
                "target_scene_id": target_scene_id,
                "candidate_count": len(evaluated),
                "applicable_count": sum(1 for item in evaluated if item["applicable"]),
                "selected": selected,
                "status": (
                    "READY_FOR_PARAMETER_BINDING"
                    if selected
                    else "NOT_PARAMETERIZABLE"
                    if applicable_any
                    else "NO_APPLICABLE_SKILL"
                ),
                "candidates": evaluated,
                "motion_authorized": False,
                "production_eligible": False,
            }
        )
    return {
        "schema": RETRIEVAL_SCHEMA,
        "created_at_utc": utc_now(),
        "target_scene_id": target_scene_id,
        "required_behaviors": behaviors,
        "status_counts": dict(Counter(row["status"] for row in results)),
        "results": results,
        "motion_authorized": False,
        "production_eligible": False,
    }


# --------------------------------------------------------------------------- #
# End-to-end run
# --------------------------------------------------------------------------- #


def _write_features(path: Path, dataset: Mapping[str, Any]) -> Path:
    payload = {
        "schema": dataset.get("schema"),
        "created_at_utc": utc_now(),
        "input_root": dataset.get("input_root"),
        "canonical_index_schema": dataset.get("canonical_index_schema"),
        "dataset_sha256": dataset.get("dataset_sha256"),
        "episode_count": dataset.get("episode_count"),
        "behavior_feature_count": dataset.get("behavior_feature_count"),
        "episodes": dataset.get("episodes", []),
        "features": dataset.get("features", []),
    }
    return write_json_atomic(path, payload)


def _read_json_list(path: Path, key: str) -> list[dict]:
    payload = read_json(path, default=None)
    if not isinstance(payload, Mapping):
        raise MvpError(f"missing artifact: {path}")
    rows = payload.get(key)
    if not isinstance(rows, list):
        raise MvpError(f"artifact {path} has no {key!r} list")
    return [dict(row) for row in rows]


def _stage_manifest(run_dir: Path, run_id: str, stage: str, status: str, **extra: Any) -> None:
    path = run_dir / "run_manifest.json"
    payload = read_json(path, default={}) or {}
    stages = list(payload.get("stages") or [])
    stages.append({"stage": stage, "status": status, "at_utc": utc_now(), **extra})
    payload.update(
        {
            "schema": RUN_SCHEMA,
            "run_id": run_id,
            "updated_at_utc": utc_now(),
            "status": (
                "completed"
                if status == "completed"
                else "failed"
                if status == "failed"
                else payload.get("status", "running")
            ),
            "stages": stages,
        }
    )
    write_json_atomic(path, payload)


def run_mvp(
    *,
    evidence_root: str | Path = "docs/evidence",
    explicit_episode_roots: Sequence[str | Path] = (),
    canonical_root: str | Path | None = None,
    runs_root: str | Path = DEFAULT_RUNS_ROOT,
    run_id: Optional[str] = None,
    holdout_scenes: Sequence[str] = (),
    train_scenes: Sequence[str] = (),
    merge_distance: float = DEFAULT_MERGE_DISTANCE,
    stage: str = "all",
    retrieve_scene: Optional[str] = None,
    retrieve_behaviors: Sequence[str] = (),
    require_real_episodes: bool = True,
    repo_root: str | Path | None = None,
) -> dict:
    """Run one reproducible MVP iteration and write a self-contained run dir."""

    repo = Path(repo_root).resolve() if repo_root is not None else Path(__file__).resolve().parents[4]
    run_id = run_id or f"run-{datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')}"
    run_dir = (Path(runs_root).resolve() / run_id)
    if stage == "all" and run_dir.exists() and any(run_dir.iterdir()):
        raise MvpError(f"run directory already exists: {run_dir}")
    run_dir.mkdir(parents=True, exist_ok=True)
    if not (run_dir / "run_manifest.json").is_file():
        write_json_atomic(
            run_dir / "run_manifest.json",
            {
                "schema": RUN_SCHEMA,
                "run_id": run_id,
                "created_at_utc": utc_now(),
                "status": "running",
                "stage": stage,
                "code_version": _code_version(repo),
                "config": {
                    "evidence_root": str(Path(evidence_root).resolve()),
                    "explicit_episode_roots": [str(item) for item in explicit_episode_roots],
                    "canonical_root": None if canonical_root is None else str(Path(canonical_root).resolve()),
                    "holdout_scenes": list(holdout_scenes),
                    "train_scenes": list(train_scenes),
                    "merge_distance": merge_distance,
                    "retrieve_scene": retrieve_scene,
                    "retrieve_behaviors": list(retrieve_behaviors),
                    "require_real_episodes": require_real_episodes,
                },
                "stages": [],
            },
        )
    _stage_manifest(run_dir, run_id, stage, "started")

    canonical_path = run_dir / "canonical"
    split_path = run_dir / "split.json"
    train_root = run_dir / "train" / "canonical"
    holdout_root = run_dir / "holdout" / "canonical"
    discovery_root = run_dir / "train" / "discovery"
    contracts_root = run_dir / "train" / "contracts"
    validation_root = run_dir / "train" / "validation"
    holdout_features_path = run_dir / "holdout" / "features.json"
    cross_scene_path = run_dir / "cross_scene.json"
    registry_path = run_dir / "skill_registry.json"
    retrieval_path = run_dir / "retrieval.json"

    def _ensure_canonical() -> tuple[Path, dict]:
        if canonical_root is not None:
            source = Path(canonical_root).resolve()
            index = read_json(source / "index.json", default=None)
            if not isinstance(index, Mapping):
                raise MvpError(f"not a canonical root: {source}")
            return source, index
        if not (canonical_path / "index.json").is_file():
            build_canonical_dataset(
                evidence_root,
                canonical_path,
                explicit_episode_roots=explicit_episode_roots,
                repo_root=repo,
            )
        index = read_json(canonical_path / "index.json", default=None)
        if not isinstance(index, Mapping):
            raise MvpError(f"canonical build did not produce an index: {canonical_path}")
        return canonical_path, index

    def _ensure_split() -> dict:
        if split_path.is_file():
            return read_json(split_path, default={}) or {}
        source, index = _ensure_canonical()
        split = plan_scene_split(
            source,
            index,
            holdout_scenes=holdout_scenes,
            train_scenes=train_scenes,
            require_real=require_real_episodes,
        )
        write_json_atomic(split_path, split)
        return split

    def _ensure_roots(split: Mapping[str, Any]) -> tuple[Path, Path]:
        source, _ = _ensure_canonical()
        if not (train_root / "index.json").is_file():
            filter_canonical_root(
                source, train_root, split.get("train", {}).get("episode_ids") or []
            )
        if not (holdout_root / "index.json").is_file():
            filter_canonical_root(
                source, holdout_root, split.get("holdout", {}).get("episode_ids") or []
            )
        return train_root, holdout_root

    def _ensure_discovery() -> dict:
        _ensure_roots(_ensure_split())
        if not (discovery_root / "features.json").is_file():
            run_behavior_discovery(train_root, discovery_root, merge_distance=merge_distance)
        return read_json(discovery_root / "features.json", default={}) or {}

    def _ensure_contracts() -> list[dict]:
        _ensure_discovery()
        if not (contracts_root / "contract_candidates.json").is_file():
            generate_contract_candidates(discovery_root, contracts_root)
        return _read_json_list(contracts_root / "contract_candidates.json", "candidates")

    def _ensure_validation() -> list[dict]:
        _ensure_contracts()
        if not (validation_root / "candidate_validation.json").is_file():
            validate_contract_candidates(contracts_root, validation_root)
        return _read_json_list(validation_root / "candidate_validation.json", "candidates")

    def _ensure_holdout_features() -> dict:
        split = _ensure_split()
        _ensure_roots(split)
        if not holdout_features_path.is_file():
            dataset = extract_dataset_features(holdout_root)
            _write_features(holdout_features_path, dataset)
        return read_json(holdout_features_path, default={}) or {}

    def _ensure_cross_scene() -> dict:
        split = _ensure_split()
        train_features = _ensure_discovery()
        contracts = _ensure_contracts()
        validation = _ensure_validation()
        holdout_features = _ensure_holdout_features()
        if not cross_scene_path.is_file():
            result = cross_scene_validate_contracts(
                contracts,
                validation,
                train_features,
                holdout_features,
                split,
                merge_distance=merge_distance,
                require_real_holdout=require_real_episodes,
            )
            write_json_atomic(cross_scene_path, result)
        return read_json(cross_scene_path, default={}) or {}

    def _ensure_registry() -> dict:
        cross = _ensure_cross_scene()
        if not registry_path.is_file():
            registry = build_registry(cross, run_id=run_id)
            save_registry(registry, registry_path)
        return read_json(registry_path, default={}) or {}

    def _ensure_retrieval() -> dict:
        registry = _ensure_registry()
        split = _ensure_split()
        train_features = _ensure_discovery()
        holdout_features = _ensure_holdout_features()
        all_features = list(train_features.get("features") or []) + list(
            holdout_features.get("features") or []
        )
        target_scenes = (
            [retrieve_scene]
            if retrieve_scene
            else sorted(
                set(split.get("holdout", {}).get("scene_ids") or [])
                | set(split.get("train", {}).get("scene_ids") or [])
            )
        )
        if not target_scenes:
            return {
                "schema": RETRIEVAL_SCHEMA,
                "target_scene_ids": [],
                "scenes": {},
                "status_counts": {},
            }
        scenes: dict[str, Any] = {}
        for target_scene in target_scenes:
            scenes[target_scene] = retrieve_for_scene(
                registry,
                target_scene_id=str(target_scene),
                target_features=all_features,
                required_behaviors=retrieve_behaviors,
            )
        payload = {
            "schema": RETRIEVAL_SCHEMA,
            "created_at_utc": utc_now(),
            "target_scene_ids": sorted(scenes),
            "scenes": scenes,
            "status_counts": {
                scene: result.get("status_counts") for scene, result in scenes.items()
            },
            "motion_authorized": False,
            "production_eligible": False,
        }
        write_json_atomic(retrieval_path, payload)
        return payload

    completed: list[str] = []
    try:
        if stage in ("all", "canonical"):
            _ensure_canonical()
            _ensure_split()
            completed.append("canonical")
            _stage_manifest(run_dir, run_id, "canonical", "completed")
        if stage in ("all", "discover"):
            _ensure_discovery()
            completed.append("discover")
            _stage_manifest(run_dir, run_id, "discover", "completed")
        if stage in ("all", "contracts"):
            _ensure_contracts()
            completed.append("contracts")
            _stage_manifest(run_dir, run_id, "contracts", "completed")
        if stage in ("all", "validate"):
            _ensure_validation()
            completed.append("validate")
            _stage_manifest(run_dir, run_id, "validate", "completed")
        if stage in ("all", "cross-scene"):
            _ensure_cross_scene()
            completed.append("cross-scene")
            _stage_manifest(run_dir, run_id, "cross-scene", "completed")
        if stage in ("all", "registry"):
            _ensure_registry()
            completed.append("registry")
            _stage_manifest(run_dir, run_id, "registry", "completed")
        if stage in ("all", "retrieve"):
            _ensure_retrieval()
            completed.append("retrieve")
            _stage_manifest(run_dir, run_id, "retrieve", "completed")
    except Exception as exc:  # noqa: BLE001 - recorded, never hidden
        _stage_manifest(
            run_dir,
            run_id,
            stage,
            "failed",
            completed_stages=completed,
            error=f"{type(exc).__name__}: {exc}",
        )
        raise

    split = _ensure_split()
    discovery_features = _ensure_discovery() if (discovery_root / "features.json").is_file() else {}
    contracts = (
        _read_json_list(contracts_root / "contract_candidates.json", "candidates")
        if (contracts_root / "contract_candidates.json").is_file()
        else []
    )
    validation = (
        _read_json_list(validation_root / "candidate_validation.json", "candidates")
        if (validation_root / "candidate_validation.json").is_file()
        else []
    )
    cross_scene = read_json(cross_scene_path, default={}) or {}
    registry = read_json(registry_path, default={}) or {}
    retrieval = read_json(retrieval_path, default={}) or {}
    summary = {
        "schema": RUN_SCHEMA,
        "run_id": run_id,
        "created_at_utc": utc_now(),
        "code_version": _code_version(repo),
        "completed_stages": completed,
        "dataset": {
            "episode_count": split.get("scene_groups") and sum(
                len(group["episode_ids"]) for group in split["scene_groups"].values()
            ),
            "scene_groups": split.get("scene_groups"),
            "dataset_status": split.get("dataset_status"),
            "reasons": split.get("reasons"),
            "train": split.get("train"),
            "holdout": split.get("holdout"),
            "excluded_episode_ids": split.get("excluded_episode_ids"),
            "leakage_checks": split.get("leakage_checks"),
        },
        "discovery": {
            "episode_count": discovery_features.get("episode_count"),
            "behavior_feature_count": discovery_features.get("behavior_feature_count"),
        },
        "contracts": {
            "count": len(contracts),
            "behavior_types": dict(Counter(row.get("behavior_type") for row in contracts)),
            "status_counts": dict(Counter(row.get("status") for row in contracts)),
        },
        "contract_validation": {
            "count": len(validation),
            "status_counts": dict(Counter(row.get("status") for row in validation)),
        },
        "cross_scene": {
            "dataset_status": cross_scene.get("dataset_status"),
            "status_counts": cross_scene.get("status_counts"),
            "merge_distance": cross_scene.get("merge_distance"),
            "leakage_checks": cross_scene.get("leakage_checks"),
        },
        "registry": {
            "skill_count": len(registry.get("skills") or {}),
            "status_counts": dict(
                Counter(
                    record.get("validation_status")
                    for record in (registry.get("skills") or {}).values()
                )
            ),
            "production_eligible_count": sum(
                1
                for record in (registry.get("skills") or {}).values()
                if record.get("production_eligible") is True
            ),
        },
        "retrieval": {
            "target_scene_ids": retrieval.get("target_scene_ids"),
            "status_counts": retrieval.get("status_counts"),
            "scenes": {
                scene: {
                    "status_counts": result.get("status_counts"),
                    "behaviors": [
                        {
                            "behavior_type": row.get("behavior_type"),
                            "status": row.get("status"),
                            "candidate_count": row.get("candidate_count"),
                            "applicable_count": row.get("applicable_count"),
                            "selected_key": (row.get("selected") or {}).get("key"),
                            "parameterization": (
                                (
                                    (row.get("selected") or {})
                                    .get("parameterization", {})
                                    .get("status")
                                )
                                if row.get("selected") is not None
                                else next(
                                    (
                                        candidate.get("parameterization", {}).get("status")
                                        for candidate in row.get("candidates") or []
                                        if candidate.get("applicable")
                                    ),
                                    None,
                                )
                            ),
                            "reasons": list(
                                dict.fromkeys(
                                    [
                                        *(
                                            []
                                            if row.get("selected") is None
                                            else row["selected"].get("not_applicable_reasons", [])
                                        ),
                                        *(
                                            []
                                            if row.get("selected") is None
                                            else (
                                                row["selected"]
                                                .get("parameterization", {})
                                                .get("reasons", [])
                                            )
                                        ),
                                        *[
                                            reason
                                            for candidate in row.get("candidates") or []
                                            if candidate.get("applicable")
                                            for reason in [
                                                *candidate.get("not_applicable_reasons", []),
                                                *candidate.get("parameterization", {}).get(
                                                    "reasons", []
                                                ),
                                            ]
                                        ],
                                    ]
                                )
                            ),
                        }
                        for row in result.get("results") or []
                    ],
                }
                for scene, result in (retrieval.get("scenes") or {}).items()
            },
        },
        "limitations": [
            "Offline learning only: no CARLA session, Agent-Kernel session, model call or motion.",
            "Contract candidates remain evidence-only; every production_eligible flag is false and no Kernel authorization exists.",
            "Motion parameter ranges are observed-only; no validated/safe range or parameter expression exists, so motion candidates are not parameterizable.",
            "Cross-scene validation uses whole scene groups; derived/replay episodes are excluded from train and holdout.",
            "Source-scene target identities are recorded as scene-specific conditions; they are not treated as general Skill parameters.",
        ],
        "artifacts": {
            "canonical": str(canonical_path if canonical_root is None else Path(canonical_root).resolve()),
            "split": str(split_path),
            "train_canonical": str(train_root),
            "holdout_canonical": str(holdout_root),
            "train_discovery": str(discovery_root),
            "train_contracts": str(contracts_root),
            "train_validation": str(validation_root),
            "holdout_features": str(holdout_features_path),
            "cross_scene": str(cross_scene_path),
            "registry": str(registry_path),
            "retrieval": str(retrieval_path),
        },
    }
    write_json_atomic(run_dir / "summary.json", summary)
    _stage_manifest(run_dir, run_id, stage, "completed", completed_stages=completed)
    _write_report(run_dir, summary)
    return summary


def _write_report(run_dir: Path, summary: Mapping[str, Any]) -> Path:
    lines = [
        "# CAP-LEARN-02-05-MVP run",
        "",
        f"Run id: `{summary['run_id']}`",
        "",
        "## Data",
        "",
        f"- Episodes: **{summary['dataset'].get('episode_count')}**",
        f"- Dataset status: `{summary['dataset'].get('dataset_status')}`",
        f"- Train scenes: {', '.join(summary['dataset']['train'].get('scene_ids') or [])}",
        f"- Holdout scenes: {', '.join(summary['dataset']['holdout'].get('scene_ids') or [])}",
        f"- Leakage checks: {json.dumps(summary['dataset'].get('leakage_checks'), ensure_ascii=False)}",
        "",
        "## Learning",
        "",
        f"- Features: **{summary['discovery'].get('behavior_feature_count')}**",
        f"- Contract candidates: **{summary['contracts'].get('count')}**",
        f"- Contract validation status: {json.dumps(summary['contract_validation'].get('status_counts'), ensure_ascii=False)}",
        f"- Cross-scene status: {json.dumps(summary['cross_scene'].get('status_counts'), ensure_ascii=False)}",
        "",
        "## Registry and retrieval",
        "",
        f"- Registry skills: **{summary['registry'].get('skill_count')}**",
        f"- Production eligible: **{summary['registry'].get('production_eligible_count')}**",
        f"- Retrieval targets: {', '.join(summary['retrieval'].get('target_scene_ids') or [])}",
        f"- Retrieval status: {json.dumps(summary['retrieval'].get('status_counts'), ensure_ascii=False)}",
        "",
        "## Boundaries",
        "",
    ]
    lines.extend(f"- {item}" for item in summary.get("limitations") or [])
    lines.extend(
        [
            "",
            "No CARLA, Agent-Kernel, model call or vehicle motion was started by this run.",
            "Production eligibility is false for every learned record.",
            "",
        ]
    )
    path = run_dir / "REPORT.md"
    path.write_text("\n".join(lines), encoding="utf-8")
    return path