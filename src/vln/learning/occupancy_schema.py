"""Versioned schema for LEARN-01 occupancy samples.

The sample keeps four facts strictly apart:

* ``observation`` - measured camera/scene geometry and the actual model input;
* ``model_prediction`` - what the VLM answered, including the raw text;
* ``carla_ground_truth`` - labels derived only from recorded CARLA actor
  geometry, never from a model answer or an image impression;
* ``learning`` - supervision/completeness metadata about the sample itself.

``occupancy``, ``obstacle_relation`` and ``evidence_validity`` are separate
concepts. ``evidence_validity`` is a production-pipeline judgement (for example
``INVALID`` when identity was not verified); it is stored as an auxiliary label
and never converted into an occupancy ground truth.
"""

from __future__ import annotations

import re
from typing import Any, Mapping, Sequence

SCHEMA_VERSION = "vln.learn.adjacent_parking_occupancy.sample.v1"

OCCUPANCY_VACANT = "VACANT"
OCCUPANCY_OCCUPIED = "OCCUPIED"
OCCUPANCY_UNKNOWN = "UNKNOWN"
OCCUPANCY_LABELS = (OCCUPANCY_VACANT, OCCUPANCY_OCCUPIED, OCCUPANCY_UNKNOWN)

RELATION_INSIDE = "INSIDE_TARGET"
RELATION_OUTSIDE = "OUTSIDE_TARGET"
RELATION_INTERSECTS = "INTERSECTS_TARGET"
RELATION_UNKNOWN = "UNKNOWN"
RELATION_LABELS = (
    RELATION_INSIDE,
    RELATION_OUTSIDE,
    RELATION_INTERSECTS,
    RELATION_UNKNOWN,
)

SUPERVISION_LABELED = "LABELED"
SUPERVISION_PARTIAL = "PARTIALLY_LABELED"
SUPERVISION_UNLABELED = "UNLABELED"
SUPERVISION_LABELS = (
    SUPERVISION_LABELED,
    SUPERVISION_PARTIAL,
    SUPERVISION_UNLABELED,
)

ELIGIBILITY_SFT = "OCCUPANCY_SFT"
ELIGIBILITY_EVIDENCE = "EVIDENCE_VALIDITY"
ELIGIBILITY_ANALYSIS = "ANALYSIS_ONLY"
ELIGIBILITY_EXCLUDED = "EXCLUDED"
ELIGIBILITY_LABELS = (
    ELIGIBILITY_SFT,
    ELIGIBILITY_EVIDENCE,
    ELIGIBILITY_ANALYSIS,
    ELIGIBILITY_EXCLUDED,
)

INPUT_REGION_MATCHED = "MATCHED"
INPUT_REGION_MISMATCHED = "MISMATCHED"
INPUT_REGION_UNKNOWN = "UNKNOWN"
INPUT_REGION_STATUSES = (
    INPUT_REGION_MATCHED,
    INPUT_REGION_MISMATCHED,
    INPUT_REGION_UNKNOWN,
)

CONFIDENCE_HIGH = "HIGH"
CONFIDENCE_MEDIUM = "MEDIUM"
CONFIDENCE_LOW = "LOW"
CONFIDENCE_NONE = "NONE"
CONFIDENCE_LABELS = (
    CONFIDENCE_HIGH,
    CONFIDENCE_MEDIUM,
    CONFIDENCE_LOW,
    CONFIDENCE_NONE,
)

SPLIT_TRAIN = "train"
SPLIT_VALIDATION = "validation"
SPLIT_TEST = "test"
SPLIT_UNSPLIT = "unsplit"
SPLIT_LABELS = (SPLIT_TRAIN, SPLIT_VALIDATION, SPLIT_TEST, SPLIT_UNSPLIT)

ROLE_TARGET = "REQUESTED_TARGET"
ROLE_ADJACENT = "ADJACENT_CANDIDATE"
ROLE_ONLY = "ONLY_OBSERVED_BAY"
ROLE_LABELS = (ROLE_TARGET, ROLE_ADJACENT, ROLE_ONLY)

TASK_TYPE = "adjacent_parking_occupancy"
TASK_VARIANTS = (
    "binding_candidate_set",
    "target_verification",
    "single_target_observation",
)

_SAMPLE_ID_RE = re.compile(r"^learn01-[0-9a-f]{16}$")

_OCCUPANCY_ALIASES = {
    "vacant": OCCUPANCY_VACANT,
    "free": OCCUPANCY_VACANT,
    "empty": OCCUPANCY_VACANT,
    "空闲": OCCUPANCY_VACANT,
    "occupied": OCCUPANCY_OCCUPIED,
    "占用": OCCUPANCY_OCCUPIED,
    "unknown": OCCUPANCY_UNKNOWN,
    "无法确定": OCCUPANCY_UNKNOWN,
    "": OCCUPANCY_UNKNOWN,
}


def normalize_occupancy(value: Any) -> str | None:
    """Map a production/model label to the schema enum.

    ``None`` means "no prediction was produced"; an unrecognised non-empty
    value becomes ``UNKNOWN`` rather than being guessed.
    """

    if value is None:
        return None
    text = str(value).strip()
    if not text:
        return OCCUPANCY_UNKNOWN
    return _OCCUPANCY_ALIASES.get(text.lower(), OCCUPANCY_UNKNOWN)


def sample_id_components(
    *,
    episode_id: str,
    source_record_path: str,
    record_kind: str,
    role: str,
    target_bay_id: str | None,
) -> dict[str, str]:
    return {
        "schema_version": SCHEMA_VERSION,
        "episode_id": episode_id,
        "source_record_path": source_record_path,
        "record_kind": record_kind,
        "role": role,
        "target_bay_id": target_bay_id or "",
    }


def _require_mapping(errors: list[str], value: Any, path: str) -> bool:
    if not isinstance(value, Mapping):
        errors.append(f"{path}: expected object, got {type(value).__name__}")
        return False
    return True


def _require_list(errors: list[str], value: Any, path: str) -> bool:
    if not isinstance(value, list):
        errors.append(f"{path}: expected array, got {type(value).__name__}")
        return False
    return True


def _require_str(errors: list[str], value: Any, path: str, *, allow_empty: bool = False) -> bool:
    if not isinstance(value, str):
        errors.append(f"{path}: expected string, got {type(value).__name__}")
        return False
    if not allow_empty and not value.strip():
        errors.append(f"{path}: must not be empty")
        return False
    return True


def _require_enum(
    errors: list[str],
    value: Any,
    path: str,
    allowed: Sequence[str],
    *,
    allow_none: bool = False,
) -> bool:
    if value is None and allow_none:
        return True
    if value not in allowed:
        errors.append(f"{path}: {value!r} not in {tuple(allowed)}")
        return False
    return True


def _validate_target_entry(errors: list[str], entry: Any, index: int) -> None:
    path = f"targets[{index}]"
    if not _require_mapping(errors, entry, path):
        return
    for key in ("bay_id", "role", "label"):
        if key not in entry:
            errors.append(f"{path}: missing {key}")
    _require_enum(errors, entry.get("role"), f"{path}.role", ROLE_LABELS)
    gt = entry.get("gt")
    if not _require_mapping(errors, gt, f"{path}.gt"):
        return
    _require_enum(
        errors, gt.get("gt_occupancy"), f"{path}.gt.gt_occupancy", OCCUPANCY_LABELS
    )
    _require_enum(
        errors,
        gt.get("gt_obstacle_relation"),
        f"{path}.gt.gt_obstacle_relation",
        RELATION_LABELS,
    )
    model = entry.get("model")
    if not _require_mapping(errors, model, f"{path}.model"):
        return
    _require_enum(
        errors,
        model.get("predicted_occupancy"),
        f"{path}.model.predicted_occupancy",
        OCCUPANCY_LABELS,
        allow_none=True,
    )
    _require_enum(
        errors,
        model.get("predicted_target_identity"),
        f"{path}.model.predicted_target_identity",
        ("TARGET_BOUND", "OTHER_BAY_SELECTED", "UNDETERMINED", "UNKNOWN"),
        allow_none=True,
    )


def validate_sample(sample: Any) -> list[str]:
    """Return schema/semantic errors for one sample (empty list means valid)."""

    errors: list[str] = []
    if not _require_mapping(errors, sample, "sample"):
        return errors

    for key in (
        "schema_version",
        "sample_id",
        "provenance",
        "observation",
        "model_prediction",
        "carla_ground_truth",
        "learning",
        "targets",
    ):
        if key not in sample:
            errors.append(f"missing top-level key {key}")
    if errors:
        return errors

    if sample["schema_version"] != SCHEMA_VERSION:
        errors.append(
            f"schema_version: expected {SCHEMA_VERSION!r}, got {sample['schema_version']!r}"
        )
    if not isinstance(sample["sample_id"], str) or not _SAMPLE_ID_RE.match(
        sample["sample_id"]
    ):
        errors.append("sample_id: expected 'learn01-<16 hex>'")

    provenance = sample["provenance"]
    if _require_mapping(errors, provenance, "provenance"):
        for key in (
            "episode_id",
            "scenario_id",
            "scenario_family",
            "source_files",
            "source_frame_ids",
            "source_timestamps",
            "record_kind",
            "source_record_path",
            "image_path",
            "image_sha256",
            "image_role",
            "image_hash_status",
            "prompt_source",
            "model_response_source",
            "model_name",
            "model_version",
            "scene_config_hash",
        ):
            if key not in provenance:
                errors.append(f"provenance: missing {key}")
        _require_str(errors, provenance.get("episode_id"), "provenance.episode_id")
        _require_list(errors, provenance.get("source_files"), "provenance.source_files")
        _require_list(
            errors, provenance.get("source_frame_ids"), "provenance.source_frame_ids"
        )
        _require_enum(
            errors,
            provenance.get("image_hash_status"),
            "provenance.image_hash_status",
            ("MATCH", "MISMATCH", "MISSING", "UNRECORDED"),
        )

    observation = sample["observation"]
    if _require_mapping(errors, observation, "observation"):
        for key in (
            "camera_world_position",
            "camera_yaw_pitch_roll",
            "camera_fov_deg",
            "image_width",
            "image_height",
            "target_bay_id",
            "target_ground_polygon_world",
            "target_polygon_image_projection",
            "neighboring_bay_ids",
            "visible_actor_ids",
            "occlusion_information",
            "model_input_region",
        ):
            if key not in observation:
                errors.append(f"observation: missing {key}")
        region = observation.get("model_input_region")
        if _require_mapping(errors, region, "observation.model_input_region"):
            _require_enum(
                errors,
                region.get("status"),
                "observation.model_input_region.status",
                INPUT_REGION_STATUSES,
            )

    prediction = sample["model_prediction"]
    if _require_mapping(errors, prediction, "model_prediction"):
        for key in (
            "predicted_target_identity",
            "predicted_occupancy",
            "predicted_obstacle_relation",
            "predicted_evidence_validity",
            "raw_model_response",
            "parsed_model_response",
        ):
            if key not in prediction:
                errors.append(f"model_prediction: missing {key}")
        _require_enum(
            errors,
            prediction.get("predicted_occupancy"),
            "model_prediction.predicted_occupancy",
            OCCUPANCY_LABELS,
            allow_none=True,
        )
        if any(str(key).startswith("gt_") for key in prediction):
            errors.append("model_prediction: must not contain gt_* fields")

    gt = sample["carla_ground_truth"]
    if _require_mapping(errors, gt, "carla_ground_truth"):
        for key in (
            "gt_target_identity",
            "gt_occupancy",
            "gt_obstacle_relation",
            "gt_actor_footprints",
            "gt_target_polygon",
            "gt_footprint_intersections",
            "gt_frame_id",
            "gt_timestamp",
            "gt_label_confidence",
            "gt_label_provenance",
            "gt_available",
        ):
            if key not in gt:
                errors.append(f"carla_ground_truth: missing {key}")
        _require_enum(errors, gt.get("gt_occupancy"), "carla_ground_truth.gt_occupancy", OCCUPANCY_LABELS)
        _require_enum(
            errors,
            gt.get("gt_obstacle_relation"),
            "carla_ground_truth.gt_obstacle_relation",
            RELATION_LABELS,
        )
        _require_enum(
            errors,
            gt.get("gt_label_confidence"),
            "carla_ground_truth.gt_label_confidence",
            CONFIDENCE_LABELS,
        )
        _require_list(
            errors, gt.get("gt_actor_footprints"), "carla_ground_truth.gt_actor_footprints"
        )
        _require_list(
            errors,
            gt.get("gt_footprint_intersections"),
            "carla_ground_truth.gt_footprint_intersections",
        )
        if gt.get("gt_occupancy") in (OCCUPANCY_VACANT, OCCUPANCY_OCCUPIED):
            if not str(gt.get("gt_label_provenance") or "").strip():
                errors.append(
                    "carla_ground_truth: labeled sample requires gt_label_provenance"
                )
            if not isinstance(gt.get("gt_frame_id"), int):
                errors.append("carla_ground_truth: labeled sample requires integer gt_frame_id")
            if gt.get("gt_label_confidence") not in (
                CONFIDENCE_HIGH,
                CONFIDENCE_MEDIUM,
            ):
                errors.append(
                    "carla_ground_truth: labeled sample requires HIGH/MEDIUM confidence"
                )
        if any(str(key).startswith(("predicted_", "model_")) for key in gt):
            errors.append("carla_ground_truth: must not contain model prediction fields")

    learning = sample["learning"]
    if _require_mapping(errors, learning, "learning"):
        for key in (
            "task_type",
            "task_variant",
            "supervision_status",
            "annotation_status",
            "annotation_reason",
            "train_eligibility",
            "exclusion_reason",
            "split_group_id",
            "episode_group_id",
            "split",
            "aux_labels",
        ):
            if key not in learning:
                errors.append(f"learning: missing {key}")
        if learning.get("task_type") != TASK_TYPE:
            errors.append(f"learning.task_type: expected {TASK_TYPE!r}")
        _require_enum(
            errors, learning.get("task_variant"), "learning.task_variant", TASK_VARIANTS
        )
        _require_enum(
            errors,
            learning.get("supervision_status"),
            "learning.supervision_status",
            SUPERVISION_LABELS,
        )
        _require_enum(
            errors,
            learning.get("train_eligibility"),
            "learning.train_eligibility",
            ELIGIBILITY_LABELS,
        )
        _require_enum(errors, learning.get("split"), "learning.split", SPLIT_LABELS)
        aux = learning.get("aux_labels")
        if _require_mapping(errors, aux, "learning.aux_labels"):
            status = aux.get("production_evidence_status")
            if status is not None and not isinstance(status, str):
                errors.append("learning.aux_labels.production_evidence_status: expected string")

    targets = sample["targets"]
    if _require_list(errors, targets, "targets"):
        if not targets:
            errors.append("targets: must contain at least one bay")
        for index, entry in enumerate(targets):
            _validate_target_entry(errors, entry, index)

    # Cross-field semantic invariants.
    gt_occupancy = gt.get("gt_occupancy") if isinstance(gt, Mapping) else None
    supervision = learning.get("supervision_status") if isinstance(learning, Mapping) else None
    eligibility = learning.get("train_eligibility") if isinstance(learning, Mapping) else None
    region_status = (
        observation.get("model_input_region", {}).get("status")
        if isinstance(observation, Mapping)
        and isinstance(observation.get("model_input_region"), Mapping)
        else None
    )
    if supervision == SUPERVISION_LABELED and gt_occupancy not in (
        OCCUPANCY_VACANT,
        OCCUPANCY_OCCUPIED,
    ):
        errors.append("LABELED sample requires a known target gt_occupancy")
    if gt_occupancy == OCCUPANCY_UNKNOWN and supervision == SUPERVISION_LABELED:
        errors.append("UNKNOWN target gt_occupancy cannot be LABELED")
    if eligibility == ELIGIBILITY_SFT:
        if supervision != SUPERVISION_LABELED:
            errors.append("OCCUPANCY_SFT requires supervision_status LABELED")
        if gt_occupancy not in (OCCUPANCY_VACANT, OCCUPANCY_OCCUPIED):
            errors.append("OCCUPANCY_SFT requires known VACANT/OCCUPIED GT")
        if region_status != INPUT_REGION_MATCHED:
            errors.append("OCCUPANCY_SFT requires model input region MATCHED")
        if isinstance(provenance, Mapping) and provenance.get("image_hash_status") != "MATCH":
            errors.append("OCCUPANCY_SFT requires a verified image hash")
        if isinstance(prediction, Mapping) and not str(
            prediction.get("raw_model_response") or ""
        ).strip():
            errors.append("OCCUPANCY_SFT requires the historical raw model response")
    if gt_occupancy == OCCUPANCY_UNKNOWN and eligibility == ELIGIBILITY_SFT:
        errors.append("UNKNOWN GT cannot be OCCUPANCY_SFT")

    if isinstance(targets, list) and isinstance(observation, Mapping):
        target_bay = observation.get("target_bay_id")
        if target_bay:
            matching = [entry for entry in targets if isinstance(entry, Mapping) and entry.get("bay_id") == target_bay]
            if len(matching) != 1:
                errors.append("targets: target_bay_id must appear exactly once")
            else:
                entry_gt = matching[0].get("gt") or {}
                if entry_gt.get("gt_occupancy") != gt_occupancy:
                    errors.append("targets: target entry GT disagrees with top-level GT")
                entry_model = matching[0].get("model") or {}
                if entry_model.get("predicted_occupancy") != prediction.get(
                    "predicted_occupancy"
                ):
                    errors.append(
                        "targets: target entry prediction disagrees with top-level prediction"
                    )

    return errors


def assert_valid(sample: Any) -> None:
    errors = validate_sample(sample)
    if errors:
        raise ValueError("invalid sample: " + "; ".join(errors))
