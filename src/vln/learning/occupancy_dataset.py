"""Build, validate and summarise the LEARN-01 occupancy dataset."""

from __future__ import annotations

import hashlib
import json
from collections import Counter, defaultdict
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping, Sequence

from vln.carla.parking_entities import bay_entity

from .episode_sources import (
    RECORD_BINDING_SET,
    RECORD_SINGLE,
    RECORD_VERIFICATION,
    CandidateSource,
    Episode,
    SourceObservation,
    discover_episodes,
    iter_source_observations,
)
from .occupancy_gt import TargetEvidence, annotate_target
from .occupancy_schema import (
    ELIGIBILITY_ANALYSIS,
    ELIGIBILITY_EVIDENCE,
    ELIGIBILITY_EXCLUDED,
    ELIGIBILITY_SFT,
    INPUT_REGION_MATCHED,
    INPUT_REGION_MISMATCHED,
    INPUT_REGION_UNKNOWN,
    OCCUPANCY_OCCUPIED,
    OCCUPANCY_UNKNOWN,
    OCCUPANCY_VACANT,
    ROLE_ADJACENT,
    ROLE_ONLY,
    ROLE_TARGET,
    SCHEMA_VERSION,
    SPLIT_TEST,
    SPLIT_TRAIN,
    SPLIT_UNSPLIT,
    SPLIT_VALIDATION,
    SUPERVISION_LABELED,
    SUPERVISION_PARTIAL,
    SUPERVISION_UNLABELED,
    TASK_TYPE,
    normalize_occupancy,
    sample_id_components,
    validate_sample,
)

SFT_FORMAT_BINDING = "binding_candidate_lines_v1"
SFT_FORMAT_SINGLE = "single_bay_lines_v1"
VACANT_VISIBILITY_MAX_OCCLUSION = 0.10
TOOL_VERSION = "learn01-occupancy-builder-v1"

_ZH_OCCUPANCY = {
    OCCUPANCY_VACANT: "空闲",
    OCCUPANCY_OCCUPIED: "占用",
    OCCUPANCY_UNKNOWN: "无法确定",
}


@dataclass
class BuildResult:
    samples: list[dict[str, Any]]
    excluded: list[dict[str, Any]]
    episodes_scanned: int
    episodes_extracted: int
    split_groups: dict[str, str]
    warnings: list[str] = field(default_factory=list)


def _display(path: Path | None, root: Path) -> str | None:
    if path is None:
        return None
    try:
        return str(path.resolve().relative_to(root.resolve()))
    except (ValueError, OSError):
        return str(path.resolve())


def _stable_sample_id(
    *,
    episode_id: str,
    source_record_path: str,
    record_kind: str,
    role: str,
    target_bay_id: str | None,
) -> str:
    components = sample_id_components(
        episode_id=episode_id,
        source_record_path=source_record_path,
        record_kind=record_kind,
        role=role,
        target_bay_id=target_bay_id,
    )
    encoded = json.dumps(components, ensure_ascii=False, sort_keys=True).encode("utf-8")
    return "learn01-" + hashlib.sha256(encoded).hexdigest()[:16]


MIN_SPLIT_SAMPLES = 10
MIN_SPLIT_FAMILIES = 2


def assign_splits(
    group_sizes: Mapping[str, int],
    seed: str,
    sft_sizes: Mapping[str, int] | None = None,
) -> dict[str, str]:
    """Deterministic, leak-free family assignment.

    A whole scenario family always lands in exactly one split, so no episode or
    scene geometry can straddle train and test. Families with SFT rows are
    reserved first so validation/test get at least two families and roughly ten
    trainable rows each when the data allows it; the remaining families are
    balanced by total size. Smaller SFT families are reserved first so the
    largest one stays in train.
    """

    total = sum(group_sizes.values())
    if total <= 0:
        return {}
    targets = {
        SPLIT_TRAIN: total * 0.70,
        SPLIT_VALIDATION: total * 0.15,
        SPLIT_TEST: total * 0.15,
    }
    sft_sizes = sft_sizes or {}
    sft_total = sum(sft_sizes.get(group, 0) for group in group_sizes)
    sft_targets = {
        split: sft_total * fraction
        for split, fraction in (
            (SPLIT_TRAIN, 0.70),
            (SPLIT_VALIDATION, 0.15),
            (SPLIT_TEST, 0.15),
        )
    }
    current = {split: 0 for split in targets}
    current_sft = {split: 0 for split in targets}
    families = {split: 0 for split in targets}
    assignment: dict[str, str] = {}

    def name_key(group: str) -> str:
        return hashlib.sha256(f"{seed}:{group}".encode("utf-8")).hexdigest()

    sft_groups = sorted(
        (group for group in group_sizes if sft_sizes.get(group, 0) > 0),
        key=lambda group: (sft_sizes[group], name_key(group)),
    )
    reserved: set[str] = set()
    if len(sft_groups) >= 5:
        quota = {
            SPLIT_VALIDATION: (MIN_SPLIT_FAMILIES, MIN_SPLIT_SAMPLES),
            SPLIT_TEST: (MIN_SPLIT_FAMILIES, MIN_SPLIT_SAMPLES),
        }
        for group in sft_groups:
            # Keep the largest SFT family for train.
            if len(reserved) >= len(sft_groups) - 1:
                break
            deficient = [
                split
                for split in (SPLIT_VALIDATION, SPLIT_TEST)
                if families[split] < quota[split][0]
                or current_sft[split] < quota[split][1]
            ]
            if not deficient:
                break
            split = min(
                deficient,
                key=lambda item: (
                    families[item] / quota[item][0],
                    current_sft[item] / quota[item][1],
                    (SPLIT_VALIDATION, SPLIT_TEST).index(item),
                ),
            )
            assignment[group] = split
            reserved.add(group)
            current[split] += group_sizes[group]
            current_sft[split] += sft_sizes[group]
            families[split] += 1

    remaining = sorted(
        (group for group in group_sizes if group not in reserved),
        key=lambda group: (-group_sizes[group], name_key(group)),
    )

    def score(split: str, group: str) -> float:
        size = group_sizes[group]
        sft = sft_sizes.get(group, 0)
        value = (current[split] + size) / targets[split]
        if sft_total > 0:
            value += (current_sft[split] + sft) / sft_targets[split]
        return value

    for group in remaining:
        split = min(
            targets,
            key=lambda item: (
                score(item, group),
                (SPLIT_TRAIN, SPLIT_VALIDATION, SPLIT_TEST).index(item),
            ),
        )
        assignment[group] = split
        current[split] += group_sizes[group]
        current_sft[split] += sft_sizes.get(group, 0)
        families[split] += 1
    return assignment


def _candidate_by_id(
    candidates: Sequence[CandidateSource], bay_id: str | None
) -> CandidateSource | None:
    if not bay_id:
        return None
    for candidate in candidates:
        if candidate.bay_id == bay_id:
            return candidate
    return None


def _camera_pose(observation: SourceObservation):
    from vln.carla.parking_entities import CameraPose

    camera = observation.camera
    values = [camera.get(key) for key in ("x", "y", "z", "yaw")]
    if any(value is None for value in values):
        return None
    return CameraPose(
        x=float(camera["x"]),
        y=float(camera["y"]),
        z=float(camera["z"]),
        yaw_deg=float(camera["yaw"]),
        pitch_deg=float(camera.get("pitch") or 0.0),
        roll_deg=float(camera.get("roll") or 0.0),
    )


def _force_gt_unknown(gt: dict[str, Any], issue: str) -> dict[str, Any]:
    gt = dict(gt)
    gt["gt_occupancy"] = OCCUPANCY_UNKNOWN
    gt["gt_obstacle_relation"] = "UNKNOWN"
    gt["gt_available"] = False
    gt["gt_label_confidence"] = "NONE"
    issues = list(gt.get("gt_issues") or [])
    if issue not in issues:
        issues.append(issue)
    gt["gt_issues"] = issues
    return gt


def _annotate(
    episode: Episode, observation: SourceObservation, candidate: CandidateSource
) -> dict[str, Any]:
    pose = _camera_pose(observation)
    if pose is None:
        return {
            "gt_target_identity": candidate.bay_id,
            "gt_occupancy": OCCUPANCY_UNKNOWN,
            "gt_obstacle_relation": "UNKNOWN",
            "gt_actor_footprints": [],
            "gt_target_polygon": [],
            "gt_footprint_intersections": [],
            "gt_frame_id": observation.frame_id,
            "gt_timestamp": observation.timestamp,
            "gt_label_confidence": "NONE",
            "gt_label_provenance": "CARLA_MEASURED_ACTOR_CUBOIDS_AT_FRAME",
            "gt_available": False,
            "gt_issues": ["camera_pose_incomplete"],
            "gt_geometry_consistency": {},
            "gt_source_note": candidate.source_note,
        }
    fov = observation.camera.get("fov")
    width = observation.camera.get("width")
    height = observation.camera.get("height")
    evidence = TargetEvidence(
        target_bay_id=candidate.bay_id,
        frame_id=observation.frame_id,
        timestamp=observation.timestamp,
        camera=pose,
        fov_deg=float(fov) if fov is not None else 0.0,
        width=int(width) if width is not None else 0,
        height=int(height) if height is not None else 0,
        projected_corners=(
            [tuple(point) for point in candidate.corners]
            if candidate.corners
            else None
        ),
        floor_z=candidate.floor_z,
        actors=candidate.actors,
        recorded_max_intrusion=candidate.recorded_max_intrusion,
        recorded_includes_ego=candidate.recorded_includes_ego,
        occluder_unknown=candidate.occluder_unknown,
        occlusion_present=candidate.occlusion_present,
        occlusion_method=candidate.occlusion_method,
        ego_actor_id=episode.ego_actor_id,
        ego_pose=observation.ego,
        source_note=candidate.source_note,
    )
    gt = annotate_target(evidence)
    camera_frame = observation.camera.get("image_frame")
    if camera_frame is not None and observation.frame_id is not None:
        if int(camera_frame) != int(observation.frame_id):
            gt = _force_gt_unknown(gt, "frame_mismatch")
    if not fov or not width or not height:
        gt = _force_gt_unknown(gt, "camera_intrinsics_incomplete")
    return gt


def _model_prediction_for_candidate(
    observation: SourceObservation, candidate: CandidateSource
) -> dict[str, Any]:
    predicted: str | None = None
    identity: str | None = None
    evidence_validity: str | None = None

    if observation.kind == RECORD_BINDING_SET:
        parse = observation.parse or {}
        occupancies = parse.get("occupancies")
        occupancies = occupancies if isinstance(occupancies, Mapping) else {}
        if candidate.label:
            predicted = normalize_occupancy(occupancies.get(candidate.label))
        selected = parse.get("selected")
        if observation.model_text is None:
            identity = None
        elif selected in (None, "", "无法确定"):
            identity = "UNDETERMINED"
        elif candidate.label and str(selected) == str(candidate.label):
            identity = "TARGET_BOUND"
        else:
            identity = "OTHER_BAY_SELECTED"
    else:
        predicted = normalize_occupancy(observation.occupancy_label)
        if observation.model_text is None:
            identity = None
        elif observation.kind == RECORD_VERIFICATION:
            meta = observation.model_metadata or {}
            if meta.get("identity_mismatch"):
                identity = "OTHER_BAY_SELECTED"
            elif meta.get("identity_verified"):
                identity = "TARGET_BOUND"
            else:
                identity = "UNDETERMINED"
            sufficient = meta.get("evidence_sufficient")
            if sufficient is True:
                evidence_validity = "SUFFICIENT"
            elif sufficient is False:
                evidence_validity = "INSUFFICIENT"
        else:
            selected = None
            parse = observation.parse or {}
            if isinstance(parse, Mapping):
                selected = parse.get("selected")
            if selected in (None, "", "无法确定"):
                text = observation.model_text or ""
                for line in text.splitlines():
                    if line.strip().lower().startswith("selected"):
                        value = line.split(":", 1)[-1].strip()
                        selected = value or None
            identity = "TARGET_BOUND" if selected in ("A", "a") else "UNDETERMINED"

    return {
        "predicted_target_identity": identity,
        "predicted_occupancy": predicted,
        "predicted_obstacle_relation": None,
        "predicted_evidence_validity": evidence_validity,
        "raw_model_response": observation.model_text,
        "parsed_model_response": (
            {
                "parse": dict(observation.parse) if observation.parse else None,
                "verification": dict(observation.verification)
                if observation.verification
                else None,
                "server_response_id": observation.server_response_id,
                "model_request_id": observation.model_request_id,
                "model_metadata": dict(observation.model_metadata),
            }
        ),
    }


def _visibility_gate(
    candidate: CandidateSource, gt_occupancy: str
) -> str:
    if candidate.all_in_frame is False:
        return "NOT_FULLY_VISIBLE"
    if candidate.image_quality_status and candidate.image_quality_status != "PASS":
        return "IMAGE_QUALITY_FAIL"
    if gt_occupancy == OCCUPANCY_VACANT:
        if candidate.observability and candidate.observability != "OBSERVABLE":
            return candidate.observability
        if candidate.visibility and candidate.visibility != "VISIBLE":
            return candidate.visibility
        if candidate.critical_occluded_ratio is None:
            return "OCCLUSION_UNMEASURED"
        if candidate.critical_occluded_ratio >= VACANT_VISIBILITY_MAX_OCCLUSION:
            return "OCCLUDED"
    return "VISIBLE"


def _compact_gt(gt: Mapping[str, Any]) -> dict[str, Any]:
    intersections = [
        item
        for item in gt.get("gt_footprint_intersections", []) or []
        if not item.get("is_ego") and item.get("intrusion_ratio", 0.0) > 0.0
    ]
    return {
        "gt_occupancy": gt.get("gt_occupancy"),
        "gt_obstacle_relation": gt.get("gt_obstacle_relation"),
        "gt_label_confidence": gt.get("gt_label_confidence"),
        "gt_issues": list(gt.get("gt_issues") or []),
        "recorded_max_intrusion": (gt.get("gt_geometry_consistency") or {}).get(
            "recorded_max_intrusion"
        ),
        "reconstructed_max_intrusion": (gt.get("gt_geometry_consistency") or {}).get(
            "reconstructed_max_intrusion"
        ),
        "occupant_actor_ids": [item.get("actor_id") for item in intersections],
        "occupant_intersections": [
            {
                "actor_id": item.get("actor_id"),
                "intrusion_ratio": item.get("intrusion_ratio"),
                "relation": item.get("relation"),
                "intersection_area_m2": item.get("intersection_area_m2"),
            }
            for item in intersections
        ],
    }


def _sft_target(
    observation: SourceObservation,
    annotated: Sequence[Mapping[str, Any]],
    target_bay_id: str | None,
) -> tuple[str | None, str | None]:
    if observation.kind == RECORD_VERIFICATION:
        return None, None
    if not target_bay_id:
        return None, None
    if observation.kind == RECORD_BINDING_SET:
        labelled = [
            entry
            for entry in annotated
            if (entry.get("candidate") and entry["candidate"].label)
        ]
        labelled.sort(key=lambda entry: str(entry["candidate"].label))
        if not labelled:
            return None, None
        lines = []
        for entry in labelled:
            occupancy = (entry.get("gt") or {}).get("gt_occupancy")
            if occupancy not in (OCCUPANCY_VACANT, OCCUPANCY_OCCUPIED):
                return None, None
            lines.append(
                f"{entry['candidate'].label}: {_ZH_OCCUPANCY[occupancy]}"
            )
        target_entry = next(
            (
                entry
                for entry in labelled
                if entry["candidate"].bay_id == target_bay_id
            ),
            None,
        )
        if target_entry is None:
            return None, None
        target_gt = (target_entry.get("gt") or {}).get("gt_occupancy")
        selected = (
            target_entry["candidate"].label
            if target_gt == OCCUPANCY_VACANT
            else "无法确定"
        )
        lines.append(f"Selected: {selected}")
        return "\n".join(lines), SFT_FORMAT_BINDING
    # single-target volume prompt
    gt_occupancy = (annotated[0].get("gt") or {}).get("gt_occupancy") if annotated else None
    if gt_occupancy not in (OCCUPANCY_VACANT, OCCUPANCY_OCCUPIED):
        return None, None
    return (
        f"A: {_ZH_OCCUPANCY[gt_occupancy]}\nSelected: A",
        SFT_FORMAT_SINGLE,
    )


def build_sample(episode: Episode, observation: SourceObservation) -> tuple[dict[str, Any] | None, dict[str, Any] | None]:
    """Return ``(sample, exclusion)``; exactly one is non-None."""

    repo_root = episode.repo_root
    record_rel = _display(observation.path, repo_root) or str(observation.path)
    image = observation.image
    if image is None or not image.exists:
        return None, {
            "episode_id": episode.episode_id,
            "source_record_path": record_rel,
            "reason": "model_input_image_missing",
            "record_kind": observation.kind,
        }

    scenario_target = episode.scenario_config.get("target_bay")
    target_bay_id = observation.requested_target_bay_id
    if target_bay_id is None and scenario_target in {
        candidate.bay_id for candidate in observation.candidates
    }:
        target_bay_id = str(scenario_target)

    annotated: list[dict[str, Any]] = []
    for candidate in observation.candidates:
        gt = _annotate(episode, observation, candidate)
        prediction = _model_prediction_for_candidate(observation, candidate)
        annotated.append(
            {
                "candidate": candidate,
                "gt": gt,
                "prediction": prediction,
            }
        )

    target_entry = next(
        (entry for entry in annotated if entry["candidate"].bay_id == target_bay_id),
        None,
    )

    for entry in annotated:
        candidate = entry["candidate"]
        gt_occupancy = (entry["gt"] or {}).get("gt_occupancy")
        if target_bay_id is None:
            role = ROLE_ONLY
        elif candidate.bay_id == target_bay_id:
            role = ROLE_TARGET
        else:
            role = ROLE_ADJACENT
        entry["role"] = role
        entry["gate"] = _visibility_gate(candidate, gt_occupancy or OCCUPANCY_UNKNOWN)

    labelled_known = [
        entry
        for entry in annotated
        if entry["candidate"].label
        and (entry["gt"] or {}).get("gt_occupancy")
        in (OCCUPANCY_VACANT, OCCUPANCY_OCCUPIED)
    ]
    labelled_total = [entry for entry in annotated if entry["candidate"].label]
    target_gt = (target_entry or {}).get("gt") or _empty_gt(observation, target_bay_id)
    target_occupancy = target_gt.get("gt_occupancy")

    if target_occupancy in (OCCUPANCY_VACANT, OCCUPANCY_OCCUPIED):
        if len(labelled_known) == len(labelled_total) and labelled_total:
            supervision = SUPERVISION_LABELED
        else:
            supervision = SUPERVISION_PARTIAL
    elif labelled_known:
        supervision = SUPERVISION_PARTIAL
    else:
        supervision = SUPERVISION_UNLABELED

    region_status = observation.input_region.get("status", INPUT_REGION_UNKNOWN)
    image_hash_ok = image.hash_match == "MATCH"
    prompt_ok = bool(observation.prompt and observation.model_text)

    sft_ready = (
        supervision == SUPERVISION_LABELED
        and prompt_ok
        and image_hash_ok
        and region_status == INPUT_REGION_MATCHED
        and target_occupancy in (OCCUPANCY_VACANT, OCCUPANCY_OCCUPIED)
        and all(entry["gate"] == "VISIBLE" for entry in labelled_total)
        and observation.kind in (RECORD_BINDING_SET, RECORD_SINGLE)
        and bool(target_bay_id)
    )
    if observation.kind == RECORD_BINDING_SET:
        # The requested target must be bound for a meaningful Selected line.
        sft_ready = sft_ready and observation.requested_target_bay_id == target_bay_id

    sft_target, sft_format = (None, None)
    if sft_ready:
        sft_target, sft_format = _sft_target(observation, annotated, target_bay_id)
        if sft_target is None:
            sft_ready = False

    exclusion_reasons: list[str] = []
    if not image_hash_ok:
        exclusion_reasons.append(f"image_hash_{image.hash_match.lower()}")
    if target_occupancy == OCCUPANCY_UNKNOWN:
        exclusion_reasons.extend(
            f"gt_{issue}" for issue in (target_gt.get("gt_issues") or [])
        )
    if region_status == INPUT_REGION_MISMATCHED:
        exclusion_reasons.append("model_input_region_mismatch")
    if supervision != SUPERVISION_LABELED:
        exclusion_reasons.append("candidate_gt_incomplete")
    if prompt_ok is False:
        exclusion_reasons.append("model_request_or_response_missing")
    if observation.kind == RECORD_BINDING_SET and target_bay_id and (
        observation.requested_target_bay_id != target_bay_id
    ):
        exclusion_reasons.append("requested_target_not_bound")
    for entry in labelled_total:
        if entry["gate"] != "VISIBLE":
            exclusion_reasons.append(
                f"visibility_gate:{entry['candidate'].bay_id}:{entry['gate']}"
            )
    if not sft_ready and not exclusion_reasons:
        exclusion_reasons.append("sft_gate_not_met")

    if sft_ready:
        eligibility = ELIGIBILITY_SFT
    elif image.hash_match == "MISMATCH":
        eligibility = ELIGIBILITY_EXCLUDED
    elif observation.evidence_status and observation.model_text:
        eligibility = ELIGIBILITY_EVIDENCE
    else:
        eligibility = ELIGIBILITY_ANALYSIS

    usable_for = {
        "occupancy_sft": eligibility == ELIGIBILITY_SFT,
        "evidence_validity": bool(observation.evidence_status and observation.model_text),
        "preference_candidate": bool(
            target_occupancy in (OCCUPANCY_VACANT, OCCUPANCY_OCCUPIED)
            and observation.model_text
        ),
        "analysis": eligibility != ELIGIBILITY_EXCLUDED,
    }

    if sft_ready:
        annotation_status = "AUTO_CARLA_GEOMETRY"
        annotation_reason = (
            "occupancy labels derived from recorded CARLA actor cuboids at the same frame"
        )
    elif target_occupancy in (OCCUPANCY_VACANT, OCCUPANCY_OCCUPIED):
        annotation_status = "AUTO_CARLA_GEOMETRY_PARTIAL"
        annotation_reason = "target labelled; SFT gated: " + ",".join(
            dict.fromkeys(exclusion_reasons)
        )
    else:
        annotation_status = "UNAVAILABLE"
        annotation_reason = "target ground truth unavailable: " + ",".join(
            dict.fromkeys(exclusion_reasons)
        )

    role_for_id = ROLE_TARGET if target_bay_id else ROLE_ONLY
    sample_id = _stable_sample_id(
        episode_id=episode.episode_id,
        source_record_path=record_rel,
        record_kind=observation.kind,
        role=role_for_id,
        target_bay_id=target_bay_id,
    )

    source_files = [str(_display(episode.result_path, repo_root))]
    source_files.append(record_rel)
    for artifact in (
        observation.raw_image,
        observation.overlay_image,
        observation.diagnostic_image,
    ):
        if artifact is not None and artifact.exists:
            display = _display(artifact.path, repo_root)
            if display and display not in source_files:
                source_files.append(display)

    targets_payload = []
    for entry in annotated:
        candidate = entry["candidate"]
        targets_payload.append(
            {
                "bay_id": candidate.bay_id,
                "slot_node_id": candidate.slot_node_id,
                "role": entry["role"],
                "label": candidate.label,
                "gt": _compact_gt(entry["gt"]),
                "model": {
                    "predicted_target_identity": entry["prediction"][
                        "predicted_target_identity"
                    ],
                    "predicted_occupancy": entry["prediction"]["predicted_occupancy"],
                    "predicted_evidence_validity": entry["prediction"][
                        "predicted_evidence_validity"
                    ],
                },
                "observation": {
                    "polygon_image_projection": candidate.corners,
                    "all_in_frame": candidate.all_in_frame,
                    "in_frame_ratio": candidate.in_frame_ratio,
                    "critical_occluded_ratio": candidate.critical_occluded_ratio,
                    "image_quality_status": candidate.image_quality_status,
                    "occluder_unknown": candidate.occluder_unknown,
                    "recorded_max_intrusion": candidate.recorded_max_intrusion,
                    "recorded_includes_ego": candidate.recorded_includes_ego,
                    "visibility_gate": entry["gate"],
                    "sft_label_usable": entry["gate"] == "VISIBLE"
                    and (entry["gt"] or {}).get("gt_occupancy")
                    in (OCCUPANCY_VACANT, OCCUPANCY_OCCUPIED),
                },
            }
        )

    target_model = (
        target_entry["prediction"]
        if target_entry
        else _model_prediction_for_candidate(
            observation, CandidateSource(
                bay_id=target_bay_id or "",
                slot_node_id=None,
                label=None,
                corners=None,
                all_in_frame=None,
                in_frame_ratio=None,
                actors=[],
                recorded_max_intrusion=None,
                recorded_includes_ego=False,
                occluder_unknown=None,
                occlusion_present=False,
                occlusion_method=None,
                floor_z=None,
                critical_occluded_ratio=None,
                image_quality_status=None,
                acceptance_status=None,
                observability=None,
                visibility=None,
                source_note="",
            ),
        )
    )

    try:
        polygon = [list(point) for point in bay_entity(target_bay_id).polygon] if target_bay_id else []
    except KeyError:
        polygon = []

    camera = observation.camera
    observation_payload = {
        "camera_world_position": [
            camera.get("x"),
            camera.get("y"),
            camera.get("z"),
        ],
        "camera_yaw_pitch_roll": [
            camera.get("yaw"),
            camera.get("pitch"),
            camera.get("roll"),
        ],
        "camera_fov_deg": camera.get("fov"),
        "image_width": camera.get("width"),
        "image_height": camera.get("height"),
        "camera_image_frame": camera.get("image_frame"),
        "ego_pose": dict(observation.ego) if observation.ego else None,
        "ego_actor_id": episode.ego_actor_id,
        "target_bay_id": target_bay_id,
        "target_slot_node_id": (
            target_entry["candidate"].slot_node_id if target_entry else None
        ),
        "target_ground_polygon_world": polygon,
        "target_ground_polygon_provenance": (
            "vln.carla.parking_verdict:BAY11_POLYGON/BAY03_POLYGON"
            if polygon
            else None
        ),
        "target_polygon_image_projection": (
            target_entry["candidate"].corners if target_entry else None
        ),
        "projection_reproduction_error_px": (target_gt.get("gt_geometry_consistency") or {}).get(
            "projection_max_error_px"
        ),
        "neighboring_bay_ids": [
            entry["candidate"].bay_id
            for entry in annotated
            if entry["candidate"].bay_id != target_bay_id
        ],
        "visible_actor_ids": sorted(
            {
                actor.actor_id
                for entry in annotated
                for actor in entry["candidate"].actors
                if not actor.role_name.startswith("vln_ego")
            }
        ),
        "occlusion_information": _occlusion_payload(target_entry),
        "model_input_region": dict(observation.input_region),
        "recording_issues": list(observation.issues),
    }

    provenance = {
        "episode_id": episode.episode_id,
        "scenario_id": episode.scenario_id,
        "scenario_family": episode.scenario_family,
        "scenario_config": dict(episode.scenario_config),
        "record_kind": observation.kind,
        "source_record_path": record_rel,
        "source_files": source_files,
        "source_frame_ids": [observation.frame_id]
        if observation.frame_id is not None
        else [],
        "source_timestamps": [observation.timestamp] if observation.timestamp else [],
        "image_role": image.role,
        "image_path": _display(image.path, repo_root),
        "image_sha256": image.computed_sha256,
        "image_recorded_sha256": image.recorded_sha256,
        "image_hash_status": image.hash_match,
        "raw_image_path": _display(observation.raw_image.path, repo_root)
        if observation.raw_image
        else None,
        "raw_image_sha256": observation.raw_image.computed_sha256
        if observation.raw_image
        else None,
        "overlay_image_path": _display(observation.overlay_image.path, repo_root)
        if observation.overlay_image
        else None,
        "overlay_image_sha256": observation.overlay_image.computed_sha256
        if observation.overlay_image
        else None,
        "diagnostic_image_path": _display(observation.diagnostic_image.path, repo_root)
        if observation.diagnostic_image
        else None,
        "diagnostic_image_sha256": observation.diagnostic_image.computed_sha256
        if observation.diagnostic_image
        else None,
        "prompt": observation.prompt,
        "prompt_source": f"{record_rel}#prompt" if observation.prompt else None,
        "model_response_source": f"{record_rel}#model_text"
        if observation.model_text
        else None,
        "model_name": episode.model_name,
        "model_version": episode.model_version,
        "scene_config_hash": episode.scene_config_hash,
        "git_head": episode.git_head,
        "repo_root": str(repo_root),
    }

    annotation_issues = dict.fromkeys(exclusion_reasons)
    learning = {
        "task_type": TASK_TYPE,
        "task_variant": observation.kind,
        "supervision_status": supervision,
        "annotation_status": annotation_status,
        "annotation_reason": annotation_reason,
        "train_eligibility": eligibility,
        "exclusion_reason": list(annotation_issues),
        "split_group_id": episode.scenario_family,
        "episode_group_id": episode.episode_id,
        "split": SPLIT_UNSPLIT,  # assigned after all samples are known
        "aux_labels": {
            "production_evidence_status": observation.evidence_status,
            "production_evidence_reasons": list(observation.evidence_reasons),
            "production_acceptance_status": (
                observation.acceptance.get("acceptance_status")
                if observation.acceptance
                else (target_entry["candidate"].acceptance_status if target_entry else None)
            ),
            "production_observability": (
                observation.acceptance.get("occupancy_observability")
                if observation.acceptance
                else (target_entry["candidate"].observability if target_entry else None)
            ),
            "production_visibility": (
                observation.acceptance.get("target_visibility")
                if observation.acceptance
                else (target_entry["candidate"].visibility if target_entry else None)
            ),
            "model_input_region_status": region_status,
            "model_called": bool(observation.model_text),
            "recording_issues": list(observation.issues),
        },
        "usable_for": usable_for,
        "sft": {
            "prompt": observation.prompt,
            "target": sft_target,
            "target_source": "CARLA_GEOMETRY" if sft_target else None,
            "format": sft_format,
            "image_path": _display(image.path, repo_root),
            "eligible": sft_ready,
        },
    }

    sample = {
        "schema_version": SCHEMA_VERSION,
        "sample_id": sample_id,
        "provenance": provenance,
        "observation": observation_payload,
        "model_prediction": {
            "predicted_target_identity": target_model.get("predicted_target_identity"),
            "predicted_occupancy": target_model.get("predicted_occupancy"),
            "predicted_obstacle_relation": None,
            "predicted_evidence_validity": target_model.get(
                "predicted_evidence_validity"
            ),
            "raw_model_response": target_model.get("raw_model_response"),
            "parsed_model_response": target_model.get("parsed_model_response"),
            "request_status": (
                observation.verification.get("request_status")
                if observation.verification
                else None
            ),
            "server_response_id": observation.server_response_id,
        },
        "carla_ground_truth": target_gt,
        "targets": targets_payload,
        "learning": learning,
    }
    return sample, None


def _occlusion_payload(entry: Mapping[str, Any] | None) -> dict[str, Any]:
    if not entry:
        return {"available": False}
    candidate: CandidateSource = entry["candidate"]
    return {
        "available": candidate.occlusion_present,
        "method": candidate.occlusion_method,
        "occluder_unknown": candidate.occluder_unknown,
        "critical_occluded_ratio": candidate.critical_occluded_ratio,
        "recorded_max_intrusion": candidate.recorded_max_intrusion,
        "recorded_includes_ego": candidate.recorded_includes_ego,
        "actor_ids": [actor.actor_id for actor in candidate.actors],
        "production_occlusion": dict(candidate.occlusion_metadata or {}),
        "production_intrusions": [dict(item) for item in candidate.intrusion_metadata],
    }


def _empty_gt(observation: SourceObservation, target_bay_id: str | None) -> dict[str, Any]:
    return {
        "gt_target_identity": target_bay_id,
        "gt_occupancy": OCCUPANCY_UNKNOWN,
        "gt_obstacle_relation": "UNKNOWN",
        "gt_actor_footprints": [],
        "gt_target_polygon": [],
        "gt_footprint_intersections": [],
        "gt_frame_id": observation.frame_id,
        "gt_timestamp": observation.timestamp,
        "gt_label_confidence": "NONE",
        "gt_label_provenance": "UNAVAILABLE",
        "gt_available": False,
        "gt_issues": ["requested_target_unbound"],
        "gt_geometry_consistency": {},
        "gt_source_note": "",
    }


def build_dataset(
    evidence_root: Path,
    *,
    split_seed: str = "learn01-v1",
    split_strategy: str = "family",
    episode_filter: Sequence[str] = (),
) -> BuildResult:
    episodes = discover_episodes(evidence_root)
    if episode_filter:
        wanted = {item.strip().rstrip("/") for item in episode_filter}
        episodes = [
            episode
            for episode in episodes
            if episode.episode_id in wanted
            or episode.directory.name in wanted
            or str(episode.directory) in wanted
        ]
    samples: list[dict[str, Any]] = []
    excluded: list[dict[str, Any]] = []
    warnings: list[str] = []
    extracted_episodes: set[str] = set()
    for episode in episodes:
        for observation in iter_source_observations(episode):
            sample, exclusion = build_sample(episode, observation)
            if exclusion is not None:
                excluded.append(exclusion)
                continue
            assert sample is not None
            samples.append(sample)
            extracted_episodes.add(episode.episode_id)

    # Split assignment happens only after every sample of a group is known, so
    # one episode/family can never straddle train and test.
    group_of = {
        sample["sample_id"]: (
            sample["learning"]["episode_group_id"]
            if split_strategy == "episode"
            else sample["learning"]["split_group_id"]
        )
        for sample in samples
    }
    group_sizes: Counter[str] = Counter(group_of.values())
    sft_sizes: Counter[str] = Counter(
        group_of[sample["sample_id"]]
        for sample in samples
        if sample["learning"]["train_eligibility"] == ELIGIBILITY_SFT
    )
    split_groups = assign_splits(group_sizes, split_seed, sft_sizes)
    for sample in samples:
        group = group_of[sample["sample_id"]]
        sample["learning"]["split"] = split_groups[group]

    samples.sort(
        key=lambda item: (
            item["learning"]["episode_group_id"],
            item["provenance"]["source_record_path"],
            item["sample_id"],
        )
    )
    seen: set[str] = set()
    for sample in samples:
        errors = validate_sample(sample)
        if errors:
            warnings.append(f"{sample['sample_id']}: {'; '.join(errors)}")
        if sample["sample_id"] in seen:
            warnings.append(f"duplicate sample_id {sample['sample_id']}")
        seen.add(sample["sample_id"])
    return BuildResult(
        samples=samples,
        excluded=excluded,
        episodes_scanned=len(episodes),
        episodes_extracted=len(extracted_episodes),
        split_groups=split_groups,
        warnings=warnings,
    )


def compute_stats(result: BuildResult) -> dict[str, Any]:
    samples = result.samples
    occupancy_counts = Counter(
        sample["carla_ground_truth"]["gt_occupancy"] for sample in samples
    )
    candidate_occupancy = Counter(
        entry["gt"]["gt_occupancy"]
        for sample in samples
        for entry in sample["targets"]
    )
    supervision = Counter(sample["learning"]["supervision_status"] for sample in samples)
    eligibility = Counter(sample["learning"]["train_eligibility"] for sample in samples)
    region_status = Counter(
        sample["observation"]["model_input_region"].get("status") for sample in samples
    )
    prediction = Counter(
        sample["model_prediction"]["predicted_occupancy"] for sample in samples
    )
    gt_issues: Counter[str] = Counter()
    for sample in samples:
        for issue in sample["carla_ground_truth"].get("gt_issues") or []:
            gt_issues[str(issue)] += 1
    exclusion_reasons: Counter[str] = Counter()
    for sample in samples:
        for reason in sample["learning"]["exclusion_reason"]:
            exclusion_reasons[reason] += 1
    for item in result.excluded:
        exclusion_reasons[item["reason"]] += 1

    def _counter_by(key_fn) -> dict[str, int]:
        counter: Counter[str] = Counter()
        for sample in samples:
            counter[str(key_fn(sample))] += 1
        return dict(sorted(counter.items()))

    split_counts = Counter(sample["learning"]["split"] for sample in samples)
    family_splits: dict[str, set[str]] = defaultdict(set)
    for sample in samples:
        family_splits[sample["learning"]["split_group_id"]].add(
            sample["learning"]["split"]
        )
    leaking = sorted(
        family for family, splits in family_splits.items() if len(splits) > 1
    )
    split_families = Counter(
        split
        for split in (
            next(iter(splits)) for splits in family_splits.values() if len(splits) == 1
        )
    )
    confusion: Counter[str] = Counter()
    candidate_confusion: Counter[str] = Counter()
    preference_candidates = 0
    for sample in samples:
        if sample["learning"]["usable_for"].get("preference_candidate"):
            preference_candidates += 1
        if sample["learning"]["train_eligibility"] != ELIGIBILITY_SFT:
            continue
        gt = sample["carla_ground_truth"]["gt_occupancy"]
        pred = sample["model_prediction"]["predicted_occupancy"]
        confusion[f"gt={gt}|pred={pred}"] += 1
        for entry in sample["targets"]:
            entry_gt = (entry.get("gt") or {}).get("gt_occupancy")
            if entry_gt not in (OCCUPANCY_VACANT, OCCUPANCY_OCCUPIED):
                continue
            candidate_confusion[
                f"gt={entry_gt}|pred={(entry.get('model') or {}).get('predicted_occupancy')}"
            ] += 1
    images = {
        sample["provenance"]["image_path"]
        for sample in samples
        if sample["provenance"].get("image_path")
    }
    model_requests = sum(
        1 for sample in samples if sample["provenance"].get("prompt")
    )
    model_responses = sum(
        1
        for sample in samples
        if (sample["model_prediction"] or {}).get("raw_model_response")
    )
    eligible = [
        sample
        for sample in samples
        if sample["learning"]["train_eligibility"] == ELIGIBILITY_SFT
    ]
    sft_split_counts = Counter(sample["learning"]["split"] for sample in eligible)
    sft_families = {sample["learning"]["split_group_id"] for sample in eligible}
    sft_split_families = Counter(
        result.split_groups[family]
        for family in sft_families
        if family in result.split_groups
    )
    sufficient = {
        "train": split_counts[SPLIT_TRAIN] >= 10 and split_families[SPLIT_TRAIN] >= 2,
        "validation": split_counts[SPLIT_VALIDATION] >= 10
        and split_families[SPLIT_VALIDATION] >= 2,
        "test": split_counts[SPLIT_TEST] >= 10 and split_families[SPLIT_TEST] >= 2,
    }
    sft_sufficient = {
        "train": sft_split_counts[SPLIT_TRAIN] >= 10
        and sft_split_families[SPLIT_TRAIN] >= 2,
        "validation": sft_split_counts[SPLIT_VALIDATION] >= 10
        and sft_split_families[SPLIT_VALIDATION] >= 2,
        "test": sft_split_counts[SPLIT_TEST] >= 10
        and sft_split_families[SPLIT_TEST] >= 2,
    }
    return {
        "schema_version": SCHEMA_VERSION,
        "tool_version": TOOL_VERSION,
        "generated_utc": datetime.now(timezone.utc).isoformat(),
        "episodes_scanned": result.episodes_scanned,
        "episodes_extracted": result.episodes_extracted,
        "samples_total": len(samples),
        "images_unique": len(images),
        "model_requests": model_requests,
        "model_responses": model_responses,
        "ground_truth_available": sum(
            1 for sample in samples if sample["carla_ground_truth"]["gt_available"]
        ),
        "gt_occupancy_counts": dict(sorted(occupancy_counts.items())),
        "candidate_gt_occupancy_counts": dict(sorted(candidate_occupancy.items())),
        "predicted_occupancy_counts": {
            str(key): value for key, value in sorted(prediction.items(), key=lambda item: str(item[0]))
        },
        "supervision_counts": dict(sorted(supervision.items())),
        "train_eligibility_counts": dict(sorted(eligibility.items())),
        "occupancy_sft_samples": len(eligible),
        "analysis_only_samples": eligibility[ELIGIBILITY_ANALYSIS],
        "evidence_validity_candidates": eligibility[ELIGIBILITY_EVIDENCE],
        "excluded_samples": eligibility[ELIGIBILITY_EXCLUDED],
        "model_input_region_counts": {
            str(key): value for key, value in sorted(region_status.items(), key=lambda item: str(item[0]))
        },
        "gt_issue_counts": dict(sorted(gt_issues.items())),
        "exclusion_reason_counts": dict(sorted(exclusion_reasons.items())),
        "split_counts": dict(sorted(split_counts.items())),
        "split_family_counts": dict(sorted(split_families.items())),
        "split_sufficiency": sufficient,
        "sft_split_counts": dict(sorted(sft_split_counts.items())),
        "sft_split_family_counts": dict(sorted(sft_split_families.items())),
        "sft_split_sufficiency": sft_sufficient,
        "leaking_families": leaking,
        "sft_prediction_confusion": dict(sorted(confusion.items())),
        "sft_candidate_prediction_confusion": dict(
            sorted(candidate_confusion.items())
        ),
        "preference_candidate_samples": preference_candidates,
        "samples_by_episode": _counter_by(
            lambda sample: sample["learning"]["episode_group_id"]
        ),
        "samples_by_scenario": _counter_by(
            lambda sample: sample["provenance"]["scenario_id"]
        ),
        "samples_by_family": _counter_by(
            lambda sample: sample["learning"]["split_group_id"]
        ),
        "sft_by_family": dict(
            sorted(
                Counter(
                    sample["learning"]["split_group_id"] for sample in eligible
                ).items()
            )
        ),
        "excluded_records": len(result.excluded),
        "warnings": result.warnings,
    }


def write_dataset(
    result: BuildResult,
    output_dir: Path,
    *,
    evidence_root: Path,
    stats: Mapping[str, Any] | None = None,
) -> dict[str, Any]:
    output_dir.mkdir(parents=True, exist_ok=True)
    samples_path = output_dir / "occupancy_samples.jsonl"
    with samples_path.open("w", encoding="utf-8") as handle:
        for sample in result.samples:
            handle.write(json.dumps(sample, ensure_ascii=False, sort_keys=True))
            handle.write("\n")
    excluded_path = output_dir / "excluded.jsonl"
    with excluded_path.open("w", encoding="utf-8") as handle:
        for item in result.excluded:
            handle.write(json.dumps(item, ensure_ascii=False, sort_keys=True))
            handle.write("\n")
    splits_path = output_dir / "splits.json"
    splits_path.write_text(
        json.dumps(result.split_groups, ensure_ascii=False, indent=2, sort_keys=True),
        encoding="utf-8",
    )
    stats = dict(stats or compute_stats(result))
    stats["output_files"] = {
        name: {
            "sha256": _file_sha256(path),
            "bytes": path.stat().st_size,
        }
        for name, path in (
            ("occupancy_samples.jsonl", samples_path),
            ("excluded.jsonl", excluded_path),
            ("splits.json", splits_path),
        )
    }
    (output_dir / "stats.json").write_text(
        json.dumps(stats, ensure_ascii=False, indent=2, sort_keys=True),
        encoding="utf-8",
    )
    manifest = {
        "schema_version": SCHEMA_VERSION,
        "tool_version": TOOL_VERSION,
        "generated_utc": stats["generated_utc"],
        "evidence_root": str(evidence_root),
        "samples_total": len(result.samples),
        "episodes_scanned": result.episodes_scanned,
        "episodes_extracted": result.episodes_extracted,
        "split_groups": len(result.split_groups),
    }
    (output_dir / "manifest.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2, sort_keys=True),
        encoding="utf-8",
    )
    return stats


def _file_sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()
