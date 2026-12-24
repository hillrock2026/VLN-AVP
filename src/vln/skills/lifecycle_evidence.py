"""Evidence bundles for the post-Entry SkillGraph lifecycle.

These builders only normalise real executor feedback. They never create a
successful-looking bundle from a planned pose or a copied previous observation.
"""

from __future__ import annotations

import hashlib
import json
import math
from datetime import datetime, timezone
from typing import Any, Mapping, Optional, Sequence

__all__ = [
    "AFTER_ENTRY_SCHEMA",
    "REOBSERVATION_SCHEMA",
    "build_after_entry_bundle",
    "build_reobservation_bundle",
    "validate_after_entry_bundle",
    "validate_reobservation_bundle",
]

AFTER_ENTRY_SCHEMA = "vln.skills.after_entry_bundle.v1"
REOBSERVATION_SCHEMA = "vln.skills.reobservation_bundle.v1"
_EPS = 1e-9


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _digest(payload: Mapping[str, Any]) -> str:
    return hashlib.sha256(
        json.dumps(payload, sort_keys=True, ensure_ascii=False, default=str).encode(
            "utf-8"
        )
    ).hexdigest()


def _finite(value: object, name: str) -> float:
    if type(value) not in (int, float) or not math.isfinite(float(value)):
        raise ValueError(f"{name} must be a finite number")
    return float(value)


def _metadata(value: Any) -> Any:
    return value.to_metadata() if hasattr(value, "to_metadata") else value


def _parse_time(value: str) -> datetime:
    stamp = datetime.fromisoformat(str(value).replace("Z", "+00:00"))
    return stamp if stamp.tzinfo else stamp.replace(tzinfo=timezone.utc)


def _kernels(round_records: Sequence[Any]) -> tuple[dict, ...]:
    records = []
    for item in round_records or ():
        kernel = item.get("kernel") if isinstance(item, Mapping) else None
        if not isinstance(kernel, Mapping):
            continue
        if kernel.get("request_id"):
            records.append(
                {
                    "request_id": kernel.get("request_id"),
                    "intent_id": kernel.get("intent_id"),
                    "execution_status": kernel.get("execution_status"),
                    "session_id": kernel.get("session_id"),
                    "context_revision": kernel.get("context_revision"),
                }
            )
    return tuple(records)


def build_after_entry_bundle(
    *,
    task_id: str,
    target_identity: Mapping[str, str],
    scene_id: str,
    session_id: Optional[str],
    final_state: Mapping[str, Any],
    final_measurement: Any,
    final_verification: Any,
    round_records: Sequence[Any],
    occupancy: Optional[Mapping[str, Any]],
    geometry_probe: Optional[str],
    entry_result_path: Optional[str] = None,
    captured_at_utc: Optional[str] = None,
    entry_candidate_binding: Optional[Mapping[str, Any]] = None,
) -> dict:
    """Build the real after-Entry bundle from the Entry executor callback."""

    if not task_id.strip() or not scene_id.strip():
        raise ValueError("task_id and scene_id must be non-blank")
    if not target_identity.get("bay_id") or not target_identity.get("slot_node_id"):
        raise ValueError("target identity is incomplete")
    if not isinstance(final_state, Mapping):
        raise TypeError("final_state must be a mapping")
    frame = final_state.get("frame") or final_state.get("snapshot_frame")
    if type(frame) is not int or frame < 0:
        raise ValueError("final_state needs a non-negative frame")
    kernel = _kernels(round_records)
    measurement = _metadata(final_measurement)
    verification = _metadata(final_verification)
    if not isinstance(measurement, Mapping):
        raise ValueError("final measurement metadata is unavailable")
    if not isinstance(verification, Mapping):
        raise ValueError("final verification metadata is unavailable")
    occupancy_payload = dict(occupancy or {})
    payload = {
        "schema": AFTER_ENTRY_SCHEMA,
        "task_id": task_id,
        "stage": "ENTRY",
        "target_identity": dict(target_identity),
        "scene_id": scene_id,
        "session_id": session_id,
        "frame": frame,
        "captured_at_utc": captured_at_utc or _utc_now(),
        "final_state": dict(final_state),
        "final_measurement": dict(measurement),
        "final_verification": dict(verification),
        "kernel_correlations": list(kernel),
        "kernel_feedback_present": bool(kernel),
        "occupancy": occupancy_payload,
        "geometry_probe": geometry_probe,
        "entry_result_path": entry_result_path,
        "entry_candidate_binding": (
            None
            if entry_candidate_binding is None
            else {
                "binding_id": entry_candidate_binding.get("binding_id"),
                "candidate_id": entry_candidate_binding.get("candidate_id"),
                "route_hash": entry_candidate_binding.get("route_hash"),
                "feasibility_state": entry_candidate_binding.get(
                    "feasibility_state"
                ),
                "execution_ready": entry_candidate_binding.get(
                    "execution_ready"
                ),
                "staging_pose": entry_candidate_binding.get("staging_pose"),
                "target_pose": entry_candidate_binding.get("target_pose"),
                "target_heading_rad": entry_candidate_binding.get(
                    "target_heading_rad"
                ),
                "stop_conditions": entry_candidate_binding.get(
                    "stop_conditions"
                ),
            }
        ),
        "provenance": {
            "source": "real Entry executor callback",
            "entry_motion": "Agent-Kernel parking.move feedback",
            "not_a_plan_endpoint": True,
            "not_simulated_ego": True,
        },
    }
    payload["bundle_id"] = _digest(
        {
            "task_id": task_id,
            "scene_id": scene_id,
            "target": dict(target_identity),
            "frame": frame,
            "final_state": payload["final_state"],
            "kernel": payload["kernel_correlations"],
        }
    )
    return payload


def validate_after_entry_bundle(
    bundle: Any,
    *,
    target_identity: Mapping[str, str],
    scene_id: str,
    now_utc: Optional[datetime] = None,
    max_age_s: float = 300.0,
) -> tuple[bool, tuple[str, ...]]:
    reasons: list[str] = []
    if not isinstance(bundle, Mapping):
        return False, ("AFTER_ENTRY_BUNDLE_MISSING",)
    if bundle.get("schema") != AFTER_ENTRY_SCHEMA:
        reasons.append("AFTER_ENTRY_SCHEMA_INVALID")
    if dict(bundle.get("target_identity") or {}) != dict(target_identity):
        reasons.append("AFTER_ENTRY_TARGET_MISMATCH")
    if str(bundle.get("scene_id")) != str(scene_id):
        reasons.append("AFTER_ENTRY_SCENE_MISMATCH")
    if bundle.get("stage") != "ENTRY":
        reasons.append("AFTER_ENTRY_STAGE_INVALID")
    if bundle.get("kernel_feedback_present") is not True:
        reasons.append("AFTER_ENTRY_KERNEL_FEEDBACK_MISSING")
    frame = bundle.get("frame")
    if type(frame) is not int or frame < 0:
        reasons.append("AFTER_ENTRY_FRAME_INVALID")
    try:
        age = (
            (now_utc or datetime.now(timezone.utc))
            - _parse_time(str(bundle.get("captured_at_utc")))
        ).total_seconds()
        if age < -1.0 or age > float(max_age_s):
            reasons.append(f"AFTER_ENTRY_EVIDENCE_STALE:{age:.1f}s")
    except Exception:
        reasons.append("AFTER_ENTRY_TIMESTAMP_INVALID")
    if not isinstance(bundle.get("final_state"), Mapping):
        reasons.append("AFTER_ENTRY_FINAL_STATE_MISSING")
    if not isinstance(bundle.get("occupancy"), Mapping):
        reasons.append("AFTER_ENTRY_OCCUPANCY_MISSING")
    return not reasons, tuple(dict.fromkeys(reasons))


def build_reobservation_bundle(
    *,
    task_id: str,
    target_identity: Mapping[str, str],
    scene_id: str,
    frame: int,
    captured_at_utc: Optional[str],
    images: Sequence[Mapping[str, Any]],
    occupancy: Mapping[str, Any],
    ego_state: Mapping[str, Any],
    provenance: Optional[Mapping[str, Any]] = None,
    depth_available: bool = False,
) -> dict:
    """Build a new re-observation bundle from a fresh capture call."""

    if type(frame) is not int or frame < 0:
        raise ValueError("frame must be a non-negative int")
    if not images:
        raise ValueError("a re-observation needs at least one new image")
    occupancy_payload = dict(occupancy)
    if not occupancy_payload.get("status"):
        raise ValueError("re-observation needs an occupancy assessment status")
    image_records = []
    for image in images:
        payload = dict(image)
        if not payload.get("image_sha256") and not payload.get("sha256"):
            raise ValueError("new image evidence needs a sha256")
        image_records.append(payload)
    payload = {
        "schema": REOBSERVATION_SCHEMA,
        "task_id": task_id,
        "target_identity": dict(target_identity),
        "scene_id": scene_id,
        "frame": frame,
        "captured_at_utc": captured_at_utc or _utc_now(),
        "images": image_records,
        "occupancy": occupancy_payload,
        "ego_state": dict(ego_state),
        "depth_available": bool(depth_available),
        "provenance": dict(provenance or {}),
    }
    payload["bundle_id"] = _digest(
        {
            "scene_id": scene_id,
            "target": dict(target_identity),
            "frame": frame,
            "images": [item.get("image_sha256") or item.get("sha256") for item in image_records],
            "occupancy": occupancy_payload,
        }
    )
    return payload


def validate_reobservation_bundle(
    bundle: Any,
    *,
    target_identity: Mapping[str, str],
    scene_id: str,
    prior_bundle: Optional[Mapping[str, Any]] = None,
    now_utc: Optional[datetime] = None,
    max_age_s: float = 300.0,
) -> tuple[bool, tuple[str, ...]]:
    reasons: list[str] = []
    if not isinstance(bundle, Mapping):
        return False, ("REOBSERVATION_BUNDLE_MISSING",)
    if bundle.get("schema") != REOBSERVATION_SCHEMA:
        reasons.append("REOBSERVATION_SCHEMA_INVALID")
    if dict(bundle.get("target_identity") or {}) != dict(target_identity):
        reasons.append("REOBSERVATION_TARGET_MISMATCH")
    if str(bundle.get("scene_id")) != str(scene_id):
        reasons.append("REOBSERVATION_SCENE_MISMATCH")
    if type(bundle.get("frame")) is not int or bundle.get("frame") < 0:
        reasons.append("REOBSERVATION_FRAME_INVALID")
    images = bundle.get("images")
    if not isinstance(images, list) or not images:
        reasons.append("REOBSERVATION_IMAGES_MISSING")
    else:
        shas = {
            str(item.get("image_sha256") or item.get("sha256"))
            for item in images
            if isinstance(item, Mapping)
        }
        if not shas or "" in shas:
            reasons.append("REOBSERVATION_IMAGE_PROVENANCE_MISSING")
        if isinstance(prior_bundle, Mapping):
            prior = {
                str(item.get("image_sha256") or item.get("sha256"))
                for item in prior_bundle.get("images") or ()
                if isinstance(item, Mapping)
            }
            if shas and shas <= prior:
                reasons.append("REOBSERVATION_REUSED_OLD_IMAGES")
            if bundle.get("frame") == prior_bundle.get("frame"):
                reasons.append("REOBSERVATION_REUSED_OLD_FRAME")
    if not isinstance(bundle.get("occupancy"), Mapping) or not bundle["occupancy"].get("status"):
        reasons.append("REOBSERVATION_OCCUPANCY_MISSING")
    try:
        age = (
            (now_utc or datetime.now(timezone.utc))
            - _parse_time(str(bundle.get("captured_at_utc")))
        ).total_seconds()
        if age < -1.0 or age > float(max_age_s):
            reasons.append(f"REOBSERVATION_EVIDENCE_STALE:{age:.1f}s")
    except Exception:
        reasons.append("REOBSERVATION_TIMESTAMP_INVALID")
    return not reasons, tuple(dict.fromkeys(reasons))
