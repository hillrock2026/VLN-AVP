"""Adapters from historical CARLA evidence to the LEARN-01 source model.

Only layouts that actually exist in ``docs/evidence`` are supported:

* ``target_binding/round_*.json`` - a multi-candidate binding frame with one
  model call over labelled bays and per-bay measured candidate quality;
* ``target_binding/recovery_*_volume.json`` - a single-bay volume observation;
* ``target_verification/attempt_*/*.json`` - one close-range verification view.

The adapter is read-only. Missing fields stay ``None`` instead of being filled
with assumptions, and image paths are resolved inside the evidence root/repo
only.
"""

from __future__ import annotations

import hashlib
import json
import math
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterable, Mapping

from .occupancy_gt import ActorRecord, actor_records_from_payload

LIVE_PARKING_SCHEMA = "vln.cap08c02.live_parking.v1"

_AGGREGATE_BINDING_FILES = {
    "binding.json",
    "binding_round.json",
    "binding_attempts.json",
    "recovery_summary.json",
    "recovery.json",
    "all_evidence.json",
    "evidence_assessment.json",
    "recovery_assessment.json",
}
_VERIFICATION_AGGREGATES = {
    "verification.json",
    "result.json",
    "entry_authorization.json",
}

RECORD_BINDING_SET = "binding_candidate_set"
RECORD_SINGLE = "single_target_observation"
RECORD_VERIFICATION = "target_verification"


@dataclass(frozen=True)
class Episode:
    directory: Path
    episode_id: str
    scenario_id: str
    scenario_family: str
    scenario_config: Mapping[str, Any]
    scene_config_hash: str | None
    ego_actor_id: int | None
    parked_obstacle: Mapping[str, Any] | None
    model_name: str | None
    model_version: str | None
    git_head: str | None
    result_path: Path
    evidence_root: Path
    repo_root: Path


@dataclass
class ImageArtifact:
    path: Path
    role: str
    recorded_sha256: str | None = None
    computed_sha256: str | None = None
    exists: bool = False
    hash_match: str = "UNRECORDED"


@dataclass
class CandidateSource:
    bay_id: str
    slot_node_id: str | None
    label: str | None
    corners: list[list[float]] | None
    all_in_frame: bool | None
    in_frame_ratio: float | None
    actors: list[ActorRecord]
    recorded_max_intrusion: float | None
    recorded_includes_ego: bool
    occluder_unknown: bool | None
    occlusion_present: bool
    occlusion_method: str | None
    floor_z: float | None
    critical_occluded_ratio: float | None
    image_quality_status: str | None
    acceptance_status: str | None
    observability: str | None
    visibility: str | None
    source_note: str
    occlusion_metadata: Mapping[str, Any] | None = None
    intrusion_metadata: list[Mapping[str, Any]] = field(default_factory=list)


@dataclass
class SourceObservation:
    kind: str
    path: Path
    frame_id: int | None
    timestamp: str | None
    camera: Mapping[str, Any]
    ego: Mapping[str, Any] | None
    candidates: list[CandidateSource]
    requested_target_bay_id: str | None
    image: ImageArtifact | None
    raw_image: ImageArtifact | None
    overlay_image: ImageArtifact | None
    diagnostic_image: ImageArtifact | None
    prompt: str | None
    model_text: str | None
    parse: Mapping[str, Any] | None
    verification: Mapping[str, Any] | None
    occupancy_label: str | None
    evidence_status: str | None
    evidence_reasons: list[str]
    model_request_id: str | None
    server_response_id: str | None
    model_metadata: Mapping[str, Any]
    acceptance: Mapping[str, Any] | None
    input_region: Mapping[str, Any]
    issues: list[str] = field(default_factory=list)


def _load_json(path: Path) -> Any:
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return None


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _float(value: Any) -> float | None:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def _int(value: Any) -> int | None:
    try:
        number = int(value)
    except (TypeError, ValueError):
        return None
    return number


def _yaw_bucket(value: Any) -> str:
    yaw = _float(value)
    if yaw is None:
        return "na"
    return str(int(round(yaw / 15.0) * 15))


def scenario_family(scenario_id: str, config: Mapping[str, Any]) -> str:
    """Geometry family used to keep splits leak-free."""

    return "|".join(
        (
            scenario_id,
            f"start={config.get('start_node', 'na')}",
            f"target={config.get('target_bay', 'na')}",
            f"obstacle={config.get('parked_obstacle_bay', 'na')}",
            f"yaw={_yaw_bucket(config.get('start_yaw_deg'))}",
        )
    )


def _find_model_name(result: Mapping[str, Any]) -> tuple[str | None, str | None]:
    approach = result.get("approach")
    if isinstance(approach, Mapping):
        inner = approach.get("result")
        if isinstance(inner, Mapping):
            health = inner.get("model_health")
            if isinstance(health, Mapping) and health.get("model"):
                return str(health["model"]), str(health.get("model_path") or "") or None
    # Fall back to any recorded response model in the verification requests.
    for attempt in result.get("verification", {}).get("attempts", []) if isinstance(result.get("verification"), Mapping) else []:
        if not isinstance(attempt, Mapping):
            continue
        for request in attempt.get("requests", []) or []:
            if not isinstance(request, Mapping):
                continue
            response = request.get("server_response")
            if isinstance(response, Mapping) and response.get("response_model"):
                return str(response["response_model"]), None
    return None, None


def _find_ego_actor_id(directory: Path, result: Mapping[str, Any]) -> int | None:
    trace = directory / "trace.jsonl"
    if trace.exists():
        try:
            with trace.open("r", encoding="utf-8") as handle:
                for line in handle:
                    try:
                        event = json.loads(line)
                    except json.JSONDecodeError:
                        continue
                    if event.get("event_name") == "carla.session_setup":
                        metadata = event.get("metadata") or {}
                        ego = _int(metadata.get("ego_actor_id"))
                        if ego is not None:
                            return ego
                    if event.get("event_name") == "carla.execution_bridge.start":
                        continue
        except OSError:
            pass
    parked = result.get("parked_obstacle")
    if isinstance(parked, Mapping):
        # The ego was spawned immediately before the parked vehicle; this is a
        # hint only, never an identity source for ground truth.
        return None
    return None


def _looks_like_live_parking(result_path: Path) -> bool:
    try:
        with result_path.open("rb") as handle:
            head = handle.read(8192)
    except OSError:
        return False
    return LIVE_PARKING_SCHEMA.encode("utf-8") in head


GENERIC_SCENARIO_IDS = {"run", "baseline", "memory_assisted", "default", "optimized"}


def _scenario_id(result: Mapping[str, Any], config: Mapping[str, Any], directory: Path, evidence_root: Path) -> str:
    configured = config.get("scenario_id")
    if configured:
        return str(configured)
    recorded = result.get("scenario_id")
    text = str(recorded).strip() if recorded else ""
    if text and text.lower() not in GENERIC_SCENARIO_IDS and not re.fullmatch(
        r"run[_-]?\d*", text.lower()
    ):
        return text
    try:
        relative = directory.relative_to(evidence_root)
    except ValueError:
        relative = directory
    return str(relative).replace("/", "_")


def discover_episodes(evidence_root: Path, repo_root: Path | None = None) -> list[Episode]:
    evidence_root = evidence_root.resolve()
    repo_root = (repo_root or _default_repo_root()).resolve()
    episodes: list[Episode] = []
    seen_ids: dict[str, int] = {}
    for result_path in sorted(evidence_root.rglob("result.json")):
        if not _looks_like_live_parking(result_path):
            continue
        result = _load_json(result_path)
        if not isinstance(result, Mapping) or result.get("schema") != LIVE_PARKING_SCHEMA:
            continue
        directory = result_path.parent
        if not (directory / "target_binding").is_dir() and not (
            directory / "target_verification"
        ).is_dir():
            continue
        config = result.get("scenario_config")
        config = config if isinstance(config, Mapping) else {}
        scenario_id = _scenario_id(result, config, directory, evidence_root)
        session_id = str(result.get("session_id") or directory.name)
        count = seen_ids.get(session_id, 0)
        seen_ids[session_id] = count + 1
        episode_id = session_id if count == 0 else f"{session_id}#{count + 1}"
        model_name, model_version = _find_model_name(result)
        git = result.get("git")
        git_head = str(git.get("head")) if isinstance(git, Mapping) and git.get("head") else None
        parked = result.get("parked_obstacle")
        has_geometry = any(
            key in config
            for key in ("start_node", "target_bay", "parked_obstacle_bay", "start_yaw_deg")
        )
        if has_geometry:
            family = scenario_family(scenario_id, config)
        else:
            # Old evidence has no scenario config. Group by episode path so
            # unknown scenes can never be mixed across splits.
            try:
                relative = directory.relative_to(evidence_root)
            except ValueError:
                relative = directory
            family = f"{scenario_id}|episode_path={relative}"
        episodes.append(
            Episode(
                directory=directory,
                episode_id=episode_id,
                scenario_id=scenario_id,
                scenario_family=family,
                scenario_config=config,
                scene_config_hash=(
                    str(result.get("scenario_config_hash"))
                    if result.get("scenario_config_hash")
                    else None
                ),
                ego_actor_id=_find_ego_actor_id(directory, result),
                parked_obstacle=parked if isinstance(parked, Mapping) else None,
                model_name=model_name,
                model_version=model_version,
                git_head=git_head,
                result_path=result_path,
                evidence_root=evidence_root,
                repo_root=repo_root,
            )
        )
    return episodes


def _default_repo_root() -> Path:
    return Path(__file__).resolve().parents[3]


def _resolve_path(
    value: Any, episode: Episode
) -> tuple[Path | None, bool]:
    if not value:
        return None, False
    path = Path(str(value))
    candidates: list[Path] = []
    if path.is_absolute():
        candidates.append(path)
    else:
        candidates.extend(
            (
                episode.repo_root / path,
                episode.directory / path,
                episode.directory.parent / path,
            )
        )
    for candidate in candidates:
        try:
            resolved = candidate.resolve()
        except OSError:
            continue
        if not resolved.exists():
            continue
        if not (
            _is_relative_to(resolved, episode.repo_root)
            or _is_relative_to(resolved, episode.evidence_root)
        ):
            return None, False
        return resolved, True
    return candidates[0].resolve() if candidates else None, False


def _is_relative_to(path: Path, root: Path) -> bool:
    try:
        path.relative_to(root)
        return True
    except ValueError:
        return False


def _artifact(
    value: Any, role: str, episode: Episode, recorded_sha: Any = None
) -> ImageArtifact | None:
    path, exists = _resolve_path(value, episode)
    if path is None:
        return None
    computed = _sha256_file(path) if exists else None
    recorded = str(recorded_sha) if recorded_sha else None
    if not exists:
        status = "MISSING"
    elif recorded is None:
        status = "UNRECORDED"
    elif computed == recorded:
        status = "MATCH"
    else:
        status = "MISMATCH"
    return ImageArtifact(
        path=path,
        role=role,
        recorded_sha256=recorded,
        computed_sha256=computed,
        exists=exists,
        hash_match=status,
    )


def _camera_payload(camera: Mapping[str, Any]) -> Mapping[str, Any]:
    world = camera.get("world_transform")
    world = world if isinstance(world, Mapping) else {}
    return {
        "x": _float(world.get("x")),
        "y": _float(world.get("y")),
        "z": _float(world.get("z")),
        "yaw": _float(world.get("yaw")),
        "pitch": _float(world.get("pitch")),
        "roll": _float(world.get("roll")),
        "fov": _float(camera.get("fov")),
        "width": _int(camera.get("width")),
        "height": _int(camera.get("height")),
        "image_frame": _int(camera.get("image_frame")),
        "actor_id": _int(camera.get("actor_id")),
        "local_offset": camera.get("local_offset"),
        "local_yaw": _float(camera.get("local_yaw")),
        "local_pitch": _float(camera.get("local_pitch")),
    }


def _ego_payload(ego: Any) -> Mapping[str, Any] | None:
    if not isinstance(ego, Mapping):
        return None
    return {
        key: _float(ego.get(key))
        for key in ("x", "y", "z", "yaw", "pitch", "roll")
    }


def _occlusion_actors(
    occlusion: Mapping[str, Any] | None,
    intrusions: Iterable[Mapping[str, Any]] | None,
    ego_actor_id: int | None = None,
) -> tuple[list[ActorRecord], bool]:
    occlusion = occlusion or {}
    intrusion_list = [item for item in (intrusions or []) if isinstance(item, Mapping)]
    ratios = {
        int(item["actor_id"]): item
        for item in intrusion_list
        if isinstance(item.get("actor_id"), (int, float))
    }
    payload: list[Mapping[str, Any]] = []
    seen: set[int] = set()
    for item in occlusion.get("occluders", []) or []:
        if not isinstance(item, Mapping):
            continue
        actor_id = _int(item.get("actor_id"))
        if actor_id is None or actor_id in seen:
            continue
        seen.add(actor_id)
        payload.append(item)
    for item in intrusion_list:
        actor_id = _int(item.get("actor_id"))
        if actor_id is None or actor_id in seen:
            continue
        seen.add(actor_id)
        payload.append(item)
    actors = actor_records_from_payload(payload, recorded_ratios=ratios)
    includes_ego = any(
        actor.role_name.startswith("vln_ego")
        or (ego_actor_id is not None and actor.actor_id == ego_actor_id)
        for actor in actors
    )
    return actors, includes_ego


def _critical_ratio(occlusion: Mapping[str, Any] | None) -> float | None:
    if not isinstance(occlusion, Mapping):
        return None
    value = occlusion.get("critical_occluded_ratio")
    return _float(value)


def _candidate_from_quality(
    item: Mapping[str, Any], quality: Mapping[str, Any], episode: Episode
) -> CandidateSource:
    occlusion = quality.get("occlusion")
    actors, includes_ego = _occlusion_actors(
        occlusion, quality.get("intrusions"), episode.ego_actor_id
    )
    return CandidateSource(
        bay_id=str(item.get("bay_id") or ""),
        slot_node_id=item.get("slot_node_id"),
        label=item.get("label") or None,
        corners=[list(point) for point in item.get("corners", [])] or None,
        all_in_frame=bool(item.get("all_in_frame")) if "all_in_frame" in item else None,
        in_frame_ratio=_float(item.get("in_frame_ratio")),
        actors=actors,
        recorded_max_intrusion=(
            _float(quality.get("intrusion_3d_ratio"))
            if quality
            else None
        ),
        recorded_includes_ego=includes_ego,
        occluder_unknown=(
            bool(quality.get("occluder_unknown"))
            if "occluder_unknown" in quality
            else None
        ),
        occlusion_present=bool(isinstance(occlusion, Mapping)),
        occlusion_method=(
            str(occlusion.get("method")) if isinstance(occlusion, Mapping) and occlusion.get("method") else None
        ),
        floor_z=(
            _float(occlusion.get("floor_z")) if isinstance(occlusion, Mapping) else None
        ),
        critical_occluded_ratio=_critical_ratio(occlusion),
        image_quality_status=quality.get("quality_status"),
        acceptance_status=None,
        observability=None,
        visibility=None,
        source_note=f"{episode.episode_id}:{item.get('bay_id')}",
        occlusion_metadata=dict(occlusion) if isinstance(occlusion, Mapping) else None,
        intrusion_metadata=[
            dict(entry)
            for entry in (quality.get("intrusions") or [])
            if isinstance(entry, Mapping)
        ],
    )


def _binding_set_observation(
    path: Path, data: Mapping[str, Any], episode: Episode
) -> SourceObservation | None:
    camera_raw = data.get("camera")
    projected = data.get("projected")
    if not isinstance(camera_raw, Mapping) or not isinstance(projected, list):
        return None
    camera = _camera_payload(camera_raw)
    quality = data.get("candidate_quality")
    quality = quality if isinstance(quality, Mapping) else {}
    candidates = [
        _candidate_from_quality(item, quality.get(item.get("bay_id")) or {}, episode)
        for item in projected
        if isinstance(item, Mapping) and item.get("bay_id")
    ]
    binding = data.get("binding")
    binding = binding if isinstance(binding, Mapping) else {}
    requested = binding.get("bay_id") if binding.get("status") == "bound" else None
    overlay = _artifact(data.get("overlay_png"), "binding_overlay_model_input", episode, data.get("overlay_png_sha256"))
    raw = _artifact(camera_raw.get("raw_png"), "raw", episode, camera_raw.get("raw_png_sha256"))
    image = overlay if overlay is not None and overlay.exists else raw
    frame_id = camera.get("image_frame")
    prompt = data.get("prompt") if isinstance(data.get("prompt"), str) else None
    model_text = data.get("model_text") if isinstance(data.get("model_text"), str) else None
    parse = data.get("parse") if isinstance(data.get("parse"), Mapping) else None
    issues: list[str] = []
    if model_text is None:
        issues.append("model_not_called")
    model_meta = {}
    if isinstance(binding.get("evidence"), Mapping):
        model_meta["binding_evidence"] = binding["evidence"]
    input_region = {
        "method": "projected_bay_polygon" if overlay and overlay.exists else "none",
        "status": "MATCHED" if overlay and overlay.exists else "UNKNOWN",
        "hull": None,
        "target_polygon_coverage_ratio": 1.0 if overlay and overlay.exists else None,
        "outside_target_ratio": 0.0 if overlay and overlay.exists else None,
        "adjacent_actor_overlap_ratio": None,
        "notes": [],
    }
    return SourceObservation(
        kind=RECORD_BINDING_SET,
        path=path,
        frame_id=frame_id,
        timestamp=data.get("timestamp"),
        camera=camera,
        ego=_ego_payload(data.get("ego_pose")),
        candidates=candidates,
        requested_target_bay_id=str(requested) if requested else None,
        image=image,
        raw_image=raw,
        overlay_image=overlay,
        diagnostic_image=None,
        prompt=prompt,
        model_text=model_text,
        parse=parse,
        verification=None,
        occupancy_label=None,
        evidence_status=None,
        evidence_reasons=[],
        model_request_id=(
            str(binding.get("model_request_id"))
            if binding.get("model_request_id")
            else None
        ),
        server_response_id=(
            str(data.get("server_response_id"))
            if data.get("server_response_id")
            else None
        ),
        model_metadata=model_meta,
        acceptance=None,
        input_region=input_region,
        issues=issues,
    )


def _single_candidate(
    data: Mapping[str, Any], episode: Episode
) -> CandidateSource:
    occlusion = data.get("occlusion")
    intrusions = data.get("intrusions")
    actors, includes_ego = _occlusion_actors(
        occlusion if isinstance(occlusion, Mapping) else None,
        intrusions if isinstance(intrusions, list) else None,
        episode.ego_actor_id,
    )
    projected = data.get("projected")
    projected = projected if isinstance(projected, Mapping) else {}
    acceptance = data.get("acceptance") if isinstance(data.get("acceptance"), Mapping) else {}
    return CandidateSource(
        bay_id=str(data.get("target_bay_id") or projected.get("bay_id") or ""),
        slot_node_id=data.get("target_slot_node_id") or projected.get("slot_node_id"),
        label=projected.get("label"),
        corners=[list(point) for point in projected.get("corners", [])] or None,
        all_in_frame=(
            bool(projected.get("all_in_frame"))
            if "all_in_frame" in projected
            else None
        ),
        in_frame_ratio=_float(projected.get("in_frame_ratio")),
        actors=actors,
        recorded_max_intrusion=_float(data.get("intrusion_3d_ratio")),
        recorded_includes_ego=includes_ego,
        occluder_unknown=(
            bool(data.get("occluder_unknown"))
            if "occluder_unknown" in data
            else None
        ),
        occlusion_present=bool(isinstance(occlusion, Mapping)),
        occlusion_method=(
            str(occlusion.get("method"))
            if isinstance(occlusion, Mapping) and occlusion.get("method")
            else None
        ),
        floor_z=(
            _float(occlusion.get("floor_z")) if isinstance(occlusion, Mapping) else None
        ),
        critical_occluded_ratio=_critical_ratio(occlusion),
        image_quality_status=data.get("image_quality_status"),
        acceptance_status=acceptance.get("acceptance_status"),
        observability=acceptance.get("occupancy_observability"),
        visibility=acceptance.get("target_visibility"),
        source_note=f"{episode.episode_id}:{data.get('target_bay_id')}",
        occlusion_metadata=dict(occlusion) if isinstance(occlusion, Mapping) else None,
        intrusion_metadata=[
            dict(entry)
            for entry in (intrusions or [])
            if isinstance(entry, Mapping)
        ],
    )


def _single_observation(
    path: Path, data: Mapping[str, Any], episode: Episode
) -> SourceObservation | None:
    camera_raw = data.get("camera")
    if not isinstance(camera_raw, Mapping):
        return None
    candidate = _single_candidate(data, episode)
    if not candidate.bay_id:
        return None
    camera = _camera_payload(camera_raw)
    image = _artifact(data.get("image_ref"), "volume_overlay_model_input", episode, data.get("image_sha256"))
    raw = _artifact(data.get("raw_image_ref"), "raw", episode, data.get("raw_image_sha256"))
    if image is None or not image.exists:
        image = raw
    acceptance = data.get("acceptance") if isinstance(data.get("acceptance"), Mapping) else None
    input_region = {
        "method": "projected_bay_volume",
        "status": "MATCHED" if image is not None and image.exists else "UNKNOWN",
        "hull": None,
        "target_polygon_coverage_ratio": None,
        "outside_target_ratio": None,
        "adjacent_actor_overlap_ratio": None,
        "notes": ["volume overlay is the historical model input"],
    }
    issues: list[str] = []
    if not data.get("model_text"):
        issues.append("model_not_called")
    return SourceObservation(
        kind=RECORD_SINGLE,
        path=path,
        frame_id=camera.get("image_frame"),
        timestamp=data.get("captured_at"),
        camera=camera,
        ego=_ego_payload(data.get("ego_pose")),
        candidates=[candidate],
        requested_target_bay_id=candidate.bay_id,
        image=image,
        raw_image=raw,
        overlay_image=image,
        diagnostic_image=None,
        prompt=data.get("prompt") if isinstance(data.get("prompt"), str) else None,
        model_text=data.get("model_text") if isinstance(data.get("model_text"), str) else None,
        parse=data.get("parse") if isinstance(data.get("parse"), Mapping) else None,
        verification=None,
        occupancy_label=(
            str(data.get("occupancy")) if data.get("occupancy") is not None else None
        ),
        evidence_status=None,
        evidence_reasons=[],
        model_request_id=None,
        server_response_id=None,
        model_metadata={},
        acceptance=acceptance,
        input_region=input_region,
        issues=issues,
    )


def _verification_observation(
    path: Path, data: Mapping[str, Any], episode: Episode
) -> SourceObservation | None:
    camera_raw = data.get("camera")
    projection = data.get("projection")
    if not isinstance(camera_raw, Mapping) or not isinstance(projection, Mapping):
        return None
    bay_id = projection.get("bay_id")
    if not bay_id:
        return None
    camera = _camera_payload(camera_raw)
    occlusion = data.get("occlusion")
    occlusion = occlusion if isinstance(occlusion, Mapping) else None
    intrusions = data.get("intrusions") if isinstance(data.get("intrusions"), list) else None
    actors, includes_ego = _occlusion_actors(
        occlusion, intrusions, episode.ego_actor_id
    )
    region = None
    region_hull = None
    if occlusion and isinstance(occlusion.get("regions"), Mapping):
        critical = occlusion["regions"].get("critical")
        if isinstance(critical, Mapping):
            region = critical
            region_hull = critical.get("image_hull")
    verification = data.get("verification") if isinstance(data.get("verification"), Mapping) else None
    candidate = CandidateSource(
        bay_id=str(bay_id),
        slot_node_id=projection.get("slot_node_id"),
        label="A",
        corners=[list(point) for point in projection.get("corners", [])] or None,
        all_in_frame=(
            bool(projection.get("all_in_frame"))
            if "all_in_frame" in projection
            else None
        ),
        in_frame_ratio=_float(projection.get("in_frame_ratio")),
        actors=actors,
        recorded_max_intrusion=_float(data.get("target_intrusion_ratio")),
        recorded_includes_ego=includes_ego,
        occluder_unknown=(
            bool(data.get("occluder_unknown"))
            if "occluder_unknown" in data
            else None
        ),
        occlusion_present=occlusion is not None,
        occlusion_method=(
            str(occlusion.get("method"))
            if occlusion is not None and occlusion.get("method")
            else None
        ),
        floor_z=(
            _float(occlusion.get("floor_z")) if occlusion is not None else None
        ),
        critical_occluded_ratio=_critical_ratio(occlusion),
        image_quality_status=data.get("image_quality_status"),
        acceptance_status=None,
        observability=None,
        visibility=None,
        source_note=f"{episode.episode_id}:{data.get('observation_id')}",
        occlusion_metadata=dict(occlusion) if occlusion is not None else None,
        intrusion_metadata=[
            dict(entry)
            for entry in (intrusions or [])
            if isinstance(entry, Mapping)
        ],
    )
    image = _artifact(data.get("overlay_image"), "critical_hull_overlay_model_input", episode, data.get("overlay_image_sha256"))
    raw = _artifact(data.get("raw_image"), "raw", episode, data.get("raw_image_sha256"))
    diagnostic = _artifact(data.get("diagnostic_image"), "diagnostic", episode, data.get("diagnostic_image_sha256"))
    if image is None or not image.exists:
        image = raw
    input_region = _verification_region(region_hull, candidate, data)
    issues: list[str] = []
    if not data.get("model_called"):
        issues.append("model_not_called")
    return SourceObservation(
        kind=RECORD_VERIFICATION,
        path=path,
        frame_id=_int(data.get("frame_id")),
        timestamp=(
            str(verification.get("captured_at"))
            if verification and verification.get("captured_at")
            else data.get("captured_at")
        ),
        camera=camera,
        ego=_ego_payload(data.get("ego")),
        candidates=[candidate],
        requested_target_bay_id=str(bay_id),
        image=image,
        raw_image=raw,
        overlay_image=image,
        diagnostic_image=diagnostic,
        prompt=data.get("prompt") if isinstance(data.get("prompt"), str) else None,
        model_text=data.get("model_text") if isinstance(data.get("model_text"), str) else None,
        parse=None,
        verification=verification,
        occupancy_label=(
            str(data.get("occupancy"))
            if data.get("occupancy") is not None
            else (
                str(verification.get("occupancy"))
                if verification and verification.get("occupancy") is not None
                else None
            )
        ),
        evidence_status=(
            str(data.get("evidence_status")) if data.get("evidence_status") else None
        ),
        evidence_reasons=[str(item) for item in data.get("evidence_reasons", [])],
        model_request_id=(
            str(verification.get("model_request_id"))
            if verification and verification.get("model_request_id")
            else None
        ),
        server_response_id=(
            str(data.get("server_response_id"))
            if data.get("server_response_id")
            else (
                str(verification.get("server_response_id"))
                if verification and verification.get("server_response_id")
                else None
            )
        ),
        model_metadata={
            key: verification.get(key)
            for key in (
                "selected_label",
                "identity_verified",
                "identity_mismatch",
                "occupancy",
                "boundary_clear",
                "occluded",
                "evidence_sufficient",
                "request_status",
            )
            if verification and key in verification
        },
        acceptance=None,
        input_region=input_region,
        issues=issues,
    )


def _verification_region(
    region_hull: Any,
    candidate: CandidateSource,
    data: Mapping[str, Any],
) -> Mapping[str, Any]:
    from vln.carla.parking_entities import polygon_area, polygon_intersection_area

    if not region_hull or len(region_hull) < 3 or not candidate.corners:
        return {
            "method": "critical_visible_hull",
            "status": "UNKNOWN",
            "hull": region_hull,
            "target_polygon_coverage_ratio": None,
            "outside_target_ratio": None,
            "adjacent_actor_overlap_ratio": None,
            "notes": ["critical hull unavailable"],
        }
    target = [tuple(point) for point in candidate.corners]
    hull = [tuple(point) for point in region_hull]
    hull_area = polygon_area(hull)
    target_area = polygon_area(target)
    overlap = polygon_intersection_area(hull, target)
    outside = (hull_area - overlap) / hull_area if hull_area > 0 else 1.0
    coverage = overlap / target_area if target_area > 0 else 0.0
    actor_overlap = 0.0
    for item in data.get("occluder_hulls", []) or []:
        if not isinstance(item, Mapping):
            continue
        if str(item.get("role_name", "")).startswith("vln_ego"):
            continue
        actor_hull = item.get("hull")
        if actor_hull and len(actor_hull) >= 3 and hull_area > 0:
            actor_overlap = max(
                actor_overlap,
                polygon_intersection_area(hull, [tuple(point) for point in actor_hull])
                / hull_area,
            )
    status = "MISMATCHED" if outside > 0.15 or coverage < 0.85 else "MATCHED"
    return {
        "method": "critical_visible_hull",
        "status": status,
        "hull": region_hull,
        "target_polygon_coverage_ratio": round(coverage, 6),
        "outside_target_ratio": round(outside, 6),
        "adjacent_actor_overlap_ratio": round(actor_overlap, 6),
        "notes": [
            "overlay is the convex hull of visible critical-volume samples, not the floor polygon"
        ],
    }


def iter_source_observations(episode: Episode) -> Iterable[SourceObservation]:
    binding_dir = episode.directory / "target_binding"
    if binding_dir.is_dir():
        for path in sorted(binding_dir.glob("*.json")):
            if path.name in _AGGREGATE_BINDING_FILES:
                continue
            data = _load_json(path)
            if not isinstance(data, Mapping):
                continue
            if "target_bay_id" in data and isinstance(data.get("camera"), Mapping):
                observation = _single_observation(path, data, episode)
            elif isinstance(data.get("projected"), list) and isinstance(
                data.get("camera"), Mapping
            ):
                observation = _binding_set_observation(path, data, episode)
            else:
                observation = None
            if observation is not None:
                yield observation

    verification_dir = episode.directory / "target_verification"
    if verification_dir.is_dir():
        for path in sorted(verification_dir.glob("attempt_*/*.json")):
            if path.name in _VERIFICATION_AGGREGATES:
                continue
            data = _load_json(path)
            if not isinstance(data, Mapping) or "observation_id" not in data:
                continue
            observation = _verification_observation(path, data, episode)
            if observation is not None:
                yield observation
