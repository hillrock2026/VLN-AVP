"""CAP-17.01-01: real Taichu scene understanding into production planning.

The module is the smallest integration between a real CARLA observation and the
existing Skill Framework. It does **not** create a runtime, planner, contract,
validator or Kernel session; every downstream decision is delegated:

    SceneEvidenceBundle (real CARLA images/snapshot/ego/target evidence)
      -> real ZDTaichu image request (existing server client)
      -> strict line-block parser + deterministic multi-view fusion
      -> TaichuSceneUnderstanding (scene / ego / target / occupancy / task)
      -> existing approach endpoint planner (real candidates)
      -> existing MeasuredTargetEvidence + SkillComposer + SkillGraphValidator
      -> existing SkillRequirement/RequirementExtraction vocabulary

Safety boundaries:

* the model's answer is untrusted text and never becomes a motion command;
* model confidence is never geometry, reachability or execution readiness;
* UNKNOWN/OCCUPIED/CONFLICT evidence is preserved, never promoted to CLEAR;
* an unavailable live Ego remains UNAVAILABLE and blocks requirement execution;
* a missing/malformed/conflicting model answer fails closed;
* no CARLA tick, actor spawn, session, permit, HMAC or Kernel call is made here.
"""

from __future__ import annotations

import hashlib
import json
import math
import re
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence

from vln.carla.approach_feasibility import (
    ApproachPlanStatus,
    plan_approach_endpoint,
)
from vln.carla.parking_entities import BAY_ENTITIES, bay_entity
from vln.carla.entry_reachability import evaluate_entry_reachability
from vln.carla.target_entry_geometry import BOUNDARY_PAINTED
from vln.carla.parking_target_descriptor import require_target_descriptor
from vln.carla.target_profiles import require_target_profile
from vln.parking.entry import EntryBudget, EntryTolerances
from vln.skills.composer import (
    ParkingTaskSpec,
    TaskConstraints,
    VehicleSnapshot,
)
from vln.skills.contract import SkillStatus
from vln.skills.planning import PlanningEvidence, approach_verdict_from_endpoint_plan
from vln.skills.production_stages import build_production_registry
from vln.skills.registry import SkillRegistry
from vln.skills.requirement_composition import compose_requirement_graph
from vln.skills.requirement_extraction import (
    CAPABILITY_ALIGNMENT,
    CAPABILITY_APPROACH,
    CAPABILITY_ENTRY,
    CAPABILITY_POSE_REFINEMENT,
    CAPABILITY_RECOVERY,
    CAPABILITY_REOBSERVATION,
    RequirementBlockingState,
    RequirementExtraction,
    RequirementExtractionStatus,
    RequirementStatus,
    SkillRequirement,
)
from vln.skills.scene_pipeline import MeasuredTargetEvidence, plan_scene_skill_graph
from vln.skills.validator import SkillGraphValidator

__all__ = [
    "SCENE_EVIDENCE_SCHEMA",
    "SCENE_UNDERSTANDING_SCHEMA",
    "SCENE_INTEGRATION_SCHEMA",
    "EGO_AVAILABLE",
    "EGO_UNAVAILABLE",
    "EGO_UNKNOWN",
    "TARGET_GROUNDED",
    "TARGET_AMBIGUOUS",
    "TARGET_NOT_GROUNDED",
    "TARGET_UNKNOWN",
    "TARGET_CONFLICT",
    "OCCUPANCY_UNKNOWN",
    "OCCUPANCY_OCCUPIED",
    "OCCUPANCY_CLEAR_AT_TESTED_QUERY",
    "OCCUPANCY_CONFLICT",
    "NAVIGABLE_CLEAR",
    "NAVIGABLE_LIMITED",
    "NAVIGABLE_BLOCKED",
    "NAVIGABLE_UNKNOWN",
    "PARKING_START_TASK",
    "PARKING_REQUEST_OBSERVATION",
    "PARKING_SAFE_STOP",
    "INTEGRATION_INTEGRATED",
    "INTEGRATION_EVIDENCE_PENDING",
    "INTEGRATION_TARGET_CONFLICT",
    "INTEGRATION_TARGET_NOT_BOUND",
    "INTEGRATION_CANDIDATES_INFEASIBLE",
    "INTEGRATION_GRAPH_NOT_COMPOSED",
    "INTEGRATION_SAFE_STOP",
    "SceneUnderstandingError",
    "SceneEvidenceBundleError",
    "ImageEvidence",
    "SceneEvidenceBundle",
    "TaichuSceneUnderstanding",
    "TaichuPlannerAdvisor",
    "SceneIntegrationResult",
    "build_scene_understanding_prompt",
    "parse_scene_understanding",
    "run_scene_understanding",
    "explicit_target_bay_from_instruction",
    "build_scene_skill_requirements",
    "integrate_scene_understanding",
]

SCENE_EVIDENCE_SCHEMA = "vln.carla.scene_evidence_bundle.v1"
SCENE_UNDERSTANDING_SCHEMA = "vln.carla.taichu_scene_understanding.v1"
SCENE_INTEGRATION_SCHEMA = "vln.carla.scene_understanding_integration.v1"

EGO_AVAILABLE = "AVAILABLE"
EGO_UNAVAILABLE = "UNAVAILABLE"
EGO_UNKNOWN = "UNKNOWN"
_EGO_STATES = frozenset({EGO_AVAILABLE, EGO_UNAVAILABLE, EGO_UNKNOWN})

TARGET_GROUNDED = "GROUNDED"
TARGET_AMBIGUOUS = "AMBIGUOUS"
TARGET_NOT_GROUNDED = "NOT_GROUNDED"
TARGET_UNKNOWN = "UNKNOWN"
TARGET_CONFLICT = "CONFLICT"
_TARGET_STATES = frozenset(
    {TARGET_GROUNDED, TARGET_AMBIGUOUS, TARGET_NOT_GROUNDED, TARGET_UNKNOWN,
     TARGET_CONFLICT}
)

OCCUPANCY_UNKNOWN = "UNKNOWN"
OCCUPANCY_OCCUPIED = "OCCUPIED"
OCCUPANCY_CLEAR_AT_TESTED_QUERY = "CLEAR_AT_TESTED_QUERY"
OCCUPANCY_CONFLICT = "CONFLICT"
_OCCUPANCY_STATES = frozenset(
    {OCCUPANCY_UNKNOWN, OCCUPANCY_OCCUPIED, OCCUPANCY_CLEAR_AT_TESTED_QUERY,
     OCCUPANCY_CONFLICT}
)

NAVIGABLE_CLEAR = "CLEAR"
NAVIGABLE_LIMITED = "LIMITED"
NAVIGABLE_BLOCKED = "BLOCKED"
NAVIGABLE_UNKNOWN = "UNKNOWN"
_NAVIGABLE_STATES = frozenset(
    {NAVIGABLE_CLEAR, NAVIGABLE_LIMITED, NAVIGABLE_BLOCKED, NAVIGABLE_UNKNOWN}
)

PARKING_START_TASK = "START_TASK"
PARKING_REQUEST_OBSERVATION = "REQUEST_OBSERVATION"
PARKING_SAFE_STOP = "SAFE_STOP"
_PARKING_STATES = frozenset(
    {PARKING_START_TASK, PARKING_REQUEST_OBSERVATION, PARKING_SAFE_STOP}
)

INTEGRATION_INTEGRATED = "INTEGRATED"
INTEGRATION_EVIDENCE_PENDING = "EVIDENCE_PENDING"
INTEGRATION_TARGET_CONFLICT = "TARGET_CONFLICT"
INTEGRATION_TARGET_NOT_BOUND = "TARGET_NOT_BOUND"
INTEGRATION_CANDIDATES_INFEASIBLE = "CANDIDATES_INFEASIBLE"
INTEGRATION_GRAPH_NOT_COMPOSED = "GRAPH_NOT_COMPOSED"
INTEGRATION_SAFE_STOP = "SAFE_STOP"

_CAPABILITIES_IN_ORDER = (
    CAPABILITY_APPROACH,
    CAPABILITY_ALIGNMENT,
    CAPABILITY_ENTRY,
    CAPABILITY_POSE_REFINEMENT,
    CAPABILITY_REOBSERVATION,
    CAPABILITY_RECOVERY,
)
_REQUIREMENT_STAGE = {
    CAPABILITY_APPROACH: "approach",
    CAPABILITY_ALIGNMENT: "alignment",
    CAPABILITY_ENTRY: "entry",
    CAPABILITY_POSE_REFINEMENT: "refinement",
    CAPABILITY_REOBSERVATION: "observation",
    CAPABILITY_RECOVERY: "recovery",
}
_SKILL_FOR_CAPABILITY = {
    CAPABILITY_APPROACH: "vln.approach.endpoint_feasibility",
    CAPABILITY_ALIGNMENT: "vln.motion.alignment",
    CAPABILITY_ENTRY: "vln.motion.entry",
    CAPABILITY_POSE_REFINEMENT: "vln.motion.refinement",
    CAPABILITY_REOBSERVATION: "vln.scene.reobserve",
    CAPABILITY_RECOVERY: "vln.scene.recover",
}

_LINE_KEYS = (
    "SceneSummary",
    "EgoGrounding",
    "TargetBayId",
    "TargetGrounding",
    "Occupancy",
    "NavigableSpace",
    "ParkingTask",
    "Requirements",
    "Confidence",
    "Uncertainties",
    "MissingEvidence",
    "Conflicts",
    "Replan",
)

_BAY_TOKEN_RE = re.compile(r"(?i)\b(?:bay\s*)?b0*(\d{1,2})\b")
_BAY_CN_RE = re.compile(r"(\d{1,2})\s*号车位")


class SceneEvidenceBundleError(ValueError):
    """A real-CARLA evidence bundle is inconsistent or missing a required part."""


class SceneUnderstandingError(ValueError):
    """Taichu output could not be accepted without guessing or repairing."""


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _nonblank(value: object, name: str) -> str:
    if type(value) is not str or not value.strip():
        raise ValueError(f"{name} must be a non-blank string")
    return value


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _jsonable(value: Any) -> Any:
    if value is None or isinstance(value, (bool, int, float, str)):
        return value
    if isinstance(value, Mapping):
        return {str(key): _jsonable(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_jsonable(item) for item in value]
    to_metadata = getattr(value, "to_metadata", None)
    if callable(to_metadata):
        return _jsonable(to_metadata())
    to_dict = getattr(value, "to_dict", None)
    if callable(to_dict):
        return _jsonable(to_dict())
    return str(value)


def _split_items(value: str) -> tuple[str, ...]:
    text = value.strip()
    if not text or text.upper() in ("NONE", "N/A"):
        return ()
    items = [
        item.strip()
        for item in re.split(r"[;,]", text)
        if item.strip()
    ]
    return tuple(dict.fromkeys(items))


# --------------------------------------------------------------------------- #
# Evidence bundle
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class ImageEvidence:
    """One real CARLA RGB frame and the pose/frame that produced it."""

    image_id: str
    path: str
    sha256: str
    width: int
    height: int
    frame_id: int
    sim_frame: int
    timestamp_s: float
    camera_transform: Mapping[str, Any]
    role: str
    source: str = "carla.sensor.camera.rgb"
    file_sha256: Optional[str] = None

    def __post_init__(self) -> None:
        _nonblank(self.image_id, "image_id")
        _nonblank(self.path, "path")
        _nonblank(self.sha256, "sha256")
        _nonblank(self.role, "role")
        _nonblank(self.source, "source")
        for name in ("width", "height", "frame_id", "sim_frame"):
            value = getattr(self, name)
            if type(value) is not int or value < 0:
                raise ValueError(f"{name} must be a non-negative int")
        if self.width <= 0 or self.height <= 0:
            raise ValueError("image dimensions must be positive")
        _finite(self.timestamp_s, "timestamp_s")
        if not isinstance(self.camera_transform, Mapping):
            raise ValueError("camera_transform must be an object")
        if self.file_sha256 is not None:
            _nonblank(self.file_sha256, "file_sha256")

    def to_metadata(self) -> dict:
        return {
            "image_id": self.image_id,
            "path": self.path,
            "sha256": self.sha256,
            "file_sha256": self.file_sha256,
            "width": self.width,
            "height": self.height,
            "frame_id": self.frame_id,
            "sim_frame": self.sim_frame,
            "frame_delta": self.sim_frame - self.frame_id,
            "timestamp_s": round(float(self.timestamp_s), 6),
            "camera_transform": _jsonable(self.camera_transform),
            "role": self.role,
            "source": self.source,
        }

    @classmethod
    def from_metadata(cls, value: Mapping[str, Any]) -> "ImageEvidence":
        return cls(
            image_id=str(value["image_id"]),
            path=str(value["path"]),
            sha256=str(value["sha256"]),
            width=int(value["width"]),
            height=int(value["height"]),
            frame_id=int(value["frame_id"]),
            sim_frame=int(value["sim_frame"]),
            timestamp_s=float(value["timestamp_s"]),
            camera_transform=dict(value.get("camera_transform") or {}),
            role=str(value.get("role") or "scene"),
            source=str(value.get("source") or "carla.sensor.camera.rgb"),
            file_sha256=(
                None
                if value.get("file_sha256") is None
                else str(value["file_sha256"])
            ),
        )


@dataclass(frozen=True)
class SceneEvidenceBundle:
    """Real CARLA observation with every missing piece explicit."""

    scene_id: str
    captured_at_utc: str
    map_name: str
    carla_endpoint: str
    snapshot_id: str
    snapshot_frame: int
    snapshot_frame_end: int
    snapshot_status: str
    images: tuple[ImageEvidence, ...]
    ego: Mapping[str, Any]
    scene_geometry: Mapping[str, Any]
    target: Mapping[str, Any]
    obstacles: Mapping[str, Any]
    occupancy: Mapping[str, Any]
    provenance: Mapping[str, Any] = field(default_factory=dict)
    limitations: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        _nonblank(self.scene_id, "scene_id")
        _nonblank(self.captured_at_utc, "captured_at_utc")
        _nonblank(self.map_name, "map_name")
        _nonblank(self.carla_endpoint, "carla_endpoint")
        _nonblank(self.snapshot_id, "snapshot_id")
        _nonblank(self.snapshot_status, "snapshot_status")
        if not self.images:
            raise SceneEvidenceBundleError("at least one real image is required")
        if len({image.image_id for image in self.images}) != len(self.images):
            raise SceneEvidenceBundleError("image ids must be unique")
        for name in ("snapshot_frame", "snapshot_frame_end"):
            value = getattr(self, name)
            if type(value) is not int or value < 0:
                raise ValueError(f"{name} must be a non-negative int")
        if self.snapshot_frame_end < self.snapshot_frame:
            raise SceneEvidenceBundleError("snapshot frame window is reversed")
        for image in self.images:
            if image.sim_frame > self.snapshot_frame_end + 2:
                raise SceneEvidenceBundleError(
                    f"image {image.image_id} is newer than the snapshot window"
                )
            if self.snapshot_frame - image.sim_frame > 300:
                raise SceneEvidenceBundleError(
                    f"image {image.image_id} is too old for the snapshot"
                )
        ego_status = str(self.ego.get("status") or "")
        if ego_status not in _EGO_STATES:
            raise ValueError("ego.status must be AVAILABLE/UNAVAILABLE/UNKNOWN")
        if ego_status == EGO_AVAILABLE and not self.ego.get("pose"):
            raise SceneEvidenceBundleError("an available ego needs a pose")
        if not isinstance(self.scene_geometry, Mapping):
            raise ValueError("scene_geometry must be an object")
        if not isinstance(self.target, Mapping):
            raise ValueError("target must be an object")
        if not isinstance(self.obstacles, Mapping):
            raise ValueError("obstacles must be an object")
        if not isinstance(self.occupancy, Mapping):
            raise ValueError("occupancy must be an object")
        occupancy_status = str(self.occupancy.get("status") or "")
        if occupancy_status not in _OCCUPANCY_STATES:
            raise ValueError("occupancy.status is not a known state")

    @property
    def ego_status(self) -> str:
        return str(self.ego["status"])

    @property
    def target_bay_id(self) -> Optional[str]:
        value = self.target.get("bay_id")
        return None if value in (None, "", "NONE", "UNKNOWN") else str(value)

    def to_metadata(self) -> dict:
        return {
            "schema": SCENE_EVIDENCE_SCHEMA,
            "scene_id": self.scene_id,
            "captured_at_utc": self.captured_at_utc,
            "map_name": self.map_name,
            "carla_endpoint": self.carla_endpoint,
            "snapshot_id": self.snapshot_id,
            "snapshot_frame": self.snapshot_frame,
            "snapshot_frame_end": self.snapshot_frame_end,
            "snapshot_status": self.snapshot_status,
            "images": [image.to_metadata() for image in self.images],
            "ego": _jsonable(self.ego),
            "scene_geometry": _jsonable(self.scene_geometry),
            "target": _jsonable(self.target),
            "obstacles": _jsonable(self.obstacles),
            "occupancy": _jsonable(self.occupancy),
            "provenance": _jsonable(self.provenance),
            "limitations": list(self.limitations),
        }

    def save(self, path: str | Path) -> Path:
        destination = Path(path)
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_text(
            json.dumps(self.to_metadata(), indent=1, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        return destination

    @classmethod
    def from_metadata(cls, value: Mapping[str, Any]) -> "SceneEvidenceBundle":
        if value.get("schema") != SCENE_EVIDENCE_SCHEMA:
            raise ValueError("unexpected scene evidence schema")
        return cls(
            scene_id=str(value["scene_id"]),
            captured_at_utc=str(value["captured_at_utc"]),
            map_name=str(value["map_name"]),
            carla_endpoint=str(value["carla_endpoint"]),
            snapshot_id=str(value["snapshot_id"]),
            snapshot_frame=int(value["snapshot_frame"]),
            snapshot_frame_end=int(value["snapshot_frame_end"]),
            snapshot_status=str(value["snapshot_status"]),
            images=tuple(
                ImageEvidence.from_metadata(item) for item in value["images"]
            ),
            ego=dict(value["ego"]),
            scene_geometry=dict(value["scene_geometry"]),
            target=dict(value["target"]),
            obstacles=dict(value["obstacles"]),
            occupancy=dict(value["occupancy"]),
            provenance=dict(value.get("provenance") or {}),
            limitations=tuple(str(item) for item in value.get("limitations") or ()),
        )

    @classmethod
    def load(cls, path: str | Path) -> "SceneEvidenceBundle":
        payload = json.loads(Path(path).read_text(encoding="utf-8"))
        if not isinstance(payload, Mapping):
            raise ValueError("scene evidence root must be an object")
        return cls.from_metadata(payload)


# --------------------------------------------------------------------------- #
# Prompt and strict parsing
# --------------------------------------------------------------------------- #


def build_scene_understanding_prompt(
    bundle: SceneEvidenceBundle,
    instruction: str,
) -> tuple[str, dict]:
    """Build one strict line-block prompt and its provenance."""

    if not isinstance(bundle, SceneEvidenceBundle):
        raise TypeError("bundle must be a SceneEvidenceBundle")
    _nonblank(instruction, "instruction")
    context = {
        "scene": {
            "scene_id": bundle.scene_id,
            "map_name": bundle.map_name,
            "snapshot_id": bundle.snapshot_id,
            "snapshot_frame": bundle.snapshot_frame,
            "snapshot_frame_end": bundle.snapshot_frame_end,
            "snapshot_status": bundle.snapshot_status,
            "images": [
                {
                    "image_id": image.image_id,
                    "role": image.role,
                    "frame_id": image.frame_id,
                    "sim_frame": image.sim_frame,
                }
                for image in bundle.images
            ],
        },
        "ego": _jsonable(bundle.ego),
        "scene_geometry": _jsonable(bundle.scene_geometry),
        "target": _jsonable(bundle.target),
        "obstacles": _jsonable(bundle.obstacles),
        "occupancy": _jsonable(bundle.occupancy),
        "limitations": list(bundle.limitations),
    }
    context_json = json.dumps(context, ensure_ascii=False, separators=(",", ":"))
    prompt = (
        "你是自动驾驶泊车场景理解模块。你只能依据给出的真实 CARLA 图像、用户指令和"
        "证据上下文输出；不得猜测看不到的内容，不得把 UNKNOWN 当作 CLEAR/VACANT，"
        "不得生成运动命令。不要输出思考过程。\n"
        "\n规则：\n"
        "1. EgoGrounding 必须与证据中的 Ego 状态一致；Ego 不可用时写 UNAVAILABLE。\n"
        "2. 目标车位只可在用户指令明确给出且与证据 target 一致时写对应编号；"
        "证据不一致时写 UNKNOWN，并在 Conflicts 说明。\n"
        "3. Occupancy 只能写证据支持的 UNKNOWN/OCCUPIED/CLEAR_AT_TESTED_QUERY/"
        "CONFLICT；证据为 UNKNOWN 时不得写 CLEAR_AT_TESTED_QUERY。\n"
        "4. Requirements 字段只能放能力词 APPROACH;ALIGNMENT;ENTRY;POSE_REFINEMENT;"
        "REOBSERVATION;RECOVERY；不得把 START_TASK/REQUEST_OBSERVATION/SAFE_STOP "
        "写入 Requirements（它们只属于 ParkingTask）；无需任何项时写 NONE。\n"
        "5. ParkingTask 只有在证据足够开始规划时写 START_TASK；证据不足写 "
        "REQUEST_OBSERVATION；证据冲突或危险写 SAFE_STOP。\n"
        "6. 即使 Ego 不可用或 ParkingTask=REQUEST_OBSERVATION，也必须在 "
        "Requirements 中列出完成该泊车任务所需的能力序列（例如完整泊车至少包含 "
        "APPROACH;ALIGNMENT;ENTRY;POSE_REFINEMENT）。Requirements 表示任务能力需求，"
        "不代表当前可执行；不要把能力需求写成 NONE 仅仅因为 Ego 证据缺失。\n"
        "7. 必须严格按下列字段逐行输出，每行只写一个字段，不要输出其他内容：\n"
        "SceneSummary: 一句话\n"
        "EgoGrounding: AVAILABLE|UNAVAILABLE|UNKNOWN\n"
        "TargetBayId: 证据 target.bay_id|NONE|UNKNOWN\n"
        "TargetGrounding: GROUNDED|AMBIGUOUS|NOT_GROUNDED|UNKNOWN|CONFLICT\n"
        "Occupancy: UNKNOWN|OCCUPIED|CLEAR_AT_TESTED_QUERY|CONFLICT\n"
        "NavigableSpace: CLEAR|LIMITED|BLOCKED|UNKNOWN\n"
        "ParkingTask: START_TASK|REQUEST_OBSERVATION|SAFE_STOP\n"
        "Requirements: 分号分隔的允许词|NONE\n"
        "Confidence: 0.0-1.0\n"
        "Uncertainties: 分号分隔|NONE\n"
        "MissingEvidence: 分号分隔|NONE\n"
        "Conflicts: NONE|分号分隔\n"
        "Replan: 一句话|NONE\n"
        f"\n用户指令：{instruction}\n"
        f"\n证据上下文（JSON）：{context_json}\n"
    )
    metadata = {
        "prompt_chars": len(prompt),
        "prompt_sha256": hashlib.sha256(prompt.encode("utf-8")).hexdigest(),
        "context_sha256": hashlib.sha256(
            context_json.encode("utf-8")
        ).hexdigest(),
        "image_count": len(bundle.images),
        "ego_status": bundle.ego_status,
        "target_bay_id": bundle.target_bay_id,
        "occupancy_status": bundle.occupancy.get("status"),
    }
    return prompt, metadata


def _parse_value_map(text: str) -> dict[str, str]:
    if type(text) is not str or not text.strip():
        raise SceneUnderstandingError("model output is blank")
    values: dict[str, str] = {}
    for line_number, raw_line in enumerate(text.splitlines(), start=1):
        line = raw_line.strip()
        if not line:
            continue
        if ":" not in line:
            raise SceneUnderstandingError(
                f"unexpected non-field line {line_number}: {line[:80]!r}"
            )
        key, value = line.split(":", 1)
        key = key.strip()
        value = value.strip()
        if key not in _LINE_KEYS:
            raise SceneUnderstandingError(
                f"unknown field {key!r} on line {line_number}"
            )
        if key in values:
            raise SceneUnderstandingError(f"duplicate field {key!r}")
        values[key] = value
    missing = [key for key in _LINE_KEYS if key not in values]
    if missing:
        raise SceneUnderstandingError(
            "missing required field(s): " + ", ".join(missing)
        )
    return values


def _normalized_bay_id(
    value: str,
    *,
    allow_none: bool = True,
    registered_bay_ids: Optional[Sequence[str]] = None,
) -> str:
    text = value.strip().lower()
    if allow_none and text in ("none", "unknown"):
        return text.upper()
    if text.startswith("b") and text[1:].isdigit():
        text = "bay" + text[1:].zfill(2)
    if text.isdigit():
        text = "bay" + text.zfill(2)
    registered = (
        {entity.bay_id for entity in BAY_ENTITIES}
        if registered_bay_ids is None
        else {str(item) for item in registered_bay_ids}
    )
    if text not in registered:
        raise SceneUnderstandingError(
            f"TargetBayId {value!r} is not a registered bay"
        )
    return text


def parse_scene_understanding(
    raw_text: str,
    *,
    prompt_metadata: Optional[Mapping[str, Any]] = None,
    model_metadata: Optional[Mapping[str, Any]] = None,
    registered_bay_ids: Optional[Sequence[str]] = None,
) -> "TaichuSceneUnderstanding":
    """Parse one model answer. Missing/malformed/unknown values raise.

    ``registered_bay_ids`` defaults to the production bay entities. A
    scene-adaptive caller may pass the measured target ids it actually bound;
    the strict parser still rejects every id outside that set.
    """

    values = _parse_value_map(raw_text)
    ego = values["EgoGrounding"].strip().upper()
    if ego not in _EGO_STATES:
        raise SceneUnderstandingError(f"unknown EgoGrounding {ego!r}")
    target = values["TargetGrounding"].strip().upper()
    if target not in _TARGET_STATES:
        raise SceneUnderstandingError(f"unknown TargetGrounding {target!r}")
    occupancy = values["Occupancy"].strip().upper()
    if occupancy not in _OCCUPANCY_STATES:
        raise SceneUnderstandingError(f"unknown Occupancy {occupancy!r}")
    navigable = values["NavigableSpace"].strip().upper()
    if navigable not in _NAVIGABLE_STATES:
        raise SceneUnderstandingError(f"unknown NavigableSpace {navigable!r}")
    task = values["ParkingTask"].strip().upper()
    if task not in _PARKING_STATES:
        raise SceneUnderstandingError(f"unknown ParkingTask {task!r}")
    requirements = tuple(
        item.upper() for item in _split_items(values["Requirements"])
    )
    unknown = [item for item in requirements if item not in _CAPABILITIES_IN_ORDER]
    if unknown:
        raise SceneUnderstandingError(
            f"unknown requirement capability/capabilities {unknown!r}"
        )
    try:
        confidence = float(values["Confidence"])
    except ValueError:
        raise SceneUnderstandingError(
            f"Confidence {values['Confidence']!r} is not a number"
        ) from None
    if not math.isfinite(confidence) or not 0.0 <= confidence <= 1.0:
        raise SceneUnderstandingError("Confidence must be within [0, 1]")
    replan = values["Replan"].strip()
    if replan.upper() == "NONE":
        replan = ""
    return TaichuSceneUnderstanding(
        scene_summary=values["SceneSummary"],
        ego_grounding=ego,
        target_bay_id=_normalized_bay_id(
            values["TargetBayId"], registered_bay_ids=registered_bay_ids
        ),
        target_grounding=target,
        occupancy=occupancy,
        navigable_space=navigable,
        parking_task=task,
        requirements=requirements,
        confidence=confidence,
        uncertainties=_split_items(values["Uncertainties"]),
        missing_evidence=_split_items(values["MissingEvidence"]),
        conflicts=_split_items(values["Conflicts"]),
        replan=replan,
        raw_output=raw_text,
        prompt_metadata=dict(prompt_metadata or {}),
        model_metadata=dict(model_metadata or {}),
    )


# --------------------------------------------------------------------------- #
# Typed model result and deterministic multi-view fusion
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class TaichuSceneUnderstanding:
    """One validated, model-derived scene understanding. Never authority."""

    scene_summary: str
    ego_grounding: str
    target_bay_id: str
    target_grounding: str
    occupancy: str
    navigable_space: str
    parking_task: str
    requirements: tuple[str, ...]
    confidence: float
    uncertainties: tuple[str, ...]
    missing_evidence: tuple[str, ...]
    conflicts: tuple[str, ...]
    replan: str
    raw_output: str
    prompt_metadata: Mapping[str, Any] = field(default_factory=dict)
    model_metadata: Mapping[str, Any] = field(default_factory=dict)
    view_outputs: tuple[Mapping[str, Any], ...] = ()

    def __post_init__(self) -> None:
        _nonblank(self.scene_summary, "scene_summary")
        if self.ego_grounding not in _EGO_STATES:
            raise ValueError("invalid ego_grounding")
        if self.target_grounding not in _TARGET_STATES:
            raise ValueError("invalid target_grounding")
        if self.occupancy not in _OCCUPANCY_STATES:
            raise ValueError("invalid occupancy")
        if self.navigable_space not in _NAVIGABLE_STATES:
            raise ValueError("invalid navigable_space")
        if self.parking_task not in _PARKING_STATES:
            raise ValueError("invalid parking_task")
        if any(item not in _CAPABILITIES_IN_ORDER for item in self.requirements):
            raise ValueError("invalid requirement capability")
        _finite(self.confidence, "confidence")
        if not 0.0 <= float(self.confidence) <= 1.0:
            raise ValueError("confidence must be within [0, 1]")

    @property
    def safe_stop(self) -> bool:
        return self.parking_task == PARKING_SAFE_STOP

    def to_metadata(self) -> dict:
        return {
            "schema": SCENE_UNDERSTANDING_SCHEMA,
            "scene_summary": self.scene_summary,
            "ego_grounding": self.ego_grounding,
            "target_bay_id": self.target_bay_id,
            "target_grounding": self.target_grounding,
            "occupancy": self.occupancy,
            "navigable_space": self.navigable_space,
            "parking_task": self.parking_task,
            "requirements": list(self.requirements),
            "confidence": round(float(self.confidence), 6),
            "uncertainties": list(self.uncertainties),
            "missing_evidence": list(self.missing_evidence),
            "conflicts": list(self.conflicts),
            "replan": self.replan,
            "raw_output": self.raw_output,
            "prompt_metadata": _jsonable(self.prompt_metadata),
            "model_metadata": _jsonable(self.model_metadata),
            "view_outputs": _jsonable(self.view_outputs),
            "semantic_note": (
                "model understanding only; not geometry, reachability, "
                "execution readiness or parking completion"
            ),
        }

    def save(self, path: str | Path) -> Path:
        destination = Path(path)
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_text(
            json.dumps(self.to_metadata(), indent=1, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        return destination


def _generate_view(backend: Any, image_path: str, prompt: str) -> tuple[str, dict]:
    try:
        return backend.generate_image_with_metadata(image_path, prompt)
    except AttributeError:
        text = backend.generate_image(image_path, prompt)
        return text, {"metadata": "unavailable"}


def _fuse_outputs(
    outputs: Sequence[tuple[ImageEvidence, TaichuSceneUnderstanding, dict]],
    *,
    bundle: SceneEvidenceBundle,
) -> TaichuSceneUnderstanding:
    if not outputs:
        raise SceneUnderstandingError("no model view produced an answer")
    target_ids = {item.target_bay_id for _, item, _ in outputs}
    target_grounding = TARGET_GROUNDED
    conflicts: list[str] = []
    if len(target_ids) > 1:
        target_grounding = TARGET_CONFLICT
        conflicts.append("MODEL_TARGET_DISAGREEMENT:" + ";".join(sorted(target_ids)))
    elif next(iter(target_ids)) in ("NONE", "UNKNOWN"):
        target_grounding = TARGET_UNKNOWN if target_ids == {"UNKNOWN"} else TARGET_NOT_GROUNDED
    elif any(item.target_grounding != TARGET_GROUNDED for _, item, _ in outputs):
        target_grounding = TARGET_AMBIGUOUS if all(
            item.target_grounding != TARGET_CONFLICT for _, item, _ in outputs
        ) else TARGET_CONFLICT

    ego_claim = {item.ego_grounding for _, item, _ in outputs}
    if EGO_AVAILABLE in ego_claim and bundle.ego_status != EGO_AVAILABLE:
        conflicts.append("MODEL_EGO_AVAILABLE_BUT_BUNDLE_UNAVAILABLE")
    ego_grounding = bundle.ego_status
    if ego_claim == {EGO_UNKNOWN} and ego_grounding == EGO_UNAVAILABLE:
        ego_grounding = EGO_UNKNOWN

    model_occupancy = {item.occupancy for _, item, _ in outputs}
    bundle_occupancy = str(bundle.occupancy.get("status") or OCCUPANCY_UNKNOWN)
    if OCCUPANCY_OCCUPIED in model_occupancy:
        occupancy = OCCUPANCY_OCCUPIED
    elif OCCUPANCY_CONFLICT in model_occupancy:
        occupancy = OCCUPANCY_CONFLICT
    elif OCCUPANCY_CLEAR_AT_TESTED_QUERY in model_occupancy:
        if bundle_occupancy not in (OCCUPANCY_CLEAR_AT_TESTED_QUERY,
                                    OCCUPANCY_OCCUPIED):
            occupancy = OCCUPANCY_UNKNOWN
            conflicts.append("MODEL_CLEAR_NOT_SUPPORTED_BY_BUNDLE_OCCUPANCY")
        else:
            occupancy = OCCUPANCY_CLEAR_AT_TESTED_QUERY
    else:
        occupancy = OCCUPANCY_UNKNOWN
    if bundle_occupancy == OCCUPANCY_UNKNOWN and occupancy == OCCUPANCY_CLEAR_AT_TESTED_QUERY:
        occupancy = OCCUPANCY_UNKNOWN
        conflicts.append("CLEAR_DOWNGRADED_TO_UNKNOWN")

    requirement_sets = {item.requirements for _, item, _ in outputs}
    requirements = tuple(
        dict.fromkeys(
            capability
            for _, item, _ in outputs
            for capability in item.requirements
        )
    )
    if len(requirement_sets) > 1:
        conflicts.append("MODEL_REQUIREMENT_DISAGREEMENT")

    task_order = {
        PARKING_SAFE_STOP: 0,
        PARKING_REQUEST_OBSERVATION: 1,
        PARKING_START_TASK: 2,
    }
    parking_task = min(
        (item.parking_task for _, item, _ in outputs),
        key=lambda value: task_order[value],
    )
    navigable_order = {
        NAVIGABLE_BLOCKED: 0,
        NAVIGABLE_LIMITED: 1,
        NAVIGABLE_UNKNOWN: 2,
        NAVIGABLE_CLEAR: 3,
    }
    navigable = min(
        (item.navigable_space for _, item, _ in outputs),
        key=lambda value: navigable_order[value],
    )
    base = outputs[0][1]
    uncertainties = tuple(
        dict.fromkeys(
            value for _, item, _ in outputs for value in item.uncertainties
        )
    )
    missing = tuple(
        dict.fromkeys(
            value for _, item, _ in outputs for value in item.missing_evidence
        )
    )
    model_conflicts = tuple(
        dict.fromkeys(
            value
            for _, item, _ in outputs
            for value in item.conflicts
            if str(value).upper() != "NONE"
        )
    )
    all_conflicts = tuple(dict.fromkeys((*model_conflicts, *conflicts)))
    if all_conflicts and target_grounding == TARGET_GROUNDED:
        target_grounding = TARGET_AMBIGUOUS
    replan = next(
        (item.replan for _, item, _ in outputs if item.replan),
        "",
    )
    return TaichuSceneUnderstanding(
        scene_summary=base.scene_summary,
        ego_grounding=ego_grounding,
        target_bay_id=(
            next(iter(target_ids)) if len(target_ids) == 1 else "UNKNOWN"
        ),
        target_grounding=target_grounding,
        occupancy=occupancy,
        navigable_space=navigable,
        parking_task=parking_task,
        requirements=requirements,
        confidence=min(float(item.confidence) for _, item, _ in outputs),
        uncertainties=uncertainties,
        missing_evidence=missing,
        conflicts=all_conflicts,
        replan=replan,
        raw_output="\n---VIEW---\n".join(item.raw_output for _, item, _ in outputs),
        prompt_metadata=dict(base.prompt_metadata),
        model_metadata={
            "view_count": len(outputs),
            "views": [
                {
                    "image_id": image.image_id,
                    "image_sha256": image.sha256,
                    "model": _jsonable(metadata),
                }
                for image, _, metadata in outputs
            ],
        },
        view_outputs=tuple(
            {
                "image_id": image.image_id,
                "raw_output": item.raw_output,
                "model_metadata": _jsonable(metadata),
            }
            for image, item, metadata in outputs
        ),
    )


def run_scene_understanding(
    backend: Any,
    bundle: SceneEvidenceBundle,
    instruction: str,
    *,
    max_images: int = 2,
    registered_bay_ids: Optional[Sequence[str]] = None,
) -> TaichuSceneUnderstanding:
    """Call the real server for each bundle image and fuse deterministically.

    Any malformed view fails the whole call: a bad answer is never silently
    dropped in favour of a better-looking one.
    """

    if not isinstance(bundle, SceneEvidenceBundle):
        raise TypeError("bundle must be a SceneEvidenceBundle")
    prompt, prompt_metadata = build_scene_understanding_prompt(bundle, instruction)
    images = bundle.images[: int(max_images)]
    if not images:
        raise SceneUnderstandingError("bundle has no image to send")
    outputs: list[tuple[ImageEvidence, TaichuSceneUnderstanding, dict]] = []
    failures: list[dict] = []
    for image in images:
        text = ""
        metadata: dict = {}
        try:
            text, metadata = _generate_view(backend, image.path, prompt)
            parsed = parse_scene_understanding(
                text,
                prompt_metadata=prompt_metadata,
                model_metadata=metadata,
                registered_bay_ids=registered_bay_ids,
            )
            outputs.append((image, parsed, metadata))
        except Exception as error:  # noqa: BLE001 - model boundary, fail closed
            failures.append(
                {
                    "image_id": image.image_id,
                    "image_path": image.path,
                    "error": f"{type(error).__name__}: {error}",
                    "model_metadata": _jsonable(metadata),
                    "raw_output": text[:8000],
                }
            )
    if failures:
        raise SceneUnderstandingError(
            "one or more model views were not acceptable: "
            + json.dumps(failures, ensure_ascii=False)
        )
    return _fuse_outputs(outputs, bundle=bundle)


# --------------------------------------------------------------------------- #
# Production integration
# --------------------------------------------------------------------------- #


def explicit_target_bay_from_instruction(
    instruction: str,
    *,
    registered_bay_ids: Optional[Sequence[str]] = None,
) -> Optional[str]:
    """Return one registered bay explicitly named by the instruction."""

    _nonblank(instruction, "instruction")
    registered = (
        {entity.bay_id for entity in BAY_ENTITIES}
        if registered_bay_ids is None
        else {str(item) for item in registered_bay_ids}
    )
    # An explicitly named registered id is more specific than a numeric
    # colloquial alias. "east11（…11 号…）" must bind east11, not bay11.
    explicit = {
        bay_id
        for bay_id in registered
        if re.search(
            rf"(?<![A-Za-z0-9_]){re.escape(bay_id)}(?![A-Za-z0-9_])",
            instruction,
            flags=re.IGNORECASE,
        )
    }
    if len(explicit) > 1:
        raise SceneUnderstandingError(
            "instruction names more than one registered bay: "
            + sorted(explicit).__repr__()
        )
    if explicit:
        return next(iter(explicit))
    found: set[str] = set()
    for match in _BAY_TOKEN_RE.finditer(instruction):
        candidate = "bay" + match.group(1).zfill(2)
        if candidate in registered:
            found.add(candidate)
    for match in _BAY_CN_RE.finditer(instruction):
        candidate = "bay" + match.group(1).zfill(2)
        if candidate in registered:
            found.add(candidate)
    if len(found) > 1:
        raise SceneUnderstandingError(
            "instruction names more than one registered bay: " + sorted(found).__repr__()
        )
    return next(iter(found), None)


@dataclass(frozen=True)
class TaichuPlannerAdvisor:
    """Existing composer advisor populated only by validated Taichu output."""

    understanding: TaichuSceneUnderstanding

    def suggest(self, request: Any, registry: SkillRegistry) -> Optional[Mapping[str, Any]]:
        if self.understanding.safe_stop:
            return None
        if self.understanding.target_grounding in (TARGET_CONFLICT, TARGET_NOT_GROUNDED):
            return None
        sequence: list[str] = []
        for capability in self.understanding.requirements:
            skill_id = _SKILL_FOR_CAPABILITY.get(capability)
            if skill_id and registry.try_get(skill_id) is not None:
                sequence.append(skill_id)
        if not sequence:
            return None
        return {
            "schema": "vln.skill.plan_advice.v1",
            "skill_sequence": sequence,
            "parameters": {},
            "source": "zdaichu_scene_understanding",
            "confidence": round(float(self.understanding.confidence), 6),
            "requirements": list(self.understanding.requirements),
            "scene_summary": self.understanding.scene_summary,
        }


def _requirement_blocker(
    *,
    bundle: SceneEvidenceBundle,
    understanding: TaichuSceneUnderstanding,
    approach_status: str,
    contract_status: Optional[str],
    contract_executable: bool,
) -> tuple[Optional[str], tuple[str, ...]]:
    if understanding.target_grounding == TARGET_CONFLICT:
        return RequirementBlockingState.EVIDENCE_CONFLICT, ("TARGET_EVIDENCE_CONFLICT",)
    if understanding.parking_task == PARKING_SAFE_STOP:
        return RequirementBlockingState.SAFE_STOP, ("MODEL_SAFE_STOP",)
    if bundle.ego_status != EGO_AVAILABLE:
        return RequirementBlockingState.UNKNOWN, (
            "EGO_UNAVAILABLE",
            "LIVE_EGO_POSE_NOT_ACQUIRED",
        )
    if approach_status != ApproachPlanStatus.SELECTED:
        return RequirementBlockingState.INFEASIBLE, (
            "NO_FEASIBLE_APPROACH_ENDPOINT",
        )
    if contract_status is None:
        return RequirementBlockingState.BLOCKED, ("NO_REGISTERED_SKILL",)
    if not contract_executable:
        return RequirementBlockingState.BLOCKED, (
            f"SKILL_STATUS_{contract_status}",
        )
    return RequirementBlockingState.BLOCKED, (
        "NO_PRODUCTION_KERNEL_SESSION",
    )


def build_scene_skill_requirements(
    bundle: SceneEvidenceBundle,
    understanding: TaichuSceneUnderstanding,
    *,
    task_id: str,
    target_identity: Mapping[str, str],
    approach_plan: Any,
    registry: SkillRegistry,
    source_plan_status: str,
    source_plan_digest: str,
) -> RequirementExtraction:
    """Map validated Taichu requirements into the production vocabulary."""

    _nonblank(task_id, "task_id")
    if not isinstance(registry, SkillRegistry):
        raise TypeError("registry must be a SkillRegistry")
    proposed = set(understanding.requirements)
    requirements: list[SkillRequirement] = []
    for capability in _CAPABILITIES_IN_ORDER:
        skill_id = _SKILL_FOR_CAPABILITY.get(capability)
        contract = None if skill_id is None else registry.try_get(skill_id)
        contract_status = None if contract is None else str(contract.status)
        contract_executable = bool(
            contract is not None and contract.status in SkillStatus.EXECUTABLE
        )
        if capability not in proposed:
            status = RequirementStatus.NOT_REQUIRED
            blocker = None
            reasons: tuple[str, ...] = ()
        else:
            blocker, reasons = _requirement_blocker(
                bundle=bundle,
                understanding=understanding,
                approach_status=approach_plan.status,
                contract_status=contract_status,
                contract_executable=contract_executable,
            )
            status = (
                RequirementStatus.REQUIRED_BLOCKED
                if blocker is not None
                else RequirementStatus.REQUIRED_EXECUTABLE
            )
        requirements.append(
            SkillRequirement(
                requirement_id=f"cap17:{task_id}:{capability.lower()}",
                capability=capability,
                stage=_REQUIREMENT_STAGE[capability],
                status=status,
                source_planner_candidate_id=(
                    None
                    if getattr(approach_plan, "selected", None) is None
                    else approach_plan.selected.endpoint.endpoint_id
                ),
                target_identity=dict(target_identity),
                skill_id=None if skill_id is None else skill_id,
                skill_version=None if contract is None else contract.version,
                candidate_skill_ids=() if skill_id is None else (skill_id,),
                required_input=(),
                expected_output=(),
                preconditions=(),
                postconditions=(),
                geometric_constraints={
                    "approach_plan_status": approach_plan.status,
                    "approach_candidate_count": len(approach_plan.evaluations),
                    "approach_feasible_count": sum(
                        1 for item in approach_plan.evaluations if item.ok
                    ),
                },
                occupancy_evidence_requirements={
                    "status": bundle.occupancy.get("status"),
                    "grid_available": bool(
                        bundle.occupancy.get("grid_available", False)
                    ),
                },
                execution_constraints={
                    "target_grounding": understanding.target_grounding,
                    "ego_status": bundle.ego_status,
                    "kernel_session": "ABSENT_BY_DESIGN",
                },
                dependencies=(),
                evidence_provenance={
                    "bundle_schema": SCENE_EVIDENCE_SCHEMA,
                    "snapshot_id": bundle.snapshot_id,
                    "image_sha256": [image.sha256 for image in bundle.images],
                    "model_raw_sha256": hashlib.sha256(
                        understanding.raw_output.encode("utf-8")
                    ).hexdigest(),
                },
                blocking_state=blocker,
                unresolved_reasons=reasons,
            )
        )

    ids = {
        item.capability: item.requirement_id for item in requirements
    }
    edges: list[tuple[str, str]] = []
    if (
        CAPABILITY_APPROACH in proposed
        and CAPABILITY_ALIGNMENT in proposed
        and CAPABILITY_ENTRY in proposed
        and CAPABILITY_POSE_REFINEMENT in proposed
    ):
        edges.extend(
            [
                (ids[CAPABILITY_APPROACH], ids[CAPABILITY_ALIGNMENT]),
                (ids[CAPABILITY_APPROACH], ids[CAPABILITY_ENTRY]),
                (ids[CAPABILITY_ALIGNMENT], ids[CAPABILITY_ENTRY]),
                (ids[CAPABILITY_ENTRY], ids[CAPABILITY_POSE_REFINEMENT]),
            ]
        )
    elif CAPABILITY_APPROACH in proposed and CAPABILITY_ENTRY in proposed:
        edges.append((ids[CAPABILITY_APPROACH], ids[CAPABILITY_ENTRY]))

    if understanding.target_grounding == TARGET_CONFLICT:
        overall = RequirementExtractionStatus.BLOCKED
    elif understanding.parking_task == PARKING_SAFE_STOP:
        overall = RequirementExtractionStatus.BLOCKED
    elif approach_plan.status != ApproachPlanStatus.SELECTED:
        overall = RequirementExtractionStatus.INFEASIBLE
    elif bundle.ego_status != EGO_AVAILABLE:
        overall = RequirementExtractionStatus.EVIDENCE_PENDING
    elif any(
        item.status == RequirementStatus.REQUIRED_EXECUTABLE
        for item in requirements
    ):
        overall = RequirementExtractionStatus.READY
    else:
        overall = RequirementExtractionStatus.EVIDENCE_PENDING
    return RequirementExtraction(
        status=overall,
        task_id=task_id,
        scene_id=bundle.scene_id,
        target_identity=dict(target_identity),
        requirements=tuple(requirements),
        dependencies=tuple(edges),
        source_plan_status=source_plan_status,
        source_plan_digest=source_plan_digest,
        unresolved_reasons=tuple(
            dict.fromkeys(
                reason
                for item in requirements
                for reason in item.unresolved_reasons
            )
        ),
        evidence={
            "data_class": "REAL_CARLA_TAICHU_PLANNING_ONLY",
            "bundle": bundle.to_metadata(),
            "understanding": understanding.to_metadata(),
        },
    )


def _entry_reachability_evidence(profile: Any, approach_plan: Any) -> dict:
    selected = getattr(approach_plan, "selected", None)
    pose = None if selected is None else selected.entry_start_pose
    if pose is None:
        return {
            "status": "UNAVAILABLE",
            "reason": "the selected approach endpoint has no predicted Entry start pose",
            "entry_clearance": {
                "status": "UNKNOWN",
                "reason": "no occupancy grid was captured",
            },
        }
    try:
        route, audit = profile.entry_route(
            task_id="cap17:entry-reachability",
            actual_pose=tuple(float(value) for value in pose),
            obstacle_points=(),
            tolerances=EntryTolerances(),
            budget=EntryBudget(),
        )
        reachability = evaluate_entry_reachability(route)
        return {
            "status": "EVALUATED",
            "entry_start_pose": {
                "x": round(float(pose[0]), 4),
                "y": round(float(pose[1]), 4),
                "yaw_rad": round(float(pose[2]), 6),
            },
            "route_audit_ok": audit.get("ok"),
            "route_audit_reasons": list(audit.get("reasons") or ()),
            "route_length_m": audit.get("route_length_m"),
            "overall_reachability": reachability.overall_reachability,
            "execution_ready": reachability.execution_ready,
            "required_steer_deg": reachability.required_steer_deg,
            "required_command": reachability.required_command,
            "support_envelope_deg": reachability.support_envelope_deg,
            "reasons": list(reachability.reasons),
            "entry_clearance": {
                "status": "UNKNOWN",
                "reason": "no occupancy grid was captured; clearance is not claimed",
            },
        }
    except Exception as error:  # noqa: BLE001 - evidence failure is explicit
        return {
            "status": "UNAVAILABLE",
            "error": f"{type(error).__name__}: {error}",
            "entry_clearance": {
                "status": "UNKNOWN",
                "reason": "Entry reachability evidence was unavailable",
            },
        }


@dataclass(frozen=True)
class SceneIntegrationResult:
    """End-to-end planning-only result. No execution authority."""

    status: str
    reasons: tuple[str, ...]
    bundle: SceneEvidenceBundle
    understanding: TaichuSceneUnderstanding
    target_identity: Mapping[str, str]
    approach_plan: Any
    entry_reachability: Mapping[str, Any]
    requirement_extraction: RequirementExtraction
    requirement_composition: Any
    scene_graph_result: Any
    graph_validation: Any
    advisor_applied: bool

    def to_metadata(self) -> dict:
        composition = None
        if self.scene_graph_result is not None:
            composition = {
                "status": self.scene_graph_result.composition.status,
                "selected_skills": dict(
                    self.scene_graph_result.composition.selected_skills
                ),
                "rationale": list(self.scene_graph_result.composition.rationale),
                "unmet_preconditions": list(
                    self.scene_graph_result.composition.unmet_preconditions
                ),
                "evidence_gaps": list(
                    self.scene_graph_result.composition.evidence_gaps
                ),
                "unresolved_constraints": list(
                    self.scene_graph_result.composition.unresolved_constraints
                ),
                "rejected_advice": list(
                    self.scene_graph_result.composition.rejected_advice
                ),
                "graph_nodes": (
                    None
                    if self.scene_graph_result.composition.graph is None
                    else [
                        node.node_id
                        for node in self.scene_graph_result.composition.graph.nodes
                    ]
                ),
            }
        return {
            "schema": SCENE_INTEGRATION_SCHEMA,
            "status": self.status,
            "reasons": list(self.reasons),
            "target_identity": dict(self.target_identity),
            "approach_plan": self.approach_plan.to_metadata(),
            "entry_reachability": _jsonable(self.entry_reachability),
            "requirement_extraction": self.requirement_extraction.to_metadata(),
            "requirement_composition": {
                "status": self.requirement_composition.status,
                "unresolved_requirements": list(
                    self.requirement_composition.unresolved_requirements
                ),
                "graph": self.requirement_composition.graph is not None,
            },
            "scene_graph_composition": composition,
            "graph_validation": (
                None
                if self.graph_validation is None
                else self.graph_validation.to_dict()
            ),
            "advisor_applied": self.advisor_applied,
            "semantic_note": (
                "planning/validation only; no Kernel session, permit, motion, "
                "execution readiness or parking completion is claimed"
            ),
        }


def integrate_scene_understanding(
    bundle: SceneEvidenceBundle,
    understanding: TaichuSceneUnderstanding,
    *,
    instruction: str,
    task_id: str,
    registry: Optional[SkillRegistry] = None,
    descriptor: Any = None,
) -> SceneIntegrationResult:
    """Feed validated Taichu output into the existing production planning path.

    ``descriptor`` optionally supplies an evidence-updated runtime descriptor
    instance (same measured geometry, live occupancy provenance). The default
    ``None`` keeps the registered descriptor path unchanged.
    """

    if not isinstance(bundle, SceneEvidenceBundle):
        raise TypeError("bundle must be a SceneEvidenceBundle")
    if not isinstance(understanding, TaichuSceneUnderstanding):
        raise TypeError("understanding must be a TaichuSceneUnderstanding")
    _nonblank(instruction, "instruction")
    _nonblank(task_id, "task_id")
    registry = registry or build_production_registry()

    reasons: list[str] = []
    instruction_bay = explicit_target_bay_from_instruction(instruction)
    model_bay = (
        None
        if understanding.target_bay_id in ("NONE", "UNKNOWN")
        else understanding.target_bay_id
    )
    target_conflict = False
    if instruction_bay is None and model_bay is not None:
        reasons.append("MODEL_TARGET_NOT_EXPLICIT_IN_INSTRUCTION")
        target_conflict = True
    elif instruction_bay is not None and model_bay is not None and (
        instruction_bay != model_bay
    ):
        reasons.append(
            f"TARGET_INSTRUCTION_MODEL_MISMATCH:{instruction_bay}!={model_bay}"
        )
        target_conflict = True
    elif understanding.target_grounding == TARGET_CONFLICT:
        target_conflict = True
        reasons.append("MODEL_REPORTED_TARGET_CONFLICT")
    elif understanding.parking_task == PARKING_SAFE_STOP:
        target_conflict = False
        reasons.append("MODEL_SAFE_STOP")

    target_bay_id = instruction_bay
    target_identity: dict[str, str] = {}
    target = None
    approach_plan = None
    entry_reachability: Mapping[str, Any] = {
        "status": "UNAVAILABLE",
        "reason": "no instruction-grounded target was bound",
        "entry_clearance": {
            "status": "UNKNOWN",
            "reason": "no occupancy grid was captured",
        },
    }
    extraction = None
    requirement_composition = None
    scene_graph_result = None
    validation = None
    advisor_applied = False

    if target_bay_id is not None and not target_conflict and not understanding.safe_stop:
        entity = bay_entity(target_bay_id)
        target_identity = {
            "bay_id": entity.bay_id,
            "slot_node_id": entity.slot_node_id,
            "approach_node_id": (
                require_target_profile(entity.bay_id, entity.slot_node_id).approach_node_id
            ),
            "identity_source": "explicit_instruction+registered_BayEntity",
        }
        profile = require_target_profile(entity.bay_id, entity.slot_node_id)
        if descriptor is None:
            descriptor = require_target_descriptor(entity.bay_id)
        elif str(getattr(descriptor, "bay_id", "")) != entity.bay_id:
            raise SceneUnderstandingError(
                "runtime descriptor does not match the bound target"
            )
        target = profile.alignment_target(
            task_id=task_id,
            obstacle_points=(),
        )
        approach_plan = plan_approach_endpoint(
            task_id=task_id,
            target=target,
        )
        entry_reachability = _entry_reachability_evidence(
            profile, approach_plan
        )
        if entry_reachability.get("execution_ready") is False:
            reasons.append(
                "ENTRY_NOT_EXECUTION_READY:"
                + str(entry_reachability.get("overall_reachability"))
            )
        verdict = approach_verdict_from_endpoint_plan(
            approach_plan,
            planner="vln.approach.endpoint_feasibility",
        )
        evidence = MeasuredTargetEvidence(
            target=target,
            obstacle_count=int(bundle.obstacles.get("static_count") or 0),
            unknown_cell_count=int(
                bundle.occupancy.get("unknown_cell_count") or 0
            ),
            occupancy_grid_available=bool(
                bundle.occupancy.get("grid_available", False)
            ),
            boundary_kind=BOUNDARY_PAINTED,
            boundary_unverified=not descriptor.boundary_verified,
            geometry_production_ready=descriptor.geometry_production_ready,
            boundary_semantics=tuple(
                getattr(descriptor, "boundary_semantics", ()) or ()
            ),
            source=(
                "vln.carla.target_profiles:"
                f"{entity.bay_id}/{entity.slot_node_id}"
            ),
        )
        advisor = TaichuPlannerAdvisor(understanding)
        base_planning = PlanningEvidence()
        scene_graph_result = plan_scene_skill_graph(
            f"cap17:{bundle.scene_id}",
            evidence,
            None,
            registry,
            task=ParkingTaskSpec(
                task_id=task_id,
                target_id=entity.bay_id,
                slot_node_id=entity.slot_node_id,
                instruction=instruction,
            ),
            constraints=TaskConstraints(),
            vehicle=VehicleSnapshot(stopped=True, speed_mps=0.0),
            planning=base_planning,
            target_identity_verified=True,
            advisor=advisor,
        )
        selected_approach = scene_graph_result.composition.selected_skills.get(
            "plan_approach"
        )
        advisor_applied = any(
            "planner advice selected" in str(item)
            for item in scene_graph_result.composition.rationale
        )
        if selected_approach == verdict.planner:
            scene_graph_result = plan_scene_skill_graph(
                f"cap17:{bundle.scene_id}",
                evidence,
                None,
                registry,
                task=ParkingTaskSpec(
                    task_id=task_id,
                    target_id=entity.bay_id,
                    slot_node_id=entity.slot_node_id,
                    instruction=instruction,
                ),
                constraints=TaskConstraints(),
                vehicle=VehicleSnapshot(stopped=True, speed_mps=0.0),
                planning=PlanningEvidence(approach=verdict),
                target_identity_verified=True,
                advisor=advisor,
            )
            advisor_applied = any(
                "planner advice selected" in str(item)
                for item in scene_graph_result.composition.rationale
            )
        else:
            reasons.append(
                "APPROACH_VERDICT_NOT_SELECTED_BY_SCENE_COMPOSER:"
                f"{verdict.planner}!={selected_approach}"
            )
        graph = scene_graph_result.composition.graph
        if graph is not None:
            validation = SkillGraphValidator(
                registry,
                context_types=scene_graph_result.composition.context_types,
                facts=scene_graph_result.composition.facts,
                planning=(
                    PlanningEvidence(approach=verdict)
                    if selected_approach == verdict.planner
                    else PlanningEvidence()
                ),
                require_executable=True,
            ).validate(graph)
        digest = hashlib.sha256(
            json.dumps(
                {
                    "bundle": bundle.to_metadata(),
                    "understanding": understanding.to_metadata(),
                    "approach_plan": approach_plan.to_metadata(),
                },
                sort_keys=True,
                ensure_ascii=False,
                default=str,
            ).encode("utf-8")
        ).hexdigest()
        extraction = build_scene_skill_requirements(
            bundle,
            understanding,
            task_id=task_id,
            target_identity=target_identity,
            approach_plan=approach_plan,
            registry=registry,
            source_plan_status=(
                f"approach:{approach_plan.status};"
                f"graph:{scene_graph_result.composition.status}"
            ),
            source_plan_digest=digest,
        )
        requirement_composition = compose_requirement_graph(
            extraction, registry, task_id=task_id
        )

    if extraction is None:
        # No acceptable target: produce a blocked requirement set without
        # inventing a target identity or a planner verdict.
        empty_plan = _blocked_approach_plan()
        extraction = build_scene_skill_requirements(
            bundle,
            understanding,
            task_id=task_id,
            target_identity={},
            approach_plan=empty_plan,
            registry=registry,
            source_plan_status="target_not_bound",
            source_plan_digest="",
        )
        requirement_composition = compose_requirement_graph(
            extraction, registry, task_id=task_id
        )

    if target_conflict:
        status = INTEGRATION_TARGET_CONFLICT
    elif understanding.safe_stop:
        status = INTEGRATION_SAFE_STOP
    elif target_identity == {}:
        status = INTEGRATION_TARGET_NOT_BOUND
    elif approach_plan is None or approach_plan.status != ApproachPlanStatus.SELECTED:
        status = INTEGRATION_CANDIDATES_INFEASIBLE
    elif scene_graph_result is None or scene_graph_result.composition.graph is None:
        status = INTEGRATION_GRAPH_NOT_COMPOSED
    elif validation is None or not validation.ok:
        status = INTEGRATION_EVIDENCE_PENDING
    else:
        status = INTEGRATION_INTEGRATED

    if validation is not None and not validation.ok:
        reasons.extend(validation.error_codes())

    return SceneIntegrationResult(
        status=status,
        reasons=tuple(dict.fromkeys(reasons)),
        bundle=bundle,
        understanding=understanding,
        target_identity=target_identity,
        approach_plan=approach_plan if approach_plan is not None else _blocked_approach_plan(),
        entry_reachability=entry_reachability,
        requirement_extraction=extraction,
        requirement_composition=requirement_composition,
        scene_graph_result=scene_graph_result,
        graph_validation=validation,
        advisor_applied=advisor_applied,
    )


def _blocked_approach_plan():
    from vln.carla.approach_feasibility import (
        ApproachEndpoint,
        ApproachEndpointPlan,
        EndpointEvaluation,
    )

    endpoint = ApproachEndpoint(
        endpoint_id="target_not_bound",
        x=0.0,
        y=0.0,
        yaw_rad=0.0,
        standoff_m=0.0,
        lateral_m=0.0,
        source="no instruction-grounded target",
    )
    evaluation = EndpointEvaluation(
        endpoint=endpoint,
        ok=False,
        reasons=("TARGET_NOT_BOUND",),
        alignment_status="NOT_EVALUATED",
        alignment_phase=None,
        alignment_prediction_source="target_not_bound",
        alignment_start={},
        entry_start_pose=None,
        entry_audit=None,
        metrics={},
    )
    return ApproachEndpointPlan(
        status=ApproachPlanStatus.NO_FEASIBLE_ENDPOINT,
        selected=None,
        evaluations=(evaluation,),
        reason="no instruction-grounded target was bound; planner not invoked",
    )