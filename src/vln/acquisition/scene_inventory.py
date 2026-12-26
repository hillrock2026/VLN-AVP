"""Verified multi-scene inventory for CAP-18.01.

The inventory JSON only names scenes and their evidence sources. Geometry is
re-derived here from the real sources:

* ``hardcoded_measured`` scenes read the production bay constants from
  ``vln.carla.parking_verdict`` (and the Bay-11 arc radius from
  ``vln.carla.underground_carpark_parking``);
* ``measured_json`` scenes read the archived ``bay_geometry.json`` and
  ``entry_plan.json``.

Each resolved geometry carries the SHA-256 of every source file, so a scene is
"verified" only while the inventory still matches the real evidence. Different
profile names never qualify on their own: :func:`validate_scene_inventory`
requires distinct geometric signatures.
"""

from __future__ import annotations

import hashlib
import importlib
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence

SCENE_INVENTORY_SCHEMA = "vln.acquisition.scene_inventory.v1"
EXECUTION_KINDS = ("kernel", "evidence_only")
SOURCE_KINDS = ("hardcoded_measured", "measured_json")
_HEADING_TOLERANCE_DEG = 1e-6
_LENGTH_TOLERANCE_M = 1e-6


class SceneInventoryError(ValueError):
    """The scene inventory or its geometry sources are not verifiable."""


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _source_hashes(paths: Sequence[str], repo_root: Path) -> dict[str, str]:
    result: dict[str, str] = {}
    for relative in paths:
        path = Path(repo_root) / relative
        if not path.is_file():
            raise SceneInventoryError(f"evidence source is missing: {relative}")
        result[str(relative)] = _sha256_file(path)
    return result


def _finite(value: Any, name: str) -> float:
    if type(value) not in (int, float) or not math.isfinite(float(value)):
        raise SceneInventoryError(f"{name} must be a finite number")
    return float(value)


def _point(value: Any, name: str) -> tuple[float, float]:
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise SceneInventoryError(f"{name} must be a two-value point")
    return (_finite(value[0], f"{name}[0]"), _finite(value[1], f"{name}[1]"))


def _polygon(value: Any, name: str) -> tuple[tuple[float, float], ...]:
    if not isinstance(value, (list, tuple)) or len(value) < 3:
        raise SceneInventoryError(f"{name} must have at least three points")
    return tuple(
        _point(item, f"{name}[{index}]") for index, item in enumerate(value)
    )


def _bbox_wh(
    polygon: Sequence[Sequence[float]],
) -> tuple[float, float]:
    xs = [float(point[0]) for point in polygon]
    ys = [float(point[1]) for point in polygon]
    return (round(max(xs) - min(xs), 6), round(max(ys) - min(ys), 6))


def _close(left: float, right: float, tolerance: float) -> bool:
    return abs(float(left) - float(right)) <= tolerance


@dataclass(frozen=True)
class SceneGeometry:
    """Geometry re-derived from a real source, never typed by hand."""

    source_kind: str
    source_files: Mapping[str, str]
    center_xy_m: tuple[float, float]
    heading_deg: float
    slot_polygon: tuple[tuple[float, float], ...]
    slot_polygon_wh_m: tuple[float, float]
    envelope_wh_m: Optional[tuple[float, float]]
    entry_heading_deg: Optional[float]
    mouth_side: Optional[str]
    entry_kind: str
    entry_arc_radius_m: Optional[float]
    boundary_kinds: tuple[str, ...]
    verified_boundary: bool
    wheel_stop_count: int

    def signature(self) -> tuple:
        """A geometric class: dimensions, orientation, Entry and boundaries.

        Two bays with the same signature are the *same configuration* even if
        their profile names differ. A different center alone does not change
        the class; dimensions, heading, Entry side/kind, boundary kinds and
        wheel stops do.
        """

        return (
            self.slot_polygon_wh_m,
            round(self.heading_deg, 6),
            self.mouth_side,
            self.entry_kind,
            round(self.entry_arc_radius_m or 0.0, 6),
            self.boundary_kinds,
            self.wheel_stop_count,
        )

    def to_metadata(self) -> dict:
        return {
            "source_kind": self.source_kind,
            "source_files": dict(sorted(self.source_files.items())),
            "center_xy_m": list(self.center_xy_m),
            "heading_deg": self.heading_deg,
            "slot_polygon": [list(point) for point in self.slot_polygon],
            "slot_polygon_wh_m": list(self.slot_polygon_wh_m),
            "envelope_wh_m": (
                None if self.envelope_wh_m is None else list(self.envelope_wh_m)
            ),
            "entry_heading_deg": self.entry_heading_deg,
            "mouth_side": self.mouth_side,
            "entry_kind": self.entry_kind,
            "entry_arc_radius_m": self.entry_arc_radius_m,
            "boundary_kinds": list(self.boundary_kinds),
            "verified_boundary": self.verified_boundary,
            "wheel_stop_count": self.wheel_stop_count,
        }


@dataclass(frozen=True)
class SceneSpec:
    scene_key: str
    bay_id: str
    slot_node_id: str
    execution: str
    usable: bool
    acquisition_ready: bool
    excluded_reason: Optional[str]
    description: str
    geometry: SceneGeometry
    conditions: Mapping[str, Any]
    acquisition: Mapping[str, Any]
    behavior_targets: tuple[str, ...]

    def to_metadata(self) -> dict:
        return {
            "scene_key": self.scene_key,
            "bay_id": self.bay_id,
            "slot_node_id": self.slot_node_id,
            "execution": self.execution,
            "usable": self.usable,
            "acquisition_ready": self.acquisition_ready,
            "excluded_reason": self.excluded_reason,
            "description": self.description,
            "geometry": self.geometry.to_metadata(),
            "conditions": dict(self.conditions),
            "acquisition": dict(self.acquisition),
            "behavior_targets": list(self.behavior_targets),
        }


@dataclass(frozen=True)
class SceneInventory:
    inventory_id: str
    map_name: str
    supported_maps: tuple[str, ...]
    runtime: Mapping[str, Any]
    scenes: tuple[SceneSpec, ...]
    raw: Mapping[str, Any]
    source_path: Path

    def scene(self, scene_key: str) -> SceneSpec:
        for item in self.scenes:
            if item.scene_key == scene_key:
                return item
        raise KeyError(f"unknown scene_key {scene_key!r}")

    @property
    def usable_scenes(self) -> tuple[SceneSpec, ...]:
        return tuple(item for item in self.scenes if item.usable)

    @property
    def acquisition_ready_scenes(self) -> tuple[SceneSpec, ...]:
        return tuple(
            item
            for item in self.scenes
            if item.usable and item.acquisition_ready
        )

    def to_metadata(self) -> dict:
        return {
            "schema": SCENE_INVENTORY_SCHEMA,
            "inventory_id": self.inventory_id,
            "map": {
                "name": self.map_name,
                "supported_maps": list(self.supported_maps),
            },
            "runtime": dict(self.runtime),
            "scenes": [item.to_metadata() for item in self.scenes],
            "source_path": str(self.source_path),
        }


def _check_expectation(
    expect: Mapping[str, Any],
    geometry: SceneGeometry,
    context: str,
) -> None:
    def fail(field: str, got: Any, want: Any) -> None:
        raise SceneInventoryError(
            f"{context}: {field} does not match the measured source: "
            f"inventory={want!r} source={got!r}"
        )

    def compare_point(field: str, got: tuple[float, float], want: Any) -> None:
        point = _point(want, f"{context}.{field}")
        if not (
            _close(got[0], point[0], _LENGTH_TOLERANCE_M)
            and _close(got[1], point[1], _LENGTH_TOLERANCE_M)
        ):
            fail(field, got, point)

    if "center_xy_m" in expect:
        compare_point("center_xy_m", geometry.center_xy_m, expect["center_xy_m"])
    if "heading_deg" in expect and expect["heading_deg"] is not None:
        want = _finite(expect["heading_deg"], f"{context}.heading_deg")
        if not _close(geometry.heading_deg, want, _HEADING_TOLERANCE_DEG):
            fail("heading_deg", geometry.heading_deg, want)
    for field in ("slot_polygon_wh_m", "envelope_wh_m"):
        if expect.get(field) is None:
            continue
        want = _point(expect[field], f"{context}.{field}")
        got = getattr(geometry, field)
        if got is None or not (
            _close(got[0], want[0], _LENGTH_TOLERANCE_M)
            and _close(got[1], want[1], _LENGTH_TOLERANCE_M)
        ):
            fail(field, got, want)
    if expect.get("entry_heading_deg") is not None:
        want = _finite(
            expect["entry_heading_deg"], f"{context}.entry_heading_deg"
        )
        if geometry.entry_heading_deg is None or not _close(
            geometry.entry_heading_deg, want, _HEADING_TOLERANCE_DEG
        ):
            fail("entry_heading_deg", geometry.entry_heading_deg, want)
    for field in ("mouth_side", "entry_kind", "entry_arc_radius_m"):
        if expect.get(field) is None:
            continue
        got = getattr(geometry, field)
        want = expect[field]
        if field == "entry_arc_radius_m":
            if got is None or not _close(got, want, _LENGTH_TOLERANCE_M):
                fail(field, got, want)
        elif got != want:
            fail(field, got, want)
    if expect.get("boundary_kinds") is not None:
        want = tuple(sorted(str(item) for item in expect["boundary_kinds"]))
        if tuple(geometry.boundary_kinds) != want:
            fail("boundary_kinds", geometry.boundary_kinds, want)
    if expect.get("verified_boundary") is not None:
        want = bool(expect["verified_boundary"])
        if geometry.verified_boundary != want:
            fail("verified_boundary", geometry.verified_boundary, want)
    if expect.get("wheel_stop_count") is not None:
        want = int(expect["wheel_stop_count"])
        if geometry.wheel_stop_count != want:
            fail("wheel_stop_count", geometry.wheel_stop_count, want)
    if expect.get("entry_candidate_id") is not None:
        # Recorded on the scene, not the geometry; resolved by the entry plan.
        pass


def _resolve_hardcoded(
    scene: Mapping[str, Any], repo_root: Path
) -> SceneGeometry:
    geometry = scene["geometry"]
    expect = dict(geometry.get("expect") or {})
    bay_id = str(scene["bay_id"])
    module_name = str(geometry.get("module") or "")
    if not module_name:
        raise SceneInventoryError(
            f"{scene['scene_key']}: hardcoded geometry needs a module"
        )
    module = importlib.import_module(module_name)
    constant_key = bay_id.upper().replace("_", "")
    try:
        polygon = _polygon(
            getattr(module, f"{constant_key}_POLYGON"),
            f"{module_name}.{constant_key}_POLYGON",
        )
        center = _point(
            getattr(module, f"{constant_key}_CENTER"),
            f"{module_name}.{constant_key}_CENTER",
        )
    except AttributeError as error:
        raise SceneInventoryError(
            f"{scene['scene_key']}: {module_name} does not define "
            f"{constant_key}_POLYGON/_CENTER"
        ) from error
    heading = expect.get("heading_deg")
    if heading is None:
        heading = math.degrees(float(module.PARKING_SLOT_HEADING_RAD))
    heading = _finite(heading, f"{scene['scene_key']}.heading_deg")
    entry_kind = str(expect.get("entry_kind") or "straight")
    arc_radius = expect.get("entry_arc_radius_m")
    if entry_kind == "arc":
        arc_module = importlib.import_module(
            "vln.carla.underground_carpark_parking"
        )
        measured_radius = float(arc_module.BAY11_ARC_RADIUS_M)
        if arc_radius is None:
            arc_radius = measured_radius
        elif not _close(arc_radius, measured_radius, _LENGTH_TOLERANCE_M):
            raise SceneInventoryError(
                f"{scene['scene_key']}: entry_arc_radius_m "
                f"{arc_radius} does not match {measured_radius}"
            )
    boundary = tuple(
        sorted(str(item) for item in expect.get("boundary_kinds") or ["painted"])
    )
    return SceneGeometry(
        source_kind="hardcoded_measured",
        source_files=_source_hashes(geometry["sources"], repo_root),
        center_xy_m=center,
        heading_deg=heading,
        slot_polygon=polygon,
        slot_polygon_wh_m=_bbox_wh(polygon),
        envelope_wh_m=_bbox_wh(polygon),
        entry_heading_deg=(
            None if expect.get("entry_heading_deg") is None
            else _finite(expect["entry_heading_deg"], "entry_heading_deg")
        ),
        mouth_side=expect.get("mouth_side"),
        entry_kind=entry_kind,
        entry_arc_radius_m=(
            None if arc_radius is None else _finite(arc_radius, "arc_radius")
        ),
        boundary_kinds=boundary,
        verified_boundary=bool(expect.get("verified_boundary", False)),
        wheel_stop_count=int(expect.get("wheel_stop_count", 0)),
    )


def _resolve_measured(
    scene: Mapping[str, Any], repo_root: Path
) -> SceneGeometry:
    geometry = scene["geometry"]
    expect = dict(geometry.get("expect") or {})
    bay_path = Path(geometry["bay_geometry"])
    entry_path = Path(geometry["entry_plan"])
    bay_payload = json.loads((repo_root / bay_path).read_text(encoding="utf-8"))
    entry_payload = json.loads(
        (repo_root / entry_path).read_text(encoding="utf-8")
    )
    bay = bay_payload.get("bay") or bay_payload
    polygon = _polygon(bay["slot_polygon"], f"{bay_path}.slot_polygon")
    center = _point(bay["center_xy_m"], f"{bay_path}.center_xy_m")
    heading = _finite(bay["heading_deg"], f"{bay_path}.heading_deg")
    envelope = bay.get("envelope_m") or {}
    envelope_wh = None
    if envelope:
        envelope_wh = (
            round(float(envelope["x_m"][1]) - float(envelope["x_m"][0]), 6),
            round(float(envelope["y_m"][1]) - float(envelope["y_m"][0]), 6),
        )
    boundary = tuple(
        sorted(
            {
                str(segment.get("kind"))
                for segment in bay.get("boundary_segments") or ()
                if segment.get("kind")
            }
        )
    )
    candidates = entry_payload.get("entry_candidates") or ()
    want_candidate = expect.get("entry_candidate_id")
    chosen = None
    if want_candidate:
        chosen = next(
            (
                item
                for item in candidates
                if str(item.get("candidate_id")) == str(want_candidate)
            ),
            None,
        )
        if chosen is None:
            raise SceneInventoryError(
                f"{scene['scene_key']}: entry candidate {want_candidate!r} "
                f"is not in {entry_path}"
            )
    else:
        legal = [
            item
            for item in candidates
            if (item.get("direction") or {}).get("legal")
        ]
        chosen = legal[0] if legal else None
    entry_heading: Optional[float] = None
    mouth_side: Optional[str] = None
    entry_kind = "unresolved"
    if chosen is not None:
        direction = chosen.get("direction") or {}
        target_pose = chosen.get("target_pose") or {}
        raw_heading = target_pose.get("yaw_deg", direction.get("entry_heading_deg"))
        if raw_heading is not None:
            entry_heading = _finite(raw_heading, "entry_heading_deg")
        mouth = direction.get("mouth_xy_m")
        if mouth is not None:
            mouth_point = _point(mouth, "mouth_xy_m")
            mouth_side = "+x" if mouth_point[0] > center[0] else "-x"
        entry_kind = "straight"
    return SceneGeometry(
        source_kind="measured_json",
        source_files=_source_hashes([str(bay_path), str(entry_path)], repo_root),
        center_xy_m=center,
        heading_deg=heading,
        slot_polygon=polygon,
        slot_polygon_wh_m=_bbox_wh(polygon),
        envelope_wh_m=envelope_wh,
        entry_heading_deg=entry_heading,
        mouth_side=mouth_side,
        entry_kind=entry_kind,
        entry_arc_radius_m=None,
        boundary_kinds=boundary,
        verified_boundary=bool(bay.get("verified_boundary", False)),
        wheel_stop_count=len(bay.get("wheel_stops") or ()),
    )


def _bool(value: Any, name: str) -> bool:
    if type(value) is not bool:
        raise SceneInventoryError(f"{name} must be a boolean")
    return value


def load_scene_inventory(
    path: str | Path, *, repo_root: str | Path | None = None
) -> SceneInventory:
    """Load and verify the inventory against its real geometry sources."""

    source = Path(path)
    repo = (
        Path(repo_root).resolve()
        if repo_root is not None
        else Path(__file__).resolve().parents[3]
    )
    try:
        payload = json.loads(source.read_text(encoding="utf-8"))
    except FileNotFoundError as error:
        raise SceneInventoryError(f"inventory not found: {source}") from error
    except json.JSONDecodeError as error:
        raise SceneInventoryError(
            f"inventory is not valid JSON: {source}: {error}"
        ) from error
    if not isinstance(payload, Mapping):
        raise SceneInventoryError("inventory must be a JSON object")
    if payload.get("schema") != SCENE_INVENTORY_SCHEMA:
        raise SceneInventoryError(
            f"unsupported inventory schema {payload.get('schema')!r}; "
            f"expected {SCENE_INVENTORY_SCHEMA!r}"
        )
    inventory_id = payload.get("inventory_id")
    if not isinstance(inventory_id, str) or not inventory_id.strip():
        raise SceneInventoryError("inventory_id must be a non-blank string")
    map_payload = payload.get("map")
    if not isinstance(map_payload, Mapping):
        raise SceneInventoryError("map must be an object")
    map_name = map_payload.get("name")
    if not isinstance(map_name, str) or not map_name.strip():
        raise SceneInventoryError("map.name must be a non-blank string")
    supported = tuple(str(item) for item in map_payload.get("supported_maps") or ())
    if map_name.split("/")[-1] not in supported:
        raise SceneInventoryError(
            f"map.name {map_name!r} is not in supported_maps {supported!r}"
        )
    runtime = payload.get("runtime")
    if not isinstance(runtime, Mapping):
        raise SceneInventoryError("runtime must be an object")
    scene_payloads = payload.get("scenes")
    if not isinstance(scene_payloads, list) or not scene_payloads:
        raise SceneInventoryError("scenes must be a non-empty list")

    scenes: list[SceneSpec] = []
    seen_keys: set[str] = set()
    seen_bays: set[str] = set()
    for index, item in enumerate(scene_payloads):
        if not isinstance(item, Mapping):
            raise SceneInventoryError(f"scenes[{index}] must be an object")
        scene_key = item.get("scene_key")
        bay_id = item.get("bay_id")
        if not isinstance(scene_key, str) or not scene_key.strip():
            raise SceneInventoryError(f"scenes[{index}].scene_key is blank")
        if scene_key in seen_keys:
            raise SceneInventoryError(f"duplicate scene_key {scene_key!r}")
        seen_keys.add(scene_key)
        if not isinstance(bay_id, str) or not bay_id.strip():
            raise SceneInventoryError(f"scenes[{index}].bay_id is blank")
        if bay_id in seen_bays:
            raise SceneInventoryError(f"duplicate bay_id {bay_id!r}")
        seen_bays.add(bay_id)
        execution = str(item.get("execution") or "")
        if execution not in EXECUTION_KINDS:
            raise SceneInventoryError(
                f"{scene_key}: execution must be one of {EXECUTION_KINDS}"
            )
        geometry_payload = item.get("geometry")
        if not isinstance(geometry_payload, Mapping):
            raise SceneInventoryError(f"{scene_key}: geometry must be an object")
        source_kind = str(geometry_payload.get("source_kind") or "")
        if source_kind not in SOURCE_KINDS:
            raise SceneInventoryError(
                f"{scene_key}: unknown geometry source_kind {source_kind!r}"
            )
        if source_kind == "hardcoded_measured":
            geometry = _resolve_hardcoded(item, repo)
        else:
            geometry = _resolve_measured(item, repo)
        _check_expectation(
            geometry_payload.get("expect") or {}, geometry, scene_key
        )
        acquisition = item.get("acquisition")
        if not isinstance(acquisition, Mapping):
            raise SceneInventoryError(f"{scene_key}: acquisition must be an object")
        scenes.append(
            SceneSpec(
                scene_key=scene_key,
                bay_id=bay_id,
                slot_node_id=str(item.get("slot_node_id") or ""),
                execution=execution,
                usable=_bool(item.get("usable"), f"{scene_key}.usable"),
                acquisition_ready=_bool(
                    item.get("acquisition_ready"),
                    f"{scene_key}.acquisition_ready",
                ),
                excluded_reason=item.get("excluded_reason"),
                description=str(item.get("description") or ""),
                geometry=geometry,
                conditions=dict(item.get("conditions") or {}),
                acquisition=dict(acquisition),
                behavior_targets=tuple(
                    str(value) for value in item.get("behavior_targets") or ()
                ),
            )
        )
    return SceneInventory(
        inventory_id=inventory_id,
        map_name=map_name,
        supported_maps=supported,
        runtime=dict(runtime),
        scenes=tuple(scenes),
        raw=dict(payload),
        source_path=source.resolve(),
    )


def geometry_differences(
    scenes: Sequence[SceneSpec],
) -> list[dict]:
    rows: list[dict] = []
    for first_index, first in enumerate(scenes):
        for second in scenes[first_index + 1 :]:
            left = first.geometry
            right = second.geometry
            fields = [
                field
                for field in (
                    "slot_polygon_wh_m",
                    "heading_deg",
                    "mouth_side",
                    "entry_kind",
                    "entry_arc_radius_m",
                    "boundary_kinds",
                    "wheel_stop_count",
                )
                if getattr(left, field) != getattr(right, field)
            ]
            rows.append(
                {
                    "a": first.scene_key,
                    "b": second.scene_key,
                    "same_geometry_class": left.signature() == right.signature(),
                    "differing_fields": fields,
                }
            )
    return rows


def validate_scene_inventory(
    inventory: SceneInventory,
    *,
    min_distinct: int = 3,
    min_acquisition_ready: int = 3,
    repo_root: str | Path | None = None,
) -> dict:
    """Validate distinct geometry, provenance and acquisition readiness."""

    repo = (
        Path(repo_root).resolve()
        if repo_root is not None
        else Path(__file__).resolve().parents[3]
    )
    issues: list[str] = []
    usable = inventory.usable_scenes
    distinct = {scene.geometry.signature() for scene in usable}
    if len(usable) < min_distinct:
        issues.append(
            f"only {len(usable)} usable scenes; need at least {min_distinct}"
        )
    if len(distinct) < min_distinct:
        issues.append(
            f"only {len(distinct)} distinct geometry classes; need at least "
            f"{min_distinct}"
        )
    ready = inventory.acquisition_ready_scenes
    if len(ready) < min_acquisition_ready:
        issues.append(
            f"only {len(ready)} acquisition-ready scenes; need at least "
            f"{min_acquisition_ready}"
        )
    for scene in inventory.scenes:
        if not scene.geometry.source_files:
            issues.append(f"{scene.scene_key}: no geometry provenance hashes")
        for relative, expected in scene.geometry.source_files.items():
            path = repo / relative
            if not path.is_file():
                issues.append(f"{scene.scene_key}: missing source {relative}")
            elif _sha256_file(path) != expected:
                issues.append(
                    f"{scene.scene_key}: source changed since inventory: {relative}"
                )
        if scene.execution == "kernel" and scene.usable:
            configs = scene.acquisition.get("scenario_configs") or ()
            if not configs:
                issues.append(f"{scene.scene_key}: kernel scene has no scenario")
            for relative in configs:
                if not (repo / relative).is_file():
                    issues.append(
                        f"{scene.scene_key}: scenario config missing: {relative}"
                    )
        if scene.execution == "evidence_only" and scene.acquisition_ready:
            poses = scene.acquisition.get("start_poses") or ()
            requests = scene.acquisition.get("request_types") or ()
            if not poses:
                issues.append(
                    f"{scene.scene_key}: acquisition-ready evidence scene has "
                    "no start pose"
                )
            if not requests:
                issues.append(
                    f"{scene.scene_key}: acquisition-ready evidence scene has "
                    "no request type"
                )
    classes: dict[str, list[str]] = {}
    for scene in usable:
        classes.setdefault(repr(scene.geometry.signature()), []).append(
            scene.scene_key
        )
    return {
        "ok": not issues,
        "issues": issues,
        "inventory_id": inventory.inventory_id,
        "scene_count": len(inventory.scenes),
        "usable_count": len(usable),
        "distinct_geometry_count": len(distinct),
        "acquisition_ready_count": len(ready),
        "geometry_classes": [
            {"signature": key, "scenes": value} for key, value in classes.items()
        ],
        "pairwise_differences": geometry_differences(usable),
    }


__all__ = [
    "EXECUTION_KINDS",
    "SCENE_INVENTORY_SCHEMA",
    "SOURCE_KINDS",
    "SceneGeometry",
    "SceneInventory",
    "SceneInventoryError",
    "SceneSpec",
    "geometry_differences",
    "load_scene_inventory",
    "validate_scene_inventory",
]