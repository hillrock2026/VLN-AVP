"""Shared, dependency-free helpers for the LEARN-04 trajectory-to-skill pipeline.

Everything here is deterministic and side-effect free apart from the explicit
``write_json_atomic`` helper. No module in this package imports CARLA, starts a
Kernel session or moves a vehicle.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import tempfile
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Iterable, Mapping, Optional

SCHEMA_TRAJECTORY_EPISODE = "vln.learning.trajectory_episode.v1"
SCHEMA_INGEST_INDEX = "vln.learning.trajectory_index.v1"
#: CAP-LEARN-02-03: multi-behavior canonical episode. Additive over the v1
#: single-entry-trajectory record; the v1 schema above is unchanged.
SCHEMA_CANONICAL_EPISODE = "vln.learning.canonical_trajectory_episode.v1"
SCHEMA_CANONICAL_INDEX = "vln.learning.canonical_trajectory_index.v1"
SCHEMA_ANALYSIS = "vln.learning.trajectory_analysis.v1"
SCHEMA_PATTERN = "vln.learning.behavior_pattern.v1"
SCHEMA_CANDIDATE = "vln.learning.skill_candidate.v1"
#: CAP-LEARN-02-04-01: multi-behavior feature/discovery/candidate handoff.
SCHEMA_BEHAVIOR_DISCOVERY = "vln.learning.multi_behavior_discovery.v1"
SCHEMA_BEHAVIOR_SKILL_CANDIDATES = "vln.learning.behavior_skill_candidates.v1"
#: CAP-LEARN-02-04-02-01: discovery candidate -> Skill Contract candidate.
SCHEMA_CONTRACT_CANDIDATE = "vln.learning.skill_contract_candidate.v1"
SCHEMA_CANDIDATE_GENERATION_REPORT = "vln.learning.skill_candidate_generation_report.v1"
SCHEMA_CANDIDATE_VALIDATION = "vln.learning.skill_contract_candidate_validation.v1"
SCHEMA_CANDIDATE_VALIDATION_REPORT = (
    "vln.learning.skill_contract_candidate_validation_report.v1"
)
SCHEMA_VALIDATION = "vln.learning.skill_validation.v1"
SCHEMA_LIBRARY = "vln.learning.skill_library.v1"
SCHEMA_RETRIEVAL = "vln.learning.skill_retrieval.v1"
SCHEMA_COMPOSITION = "vln.learning.skill_composition.v1"

SKILL_STATES = (
    "DISCOVERED",
    "GENERATED",
    "VALIDATING",
    "ACCEPTED",
    "PRODUCTION_READY",
    "DEPRECATED",
)

DISCOVERY_ALGORITHM = "vln.learn04.trajectory-behavior-discovery"
DISCOVERY_ALGORITHM_VERSION = "1.0.0"
#: CAP-LEARN-02-04-01 algorithm identity, separate from the single-behaviour
#: LEARN-04 discovery so both artifacts remain distinguishable.
CALC_DISCOVERY_ALGORITHM = "vln.learn02_04.canonical-behavior-discovery"
CALC_DISCOVERY_VERSION = "1.0.0"
CONTRACT_GENERATION_ALGORITHM = "vln.learn02_04_02.discovery-to-contract"
CONTRACT_GENERATION_VERSION = "1.0.0"
CONTRACT_VALIDATION_ALGORITHM = "vln.learn02_04_02_02.candidate-validation"
CONTRACT_VALIDATION_VERSION = "1.0.0"


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def read_json(path: str | Path, *, default: Any = None) -> Any:
    source = Path(path)
    if not source.is_file():
        return default
    try:
        return json.loads(source.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return default


def canonical_json(payload: Any) -> str:
    return json.dumps(
        payload,
        sort_keys=True,
        separators=(",", ":"),
        ensure_ascii=False,
        default=str,
    )


def sha256_payload(payload: Any) -> str:
    return hashlib.sha256(canonical_json(payload).encode("utf-8")).hexdigest()


def sha256_file(path: str | Path) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def write_json_atomic(path: str | Path, payload: Any) -> Path:
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    handle, temp_name = tempfile.mkstemp(
        prefix=f".{target.name}.", suffix=".tmp", dir=target.parent
    )
    try:
        with os.fdopen(handle, "w", encoding="utf-8") as stream:
            json.dump(
                payload,
                stream,
                indent=2,
                sort_keys=True,
                ensure_ascii=False,
                default=str,
            )
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temp_name, target)
    except BaseException:
        try:
            os.unlink(temp_name)
        except FileNotFoundError:
            pass
        raise
    return target


def write_jsonl_atomic(path: str | Path, rows: Iterable[Mapping[str, Any]]) -> Path:
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    handle, temp_name = tempfile.mkstemp(
        prefix=f".{target.name}.", suffix=".tmp", dir=target.parent
    )
    try:
        with os.fdopen(handle, "w", encoding="utf-8") as stream:
            for row in rows:
                stream.write(canonical_json(row))
                stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temp_name, target)
    except BaseException:
        try:
            os.unlink(temp_name)
        except FileNotFoundError:
            pass
        raise
    return target


def as_float(value: Any) -> Optional[float]:
    if value is None or isinstance(value, bool):
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def as_int(value: Any) -> Optional[int]:
    if value is None or isinstance(value, bool):
        return None
    try:
        return int(value)
    except (TypeError, ValueError):
        return None


def round_optional(value: Any, digits: int = 4) -> Optional[float]:
    number = as_float(value)
    return None if number is None else round(number, digits)


def wrap_deg(angle: float) -> float:
    """Wrap an angle in degrees to ``(-180, 180]``."""

    wrapped = (float(angle) + 180.0) % 360.0 - 180.0
    if wrapped == -180.0 and angle > 0:
        return 180.0
    return wrapped


def wrap_rad(angle: float) -> float:
    return math.radians(wrap_deg(math.degrees(angle)))


def heading_vector_deg(heading_deg: float) -> tuple[float, float]:
    rad = math.radians(heading_deg)
    return math.cos(rad), math.sin(rad)


def dot(a: tuple[float, float], b: tuple[float, float]) -> float:
    return a[0] * b[0] + a[1] * b[1]


def distance(a: tuple[float, float], b: tuple[float, float]) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def percentile(values: Iterable[float], fraction: float) -> Optional[float]:
    series = sorted(float(value) for value in values if math.isfinite(float(value)))
    if not series:
        return None
    if len(series) == 1:
        return series[0]
    position = min(max(fraction, 0.0), 1.0) * (len(series) - 1)
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return series[lower]
    weight = position - lower
    return series[lower] * (1.0 - weight) + series[upper] * weight


def median(values: Iterable[float]) -> Optional[float]:
    return percentile(values, 0.5)


def mean(values: Iterable[float]) -> Optional[float]:
    series = [float(value) for value in values if math.isfinite(float(value))]
    if not series:
        return None
    return sum(series) / len(series)


def mad(values: Iterable[float]) -> Optional[float]:
    series = [float(value) for value in values if math.isfinite(float(value))]
    centre = median(series)
    if centre is None:
        return None
    return median(abs(value - centre) for value in series)


def numeric_envelope(
    values: Iterable[float],
    *,
    digits: int = 6,
    lower_quantile: float = 0.0,
    upper_quantile: float = 1.0,
) -> Optional[dict]:
    series = [float(value) for value in values if math.isfinite(float(value))]
    if not series:
        return None
    return {
        "count": len(series),
        "min": round(min(series), digits),
        "p05": round(percentile(series, max(0.05, lower_quantile)) or min(series), digits),
        "median": round(median(series) or min(series), digits),
        "p95": round(percentile(series, min(0.95, upper_quantile)) or max(series), digits),
        "max": round(max(series), digits),
        "mean": round(mean(series) or min(series), digits),
        "mad": round(mad(series) or 0.0, digits),
    }


def is_relative_to(path: Path, root: Path) -> bool:
    try:
        path.resolve().relative_to(root.resolve())
        return True
    except (OSError, ValueError):
        return False


def slug(text: str, *, limit: int = 90) -> str:
    cleaned = []
    for char in text:
        if char.isalnum() or char in ("-", "_"):
            cleaned.append(char)
        else:
            cleaned.append("_")
    value = "".join(cleaned).strip("_")
    while "__" in value:
        value = value.replace("__", "_")
    return value[:limit] or "episode"