"""AB-03-06 experiment configuration.

The configuration names an existing production scenario and the parameters
needed to launch the existing production entry. It does not duplicate the
Task, Scene or Kernel contracts: target identity and the ego spawn come from
the referenced :class:`ParkingScenario`, and every execution parameter is
passed through to ``scripts/cap130102_graph_parking.py``.
"""

from __future__ import annotations

import hashlib
import json
import re
import secrets
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping

from vln.carla.parking_scenarios import ParkingScenario

__all__ = [
    "CAMPAIGN_CONFIG_SCHEMA",
    "EXPERIMENT_CONFIG_SCHEMA",
    "PRODUCTION_MODE_CHOICES",
    "SUPPORTED_MAPS",
    "ExperimentCampaign",
    "ExperimentConfig",
    "ExperimentConfigError",
    "ExperimentTask",
    "RUNTIME_OBSERVATION_CHOICES",
]

EXPERIMENT_CONFIG_SCHEMA = "vln.experiment.config.v1"
CAMPAIGN_CONFIG_SCHEMA = "vln.experiment.campaign.v1"
SUPPORTED_MAPS = frozenset({"UndergroundCarPark"})
RUNTIME_OBSERVATION_CHOICES = ("off", "advisory", "enforce")
#: ``live_planning`` launches the production entry with ``--live-planning`` (live
#: occupancy grounding + candidate Entry-clearance gate). ``declared`` launches
#: the same production entry without that flag: the canonical CAP-13-01-02
#: declared graph path, which still runs live binding + planning + every motion
#: stage inside one Agent-Kernel session. Both are the existing production
#: entry; the mode only selects which production gate authorises motion.
PRODUCTION_MODE_CHOICES = ("live_planning", "declared")
REPO_ROOT = Path(__file__).resolve().parents[3]
MAX_CAMPAIGN_TASKS = 50

_ALLOWED_FIELDS = frozenset(
    {
        "schema",
        "experiment_id",
        "scenario_config",
        "output_root",
        "instruction",
        "target_bay",
        "map",
        "carla_host",
        "carla_port",
        "kernel_host",
        "kernel_exec_timeout_ms",
        "python_executable",
        "model_url",
        "max_new_tokens",
        "live_max_new_tokens",
        "live_binding_max_new_tokens",
        "model_timeout_s",
        "live_timeout_s",
        "runtime_observation",
        "production_mode",
        "binding_recovery_max_views",
        "binding_recovery_min_vacant",
        "timeout_s",
        "repeat",
        "memory_enabled",
        "tags",
        "notes",
    }
)
_REQUIRED_FIELDS = ("schema", "scenario_config", "python_executable", "kernel_host", "timeout_s")
_CAMPAIGN_ALLOWED_FIELDS = frozenset(
    {"schema", "campaign_id", "output_root", "defaults", "tasks", "notes"}
)
_TASK_EXTRA_FIELDS = frozenset({"task_id"})
_ID_PATTERN = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]{0,80}$")


class ExperimentConfigError(ValueError):
    """The experiment configuration is missing or invalid."""


def _nonblank(value: object, name: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ExperimentConfigError(f"{name} must be a non-blank string")
    return value.strip()


def _positive_int(value: object, name: str) -> int:
    if type(value) is not int or value <= 0:
        raise ExperimentConfigError(f"{name} must be a positive integer")
    return value


def _port(value: object, name: str) -> int:
    result = _positive_int(value, name)
    if result > 65535:
        raise ExperimentConfigError(f"{name} must be <= 65535")
    return result


def _positive_number(value: object, name: str) -> float:
    if type(value) not in (int, float) or not float("-inf") < float(value) < float("inf"):
        raise ExperimentConfigError(f"{name} must be a finite number")
    if float(value) <= 0.0:
        raise ExperimentConfigError(f"{name} must be positive")
    return float(value)


def _bool(value: object, name: str) -> bool:
    if type(value) is not bool:
        raise ExperimentConfigError(f"{name} must be a boolean")
    return value


def _resolve_path(value: object, name: str, repo_root: Path) -> Path:
    text = _nonblank(value, name)
    path = Path(text)
    return (path if path.is_absolute() else (repo_root / path)).resolve()


def _resolve_executable(value: object, name: str, repo_root: Path) -> Path:
    """Keep the configured path, including a venv symlink.

    ``Path.resolve()`` would turn ``.venv-carla010/bin/python`` into the
    system interpreter, which does not have the CARLA module installed.
    """

    text = _nonblank(value, name)
    path = Path(text)
    if not path.is_absolute():
        path = repo_root / path
    return path.absolute()


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


@dataclass(frozen=True)
class ExperimentConfig:
    schema: str
    experiment_id: str | None
    scenario_config: Path
    scenario: ParkingScenario
    output_root: Path
    instruction: str
    target_bay: str
    map: str
    carla_host: str
    carla_port: int
    kernel_host: Path
    kernel_exec_timeout_ms: int
    python_executable: Path
    model_url: str
    max_new_tokens: int
    live_max_new_tokens: int
    live_binding_max_new_tokens: int
    model_timeout_s: float
    live_timeout_s: float
    runtime_observation: str
    production_mode: str
    binding_recovery_max_views: int
    binding_recovery_min_vacant: int
    timeout_s: float
    repeat: int
    memory_enabled: bool
    tags: tuple[str, ...]
    notes: str
    raw: Mapping[str, Any]
    source_path: Path

    @classmethod
    def from_path(cls, path: str | Path, *, repo_root: Path | None = None) -> "ExperimentConfig":
        source = Path(path)
        try:
            payload = json.loads(source.read_text(encoding="utf-8"))
        except FileNotFoundError as error:
            raise ExperimentConfigError(f"experiment config not found: {source}") from error
        except json.JSONDecodeError as error:
            raise ExperimentConfigError(f"experiment config is not valid JSON: {source}: {error}") from error
        return cls.from_dict(payload, source_path=source, repo_root=repo_root)

    @classmethod
    def from_dict(
        cls,
        payload: object,
        *,
        source_path: str | Path = "<memory>",
        repo_root: Path | None = None,
    ) -> "ExperimentConfig":
        if not isinstance(payload, Mapping):
            raise ExperimentConfigError("experiment config must be a JSON object")
        root = (repo_root or REPO_ROOT).resolve()
        unknown = sorted(set(payload) - _ALLOWED_FIELDS)
        if unknown:
            raise ExperimentConfigError(f"unknown experiment config fields: {', '.join(unknown)}")
        missing = [name for name in _REQUIRED_FIELDS if name not in payload]
        if missing:
            raise ExperimentConfigError(f"missing required experiment config fields: {', '.join(missing)}")
        schema = _nonblank(payload.get("schema"), "schema")
        if schema != EXPERIMENT_CONFIG_SCHEMA:
            raise ExperimentConfigError(
                f"unsupported experiment config schema {schema!r}; expected {EXPERIMENT_CONFIG_SCHEMA!r}"
            )

        scenario_config = _resolve_path(payload.get("scenario_config"), "scenario_config", root)
        try:
            scenario = ParkingScenario.from_path(scenario_config)
        except FileNotFoundError as error:
            raise ExperimentConfigError(f"scenario config not found: {scenario_config}") from error
        except (ValueError, json.JSONDecodeError) as error:
            raise ExperimentConfigError(f"scenario config is invalid: {scenario_config}: {error}") from error

        map_name = _nonblank(payload.get("map", "UndergroundCarPark"), "map")
        if map_name not in SUPPORTED_MAPS:
            raise ExperimentConfigError(
                f"map {map_name!r} is not supported by the current production entry; "
                f"supported maps are {sorted(SUPPORTED_MAPS)}"
            )
        target_bay = _nonblank(payload.get("target_bay", scenario.target_bay), "target_bay")
        if target_bay != scenario.target_bay:
            raise ExperimentConfigError(
                f"target_bay {target_bay!r} does not match the scenario target "
                f"{scenario.target_bay!r}; target identity is never silently overridden"
            )

        instruction = payload.get("instruction")
        if instruction is None or instruction == "":
            instruction = scenario.instruction
        instruction = _nonblank(instruction, "instruction")

        experiment_id = payload.get("experiment_id")
        if experiment_id is not None:
            experiment_id = _nonblank(experiment_id, "experiment_id")
            if not _ID_PATTERN.fullmatch(experiment_id):
                raise ExperimentConfigError(
                    "experiment_id must match [A-Za-z0-9][A-Za-z0-9._-]{0,80}"
                )

        runtime_observation = _nonblank(
            payload.get("runtime_observation", "advisory"), "runtime_observation"
        )
        if runtime_observation not in RUNTIME_OBSERVATION_CHOICES:
            raise ExperimentConfigError(
                f"runtime_observation must be one of {list(RUNTIME_OBSERVATION_CHOICES)}"
            )

        production_mode = _nonblank(
            payload.get("production_mode", "live_planning"), "production_mode"
        )
        if production_mode not in PRODUCTION_MODE_CHOICES:
            raise ExperimentConfigError(
                f"production_mode must be one of {list(PRODUCTION_MODE_CHOICES)}"
            )

        memory_enabled = _bool(payload.get("memory_enabled", False), "memory_enabled")
        if memory_enabled:
            raise ExperimentConfigError(
                "memory_enabled=true is not supported: the current production entry has "
                "no Memory wiring, and enabling it would silently do nothing"
            )

        repeat = payload.get("repeat", 1)
        if type(repeat) is not int or not 1 <= repeat <= 20:
            raise ExperimentConfigError("repeat must be an integer between 1 and 20")

        model_url = _nonblank(payload.get("model_url", "http://127.0.0.1:8100"), "model_url")
        if not model_url.startswith(("http://", "https://")):
            raise ExperimentConfigError("model_url must start with http:// or https://")

        tags_payload = payload.get("tags", [])
        if not isinstance(tags_payload, list):
            raise ExperimentConfigError("tags must be a list of strings")
        tags = tuple(_nonblank(item, f"tags[{index}]") for index, item in enumerate(tags_payload))
        notes = payload.get("notes", "")
        if notes is None:
            notes = ""
        if not isinstance(notes, str):
            raise ExperimentConfigError("notes must be a string")

        return cls(
            schema=schema,
            experiment_id=experiment_id,
            scenario_config=scenario_config,
            scenario=scenario,
            output_root=_resolve_path(payload.get("output_root", "artifacts/ab03-06"), "output_root", root),
            instruction=instruction,
            target_bay=target_bay,
            map=map_name,
            carla_host=_nonblank(payload.get("carla_host", "127.0.0.1"), "carla_host"),
            carla_port=_port(payload.get("carla_port", 2000), "carla_port"),
            kernel_host=_resolve_executable(payload.get("kernel_host"), "kernel_host", root),
            kernel_exec_timeout_ms=_positive_int(
                payload.get("kernel_exec_timeout_ms", 180000), "kernel_exec_timeout_ms"
            ),
            python_executable=_resolve_executable(
                payload.get("python_executable"), "python_executable", root
            ),
            model_url=model_url.rstrip("/"),
            max_new_tokens=_positive_int(payload.get("max_new_tokens", 4096), "max_new_tokens"),
            live_max_new_tokens=_positive_int(
                payload.get("live_max_new_tokens", 256), "live_max_new_tokens"
            ),
            live_binding_max_new_tokens=_positive_int(
                payload.get("live_binding_max_new_tokens", 512), "live_binding_max_new_tokens"
            ),
            model_timeout_s=_positive_number(
                payload.get("model_timeout_s", 240.0), "model_timeout_s"
            ),
            live_timeout_s=_positive_number(
                payload.get("live_timeout_s", 240.0), "live_timeout_s"
            ),
            runtime_observation=runtime_observation,
            production_mode=production_mode,
            binding_recovery_max_views=_positive_int(
                payload.get("binding_recovery_max_views", 3), "binding_recovery_max_views"
            ),
            binding_recovery_min_vacant=_positive_int(
                payload.get("binding_recovery_min_vacant", 2), "binding_recovery_min_vacant"
            ),
            timeout_s=_positive_number(payload.get("timeout_s"), "timeout_s"),
            repeat=repeat,
            memory_enabled=memory_enabled,
            tags=tags,
            notes=notes,
            raw=dict(payload),
            source_path=Path(source_path).resolve(),
        )

    def preflight_problems(self) -> tuple[str, ...]:
        """Problems that must stop a run before a CARLA session is created."""

        problems: list[str] = []
        if not self.scenario_config.is_file():
            problems.append(f"scenario config is not a file: {self.scenario_config}")
        if not self.kernel_host.is_file():
            problems.append(f"kernel_host is not a file: {self.kernel_host}")
        elif not _is_executable(self.kernel_host):
            problems.append(f"kernel_host is not executable: {self.kernel_host}")
        if not self.python_executable.is_file():
            problems.append(f"python_executable is not a file: {self.python_executable}")
        elif not _is_executable(self.python_executable):
            problems.append(f"python_executable is not executable: {self.python_executable}")
        return tuple(problems)

    def to_snapshot(self) -> dict:
        return {
            "schema": self.schema,
            "experiment_id": self.experiment_id,
            "source_path": str(self.source_path),
            "scenario_config": str(self.scenario_config),
            "scenario_config_hash": self.scenario.config_hash,
            "scenario": self.scenario.to_dict(),
            "output_root": str(self.output_root),
            "instruction": self.instruction,
            "target_bay": self.target_bay,
            "map": self.map,
            "carla_host": self.carla_host,
            "carla_port": self.carla_port,
            "kernel_host": str(self.kernel_host),
            "kernel_exec_timeout_ms": self.kernel_exec_timeout_ms,
            "python_executable": str(self.python_executable),
            "model_url": self.model_url,
            "max_new_tokens": self.max_new_tokens,
            "live_max_new_tokens": self.live_max_new_tokens,
            "live_binding_max_new_tokens": self.live_binding_max_new_tokens,
            "model_timeout_s": self.model_timeout_s,
            "live_timeout_s": self.live_timeout_s,
            "runtime_observation": self.runtime_observation,
            "production_mode": self.production_mode,
            "binding_recovery_max_views": self.binding_recovery_max_views,
            "binding_recovery_min_vacant": self.binding_recovery_min_vacant,
            "timeout_s": self.timeout_s,
            "repeat": self.repeat,
            "memory_enabled": self.memory_enabled,
            "tags": list(self.tags),
            "notes": self.notes,
            "random_seed": "not_used_by_current_production_entry",
        }

    @property
    def config_sha256(self) -> str:
        """Content hash of the reproducible setup.

        Run labels (experiment id, output root, tags, notes) are excluded so
        the same scene/model/runtime configuration groups together across
        repeated runs and different output directories.
        """

        snapshot = self.to_snapshot()
        for key in (
            "experiment_id",
            "output_root",
            "source_path",
            "tags",
            "notes",
            "repeat",
        ):
            snapshot.pop(key, None)
        encoded = json.dumps(
            snapshot, sort_keys=True, separators=(",", ":"), ensure_ascii=False
        ).encode("utf-8")
        return hashlib.sha256(encoded).hexdigest()

    def experiment_ids(self) -> tuple[str, ...]:
        base = self.experiment_id or (
            "exp-" + datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ") + "-" + secrets.token_hex(3)
        )
        if not _ID_PATTERN.fullmatch(base):
            raise ExperimentConfigError(f"generated experiment id is invalid: {base!r}")
        if self.repeat == 1:
            return (base,)
        return tuple(f"{base}-r{index:02d}" for index in range(1, self.repeat + 1))


@dataclass(frozen=True)
class ExperimentTask:
    """One acquisition task inside a campaign.

    The task owns an ordinary :class:`ExperimentConfig`; the campaign only
    adds a stable task identity and an output layout. Execution still goes
    through :class:`ExperimentRunner`, so there is exactly one production
    runtime and one Agent-Kernel session per run.
    """

    task_id: str
    config: ExperimentConfig

    def to_snapshot(self) -> dict:
        return {
            "task_id": self.task_id,
            "experiment_config": self.config.to_snapshot(),
        }


@dataclass(frozen=True)
class ExperimentCampaign:
    """A reproducible group of independent acquisition tasks.

    Each task may name a different registered scenario (target bay, start
    node, spawn, parked obstacle) and different runtime budgets. The campaign
    never overrides target identity, spawn pose or motion parameters; those
    remain owned by the referenced :class:`ParkingScenario` and the existing
    production entry.
    """

    schema: str
    campaign_id: str
    output_root: Path
    tasks: tuple[ExperimentTask, ...]
    notes: str
    raw: Mapping[str, Any]
    source_path: Path

    @classmethod
    def from_path(
        cls, path: str | Path, *, repo_root: Path | None = None
    ) -> "ExperimentCampaign":
        source = Path(path)
        try:
            payload = json.loads(source.read_text(encoding="utf-8"))
        except FileNotFoundError as error:
            raise ExperimentConfigError(f"campaign config not found: {source}") from error
        except json.JSONDecodeError as error:
            raise ExperimentConfigError(
                f"campaign config is not valid JSON: {source}: {error}"
            ) from error
        return cls.from_dict(payload, source_path=source, repo_root=repo_root)

    @classmethod
    def from_dict(
        cls,
        payload: object,
        *,
        source_path: str | Path = "<memory>",
        repo_root: Path | None = None,
    ) -> "ExperimentCampaign":
        if not isinstance(payload, Mapping):
            raise ExperimentConfigError("campaign config must be a JSON object")
        root = (repo_root or REPO_ROOT).resolve()
        unknown = sorted(set(payload) - _CAMPAIGN_ALLOWED_FIELDS)
        if unknown:
            raise ExperimentConfigError(
                f"unknown campaign config fields: {', '.join(unknown)}"
            )
        schema = _nonblank(payload.get("schema"), "schema")
        if schema != CAMPAIGN_CONFIG_SCHEMA:
            raise ExperimentConfigError(
                f"unsupported campaign config schema {schema!r}; "
                f"expected {CAMPAIGN_CONFIG_SCHEMA!r}"
            )
        output_root = _resolve_path(
            payload.get("output_root", "artifacts/acquisition"),
            "output_root",
            root,
        )
        campaign_id = payload.get("campaign_id")
        if campaign_id is None:
            campaign_id = (
                "campaign-"
                + datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
                + "-"
                + secrets.token_hex(3)
            )
        campaign_id = _nonblank(campaign_id, "campaign_id")
        if not _ID_PATTERN.fullmatch(campaign_id):
            raise ExperimentConfigError(
                "campaign_id must match [A-Za-z0-9][A-Za-z0-9._-]{0,80}"
            )
        notes = payload.get("notes", "")
        if notes is None:
            notes = ""
        if not isinstance(notes, str):
            raise ExperimentConfigError("campaign notes must be a string")

        defaults = payload.get("defaults", {})
        if not isinstance(defaults, Mapping):
            raise ExperimentConfigError("campaign defaults must be an object")
        defaults_unknown = sorted(set(defaults) - _ALLOWED_FIELDS)
        if defaults_unknown:
            raise ExperimentConfigError(
                "unknown campaign default fields: " + ", ".join(defaults_unknown)
            )
        for forbidden in ("output_root", "experiment_id"):
            if forbidden in defaults:
                raise ExperimentConfigError(
                    f"campaign defaults must not set {forbidden}; it is per task "
                    "so independent episodes cannot collide"
                )

        task_payloads = payload.get("tasks")
        if not isinstance(task_payloads, list) or not task_payloads:
            raise ExperimentConfigError("campaign tasks must be a non-empty list")
        if len(task_payloads) > MAX_CAMPAIGN_TASKS:
            raise ExperimentConfigError(
                f"campaign has {len(task_payloads)} tasks; at most "
                f"{MAX_CAMPAIGN_TASKS} are allowed"
            )

        tasks: list[ExperimentTask] = []
        seen: set[str] = set()
        for index, item in enumerate(task_payloads):
            if not isinstance(item, Mapping):
                raise ExperimentConfigError(f"tasks[{index}] must be an object")
            item_unknown = sorted(
                set(item) - (_ALLOWED_FIELDS | _TASK_EXTRA_FIELDS)
            )
            if item_unknown:
                raise ExperimentConfigError(
                    f"unknown fields in tasks[{index}]: " + ", ".join(item_unknown)
                )
            task_id = _nonblank(item.get("task_id"), f"tasks[{index}].task_id")
            if not _ID_PATTERN.fullmatch(task_id):
                raise ExperimentConfigError(
                    f"tasks[{index}].task_id must match [A-Za-z0-9][A-Za-z0-9._-]{{0,80}}"
                )
            if task_id in seen:
                raise ExperimentConfigError(f"duplicate campaign task_id {task_id!r}")
            seen.add(task_id)
            merged = dict(defaults)
            merged.update({key: value for key, value in item.items() if key != "task_id"})
            merged["schema"] = EXPERIMENT_CONFIG_SCHEMA
            merged.setdefault("output_root", str(output_root / task_id))
            config = ExperimentConfig.from_dict(
                merged,
                source_path=f"{source_path}#{task_id}",
                repo_root=root,
            )
            tasks.append(ExperimentTask(task_id=task_id, config=config))

        return cls(
            schema=schema,
            campaign_id=campaign_id,
            output_root=output_root,
            tasks=tuple(tasks),
            notes=notes,
            raw=dict(payload),
            source_path=Path(source_path).resolve(),
        )

    def to_snapshot(self) -> dict:
        return {
            "schema": self.schema,
            "campaign_id": self.campaign_id,
            "source_path": str(self.source_path),
            "output_root": str(self.output_root),
            "notes": self.notes,
            "task_count": len(self.tasks),
            "tasks": [task.to_snapshot() for task in self.tasks],
        }

    @property
    def learning_ingest_root(self) -> Path:
        """Root the existing trajectory-learning ingest can scan.

        ``discover_stage_archives`` walks recursively for ``entry/result.json``,
        so pointing it at the campaign output root finds every archived
        production episode without a new exporter.
        """

        return self.output_root


def _is_executable(path: Path) -> bool:
    import os

    return os.access(path, os.X_OK)


def utc_now() -> str:
    return _utc_now()