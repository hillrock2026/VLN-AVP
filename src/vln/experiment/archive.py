"""Experiment directory layout and crash-tolerant persistence helpers."""

from __future__ import annotations

import hashlib
import json
import os
import subprocess
import sys
import tempfile
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping

from .config import ExperimentConfig

__all__ = [
    "ARTIFACT_MANIFEST_SCHEMA",
    "CAMPAIGN_SUMMARY_SCHEMA",
    "EXPERIMENT_EPISODE_SCHEMA",
    "EXPERIMENT_STATUS_SCHEMA",
    "ExperimentIdConflict",
    "ExperimentPaths",
    "artifact_ref",
    "build_artifact_manifest",
    "capture_git_state",
    "load_json",
    "sha256_file",
    "utc_now",
    "write_json",
    "write_json_atomic",
]

EXPERIMENT_EPISODE_SCHEMA = "vln.experiment.episode.v1"
EXPERIMENT_STATUS_SCHEMA = "vln.experiment.status.v1"
ARTIFACT_MANIFEST_SCHEMA = "vln.experiment.artifact_manifest.v1"
CAMPAIGN_SUMMARY_SCHEMA = "vln.experiment.campaign_summary.v1"


class ExperimentIdConflict(RuntimeError):
    """The experiment output directory already exists."""


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def write_json(path: str | Path, payload: Any) -> Path:
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(
        json.dumps(payload, indent=2, sort_keys=True, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )
    return target


def write_json_atomic(path: str | Path, payload: Any) -> Path:
    """Write via a same-directory temp file + replace so a crash cannot
    leave a half-written JSON record behind."""

    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    handle, temp_name = tempfile.mkstemp(
        prefix=f".{target.name}.", suffix=".tmp", dir=target.parent
    )
    try:
        with os.fdopen(handle, "w", encoding="utf-8") as stream:
            json.dump(payload, stream, indent=2, sort_keys=True, ensure_ascii=False)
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


def load_json(path: str | Path, *, default: Any = None) -> Any:
    source = Path(path)
    if not source.is_file():
        return default
    try:
        return json.loads(source.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return default


def sha256_file(path: str | Path) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


@dataclass(frozen=True)
class ExperimentPaths:
    experiment_id: str
    root: Path

    @property
    def config_snapshot(self) -> Path:
        return self.root / "experiment_config.json"

    @property
    def reproducibility(self) -> Path:
        return self.root / "reproducibility.json"

    @property
    def status(self) -> Path:
        return self.root / "experiment_status.json"

    @property
    def command(self) -> Path:
        return self.root / "production_command.json"

    @property
    def stdout(self) -> Path:
        return self.root / "production_stdout.log"

    @property
    def stderr(self) -> Path:
        return self.root / "production_stderr.log"

    @property
    def episode(self) -> Path:
        return self.root / "experiment_episode.json"

    @property
    def report_json(self) -> Path:
        return self.root / "experiment_report.json"

    @property
    def report_md(self) -> Path:
        return self.root / "experiment_report.md"

    @property
    def manifest(self) -> Path:
        return self.root / "artifact_manifest.json"

    @property
    def production(self) -> Path:
        return self.root / "production"

    def reserve(self) -> "ExperimentPaths":
        try:
            self.root.mkdir(parents=True, exist_ok=False)
        except FileExistsError as error:
            raise ExperimentIdConflict(
                f"experiment output directory already exists: {self.root}"
            ) from error
        self.production.mkdir(parents=True, exist_ok=True)
        return self

    def write_status(self, payload: Mapping[str, Any]) -> Path:
        body = {
            "schema": EXPERIMENT_STATUS_SCHEMA,
            "experiment_id": self.experiment_id,
            "updated_at_utc": utc_now(),
            **dict(payload),
        }
        return write_json_atomic(self.status, body)


def artifact_ref(root: Path, path: str | Path) -> str:
    target = Path(path) if Path(path).is_absolute() else Path(path)
    try:
        resolved = target.resolve()
        return resolved.relative_to(Path(root).resolve()).as_posix()
    except (ValueError, OSError):
        return str(path)


def build_artifact_manifest(
    root: str | Path,
    *,
    exclude: tuple[str | Path, ...] = (),
) -> dict:
    base = Path(root).resolve()
    excluded = {Path(item).resolve() for item in exclude}
    entries: list[dict] = []
    for path in sorted(base.rglob("*")):
        if not path.is_file() or path.is_symlink():
            continue
        if path.resolve() in excluded or path.name.endswith(".tmp"):
            continue
        relative = path.relative_to(base).as_posix()
        entries.append(
            {
                "path": relative,
                "bytes": path.stat().st_size,
                "sha256": sha256_file(path),
                "role": _artifact_role(relative),
            }
        )
    return {
        "schema": ARTIFACT_MANIFEST_SCHEMA,
        "root": ".",
        "created_at_utc": utc_now(),
        "file_count": len(entries),
        "total_bytes": sum(entry["bytes"] for entry in entries),
        "files": entries,
    }


def _artifact_role(relative: str) -> str:
    if relative == "experiment_episode.json":
        return "experiment_episode"
    if relative.startswith("experiment_") or relative == "reproducibility.json":
        return "experiment_record"
    if relative.endswith(".log"):
        return "log"
    if relative.startswith("production/"):
        return "production_artifact"
    return "artifact"


def capture_git_state(repo_root: str | Path) -> dict:
    root = Path(repo_root)

    def _run(*args: str) -> str | None:
        try:
            completed = subprocess.run(
                ["git", *args],
                cwd=root,
                check=False,
                capture_output=True,
                text=True,
                timeout=15,
            )
        except (OSError, subprocess.SubprocessError):
            return None
        if completed.returncode != 0:
            return None
        return completed.stdout

    commit = _run("rev-parse", "HEAD")
    branch = _run("rev-parse", "--abbrev-ref", "HEAD")
    porcelain = _run("status", "--porcelain")
    state: dict = {
        "available": commit is not None,
        "branch": None if branch is None else branch.strip(),
        "commit": None if commit is None else commit.strip(),
        "dirty": None,
        "modified_tracked": [],
        "untracked_count": None,
        "status_entry_count": None,
        "status_porcelain_sha256": None,
    }
    if porcelain is not None:
        lines = [line for line in porcelain.splitlines() if line.strip()]
        modified: list[str] = []
        untracked = 0
        for line in lines:
            if line.startswith("??"):
                untracked += 1
            else:
                modified.append(line[3:].strip())
        state.update(
            {
                "dirty": bool(lines),
                "modified_tracked": modified,
                "untracked_count": untracked,
                "status_entry_count": len(lines),
                "status_porcelain_sha256": hashlib.sha256(
                    porcelain.encode("utf-8")
                ).hexdigest(),
            }
        )
    return state


def build_reproducibility_record(
    config: ExperimentConfig,
    *,
    repo_root: str | Path,
    git_state: Mapping[str, Any] | None = None,
) -> dict:
    return {
        "schema": "vln.experiment.reproducibility.v1",
        "captured_at_utc": utc_now(),
        "config_sha256": config.config_sha256,
        "config_snapshot_file": "experiment_config.json",
        "code": dict(git_state or capture_git_state(repo_root)),
        "scenario": {
            "scenario_id": config.scenario.scenario_id,
            "scenario_config": str(config.scenario_config),
            "scenario_config_hash": config.scenario.config_hash,
            "start_node": config.scenario.start_node,
            "start_previous_node": config.scenario.start_previous_node,
            "spawn": dict(config.scenario.spawn),
            "target_bay": config.scenario.target_bay,
            "target_slot_node": config.scenario.target_slot_node,
            "parked_obstacle_bay": config.scenario.parked_obstacle_bay,
        },
        "model": {
            "endpoint": config.model_url,
            "max_new_tokens": config.max_new_tokens,
            "live_max_new_tokens": config.live_max_new_tokens,
            "live_binding_max_new_tokens": config.live_binding_max_new_tokens,
            "model_timeout_s": config.model_timeout_s,
            "live_timeout_s": config.live_timeout_s,
        },
        "carla": {
            "map_expected": config.map,
            "endpoint": f"{config.carla_host}:{config.carla_port}",
            "server_version": "unavailable_at_start",
            "client_version": "unavailable_at_start",
        },
        "runtime": {
            "python_executable": str(config.python_executable),
            "wrapper_python": sys.version,
            "kernel_host": str(config.kernel_host),
            "kernel_exec_timeout_ms": config.kernel_exec_timeout_ms,
            "runtime_observation": config.runtime_observation,
        },
        "memory": {
            "enabled": False,
            "configuration": "not_wired_in_current_production_entry",
        },
        "random_seed": "not_used_by_current_production_entry",
        "notes": [
            "The scenario spawn and target identity come from the referenced "
            "ParkingScenario; the experiment layer does not override them.",
            "The live scene snapshot records the scene that was actually "
            "observed, which can differ from the configured spawn.",
            "Identical configuration does not prove an identical CARLA world; "
            "compare the recorded scene snapshot and runtime observations.",
        ],
    }


def fill_carla_versions(record: dict, production_dir: Path) -> dict:
    snapshot = load_json(Path(production_dir) / "live_scene_snapshot.json", default=None)
    if not isinstance(snapshot, Mapping):
        return record
    world = snapshot.get("world_identity")
    if not isinstance(world, Mapping):
        return record
    carla = record.setdefault("carla", {})
    for key in ("server_version", "client_version", "carla_endpoint", "map_name"):
        if world.get(key) not in (None, ""):
            carla[key] = world[key]
    carla["snapshot_id"] = snapshot.get("snapshot_id")
    return record