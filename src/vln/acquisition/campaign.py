"""Turn the verified scene inventory into existing acquisition commands.

No second runtime is introduced:

* kernel scenes become a ``vln.experiment.campaign.v1`` document, validated by
  :class:`vln.experiment.config.ExperimentCampaign` and executed by
  ``scripts/ab03_06_experiment.py`` through :class:`ExperimentRunner`; every
  run creates exactly one Agent-Kernel session in the production entry;
* evidence-only scenes become CAP-17 ``cap17_02_03_02f_evidence_task.py``
  commands that archive stationary evidence and create no Kernel session or
  motion.

``build_acquisition_plan`` only prepares and resolves commands. It never
launches CARLA; real acquisition is CAP-18.01B.
"""

from __future__ import annotations

from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence

from vln.experiment.archive import ExperimentPaths
from vln.experiment.config import CAMPAIGN_CONFIG_SCHEMA, ExperimentCampaign
from vln.experiment.runner import build_production_command

from .scene_inventory import SceneInventory, SceneSpec

KERNEL_RUNNER = "cap130102_graph_parking"
EVIDENCE_RUNNER = "cap17_02_03_02f_evidence_task"
ACQUISITION_PLAN_SCHEMA = "vln.acquisition.plan.v1"
DEFAULT_KERNEL_OUTPUT_ROOT = "artifacts/cap-18-01/acquisition"
DEFAULT_EVIDENCE_OUTPUT_ROOT = "artifacts/cap-18-01/evidence"
DEFAULT_PLAN_ROOT = "artifacts/cap-18-01/plan"
DEFAULT_MAX_KERNEL_RUNS = 50


class AcquisitionPlanError(ValueError):
    """The inventory cannot produce a valid acquisition plan."""


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _repo_path(value: str | Path, repo_root: Path) -> Path:
    path = Path(value)
    return path if path.is_absolute() else (repo_root / path)


def _scenario_stem(value: str) -> str:
    return Path(value).stem


def _runtime_defaults(inventory: SceneInventory) -> dict:
    runtime = inventory.runtime
    required = (
        "python_executable",
        "kernel_host",
        "kernel_exec_timeout_ms",
        "carla_host",
        "carla_port",
        "model_url",
        "timeout_s",
    )
    missing = [name for name in required if runtime.get(name) in (None, "")]
    if missing:
        raise AcquisitionPlanError(
            "inventory.runtime is missing: " + ", ".join(missing)
        )
    supported_map = inventory.supported_maps[0]
    if supported_map not in {"UndergroundCarPark"}:
        raise AcquisitionPlanError(
            f"production entry does not support map {supported_map!r}"
        )
    defaults = {
        "python_executable": runtime["python_executable"],
        "kernel_host": runtime["kernel_host"],
        "kernel_exec_timeout_ms": runtime["kernel_exec_timeout_ms"],
        "carla_host": runtime["carla_host"],
        "carla_port": runtime["carla_port"],
        "map": supported_map,
        "model_url": runtime["model_url"],
        "timeout_s": runtime["timeout_s"],
        "runtime_observation": runtime.get("runtime_observation", "advisory"),
        "production_mode": runtime.get("production_mode", "declared"),
        "memory_enabled": bool(runtime.get("memory_enabled", False)),
    }
    for name in (
        "model_timeout_s",
        "live_timeout_s",
        "max_new_tokens",
        "live_max_new_tokens",
        "live_binding_max_new_tokens",
        "binding_recovery_max_views",
        "binding_recovery_min_vacant",
    ):
        if runtime.get(name) is not None:
            defaults[name] = runtime[name]
    return defaults


def _kernel_scenes(inventory: SceneInventory) -> list[SceneSpec]:
    return [
        scene
        for scene in inventory.scenes
        if scene.execution == "kernel"
        and scene.usable
        and scene.acquisition_ready
    ]


def build_kernel_campaign(
    inventory: SceneInventory,
    *,
    campaign_id: str,
    output_root: str | Path,
    max_runs: int = DEFAULT_MAX_KERNEL_RUNS,
    repo_root: str | Path | None = None,
) -> dict:
    """Build and validate the existing ``vln.experiment.campaign.v1`` input."""

    repo = (
        Path(repo_root).resolve()
        if repo_root is not None
        else Path(__file__).resolve().parents[3]
    )
    if type(max_runs) is not int or not 1 <= max_runs <= 50:
        raise AcquisitionPlanError("max_runs must be within [1, 50]")
    tasks: list[dict] = []
    total_runs = 0
    for scene in _kernel_scenes(inventory):
        repeat = int(scene.acquisition.get("repeat", 1))
        if not 1 <= repeat <= 20:
            raise AcquisitionPlanError(
                f"{scene.scene_key}: repeat must be within [1, 20]"
            )
        for scenario in scene.acquisition.get("scenario_configs") or ():
            tasks.append(
                {
                    "task_id": f"{scene.scene_key}-{_scenario_stem(str(scenario))}",
                    "scenario_config": str(scenario),
                    "repeat": repeat,
                    "tags": ["cap18-01", "kernel-acquisition", scene.bay_id],
                }
            )
            total_runs += repeat
    if not tasks:
        raise AcquisitionPlanError("inventory has no kernel acquisition scene")
    if total_runs > max_runs:
        raise AcquisitionPlanError(
            f"inventory plans {total_runs} kernel runs; max_kernel_runs={max_runs}"
        )
    payload = {
        "schema": CAMPAIGN_CONFIG_SCHEMA,
        "campaign_id": campaign_id,
        "output_root": str(_repo_path(output_root, repo)),
        "defaults": _runtime_defaults(inventory),
        "tasks": tasks,
        "notes": (
            "CAP-18.01 multi-scene kernel acquisition. Each task references a "
            "registered ParkingScenario and runs scripts/cap130102_graph_"
            "parking.py through the existing CampaignRunner: one Agent-Kernel "
            "session per run, no bypass, no threshold relaxation."
        ),
    }
    # The existing parser is the validator; no parallel schema is accepted.
    ExperimentCampaign.from_dict(payload, repo_root=repo)
    return payload


def resolve_kernel_commands(
    campaign_payload: Mapping[str, Any],
    *,
    repo_root: str | Path | None = None,
) -> list[dict]:
    """Resolve the production argv for each planned kernel experiment."""

    repo = (
        Path(repo_root).resolve()
        if repo_root is not None
        else Path(__file__).resolve().parents[3]
    )
    campaign = ExperimentCampaign.from_dict(campaign_payload, repo_root=repo)
    rows: list[dict] = []
    for task in campaign.tasks:
        repeat = int(task.config.repeat)
        for index in range(1, repeat + 1):
            experiment_id = f"exp-{task.task_id}-r{index:02d}"
            paths = ExperimentPaths(
                experiment_id=experiment_id,
                root=(task.config.output_root / experiment_id),
            )
            command = build_production_command(
                task.config,
                paths,
                experiment_id,
                repo_root=repo,
            )
            rows.append(
                {
                    "task_id": task.task_id,
                    "experiment_id": experiment_id,
                    "session_id": command.session_id,
                    "cwd": str(command.cwd),
                    "argv": list(command.argv),
                    "scene_bay": task.config.scenario.target_bay,
                    "scenario_config": str(task.config.scenario_config),
                    "production_mode": task.config.production_mode,
                    "kernel_session": "ONE_PER_RUN",
                    "preview": True,
                }
            )
    return rows


def derive_repeat_subset(
    campaign_payload: Mapping[str, Any],
    selections: Mapping[str, Sequence[int]],
    *,
    campaign_id: str,
    output_root: str | Path,
    phase_tag: str,
    repo_root: str | Path | None = None,
) -> dict:
    """Derive a campaign containing only selected repeat indices.

    The original campaign remains the source of truth: every selected repeat
    keeps its task's scenario config and tags, receives a unique task /
    experiment id, and is validated by the existing campaign parser. No
    scenario, pose or safety field is rewritten.
    """

    repo = (
        Path(repo_root).resolve()
        if repo_root is not None
        else Path(__file__).resolve().parents[3]
    )
    campaign = ExperimentCampaign.from_dict(campaign_payload, repo_root=repo)
    raw_tasks = {
        str(item["task_id"]): dict(item)
        for item in campaign_payload.get("tasks") or ()
    }
    unknown = sorted(set(selections) - set(raw_tasks))
    if unknown:
        raise AcquisitionPlanError(
            "unknown source task ids: " + ", ".join(unknown)
        )
    if not selections:
        raise AcquisitionPlanError("selections must not be empty")
    if not phase_tag or not phase_tag.replace("-", "").isalnum():
        raise AcquisitionPlanError("phase_tag must be alphanumeric/hyphen")

    repeat_by_task = {task.task_id: int(task.config.repeat) for task in campaign.tasks}
    derived_tasks: list[dict] = []
    seen: set[str] = set()
    for source_task_id, indices in selections.items():
        repeat = repeat_by_task[source_task_id]
        ordered = sorted(int(index) for index in indices)
        if not ordered:
            raise AcquisitionPlanError(
                f"{source_task_id}: at least one repeat index is required"
            )
        for index in ordered:
            if not 1 <= index <= repeat:
                raise AcquisitionPlanError(
                    f"{source_task_id}: repeat index {index} is outside "
                    f"1..{repeat}"
                )
            task_id = f"{source_task_id}-{phase_tag}-r{index:02d}"
            if task_id in seen:
                raise AcquisitionPlanError(f"duplicate derived task id {task_id}")
            seen.add(task_id)
            task = {
                key: value
                for key, value in raw_tasks[source_task_id].items()
                if key not in ("task_id", "experiment_id", "repeat")
            }
            tags = list(task.get("tags") or ())
            tags.extend(
                [
                    "cap18-01b",
                    phase_tag,
                    f"source_task:{source_task_id}",
                    f"source_repeat:r{index:02d}",
                ]
            )
            task.update(
                {
                    "task_id": task_id,
                    "experiment_id": task_id,
                    "repeat": 1,
                    "tags": list(dict.fromkeys(tags)),
                }
            )
            derived_tasks.append(task)
    if not derived_tasks:
        raise AcquisitionPlanError("derived campaign has no task")
    payload = {
        "schema": CAMPAIGN_CONFIG_SCHEMA,
        "campaign_id": campaign_id,
        "output_root": str(_repo_path(output_root, repo)),
        "defaults": dict(campaign_payload.get("defaults") or {}),
        "tasks": derived_tasks,
        "notes": (
            f"CAP-18.01B {phase_tag} subset derived from the CAP-18.01A "
            "executable campaign; one entry per original repeat index, all "
            "scenario and safety fields preserved. Plan only until executed."
        ),
    }
    ExperimentCampaign.from_dict(payload, repo_root=repo)
    return payload


def _evidence_scenes(inventory: SceneInventory) -> list[SceneSpec]:
    return [
        scene
        for scene in inventory.scenes
        if scene.execution == "evidence_only"
        and scene.usable
        and scene.acquisition_ready
    ]


def build_evidence_plan(
    inventory: SceneInventory,
    *,
    output_root: str | Path,
    repo_root: str | Path | None = None,
) -> list[dict]:
    """Resolve CAP-17 evidence-only observation tasks (no motion)."""

    repo = (
        Path(repo_root).resolve()
        if repo_root is not None
        else Path(__file__).resolve().parents[3]
    )
    runtime = inventory.runtime
    python = runtime.get("carla_evidence_python") or runtime.get(
        "python_executable"
    )
    if not python:
        raise AcquisitionPlanError(
            "inventory.runtime.carla_evidence_python is required for "
            "evidence-only acquisition"
        )
    script = repo / "scripts/cap17_02_03_02f_evidence_task.py"
    root = _repo_path(output_root, repo)
    rows: list[dict] = []
    for scene in _evidence_scenes(inventory):
        poses = scene.acquisition.get("start_poses") or ()
        request_types = scene.acquisition.get("request_types") or ()
        repeat = int(scene.acquisition.get("repeat", 1))
        max_new_tokens = int(scene.acquisition.get("max_new_tokens", 4096))
        timeout_s = float(scene.acquisition.get("timeout_s", 600.0))
        for pose in poses:
            for request_type in request_types:
                for index in range(1, repeat + 1):
                    task_id = (
                        f"{scene.scene_key}-{pose['pose_id']}-"
                        f"{str(request_type).lower()}-r{index:02d}"
                    )
                    task_dir = (
                        root
                        / scene.scene_key
                        / str(pose["pose_id"])
                        / str(request_type).lower()
                        / f"r{index:02d}"
                    )
                    argv = [
                        str(python),
                        str(script),
                        "--generate-live",
                        "--pose",
                        str(pose["x"]),
                        str(pose["y"]),
                        str(pose["yaw_deg"]),
                        "--request-type",
                        str(request_type),
                        "--out-dir",
                        str(task_dir),
                        "--lmdrive-python",
                        str(python),
                        "--max-new-tokens",
                        str(max_new_tokens),
                        "--timeout",
                        str(timeout_s),
                    ]
                    rows.append(
                        {
                            "task_id": task_id,
                            "scene_key": scene.scene_key,
                            "bay_id": scene.bay_id,
                            "pose": dict(pose),
                            "request_type": str(request_type),
                            "repeat_index": index,
                            "out_dir": str(task_dir),
                            "argv": argv,
                            "motion": "NONE",
                            "kernel_session": "ABSENT_BY_DESIGN",
                            "preview": True,
                        }
                    )
    return rows


def build_acquisition_plan(
    inventory: SceneInventory,
    *,
    campaign_id: str = "cap18-01-kernel-acquisition",
    kernel_output_root: str | Path = DEFAULT_KERNEL_OUTPUT_ROOT,
    evidence_output_root: str | Path = DEFAULT_EVIDENCE_OUTPUT_ROOT,
    plan_root: str | Path = DEFAULT_PLAN_ROOT,
    max_kernel_runs: int = DEFAULT_MAX_KERNEL_RUNS,
    repo_root: str | Path | None = None,
) -> dict:
    """Prepare the full kernel + evidence acquisition plan (dry, no launch)."""

    repo = (
        Path(repo_root).resolve()
        if repo_root is not None
        else Path(__file__).resolve().parents[3]
    )
    campaign = build_kernel_campaign(
        inventory,
        campaign_id=campaign_id,
        output_root=kernel_output_root,
        max_runs=max_kernel_runs,
        repo_root=repo,
    )
    kernel_commands = resolve_kernel_commands(campaign, repo_root=repo)
    evidence_tasks = build_evidence_plan(
        inventory, output_root=evidence_output_root, repo_root=repo
    )
    campaign_path = (
        _repo_path(plan_root, repo) / "executable_campaign.json"
    ).resolve()
    kernel_runner_argv = [
        str(inventory.runtime.get("python_executable") or "python3"),
        str(repo / "scripts/ab03_06_experiment.py"),
        "run",
        "--campaign",
        str(campaign_path),
    ]
    kernel_scenes = sorted(
        {row["scene_bay"] for row in kernel_commands}
    )
    evidence_scenes = sorted(
        {row["scene_key"] for row in evidence_tasks}
    )
    return {
        "schema": ACQUISITION_PLAN_SCHEMA,
        "inventory_id": inventory.inventory_id,
        "created_at_utc": _utc_now(),
        "kernel_campaign": campaign,
        "kernel_commands": kernel_commands,
        "kernel_runner_argv": kernel_runner_argv,
        "evidence_tasks": evidence_tasks,
        "summary": {
            "kernel_task_count": len(campaign["tasks"]),
            "kernel_episode_count": len(kernel_commands),
            "evidence_episode_count": len(evidence_tasks),
            "total_episode_count": len(kernel_commands) + len(evidence_tasks),
            "kernel_scenes": kernel_scenes,
            "evidence_scenes": evidence_scenes,
            "kernel_runner": KERNEL_RUNNER,
            "evidence_runner": EVIDENCE_RUNNER,
            "motion_in_this_task": "NONE",
            "kernel_session_in_this_task": "ABSENT_BY_DESIGN",
            "note": (
                "plan only; CAP-18.01A launches no CARLA run. CAP-18.01B "
                "executes kernel_runner_argv and the evidence tasks."
            ),
        },
    }


__all__ = [
    "ACQUISITION_PLAN_SCHEMA",
    "DEFAULT_EVIDENCE_OUTPUT_ROOT",
    "DEFAULT_KERNEL_OUTPUT_ROOT",
    "DEFAULT_MAX_KERNEL_RUNS",
    "DEFAULT_PLAN_ROOT",
    "EVIDENCE_RUNNER",
    "KERNEL_RUNNER",
    "AcquisitionPlanError",
    "build_acquisition_plan",
    "build_evidence_plan",
    "build_kernel_campaign",
    "derive_repeat_subset",
    "resolve_kernel_commands",
]