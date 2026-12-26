"""AB-03-06 unified experiment runner.

This module orchestrates the existing production entry
(``scripts/cap130102_graph_parking.py --live-planning``). It creates no second
runtime, no second Kernel session and no direct CARLA control path: the child
process still owns the single Agent-Kernel session and every motion
authorization. The wrapper only prepares the configuration, launches the
process, and archives whatever the production chain recorded.
"""

from __future__ import annotations

import os
import signal
import subprocess
import time
import traceback
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping, Protocol

from .archive import (
    CAMPAIGN_SUMMARY_SCHEMA,
    ExperimentPaths,
    build_artifact_manifest,
    build_reproducibility_record,
    capture_git_state,
    fill_carla_versions,
    load_json,
    utc_now,
    write_json_atomic,
)
from .classify import classify_run
from .config import REPO_ROOT, ExperimentCampaign, ExperimentConfig
from .episode import build_episode, write_episode
from .report import build_episode_report, write_episode_report, write_experiment_summary

__all__ = [
    "CampaignRunner",
    "ExperimentRun",
    "ExperimentRunner",
    "InvocationOutcome",
    "ProductionCommand",
    "ProductionRunRequest",
    "SubprocessInvoker",
    "build_production_command",
]

PRODUCTION_SCRIPT = Path("scripts/cap130102_graph_parking.py")


@dataclass(frozen=True)
class ProductionCommand:
    argv: tuple[str, ...]
    cwd: Path
    session_id: str

    def to_dict(self) -> dict:
        return {
            "argv": list(self.argv),
            "cwd": str(self.cwd),
            "session_id": self.session_id,
            "production_script": str(PRODUCTION_SCRIPT),
            "semantic_note": (
                "the production script creates the single Agent-Kernel session; "
                "the experiment wrapper never calls a motion function directly"
            ),
        }


@dataclass(frozen=True)
class ProductionRunRequest:
    config: ExperimentConfig
    paths: ExperimentPaths
    command: ProductionCommand
    timeout_s: float
    env: Mapping[str, str]


@dataclass(frozen=True)
class InvocationOutcome:
    exit_code: int | None
    timed_out: bool = False
    cancelled: bool = False
    process_error: str | None = None
    duration_s: float = 0.0


@dataclass(frozen=True)
class ExperimentRun:
    paths: ExperimentPaths
    episode: Mapping[str, Any]

    @property
    def experiment_id(self) -> str:
        return str(self.episode["experiment_id"])

    @property
    def episode_id(self) -> str:
        return str(self.episode["episode_id"])

    @property
    def task_id(self) -> str | None:
        identity = self.episode.get("identity")
        return identity.get("task_id") if isinstance(identity, Mapping) else None

    @property
    def terminal_state(self) -> str:
        return str(self.episode["terminal_state"])

    @property
    def parking_completed(self) -> bool:
        return self.episode.get("parking_completed") is True


class ProductionInvoker(Protocol):
    def invoke(self, request: ProductionRunRequest) -> InvocationOutcome: ...


def build_production_command(
    config: ExperimentConfig,
    paths: ExperimentPaths,
    session_id: str,
    *,
    repo_root: str | Path = REPO_ROOT,
) -> ProductionCommand:
    root = Path(repo_root).resolve()
    argv = [
        str(config.python_executable),
        str(root / PRODUCTION_SCRIPT),
        "--host",
        config.carla_host,
        "--port",
        str(config.carla_port),
        "--kernel-host",
        str(config.kernel_host),
        "--kernel-exec-timeout-ms",
        str(config.kernel_exec_timeout_ms),
        "--python",
        str(config.python_executable),
        "--output-dir",
        str(paths.production),
        "--session-id",
        session_id,
        "--scenario-config",
        str(config.scenario_config),
        "--instruction",
        config.instruction,
        "--runtime-observation",
        config.runtime_observation,
        "--model-timeout",
        str(config.model_timeout_s),
        "--live-timeout",
        str(config.live_timeout_s),
        "--max-new-tokens",
        str(config.max_new_tokens),
        "--live-max-new-tokens",
        str(config.live_max_new_tokens),
        "--live-binding-max-new-tokens",
        str(config.live_binding_max_new_tokens),
        "--live-model-url",
        config.model_url,
        "--binding-recovery-max-views",
        str(config.binding_recovery_max_views),
        "--binding-recovery-min-vacant",
        str(config.binding_recovery_min_vacant),
    ]
    # ``live_planning`` adds the live occupancy grounding + candidate
    # Entry-clearance gate; ``declared`` omits it and runs the canonical
    # CAP-13-01-02 declared graph. Both are the same production entry.
    if config.production_mode == "live_planning":
        argv.insert(argv.index("--runtime-observation"), "--live-planning")
    return ProductionCommand(argv=tuple(argv), cwd=root, session_id=session_id)


class SubprocessInvoker:
    """Launch the production entry in its own process group."""

    def __init__(self, *, terminate_grace_s: float = 10.0) -> None:
        self.terminate_grace_s = terminate_grace_s

    def invoke(self, request: ProductionRunRequest) -> InvocationOutcome:
        started = time.monotonic()
        env = dict(request.env)
        request.paths.stdout.parent.mkdir(parents=True, exist_ok=True)
        try:
            with request.paths.stdout.open("w", encoding="utf-8") as stdout, request.paths.stderr.open(
                "w", encoding="utf-8"
            ) as stderr:
                process = subprocess.Popen(
                    list(request.command.argv),
                    cwd=str(request.command.cwd),
                    env=env,
                    stdin=subprocess.DEVNULL,
                    stdout=stdout,
                    stderr=stderr,
                    text=True,
                    start_new_session=True,
                )
                request.paths.write_status(
                    {
                        "state": "RUNNING",
                        "phase": "production_process_started",
                        "pid": process.pid,
                        "session_id": request.command.session_id,
                    }
                )
                try:
                    exit_code = process.wait(timeout=request.timeout_s)
                    return InvocationOutcome(
                        exit_code=exit_code,
                        duration_s=round(time.monotonic() - started, 3),
                    )
                except subprocess.TimeoutExpired:
                    self._terminate(process)
                    return InvocationOutcome(
                        exit_code=process.poll(),
                        timed_out=True,
                        duration_s=round(time.monotonic() - started, 3),
                    )
                except KeyboardInterrupt:
                    self._terminate(process)
                    return InvocationOutcome(
                        exit_code=process.poll(),
                        cancelled=True,
                        duration_s=round(time.monotonic() - started, 3),
                    )
        except OSError as error:
            return InvocationOutcome(
                exit_code=None,
                process_error=f"{type(error).__name__}: {error}",
                duration_s=round(time.monotonic() - started, 3),
            )

    def _terminate(self, process: subprocess.Popen) -> None:
        if process.poll() is not None:
            return
        self._signal_group(process, signal.SIGINT)
        if self._wait(process, self.terminate_grace_s):
            return
        self._signal_group(process, signal.SIGTERM)
        if self._wait(process, 3.0):
            return
        self._signal_group(process, signal.SIGKILL)
        self._wait(process, 3.0)

    @staticmethod
    def _signal_group(process: subprocess.Popen, sig: signal.Signals) -> None:
        try:
            os.killpg(os.getpgid(process.pid), sig)
        except (ProcessLookupError, PermissionError, OSError):
            try:
                process.send_signal(sig)
            except (ProcessLookupError, OSError):
                pass

    @staticmethod
    def _wait(process: subprocess.Popen, timeout_s: float) -> bool:
        try:
            process.wait(timeout=timeout_s)
            return True
        except subprocess.TimeoutExpired:
            return False
        except KeyboardInterrupt:
            return process.poll() is not None


class ExperimentRunner:
    def __init__(
        self,
        config: ExperimentConfig,
        *,
        repo_root: str | Path = REPO_ROOT,
        invoker: ProductionInvoker | None = None,
        task_id: str | None = None,
    ) -> None:
        self.config = config
        self.repo_root = Path(repo_root).resolve()
        self.invoker = invoker or SubprocessInvoker()
        self.task_id = task_id or config.scenario.scenario_id

    def run_all(self) -> tuple[ExperimentRun, ...]:
        runs: list[ExperimentRun] = []
        for experiment_id in self.config.experiment_ids():
            runs.append(self.run_one(experiment_id))
        self.write_summary()
        return tuple(runs)

    def run_one(self, experiment_id: str) -> ExperimentRun:
        paths = ExperimentPaths(
            experiment_id=experiment_id,
            root=(self.config.output_root / experiment_id).resolve(),
        ).reserve()
        started_utc = utc_now()
        started = time.monotonic()

        write_json_atomic(paths.config_snapshot, self.config.to_snapshot())
        reproducibility = build_reproducibility_record(
            self.config,
            repo_root=self.repo_root,
            git_state=capture_git_state(self.repo_root),
        )
        write_json_atomic(paths.reproducibility, reproducibility)
        paths.write_status({"state": "LAUNCHING", "phase": "preflight"})

        preflight_problems = self._preflight_problems()
        result: Mapping[str, Any] | None = None
        result_available = False
        parse_error: str | None = None
        invocation = InvocationOutcome(exit_code=None)
        if not preflight_problems:
            command = build_production_command(
                self.config, paths, experiment_id, repo_root=self.repo_root
            )
            write_json_atomic(paths.command, command.to_dict())
            request = ProductionRunRequest(
                config=self.config,
                paths=paths,
                command=command,
                timeout_s=self.config.timeout_s,
                env=self._child_env(),
            )
            try:
                invocation = self.invoker.invoke(request)
            except KeyboardInterrupt:
                invocation = InvocationOutcome(exit_code=None, cancelled=True)
            except Exception as error:  # noqa: BLE001 - must still archive
                invocation = InvocationOutcome(
                    exit_code=None,
                    process_error=f"{type(error).__name__}: {error}\n{traceback.format_exc()}",
                    duration_s=round(time.monotonic() - started, 3),
                )
            result_path = paths.production / "result.json"
            if result_path.is_file():
                loaded = load_json(result_path, default=None)
                if isinstance(loaded, Mapping):
                    result = loaded
                    result_available = True
                else:
                    parse_error = "production result.json exists but is not valid JSON"
            elif invocation.process_error is None and not invocation.timed_out and not invocation.cancelled:
                parse_error = "the production entry exited without writing result.json"
        else:
            write_json_atomic(
                paths.command,
                {
                    "argv": [],
                    "cwd": str(self.repo_root),
                    "session_id": experiment_id,
                    "preflight_problems": list(preflight_problems),
                },
            )

        duration_s = round(time.monotonic() - started, 3)
        process_error = invocation.process_error or parse_error
        try:
            classification = classify_run(
                result=result,
                experiment_root=paths.root,
                production_dir=paths.production,
                exit_code=invocation.exit_code,
                timed_out=invocation.timed_out,
                cancelled=invocation.cancelled,
                process_error=process_error,
                preflight_problems=preflight_problems,
                wall_duration_s=duration_s,
                timeout_s=self.config.timeout_s,
            )
        except Exception as error:  # noqa: BLE001 - the episode must still exist
            classification = classify_run(
                result=None,
                experiment_root=paths.root,
                production_dir=paths.production,
                exit_code=invocation.exit_code,
                timed_out=invocation.timed_out,
                cancelled=invocation.cancelled,
                process_error=(
                    "experiment classification failed: "
                    f"{type(error).__name__}: {error}"
                ),
                preflight_problems=(),
                wall_duration_s=duration_s,
                timeout_s=self.config.timeout_s,
            )
        reproducibility = fill_carla_versions(reproducibility, paths.production)
        write_json_atomic(paths.reproducibility, reproducibility)
        finished_utc = utc_now()
        episode = build_episode(
            config=self.config,
            experiment_id=experiment_id,
            task_id=self.task_id,
            paths=paths,
            classification=classification,
            reproducibility=reproducibility,
            started_utc=started_utc,
            finished_utc=finished_utc,
            duration_s=duration_s,
            result_available=result_available,
        )
        # CAP-LEARN-05-WP1: episode archiving is the learning-side record of
        # an already-finished production run. A persistence failure must be
        # diagnosed and recorded, never propagated: aborting here would let
        # an archival problem kill the remaining experiments of a campaign
        # after their parking runs had already completed.
        episode_archive_error: str | None = None
        try:
            write_episode(paths, episode)
        except Exception as error:  # noqa: BLE001 - parking outcome already final
            episode_archive_error = f"{type(error).__name__}: {error}"
        report_error: str | None = None
        try:
            write_episode_report(paths, episode)
        except Exception as error:  # noqa: BLE001 - episode persistence wins
            report_error = f"{type(error).__name__}: {error}"
        paths.write_status(
            {
                "state": "FINISHED",
                "phase": "archived",
                "terminal_state": classification.terminal_state,
                "termination_stage": classification.termination.get("stage"),
                "termination_reason": classification.termination.get("reason"),
                "duration_s": duration_s,
                "episode_archive_error": episode_archive_error,
                "report_error": report_error,
            }
        )
        manifest_error: str | None = None
        try:
            manifest = build_artifact_manifest(paths.root, exclude=(paths.manifest,))
            write_json_atomic(paths.manifest, manifest)
        except Exception as error:  # noqa: BLE001
            manifest_error = f"{type(error).__name__}: {error}"
            paths.write_status(
                {
                    "state": "FINISHED",
                    "phase": "archived",
                    "terminal_state": classification.terminal_state,
                    "episode_archive_error": episode_archive_error,
                    "report_error": report_error,
                    "manifest_error": manifest_error,
                }
            )
        return ExperimentRun(paths=paths, episode=episode)

    def write_summary(self) -> Path:
        return write_experiment_summary(self.config.output_root)

    def _preflight_problems(self) -> tuple[str, ...]:
        problems = list(self.config.preflight_problems())
        script = self.repo_root / PRODUCTION_SCRIPT
        if not script.is_file():
            problems.append(f"production entry not found: {script}")
        return tuple(problems)

    @staticmethod
    def _child_env() -> dict[str, str]:
        env = os.environ.copy()
        env["PYTHONUNBUFFERED"] = "1"
        return env


class CampaignRunner:
    """Run several configurable acquisition tasks through ``ExperimentRunner``.

    The campaign adds task identity and a shared output root only. Every run is
    still performed by the existing experiment runner, which launches the
    existing production entry with one Agent-Kernel session. No task bypasses
    the production authorization or stage chain.
    """

    def __init__(
        self,
        campaign: ExperimentCampaign,
        *,
        repo_root: str | Path = REPO_ROOT,
        invoker: ProductionInvoker | None = None,
    ) -> None:
        self.campaign = campaign
        self.repo_root = Path(repo_root).resolve()
        self.invoker = invoker

    def run_all(self) -> tuple[ExperimentRun, ...]:
        runs: list[ExperimentRun] = []
        for task in self.campaign.tasks:
            runner = ExperimentRunner(
                task.config,
                repo_root=self.repo_root,
                invoker=self.invoker,
                task_id=task.task_id,
            )
            runs.extend(runner.run_all())
        self.write_summary(tuple(runs))
        return tuple(runs)

    def write_summary(self, runs: tuple[ExperimentRun, ...]) -> Path:
        task_rows = []
        for task in self.campaign.tasks:
            task_runs = [run for run in runs if run.task_id == task.task_id]
            task_rows.append(
                {
                    "task_id": task.task_id,
                    "scenario_id": task.config.scenario.scenario_id,
                    "scenario_config": str(task.config.scenario_config),
                    "scenario_config_hash": task.config.scenario.config_hash,
                    "target_bay": task.config.scenario.target_bay,
                    "target_slot_node": task.config.scenario.target_slot_node,
                    "start_node": task.config.scenario.start_node,
                    "experiment_ids": [run.experiment_id for run in task_runs],
                    "episode_ids": [run.episode_id for run in task_runs],
                    "episode_paths": [str(run.paths.episode) for run in task_runs],
                    "terminal_states": [run.terminal_state for run in task_runs],
                    "parking_completed": [run.parking_completed for run in task_runs],
                    "learning_evidence_roots": [
                        str(run.paths.root) for run in task_runs
                    ],
                }
            )
        summary = {
            "schema": CAMPAIGN_SUMMARY_SCHEMA,
            "campaign_id": self.campaign.campaign_id,
            "created_at_utc": utc_now(),
            "output_root": str(self.campaign.output_root),
            "learning_ingest_root": str(self.campaign.learning_ingest_root),
            "task_count": len(self.campaign.tasks),
            "run_count": len(runs),
            "tasks": task_rows,
            "runs": [
                {
                    "task_id": run.task_id,
                    "experiment_id": run.experiment_id,
                    "episode_id": run.episode_id,
                    "episode_path": str(run.paths.episode),
                    "production_dir": str(run.paths.production),
                    "terminal_state": run.terminal_state,
                    "parking_completed": run.parking_completed,
                }
                for run in runs
            ],
            "note": (
                "learning_ingest_root is scanned recursively for entry/result.json "
                "by the existing trajectory-learning ingest; production evidence "
                "is referenced in place and never copied"
            ),
        }
        return write_json_atomic(
            self.campaign.output_root / "campaign_summary.json", summary
        )