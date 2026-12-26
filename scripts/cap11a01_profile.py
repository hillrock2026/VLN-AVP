#!/usr/bin/env python3
"""M1-VLN-AVP-CAP-11A: repeated real CARLA parking profiling campaign.

This is an experiment harness, not a task runtime. Every iteration executes the
existing Session-centric live driver as a child process, with a fresh CARLA
world reset and a fresh Agent-Kernel Session. All motion still passes through
the existing Kernel authorization and CARLA execution bridge.

The harness only adds observation: GPU sampling, trace correlation ids, run
classification and raw evidence. It never supplies a model answer, route or
trajectory, and it never retries a failed run.

Run with the CARLA Python interpreter:
  /home/gaosong/workspace/.venv-carla010/bin/python scripts/cap11a01_profile.py
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = REPO_ROOT / "scripts"
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import carla  # noqa: E402

import cap10a01_benchmark as bench  # noqa: E402

DEFAULT_MANIFEST = REPO_ROOT / "configs" / "cap10a01_scenarios.json"
DEFAULT_OUTPUT = REPO_ROOT / "docs" / "evidence" / "vln-avp-cap-11a"
DEFAULT_PYTHON = Path("/home/gaosong/workspace/.venv-carla010/bin/python")
DEFAULT_KERNEL_HOST = Path(
    "/home/gaosong/workspace/Agentic_Program/m1-cap08b02-build/kernel_host"
)
DEFAULT_SCENARIO = "S1_w6_reference"
LIVE_DRIVER = REPO_ROOT / "scripts" / "carla_cap08c02_live_parking.py"
GPU_SAMPLER = REPO_ROOT / "scripts" / "benchmarks" / "sample_gpu.py"


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _write_json(path: Path, payload: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2, allow_nan=False),
        encoding="utf-8",
    )


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _git_state() -> dict:
    def _run(*args: str) -> str:
        try:
            completed = subprocess.run(
                ["git", *args],
                cwd=str(REPO_ROOT),
                capture_output=True,
                text=True,
                check=False,
                timeout=10,
            )
            return completed.stdout.strip()
        except Exception as error:
            return f"<error {type(error).__name__}: {error}>"

    return {
        "branch": _run("branch", "--show-current"),
        "head": _run("rev-parse", "HEAD"),
        "status_short": _run("status", "--short"),
    }


def _environment(
    kernel_host: Path, python: str, run_dir: Path, live_driver: Path
) -> dict:
    sample_path = run_dir / "environment_gpu.jsonl"
    subprocess.run(
        [
            python,
            str(GPU_SAMPLER),
            "--output",
            str(sample_path),
            "--once",
            "--run-id",
            "environment",
        ],
        cwd=str(REPO_ROOT),
        check=False,
        timeout=30,
    )
    sample = None
    if sample_path.is_file():
        lines = [
            json.loads(line)
            for line in sample_path.read_text(encoding="utf-8").splitlines()
            if line.strip()
        ]
        sample = next(
            (item for item in lines if item.get("record_type") == "sample"),
            None,
        )
    return {
        "schema": "vln.cap11a.environment.v1",
        "captured_utc": _utc_now(),
        "git": _git_state(),
        "python": python,
        "python_version": subprocess.run(
            [python, "--version"], capture_output=True, text=True, check=False
        ).stdout.strip(),
        "kernel_host": {
            "path": str(kernel_host),
            "sha256": _sha256_file(kernel_host),
            "size": kernel_host.stat().st_size,
            "mtime": datetime.fromtimestamp(
                kernel_host.stat().st_mtime, tz=timezone.utc
            ).isoformat(),
        },
        "live_driver": {
            "path": str(live_driver),
            "sha256": _sha256_file(live_driver),
        },
        "gpu_sample": sample,
        "carla": {
            "server_version": subprocess.run(
                [
                    python,
                    "-c",
                    "import carla;c=carla.Client('127.0.0.1',2000);"
                    "print(c.get_server_version())",
                ],
                capture_output=True,
                text=True,
                check=False,
                timeout=30,
            ).stdout.strip()
        },
    }


def _taichu_pid() -> int | None:
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        try:
            cmdline = (entry / "cmdline").read_bytes().replace(b"\0", b" ").decode(
                "utf-8", "replace"
            )
        except OSError:
            continue
        if "server.py" not in cmdline or "python" not in cmdline:
            continue
        try:
            cwd = os.readlink(entry / "cwd")
        except OSError:
            cwd = ""
        if "taichu" in cwd or "vln-zdtaichu" in cmdline:
            try:
                return int(entry.name)
            except ValueError:
                continue
    return None


def _command(
    *,
    python: str,
    live_driver: Path,
    shim: Path | None,
    head_compat: bool,
    kernel_host: Path,
    run_dir: Path,
    scenario_path: Path,
    session_id: str,
    experiment_group: str,
    memory_db: str | None,
) -> list[str]:
    live_args = [
        "--host",
        "127.0.0.1",
        "--port",
        "2000",
        "--kernel-host",
        str(kernel_host),
        "--output-dir",
        str(run_dir),
        "--session-id",
        session_id,
        "--python",
        python,
        "--max-new-tokens",
        "4096",
        "--model-timeout",
        "240.0",
        "--enable-thinking",
        "--kernel-exec-timeout-ms",
        "180000",
    ]
    if not head_compat:
        live_args.extend(
            [
                "--scenario-config",
                str(scenario_path),
                "--experiment-group",
                experiment_group,
            ]
        )
    if memory_db and not head_compat:
        live_args.extend(["--memory-enabled", "--memory-db", memory_db])
    if shim is not None:
        return [python, str(shim), "--", *live_args]
    return [python, str(live_driver), *live_args]


def _run_one(
    *,
    client,
    scenario,
    output_root: Path,
    kernel_host: Path,
    python: str,
    live_driver: Path,
    shim: Path | None,
    head_compat: bool,
    timeout_s: float,
    run_index: int,
    gpu_interval: float,
    experiment_group: str,
    memory_db: str | None,
) -> dict:
    run_id = f"cap11a-01-{scenario.scenario_id}-r{run_index:02d}"
    run_dir = output_root / f"run_{run_index:02d}"
    run_dir.mkdir(parents=True, exist_ok=True)
    scenario_path = run_dir / "scenario_config.json"
    _write_json(scenario_path, scenario.to_dict())
    reset = bench._reset_world(client, run_dir, scenario.scenario_id)
    session_id = f"cap11a-01-s1-r{run_index:02d}"
    trace_path = run_dir / "trace.jsonl"
    gpu_path = run_dir / "gpu_samples.jsonl"
    command = _command(
        python=python,
        live_driver=live_driver,
        shim=shim,
        head_compat=head_compat,
        kernel_host=kernel_host,
        run_dir=run_dir,
        scenario_path=scenario_path,
        session_id=session_id,
        experiment_group=experiment_group,
        memory_db=memory_db,
    )
    env = os.environ.copy()
    env["PYTHONPATH"] = str(REPO_ROOT / "src") + os.pathsep + str(SCRIPTS)
    env["VLN_TRACE_PATH"] = str(trace_path)
    env["VLN_TRACE_ID"] = run_id
    env["VLN_TRACE_SESSION_ID"] = session_id
    env["VLN_TRACE_ENABLED"] = "1"
    sampler_command = [
        python,
        str(GPU_SAMPLER),
        "--output",
        str(gpu_path),
        "--interval",
        str(gpu_interval),
        "--run-id",
        run_id,
    ]
    taichu_pid = _taichu_pid()
    if taichu_pid is not None:
        sampler_command.extend(["--taichu-pid", str(taichu_pid)])
    sampler = subprocess.Popen(
        sampler_command,
        cwd=str(REPO_ROOT),
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    time.sleep(0.2)
    log_path = run_dir / "run.log"
    process_error = None
    started = time.monotonic()
    try:
        with log_path.open("w", encoding="utf-8") as log:
            completed = subprocess.run(
                command,
                cwd=str(REPO_ROOT),
                env=env,
                stdout=log,
                stderr=subprocess.STDOUT,
                text=True,
                timeout=timeout_s,
            )
        exit_code = completed.returncode
    except subprocess.TimeoutExpired:
        exit_code = None
        process_error = f"live parking run timed out after {timeout_s} s"
    except Exception as error:
        exit_code = None
        process_error = f"{type(error).__name__}: {error}"
    elapsed = round(time.monotonic() - started, 3)
    sampler.terminate()
    try:
        sampler.wait(timeout=10)
    except subprocess.TimeoutExpired:
        sampler.kill()
        sampler.wait(timeout=5)
    after = bench._world_snapshot(client.get_world())
    result = None
    result_path = run_dir / "result.json"
    if result_path.is_file():
        try:
            result = json.loads(result_path.read_text(encoding="utf-8"))
        except ValueError as error:
            process_error = f"result.json is not valid JSON: {error}"
    metrics = (
        bench._metrics(result, scenario, run_dir, exit_code)
        if result is not None
        else {
            "scenario_id": scenario.scenario_id,
            "scenario_config_hash": scenario.config_hash,
            "session_id": session_id,
            "exit_code": exit_code,
            "result_status": None,
            "target_bay": scenario.target_bay,
            "target_slot_node": scenario.target_slot_node,
            "start_node": scenario.start_node,
            "elapsed_s": elapsed,
        }
    )
    status, reasons = bench._classify(metrics, result, process_error)
    summary = {
        "schema": "vln.cap11a.run.v1",
        "run_id": run_id,
        "scenario_id": scenario.scenario_id,
        "session_id": session_id,
        "status": status,
        "reasons": reasons,
        "process_error": process_error,
        "exit_code": exit_code,
        "elapsed_s": elapsed,
        "experiment_group": experiment_group,
        "memory_db": memory_db,
        "scenario": scenario.to_dict(),
        "scenario_config_hash": scenario.config_hash,
        "world_reset": reset,
        "world_after_run": after,
        "trace_path": str(trace_path) if trace_path.is_file() else None,
        "trace_bytes": trace_path.stat().st_size if trace_path.is_file() else None,
        "gpu_samples_path": str(gpu_path) if gpu_path.is_file() else None,
        "bridge_log": str(run_dir / "planner_bridge_stderr.log"),
        "metrics": metrics,
        "result_path": str(result_path) if result_path.is_file() else None,
        "command": command,
        "trace_env": {
            "VLN_TRACE_PATH": str(trace_path),
            "VLN_TRACE_ID": run_id,
            "VLN_TRACE_SESSION_ID": session_id,
        },
    }
    _write_json(run_dir / "run_summary.json", summary)
    if result is not None:
        bench._write_run_evidence(run_dir, result)
    return summary


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", default=str(DEFAULT_MANIFEST))
    parser.add_argument("--scenario", default=DEFAULT_SCENARIO)
    parser.add_argument("--output-root", default=str(DEFAULT_OUTPUT))
    parser.add_argument("--kernel-host", default=str(DEFAULT_KERNEL_HOST))
    parser.add_argument("--python", default=str(DEFAULT_PYTHON))
    parser.add_argument("--live-driver", default=str(LIVE_DRIVER))
    parser.add_argument("--shim", default=None)
    parser.add_argument(
        "--head-compat",
        action="store_true",
        help="omit scenario/experiment flags for the pre-CAP-10A live driver",
    )
    parser.add_argument("--repeats", type=int, default=5)
    parser.add_argument("--start-index", type=int, default=1)
    parser.add_argument("--timeout", type=float, default=1500.0)
    parser.add_argument("--gpu-interval", type=float, default=1.0)
    parser.add_argument("--experiment-group", default="baseline")
    parser.add_argument("--memory-db", default=None)
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args(argv)

    if args.repeats < 1:
        raise SystemExit("--repeats must be >= 1")
    if args.start_index < 1:
        raise SystemExit("--start-index must be >= 1")
    if args.experiment_group == "memory_assisted" and not args.memory_db:
        raise SystemExit("--experiment-group memory_assisted requires --memory-db")
    if args.experiment_group == "baseline" and args.memory_db:
        raise SystemExit("baseline group cannot pass --memory-db")
    kernel_host = Path(args.kernel_host).resolve()
    python = os.path.abspath(args.python)
    live_driver = Path(args.live_driver).resolve()
    shim = None if args.shim is None else Path(args.shim).resolve()
    if not kernel_host.is_file() or not os.access(kernel_host, os.X_OK):
        raise SystemExit(f"--kernel-host is not executable: {kernel_host}")
    if not Path(python).is_file():
        raise SystemExit(f"--python is not a file: {python}")
    if not live_driver.is_file():
        raise SystemExit(f"--live-driver is not a file: {live_driver}")
    if shim is not None and not shim.is_file():
        raise SystemExit(f"--shim is not a file: {shim}")
    scenarios = {
        item.scenario_id: item
        for item in bench.load_scenario_manifest(Path(args.manifest))
    }
    if args.scenario not in scenarios:
        raise SystemExit(f"unknown scenario: {args.scenario}")
    scenario = scenarios[args.scenario]
    output_root = Path(os.path.abspath(args.output_root))
    output_root.mkdir(parents=True, exist_ok=True)

    if args.dry_run:
        print(
            json.dumps(
                {
                    "scenario": scenario.to_dict(),
                    "repeats": args.repeats,
                    "kernel_host": str(kernel_host),
                    "python": python,
                    "live_driver": str(live_driver),
                    "shim": None if shim is None else str(shim),
                    "head_compat": bool(args.head_compat),
                    "output_root": str(output_root),
                },
                ensure_ascii=False,
                indent=2,
            )
        )
        return 0

    environment = _environment(kernel_host, python, output_root, live_driver)
    _write_json(output_root / "environment.json", environment)
    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(30.0)
    runs = []
    started = _utc_now()
    for run_index in range(
        args.start_index, args.start_index + args.repeats
    ):
        summary = _run_one(
            client=client,
            scenario=scenario,
            output_root=output_root,
            kernel_host=kernel_host,
            python=python,
            live_driver=live_driver,
            shim=shim,
            head_compat=bool(args.head_compat),
            timeout_s=args.timeout,
            run_index=run_index,
            gpu_interval=args.gpu_interval,
            experiment_group=args.experiment_group,
            memory_db=args.memory_db,
        )
        runs.append(summary)
        print(
            json.dumps(
                {
                    "run_id": summary["run_id"],
                    "status": summary["status"],
                    "elapsed_s": summary["elapsed_s"],
                    "parking_completed": summary["metrics"].get(
                        "parking_completed"
                    ),
                    "first_failure_stage": summary["metrics"].get(
                        "first_failure_stage"
                    ),
                },
                ensure_ascii=False,
            ),
            flush=True,
        )
        if summary["status"] == "INFRASTRUCTURE_ERROR":
            # CARLA or the process layer is broken; more runs would only
            # manufacture identical infrastructure failures.
            break
    all_runs = []
    for summary_path in sorted(output_root.glob("run_*/run_summary.json")):
        try:
            all_runs.append(json.loads(summary_path.read_text(encoding="utf-8")))
        except (OSError, ValueError):
            continue
    all_runs.sort(key=lambda item: str(item.get("run_id")))
    campaign = {
        "schema": "vln.cap11a.campaign.v1",
        "started_utc": started,
        "finished_utc": _utc_now(),
        "scenario": scenario.to_dict(),
        "scenario_id": scenario.scenario_id,
        "kernel_host": str(kernel_host),
        "python": python,
        "live_driver": str(live_driver),
        "shim": None if shim is None else str(shim),
        "experiment_group": args.experiment_group,
        "memory_db": args.memory_db,
        "planned_repeats": max(
            args.start_index + args.repeats - 1, len(all_runs)
        ),
        "executed_repeats": len(all_runs),
        "runs": all_runs,
        "status_counts": {
            status: sum(1 for run in all_runs if run["status"] == status)
            for status in sorted({run["status"] for run in all_runs})
        },
        "notes": [
            "Every run uses a fresh CARLA world reset and a fresh Kernel Session.",
            "No run is retried; failures stay in the campaign and its statistics.",
            "This is a single-executor measurement campaign, not a safety certification.",
        ],
    }
    _write_json(output_root / "campaign_summary.json", campaign)
    print(
        json.dumps(
            {
                "campaign": str(output_root / "campaign_summary.json"),
                "executed_repeats": len(all_runs),
                "status_counts": campaign["status_counts"],
            },
            ensure_ascii=False,
            indent=2,
        )
    )
    return 0 if all_runs else 2


if __name__ == "__main__":
    sys.exit(main())
