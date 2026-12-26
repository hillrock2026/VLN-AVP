#!/usr/bin/env python3
"""Lightweight GPU / model-service sampler for CAP-11A.

Runs as an independent process next to a real CARLA parking run. It never
controls, restarts or reconfigures the model service; it only reads
``nvidia-smi`` and ``/proc``. One JSON object per sample is appended to the
output JSONL and flushed immediately, so a crashed run still leaves raw data.

Request queue / concurrency are not exposed by the OpenAI-compatible server;
those fields are written as ``null`` with an explicit ``unavailable`` reason
instead of being estimated.
"""

from __future__ import annotations

import argparse
import json
import os
import signal
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
SERVER_URL = "http://127.0.0.1:8100"

_GPU_FIELDS = (
    "index,name,uuid,utilization.gpu,memory.used,memory.total,"
    "utilization.memory,power.draw,power.limit,temperature.gpu"
)


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _run(command: list[str], timeout: float = 5.0) -> tuple[int, str, str]:
    try:
        completed = subprocess.run(
            command,
            capture_output=True,
            text=True,
            timeout=timeout,
            check=False,
        )
        return completed.returncode, completed.stdout.strip(), completed.stderr.strip()
    except (OSError, subprocess.TimeoutExpired) as error:
        return -1, "", f"{type(error).__name__}: {error}"


def _csv_rows(text: str) -> list[list[str]]:
    return [
        [item.strip() for item in line.split(",")]
        for line in text.splitlines()
        if line.strip()
    ]


def _number(value: str) -> float | int | None:
    try:
        number = float(value)
    except ValueError:
        return None
    if number != number:
        return None
    return int(number) if number.is_integer() else number


def _gpu_sample() -> list[dict]:
    code, stdout, _ = _run(
        ["nvidia-smi", f"--query-gpu={_GPU_FIELDS}", "--format=csv,noheader,nounits"]
    )
    if code != 0:
        return []
    rows = []
    for item in _csv_rows(stdout):
        if len(item) != 10:
            continue
        rows.append(
            {
                "index": _number(item[0]),
                "name": item[1],
                "uuid": item[2],
                "utilization_gpu_pct": _number(item[3]),
                "memory_used_mib": _number(item[4]),
                "memory_total_mib": _number(item[5]),
                "utilization_memory_pct": _number(item[6]),
                "power_draw_w": _number(item[7]),
                "power_limit_w": _number(item[8]),
                "temperature_c": _number(item[9]),
            }
        )
    return rows


def _compute_apps() -> list[dict]:
    code, stdout, _ = _run(
        [
            "nvidia-smi",
            "--query-compute-apps=pid,process_name,used_memory,gpu_uuid",
            "--format=csv,noheader,nounits",
        ]
    )
    if code != 0:
        return []
    apps = []
    for item in _csv_rows(stdout):
        if len(item) != 4:
            continue
        pid = _number(item[0])
        apps.append(
            {
                "pid": pid,
                "process_name": item[1],
                "used_memory_mib": _number(item[2]),
                "gpu_uuid": item[3],
                "alive": _pid_alive(pid),
            }
        )
    return apps


def _pid_alive(pid: object) -> bool | None:
    if not isinstance(pid, int):
        return None
    return Path(f"/proc/{pid}").exists()


def _proc_status(pid: int) -> dict:
    status: dict = {"pid": pid, "alive": Path(f"/proc/{pid}").exists()}
    if not status["alive"]:
        return status
    try:
        text = Path(f"/proc/{pid}/status").read_text(encoding="utf-8")
        for line in text.splitlines():
            if line.startswith(("VmRSS:", "Threads:")):
                key, value = line.split(":", 1)
                status[key.strip().lower()] = value.strip()
    except OSError as error:
        status["error"] = f"{type(error).__name__}: {error}"
    try:
        stat = Path(f"/proc/{pid}/stat").read_text(encoding="utf-8")
        fields = stat.split()
        # utime(14) + stime(15) in clock ticks (USER_HZ normally 100).
        status["cpu_ticks"] = int(fields[13]) + int(fields[14])
        status["start_ticks"] = int(fields[21])
    except (OSError, ValueError, IndexError) as error:
        status["stat_error"] = f"{type(error).__name__}: {error}"
    return status


def _find_taichu_pid() -> int | None:
    """Best-effort: a python process whose cmdline ends with server.py."""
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
        if "taichu" in cwd or "zdtaichu" in cmdline or "vln-zdtaichu" in cmdline:
            try:
                return int(entry.name)
            except ValueError:
                continue
    return None


def _server_probe() -> dict:
    probe = {
        "url": SERVER_URL,
        "models_endpoint": None,
        "metrics_endpoint": None,
        "metrics_available": None,
        "request_concurrency": None,
        "request_queue": None,
        "unavailable_reason": (
            "OpenAI-compatible server exposes no concurrency/queue metrics; "
            "/metrics is not implemented"
        ),
    }
    code, stdout, _ = _run(
        ["curl", "-s", "--max-time", "3", f"{SERVER_URL}/v1/models"]
    )
    probe["models_endpoint"] = code == 0 and bool(stdout)
    code, status_text, _ = _run(
        ["curl", "-s", "-o", "/dev/null", "-w", "%{http_code}", "--max-time", "3",
         f"{SERVER_URL}/metrics"]
    )
    probe["metrics_endpoint"] = status_text or None
    probe["metrics_available"] = code == 0 and status_text == "200"
    code, status_text, _ = _run(
        ["curl", "-s", "-o", "/dev/null", "-w", "%{http_code}", "--max-time", "3",
         f"{SERVER_URL}/health"]
    )
    probe["health_status"] = status_text or None
    return probe


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True)
    parser.add_argument("--interval", type=float, default=1.0)
    parser.add_argument("--duration", type=float, default=0.0, help="0 = until SIGTERM")
    parser.add_argument("--run-id", default="")
    parser.add_argument("--taichu-pid", type=int, default=None)
    parser.add_argument("--once", action="store_true")
    args = parser.parse_args(argv)
    if args.interval < 0.2:
        raise SystemExit("--interval must be >= 0.2 s")

    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    taichu_pid = args.taichu_pid or _find_taichu_pid()
    started_ns = time.monotonic_ns()
    started_utc = _utc_now()
    probe = _server_probe()
    code, stdout, _ = _run(["nvidia-smi", "--query-gpu=driver_version", "--format=csv,noheader"])
    driver = stdout.splitlines()[0] if code == 0 and stdout else None
    header = {
        "schema": "vln.cap11a.gpu_sample.v1",
        "record_type": "header",
        "run_id": args.run_id,
        "started_utc": started_utc,
        "started_monotonic_ns": started_ns,
        "interval_s": args.interval,
        "taichu_pid": taichu_pid,
        "driver_version": driver,
        "server_probe": probe,
    }
    stop = False

    def _request_stop(_signum, _frame) -> None:
        nonlocal stop
        stop = True

    signal.signal(signal.SIGTERM, _request_stop)
    signal.signal(signal.SIGINT, _request_stop)

    with output.open("a", encoding="utf-8") as handle:
        handle.write(json.dumps(header, ensure_ascii=False) + "\n")
        handle.flush()
        index = 0
        while not stop:
            sample_started_ns = time.monotonic_ns()
            sample = {
                "schema": "vln.cap11a.gpu_sample.v1",
                "record_type": "sample",
                "run_id": args.run_id,
                "index": index,
                "ts_utc": _utc_now(),
                "ts_monotonic_ns": sample_started_ns,
                "elapsed_s": round((sample_started_ns - started_ns) / 1e9, 3),
                "gpus": _gpu_sample(),
                "compute_apps": _compute_apps(),
                "taichu": None if taichu_pid is None else _proc_status(taichu_pid),
                "request_concurrency": None,
                "request_queue": None,
                "unavailable_reason": probe["unavailable_reason"],
            }
            sample["sample_cost_ms"] = round(
                (time.monotonic_ns() - sample_started_ns) / 1e6, 3
            )
            handle.write(json.dumps(sample, ensure_ascii=False) + "\n")
            handle.flush()
            index += 1
            if args.once:
                break
            if args.duration > 0 and (time.monotonic_ns() - started_ns) / 1e9 >= args.duration:
                break
            remaining = args.interval - (
                (time.monotonic_ns() - sample_started_ns) / 1e9
            )
            end = time.monotonic() + max(0.0, remaining)
            while not stop and time.monotonic() < end:
                time.sleep(min(0.1, max(0.0, end - time.monotonic())))
        handle.write(
            json.dumps(
                {
                    "schema": "vln.cap11a.gpu_sample.v1",
                    "record_type": "footer",
                    "run_id": args.run_id,
                    "samples": index,
                    "finished_utc": _utc_now(),
                },
                ensure_ascii=False,
            )
            + "\n"
        )
        handle.flush()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
