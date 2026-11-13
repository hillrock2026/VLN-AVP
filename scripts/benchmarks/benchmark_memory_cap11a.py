#!/usr/bin/env python3
"""CAP-11A: real Agent-Kernel Memory + Context injection micro-benchmark.

No CARLA and no model service are involved. The script uses the real compiled
Memory host and the real Kernel host, retrieves the stored verified parking
experience, and injects it through ``session.context.update``. It measures the
Memory database path and the Context injection path separately.

This is an auxiliary measurement because the CAP-08C reference runs use the
baseline group (memory disabled). It does not change any safety decision.
"""

from __future__ import annotations

import argparse
import json
import os
import statistics
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

from vln.client import HostClient  # noqa: E402
from vln.ipc.envelope import Request  # noqa: E402
from vln.memory import (  # noqa: E402
    AgentKernelMemoryClient,
    ParkingSceneQuery,
    retrieve_and_inject_experience,
)
from vln.observability.trace import (  # noqa: E402
    TraceRecorder,
    configure_recorder,
    span,
)

DEFAULT_MEMORY_HOST = Path(
    "/home/gaosong/workspace/Agentic_Program/m1-cap09a01-host-build/memory_host"
)
DEFAULT_DB = REPO_ROOT / "docs/evidence/vln-avp-cap-09a-03/memory.sqlite3"
DEFAULT_KERNEL_HOST = Path(
    "/home/gaosong/workspace/Agentic_Program/m1-cap08b02-build/kernel_host"
)
DEFAULT_OUTPUT = REPO_ROOT / "docs/evidence/vln-avp-cap-11a/memory"


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _close_session(host_client, session_id: str, request_id: str) -> dict:
    response = host_client.send(
        Request(
            request_id=request_id,
            capability_id="session.close",
            payload=json.dumps({"session_id": session_id}),
            session_id=session_id,
        )
    )
    return {
        "accepted": response.accepted,
        "session_state": response.session_state,
        "error": response.error,
    }


def _scene_query() -> ParkingSceneQuery:
    return ParkingSceneQuery(
        map_name="Carla/Maps/UndergroundCarPark",
        target_type="parking_bay",
        parking_type=None,
        obstacle_condition={
            "parked_obstacle_actor_id": 805,
            "parked_obstacle_role": "vln_cap07a_parked_bay11",
            "recovery_used": False,
        },
        environment_features={},
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--memory-host", default=str(DEFAULT_MEMORY_HOST))
    parser.add_argument("--db", default=str(DEFAULT_DB))
    parser.add_argument("--kernel-host", default=str(DEFAULT_KERNEL_HOST))
    parser.add_argument("--repeats", type=int, default=5)
    parser.add_argument("--output", default=str(DEFAULT_OUTPUT))
    args = parser.parse_args(argv)
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    trace_path = output / "trace.jsonl"
    recorder = TraceRecorder(
        trace_path,
        session_id="cap11a-memory-benchmark",
        producer="memory_benchmark",
    )
    configure_recorder(recorder)
    os.environ.update(recorder.export_env())

    if not Path(args.memory_host).is_file():
        raise SystemExit(f"memory host not found: {args.memory_host}")
    if not Path(args.db).is_file():
        raise SystemExit(f"memory db not found: {args.db}")
    if not Path(args.kernel_host).is_file():
        raise SystemExit(f"kernel host not found: {args.kernel_host}")

    samples = []
    for index in range(1, args.repeats + 1):
        session_id = f"cap11a-memory-r{index:02d}"
        request_prefix = f"cap11a-memory-r{index:02d}"
        with span(
            "memory.benchmark_repeat",
            session_id=session_id,
            metadata={"repeat": index},
        ) as repeat_span:
            host_client = HostClient([args.kernel_host])
            started = time.monotonic()
            try:
                create_started = time.monotonic()
                created = host_client.send(
                    Request(
                        request_id=f"{request_prefix}-create",
                        capability_id="session.create",
                        payload=json.dumps({"session_id": session_id}),
                        session_id=session_id,
                    )
                )
                create_ms = round(
                    (time.monotonic() - create_started) * 1000.0, 3
                )
                retrieval, injection = retrieve_and_inject_experience(
                    host_client,
                    session_id,
                    _scene_query(),
                    memory_client=AgentKernelMemoryClient(
                        args.db, executable=args.memory_host
                    ),
                    limit=3,
                    create_session=False,
                    request_id_prefix=request_prefix,
                )
                elapsed = time.monotonic() - started
                close = _close_session(
                    host_client,
                    session_id,
                    f"{request_prefix}-close",
                )
            finally:
                host_client.close()
            sample = {
                "schema": "vln.cap11a.memory_sample.v1",
                "repeat": index,
                "session_id": session_id,
                "wall_ms": round(elapsed * 1000.0, 3),
                "session_create_ms": create_ms,
                "session_create_accepted": created.accepted,
                "session_create_revision": created.context_revision,
                "retrieval_status": retrieval.status,
                "candidate_count": len(retrieval.matches),
                "decision_candidates": len(retrieval.decision_matches),
                "diagnostics": retrieval.diagnostics,
                "injected": injection.injected,
                "injected_experience_ids": list(injection.experience_ids),
                "context_revision_before": injection.context_revision_before,
                "context_revision_after": injection.context_revision_after,
                "historical_experience_chars": (
                    None
                    if injection.historical_experience is None
                    else len(
                        json.dumps(
                            injection.historical_experience,
                            ensure_ascii=False,
                        )
                    )
                ),
                "session_close": close,
                "utc": _utc_now(),
            }
            repeat_span.set(
                retrieval_status=sample["retrieval_status"],
                injected=sample["injected"],
                wall_ms=sample["wall_ms"],
            )
            repeat_span.set_status(
                "ok"
                if retrieval.status == "matched" and injection.injected
                else "error"
            )
            samples.append(sample)
    recorder.close()
    with (output / "samples.jsonl").open("w", encoding="utf-8") as handle:
        for sample in samples:
            handle.write(json.dumps(sample, ensure_ascii=False) + "\n")
    walls = [sample["wall_ms"] for sample in samples]
    summary = {
        "schema": "vln.cap11a.memory_summary.v1",
        "memory_host": args.memory_host,
        "memory_db": args.db,
        "kernel_host": args.kernel_host,
        "repeats": len(samples),
        "wall_ms": {
            "p50": round(statistics.median(walls), 3),
            "min": round(min(walls), 3),
            "max": round(max(walls), 3),
            "mean": round(statistics.fmean(walls), 3),
        },
        "retrieval_statuses": sorted(
            {sample["retrieval_status"] for sample in samples}
        ),
        "injected_count": sum(1 for sample in samples if sample["injected"]),
        "candidate_counts": [sample["candidate_count"] for sample in samples],
        "injected_ids": sorted(
            {
                item
                for sample in samples
                for item in sample["injected_experience_ids"]
            }
        ),
        "note": (
            "Auxiliary Memory measurement; the CAP-08C reference runs use the "
            "baseline group with memory disabled."
        ),
    }
    (output / "summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0 if summary["injected_count"] == len(samples) else 1


if __name__ == "__main__":
    sys.exit(main())
