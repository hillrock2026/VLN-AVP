#!/usr/bin/env python3
"""M1-VLN-PERF-02: fixed-input thinking on/off latency experiment.

Reuses the PERF-01 cases, production HTTP client, request format and the
production ``generate_and_decide`` parse/verify chain. The only changed request
field between the two arms is ``enable_thinking``.

Schedule (measured): three randomized blocks; each block contains all four
(case, arm) combinations exactly once. Warmups are one per combination and are
recorded but excluded from statistics. One request is in flight at a time.

This script never starts, restarts or reconfigures Taichu/CARLA, never spawns a
vehicle, and never changes the navigation/arbitration/safety/parking code.
"""

from __future__ import annotations

import argparse
import base64
import hashlib
import json
import random
import statistics
import subprocess
import sys
import threading
import time
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))
if str(REPO_ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "scripts"))

# Import the PERF-01 module first: it installs the inert ``carla`` stub used by
# the observation helper on a machine without the CARLA client package.
import benchmark_taichu_latency as perf01  # noqa: E402
import carla_vln_observe as observe01c  # noqa: E402
from vln.carla.observation import generate_and_decide  # noqa: E402
from vln.vlm.image_path_client import ServerImageModelClient  # noqa: E402
from vln.vlm.server_client import ZDTaichuServerBackend  # noqa: E402

DEFAULT_OUT = REPO_ROOT / "docs" / "evidence" / "vln-perf-02"
ARMS = {
    "current_thinking": True,
    "no_thinking": False,
}
CASE_SPECS = (
    {
        "case_id": "A_normal",
        "image_round": 1,
        "prompt_round": 1,
        "description": "DEMO-08A round 1 normal startup frame, no injected obstacle",
    },
    {
        "case_id": "B_obstacle",
        "image_round": 3,
        "prompt_round": 1,
        "description": (
            "DEMO-08A round 3 frame after the primary cone was injected; "
            "paired with the same round-1 prompt to isolate the image"
        ),
    },
)


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def sha256_file(path: Path) -> str:
    return perf01.sha256_file(path)


def sanitized_request(body: bytes) -> dict:
    """Request JSON with the base64 image replaced by a length/sha marker."""

    payload = json.loads(body.decode("utf-8"))
    for message in payload.get("messages", []):
        content = message.get("content")
        if not isinstance(content, list):
            continue
        for item in content:
            if isinstance(item, dict) and item.get("type") == "image_url":
                url = item.get("image_url", {}).get("url", "")
                _, _, encoded = url.partition(";base64,")
                item["image_url"] = {
                    "url": "<data-uri redacted>",
                    "data_uri_chars": len(url),
                    "decoded_image_sha256": (
                        sha256_bytes(base64.b64decode(encoded)) if encoded else None
                    ),
                }
    return payload


class GpuSampler:
    def __init__(self, interval_s: float = 1.0):
        self.interval_s = interval_s
        self.samples: list[dict] = []
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def _run(self) -> None:
        while not self._stop.is_set():
            sample = perf01.gpu_state()
            sample["sampled_utc"] = utc_now()
            sample["sampled_monotonic"] = time.monotonic()
            self.samples.append(sample)
            self._stop.wait(self.interval_s)

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=5)


def environment() -> dict:
    def git(*args: str) -> str:
        result = subprocess.run(
            ["git", *args], cwd=REPO_ROOT, capture_output=True, text=True, timeout=20
        )
        return result.stdout.strip()

    status = git("status", "--porcelain")
    return {
        "captured_utc": utc_now(),
        "head": git("rev-parse", "HEAD"),
        "branch": git("rev-parse", "--abbrev-ref", "HEAD"),
        "status_entry_count": len(status.splitlines()) if status else 0,
        "status_entries": status.splitlines() if status else [],
        "service": perf01.service_state(),
        "gpu": perf01.gpu_state(),
        "source_sha256": {
            "server.py": sha256_file(Path("/home/gaosong/workspace/taichu_server/server.py")),
            "chat_template.jinja": sha256_file(
                Path("/home/gaosong/workspace/models/ZDTaichu5.0-9B/chat_template.jinja")
            ),
            "src/vln/vlm/server_client.py": sha256_file(
                REPO_ROOT / "src/vln/vlm/server_client.py"
            ),
            "scripts/benchmarks/benchmark_taichu_latency.py": sha256_file(
                REPO_ROOT / "scripts/benchmarks/benchmark_taichu_latency.py"
            ),
            "scripts/benchmarks/benchmark_taichu_thinking.py": sha256_file(
                Path(__file__)
            ),
        },
        "server_process": _server_process(),
    }


def _server_process() -> dict:
    try:
        pid = 5699
        cmdline = Path(f"/proc/{pid}/cmdline").read_bytes().replace(b"\0", b" ").decode()
        cwd = str(Path(f"/proc/{pid}/cwd").resolve())
        return {"pid": pid, "cmdline": cmdline.strip(), "cwd": cwd}
    except Exception as exc:
        return {"error": f"{type(exc).__name__}: {exc}"}


def _one_request(
    model: ServerImageModelClient,
    case: dict,
    *,
    arm: str,
    phase: str,
    repeat: int,
    round_index: int,
    sequence_index: int,
    since_previous_s: float | None,
) -> dict:
    observation = perf01._observation(case)
    intent_id = (
        f"perf02-{case['case_id']}-{arm}-{phase}-{repeat}-"
        f"{int(time.time() * 1000)}"
    )
    health_before = perf01.service_state()
    gpu_before = perf01.gpu_state()
    calls, restore_recorder = observe01c.install_request_recorder()
    timers = perf01.ComponentTimers()
    outcome = None
    error = None
    started_utc = utc_now()
    started = time.perf_counter()
    try:
        with timers:
            outcome = generate_and_decide(
                model,
                observation,
                expected_identity=case["target"],
                intent_id=intent_id,
            )
        finished = time.perf_counter()
    except Exception as exc:  # keep a failed sample instead of retrying
        finished = time.perf_counter()
        error = f"{type(exc).__name__}: {exc}"
    finally:
        restore_recorder()
        finished_utc = utc_now()

    elapsed_ms = round((finished - started) * 1000.0, 3)
    evidence = observe01c.request_evidence(calls, case["image_sha256"])
    raw_response_text = None
    request_body = None
    if calls:
        raw = calls[0].get("response_body")
        if raw:
            raw_response_text = raw.decode("utf-8", "replace")
        body = calls[0].get("body")
        if body:
            request_body = sanitized_request(body)
    health_after = perf01.service_state()
    gpu_after = perf01.gpu_state()
    metadata = {} if outcome is None else outcome.to_metadata()
    usage = evidence.get("usage") or {}
    generation_raw = evidence.get("generation_time")
    request_wall_ms = (
        None
        if outcome is None
        else round(float(outcome.model_duration_seconds) * 1000.0, 3)
    )
    production_total_ms = (
        None
        if outcome is None
        else round(float(outcome.total_duration_seconds) * 1000.0, 3)
    )
    parse_ms = (
        None
        if request_wall_ms is None or production_total_ms is None
        else round(production_total_ms - request_wall_ms, 3)
    )
    reasoning_content = evidence.get("reasoning_content")
    return {
        "schema_version": "1",
        "task": "M1-VLN-PERF-02",
        "arm": arm,
        "enable_thinking": ARMS[arm],
        "case_id": case["case_id"],
        "phase": phase,
        "round_index": round_index,
        "sequence_index": sequence_index,
        "repeat": repeat,
        "intent_id": intent_id,
        "started_utc": started_utc,
        "finished_utc": finished_utc,
        "since_previous_request_s": since_previous_s,
        "image_path": case["image_path"],
        "image_sha256": case["image_sha256"],
        "image_size_bytes": case["image_size_bytes"],
        "image_width": case["image_width"],
        "image_height": case["image_height"],
        "image_format": case["image_format"],
        "prompt_sha256": case["prompt_sha256"],
        "prompt_chars": case["prompt_chars"],
        "native_prompt_sha256": case["native_prompt_sha256"],
        "native_prompt_used": case["native_prompt_used"],
        "request_config": {
            "model": "ZDTaichu5.0-9B (server default; omitted from payload)",
            "endpoint": model.backend.endpoint,
            "max_new_tokens": model.backend.max_new_tokens,
            "temperature": model.backend.temperature,
            "enable_thinking": model.backend.enable_thinking,
            "timeout_s": model.backend.timeout,
            "stream": False,
        },
        "request_body": request_body,
        "timing_ms": {
            "end_to_end_ms": elapsed_ms,
            "request_wall_ms": request_wall_ms,
            "production_total_ms": production_total_ms,
            "image_prepare_ms": timers.ms("image_prepare"),
            "request_build_ms": round(
                timers.ms("build_messages") + timers.ms("build_payload"), 3
            ),
            "http_roundtrip_ms": timers.ms("http_roundtrip"),
            "assistant_extract_ms": timers.ms("assistant_extract"),
            "response_parse_ms": parse_ms,
            "server_generation_raw": generation_raw,
            "server_generation_ms": (
                None
                if not isinstance(generation_raw, (int, float))
                else round(float(generation_raw) * 1000.0, 3)
            ),
            "time_to_first_token_ms": None,
        },
        "http_roundtrip_is_subset_of_request_wall": True,
        "input_tokens": usage.get("prompt_tokens"),
        "output_tokens": usage.get("completion_tokens"),
        "total_tokens": usage.get("total_tokens"),
        "output_chars": (
            None
            if not isinstance(evidence.get("assistant_content"), str)
            else len(evidence["assistant_content"])
        ),
        "reasoning_chars": (
            None if not isinstance(reasoning_content, str) else len(reasoning_content)
        ),
        "reasoning_content_present": isinstance(reasoning_content, str),
        "assistant_content": evidence.get("assistant_content"),
        "reasoning_content": reasoning_content,
        "raw_response_text": raw_response_text,
        "http_status": evidence.get("http_status"),
        "success": bool(metadata.get("status") == "success") if metadata else False,
        "decision_status": metadata.get("status"),
        "parse_success": bool(metadata.get("decision")) if metadata else False,
        "verify_success": bool(metadata.get("directive")) if metadata else False,
        "intent_success": bool(metadata.get("intent")) if metadata else False,
        "error": error or metadata.get("error_message"),
        "decision": metadata.get("decision"),
        "directive": metadata.get("directive"),
        "intent": metadata.get("intent"),
        "intent_payload": metadata.get("intent_payload"),
        "request_evidence": {
            key: value
            for key, value in evidence.items()
            if key
            in (
                "request_count",
                "url",
                "method",
                "authorization_header_present",
                "http_status",
                "body_bytes",
                "body_sha256",
                "image_sha256_in_request",
                "image_sha256_matches_frame",
                "content_part_types",
                "payload_prompt_sha256",
                "server_response_id",
                "response_model",
                "finish_reason",
                "usage",
                "generation_time",
                "assistant_content_sha256",
            )
        },
        "service_health_before": health_before,
        "service_health_after": health_after,
        "gpu_before": gpu_before,
        "gpu_after": gpu_after,
        "concurrency": {
            "requests_issued": "sequential; one request at a time",
            "other_benchmark_requests": 0,
            "note": (
                "Taichu/CARLA were already running; no service was started, "
                "restarted or reconfigured by this benchmark."
            ),
        },
    }


def _stats(values: list[float]) -> dict:
    return perf01._stats(values)


def _metric(values: list, field: str) -> list:
    out = []
    for row in values:
        value = row
        for part in field.split("."):
            value = value.get(part) if isinstance(value, dict) else None
        if value is not None:
            out.append(value)
    return out


def _arm_case_stats(rows: list[dict]) -> dict:
    metrics = {
        "request_wall_ms": "timing_ms.request_wall_ms",
        "server_generation_ms": "timing_ms.server_generation_ms",
        "end_to_end_ms": "timing_ms.end_to_end_ms",
        "http_roundtrip_ms": "timing_ms.http_roundtrip_ms",
        "response_parse_ms": "timing_ms.response_parse_ms",
        "input_tokens": "input_tokens",
        "output_tokens": "output_tokens",
        "output_chars": "output_chars",
        "reasoning_chars": "reasoning_chars",
    }
    stats = {name: _stats(_metric(rows, field)) for name, field in metrics.items()}
    for row in rows:
        wall = row["timing_ms"]["request_wall_ms"]
        tokens = row["output_tokens"]
        row["_throughput_tokens_s"] = (
            None
            if not wall or tokens is None
            else round(float(tokens) / (float(wall) / 1000.0), 3)
        )
    stats["throughput_tokens_s"] = _stats(
        [row["_throughput_tokens_s"] for row in rows if row["_throughput_tokens_s"]]
    )
    successes = sum(1 for row in rows if row["success"])
    return {
        "count": len(rows),
        "success_count": successes,
        "failure_count": len(rows) - successes,
        "http_success_count": sum(1 for row in rows if row["http_status"] == 200),
        "timeout_or_error_count": sum(1 for row in rows if row["error"]),
        "parse_success_count": sum(1 for row in rows if row["parse_success"]),
        "verify_success_count": sum(1 for row in rows if row["verify_success"]),
        "intent_success_count": sum(1 for row in rows if row["intent_success"]),
        "parse_success_rate": round(
            sum(1 for r in rows if r["parse_success"]) / len(rows), 4
        )
        if rows
        else None,
        "verify_success_rate": round(
            sum(1 for r in rows if r["verify_success"]) / len(rows), 4
        )
        if rows
        else None,
        "intent_success_rate": round(
            sum(1 for r in rows if r["intent_success"]) / len(rows), 4
        )
        if rows
        else None,
        "stats": stats,
        "samples": [
            {
                "sequence_index": row["sequence_index"],
                "round_index": row["round_index"],
                "repeat": row["repeat"],
                "intent_id": row["intent_id"],
                "server_response_id": row["request_evidence"].get(
                    "server_response_id"
                ),
                "success": row["success"],
                "decision_status": row["decision_status"],
                "http_status": row["http_status"],
                "error": row["error"],
                "request_wall_ms": row["timing_ms"]["request_wall_ms"],
                "server_generation_ms": row["timing_ms"]["server_generation_ms"],
                "input_tokens": row["input_tokens"],
                "output_tokens": row["output_tokens"],
                "output_chars": row["output_chars"],
                "reasoning_chars": row["reasoning_chars"],
                "reasoning_content_present": row["reasoning_content_present"],
                "parse_success": row["parse_success"],
                "verify_success": row["verify_success"],
                "intent_success": row["intent_success"],
                "assistant_content_sha256": row["request_evidence"].get(
                    "assistant_content_sha256"
                ),
                "direction": row["decision"]["direction"] if row["decision"] else None,
                "position": row["decision"]["position"] if row["decision"] else None,
                "target_field": row["decision"]["target_field"]
                if row["decision"]
                else None,
                "identified_as": row["decision"]["identified_as"]
                if row["decision"]
                else None,
                "intent_payload": row["intent_payload"],
            }
            for row in rows
        ],
    }


def build_summary(records: list[dict], cases: list[dict], run_id: str) -> dict:
    measured = [row for row in records if row["phase"] == "measured"]
    summary = {
        "schema_version": "1",
        "task": "M1-VLN-PERF-02",
        "run_id": run_id,
        "generated_utc": utc_now(),
        "arms": ARMS,
        "cases": [],
        "pairs": [],
        "unknown_or_unavailable": [
            "time_to_first_token_ms: non-streaming request",
            "server-side image decode/preprocess time",
            "Taichu GPU kernel time; generation_time is server-reported, not a GPU profile",
            "server queueing time",
            "Kernel/CARLA/navigation time: excluded by design",
        ],
    }
    for case in cases:
        case_entry = {
            "case_id": case["case_id"],
            "description": case["description"],
            "image_path": case["image_path"],
            "image_sha256": case["image_sha256"],
            "prompt_sha256": case["prompt_sha256"],
            "native_prompt_sha256": case["native_prompt_sha256"],
            "native_prompt_used": case["native_prompt_used"],
            "arms": {},
        }
        for arm in ARMS:
            rows = [
                row
                for row in measured
                if row["case_id"] == case["case_id"] and row["arm"] == arm
            ]
            case_entry["arms"][arm] = _arm_case_stats(rows)
        summary["cases"].append(case_entry)

    for case in cases:
        by_arm = {
            arm: [
                row
                for row in measured
                if row["case_id"] == case["case_id"] and row["arm"] == arm
            ]
            for arm in ARMS
        }
        comp = {"case_id": case["case_id"], "note": "Descriptive only; n=3 per arm."}
        for metric, path in (
            ("request_wall_ms", "timing_ms.request_wall_ms"),
            ("server_generation_ms", "timing_ms.server_generation_ms"),
            ("output_tokens", "output_tokens"),
            ("reasoning_chars", "reasoning_chars"),
            ("input_tokens", "input_tokens"),
        ):
            cur = _stats(_metric(by_arm["current_thinking"], path))
            no = _stats(_metric(by_arm["no_thinking"], path))
            comp[metric] = {
                "current_thinking": cur,
                "no_thinking": no,
                "no_minus_current_mean": (
                    None
                    if cur["mean"] is None or no["mean"] is None
                    else round(no["mean"] - cur["mean"], 3)
                ),
            }
        summary["pairs"].append(comp)
    return summary


def recompute(records: list[dict], summary: dict) -> dict:
    measured = [row for row in records if row["phase"] == "measured"]
    checks = []
    for case in summary["cases"]:
        for arm in ARMS:
            rows = [
                row
                for row in measured
                if row["case_id"] == case["case_id"] and row["arm"] == arm
            ]
            for metric, path in (
                ("request_wall_ms", "timing_ms.request_wall_ms"),
                ("output_tokens", "output_tokens"),
                ("reasoning_chars", "reasoning_chars"),
            ):
                values = _metric(rows, path)
                stats = _stats(values)
                stored = case["arms"][arm]["stats"][metric]
                checks.append(
                    {
                        "case_id": case["case_id"],
                        "arm": arm,
                        "metric": metric,
                        "count": len(values),
                        "recomputed": stats,
                        "stored": stored,
                        "match": stats == stored,
                    }
                )
    return {
        "generated_utc": utc_now(),
        "all_match": all(item["match"] for item in checks),
        "checks": checks,
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--result-json", default=str(perf01.DEFAULT_RESULT))
    parser.add_argument("--out-dir", default=str(DEFAULT_OUT))
    parser.add_argument("--warmups-per-combo", type=int, default=1)
    parser.add_argument("--blocks", type=int, default=3)
    parser.add_argument("--seed", type=int, default=20261028)
    parser.add_argument("--max-new-tokens", type=int, default=4096)
    parser.add_argument("--timeout", type=float, default=360.0)
    parser.add_argument("--sleep-between-s", type=float, default=1.0)
    parser.add_argument("--gpu-interval-s", type=float, default=1.0)
    args = parser.parse_args()
    if args.blocks < 1 or args.warmups_per_combo < 0:
        parser.error("blocks >= 1 and warmups_per_combo >= 0 are required")

    result_path = Path(args.result_json).resolve()
    if not result_path.exists():
        raise SystemExit(f"missing result JSON: {result_path}")
    result = json.loads(result_path.read_text(encoding="utf-8"))
    out_dir = Path(args.out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    run_id = f"vln-perf-02-{datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')}"
    log_path = out_dir / "run_console.log"
    log_file = open(log_path, "w", encoding="utf-8")

    def log(message: str) -> None:
        print(message, flush=True)
        log_file.write(message + "\n")
        log_file.flush()

    env = environment()
    (out_dir / "environment.json").write_text(
        json.dumps(env, indent=1, ensure_ascii=False), encoding="utf-8"
    )
    health = env["service"].get("health") or {}
    if health.get("status") != "ok":
        log(json.dumps({"status": "BLOCKED", "health": env["service"]}, ensure_ascii=False))
        return 3
    if "ZDTaichu5.0-9B" not in (env["service"].get("models") or []):
        log(json.dumps({"status": "BLOCKED", "health": env["service"]}, ensure_ascii=False))
        return 3

    cases = [
        perf01._case_from_result(
            result,
            case_id=spec["case_id"],
            image_round=spec["image_round"],
            prompt_round=spec["prompt_round"],
            description=spec["description"],
        )
        for spec in CASE_SPECS
    ]
    models = {
        arm: ServerImageModelClient(
            backend=ZDTaichuServerBackend(
                max_new_tokens=args.max_new_tokens,
                timeout=args.timeout,
                temperature=0.0,
                enable_thinking=thinking,
            )
        )
        for arm, thinking in ARMS.items()
    }

    combos = [(case["case_id"], arm) for case in cases for arm in ARMS]
    schedule = []
    if args.warmups_per_combo:
        warmup_order = list(combos)
        random.Random(args.seed - 1).shuffle(warmup_order)
        for _ in range(args.warmups_per_combo):
            schedule.extend(("warmup", combo) for combo in warmup_order)
    rng = random.Random(args.seed)
    for block in range(args.blocks):
        order = list(combos)
        rng.shuffle(order)
        schedule.extend(
            ("measured", combo, block + 1) for combo in order
        )
    (out_dir / "ordering.json").write_text(
        json.dumps(
            {"seed": args.seed, "blocks": args.blocks, "schedule": schedule},
            indent=1,
            ensure_ascii=False,
        ),
        encoding="utf-8",
    )
    log(f"schedule: {json.dumps(schedule, ensure_ascii=False)}")

    gpu_idle = perf01._gpu_idle_samples()
    (out_dir / "gpu_idle_before.json").write_text(
        json.dumps(gpu_idle, indent=1), encoding="utf-8"
    )
    log(f"gpu idle before: {json.dumps(gpu_idle)}")

    sampler = GpuSampler(interval_s=args.gpu_interval_s)
    sampler.start()
    records: list[dict] = []
    raw_path = out_dir / "thinking_raw.jsonl"
    previous_finished = None
    sequence = 0
    try:
        with open(raw_path, "w", encoding="utf-8") as raw:
            for item in schedule:
                phase, combo = item[0], item[1]
                round_index = item[2] if len(item) > 2 else 0
                case_id, arm = combo
                case = next(c for c in cases if c["case_id"] == case_id)
                now = time.perf_counter()
                since_previous = (
                    None
                    if previous_finished is None
                    else round(now - previous_finished, 3)
                )
                sequence += 1
                record = _one_request(
                    models[arm],
                    case,
                    arm=arm,
                    phase=phase,
                    repeat=sequence,
                    round_index=round_index,
                    sequence_index=sequence,
                    since_previous_s=since_previous,
                )
                records.append(record)
                raw.write(json.dumps(record, ensure_ascii=False) + "\n")
                raw.flush()
                previous_finished = time.perf_counter()
                log(
                    json.dumps(
                        {
                            "seq": sequence,
                            "phase": phase,
                            "round": round_index,
                            "case": case_id,
                            "arm": arm,
                            "http_status": record["http_status"],
                            "success": record["success"],
                            "decision_status": record["decision_status"],
                            "request_wall_ms": record["timing_ms"]["request_wall_ms"],
                            "output_tokens": record["output_tokens"],
                            "output_chars": record["output_chars"],
                            "reasoning_chars": record["reasoning_chars"],
                            "input_tokens": record["input_tokens"],
                            "error": record["error"],
                        },
                        ensure_ascii=False,
                    )
                )
                if args.sleep_between_s > 0:
                    time.sleep(args.sleep_between_s)
    finally:
        sampler.stop()
        log_file.close()

    (out_dir / "gpu_samples.jsonl").write_text(
        "\n".join(json.dumps(sample) for sample in sampler.samples) + "\n",
        encoding="utf-8",
    )
    summary = build_summary(records, cases, run_id)
    summary["environment_path"] = "environment.json"
    summary["raw_jsonl"] = "thinking_raw.jsonl"
    summary["gpu_samples"] = "gpu_samples.jsonl"
    summary["gpu_idle_before"] = gpu_idle
    summary["schedule"] = schedule
    (out_dir / "thinking_summary.json").write_text(
        json.dumps(summary, indent=1, ensure_ascii=False), encoding="utf-8"
    )
    check = recompute(records, summary)
    (out_dir / "recompute_check.json").write_text(
        json.dumps(check, indent=1, ensure_ascii=False), encoding="utf-8"
    )
    failed = [
        row for row in records if row["phase"] == "measured" and not row["success"]
    ]
    print(f"wrote {raw_path}")
    print(f"wrote {out_dir / 'thinking_summary.json'}")
    print(f"recompute all_match={check['all_match']}")
    return 0 if not failed else 2


if __name__ == "__main__":
    raise SystemExit(main())
