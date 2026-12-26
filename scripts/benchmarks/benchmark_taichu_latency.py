#!/usr/bin/env python3
"""M1-VLN-PERF-01: fixed-input latency baseline for the real Taichu server.

This script does **not** start CARLA, does not spawn a vehicle, and does not
change the navigation, arbitration, safety or parking code. It replays two
fixed images from the DEMO-08A evidence through the same production client and
request format used by ``carla_vln_navigate.py``:

    CarlaVisualObservation -> ServerImageModelClient
      -> ZDTaichuServerBackend.generate_image
      -> POST http://127.0.0.1:8100/v1/chat/completions
      -> parse_visual_decision -> verify_visual_decision

Timing is measured on ``time.perf_counter``. Component timers wrap the real
production functions in ``vln.vlm.server_client`` (image load, message build,
payload serialisation, HTTP body read, assistant extraction); they are
restored immediately after each call. The recorded ``http_roundtrip_ms`` is a
subset of ``request_wall_ms`` and must not be added to it.

The two cases use the **same** production prompt (round 1 of DEMO-08A) so the
comparison isolates the image. The native round-3 prompt of the obstacle frame
contains history/recovery text and is recorded but not used; this is a latency
baseline, not a decision-accuracy test.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import statistics
import subprocess
import sys
import time
import types
from datetime import datetime, timezone
from pathlib import Path
from urllib.request import urlopen

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))
if str(REPO_ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "scripts"))

# The evidence helper imports carla at module import time but never uses it in
# the recorder/health functions. Supply an inert stub so this benchmark can run
# without the CARLA package and without connecting to CARLA.
try:  # pragma: no cover - environment dependent
    import carla  # noqa: F401
except ImportError:  # pragma: no cover
    sys.modules["carla"] = types.ModuleType("carla")

from PIL import Image  # noqa: E402

import carla_vln_observe as observe01c  # noqa: E402
import vln.vlm.server_client as server_client  # noqa: E402
from vln.carla.observation import (  # noqa: E402
    CameraFrame,
    CarlaVisualObservation,
    generate_and_decide,
)
from vln.nav import VehiclePose  # noqa: E402
from vln.vlm.image_path_client import ServerImageModelClient  # noqa: E402
from vln.vlm.server_client import ZDTaichuServerBackend  # noqa: E402

DEFAULT_RESULT = (
    REPO_ROOT
    / "docs"
    / "evidence"
    / "carla-demo-08a"
    / "two_stops"
    / "result.json"
)
DEFAULT_OUT = REPO_ROOT / "docs" / "evidence" / "vln-perf-01"
MODEL_URL = "http://127.0.0.1:8100"
HEALTH_URL = f"{MODEL_URL}/health"
MODELS_URL = f"{MODEL_URL}/v1/models"


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def sha256_text(text: str) -> str:
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


def _http_json(url: str, timeout: float = 5.0):
    with urlopen(url, timeout=timeout) as response:  # noqa: S310 - fixed loopback
        return json.loads(response.read().decode("utf-8"))


def service_state() -> dict:
    out = {"checked_utc": utc_now()}
    try:
        health = _http_json(HEALTH_URL)
        out["health"] = {
            "status": health.get("status"),
            "model": health.get("model"),
            "model_path": health.get("model_path"),
            "device": health.get("device"),
            "dtype": health.get("dtype"),
        }
    except Exception as exc:
        out["health_error"] = f"{type(exc).__name__}: {exc}"
    try:
        models = _http_json(MODELS_URL)
        out["models"] = [item.get("id") for item in models.get("data", [])]
    except Exception as exc:
        out["models_error"] = f"{type(exc).__name__}: {exc}"
    return out


def gpu_state() -> dict:
    try:
        result = subprocess.run(
            [
                "nvidia-smi",
                "--query-gpu=index,utilization.gpu,memory.used,memory.total",
                "--format=csv,noheader,nounits",
            ],
            capture_output=True,
            text=True,
            timeout=10,
        )
        gpus = []
        for line in result.stdout.strip().splitlines():
            parts = [part.strip() for part in line.split(",")]
            if len(parts) == 4:
                gpus.append(
                    {
                        "index": int(parts[0]),
                        "utilization_gpu_pct": int(parts[1]),
                        "memory_used_mib": int(parts[2]),
                        "memory_total_mib": int(parts[3]),
                    }
                )
        return {"gpus": gpus, "error": None}
    except Exception as exc:
        return {"gpus": [], "error": f"{type(exc).__name__}: {exc}"}


def _gpu_idle_samples(samples: int = 3, interval_s: float = 0.5) -> list[dict]:
    out = []
    for _ in range(samples):
        out.append(gpu_state())
        if interval_s > 0:
            time.sleep(interval_s)
    return out


class ComponentTimers:
    """Wrap the real production functions and sum their in-situ durations."""

    NAMES = (
        "image_prepare",
        "build_messages",
        "build_payload",
        "http_roundtrip",
        "assistant_extract",
    )

    def __init__(self):
        self.sink: dict[str, float] = {}
        self._original = {}

    def __enter__(self):
        self.sink = {name: 0.0 for name in self.NAMES}
        self._original = {
            "load_image_part": server_client.load_image_part,
            "build_image_messages": server_client.build_image_messages,
            "_build_payload": server_client._build_payload,
            "_post_once": server_client._post_once,
            "_assistant_content": server_client._assistant_content,
        }

        def wrap(name, original):
            def timed(*args, **kwargs):
                started = time.perf_counter()
                try:
                    return original(*args, **kwargs)
                finally:
                    self.sink[name] += time.perf_counter() - started

            return timed

        server_client.load_image_part = wrap(
            "image_prepare", self._original["load_image_part"]
        )
        server_client.build_image_messages = wrap(
            "build_messages", self._original["build_image_messages"]
        )
        server_client._build_payload = wrap(
            "build_payload", self._original["_build_payload"]
        )
        server_client._post_once = wrap(
            "http_roundtrip", self._original["_post_once"]
        )
        server_client._assistant_content = wrap(
            "assistant_extract", self._original["_assistant_content"]
        )
        return self

    def __exit__(self, exc_type, exc, tb):
        server_client.load_image_part = self._original["load_image_part"]
        server_client.build_image_messages = self._original["build_image_messages"]
        server_client._build_payload = self._original["_build_payload"]
        server_client._post_once = self._original["_post_once"]
        server_client._assistant_content = self._original["_assistant_content"]
        return False

    def ms(self, name: str) -> float:
        return round(self.sink.get(name, 0.0) * 1000.0, 3)


def _case_from_result(
    result: dict,
    *,
    case_id: str,
    image_round: int,
    prompt_round: int,
    description: str,
) -> dict:
    rounds = result["rounds"]
    image_obs = rounds[image_round - 1]["observation"]
    prompt_obs = rounds[prompt_round - 1]["observation"]
    image_rel = Path(image_obs["image_path"])
    image_path = (REPO_ROOT / image_rel).resolve()
    if not image_path.exists():
        raise SystemExit(f"missing image: {image_path}")
    image_sha = sha256_file(image_path)
    if image_sha != image_obs["image_sha256"]:
        raise SystemExit(
            f"image hash mismatch for {image_path}: file={image_sha} "
            f"record={image_obs['image_sha256']}"
        )
    with Image.open(image_path) as image:
        width, height = image.size
        image_format = image.format
        rgb = image.convert("RGB").tobytes()
    prompt = prompt_obs["prompt"]
    prompt_sha = sha256_text(prompt)
    if prompt_sha != prompt_obs["prompt_sha256"]:
        raise SystemExit(
            f"prompt hash mismatch: recomputed={prompt_sha} "
            f"record={prompt_obs['prompt_sha256']}"
        )
    # The prompt's state text is the source of the pose; keep the observation
    # pose consistent with the prompt rather than with the replayed image frame.
    pose = prompt_obs["pose"]
    instruction = result["meta"]["instruction"]
    frame_meta = image_obs["frame"]
    target = image_obs["target"]
    native_prompt_sha = image_obs.get("prompt_sha256")
    return {
        "case_id": case_id,
        "description": description,
        "image_path": str(image_rel),
        "image_sha256": image_sha,
        "image_width": width,
        "image_height": height,
        "image_format": image_format,
        "image_size_bytes": image_path.stat().st_size,
        "image_source_round": image_round,
        "image_source_frame_id": frame_meta.get("frame_id"),
        "image_source_result": str(DEFAULT_RESULT.relative_to(REPO_ROOT)),
        "prompt_source_round": prompt_round,
        "prompt_sha256": prompt_sha,
        "native_prompt_sha256": native_prompt_sha,
        "native_prompt_used": prompt_round == image_round,
        "prompt_chars": len(prompt),
        "instruction": instruction,
        "target": target,
        "pose": {
            "x": float(pose["x"]),
            "y": float(pose["y"]),
            "heading": float(pose["heading"]),
        },
        "frame": {
            "frame_id": int(frame_meta["frame_id"]),
            "timestamp": 0.0,
            "width": width,
            "height": height,
            "rgb": rgb,
            "source": "benchmark.replay.08a",
        },
        "prompt": prompt,
    }


def _observation(case: dict) -> CarlaVisualObservation:
    frame = CameraFrame(**case["frame"])
    pose = VehiclePose(
        x=case["pose"]["x"],
        y=case["pose"]["y"],
        heading=case["pose"]["heading"],
    )
    return CarlaVisualObservation(
        frame=frame,
        image_path=str((REPO_ROOT / case["image_path"]).resolve()),
        image_sha256=case["image_sha256"],
        image_size_bytes=case["image_size_bytes"],
        pose=pose,
        instruction=case["instruction"],
        prompt=case["prompt"],
    )


def _one_request(
    model: ServerImageModelClient,
    case: dict,
    *,
    run_id: str,
    phase: str,
    repeat: int,
) -> dict:
    observation = _observation(case)
    intent_id = f"perf-{case['case_id']}-{phase}-{repeat}-{int(time.time() * 1000)}"
    health_before = service_state()
    gpu_before = gpu_state()
    calls, restore_recorder = observe01c.install_request_recorder()
    timers = ComponentTimers()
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
    health_after = service_state()
    gpu_after = gpu_state()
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
    component_sum_ms = (
        round(
            sum(
                timers.ms(name)
                for name in (
                    "image_prepare",
                    "build_messages",
                    "build_payload",
                    "http_roundtrip",
                    "assistant_extract",
                )
            ),
            3,
        )
        if outcome is not None
        else None
    )
    return {
        "schema_version": "1",
        "task": "M1-VLN-PERF-01",
        "run_id": run_id,
        "case_id": case["case_id"],
        "phase": phase,
        "repeat": repeat,
        "intent_id": intent_id,
        "started_utc": started_utc,
        "finished_utc": finished_utc,
        "image_path": case["image_path"],
        "image_sha256": case["image_sha256"],
        "image_size_bytes": case["image_size_bytes"],
        "image_width": case["image_width"],
        "image_height": case["image_height"],
        "image_format": case["image_format"],
        "prompt_sha256": case["prompt_sha256"],
        "prompt_chars": case["prompt_chars"],
        "request_config": {
            "model": "ZDTaichu5.0-9B",
            "endpoint": model.backend.endpoint,
            "max_new_tokens": model.backend.max_new_tokens,
            "temperature": model.backend.temperature,
            "enable_thinking": model.backend.enable_thinking,
            "timeout_s": model.backend.timeout,
            "stream": False,
        },
        "timing_ms": {
            "end_to_end_ms": elapsed_ms,
            "request_wall_ms": request_wall_ms,
            "production_total_ms": production_total_ms,
            "image_prepare_ms": timers.ms("image_prepare"),
            "request_build_ms": round(
                timers.ms("build_messages") + timers.ms("build_payload"), 3
            ),
            "build_messages_ms": timers.ms("build_messages"),
            "build_payload_ms": timers.ms("build_payload"),
            "http_roundtrip_ms": timers.ms("http_roundtrip"),
            "assistant_extract_ms": timers.ms("assistant_extract"),
            "component_sum_ms": component_sum_ms,
            "unaccounted_ms": (
                None
                if request_wall_ms is None or component_sum_ms is None
                else round(request_wall_ms - component_sum_ms, 3)
            ),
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
            None
            if not isinstance(evidence.get("reasoning_content"), str)
            else len(evidence["reasoning_content"])
        ),
        "assistant_content": evidence.get("assistant_content"),
        "reasoning_content": evidence.get("reasoning_content"),
        "http_status": evidence.get("http_status"),
        "success": bool(metadata.get("status") == "success") if metadata else False,
        "decision_status": metadata.get("status"),
        "parse_success": bool(metadata.get("decision")) if metadata else False,
        "intent_success": bool(metadata.get("intent")) if metadata else False,
        "error": error or metadata.get("error_message"),
        "decision": (
            None
            if not metadata.get("decision")
            else metadata["decision"]
        ),
        "directive": (
            None
            if not metadata.get("directive")
            else metadata["directive"]
        ),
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
    if not values:
        return {
            "count": 0,
            "mean": None,
            "median": None,
            "min": None,
            "max": None,
            "stdev": None,
            "p95": None,
        }
    ordered = sorted(float(value) for value in values)
    p95 = ordered[min(len(ordered) - 1, max(0, math.ceil(0.95 * len(ordered)) - 1))]
    return {
        "count": len(ordered),
        "mean": round(statistics.mean(ordered), 3),
        "median": round(statistics.median(ordered), 3),
        "min": round(ordered[0], 3),
        "max": round(ordered[-1], 3),
        "stdev": (
            round(statistics.stdev(ordered), 3) if len(ordered) > 1 else None
        ),
        "p95": round(p95, 3),
    }


def _summary(records: list[dict], cases: list[dict], run_id: str) -> dict:
    measured = [row for row in records if row["phase"] == "measured"]
    out_cases = []
    for case in cases:
        rows = [row for row in measured if row["case_id"] == case["case_id"]]
        successes = [row for row in rows if row["success"]]
        fields = {
            "end_to_end_ms": [row["timing_ms"]["end_to_end_ms"] for row in rows if row["timing_ms"]["end_to_end_ms"] is not None],
            "request_wall_ms": [row["timing_ms"]["request_wall_ms"] for row in rows if row["timing_ms"]["request_wall_ms"] is not None],
            "image_prepare_ms": [row["timing_ms"]["image_prepare_ms"] for row in rows if row["timing_ms"]["image_prepare_ms"] is not None],
            "request_build_ms": [row["timing_ms"]["request_build_ms"] for row in rows if row["timing_ms"]["request_build_ms"] is not None],
            "http_roundtrip_ms": [row["timing_ms"]["http_roundtrip_ms"] for row in rows if row["timing_ms"]["http_roundtrip_ms"] is not None],
            "response_parse_ms": [row["timing_ms"]["response_parse_ms"] for row in rows if row["timing_ms"]["response_parse_ms"] is not None],
            "server_generation_ms": [row["timing_ms"]["server_generation_ms"] for row in rows if row["timing_ms"]["server_generation_ms"] is not None],
            "input_tokens": [row["input_tokens"] for row in rows if row["input_tokens"] is not None],
            "output_tokens": [row["output_tokens"] for row in rows if row["output_tokens"] is not None],
            "output_chars": [row["output_chars"] for row in rows if row["output_chars"] is not None],
            "reasoning_chars": [row["reasoning_chars"] for row in rows if row["reasoning_chars"] is not None],
        }
        out_cases.append(
            {
                "case_id": case["case_id"],
                "description": case["description"],
                "image_path": case["image_path"],
                "image_sha256": case["image_sha256"],
                "image_width": case["image_width"],
                "image_height": case["image_height"],
                "image_format": case["image_format"],
                "image_size_bytes": case["image_size_bytes"],
                "image_source_round": case["image_source_round"],
                "image_source_frame_id": case["image_source_frame_id"],
                "prompt_sha256": case["prompt_sha256"],
                "prompt_chars": case["prompt_chars"],
                "native_prompt_sha256": case["native_prompt_sha256"],
                "native_prompt_used": case["native_prompt_used"],
                "measured_count": len(rows),
                "success_count": len(successes),
                "failure_count": len(rows) - len(successes),
                "parse_success_count": sum(1 for row in rows if row["parse_success"]),
                "intent_success_count": sum(1 for row in rows if row["intent_success"]),
                "stats": {name: _stats(values) for name, values in fields.items()},
                "samples": [
                    {
                        "repeat": row["repeat"],
                        "intent_id": row["intent_id"],
                        "server_response_id": row["request_evidence"].get(
                            "server_response_id"
                        ),
                        "success": row["success"],
                        "parse_success": row["parse_success"],
                        "request_wall_ms": row["timing_ms"]["request_wall_ms"],
                        "output_tokens": row["output_tokens"],
                        "output_chars": row["output_chars"],
                        "reasoning_chars": row["reasoning_chars"],
                    }
                    for row in rows
                ],
            }
        )
    by_id = {item["case_id"]: item for item in out_cases}
    a = by_id.get("A_normal")
    b = by_id.get("B_obstacle")
    comparison = None
    if a and b:
        comparison = {
            "note": "Descriptive difference only; n=3 per case, no causal claim.",
            "request_wall_mean_b_minus_a_ms": (
                None
                if a["stats"]["request_wall_ms"]["mean"] is None
                or b["stats"]["request_wall_ms"]["mean"] is None
                else round(
                    b["stats"]["request_wall_ms"]["mean"]
                    - a["stats"]["request_wall_ms"]["mean"],
                    3,
                )
            ),
            "server_generation_mean_b_minus_a_ms": (
                None
                if a["stats"]["server_generation_ms"]["mean"] is None
                or b["stats"]["server_generation_ms"]["mean"] is None
                else round(
                    b["stats"]["server_generation_ms"]["mean"]
                    - a["stats"]["server_generation_ms"]["mean"],
                    3,
                )
            ),
            "output_tokens_mean_b_minus_a": (
                None
                if a["stats"]["output_tokens"]["mean"] is None
                or b["stats"]["output_tokens"]["mean"] is None
                else round(
                    b["stats"]["output_tokens"]["mean"]
                    - a["stats"]["output_tokens"]["mean"],
                    3,
                )
            ),
        }
    return {
        "schema_version": "1",
        "task": "M1-VLN-PERF-01",
        "run_id": run_id,
        "generated_utc": utc_now(),
        "raw_jsonl": "latency_raw.jsonl",
        "model": {
            "id": "ZDTaichu5.0-9B",
            "endpoint": MODEL_URL,
            "model_path": "/home/gaosong/models/ZDTaichu5.0-9B",
            "request_format": "OpenAI-compatible chat/completions used by the project client",
        },
        "measurement": {
            "clock": "time.perf_counter",
            "warmup_per_case": 1,
            "measured_per_case": 3,
            "requests_total": len(records),
            "warmup_records": len(records) - len(measured),
            "measured_records": len(measured),
            "timing_definitions": {
                "request_wall_ms": "production model duration around one model.generate call: image load/encode + message/payload build + HTTP + assistant extraction",
                "http_roundtrip_ms": "in-situ _post_once duration; subset of request_wall_ms",
                "image_prepare_ms": "in-situ load_image_part duration (read + validate + base64)",
                "request_build_ms": "in-situ build_image_messages + _build_payload durations",
                "response_parse_ms": "production total_duration minus model duration: parse_visual_decision + verify_visual_decision + to_agent_intent",
                "end_to_end_ms": "outer wall clock around generate_and_decide",
                "server_generation_ms": "response generation_time * 1000; unit inferred from magnitude, raw value retained",
            },
            "overlap_rule": "http_roundtrip_ms, image_prepare_ms and request_build_ms are subsets of request_wall_ms; they are not added to it.",
        },
        "cases": out_cases,
        "comparison": comparison,
        "unknown_or_unavailable": [
            "time_to_first_token_ms: non-streaming request",
            "server-side image decode/preprocess time",
            "Taichu GPU kernel time; generation_time is server-reported, not a GPU profile",
            "server queueing time",
            "Kernel/CARLA/navigation time: excluded by design",
        ],
        "service_health_start": records[0].get("service_health_before") if records else None,
        "service_health_end": records[-1].get("service_health_after") if records else None,
        "gpu_start": records[0].get("gpu_before") if records else None,
        "gpu_end": records[-1].get("gpu_after") if records else None,
        "records": len(records),
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--result-json", default=str(DEFAULT_RESULT))
    parser.add_argument("--out-dir", default=str(DEFAULT_OUT))
    parser.add_argument("--case-a-image", default=None)
    parser.add_argument("--case-b-image", default=None)
    parser.add_argument("--warmups", type=int, default=1)
    parser.add_argument("--repeats", type=int, default=3)
    parser.add_argument("--max-new-tokens", type=int, default=4096)
    parser.add_argument("--timeout", type=float, default=360.0)
    parser.add_argument("--sleep-between-s", type=float, default=1.0)
    parser.add_argument("--skip-gpu", action="store_true")
    args = parser.parse_args()
    if args.warmups < 0 or args.repeats < 1:
        parser.error("warmups >= 0 and repeats >= 1 are required")

    result_path = Path(args.result_json).resolve()
    if not result_path.exists():
        raise SystemExit(f"missing result JSON: {result_path}")
    result = json.loads(result_path.read_text(encoding="utf-8"))
    out_dir = Path(args.out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    run_id = f"vln-perf-01-{datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')}"

    health = service_state()
    if not health.get("health") or health["health"].get("status") != "ok":
        print(json.dumps({"status": "BLOCKED", "health": health}, ensure_ascii=False))
        return 3
    models = health.get("models") or []
    if "ZDTaichu5.0-9B" not in models:
        print(json.dumps({"status": "BLOCKED", "health": health}, ensure_ascii=False))
        return 3

    # Build both cases before any request; both use the prompt from round 1.
    case_a = _case_from_result(
        result,
        case_id="A_normal",
        image_round=1,
        prompt_round=1,
        description="DEMO-08A round 1 normal startup frame, no injected obstacle",
    )
    case_b = _case_from_result(
        result,
        case_id="B_obstacle",
        image_round=3,
        prompt_round=1,
        description=(
            "DEMO-08A round 3 frame after the primary cone was injected; "
            "paired with the same round-1 prompt to isolate the image"
        ),
    )
    if args.case_a_image:
        case_a = _override_image(case_a, Path(args.case_a_image).resolve())
    if args.case_b_image:
        case_b = _override_image(case_b, Path(args.case_b_image).resolve())

    model = ServerImageModelClient(
        backend=ZDTaichuServerBackend(
            max_new_tokens=args.max_new_tokens,
            timeout=args.timeout,
            temperature=0.0,
            enable_thinking=True,
        )
    )
    gpu_idle = [] if args.skip_gpu else _gpu_idle_samples()
    records = []
    raw_path = out_dir / "latency_raw.jsonl"
    with open(raw_path, "w", encoding="utf-8") as raw:
        for case in (case_a, case_b):
            total = args.warmups + args.repeats
            for run_index in range(total):
                phase = "warmup" if run_index < args.warmups else "measured"
                repeat = run_index + 1
                record = _one_request(
                    model,
                    case,
                    run_id=run_id,
                    phase=phase,
                    repeat=repeat,
                )
                if args.skip_gpu:
                    record["gpu_before"] = None
                    record["gpu_after"] = None
                records.append(record)
                raw.write(json.dumps(record, ensure_ascii=False) + "\n")
                raw.flush()
                print(
                    json.dumps(
                        {
                            "case": case["case_id"],
                            "phase": phase,
                            "repeat": repeat,
                            "http_status": record["http_status"],
                            "success": record["success"],
                            "request_wall_ms": record["timing_ms"][
                                "request_wall_ms"
                            ],
                            "server_generation_ms": record["timing_ms"][
                                "server_generation_ms"
                            ],
                            "output_tokens": record["output_tokens"],
                            "output_chars": record["output_chars"],
                        },
                        ensure_ascii=False,
                    ),
                    flush=True,
                )
                if run_index + 1 < total and args.sleep_between_s > 0:
                    time.sleep(args.sleep_between_s)

    summary = _summary(records, (case_a, case_b), run_id)
    summary["gpu_idle_samples_before_run"] = gpu_idle
    summary["result_json_source"] = str(result_path)
    summary["raw_jsonl_path"] = str(raw_path)
    (out_dir / "latency_summary.json").write_text(
        json.dumps(summary, indent=1, ensure_ascii=False), encoding="utf-8"
    )
    print(f"wrote {raw_path}")
    print(f"wrote {out_dir / 'latency_summary.json'}")
    failed = [
        row
        for row in records
        if row["phase"] == "measured" and not row["success"]
    ]
    return 0 if not failed else 2


def _override_image(case: dict, path: Path) -> dict:
    if not path.exists():
        raise SystemExit(f"missing override image: {path}")
    with Image.open(path) as image:
        width, height = image.size
        image_format = image.format
        rgb = image.convert("RGB").tobytes()
    updated = dict(case)
    updated.update(
        {
            "image_path": str(path),
            "image_sha256": sha256_file(path),
            "image_size_bytes": path.stat().st_size,
            "image_width": width,
            "image_height": height,
            "image_format": image_format,
            "frame": {
                "frame_id": 0,
                "timestamp": 0.0,
                "width": width,
                "height": height,
                "rgb": rgb,
                "source": "benchmark.override",
            },
        }
    )
    return updated


if __name__ == "__main__":
    raise SystemExit(main())
