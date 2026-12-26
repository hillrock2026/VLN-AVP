#!/usr/bin/env python3
"""Backend benchmark for real saved VLN-AVP multimodal requests.

Sends the exact saved prompt/image with the original token budget and thinking
setting. Each workload is measured with a non-streaming request (exact server
usage) and a streaming request (TTFT / chunk timing). No service restart and no
generation-parameter change.
"""

from __future__ import annotations

import argparse
import base64
import hashlib
import json
import subprocess
import sys
import time
import urllib.request
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path("/home/gaosong/workspace/Agentic_Program/VLN-AVP")
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))

from vln.nav.target_binding import parse_binding_decision  # noqa: E402


def utc():
    return datetime.now(timezone.utc).isoformat()


def gpu_snapshot():
    out = subprocess.run(
        [
            "nvidia-smi",
            "--query-gpu=index,utilization.gpu,memory.used,memory.total,power.draw,temperature.gpu",
            "--format=csv,noheader,nounits",
        ],
        capture_output=True,
        text=True,
        check=False,
    ).stdout.strip()
    return out


def build_messages(entry: dict) -> list:
    path = Path(entry["image"])
    encoded = base64.b64encode(path.read_bytes()).decode("ascii")
    return [
        {
            "role": "user",
            "content": [
                {"type": "image_url", "image_url": {"url": "data:image/png;base64," + encoded}},
                {"type": "text", "text": entry["prompt"]},
            ],
        }
    ]


def post_json(url: str, body: dict, timeout: float):
    data = json.dumps(body, ensure_ascii=False).encode("utf-8")
    request = urllib.request.Request(
        url, data=data, headers={"Content-Type": "application/json"}, method="POST"
    )
    started = time.monotonic()
    with urllib.request.urlopen(request, timeout=timeout) as response:
        raw = response.read()
    elapsed = time.monotonic() - started
    return json.loads(raw), elapsed


def post_stream(url: str, body: dict, timeout: float):
    data = json.dumps(body, ensure_ascii=False).encode("utf-8")
    request = urllib.request.Request(
        url, data=data, headers={"Content-Type": "application/json"}, method="POST"
    )
    started = time.monotonic()
    events = []
    finish_reason = None
    with urllib.request.urlopen(request, timeout=timeout) as response:
        for raw in response:
            now = time.monotonic()
            line = raw.decode("utf-8", "replace").strip()
            if not line.startswith("data:"):
                continue
            payload = line[5:].strip()
            if payload == "[DONE]":
                break
            try:
                event = json.loads(payload)
            except ValueError:
                continue
            choice = (event.get("choices") or [{}])[0]
            delta = choice.get("delta") or {}
            text = delta.get("content") or ""
            reasoning = delta.get("reasoning_content") or ""
            if choice.get("finish_reason"):
                finish_reason = choice["finish_reason"]
            if text or reasoning:
                events.append(
                    {
                        "t_ms": round((now - started) * 1000.0, 3),
                        "content": text,
                        "reasoning": reasoning,
                    }
                )
    total = time.monotonic() - started
    return events, total, finish_reason


def summarize_stream(events, total, finish_reason):
    intervals = []
    previous = 0.0
    for event in events:
        intervals.append(round(event["t_ms"] - previous, 3))
        previous = event["t_ms"]
    content = "".join(e["content"] for e in events)
    reasoning = "".join(e["reasoning"] for e in events)
    return {
        "chunks": len(events),
        "ttft_ms": events[0]["t_ms"] if events else None,
        "total_ms": round(total * 1000.0, 3),
        "finish_reason": finish_reason,
        "content": content,
        "reasoning": reasoning,
        "content_chars": len(content),
        "reasoning_chars": len(reasoning),
        "intervals_ms": intervals,
    }


def parse_output(entry: dict, text: str):
    if entry.get("parse") != "binding":
        return None
    try:
        decision = parse_binding_decision(text, ("A", "B"))
        return {"occupancies": decision.occupancies, "selected": decision.selected}
    except Exception as error:
        return {"error": f"{type(error).__name__}: {error}"}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", required=True)
    parser.add_argument("--base-url", default="http://127.0.0.1:8100")
    parser.add_argument("--model", default="ZDTaichu5.0-9B")
    parser.add_argument("--output", required=True)
    parser.add_argument("--repeats", type=int, default=2)
    parser.add_argument("--timeout", type=float, default=300.0)
    parser.add_argument("--entries", default=None, help="comma-separated workload names")
    parser.add_argument(
        "--include-template-kwargs",
        action="store_true",
        help="also send chat_template_kwargs for vLLM/OpenAI backends",
    )
    args = parser.parse_args(argv)
    manifest = json.loads(Path(args.manifest).read_text(encoding="utf-8"))
    entries = manifest["entries"]
    if args.entries:
        wanted = {item.strip() for item in args.entries.split(",") if item.strip()}
        entries = [entry for entry in entries if entry["name"] in wanted]
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    url = args.base_url.rstrip("/") + "/v1/chat/completions"
    samples = []
    for repeat in range(1, args.repeats + 1):
        for entry in entries:
            prep_started = time.monotonic()
            messages = build_messages(entry)
            body = {
                "model": args.model,
                "messages": messages,
                "temperature": entry.get("temperature", 0.0),
                "max_tokens": int(entry["max_tokens"]),
                "enable_thinking": bool(entry.get("enable_thinking", True)),
                "stream": False,
            }
            if args.include_template_kwargs:
                body["chat_template_kwargs"] = {
                    "enable_thinking": bool(entry.get("enable_thinking", True))
                }
            prep_ms = round((time.monotonic() - prep_started) * 1000.0, 3)
            gpu_before = gpu_snapshot()
            try:
                response, total = post_json(url, body, args.timeout)
                status = "ok"
                error = None
            except Exception as exc:
                response = {}
                total = None
                status = "error"
                error = f"{type(exc).__name__}: {exc}"
            choice = (response.get("choices") or [{}])[0]
            message = choice.get("message") or {}
            content = message.get("content") or ""
            reasoning = message.get("reasoning_content") or ""
            nonstream = {
                "status": status,
                "error": error,
                "prep_ms": prep_ms,
                "http_ms": None if total is None else round(total * 1000.0, 3),
                "server_generation_s": response.get("generation_time"),
                "usage": response.get("usage"),
                "finish_reason": choice.get("finish_reason"),
                "content": content,
                "reasoning": reasoning,
                "content_chars": len(content),
                "reasoning_chars": len(reasoning),
                "parsed": parse_output(entry, content),
                "gpu_before": gpu_before,
                "gpu_after": gpu_snapshot(),
            }
            # streaming measurement (same prompt/image/params)
            stream_body = dict(body)
            stream_body["stream"] = True
            try:
                events, stream_total, finish_reason = post_stream(
                    url, stream_body, args.timeout
                )
                stream = summarize_stream(events, stream_total, finish_reason)
                stream["status"] = "ok"
                stream["error"] = None
                stream["prep_ms"] = prep_ms
                stream["parsed"] = parse_output(entry, stream["content"])
            except Exception as exc:
                stream = {
                    "status": "error",
                    "error": f"{type(exc).__name__}: {exc}",
                    "prep_ms": prep_ms,
                }
            record = {
                "schema": "vln.cap11a.post02.request_sample.v1",
                "repeat": repeat,
                "workload": entry["name"],
                "skill": entry["skill"],
                "prompt_chars": entry["prompt_chars"],
                "image_sha256": entry["image_sha256"],
                "image_bytes": entry["image_bytes"],
                "max_tokens": entry["max_tokens"],
                "enable_thinking": entry["enable_thinking"],
                "temperature": entry["temperature"],
                "url": url,
                "nonstream": nonstream,
                "stream": stream,
                "historical_output": entry.get("historical_output"),
                "utc": utc(),
            }
            samples.append(record)
            with (output / "samples.jsonl").open("a", encoding="utf-8") as handle:
                handle.write(json.dumps(record, ensure_ascii=False) + "\n")
            print(
                json.dumps(
                    {
                        "repeat": repeat,
                        "workload": entry["name"],
                        "nonstream_ms": nonstream["http_ms"],
                        "usage": nonstream["usage"],
                        "stream_ttft_ms": stream.get("ttft_ms"),
                        "stream_total_ms": stream.get("total_ms"),
                        "status": nonstream["status"],
                    },
                    ensure_ascii=False,
                ),
                flush=True,
            )
    summary = {
        "schema": "vln.cap11a.post02.benchmark_summary.v1",
        "url": url,
        "model": args.model,
        "repeats": args.repeats,
        "workloads": [entry["name"] for entry in entries],
        "samples": len(samples),
        "finished_utc": utc(),
    }
    (output / "summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
