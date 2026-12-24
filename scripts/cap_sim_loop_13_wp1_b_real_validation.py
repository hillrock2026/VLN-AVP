#!/usr/bin/env python
"""CAP-SIM-LOOP-13-WP1-B validation wrapper.

Runs the unmodified production ``scripts/cap130102_graph_parking.py`` in the
read-only ``--live-planning --live-integration-only`` mode (no Kernel session,
no authorization, no vehicle motion) while recording the original production
ray-query metadata and per-cell raw capture records that the production
artifact writer does not persist.

Only two in-process observation hooks are installed:

* ``north_w6_required_region_capture.cast_ray_query`` is wrapped to append
  every production query result (origin/endpoint/hits/attribution/errors) to
  an in-memory log; the returned object is unchanged.
* ``live_planning.capture_live_occupancy`` is wrapped to persist the raw query
  log and the capture's own ``capture_cells`` into ``<out>/graph/`` after the
  real capture finishes.

No production module or threshold is modified.
"""

from __future__ import annotations

import json
import re
import runpy
import sys
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
for _path in (str(REPO_ROOT / "src"), str(REPO_ROOT / "scripts")):
    if _path not in sys.path:
        sys.path.insert(0, _path)

import vln.carla.live_planning as live_planning  # noqa: E402
import vln.carla.north_w6_required_region_capture as nwrc  # noqa: E402

_CELL_ID_RE = re.compile(r"(x\d+_y\d+)(?:_rev)?$")


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _output_dir_from_argv(argv: list[str]) -> Path:
    for index, item in enumerate(argv):
        if item == "--output-dir" and index + 1 < len(argv):
            raw = argv[index + 1]
        elif item.startswith("--output-dir="):
            raw = item.split("=", 1)[1]
        else:
            continue
        path = Path(raw)
        if not path.is_absolute():
            path = REPO_ROOT / path
        return path.resolve()
    raise SystemExit("--output-dir is required by the validation wrapper")


def _write_json(path: Path, payload) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=2, sort_keys=True, default=str, ensure_ascii=False)
        + "\n",
        encoding="utf-8",
    )


def main() -> int:
    forwarded = list(sys.argv[1:])
    output_dir = _output_dir_from_argv(forwarded)
    graph_dir = output_dir / "graph"

    state: dict = {"active_log": None, "capture_index": 0, "captures": []}
    original_cast_ray_query = nwrc.cast_ray_query

    def recording_cast_ray_query(*args, **kwargs):
        query = original_cast_ray_query(*args, **kwargs)
        log = state["active_log"]
        if log is not None:
            query_id = str(getattr(query, "query_id", "") or "")
            match = _CELL_ID_RE.search(query_id)
            record = dict(query.to_metadata())
            record["cell_id"] = match.group(1) if match else None
            record["reverse_retry"] = query_id.endswith("_rev") or (
                str(getattr(query, "purpose", "") or "")
                == "horizontal_cross_section_reverse_origin_retry"
            )
            record["recorded_utc"] = _utc_now()
            log.append(record)
        return query

    nwrc.cast_ray_query = recording_cast_ray_query

    original_capture_live_occupancy = live_planning.capture_live_occupancy

    def recording_capture_live_occupancy(*args, **kwargs):
        index = state["capture_index"]
        state["capture_index"] = index + 1
        log: list[dict] = []
        state["active_log"] = log
        capture = None
        error = None
        try:
            capture = original_capture_live_occupancy(*args, **kwargs)
            return capture
        except Exception as exc:  # noqa: BLE001 - persist raw evidence anyway
            error = f"{type(exc).__name__}: {exc}"
            raise
        finally:
            state["active_log"] = None
            meta = {
                "capture_index": index,
                "written_utc": _utc_now(),
                "run_id": kwargs.get("run_id"),
                "scene_id": kwargs.get("scene_id"),
                "polygon": kwargs.get("polygon"),
                "error": error,
                "raw_query_count": len(log),
                "reverse_query_count": sum(
                    1 for item in log if item.get("reverse_retry")
                ),
            }
            if capture is not None:
                grid = capture.grid
                counts: dict[str, int] = {}
                for status in grid.statuses:
                    counts[status] = counts.get(status, 0) + 1
                meta.update(
                    {
                        "captured_at_utc": capture.captured_at_utc,
                        "frame_before": capture.frame_before,
                        "frame_after": capture.frame_after,
                        "scene_id": capture.occupancy.scene_id,
                        "grid": {
                            "origin_x": grid.origin_x,
                            "origin_y": grid.origin_y,
                            "step_m": grid.step_m,
                            "nx": grid.nx,
                            "ny": grid.ny,
                            "cell_count": len(grid.statuses),
                            "coverage_bounds": list(grid.coverage_bounds),
                        },
                        "status_counts": counts,
                        "original_status_counts": dict(
                            capture.original_status_counts
                        ),
                        "ego_excluded_cell_count": capture.ego_excluded_cell_count,
                        "spec": dict(capture.spec_metadata),
                        "raw_cell_count": len(capture.capture_cells),
                    }
                )
                _write_json(
                    graph_dir / f"raw_capture_{index:02d}_cells.json",
                    {
                        "meta": meta,
                        "cells": list(capture.capture_cells),
                    },
                )
            _write_json(
                graph_dir / f"raw_capture_{index:02d}_queries.json",
                {
                    "meta": meta,
                    "queries": log,
                },
            )
            state["captures"].append(meta)
            _write_json(
                graph_dir / "raw_capture_index.json",
                {
                    "schema": "vln.cap_sim_loop_13_wp1_b.raw_capture_index.v1",
                    "wrapper_script": str(Path(__file__).resolve()),
                    "output_dir": str(output_dir),
                    "captures": state["captures"],
                },
            )

    live_planning.capture_live_occupancy = recording_capture_live_occupancy

    target_script = REPO_ROOT / "scripts" / "cap130102_graph_parking.py"
    sys.argv = [str(target_script)] + forwarded
    try:
        runpy.run_path(str(target_script), run_name="__main__")
    except SystemExit as exc:
        code = exc.code
        if code is None:
            return 0
        return code if isinstance(code, int) else 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
