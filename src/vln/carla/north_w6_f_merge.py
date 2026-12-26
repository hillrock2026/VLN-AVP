"""F-stage merge of targeted CARLA evidence with the C03 merged grid.

The merge is append-only with respect to sources: every changed cell retains the
old C03 source(s) and adds the F source. Conflicting evidence is never resolved
by last-write-wins. KNOWN_OBSTACLE is never downgraded to CLEAR.
"""

from __future__ import annotations

import copy
import hashlib
import json
from pathlib import Path
from typing import Any, Mapping, Optional

from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
)

__all__ = [
    "F_SOURCE_ROLE",
    "merge_cell_status",
    "merge_evidence",
]

F_SOURCE_ROLE = "targeted_carLa_capture_01"
MERGE_RULE_ID = "cap-12-03-07-03-03-03f/f-evidence-merge/1"
GRID_NX = 104


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _relative(path: Path, repo_root: Path) -> str:
    try:
        return str(path.resolve().relative_to(repo_root))
    except ValueError:
        return str(path.resolve())


def merge_cell_status(old: str, new: str) -> tuple[str, Optional[str]]:
    """Conservative old/new merge; never erases an obstacle or clear proof."""

    for status in (old, new):
        if status not in (STATUS_CLEAR, STATUS_KNOWN, STATUS_UNKNOWN):
            raise ValueError(f"unsupported status {status!r}")
    if old == new:
        return old, None
    if old == STATUS_UNKNOWN:
        if new == STATUS_CLEAR:
            return STATUS_CLEAR, None
        if new == STATUS_KNOWN:
            return STATUS_KNOWN, None
        return STATUS_UNKNOWN, None
    if old == STATUS_CLEAR:
        if new == STATUS_KNOWN:
            return STATUS_UNKNOWN, "OLD_CLEAR_VS_NEW_OBSTACLE_CONFLICT"
        return STATUS_CLEAR, "NEW_UNKNOWN_DOES_NOT_INVALIDATE_OLD_CLEAR"
    # old KNOWN_OBSTACLE
    if new == STATUS_CLEAR:
        return STATUS_KNOWN, "KNOWN_OBSTACLE_NOT_DOWNGRADED_TO_CLEAR"
    return STATUS_KNOWN, None


def _f_source(
    cell: Mapping[str, Any],
    *,
    file_key: str,
    run_id: str,
    env_names: Mapping[str, str],
) -> dict:
    object_ids = set(cell.get("vertical_query", {}).get("body_object_ids") or [])
    object_ids |= set(cell.get("vertical_query", {}).get("envelope_object_ids") or [])
    object_ids |= set(cell.get("horizontal_evidence", {}).get("object_ids") or [])
    object_ids |= set(
        cell.get("targeted_evidence", {}).get("confirmed_object_ids") or []
    )
    ordered_ids = sorted(str(value) for value in object_ids)
    return {
        "source": "f",
        "source_role": F_SOURCE_ROLE,
        "source_cell_id": cell["cell_id"],
        "source_status": cell["final_status"],
        "source_cause": cell.get("final_cause"),
        "source_run_id": cell.get("run_id", run_id),
        "source_timestamp_utc": cell.get("evidence_timestamp_utc"),
        "source_query_ids": list(cell.get("raw_query_ids") or []),
        "source_file": file_key,
        "role": cell.get("role"),
        "region_id": cell.get("region_id"),
        "missing_cause": cell.get("missing_cause"),
        "object_ids": ordered_ids,
        "object_names": [
            env_names[object_id]
            for object_id in ordered_ids
            if object_id in env_names
        ],
        "unresolved_object_ids": list(
            cell.get("targeted_evidence", {}).get("unresolved_object_ids") or []
        ),
    }


def merge_evidence(
    *,
    c03_dir: Path,
    capture_dir: Path,
    out_dir: Path,
    repo_root: Path,
    generated_utc: str,
) -> dict:
    c03_classification = json.loads(
        (c03_dir / "path_corridor_classification.json").read_text(
            encoding="utf-8"
        )
    )
    c03_geometry = json.loads(
        (c03_dir / "corridor_geometry.json").read_text(encoding="utf-8")
    )
    c03_provenance = json.loads(
        (c03_dir / "cell_provenance.json").read_text(encoding="utf-8")
    )
    f_cells_payload = json.loads(
        (capture_dir / "cell_evidence.json").read_text(encoding="utf-8")
    )
    f_summary = json.loads(
        (capture_dir / "capture_summary.json").read_text(encoding="utf-8")
    )
    environment_objects = json.loads(
        (capture_dir / "environment_objects.json").read_text(encoding="utf-8")
    )["objects"]
    env_names = {
        str(item["object_id"]): item.get("name")
        for item in environment_objects
        if item.get("name")
    }
    capture_plan = json.loads(
        (capture_dir / "capture_plan.json").read_text(encoding="utf-8")
    )
    run_id = f_summary.get("run_id", "cap12030703303f01_r1")
    f_file_key = _relative(capture_dir / "cell_evidence.json", repo_root)

    f_by_index = {}
    for cell in f_cells_payload["cells"]:
        index = cell["iy"] * GRID_NX + cell["ix"]
        if index in f_by_index:
            raise ValueError(f"duplicate F cell index {index}")
        f_by_index[index] = cell
    target_indices = {
        item["cell_index"] for item in capture_plan["targets"]
    }
    if set(f_by_index) != target_indices:
        raise ValueError(
            "F cell evidence does not match capture plan targets: "
            f"missing={len(target_indices - set(f_by_index))} "
            f"extra={len(set(f_by_index) - target_indices)}"
        )

    provenance_by_index = {
        cell["merged_iy"] * GRID_NX + cell["merged_ix"]: cell
        for cell in c03_provenance["cells"]
    }
    out_cells = []
    out_provenance = []
    counts = {STATUS_CLEAR: 0, STATUS_KNOWN: 0, STATUS_UNKNOWN: 0}
    f_status_counts = {STATUS_CLEAR: 0, STATUS_KNOWN: 0, STATUS_UNKNOWN: 0}
    changed = 0
    conflicts = 0
    f_cells_merged = 0
    for cell in c03_classification["cells"]:
        index = cell["iy"] * GRID_NX + cell["ix"]
        old_status = cell["status"]
        provenance = provenance_by_index[index]
        old_sources = [copy.deepcopy(source) for source in provenance.get("sources", [])]
        f_cell = f_by_index.get(index)
        conflict = None
        rule = "unchanged"
        new_status = old_status
        if f_cell is not None:
            f_cells_merged += 1
            f_status = f_cell["final_status"]
            f_status_counts[f_status] = f_status_counts.get(f_status, 0) + 1
            new_status, conflict = merge_cell_status(old_status, f_status)
            old_sources.append(
                _f_source(
                    f_cell,
                    file_key=f_file_key,
                    run_id=run_id,
                    env_names=env_names,
                )
            )
            if new_status != old_status:
                changed += 1
                rule = f"OLD_{old_status} + F_{f_status} -> {new_status}"
            else:
                rule = f"OLD_{old_status} + F_{f_status} -> retain_{new_status}"
            if conflict:
                conflicts += 1
        counts[new_status] = counts.get(new_status, 0) + 1
        merged_cell = copy.deepcopy(cell)
        merged_cell["status"] = new_status
        merged_cell["cause"] = conflict
        merged_cell["conflict"] = conflict is not None
        merged_cell["merge_update_rule"] = rule
        merged_cell["source_count"] = len(old_sources)
        merged_cell["sources"] = [
            {
                "source": source.get("source"),
                "source_role": source.get("source_role"),
                "source_cell_id": source.get("source_cell_id"),
                "source_status": source.get("source_status"),
            }
            for source in old_sources
        ]
        out_cells.append(merged_cell)
        out_provenance.append(
            {
                "merged_cell_id": cell.get("cell_id"),
                "merged_ix": cell["ix"],
                "merged_iy": cell["iy"],
                "world_x_m": cell["x_m"],
                "world_y_m": cell["y_m"],
                "old_status": old_status,
                "new_status": new_status,
                "merged_status": new_status,
                "update_rule": rule,
                "conflict_reason": conflict,
                "f_target": f_cell is not None,
                "sources": old_sources,
            }
        )

    if len(out_cells) != 8320:
        raise ValueError("merged grid must contain 8320 cells")
    if f_cells_merged != len(target_indices):
        raise ValueError("not all F targets were merged")

    out_dir.mkdir(parents=True, exist_ok=False)
    classification_payload = copy.deepcopy(c03_classification)
    classification_payload.update(
        {
            "task_id": "CAP-12-03-07-03-03-03F",
            "generated_utc": generated_utc,
            "file": "path_corridor_classification.json",
            "purpose": (
                "C03 merged grid plus targeted F read-only CARLA evidence; "
                "UNKNOWN is never treated as CLEAR"
            ),
            "merge_rule_id": MERGE_RULE_ID,
            "f_capture": {
                "run_id": run_id,
                "capture_dir": _relative(capture_dir, repo_root),
                "cell_count": len(f_by_index),
                "status_counts": {
                    STATUS_CLEAR: f_status_counts[STATUS_CLEAR],
                    STATUS_KNOWN: f_status_counts[STATUS_KNOWN],
                    STATUS_UNKNOWN: f_status_counts[STATUS_UNKNOWN],
                },
            },
            "cell_status_counts": {
                **copy.deepcopy(c03_classification.get("cell_status_counts", {})),
                "merged_after_f": {
                    STATUS_CLEAR: counts[STATUS_CLEAR],
                    STATUS_KNOWN: counts[STATUS_KNOWN],
                    STATUS_UNKNOWN: counts[STATUS_UNKNOWN],
                },
            },
            "cells": out_cells,
        }
    )
    geometry_payload = copy.deepcopy(c03_geometry)
    geometry_payload.update(
        {
            "task_id": "CAP-12-03-07-03-03-03F",
            "generated_utc": generated_utc,
            "file": "corridor_geometry.json",
            "purpose": "C03 geometry plus targeted F evidence provenance",
            "merge_rule_id": MERGE_RULE_ID,
        }
    )
    geometry_payload["source_geometry"] = copy.deepcopy(
        c03_geometry.get("source_geometry", {})
    )
    geometry_payload["source_geometry"]["f"] = {
        "task_id": "CAP-12-03-07-03-03-03F",
        "run_id": run_id,
        "capture_dir": _relative(capture_dir, repo_root),
        "cell_count": len(f_by_index),
        "capture_plan_sha256": _sha256(capture_dir / "capture_plan.json"),
        "cell_evidence_sha256": _sha256(capture_dir / "cell_evidence.json"),
        "candidate_id": capture_plan["candidate"]["candidate_id"],
    }
    geometry_payload["merge_provenance"] = {
        "merge_rule_id": MERGE_RULE_ID,
        "sources": ["03a", "c02", "f"],
        "f_cell_count": len(f_by_index),
        "changed_cell_count": changed,
        "conflict_cell_count": conflicts,
    }
    provenance_payload = {
        "schema_version": "1",
        "task_id": "CAP-12-03-07-03-03-03F",
        "generated_utc": generated_utc,
        "merge_rule_id": MERGE_RULE_ID,
        "grid": c03_provenance.get("grid"),
        "f_capture": {
            "run_id": run_id,
            "capture_dir": _relative(capture_dir, repo_root),
            "cell_evidence_sha256": _sha256(capture_dir / "cell_evidence.json"),
        },
        "summary": {
            "merged_cell_count": len(out_cells),
            "f_target_count": len(f_by_index),
            "changed_cell_count": changed,
            "conflict_cell_count": conflicts,
        },
        "cells": out_provenance,
    }
    summary = {
        "schema_version": "1",
        "task_id": "CAP-12-03-07-03-03-03F",
        "generated_utc": generated_utc,
        "merge_rule_id": MERGE_RULE_ID,
        "c03_dir": _relative(c03_dir, repo_root),
        "capture_dir": _relative(capture_dir, repo_root),
        "f_run_id": run_id,
        "f_target_count": len(f_by_index),
        "f_status_counts": {
            STATUS_CLEAR: f_status_counts[STATUS_CLEAR],
            STATUS_KNOWN: f_status_counts[STATUS_KNOWN],
            STATUS_UNKNOWN: f_status_counts[STATUS_UNKNOWN],
        },
        "merged_status_counts": {
            STATUS_CLEAR: counts[STATUS_CLEAR],
            STATUS_KNOWN: counts[STATUS_KNOWN],
            STATUS_UNKNOWN: counts[STATUS_UNKNOWN],
        },
        "changed_cell_count": changed,
        "conflict_cell_count": conflicts,
        "rules": {
            "unknown+clear": "CLEAR",
            "unknown+obstacle": "KNOWN_OBSTACLE",
            "unknown+unknown": "UNKNOWN",
            "clear+obstacle": "UNKNOWN+conflict",
            "obstacle+clear": "KNOWN_OBSTACLE+conflict (never downgraded)",
            "clear+unknown": "CLEAR (new unresolved does not invalidate an old proof)",
        },
    }
    output_hashes = {}
    for name, payload in (
        ("path_corridor_classification.json", classification_payload),
        ("corridor_geometry.json", geometry_payload),
        ("cell_provenance.json", provenance_payload),
    ):
        path = out_dir / name
        path.write_text(
            json.dumps(payload, ensure_ascii=False, indent=1) + "\n",
            encoding="utf-8",
        )
        output_hashes[name] = _sha256(path)
    summary["output_file_sha256"] = dict(output_hashes)
    summary["output_file_sha256_note"] = (
        "merge_manifest.json cannot contain its own SHA256"
    )
    summary_path = out_dir / "merge_summary.json"
    summary_path.write_text(
        json.dumps(summary, ensure_ascii=False, indent=1) + "\n",
        encoding="utf-8",
    )
    output_hashes["merge_summary.json"] = _sha256(summary_path)
    manifest_inputs = [
        c03_dir / "path_corridor_classification.json",
        c03_dir / "corridor_geometry.json",
        c03_dir / "cell_provenance.json",
        c03_dir / "merge_summary.json",
        c03_dir / "merge_manifest.json",
        capture_dir / "capture_plan.json",
        capture_dir / "capture_summary.json",
        capture_dir / "cell_evidence.json",
        capture_dir / "raw_queries.json",
        capture_dir / "object_attribution.json",
    ]
    manifest = {
        "schema_version": "1",
        "task_id": "CAP-12-03-07-03-03-03F",
        "generated_utc": generated_utc,
        "merge_rule_id": MERGE_RULE_ID,
        "grid": c03_geometry.get("grid"),
        "inputs": {
            _relative(path, repo_root): _sha256(path)
            for path in manifest_inputs
        },
        "outputs": [
            {"file": name, "sha256": output_hashes[name]}
            for name in (
                "path_corridor_classification.json",
                "corridor_geometry.json",
                "cell_provenance.json",
                "merge_summary.json",
            )
        ],
        "changed_cell_count": changed,
        "conflict_cell_count": conflicts,
        "source_evidence_modified": False,
    }
    (out_dir / "merge_manifest.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=1) + "\n",
        encoding="utf-8",
    )
    return {
        "summary": summary,
        "manifest": manifest,
        "changed_cell_count": changed,
        "conflict_cell_count": conflicts,
        "f_status_counts": f_status_counts,
    }
