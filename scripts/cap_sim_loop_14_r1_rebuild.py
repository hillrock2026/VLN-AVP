#!/usr/bin/env python3
"""CAP-SIM-LOOP-14-R1: rebuild unified episodes with provenance validation.

Rebuilds the three real historical episodes (SUCCESS / FAILURE /
INCOMPLETE) through the R1 ownership-validated ingestion, verifies that
the original artifacts were not modified, and writes the R1 deliverables
into a fresh ``artifacts/cap-sim-loop-14-r1/`` directory:

- ``cap08c01_success_episode.json``
- ``cap08c01_attempt2_failure_episode.json``
- ``cap08c02_incomplete_episode.json``
- ``evidence_provenance_report.json`` (per-file association decisions)
- ``episode_hashes.json`` (episode + referenced-file hashes)

No CARLA, no model, no Kernel session, no vehicle motion.
"""

from __future__ import annotations

import argparse
import hashlib
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

import vln.carla  # noqa: F401,E402

from vln.learning.trajectory_skills.schema import (  # noqa: E402
    sha256_file,
    write_json_atomic,
)
from vln.memory import (  # noqa: E402
    EpisodeOutcome,
    ingest_run_result,
)

CASES = (
    ("cap08c01_success", "docs/evidence/cap-08c-01", EpisodeOutcome.SUCCESS),
    (
        "cap08c01_attempt2_failure",
        "docs/evidence/cap-08c-01-attempt2-session-mismatch",
        EpisodeOutcome.FAILURE,
    ),
    (
        "cap08c02_incomplete",
        "docs/evidence/vln-avp-cap-08c-02",
        EpisodeOutcome.INCOMPLETE,
    ),
)


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--out-dir", default="artifacts/cap-sim-loop-14-r1"
    )
    args = parser.parse_args()
    out_dir = REPO_ROOT / args.out_dir
    if out_dir.exists() and any(out_dir.iterdir()):
        print(
            f"REFUSED: output directory is not empty: {out_dir}",
            file=sys.stderr,
        )
        return 2

    # Snapshot the original artifacts before rebuilding so the report can
    # prove they were not modified by this rebuild.
    originals: dict[str, str] = {}
    for _name, run_rel, _expected in CASES:
        run_dir = REPO_ROOT / run_rel
        for path in sorted(run_dir.rglob("*")):
            if path.is_file() and path.suffix in (".json", ".jsonl"):
                key = str(path.relative_to(REPO_ROOT))
                originals[key] = sha256_file(path)

    provenance: list[dict] = []
    episode_files: dict[str, str] = {}
    failures: list[str] = []

    for name, run_rel, expected in CASES:
        episode = ingest_run_result(REPO_ROOT / run_rel, source="r1_rebuild")
        if episode.outcome != expected:
            failures.append(
                f"{name}: outcome {episode.outcome} != expected {expected}"
            )
            continue
        target = out_dir / f"{name}_episode.json"
        write_json_atomic(target, {"schema": "vln.parking.episode", **episode.to_dict()})
        episode_files[name] = str(target.relative_to(REPO_ROOT))
        for item in episode.evidence_association:
            provenance.append(
                {
                    "episode": name,
                    "episode_id": episode.episode_id,
                    "path": item["path"],
                    "kind": item["kind"],
                    "discovery": item["discovery"],
                    "signals": item["signals"],
                    "matched": item["matched"],
                    "ownership_basis": (
                        "run-declared identity field match"
                        if item["status"] == "VERIFIED"
                        else None
                    ),
                    "status": item["status"],
                    "included_in_episode": item["included"],
                    "rejection_reason": item["rejection"],
                }
            )
        # The primary result record association is implicit (always own).
        provenance.append(
            {
                "episode": name,
                "episode_id": episode.episode_id,
                "path": str((REPO_ROOT / run_rel / "result.json").relative_to(REPO_ROOT)),
                "kind": "parking_result",
                "discovery": "explicit run input",
                "signals": {},
                "matched": [f"task_id={episode.task_id}"],
                "ownership_basis": "the run's own result record",
                "status": "VERIFIED",
                "included_in_episode": True,
                "rejection_reason": None,
            }
        )

    if failures:
        for line in failures:
            print(f"OUTCOME_MISMATCH: {line}", file=sys.stderr)
        return 3

    # Post-rebuild integrity: originals untouched.
    modified = [
        key
        for key, digest in originals.items()
        if sha256_file(REPO_ROOT / key) != digest
    ]
    if modified:
        print(f"REFUSED: originals modified: {modified}", file=sys.stderr)
        return 4

    counts: dict[str, int] = {}
    for item in provenance:
        counts[item["status"]] = counts.get(item["status"], 0) + 1
    write_json_atomic(
        out_dir / "evidence_provenance_report.json",
        {
            "schema": "vln.parking.episode_provenance_report.v1",
            "cases": [
                {"name": name, "run_dir": run_rel}
                for name, run_rel, _ in CASES
            ],
            "association_counts": counts,
            "decisions": provenance,
        },
    )
    hashes = {
        "episode_files": {
            name: _sha256(REPO_ROOT / rel) for name, rel in episode_files.items()
        },
        "original_artifacts_untouched": not modified,
        "original_artifact_hashes": dict(sorted(originals.items())),
    }
    write_json_atomic(out_dir / "episode_hashes.json", hashes)
    for name, rel in episode_files.items():
        print(f"rebuilt {name} -> {rel}")
    print(
        "provenance decisions: "
        + ", ".join(f"{key}={value}" for key, value in sorted(counts.items()))
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
