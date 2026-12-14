"""Bridge archived acquisition episodes into the existing LEARN-04 pipeline.

There is no second learning framework here: :func:`run_learning_pipeline`
delegates to :func:`vln.learning.trajectory_skills.mvp.run_mvp`, which already
runs ingest -> canonical trajectories -> behavior discovery -> contract
candidate generation -> offline validation and writes a self-contained run
directory. The bridge only exists to give CAP-18 an explicit, tested entry
point and to keep the acquisition output root as the single evidence source.
"""

from __future__ import annotations

from pathlib import Path
from typing import Optional, Sequence

from vln.learning.trajectory_skills.mvp import DEFAULT_MERGE_DISTANCE, run_mvp


def run_learning_pipeline(
    *,
    evidence_root: str | Path,
    runs_root: str | Path,
    run_id: Optional[str] = None,
    holdout_scenes: Sequence[str] = (),
    train_scenes: Sequence[str] = (),
    merge_distance: float = DEFAULT_MERGE_DISTANCE,
    repo_root: str | Path | None = None,
) -> dict:
    """Run the existing LEARN-04 MVP over an acquisition evidence root."""

    return run_mvp(
        evidence_root=evidence_root,
        runs_root=runs_root,
        run_id=run_id,
        holdout_scenes=tuple(holdout_scenes),
        train_scenes=tuple(train_scenes),
        merge_distance=float(merge_distance),
        stage="all",
        require_real_episodes=True,
        repo_root=repo_root,
    )


__all__ = ["run_learning_pipeline"]