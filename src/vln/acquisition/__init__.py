"""CAP-18.01 multi-scene acquisition integration.

This package is intentionally thin. It does not define a second episode
format, runner or learning framework:

* :mod:`.scene_inventory` verifies a machine-readable scene inventory against
  the real measured geometry sources;
* :mod:`.campaign` turns that inventory into the existing
  ``vln.experiment.campaign.v1`` input consumed by
  ``scripts/ab03_06_experiment.py`` and into CAP-17 evidence-only commands;
* :mod:`.learning_ingest` delegates to the existing LEARN-04
  ``vln.learning.trajectory_skills.mvp.run_mvp`` orchestrator.
"""

from __future__ import annotations

from .campaign import (
    ACQUISITION_PLAN_SCHEMA,
    EVIDENCE_RUNNER,
    KERNEL_RUNNER,
    AcquisitionPlanError,
    build_acquisition_plan,
    build_evidence_plan,
    build_kernel_campaign,
    derive_repeat_subset,
    resolve_kernel_commands,
)
from .learning_ingest import run_learning_pipeline
from .scene_inventory import (
    SCENE_INVENTORY_SCHEMA,
    SceneGeometry,
    SceneInventory,
    SceneInventoryError,
    SceneSpec,
    load_scene_inventory,
    validate_scene_inventory,
)

__all__ = [
    "ACQUISITION_PLAN_SCHEMA",
    "EVIDENCE_RUNNER",
    "KERNEL_RUNNER",
    "SCENE_INVENTORY_SCHEMA",
    "AcquisitionPlanError",
    "SceneGeometry",
    "SceneInventory",
    "SceneInventoryError",
    "SceneSpec",
    "build_acquisition_plan",
    "build_evidence_plan",
    "build_kernel_campaign",
    "derive_repeat_subset",
    "load_scene_inventory",
    "resolve_kernel_commands",
    "run_learning_pipeline",
    "validate_scene_inventory",
]