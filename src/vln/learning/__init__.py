"""LEARN-01: adjacent passenger-car-park occupancy understanding dataset.

The package turns real CARLA parking evidence into traceable, schema-versioned
training samples. It never runs CARLA, never calls the VLM, and never treats a
model answer as ground truth.
"""

from __future__ import annotations

from .occupancy_schema import SCHEMA_VERSION

__all__ = ["SCHEMA_VERSION"]
