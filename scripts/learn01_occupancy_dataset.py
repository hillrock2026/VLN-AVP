#!/usr/bin/env python3
"""Run the LEARN-01 occupancy dataset CLI without installing the package.

Usage:
    python scripts/learn01_occupancy_dataset.py build --output <dir>
    python scripts/learn01_occupancy_dataset.py validate --dataset <dir>
    python scripts/learn01_occupancy_dataset.py stats --dataset <dir>
"""

from __future__ import annotations

import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))

from vln.learning.__main__ import main  # noqa: E402

if __name__ == "__main__":
    raise SystemExit(main())
