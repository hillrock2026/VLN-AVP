#!/usr/bin/env python3
"""LEARN-04 trajectory-to-skill pipeline entry point."""

from __future__ import annotations

import sys

from vln.learning.trajectory_skills.cli import main


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))