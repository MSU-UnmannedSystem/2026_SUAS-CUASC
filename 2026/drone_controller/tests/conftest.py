"""!
@file
@brief pytest setup for the drone_controller tests: import paths and shared fixtures.
"""

import sys
from pathlib import Path

import pytest

# Imports use the package paths drone_controller... and mission_controller...,
# so the "2026" folder must be on sys.path. The SITL tests reuse
# mission_controller's test helpers (link_fakes.py and friends).
## The 2026 folder.
CODE_ROOT = Path(__file__).resolve().parents[2]
for path in (CODE_ROOT, CODE_ROOT / "mission_controller" / "tests"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from shared_fixtures import *  # noqa: E402,F401,F403


@pytest.fixture(autouse=True)
def _sitl_logs_in_tmp(tmp_path, monkeypatch):
    """No test writes into the real drone_controller/logs folder."""
    from drone_controller import run_sitl
    monkeypatch.setattr(run_sitl, "LOG_DIR", str(tmp_path / "sitl-logs"))
