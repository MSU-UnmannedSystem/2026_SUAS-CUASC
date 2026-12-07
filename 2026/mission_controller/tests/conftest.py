"""!
@file
@brief pytest setup for the mission_controller tests: import paths and shared fixtures.
"""

import sys
from pathlib import Path

# Imports use the package path mission_controller..., so the
# "2026" folder must be on sys.path.
## The 2026 folder.
CODE_ROOT = Path(__file__).resolve().parents[2]
# The tests share helpers (link_fakes.py) that live next to this file.
for path in (CODE_ROOT, Path(__file__).resolve().parent):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from shared_fixtures import *  # noqa: E402,F401,F403
