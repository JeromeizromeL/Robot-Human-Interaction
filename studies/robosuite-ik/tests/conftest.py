"""Make the standalone study modules importable from the repository root."""

import sys
from pathlib import Path

STUDY = str(Path(__file__).resolve().parents[1])
if STUDY not in sys.path:
    sys.path.insert(0, STUDY)
