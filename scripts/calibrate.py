#!/usr/bin/env python3
"""Fit and scores of a session. See calibrate_fk/calibration.py."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from calibrate_fk.calibration import main  # noqa: E402

if __name__ == "__main__":
    sys.exit(main())
