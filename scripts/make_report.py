#!/usr/bin/env python3
"""Report and slides of a calibrated session. See calibrate_fk/report.py."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from calibrate_fk.report import main  # noqa: E402

if __name__ == "__main__":
    sys.exit(main())
