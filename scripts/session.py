#!/usr/bin/env python3
"""Sessions of the pipeline scripts. See calibrate_fk/session.py."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from calibrate_fk.session import main  # noqa: E402

if __name__ == "__main__":
    sys.exit(main())
