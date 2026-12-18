# SPDX-License-Identifier: GPL-3.0-only
"""Source checkout entry point. Installed users can run solved-dive."""
import os
from pathlib import Path
import sys

if __name__ == "__main__":
    root = Path(__file__).resolve().parent
    os.chdir(root)
    paths = [str(root / "src"), os.environ.get("PYTHONPATH")]
    os.environ["PYTHONPATH"] = os.pathsep.join(filter(None, paths))
    os.execv(sys.executable, [sys.executable, "-m", "solved_dive.cli", *sys.argv[1:]])
