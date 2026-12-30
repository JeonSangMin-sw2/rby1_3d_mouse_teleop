"""Fail if the package copy of the teleop core differs from examples/rby1_3d_mouse_teleop.py (the original).

    python lerobot_teleoperator_spacemouse4rby1/check_sync.py           # check
    python lerobot_teleoperator_spacemouse4rby1/check_sync.py --update  # copy the original over the package copy
"""

import filecmp
import shutil
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ORIGINAL = HERE.parent / "examples" / "rby1_3d_mouse_teleop.py"
COPY = HERE / "lerobot_teleoperator_spacemouse4rby1" / "rby1_3d_mouse_teleop.py"


if __name__ == "__main__":
    if "--update" in sys.argv[1:]:
        shutil.copy2(ORIGINAL, COPY)
        print(f"Copied {ORIGINAL} -> {COPY}")
    elif not filecmp.cmp(ORIGINAL, COPY, shallow=False):
        sys.exit(f"Out of sync: {COPY} differs from {ORIGINAL}. Run with --update after checking the change.")
    else:
        print("In sync.")
