import sys
from pathlib import Path

# The server runs with the robot directory as its script root, so
# `game_runtime` and `pcg` import as top-level modules; tests mirror that.
# Import them only by those names: a second import path would load the
# modules twice and register their payloads and policies twice.
_ROBOT_ROOT = str(Path(__file__).resolve().parents[1])
if _ROBOT_ROOT not in sys.path:
    sys.path.insert(0, _ROBOT_ROOT)
