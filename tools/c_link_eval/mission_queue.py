"""Compatibility import for the original offline tests."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src' / 'robot_mission'))
from robot_mission.p1_battery_queue import (  # noqa: E402,F401
    DROPPED_KEPT, MissionQueue, valid_target)
