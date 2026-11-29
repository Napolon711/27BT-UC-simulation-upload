"""Paths shared by the standalone simulation bundle."""
import os
from pathlib import Path


BUNDLE_ROOT = Path(__file__).resolve().parent
ARENA_ROOT = Path(os.environ.get("ARENA_ROOT", BUNDLE_ROOT / "arena1_sim")).resolve()
SIMSIDE_ROOT = BUNDLE_ROOT / "simside"
INFANTRY_ROOT = BUNDLE_ROOT / "infantry-rl"
