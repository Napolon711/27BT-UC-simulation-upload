"""Paths shared by the standalone simulation bundle.

Module layout (each folder is an independent functional zone):
- arena1_sim/    engine snapshot (physics core)
- decision_sim/  decision-integration sim: own sentry driven by the decision stack
- strategy_sim/  exported team strategies controlling the other robots
- terrain_sim/   shared terrain physics capability checks (steps / ramps / tunnels)
"""
import os
from pathlib import Path


BUNDLE_ROOT = Path(__file__).resolve().parent
ARENA_ROOT = Path(os.environ.get("ARENA_ROOT", BUNDLE_ROOT / "arena1_sim")).resolve()
DECISION_ROOT = BUNDLE_ROOT / "decision_sim"
STRATEGY_ROOT = BUNDLE_ROOT / "strategy_sim"
TERRAIN_ROOT = BUNDLE_ROOT / "terrain_sim"
