"""Deterministic engine-level lock repro: drive robots INTO the measured lock
sites along the same approach the matches used, then report displacement.

Usage: uv run --project arena1_sim python infantry-rl/tools/lock_repro.py
"""
import math
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
BUNDLE_ROOT = HERE.parents[1]
sys.path.insert(0, str(BUNDLE_ROOT))
from simulation_paths import ARENA_ROOT, SIMSIDE_ROOT  # noqa: E402

sys.path.insert(0, str(ARENA_ROOT))
sys.path.insert(0, str(SIMSIDE_ROOT / 'tools' / 'strategy_validation'))
from rmuc_arena.engine import Match  # noqa: E402
from terrain_executor import to_official  # noqa: E402

# (label, rid, start_official, move_engine_dir(speed*unit), steps)
CASES = [
    ('南公路坡带(6.5,4.45)', 'red-4', (4.0, 4.6), (1.2, 0.0), 60),
    ('东南平台唇边(20.2,3.78)', 'blue-4', (19.0, 2.9), (0.9, 0.8), 60),
    ('东台阶带北缘(17.9,9.7)', 'blue-3', (19.6, 9.4), (-1.2, 0.0), 60),
    ('enemy_near西口(13.2,1.87)', 'red-3', (11.5, 1.8), (1.2, 0.0), 60),
]


def run(label, rid, start_o, mv, steps):
    with Match(seed=99, duration=40, map_name='rmuc2027') as match:
        match.place(rid, start_o[0], 15.0 - start_o[1])
        r = next(x for x in match.robots if x['id'] == rid)
        s = to_official(r['x'], r['y'])
        for i in range(steps):
            r = next(x for x in match.robots if x['id'] == rid)
            match.step({'red': {rid.split('-')[1]: {'move': list(mv)}}, 'blue': {}})
        r = next(x for x in match.robots if x['id'] == rid)
        e = to_official(r['x'], r['y'])
        moved = math.hypot(e[0] - s[0], e[1] - s[1])
        print(f"{label:26s} 起点{start_o} -> ({e[0]:.2f},{e[1]:.2f}) z={r.get('z',0):.2f} "
              f"位移={moved:.2f}m {'*** 锁死 ***' if moved < 0.5 and i > 4 else ''}")
        sys.stdout.flush()


for c in CASES:
    run(*c)
os._exit(0)
