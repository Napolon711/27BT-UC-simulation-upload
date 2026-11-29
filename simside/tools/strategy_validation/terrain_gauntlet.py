"""Terrain capability gauntlet: every robot type x every passage, isolated.

Drives each chassis through scripted goals with the terrain executor alone (no
combat, no opponent) and reports per-task PASS/FAIL.  A tunnel task passes only
when the robot truly reaches BOTH alignment points of that bore; a stair task
passes only when the robot stands on the deck interior afterwards.

    python3 terrain_gauntlet.py            # ~3 minutes, writes gauntlet.json
"""
from __future__ import annotations

import json
import math
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
BUNDLE_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(BUNDLE_ROOT))
from simulation_paths import ARENA_ROOT  # noqa: E402

sys.path.insert(0, str(ARENA_ROOT))
sys.path.insert(0, str(HERE))
from rmuc_arena.env import ArenaEnv  # noqa: E402
from terrain_executor import TerrainLocomotor, to_official  # noqa: E402

SPEEDS = {'1': 1.6, '3': 1.6, '4': 1.6, '7': 1.2}

# task = (name, slot, model, start_official, goal_official, check)
TASKS = [
    # Foldable infantry must trigger the engine's under-roof crossing event in both directions.
    ('own_road 下穿', '4', 2732, (9.32, 5.0), (9.32, 0.5), 'tunnel:own_road'),
    ('own_road 上穿', '4', 2732, (9.32, 0.5), (9.32, 5.0), 'tunnel:own_road'),
    ('enemy_far 西穿', '4', 2732, (16.0, 0.56), (12.0, 0.56), 'tunnel:enemy_far'),
    ('enemy_far 东穿', '4', 2732, (12.0, 0.56), (16.0, 0.56), 'tunnel:enemy_far'),
    ('enemy_near 西穿', '4', 2732, (17.5, 1.54), (11.5, 1.54), 'tunnel:enemy_near'),
    ('enemy_near 东穿', '4', 2732, (11.5, 1.54), (17.5, 1.54), 'tunnel:enemy_near'),
    ('own_near 西穿', '4', 2732, (16.0, 13.46), (11.0, 13.46), 'tunnel:own_near'),
    ('own_near 东穿', '4', 2732, (11.0, 13.46), (16.0, 13.46), 'tunnel:own_near'),
    ('own_far 西穿', '4', 2732, (16.0, 14.44), (12.0, 14.44), 'tunnel:own_far'),
    ('own_far 东穿', '4', 2732, (12.0, 14.44), (16.0, 14.44), 'tunnel:own_far'),
    ('enemy_road 上穿', '4', 2732, (18.68, 10.8), (18.68, 14.6), 'tunnel:enemy_road'),
    ('enemy_road 下穿', '4', 2732, (18.68, 14.6), (18.68, 10.8), 'tunnel:enemy_road'),
    # stair climber up and down, two lanes
    ('台阶上(中道)', '3', 2731, (7.0, 7.4), (13.0, 7.4), 'deck'),
    ('中央高地物理下阶', '3', 2731, (13.0, 7.4), (7.0, 7.4), 'highland-down', math.pi),
    ('台阶上(南道)', '3', 2731, (7.0, 6.7), (13.0, 6.7), 'deck'),
    ('红侧高点上阶', '3', 2731, (3.55, 12.18), (2.20, 12.18), 'highpoint-up'),
    ('红侧高点下阶', '3', 2731, (2.35, 2.90), (3.60, 12.10), 'highpoint-down', 0.0),
    ('蓝侧高点上阶', '3', 2731, (24.60, 2.82), (25.80, 2.82), 'highpoint-up'),
    ('蓝侧高点下阶', '3', 2731, (25.65, 2.82), (24.55, 2.82), 'highpoint-down', math.pi),
    # Wheel-legged infantry must climb the road edge beside both road tunnels.
    ('公路隧道旁台阶上(红侧)', '3', 2731, (8.0, 2.49), (8.0, 1.5), 'roadstep:2.09:-1'),
    ('公路隧道旁台阶上(蓝侧)', '3', 2731, (20.0, 12.51), (20.0, 13.5), 'roadstep:12.91:1'),
    # heavy across its own road strip (rough allowed)
    ('重装跨公路带', '1', 2711, (6.0, 6.0), (5.0, 1.5), 'arrive'),
    # sentry hold (no tunnels/stairs for the omni chassis)
    ('哨兵驻点', '7', 2771, (4.0, 9.0), (7.5, 9.4), 'arrive'),
]
def run_task(name, slot, model, start, goal, check, heading=0.0):
    robots = [{'slot': int(slot), 'model': model}]
    env = ArenaEnv(season='2027', duration=90,
                   lineups={'red': robots, 'blue': [dict(r) for r in robots]})
    ex, ey = start[0], 15.0 - start[1]
    env.reset(seed=7, scenario={'robots': {'red-' + slot: {'x': ex, 'y': ey,
                                                           'heading': heading}}})
    loco = TerrainLocomotor(env.match.arena)
    rid = f'red-{slot}'
    t0 = time.time()
    outcome, detail = 'STUCK', 'timeout'
    tip_ticks = 0
    for step in range(900):                     # 90 s hard cap
        now = float(env.match.time)
        robot = next(r for r in env.match.robots if r['id'] == rid)
        pos = to_official(robot['x'], robot['y'])
        if check == 'deck':
            if loco._stably_on_highland_deck(robot, pos):
                outcome, detail = 'PASS', f'upright deck at t={now:.0f} z={robot.get("z",0):.2f}'
                break
        elif check == 'highland-down':
            stable = float(robot.get('upright', 0.0) or 0.0) > 0.85 \
                and bool(robot.get('grounded', False)) and not robot.get('tipped', False)
            if stable and not loco._on_highland_deck(pos) and robot.get('z', 1.0) < 0.35 \
                    and math.hypot(pos[0] - goal[0], pos[1] - goal[1]) < 1.0:
                outcome, detail = 'PASS', f'physical descent settled at t={now:.1f}s z={robot.get("z",0):.2f}'
                break
        elif check.startswith('highpoint-'):
            area, part = loco._highpoint_location(pos)
            stable = float(robot.get('upright', 0.0) or 0.0) > 0.85 \
                and bool(robot.get('grounded', False)) and not robot.get('tipped', False)
            tip_ticks += int(bool(robot.get('tipped', False)))
            if check == 'highpoint-up' and stable and area is not None and part == 'deck':
                outcome, detail = 'PASS', f'side stairs reached deck at t={now:.1f}s z={robot.get("z",0):.2f}'
                break
            if check == 'highpoint-down' and stable and area is None \
                    and math.hypot(pos[0] - goal[0], pos[1] - goal[1]) < 1.0 \
                    and robot.get('z', 1.0) < 0.35:
                outcome, detail = 'PASS', f'side stairs descended and settled at t={now:.1f}s z={robot.get("z",0):.2f}; tipped={tip_ticks} ticks'
                break
        elif check.startswith('roadstep:'):
            _, boundary, side = check.split(':')
            stable = float(robot.get('upright', 0.0) or 0.0) > 0.85 \
                and bool(robot.get('grounded', False)) and not robot.get('tipped', False)
            if stable and (pos[1] - float(boundary)) * float(side) > 0.15 \
                    and math.hypot(pos[0] - goal[0], pos[1] - goal[1]) < 0.8:
                outcome, detail = 'PASS', f'stable beyond road edge at t={now:.1f}s'
                break
        elif not check.startswith('tunnel:'):
            if math.hypot(pos[0] - goal[0], pos[1] - goal[1]) < 0.8:
                outcome, detail = 'PASS', f'arrived {now:.0f}s'
                break
        fields = loco.fields(robot, goal, SPEEDS[slot], (), now)
        transition = env.step({'red': {slot: fields}, 'blue': {}})
        events = transition['info'].get('events', [])
        if check.startswith('tunnel:'):
            events = [e for e in events
                      if e.get('robot') == rid and e.get('type') == 'terrain_buff']
            through = next((e for e in events if e.get('kind') == 'tunnel_through'), None)
            over = next((e for e in events if e.get('kind') == 'tunnel_over'), None)
            robot = next(r for r in env.match.robots if r['id'] == rid)
            if through:
                if robot.get('transform_progress', 0.0) >= 0.99:
                    outcome, detail = 'PASS', f'engine tunnel_through folded at t={through.get("time", now):.1f}s'
                else:
                    outcome, detail = 'FAIL', f'tunnel_through while unfolded at t={through.get("time", now):.1f}s'
                break
            if over:
                outcome, detail = 'FAIL', f'engine tunnel_over at t={over.get("time", now):.1f}s'
                break
    else:
        robot = next(r for r in env.match.robots if r['id'] == rid)
        detail += f' pos={to_official(robot["x"], robot["y"])} z={robot.get("z",0):.2f}'
    env.close()
    return dict(task=name, slot=slot, outcome=outcome, detail=detail,
                wall_s=round(time.time() - t0, 1))


def main():
    results = [run_task(*t) for t in TASKS]
    out = HERE / 'gauntlet.json'
    out.write_text(json.dumps(results, ensure_ascii=False, indent=1),
                   encoding='utf-8')
    fails = 0
    for r in results:
        flag = 'ok ' if r['outcome'] == 'PASS' else 'FAIL'
        if r['outcome'] != 'PASS':
            fails += 1
        print(f"[{flag}] {r['task']:14s} slot {r['slot']}  {r['detail']}")
    print(f'\n{len(results) - fails}/{len(results)} PASS -> {out}')
    sys.exit(1 if fails else 0)


if __name__ == '__main__':
    main()
