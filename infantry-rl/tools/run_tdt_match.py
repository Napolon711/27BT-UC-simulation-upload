"""TDT-vs-TDT mirror match: physics/terrain stress test with a real
champion-team route export (2026 东北大学, representative game 1780229118301).

Red runs the exported strategy as-is; Blue gets a mirrored observation and its
goals mirrored back (combat fields recomputed driver-side on real positions,
since the strategy's internal auto-aim would see mirrored coordinates).
Both sides go through the terrain executor + trap bypass + stall rescue.
"""
import argparse
import importlib.util
import json
import math
import sys
from collections import Counter
from pathlib import Path

HERE = Path(__file__).resolve().parent
BUNDLE_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(BUNDLE_ROOT))
from simulation_paths import ARENA_ROOT, SIMSIDE_ROOT  # noqa: E402

SIMSIDE = SIMSIDE_ROOT / 'tools' / 'strategy_validation'
sys.path.insert(0, str(ARENA_ROOT))
sys.path.insert(0, str(SIMSIDE))

from rmuc_arena.env import ArenaEnv  # noqa: E402
from rmuc_arena.sdk import aim_at, aim_pitch  # noqa: E402
from terrain_executor import TerrainLocomotor, to_official  # noqa: E402

sys.path.insert(0, str(HERE))
from run_pop_match import stall_killer, trap_bypass  # noqa: E402

TDT = HERE.parent / 'tdt2027' / 'strategy.py'
FIRE_RANGE, HEAT_GATE = 9.0, 200.0


def load_mod(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def mirror_obs(obs):
    o = dict(obs)
    o['robots'] = [dict(r, x=28.0 - r['x'], y=15.0 - r['y'])
                   for r in obs.get('robots', [])]
    o['enemies'] = [dict(e, x=28.0 - e['x'], y=15.0 - e['y'])
                    for e in obs.get('enemies', [])]
    return o


def blue_act(tdt, obs, state):
    """Mirrored nav goals from the (red-frame) TDT strategy + driver-side
    combat on the real blue observation."""
    out, st = tdt.act(mirror_obs(obs), state)
    fields = {}
    for slot, res in (out or {}).items():
        f = {}
        g = res.get('goal') if isinstance(res, dict) else None
        if isinstance(g, tuple):
            f['goal'] = (28.0 - g[0], 15.0 - g[1])       # red-official -> blue
        fields[slot] = f
    # driver-side combat for blue (real coordinates)
    own = {str(r.get('slot')): r for r in obs.get('robots', [])}
    enemies = [e for e in obs.get('enemies', []) if e.get('alive')]
    for slot, robot in own.items():
        if not enemies or robot.get('heat', 0) >= HEAT_GATE:
            continue
        tgt = min(enemies, key=lambda e: math.hypot(
            e['x'] - robot['x'], e['y'] - robot['y']))
        if math.hypot(tgt['x'] - robot['x'], tgt['y'] - robot['y']) < FIRE_RANGE:
            f = fields.setdefault(slot, {})
            f['aim'] = aim_at(robot, tgt)
            f['pitch'] = aim_pitch(robot, tgt)
            if robot.get('ammo', 0) > 0 or robot.get('pending_ammo'):
                f['fire'] = True
            elif not f.get('buy_ammo'):
                f['buy_ammo'] = {'amount': 100, 'remote': True}
    return fields, st


def build(policy_out, team, loco, robots_by_id, speeds, now):
    mates = [to_official(r['x'], r['y']) for rid, r in robots_by_id.items()
             if rid.startswith(team)]
    actions = {}
    for slot, res in (policy_out or {}).items():
        robot = robots_by_id.get(f'{team}-{slot}')
        if robot is None:
            continue
        combat = {k: v for k, v in res.items() if k != 'goal'}
        policy_goal = res.get('goal')
        goal = policy_goal
        mem = loco.mem.get(robot['id'], {})
        if goal is None and mem.get('leg') and robot.get('hp', 1.0) > 0:
            goal = mem.get('last_goal')
        if goal is not None:
            if policy_goal is not None:
                goal = trap_bypass(to_official(robot['x'], robot['y']), goal, slot)
            actions[slot] = {**loco.fields(robot, goal, speeds.get(slot, 1.5), mates, now),
                             **combat}
            if policy_goal is not None:
                loco.mem[robot['id']]['last_goal'] = tuple(goal)
        else:
            actions[slot] = combat if combat else {'move': [0.0, 0.0]}
    return actions


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--seed', type=int, default=7)
    ap.add_argument('--duration', type=int, default=420)
    ap.add_argument('--debug', type=Path, default=None,
                    help='optional per-second policy, posture and terrain-executor trace')
    ap.add_argument('--probe-low-health', action='store_true',
                    help='start both infantry 3 robots at the screenshot high point and 30% HP')
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    if a.debug is not None:
        a.debug.parent.mkdir(parents=True, exist_ok=True)
        a.debug.write_text('', encoding='utf-8')

    tdt = load_mod('tdt_strategy', TDT)

    robots = [{'slot': s, 'model': m} for s, m in
              ((1, 2711), (3, 2731), (4, 2732), (7, 2771))]
    settings = {'projectile_spread_half_angle_deg.17mm': 2.0,
                'projectile_spread_half_angle_deg.42mm': 1.5}
    env = ArenaEnv(season='2027', duration=a.duration, team='red',
                   sandbox='trusted-local', record=True,
                   lineups={'red': robots, 'blue': [dict(r) for r in robots]},
                   battle_settings=settings)
    scenario = None
    if a.probe_low_health:
        scenario = {'robots': {
            'red-3': {'x': 2.35, 'y': 2.90, 'heading': 0.0},
            'blue-3': {'x': 25.65, 'y': 12.18, 'heading': math.pi},
        }}
    tr = env.reset(seed=a.seed, scenario=scenario)
    if a.probe_low_health:
        for robot in env.match.robots:
            if robot['id'] in ('red-3', 'blue-3'):
                robot['hp'] = round(robot['max_hp'] * 0.30)
    obs = tr['observations']
    red_loco = TerrainLocomotor(env.match.arena)
    blue_loco = TerrainLocomotor(env.match.arena)
    st_r, st_b = {}, {}
    stall_watch = {}
    traj, event_log, event_types = [], [], Counter()
    policy_errors = 0
    last_hp = {}
    next_record_t = 0
    next_debug_t = 0
    while True:
        robots_by_id = {r['id']: r for r in env.match.robots}
        now = float(env.match.time)
        stall_killer((red_loco, blue_loco), robots_by_id, now, stall_watch)
        for rid, r in robots_by_id.items():
            if last_hp.get(rid) == 0 and r.get('hp', 0) > 0:
                red_loco.mem.pop(rid, None)
                blue_loco.mem.pop(rid, None)
            last_hp[rid] = r.get('hp', 0)
        try:
            red_out, st_r = tdt.act(obs['red'], st_r)
            blue_out, st_b = blue_act(tdt, obs['blue'], st_b)
        except Exception as exc:                           # noqa: BLE001
            policy_errors += 1
            print(f'[policy-error] {exc!r}')
            red_out, blue_out = {}, {}
        red_actions = build(red_out, 'red', red_loco, robots_by_id, tdt.SPEED, now)
        blue_actions = build(blue_out, 'blue', blue_loco, robots_by_id, tdt.SPEED, now)
        if a.debug is not None and now >= next_debug_t - 1e-6:
            rec = {'t': round(now, 2), 'robots': {}}
            for team, policy_out, policy_state, loco, actions in (
                    ('red', red_out, st_r, red_loco, red_actions),
                    ('blue', blue_out, st_b, blue_loco, blue_actions)):
                for slot, result in (policy_out or {}).items():
                    rid = f'{team}-{slot}'
                    robot = robots_by_id.get(rid)
                    if robot is None:
                        continue
                    mem = loco.mem.get(rid) or {}
                    unit_state = policy_state.get(str(slot), {})
                    rec['robots'][rid] = {
                        'goal': result.get('goal'),
                        'wp': unit_state.get('wp'),
                        'policy_mode': 'returning_home' if unit_state.get('returning_home') else 'route',
                        'hp': round(float(robot.get('hp', 0.0)), 1),
                        'pos': [round(v, 3) for v in to_official(robot['x'], robot['y'])],
                        'z': round(float(robot.get('z', 0.0)), 3),
                        'heading': round(float(robot.get('heading', 0.0)), 3),
                        'upright': round(float(robot.get('upright', 0.0)), 3),
                        'grounded': bool(robot.get('grounded', False)),
                        'tipped': bool(robot.get('tipped', False)),
                        'folded': round(float(robot.get('transform_progress', 0.0)), 3),
                        'velocity': [round(float(robot.get(k, 0.0)), 3) for k in ('vx', 'vy')],
                        'leg': mem.get('leg'),
                        'leg_phase': mem.get('roadstairs_phase'),
                        'action': {k: v for k, v in actions.get(slot, {}).items()
                                   if k in ('move', 'heading', 'climb', 'transform', 'brake', 'jump')},
                    }
            with a.debug.open('a', encoding='utf-8') as f:
                f.write(json.dumps(rec, ensure_ascii=False) + '\n')
            next_debug_t = math.floor(now) + 1
        tr = env.step({'red': red_actions, 'blue': blue_actions})
        for ev in tr['info'].get('events', []):
            event_types[ev.get('type', '?')] += 1
            event_log.append(dict(ev, _t=round(float(env.match.time), 1)))
        t_now = float(env.match.time)
        if t_now >= next_record_t - 1e-6 or tr['terminated']:
            robots_by_id = {r['id']: r for r in env.match.robots}
            snap = dict(t=round(t_now, 2), robots={},
                        bases=env.match.bases, teams=env.match.teams,
                        outposts={t: dict(hp=o['hp'])
                                  for t, o in env.match.outposts.items()})
            for rid, r in robots_by_id.items():
                ox, oy = to_official(r['x'], r['y'])
                team, slot = rid.split('-', 1)
                policy_state = st_r if team == 'red' else st_b
                loco = red_loco if team == 'red' else blue_loco
                policy_mem = policy_state.get(slot, {})
                loco_mem = loco.mem.get(rid) or {}
                snap['robots'][rid] = dict(x=round(ox, 3), y=round(oy, 3),
                                           z=round(float(r.get('z', 0.0)), 3),
                                           hp=round(float(r.get('hp', 0.0)), 1),
                                           heat=round(float(r.get('heat', 0.0)), 1),
                                           folded=round(float(r.get('transform_progress', 0.0)), 2),
                                           heading=round(float(r.get('heading', 0.0)), 3),
                                           upright=round(float(r.get('upright', 0.0)), 3),
                                           grounded=bool(r.get('grounded', False)),
                                           tipped=bool(r.get('tipped', False)),
                                           wp=policy_mem.get('wp'),
                                           leg=loco_mem.get('leg'))
            traj.append(snap)
            next_record_t = math.floor(t_now) + 1
        if tr['terminated'] or tr['truncated']:
            break
        obs = tr['observations']

    m = env.match
    result = dict(engine='arena1_sim rmuc_arena (Rust)', season='2027', map='rmuc2027',
                  seed=a.seed, duration=a.duration,
                  red='TDT-2026-export (东北大学, game 1780229118301)',
                  blue='TDT-2026-export mirrored',
                  battle_settings=settings, winner=m.winner, reason=m.reason,
                  low_health_probe=a.probe_low_health,
                  policy_errors=policy_errors, teams=m.teams,
                  terrain_event_counts={
                      rid: dict(Counter(e.get('kind') for e in event_log
                                         if e.get('type') == 'terrain_buff'
                                         and e.get('robot') == rid))
                      for rid in sorted({e.get('robot') for e in event_log
                                         if e.get('type') == 'terrain_buff'})
                  },
                  event_counts=dict(event_types), events=event_log, traj=traj)
    (a.out / 'match_result.json').write_text(json.dumps(result, ensure_ascii=False),
                                             encoding='utf-8')
    try:
        env.save_replay(a.out / 'match.replay')
    except Exception as exc:
        print(f'[warn] save_replay failed: {exc}')
    env.close()
    print(f"[done] winner={m.winner} reason={m.reason} errors={policy_errors}")
    print(f"[done] {a.out}/match_result.json")


if __name__ == '__main__':
    main()
