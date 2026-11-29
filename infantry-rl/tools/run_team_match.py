"""Random-team cross-match runner (user direction 2026-11-27).

Each game both sides draw a team strategy UNIFORMLY AT RANDOM (with
replacement — the same team may face itself); no simple mirroring.  Blue runs
the exported strategy through a side-aware wrapper (mirrored observation and
goals).  Slot 7 of --sentry-side is reserved for an external sentry policy
(the user's 27BT-UC decision stack): --sentry-policy / $SENTRY_POLICY loads a
v4-contract module (act(observation, state) -> goals + combat fields).

Usage:
  single:  run_team_match.py --red-school 东北大学 --blue-school 青岛大学 --out runs/x
  random:  run_team_match.py --games 4 --out runs/rt          # teams drawn per game
  sentry:  run_team_match.py --games 2 --sentry-side red --sentry-policy /path/my_sentry.py
"""
import argparse
import importlib.util
import os
import json
import math
import random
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

from run_pop_match import pump_teleports, stall_killer  # noqa: E402

TEAMS_DIR = HERE.parent / 'teams'
FIRE_RANGE, HEAT_GATE = 9.0, 200.0


def load_mod(name, path):
    spec = importlib.util.spec_from_file_location(name, str(path))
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


def side_act(strategy, obs, state, blue):
    """Run a red-frame team strategy for either side; blue goals mirrored back,
    blue combat recomputed on real coordinates."""
    out, st = strategy.act(mirror_obs(obs) if blue else obs, state)
    fields = {}
    for slot, res in (out or {}).items():
        f = {}
        g = res.get('goal') if isinstance(res, dict) else None
        if isinstance(g, tuple):
            f['goal'] = (28.0 - g[0], 15.0 - g[1]) if blue else g
        fields[slot] = f
    if blue:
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
        goal = res.get('goal')
        if goal is not None:
            actions[slot] = {**loco.fields(robot, goal, speeds.get(slot, 1.5), mates, now),
                             **combat}
        else:
            actions[slot] = combat if combat else {'move': [0.0, 0.0]}
    return actions


def play_one(seed, red_strategy, blue_strategy, out_dir, duration,
             sentry_side=None, sentry_policy=None):
    env = ArenaEnv(season='2027', duration=duration, team='red',
                   sandbox='trusted-local', record=True,
                   lineups={'red': [{'slot': s, 'model': m} for s, m in
                                    ((1, 2711), (3, 2731), (4, 2732), (7, 2771))],
                            'blue': [{'slot': s, 'model': m} for s, m in
                                     ((1, 2711), (3, 2731), (4, 2732), (7, 2771))]},
                   battle_settings={'projectile_spread_half_angle_deg.17mm': 2.0,
                                    'projectile_spread_half_angle_deg.42mm': 1.5})
    tr = env.reset(seed=seed)
    obs = tr['observations']
    red_loco = TerrainLocomotor(env.match.arena)
    blue_loco = TerrainLocomotor(env.match.arena)
    st_r = st_b = {}
    traj, event_log, event_types = [], [], Counter()
    policy_errors = 0
    last_hp = {}
    next_record_t = 0
    while True:
        robots_by_id = {r['id']: r for r in env.match.robots}
        now = float(env.match.time)
        pump_teleports((red_loco, blue_loco), env.match)
        stall_killer((red_loco, blue_loco), robots_by_id, now,
                     st_r.setdefault('stall', {}))
        for rid, r in robots_by_id.items():
            if last_hp.get(rid) == 0 and r.get('hp', 0) > 0:
                red_loco.mem.pop(rid, None)
                blue_loco.mem.pop(rid, None)
            last_hp[rid] = r.get('hp', 0)
        try:
            red_out, st_r = side_act(red_strategy, obs['red'], st_r, blue=False)
            blue_out, st_b = side_act(blue_strategy, obs['blue'], st_b, blue=True)
            if sentry_policy is not None and sentry_side == 'red':
                sen, st_r['sen'] = sentry_policy.act(obs['red'], st_r.get('sen'))
                for k, v in (sen or {}).items():
                    if str(k) == '7':
                        red_out['7'] = v
            if sentry_policy is not None and sentry_side == 'blue':
                sen, st_b['sen'] = sentry_policy.act(obs['blue'], st_b.get('sen'))
                for k, v in (sen or {}).items():
                    if str(k) == '7':
                        blue_out['7'] = v
        except Exception as exc:                           # noqa: BLE001
            policy_errors += 1
            print(f'[policy-error] {exc!r}')
            red_out, blue_out = {}, {}
        red_actions = build(red_out, 'red', red_loco, robots_by_id, red_strategy.SPEED, now)
        blue_actions = build(blue_out, 'blue', blue_loco, robots_by_id, blue_strategy.SPEED, now)
        tr = env.step({'red': red_actions, 'blue': blue_actions})
        for ev in tr['info'].get('events', []):
            event_types[ev.get('type', '?')] += 1
            event_log.append(dict(ev, _t=round(float(env.match.time), 1)))
        t_now = float(env.match.time)
        if t_now >= next_record_t - 1e-6 or tr['terminated']:
            snap = dict(t=round(t_now, 2), robots={},
                        bases=env.match.bases, teams=env.match.teams,
                        outposts={t: dict(hp=o['hp'])
                                  for t, o in env.match.outposts.items()})
            for rid, r in robots_by_id.items():
                ox, oy = to_official(r['x'], r['y'])
                snap['robots'][rid] = dict(x=round(ox, 3), y=round(oy, 3),
                                           z=round(float(r.get('z', 0.0)), 3),
                                           hp=round(float(r.get('hp', 0.0)), 1))
            traj.append(snap)
            next_record_t = math.floor(t_now) + 1
        if tr['terminated'] or tr['truncated']:
            break
        obs = tr['observations']

    m = env.match
    result = dict(seed=seed, duration=duration, winner=m.winner, reason=m.reason,
                  policy_errors=policy_errors, teams=m.teams,
                  event_counts=dict(event_types), traj=traj)
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / 'match_result.json').write_text(
        json.dumps(result, ensure_ascii=False), encoding='utf-8')
    try:
        env.save_replay(out_dir / 'match.replay')
    except Exception:
        pass
    env.close()
    return result


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--games', type=int, default=1)
    ap.add_argument('--seed0', type=int, default=2000)
    ap.add_argument('--duration', type=int, default=420)
    ap.add_argument('--red-school')
    ap.add_argument('--blue-school')
    ap.add_argument('--sentry-side', choices=['red', 'blue'])
    ap.add_argument('--sentry-policy', type=Path,
                    default=Path(os.environ['SENTRY_POLICY'])
                    if 'SENTRY_POLICY' in os.environ else None)
    a = ap.parse_args()

    schools = sorted(p.name for p in TEAMS_DIR.iterdir() if (p / 'strategy.py').is_file())
    if not schools:
        raise SystemExit(f'no team strategies under {TEAMS_DIR}; run tools/export_team.sh')
    rng = random.Random()
    sentry_policy = load_mod('user_sentry', a.sentry_policy) if a.sentry_policy else None
    cache = {}

    def strategy_for(school):
        if school not in cache:
            cache[school] = load_mod(f'team_{len(cache)}', TEAMS_DIR / school / 'strategy.py')
        return cache[school]

    summary = []
    for i in range(a.games):
        red = a.red_school or rng.choice(schools)
        blue = a.blue_school or rng.choice(schools)
        seed = a.seed0 + i
        out = a.out / f'game{i:03d}_{red}_vs_{blue}'
        r = play_one(seed, strategy_for(red), strategy_for(blue), out, a.duration,
                     sentry_side=a.sentry_side, sentry_policy=sentry_policy)
        rec = dict(game=i, seed=seed, red=red, blue=blue, winner=r['winner'],
                   scores={t: r['teams'][t].get('score') for t in ('red', 'blue')},
                   policy_errors=r['policy_errors'],
                   unjam=r['event_counts'].get('terrain_unjam'))
        summary.append(rec)
        print(json.dumps(rec, ensure_ascii=False), flush=True)
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / 'results.jsonl').write_text(
        '\n'.join(json.dumps(r, ensure_ascii=False) for r in summary) + '\n',
        encoding='utf-8')
    print(f'[done] {a.out}/results.jsonl')


if __name__ == '__main__':
    main()
