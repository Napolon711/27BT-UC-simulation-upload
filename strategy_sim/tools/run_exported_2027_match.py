"""Run one 2027 match: exported strategy vs a built-in strategy, both through
the reusable terrain executor where terrain legs demand it.

Red : the exported QDU-2027 artifact (routes + speeds + generic aim), whose
      movement is fully delegated to TerrainLocomotor.
Blue: an engine submission (default rm_offline_rl) driven directly by its own
      policy process; the driver wraps its commanded motion with the executor's
      takeover API, so the opponent crosses tunnels (folding) and climbs stairs
      exactly like any other strategy would — terrain ability no longer depends
      on the policy implementing it.

Simulation side only; the production decision workspace is untouched.
"""
from __future__ import annotations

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
from simulation_paths import ARENA_ROOT, TERRAIN_ROOT  # noqa: E402

sys.path.insert(0, str(ARENA_ROOT))
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(TERRAIN_ROOT / "tools"))
from rmuc_arena.env import ArenaEnv  # noqa: E402
from rmuc_arena.runner import Policy  # noqa: E402
from rmuc_arena.submissions import load_submission  # noqa: E402
from rmuc_arena.communication import message_byte_limit  # noqa: E402
from terrain_executor import TerrainLocomotor, to_official  # noqa: E402

FIELD_H = 15.0


def load_strategy(path: Path):
    spec = importlib.util.spec_from_file_location('qdu2027_strategy', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


MOVE_KEYS = ('move', 'heading', 'transform', 'climb', 'power', 'brake')


def build_actions(policy_out, team, loco, robots_by_id, speeds, now):
    """The driver owns locomotion: policy output supplies goals (exported
    strategy: 'goal') or motion intents (any policy: its move vector), and the
    terrain executor produces every movement field.  Combat fields pass through."""
    mates = [to_official(r['x'], r['y']) for rid, r in robots_by_id.items()
             if rid.startswith(team)]
    actions = {}
    for slot, res in (policy_out or {}).items():
        robot = robots_by_id.get(f'{team}-{slot}')
        if robot is None:
            continue
        combat = {k: v for k, v in res.items()
                  if k not in ('goal',) + MOVE_KEYS}
        goal = res.get('goal')
        speed = None
        if goal is None and isinstance(res.get('move'), list):
            mv = res['move']
            mag = math.hypot(*mv)
            if mag > 0.15:                      # policy velocity -> intent point
                px, py = to_official(robot['x'], robot['y'])
                reach = 0.6 + 0.7 * mag
                goal = (px + mv[0] / mag * reach, py - mv[1] / mag * reach)
                speed = min(3.5, 0.6 + 1.2 * mag)
        policy_goal = goal
        if goal is None:
            mem = loco.mem.get(f'{team}-{slot}', {})
            if mem.get('leg'):
                goal = mem.get('last_goal', to_official(robot['x'], robot['y']))
        if speed is None:
            speed = speeds.get(slot, 1.5) if isinstance(speeds, dict) else 1.5
        if goal is not None:
            movement = loco.fields(robot, goal, speed, mates, now)
            if policy_goal is not None:
                loco.mem[robot['id']]['last_goal'] = tuple(policy_goal)
            actions[slot] = {**movement, **combat}
        else:
            actions[slot] = combat if combat else {'move': [0.0, 0.0]}
    return actions


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--strategy', type=Path, required=True)
    ap.add_argument('--opponent', type=Path,
                    default=ARENA_ROOT / 'submissions/rm_offline_rl')
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--seed', type=int, default=42)
    ap.add_argument('--duration', type=int, default=420)
    ap.add_argument('--spread-17mm', type=float, default=2.0)
    ap.add_argument('--spread-42mm', type=float, default=1.5)
    ap.add_argument('--with-aerial', dest='no_aerial', action='store_false')
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)

    strategy = load_strategy(a.strategy)
    robots = [{'slot': s, 'model': m} for s, m in
              ((1, 2711), (3, 2731), (4, 2732), (7, 2771))]
    lineups = None if a.no_aerial is False else {
        'red': robots, 'blue': [dict(r) for r in robots]}
    settings = {'projectile_spread_half_angle_deg.17mm': a.spread_17mm,
                'projectile_spread_half_angle_deg.42mm': a.spread_42mm}
    env = ArenaEnv(season='2027', duration=a.duration, team='red',
                   sandbox='trusted-local', record=True,
                   lineups=lineups, battle_settings=settings)
    tr = env.reset(seed=a.seed)
    obs = tr['observations']

    manifest, entries = load_submission(str(a.opponent))
    (key, blue_path), = entries.items()
    blue_policy = Policy(blue_path, a.seed * 100 + 10, 'trusted-local', 0.2,
                         expected_digest=manifest['hashes'][blue_path.name])
    red_loco = TerrainLocomotor(env.match.arena)
    blue_loco = TerrainLocomotor(env.match.arena)

    state, traj, event_log, event_types = None, [], [], Counter()
    last_hp = {}
    policy_errors = 0
    next_record_t = 0
    try:
        while True:
            now = float(env.match.time)
            robots_by_id = {r['id']: r for r in env.match.robots}
            for rid, r in robots_by_id.items():      # respawn: drop stale legs
                if last_hp.get(rid) == 0 and r.get('hp', 0) > 0:
                    red_loco.mem.pop(rid, None)
                    blue_loco.mem.pop(rid, None)
                last_hp[rid] = r.get('hp', 0)
            red_out, state = strategy.act(obs['red'], state)
            red_actions = build_actions(red_out, 'red', red_loco,
                                        robots_by_id, strategy.SPEED, now)
            chosen, error = blue_policy.decide(
                obs['blue'],
                message_byte_limit(env.match.bases.get('blue'),
                                   env.match._static.get('rulebook_rules')))
            if error:
                policy_errors += 1
            blue_actions = build_actions(chosen or {}, 'blue', blue_loco,
                                         robots_by_id, None, now)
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
                    snap['robots'][rid] = dict(
                        x=round(ox, 3), y=round(oy, 3),
                        z=round(float(r.get('z', 0.0)), 3),
                        hp=round(float(r.get('hp', 0.0)), 1),
                        heat=round(float(r.get('heat', 0.0)), 1),
                        folded=round(float(r.get('transform_progress', 0.0)), 2))
                traj.append(snap)
                next_record_t = math.floor(t_now) + 1
            if tr['terminated'] or tr['truncated']:
                break
            obs = tr['observations']
    finally:
        blue_policy.close()

    m = env.match
    result = dict(
        engine='arena1_sim rmuc_arena (Rust)', season='2027', map='rmuc2027',
        seed=a.seed, duration=a.duration,
        red='qdu2027 exported strategy v3 (executor-separated)',
        blue=f'{a.opponent.name} (policy + terrain executor wrapper)',
        battle_settings=settings, winner=m.winner, reason=m.reason,
        policy_errors=policy_errors,
        teams=m.teams, event_counts=dict(event_types), events=event_log,
        traj=traj)
    (a.out / 'match_result.json').write_text(
        json.dumps(result, ensure_ascii=False), encoding='utf-8')
    try:
        env.save_replay(a.out / 'match.replay')
    except Exception as exc:
        print(f'[warn] save_replay failed: {exc}')
    env.close()
    print(f"[done] winner={m.winner} reason={m.reason} errors={policy_errors}")
    print(f"[done] {a.out}/match_result.json")


if __name__ == '__main__':
    main()
