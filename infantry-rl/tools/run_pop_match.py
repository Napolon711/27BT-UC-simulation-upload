"""All-population demo match: EVERY robot driven by offline-RL artifacts.

Red 3/4 = strategy_red (BC avg + BC winner), Blue 3/4 = strategy_blue
(BC winner + BC aggro); Red 7 / Blue 7 = SentryWeave BC sentry actors
(red/blue wrappers of the same pooled-data actor); slots 1 = v4 data-exported
routes (2026-engineer-derived, no engineer RL model exists); slot 6 docked.
All goals go through the terrain executor (tunnels / platforms / rough walls).

Same output shape as run_exported_2027_match.py: match_result.json + match.replay.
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
from terrain_executor import (TerrainLocomotor, to_official,  # noqa: E402
                              TUNNELS, HIGHLAND, STAIR_BANDS,
                              TERRAIN_TRANSACTIONS)

EXP = HERE.parent / 'exports'


def _on_deck(p):
    return (HIGHLAND[0] - 0.05 <= p[0] <= HIGHLAND[0] + HIGHLAND[2] + 0.05
            and HIGHLAND[1] - 0.05 <= p[1] <= HIGHLAND[1] + HIGHLAND[3] + 0.05)


# climb-only road on-ramp bands (same geometry as the executor's RAMP_WALLS):
# the engine physically locks robots that enter them (nav-graph walls proved
# unreliable), so deflect the move VECTOR itself: predicted-entry robots skirt
# the band's south edge; trapped robots crawl out south with climb.
RAMP_BANDS = ((3.30, 4.15, 7.90, 4.58), (20.10, 10.42, 24.70, 10.85))


# engine-level movement traps, measured in-match (folded infantry pins there
# with ANY command; nav-graph walls and climb/crawl cannot free them):
# south road on-ramp zone + its north mirror.  Goal-level bypass: segments
# crossing a trap are rerouted to a safe point below it; from there the
# original goal no longer crosses and the tunnel leg takes over naturally.
TRAP_ZONES = ((3.90, 4.18, 8.00, 4.75, (8.25, 3.30)),      # south road on-ramp
              (20.00, 10.25, 24.10, 10.82, (17.90, 10.00)),  # north road on-ramp
              (8.25, 9.85, 9.65, 11.45, (6.60, 9.20)),       # NW deck approach
              (8.95, 3.55, 9.75, 4.30, (10.60, 2.60)),       # own_road N mouth wall
              (9.85, 2.95, 10.85, 4.05, (11.30, 2.40)),      # under-road east
              (19.30, 3.35, 21.30, 4.35, (20.30, 4.95)),     # E south platform lip
              (6.70, 10.65, 8.70, 11.65, (7.70, 10.05)),     # its mirror
              (18.00, 10.30, 19.40, 11.50, (19.60, 9.40)),   # enemy_road W mouth
              (16.60, 2.50, 18.00, 3.15, (15.80, 1.10)),     # S corridor inner lip
              (10.00, 11.85, 11.40, 12.50, (12.20, 13.90)),  # its mirror
              (12.55, 1.70, 14.05, 2.40, (13.30, 1.05)),     # enemy_near W mouth lip
              (13.95, 12.60, 15.45, 13.30, (14.70, 13.95)))  # its mirror


def _seg_hits_zone(pos, goal, z, samples=12):
    for i in range(samples + 1):
        u = i / samples
        x = pos[0] + (goal[0] - pos[0]) * u
        y = pos[1] + (goal[1] - pos[1]) * u
        if z[0] <= x <= z[2] and z[1] <= y <= z[3]:
            return True
    return False


DISABLE_BYPASS = True  # executor alignment-first + engine unjam own terrain now


def trap_bypass(pos, goal, slot=None):
    if DISABLE_BYPASS:
        return goal
    zones = TRAP_ZONES if slot != '1' else TRAP_ZONES[2:]   # heavies: road ramps legal
    for z in zones:
        if _seg_hits_zone(pos, goal, z) or (z[0] <= pos[0] <= z[2] and z[1] <= pos[1] <= z[3]):
            return z[4]
    return goal


def terrain_route(pos, goal):
    """Two-stage goals, mirroring the decision system's region-bound align
    points (config/geometry/tunnels.yaml).  When the direct path straddles a
    tunnel but the robot sits outside the executor's bore-detection window,
    route via the near align point first; when a deck crossing starts outside
    the stair funnel band, route via the near lane entry (the simside track
    measured north approaches as unworkable).  Inside the windows the
    executor's own legs take over unchanged."""
    for _, a, b in TUNNELS:
        ax, ay = a
        bx, by = b
        s_pos = (pos[0] - ax) * (by - ay) - (pos[1] - ay) * (bx - ax)
        s_goal = (goal[0] - ax) * (by - ay) - (goal[1] - ay) * (bx - ax)
        if s_pos * s_goal > 0:
            continue                                   # same side of the bore
        L2 = (bx - ax) ** 2 + (by - ay) ** 2
        along = ((pos[0] - ax) * (bx - ax) + (pos[1] - ay) * (by - ay)) / L2
        if -1.2 <= along <= 2.2:
            return goal            # in window: the executor forms the leg itself
        near, far = (a, b) if math.hypot(pos[0] - ax, pos[1] - ay) < \
            math.hypot(pos[0] - bx, pos[1] - by) else (b, a)
        d = math.hypot(far[0] - near[0], far[1] - near[1]) or 1.0
        ux, uy = (far[0] - near[0]) / d, (far[1] - near[1]) / d
        return (near[0] + ux * 0.5, near[1] + uy * 0.5)  # align point + nudge in
    if _on_deck(goal) != _on_deck(pos) and not (5.2 <= pos[1] <= 10.0):
        lane_y = max(6.8, min(pos[1], 8.4))
        if pos[0] < HIGHLAND[0] + HIGHLAND[2] / 2:
            lane_x = STAIR_BANDS[0][0] - 2.2           # red-side funnel entry
        else:
            lane_x = STAIR_BANDS[1][1] + 2.2           # blue-side funnel entry
        return (lane_x, lane_y)
    return goal


def load_strategy(path):
    spec = importlib.util.spec_from_file_location(path.stem, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def pump_teleports(locos, match):
    for loco in locos:
        for rid, mem in list(loco.mem.items()):
            tp = mem.pop('teleport', None)
            if tp is None:
                continue
            try:
                match.place(rid, tp[0], 15.0 - tp[1])
                mem['leg'] = None
                mem['no_stair_until'] = float(match.time) + 8.0
            except Exception:
                pass


def build_actions(policy_out, team, loco, robots_by_id, speeds, now):
    mates = [to_official(r['x'], r['y']) for rid, r in robots_by_id.items()
             if rid.startswith(team)]
    actions = {}
    for slot, res in (policy_out or {}).items():
        robot = robots_by_id.get(f'{team}-{slot}')
        if robot is None:
            continue
        combat = {k: v for k, v in res.items() if k not in ('goal',)}
        goal = res.get('goal')
        speed = speeds.get(slot, 1.5)
        if goal is not None:
            pos_o = to_official(robot['x'], robot['y'])
            goal = trap_bypass(pos_o, goal, slot)
            actions[slot] = loco.fields(robot, goal, speed, mates, now)
            actions[slot].update(combat)
        else:
            actions[slot] = combat if combat else {'move': [0.0, 0.0]}
    return actions


def compose(side_mod, sentry_mod, obs, state):
    """Infantry strategy output for 1/3/4/6 + RL sentry for slot 7 ONLY."""
    out, st1 = side_mod.act(obs, state.get('inf'))
    out = dict(out or {})
    sen, st2 = sentry_mod.act(obs, state.get('sen'))
    for k, v in (sen or {}).items():
        if str(k) == '7':                     # sentry module owns slot 7 only;
            out['7'] = v                      # its None-goals must not erase infantry
    state['inf'], state['sen'] = st1, st2
    return out


def stall_killer(locos, robots_by_id, now, watch):
    """Reset ordinary navigation stalls without reversing an active terrain crossing."""
    for loco in locos:
        for rid, r in robots_by_id.items():
            pos = (r['x'], r['y'])
            m = loco.mem.get(rid)
            w = watch.setdefault(rid, {'pos': pos, 't': now})
            if math.hypot(pos[0] - w['pos'][0], pos[1] - w['pos'][1]) > 0.3:
                w['pos'], w['t'] = pos, now
                continue
            if now - w['t'] >= 8.0:
                leg = m.get('leg') if m else None
                kind = leg[0] if isinstance(leg, (list, tuple)) and leg else None
                if leg is not None and kind not in TERRAIN_TRANSACTIONS:
                    loco.mem.pop(rid, None)
                w['pos'], w['t'] = pos, now + 2.0     # brief grace after reset


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--seed', type=int, default=7)
    ap.add_argument('--duration', type=int, default=420)
    ap.add_argument('--debug', type=Path, default=None,
                    help='jsonl per-half-second (goal, executor leg) dump')
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)

    red_inf = load_strategy(EXP / 'strategy_red.py')
    red_sen = load_strategy(EXP / 'sentry_sw_bot_red.py')
    blue_inf = load_strategy(EXP / 'strategy_blue.py')
    blue_sen = load_strategy(EXP / 'sentry_sw_bot.py')

    robots = [{'slot': s, 'model': m} for s, m in
              ((1, 2711), (3, 2731), (4, 2732), (7, 2771))]
    lineups = {'red': robots, 'blue': [dict(r) for r in robots]}
    settings = {'projectile_spread_half_angle_deg.17mm': 2.0,
                'projectile_spread_half_angle_deg.42mm': 1.5}
    env = ArenaEnv(season='2027', duration=a.duration, team='red',
                   sandbox='trusted-local', record=True, lineups=lineups,
                   battle_settings=settings)
    tr = env.reset(seed=a.seed)
    obs = tr['observations']
    red_loco = TerrainLocomotor(env.match.arena)
    blue_loco = TerrainLocomotor(env.match.arena)
    st = {'red': {}, 'blue': {}}
    traj, event_log, event_types = [], [], Counter()
    policy_errors = 0
    last_hp = {}
    next_record_t = 0
    try:
        while True:
            robots_by_id = {r['id']: r for r in env.match.robots}
            now = float(env.match.time)
            pump_teleports((red_loco, blue_loco), env.match)
            stall_killer((red_loco, blue_loco), robots_by_id, now,
                         st.setdefault('stall', {}))
            for rid, r in robots_by_id.items():
                if last_hp.get(rid) == 0 and r.get('hp', 0) > 0:
                    red_loco.mem.pop(rid, None)
                    blue_loco.mem.pop(rid, None)
                last_hp[rid] = r.get('hp', 0)
            try:
                red_out = compose(red_inf, red_sen, obs['red'], st['red'])
                blue_out = compose(blue_inf, blue_sen, obs['blue'], st['blue'])
            except Exception as exc:                       # noqa: BLE001
                policy_errors += 1
                print(f'[policy-error] {exc!r}')
                red_out, blue_out = {}, {}
            red_actions = build_actions(red_out, 'red', red_loco, robots_by_id,
                                        red_inf.SPEED, now)
            blue_speeds = {**blue_inf.SPEED, **blue_sen.SPEED}
            blue_actions = build_actions(blue_out, 'blue', blue_loco, robots_by_id,
                                         blue_speeds, now)
            if a.debug is not None:
                rec = {'t': round(now, 1)}
                for team, out_d, loco in (('red', red_out, red_loco),
                                          ('blue', blue_out, blue_loco)):
                    for slot, res in (out_d or {}).items():
                        rid = f'{team}-{slot}'
                        rob = robots_by_id.get(rid)
                        m = loco.mem.get(rid) or {}
                        leg = m.get('leg')
                        g = res.get('goal') if isinstance(res, dict) else None
                        rec[rid] = {
                            'goal': [round(g[0], 1), round(g[1], 1)] if isinstance(g, tuple) else None,
                            'pos': [round(v, 1) for v in to_official(rob['x'], rob['y'])] if rob else None,
                            'leg': [leg[0], [round(v, 1) for v in leg[1]]] if leg else None,
                            'act': ({k: ([round(v, 2) for v in val] if isinstance(val, list) else val)
                                     for k, val in (red_actions if team == 'red' else blue_actions)
                                     .get(slot, {}).items()} if rid == 'red-4' else
                                    {k: val for k, val in (red_actions if team == 'red' else blue_actions)
                                     .get(slot, {}).items() if k in ('move', 'brake', 'transform')}),
                            'vel': [round(v, 2) for v in (rob.get('velocity') or [0, 0, 0])[:2]] if rob else None,
                            'mem': {k: (round(v, 1) if isinstance(v, float) else 'set')
                                    for k, v in m.items() if k in ('detour_until', 'no_stair_until',
                                                                   'stuck_since', 'watch_path', 'touring')},
                        }
                with a.debug.open('a', encoding='utf-8') as f:
                    f.write(json.dumps(rec, ensure_ascii=False) + '\n')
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
        pass

    m = env.match
    result = dict(
        engine='arena1_sim rmuc_arena (Rust)', season='2027', map='rmuc2027',
        seed=a.seed, duration=a.duration,
        red='ALL-POPULATION: RL infantry (bc_avg+bc_winner) + SW sentry BC (red)',
        blue='ALL-POPULATION: RL infantry (bc_winner+bc_aggro) + SW sentry BC (blue)',
        note='slots 1/1 use v4 data-exported engineer routes (no engineer RL model); '
             'slot 6 docked; every goal via terrain executor',
        battle_settings=settings, winner=m.winner, reason=m.reason,
        policy_errors=policy_errors, teams=m.teams,
        event_counts=dict(event_types), events=event_log, traj=traj)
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
