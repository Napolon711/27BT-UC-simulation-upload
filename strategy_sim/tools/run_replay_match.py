"""Movement-replay match runner: drive an Arena 2026 game along a historical trajectory.

Input  : a replay JSON produced by viz/team_strategy_export.py (per-second referee
         coordinates for both teams, robot ids 1..7 red / 101..107 blue).
Output : a run directory with the simulated per-second trajectory (simulated_game.json).

Scope rules (docs/simulation_strategy_validation_requirements_20261126.md):
  - Movement-only replay: robots follow the exported route/speed sample; nobody
    fires, so HP/combat of the original game are NOT reproduced.  The run verifies
    the *exported movement sample*, not the original game's AI, combat causality
    or outcome.
  - Simulation-side only: this file lives outside the production project and
    never enters the vehicle deployment path.

Frames: the dataset carries official referee coordinates (0..28 x, 0..15 y).
The Arena engine's global frame is the official frame with the y axis flipped:
  arena = (x_off, FIELD_H - y_off)  for BOTH teams (verified against both teams'
  spawn points and drone docks).  Routing uses the engine's own obstacle/tunnel
  navigator (`rmuc_arena.sdk.navigate`), so robots follow physically legal paths
  instead of cutting through terrain; pacing keeps the historical per-second
  speed so the exported speed distribution is what gets exercised.

Engine specifics this driver adapts to (all reported in the output):
  - The 2026 aerial only obeys `move` in support mode (`support: True`); without
    it the engine auto-returns it to its pad.  Its altitude is engine-clamped to
    1.5-2.08 m, so historical flight heights are not reproduced exactly.
  - Historical t=0 positions that fall inside the engine's base-structure
    collider margin wedge the robot at spawn; such starts fall back to the
    engine's canonical spawn point (all are within ~1 m of the real spawns).
  - A chassis wedged against a wall (commanded but not moving for 1.2 s) backs
    off for 0.8 s before resuming the chase, mirroring the reference strategies'
    `unstick` behaviour.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

BUNDLE_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(BUNDLE_ROOT))
from simulation_paths import ARENA_ROOT  # noqa: E402

sys.path.insert(0, str(ARENA_ROOT))
from rmuc_arena.env import ArenaEnv  # noqa: E402
from rmuc_arena.sdk import navigate  # noqa: E402

FIELD_W, FIELD_H = 28.0, 15.0
SLOTS = ('1', '2', '3', '4', '6', '7')          # hero/eng/inf3/inf4/aerial/sentry
SPEED_CAP = {'1': 3.2, '2': 2.6, '3': 3.6, '4': 3.6, '6': 4.2, '7': 3.6}
LOOKAHEAD_S = 0.5      # chase a reference half a second ahead
CATCHUP_ERR = 1.5      # metres behind the reference before catching up harder
STUCK_CMD = 0.3        # commanded speed that counts as "trying to move"
STUCK_V = 0.15         # below this velocity the robot counts as stuck
STUCK_AFTER_S = 1.2
UNSTICK_S = 0.8


def off_to_arena(x, y):
    return (x, FIELD_H - y)


def arena_to_off(x, y):
    return (x, FIELD_H - y)


class Reference:
    """Per-second historical states of one robot, in official coordinates."""

    def __init__(self, frames):
        frames = sorted(frames)
        self.x = [float(f[1]) for f in frames]
        self.y = [float(f[2]) for f in frames]
        self.z = [float(f[3]) if f[3] is not None else 0.0 for f in frames]
        self.hp = [float(f[4]) if f[4] is not None else 0.0 for f in frames]
        self.n = len(frames)

    def at(self, t):
        """(x, y, z, hp, x2, y2): the state at floor(t) plus the next second."""
        i = max(0, min(int(math.floor(t)), self.n - 1))
        j = min(i + 1, self.n - 1)
        return (self.x[i], self.y[i], self.z[i], self.hp[i],
                self.x[j], self.y[j])


def load_references(replay_path):
    payload = json.loads(Path(replay_path).read_text(encoding='utf-8'))
    refs, meta = {}, {k: payload[k] for k in
                      ('game_id', 'sched', 'round', 'school', 'opponent',
                       'camp', 'won', 'duration', 'note')}
    for rid, r in payload['robots'].items():
        rid = int(rid)
        team = 'red' if rid < 100 else 'blue'
        slot = rid - 100 if rid >= 100 else rid
        if str(slot) not in SLOTS:
            continue                      # base / outpost are static buildings
        refs[(team, slot)] = Reference(r['frames'])
    return refs, meta


def point_blocked(x, y, arena, margin=0.55):
    """True if a chassis centred here would overlap a wall/forbidden structure."""
    if not (margin < x < arena['width'] - margin and margin < y < arena['height'] - margin):
        return True
    boxes = [(w['x'], w['y'], w['w'], w['h']) for w in arena['obstacles']]
    boxes += [(z['x'], z['y'], z['w'], z['h']) for z in arena.get('forbidden', [])
              if z['kind'] in ('base', 'pad', 'supply', 'assembly', 'highway',
                               'dart_station')]
    return any(bx - margin < x < bx + bw + margin and by - margin < y < by + bh + margin
               for bx, by, bw, bh in boxes)


def build_scenario(env, refs):
    """Start every robot at its historical t=0 pose when that spot is clear;
    otherwise keep the engine's canonical spawn (all within ~1 m of the real one)."""
    arena = env.match.arena
    robots = {}
    fallbacks = 0
    for (team, slot), ref in refs.items():
        x, y = off_to_arena(ref.x[0], ref.y[0])
        if point_blocked(x, y, arena):
            fallbacks += 1
            continue
        robots[f'{team}-{slot}'] = dict(x=round(x, 3), y=round(y, 3), heading=0.0)
    return {'robots': robots}, fallbacks


class Unstick:
    """Escape a chassis wedged against terrain: backing off straight often
    re-wedges it on the next push, so tries alternate angled escapes and,
    after several failures, detour via a lateral waypoint (the reference
    strategies' unstick behaviour, escalated)."""

    def __init__(self):
        self.trying_since = None
        self.back_until = 0.0
        self.tries = 0
        self.detour_until = 0.0
        self.detour = None

    def command(self, t_now, want_speed, speed, goal_dir):
        """goal_dir: unit vector from the robot toward its goal."""
        if t_now < self.detour_until and self.detour is not None:
            return self.detour
        if t_now < self.back_until:
            ang = math.atan2(goal_dir[1], goal_dir[0]) + math.pi
            ang += (0.9 if self.tries % 2 == 0 else -0.9) * (1 + self.tries * 0.35)
            return (math.cos(ang) * 0.7, math.sin(ang) * 0.7)
        if want_speed > STUCK_CMD and speed < STUCK_V:
            if self.trying_since is None:
                self.trying_since = t_now
            if t_now - self.trying_since >= STUCK_AFTER_S:
                self.tries += 1
                if self.tries >= 3:
                    # still wedged after three angled escapes: swing wide
                    side = 1.0 if self.tries % 2 else -1.0
                    perp = (-goal_dir[1] * side, goal_dir[0] * side)
                    self.detour = (perp[0] * 1.5, perp[1] * 1.5)
                    self.detour_until = t_now + 3.0
                    self.tries = 0
                else:
                    self.back_until = t_now + UNSTICK_S
                self.trying_since = None
        else:
            if speed > 0.4:
                self.tries = 0
            self.trying_since = None
        return None


def pace(ref_state, err, cap):
    """Commanded speed: match the historical pace, sprint when falling behind."""
    v_hist = math.hypot(ref_state[4] - ref_state[0], ref_state[5] - ref_state[1])
    if err > CATCHUP_ERR:
        speed = v_hist + 1.0 * (err - 1.0)
    else:
        speed = max(v_hist, 0.4 * err)
    return min(cap, speed)


ARENA = None


def run(replay_path, out_dir, seed):
    global ARENA
    refs, meta = load_references(replay_path)
    duration = int(meta.get('duration') or 420)
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)

    env = ArenaEnv(season='2026', duration=duration)
    env.reset(seed=seed)                        # canonical spawns first
    ARENA = env.match.arena
    scenario, fallbacks = build_scenario(env, refs)
    env.reset(seed=seed, scenario=scenario)
    unstick = {f'{t}-{s}': Unstick() for t in ('red', 'blue') for s in SLOTS}
    sim_traj = []
    next_record_t = 0

    while True:
        t_now = float(env.match.time)
        robots_by_id = {r['id']: r for r in env.match.robots}
        actions = {}
        for team in ('red', 'blue'):
            act = {}
            for slot in SLOTS:
                ref = refs.get((team, int(slot)))
                sim = robots_by_id.get(f'{team}-{slot}')
                if ref is None or sim is None:
                    act[slot] = {'move': [0.0, 0.0], 'brake': True}
                    continue
                rs = ref.at(t_now + LOOKAHEAD_S)
                rid = f'{team}-{slot}'
                if rs[3] <= 0:                    # historically dead: stand by
                    fields = {'move': [0.0, 0.0], 'brake': True}
                    if slot == '6':
                        fields['altitude'] = 0.0
                    act[slot] = fields
                    continue
                goal = off_to_arena(rs[0], rs[1])
                err = math.hypot(goal[0] - sim['x'], goal[1] - sim['y'])
                if err > CATCHUP_ERR:             # far behind: chase the future
                    ahead = ref.at(t_now + LOOKAHEAD_S + min(1.5, err * 0.3))
                    goal = off_to_arena(ahead[0], ahead[1])
                    err = math.hypot(goal[0] - sim['x'], goal[1] - sim['y'])
                goal_dir = ((goal[0] - sim['x']) / (err or 1.0),
                            (goal[1] - sim['y']) / (err or 1.0))
                speed = math.hypot(sim.get('vx', 0.0), sim.get('vy', 0.0))
                if slot == '6':
                    if rs[2] > 0.5:               # airborne in history
                        fields = {'support': True}
                        if float(sim.get('z', 0.0)) < 0.3:
                            fields['deploy'] = True
                        fields['altitude'] = round(rs[2], 2)
                        nav = navigate(sim, goal, ARENA)
                        mag = math.hypot(*nav)
                        if mag > 0.05:
                            s = pace(rs, err, SPEED_CAP[slot])
                            fields['move'] = [round(nav[0] / mag * s, 3),
                                              round(nav[1] / mag * s, 3)]
                        else:
                            fields['move'] = [0.0, 0.0]
                    else:                          # docked: engine auto-returns
                        fields = {'move': [0.0, 0.0], 'altitude': 0.0}
                    act[slot] = fields
                    continue
                nav = navigate(sim, goal, ARENA)
                mag = math.hypot(*nav)
                if mag > 0.05:
                    want = pace(rs, err, SPEED_CAP[slot])
                    move = (nav[0] / mag * want, nav[1] / mag * want)
                elif err > 0.5:
                    # navigate found no route (graph quirk from a step edge or a
                    # goal inside a station box): drive at the goal directly and
                    # let collisions/unstick take over, instead of braking frozen.
                    want = min(SPEED_CAP[slot], 0.5 + 0.25 * err)
                    move = (goal_dir[0] * want, goal_dir[1] * want)
                else:
                    want, move = 0.0, (0.0, 0.0)
                esc = unstick[rid].command(t_now, want, speed, goal_dir)
                if esc is not None:
                    act[slot] = {'move': [round(esc[0], 3), round(esc[1], 3)]}
                elif want <= 0.0:
                    act[slot] = {'move': [0.0, 0.0], 'brake': True}
                else:
                    fields = {'move': [round(move[0], 3), round(move[1], 3)]}
                    if want > 0.2 and speed < 0.3:
                        # slope/step climbs draw on the supercap (reference drive())
                        fields['power'] = 200
                    act[slot] = fields
            actions[team] = act

        transition = env.step(actions)
        if t_now >= next_record_t - 1e-6 or transition['terminated']:
            snap = dict(t=round(t_now, 2), robots={})
            for rid, r in robots_by_id.items():
                if rid.split('-')[1] in SLOTS:
                    ox, oy = arena_to_off(r['x'], r['y'])
                    snap['robots'][rid] = dict(
                        x=round(ox, 3), y=round(oy, 3),
                        z=round(float(r.get('z', 0.0)), 3),
                        hp=round(float(r.get('hp', 0.0)), 1))
            sim_traj.append(snap)
            next_record_t = math.floor(t_now) + 1
        if transition['terminated'] or transition['truncated']:
            break

    result = dict(
        engine='arena1_sim rmuc_arena (Rust)',
        season='2026', map='rmuc2026', seed=seed, duration=duration,
        source_replay=str(replay_path),
        game_id=meta.get('game_id'), school=meta.get('school'),
        opponent=meta.get('opponent'),
        mode='movement-only replay (no fire, no combat claims)',
        spawn_fallbacks=fallbacks,
        engine_notes=[
            'aerial: move only obeyed in support mode; altitude clamped 1.5-2.08 m',
            'historical t=0 starts inside the base collider margin use engine spawns',
            'wedge recovery backs off 0.8 s after 1.2 s of commanded-but-stalled motion',
        ],
        frames_note='per-second snapshots converted back to official referee frame',
        traj=sim_traj)
    (out / 'simulated_game.json').write_text(
        json.dumps(result, ensure_ascii=False), encoding='utf-8')
    env.close()
    return out / 'simulated_game.json'


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--replay', required=True, help='replay JSON from the export')
    ap.add_argument('--out', required=True, help='run output directory')
    ap.add_argument('--seed', type=int, default=42)
    a = ap.parse_args()
    print(f'[done] {run(a.replay, a.out, a.seed)}')


if __name__ == '__main__':
    main()
