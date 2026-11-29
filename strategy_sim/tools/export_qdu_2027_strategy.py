"""Export a 2027-rules strategy for one school from the RMUC 2026 dataset.

Implements strategy_sim/docs/strategy_export_2027_from_2026_design.md (this bundle).
Separation of concerns (user direction 2026-11-26): the artifact carries only
routes + speeds + generic auto-aim; ALL terrain locomotion (tunnel folding,
stair climbing, rough avoidance, separation, recovery) is delegated to the
reusable terrain_executor module so other policies can reuse it.

Mapping: infantry-3/4, sentry direct; 2027 heavy <- 2026 engineer (analogy);
2026 hero / big drone are historical roles (not mapped); 2027 aerial system
stays docked.  Sentry route comes from a working patrol game (the representative
game's sentry had a hardware fault - user correction).
"""
from __future__ import annotations

import argparse
import json
import math
import sqlite3
import statistics
from collections import defaultdict
from pathlib import Path

FIELD_W, FIELD_H = 28.0, 15.0
STOP_RADIUS, STOP_MIN_S, MERGE_RADIUS = 1.0, 4, 1.5
MOVING, SPEED_CAP = 0.3, 4.5
SLOT_FROM_ROLE = {'3': '步兵3', '4': '步兵4', '7': '哨兵', '1': '工程'}
ROLE_NOTE = {
    '3': '直接映射:2026 步兵3 -> 2027 步兵3',
    '4': '直接映射:2026 步兵4 -> 2027 步兵4',
    '7': '直接映射:2026 哨兵 -> 2027 哨兵',
    '1': '跨年类比:2026 工程 -> 2027 重装(装配任务/慢速/上装配区性质相似)',
}


def extract_stops(frames):
    pts = []
    for f in sorted(frames):
        t, x, y, hp = int(f[0]), f[1], f[2], f[4]
        if hp is None or hp <= 0 or x is None or (x == 0 and y == 0):
            continue
        if not (0 <= x <= FIELD_W and 0 <= y <= FIELD_H):
            continue
        pts.append((t, x, y))
    stops, i = [], 0
    while i < len(pts):
        t0, x0, y0 = pts[i]
        j = i
        while (j + 1 < len(pts) and pts[j + 1][0] - pts[j][0] == 1
               and math.hypot(pts[j + 1][1] - x0, pts[j + 1][2] - y0) <= STOP_RADIUS):
            j += 1
        if pts[j][0] - t0 >= STOP_MIN_S:
            window = pts[i:j + 1]
            stops.append((round(sum(p[1] for p in window) / len(window), 2),
                          round(sum(p[2] for p in window) / len(window), 2),
                          pts[j][0] - t0, t0, pts[j][0]))
        i = j + 1
    merged = []
    for s in stops:
        if merged and math.hypot(s[0] - merged[-1][0], s[1] - merged[-1][1]) < MERGE_RADIUS:
            m = merged[-1]
            merged[-1] = (s[0], s[1], m[2] + s[2], m[3], s[4])
        else:
            merged.append(s)
    return merged


def extract_patrol(frames, cell=2.0, top=5, dwell=4, max_x=None):
    pts = []
    for f in sorted(frames):
        t, x, y, hp = int(f[0]), f[1], f[2], f[4]
        if hp is None or hp <= 0 or x is None or (x == 0 and y == 0):
            continue
        if not (0 <= x <= FIELD_W and 0 <= y <= FIELD_H):
            continue
        pts.append((t, x, y))
    cells = {}
    for t, x, y in pts:
        if max_x is not None and x > max_x:
            continue
        cells.setdefault((int(x // cell), int(y // cell)), []).append((t, x, y))
    best = sorted(cells.items(), key=lambda kv: -len(kv[1]))[:top]
    if len(best) < 2:
        return []
    best.sort(key=lambda kv: sorted(v[0] for v in kv[1])[len(kv[1]) // 2])
    loop = []
    for (ix, iy), visitors in best:
        loop.append((round(sum(v[1] for v in visitors) / len(visitors), 2),
                     round(sum(v[2] for v in visitors) / len(visitors), 2), dwell))
    return loop


def sentry_frames(db, school, game_id):
    con = sqlite3.connect(db)
    cur = con.cursor()
    cur.execute("SELECT 红方学校, 蓝方学校 FROM matches WHERE game_id=?", (game_id,))
    row = cur.fetchone()
    if row is None:
        return []
    camp = '红' if row[0] == school else '蓝'
    cur.execute('SELECT 时刻秒, x, y, z, 当前血量 FROM timeseries WHERE game_id=? '
                "AND 学校名=? AND 机器人类型='哨兵' ORDER BY 时刻秒", (game_id, school))
    frames = []
    for t, x, y, z, hp in cur.fetchall():
        if x is None or y is None:
            x = y = 0
        if camp == '蓝':
            x, y = FIELD_W - x, FIELD_H - y
        frames.append([t, x, y, z, hp])
    con.close()
    return frames


def moving_speeds(db, school):
    con = sqlite3.connect(db)
    cur = con.cursor()
    cur.execute("SELECT game_id FROM matches WHERE 红方学校=? OR 蓝方学校=?",
                (school, school))
    gids = [r[0] for r in cur.fetchall()]
    ph = ",".join("?" * len(gids))
    roles = ('步兵3', '步兵4', '哨兵', '工程')
    cur.execute(f'SELECT game_id, 机器人类型, 时刻秒, x, y, "当前血量" '
                f"FROM timeseries WHERE game_id IN ({ph}) AND 学校名=? "
                f"AND 机器人类型 IN ({','.join('?' * len(roles))})",
                gids + [school] + list(roles))
    per = defaultdict(list)
    for gid, rtype, t, x, y, hp in cur.fetchall():
        per[(gid, rtype)].append((t, x, y, hp))
    con.close()
    speeds = defaultdict(list)
    for (gid, rtype), pts in per.items():
        pts.sort()
        for a, b in zip(pts, pts[1:]):
            if b[0] - a[0] != 1 or a[3] <= 0 or b[3] <= 0:
                continue
            if a[1] is None or b[1] is None or (a[1] == 0 and a[2] == 0) \
                    or (b[1] == 0 and b[2] == 0):
                continue
            d = math.hypot(b[1] - a[1], b[2] - a[2])
            if MOVING < d <= SPEED_CAP:
                speeds[rtype].append(d)
    return {r: round(statistics.median(v), 2) for r, v in speeds.items() if v}


STRATEGY_TEMPLATE = '''"""{school} 2027 策略 v4 — 由 RMUC 2026 区域赛数据导出(自动生成,勿手改)。

职责分离(用户要求):本文件只做三件事——路线(驻点/巡逻脚本+驻留)、
速度建议(SPEED)、通用自瞄(非数据导出)。每个槽位输出 **goal 目标点**
(official 系;驻留时 goal=None)与射击字段;**所有移动(过洞折叠、上台阶
climb、屏蔽起伏、避让、脱困)由驱动器侧的 terrain_executor 完成**,任何
策略换上同一驱动即自动获得地形能力。
2026 英雄/大无人机为历史角色不映射;2027 空中系统无数据基础,舱内待机。
"""
import math

try:
    from sdk import aim_at, aim_pitch
except ImportError:
    from rmuc_arena.sdk import aim_at, aim_pitch

ROUTES = {routes}
ROUTE_SCHEDULE = {schedule}
ROUTE_REPEAT = {repeat}
SPEED = {speed}
HOLD_RADIUS = 1.2
FIRE_RANGE = 9.0
HEAT_GATE = {{"1": 80, "3": 200, "4": 200, "7": 200}}
LOW_HEALTH_FRACTION = 0.35
HEAL_RESUME_FRACTION = 0.90
ROUTE_LATE_GRACE_S = 25.0
WAYPOINT_TIMEOUT_S = 45.0
MATCH_DURATION_S = 420.0


def _inside(point, polygon):
    if not polygon:
        return False
    x, y = point
    inside = False
    j = len(polygon) - 1
    for i, (xi, yi) in enumerate(polygon):
        xj, yj = polygon[j]
        if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
            inside = not inside
        j = i
    return inside


def _supply(observation, team):
    zone = next((z for z in observation.get('arena', {{}}).get('zones', [])
                 if z.get('id') == team + '_supply'), None)
    if zone and zone.get('x') is not None and zone.get('y') is not None:
        if team == 'blue':
            goal = (28.0 - zone['x'], zone['y'])
            polygon = [(28.0 - x, y) for x, y in zone.get('polygon', [])]
        else:
            goal = (zone['x'], 15.0 - zone['y'])
            polygon = [(x, 15.0 - y) for x, y in zone.get('polygon', [])]
        return goal, polygon
    return (1.4, 2.0), []


def act(observation, state):
    """Returns per slot: {{'goal': (x, y) | None, ...combat fields}}."""
    state = state or {{}}
    out = {{}}
    now = observation.get('time', 0.0)
    own = {{str(r.get('slot')): r for r in observation.get('robots', [])}}
    enemies = [e for e in observation.get('enemies', []) if e.get('alive')]
    duration = float(observation.get('duration', MATCH_DURATION_S) or MATCH_DURATION_S)
    for slot in observation.get('controlled_ids', []):
        slot_id = str(slot)
        robot = own.get(slot_id)
        if robot is None or not robot.get('alive', True):
            out[slot] = {{'goal': None}}
            continue
        if slot_id == '6':
            out[slot] = {{'goal': None}}          # no 2026 basis: docked
            continue
        route = ROUTES.get(slot_id) or []
        if not route:
            out[slot] = {{'goal': None}}
            continue
        mem = state.setdefault(slot_id, {{'wp': 0, 'arrived': None}})
        mem['wp'] = max(0, min(int(mem.get('wp', 0)), len(route) - 1))
        local_pos = (robot['x'], 15.0 - robot['y'])
        team = observation.get('team') or robot.get('team') or 'red'
        supply_goal, supply_polygon = _supply(observation, team)
        hp = float(robot.get('hp', 0.0) or 0.0)
        max_hp = float(robot.get('max_hp', 0.0) or 0.0)
        hp_fraction = hp / max_hp if max_hp > 0.0 else 1.0
        speed = max(0.5, float(SPEED.get(slot_id, 1.5)))
        home_eta = math.hypot(supply_goal[0] - local_pos[0],
                              supply_goal[1] - local_pos[1]) / speed + 25.0
        if not mem.get('returning_home') and hp_fraction <= LOW_HEALTH_FRACTION \\
                and now + home_eta < duration - 3.0:
            mem['returning_home'] = True
            mem['resume_wp'] = mem['wp']
            mem['arrived'] = None
            mem['wp_t'] = now
        fields = {{}}
        if mem.get('returning_home'):
            at_supply = _inside(local_pos, supply_polygon) or \\
                math.hypot(local_pos[0] - supply_goal[0],
                           local_pos[1] - supply_goal[1]) < 0.9
            if at_supply and hp_fraction >= HEAL_RESUME_FRACTION:
                mem['returning_home'] = False
                mem['wp'] = min(int(mem.get('resume_wp', mem['wp'])), len(route) - 1)
                mem.pop('resume_wp', None)
                mem['arrived'] = None
                mem['wp_t'] = now
                mem['resume_hold_until'] = now + 8.0
            else:
                if not at_supply:
                    fields['goal'] = supply_goal
        else:
            schedule = ROUTE_SCHEDULE.get(slot_id) or []
            wp = mem['wp']
            if now >= mem.get('resume_hold_until', 0.0):
                while wp < len(route) - 1 and wp < len(schedule):
                    end = schedule[wp][1]
                    if end is None or now <= float(end) + ROUTE_LATE_GRACE_S:
                        break
                    wp += 1
                    mem['wp'] = wp
                    mem['arrived'] = None
                    mem['wp_t'] = now
            gx, gy, dwell = route[mem['wp']]
            err = math.hypot(gx - local_pos[0], gy - local_pos[1])
            timing = schedule[mem['wp']] if mem['wp'] < len(schedule) else (None, None)
            start, end = timing
            if mem.get('wp_t') is None:
                mem['wp_t'] = now
            if err >= HOLD_RADIUS and not any(t is not None for t in timing) \\
                    and slot_id != '7' and now - mem['wp_t'] > WAYPOINT_TIMEOUT_S \\
                    and mem['wp'] < len(route) - 1:
                mem['wp'] += 1
                mem['wp_t'] = now
                mem['arrived'] = None
                gx, gy, dwell = route[mem['wp']]
                timing = schedule[mem['wp']] if mem['wp'] < len(schedule) else (None, None)
                start, end = timing
                err = math.hypot(gx - local_pos[0], gy - local_pos[1])
            if err < HOLD_RADIUS:
                if mem['arrived'] is None:
                    mem['arrived'] = now
                release_at = mem['arrived'] + dwell
                if end is not None:
                    release_at = max(release_at, float(end))
                if now >= release_at and (start is None or now >= float(start)):
                    if mem['wp'] < len(route) - 1:
                        next_start = schedule[mem['wp'] + 1][0] \\
                            if mem['wp'] + 1 < len(schedule) else None
                        if next_start is None or now >= float(next_start):
                            mem['wp'] += 1
                            mem['arrived'] = None
                            mem['wp_t'] = now
                    elif ROUTE_REPEAT.get(slot_id, False):
                        mem['wp'] = 0
                        mem['arrived'] = None
                        mem['wp_t'] = now
                    else:
                        mem['route_done'] = True
                if not mem.get('route_done'):
                    # A waypoint dwell is a deliberate hold, not an idle timeout.
                    pass
            else:
                mem['arrived'] = None
                fields['goal'] = (gx, gy)
        if enemies:
            target = min(enemies, key=lambda e: math.hypot(
                e['x'] - robot['x'], e['y'] - robot['y']))
            dist = math.hypot(target['x'] - robot['x'], target['y'] - robot['y'])
            if dist < FIRE_RANGE and robot.get('heat', 0.0) < HEAT_GATE.get(slot, 200):
                fields['aim'] = aim_at(robot, target)
                fields['pitch'] = aim_pitch(robot, target)
                if robot.get('ammo', 0) > 0 or robot.get('pending_ammo'):
                    fields['fire'] = True
                elif not fields.get('buy_ammo'):
                    fields['buy_ammo'] = {{'amount': 40 if slot_id == '1' else 100,
                                           'remote': True}}
        out[slot] = fields
    return out, state
'''


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--db', required=True)
    ap.add_argument('--replay', required=True)
    ap.add_argument('--school', default='青岛大学')
    ap.add_argument('--out', required=True)
    ap.add_argument('--sentry-game', type=int, default=1779611369267)
    a = ap.parse_args()

    replay = json.loads(Path(a.replay).read_text(encoding='utf-8'))
    speeds = moving_speeds(a.db, a.school)
    routes, trace = {}, {}
    for slot, role in SLOT_FROM_ROLE.items():
        if slot == '7':
            frames = sentry_frames(a.db, a.school, a.sentry_game)
            stops = extract_patrol(frames, max_x=10.0) or extract_stops(frames)
        else:
            frames = replay['robots'].get(slot, {}).get('frames', [])
            stops = extract_stops(frames)
        if not stops:
            continue
        routes[slot] = [[s[0], s[1], s[2]] for s in stops]
        note = ROLE_NOTE[slot]
        if slot == '7':
            note += f';路线来源局 {a.sentry_game}(哨兵正常巡逻;代表局哨兵故障,用户更正)'
        trace[slot] = dict(source_role=role, note=note,
                           speed_mps=speeds.get(role),
                           stops=[dict(x=s[0], y=s[1], dwell_s=s[2],
                                       game_t_start=s[3] if len(s) > 3 else None,
                                       game_t_end=s[4] if len(s) > 4 else None)
                                  for s in stops])
    speed_map = {slot: speeds.get(role, 1.5) for slot, role in SLOT_FROM_ROLE.items()}

    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    strategy = STRATEGY_TEMPLATE.format(
        school=a.school, games=replay.get('sched', ''), game_id=replay['game_id'],
        routes=routes,
        schedule={slot: [[s.get('game_t_start'), s.get('game_t_end')]
                         for s in data['stops']]
                  for slot, data in trace.items()},
        repeat={'7': True} if '7' in routes else {},
        speed=speed_map)
    (out / 'strategy.py').write_text(strategy, encoding='utf-8')
    (out / 'strategy_data.json').write_text(json.dumps(dict(
        school=a.school, data_year='RMUC 2026 区域赛(东部)', target='2027 rules/lineup',
        representative_game=replay['game_id'], routes=trace,
        executor='terrain_executor.py (tunnels/steps/rough/separation, strategy-agnostic)',
        excluded={'6': '2027 空中系统无 2026 数据基础,不导出行为',
                  'hero_2026': '2026 英雄为历史角色,不映射',
                  'aerial_2026': '2026 大无人机为历史角色,不映射'},
        boundaries=['坐标为 2026 官方系目标点在 2027 地图上的近似',
                    '射击层为通用自瞄,非数据导出',
                    '命中率不作为导出判据']), ensure_ascii=False, indent=1),
        encoding='utf-8')
    (out / 'README.md').write_text(
        f'# {a.school} 2027 导出策略(v3,执行器分离)\n\n'
        '路线/速度/射击在本文件;移动执行全部在 `terrain_executor.py`(过洞折叠、'
        '台阶 climb、屏蔽起伏、队内避让、脱困),策略无关可复用。\n'
        f'- 路线:非哨兵=代表局 {replay["game_id"]} 驻点;哨兵=巡逻局 {a.sentry_game}(用户更正)\n'
        f'- 速度:{speed_map}\n- 打包沙箱:cat terrain_executor.py strategy.py\n',
        encoding='utf-8')
    for slot in routes:
        print(f'[route] slot {slot} <- {SLOT_FROM_ROLE[slot]}: '
              f'{len(routes[slot])} 驻点, 速度 {speed_map.get(slot)} m/s')
    print(f'[done] {out}/strategy.py')


if __name__ == '__main__':
    main()
