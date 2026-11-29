"""东北大学 2027 策略 v4 — 由 RMUC 2026 区域赛数据导出(自动生成,勿手改)。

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

ROUTES = {'3': [[3.51, 6.73, 6], [9.92, 3.54, 21], [16.03, 4.58, 17], [16.51, 6.98, 5], [17.93, 14.17, 5], [9.43, 11.16, 4], [6.36, 8.98, 7], [9.55, 0.84, 4], [16.85, 5.59, 13], [16.27, 12.07, 13], [10.96, 4.74, 4], [15.95, 11.67, 31], [21.99, 9.23, 21], [27.27, 8.49, 10], [23.67, 8.46, 6], [23.81, 12.85, 14], [26.04, 9.64, 4], [22.45, 12.35, 5], [22.13, 9.72, 7], [16.01, 11.73, 16], [20.52, 10.79, 4]], '4': [[6.75, 11.75, 6], [8.51, 11.33, 7], [9.16, 4.03, 6], [11.76, 6.28, 9], [20.0, 8.9, 12], [16.07, 4.3, 5], [8.84, 0.81, 4], [16.66, 0.29, 4], [24.63, 2.08, 14], [22.82, 1.94, 4], [13.17, 8.05, 10], [9.09, 0.36, 12], [21.33, 7.68, 10], [27.01, 6.55, 48]], '7': [[9.21, 11.59, 4], [4.91, 8.6, 4], [2.63, 1.02, 4], [3.72, 8.15, 4], [3.67, 7.83, 4]], '1': [[2.02, 2.48, 14], [11.7, 12.99, 19], [19.24, 9.54, 15], [26.43, 5.91, 7], [10.15, 12.69, 5], [17.02, 5.81, 4], [20.31, 11.92, 6], [2.84, 1.46, 5], [10.89, 0.15, 5], [7.42, 4.42, 8], [3.93, 5.07, 200]]}
ROUTE_SCHEDULE = {'3': [[1, 7], [11, 33], [42, 72], [77, 82], [89, 94], [113, 117], [120, 127], [135, 139], [144, 158], [161, 174], [179, 183], [192, 242], [247, 269], [276, 286], [290, 296], [305, 320], [328, 332], [343, 348], [364, 371], [383, 399], [412, 416]], '4': [[7, 13], [16, 23], [31, 37], [44, 53], [66, 78], [110, 115], [119, 123], [133, 137], [144, 161], [162, 166], [187, 197], [230, 243], [253, 263], [266, 386]], '7': [[None, None], [None, None], [None, None], [None, None], [None, None]], '1': [[7, 21], [28, 47], [63, 79], [85, 92], [109, 114], [133, 137], [146, 152], [176, 181], [196, 201], [209, 217], [219, 419]]}
ROUTE_REPEAT = {'7': True}
SPEED = {'3': 1.35, '4': 1.31, '7': 0.64, '1': 0.74}
HOLD_RADIUS = 1.2
FIRE_RANGE = 9.0
HEAT_GATE = {"1": 80, "3": 200, "4": 200, "7": 200}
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
    zone = next((z for z in observation.get('arena', {}).get('zones', [])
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
    """Returns per slot: {'goal': (x, y) | None, ...combat fields}."""
    state = state or {}
    out = {}
    now = observation.get('time', 0.0)
    own = {str(r.get('slot')): r for r in observation.get('robots', [])}
    enemies = [e for e in observation.get('enemies', []) if e.get('alive')]
    duration = float(observation.get('duration', MATCH_DURATION_S) or MATCH_DURATION_S)
    for slot in observation.get('controlled_ids', []):
        slot_id = str(slot)
        robot = own.get(slot_id)
        if robot is None or not robot.get('alive', True):
            out[slot] = {'goal': None}
            continue
        if slot_id == '6':
            out[slot] = {'goal': None}          # no 2026 basis: docked
            continue
        route = ROUTES.get(slot_id) or []
        if not route:
            out[slot] = {'goal': None}
            continue
        mem = state.setdefault(slot_id, {'wp': 0, 'arrived': None})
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
        if not mem.get('returning_home') and hp_fraction <= LOW_HEALTH_FRACTION \
                and now + home_eta < duration - 3.0:
            mem['returning_home'] = True
            mem['resume_wp'] = mem['wp']
            mem['arrived'] = None
            mem['wp_t'] = now
        fields = {}
        if mem.get('returning_home'):
            at_supply = _inside(local_pos, supply_polygon) or \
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
            if err >= HOLD_RADIUS and not any(t is not None for t in timing) \
                    and slot_id != '7' and now - mem['wp_t'] > WAYPOINT_TIMEOUT_S \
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
                        next_start = schedule[mem['wp'] + 1][0] \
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
                    fields['buy_ammo'] = {'amount': 40 if slot_id == '1' else 100,
                                           'remote': True}
        out[slot] = fields
    return out, state
