"""东莞理工学院 2027 策略 v4 — 由 RMUC 2026 区域赛数据导出(自动生成,勿手改)。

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

ROUTES = {'3': [[19.63, 14.14, 7], [2.29, 0.46, 4], [11.23, 13.51, 7], [19.9, 14.05, 9], [2.32, 0.71, 6], [9.28, 11.1, 10], [11.74, 13.58, 5], [22.56, 5.27, 5], [25.05, 11.65, 5], [18.54, 12.29, 5], [1.84, 1.37, 4], [20.91, 10.69, 4], [23.39, 8.21, 8], [21.87, 7.46, 10]], '4': [[19.65, 14.23, 9], [1.9, 2.11, 6], [19.28, 14.32, 10], [17.83, 13.82, 7], [2.79, 2.16, 10], [11.65, 13.19, 4], [15.39, 10.58, 5], [2.3, 1.6, 7], [12.48, 13.85, 10], [2.67, 2.03, 9], [10.87, 13.63, 10], [10.25, 11.11, 4], [21.97, 8.27, 10]], '7': [[3.81, 6.69, 4], [4.47, 7.71, 4], [5.2, 8.14, 4], [6.93, 9.14, 4], [8.93, 10.69, 4]], '1': [[10.4, 11.08, 10], [11.38, 13.19, 10], [2.03, 2.09, 5], [5.09, 13.09, 10], [5.05, 5.0, 10], [2.76, 1.51, 7], [7.51, 4.5, 6], [1.14, 8.53, 10], [4.06, 7.51, 10], [2.43, 5.97, 10], [6.33, 5.3, 7], [2.9, 1.15, 9], [8.53, 2.65, 10]]}
SPEED = {'3': 1.11, '4': 1.18, '7': 0.39, '1': 0.71}
WAYPOINT_TIMEOUT_S = 45.0
HOLD_RADIUS = 1.2
FIRE_RANGE = 9.0
HEAT_GATE = {"1": 80, "3": 200, "4": 200, "7": 200}


def act(observation, state):
    """Returns per slot: {'goal': (x, y) | None, ...combat fields}."""
    state = state or {}
    out = {}
    now = observation.get('time', 0.0)
    own = {str(r.get('slot')): r for r in observation.get('robots', [])}
    enemies = [e for e in observation.get('enemies', []) if e.get('alive')]
    for slot in observation.get('controlled_ids', []):
        robot = own.get(str(slot))
        if robot is None or not robot.get('alive', True):
            out[slot] = {'goal': None}
            continue
        if slot == '6':
            out[slot] = {'goal': None}          # no 2026 basis: docked
            continue
        route = ROUTES.get(slot) or []
        if not route:
            out[slot] = {'goal': None}
            continue
        mem = state.setdefault(slot, {'wp': 0, 'arrived': None})
        gx, gy, dwell = route[mem['wp'] % len(route)]
        err = math.hypot(gx - robot['x'], (15.0 - robot['y']) - gy)
        fields = {}
        if mem.get('wp_t') is None:
            mem['wp_t'] = now
        if err >= HOLD_RADIUS and now - mem['wp_t'] > WAYPOINT_TIMEOUT_S:
            mem['wp'] = (mem['wp'] + 1) % len(route)   # skip the stalled leg
            mem['wp_t'] = now
            gx, gy, dwell = route[mem['wp'] % len(route)]
            err = math.hypot(gx - robot['x'], (15.0 - robot['y']) - gy)
        if err < HOLD_RADIUS:
            if mem['arrived'] is None:
                mem['arrived'] = now
            if now - mem['arrived'] >= dwell:
                mem['wp'] = (mem['wp'] + 1) % len(route)
                mem['arrived'] = None
                mem['wp_t'] = now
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
                    fields['buy_ammo'] = {'amount': 40 if slot == '1' else 100,
                                           'remote': True}
        out[slot] = fields
    return out, state
