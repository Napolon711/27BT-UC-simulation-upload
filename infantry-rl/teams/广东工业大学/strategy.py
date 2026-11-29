"""广东工业大学 2027 策略 v4 — 由 RMUC 2026 区域赛数据导出(自动生成,勿手改)。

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

ROUTES = {'3': [[3.29, 8.46, 4], [12.07, 10.95, 5], [17.02, 12.32, 10], [18.07, 14.13, 4], [16.33, 4.39, 7], [2.7, 1.16, 5], [8.18, 3.58, 10], [16.12, 3.56, 10], [1.95, 2.22, 4], [16.29, 4.0, 10], [9.09, 0.45, 10], [2.45, 1.96, 5], [8.41, 1.65, 10]], '4': [[17.78, 3.38, 6], [2.51, 2.42, 7], [19.41, 4.87, 9], [16.17, 12.76, 10], [11.19, 13.19, 8], [17.0, 13.68, 4], [15.39, 13.3, 4], [13.4, 14.01, 10], [2.6, 2.71, 5], [13.51, 13.77, 10], [2.52, 1.9, 6], [11.02, 11.82, 10], [13.57, 13.94, 10], [18.32, 14.21, 10], [19.05, 12.47, 10]], '7': [[3.58, 8.25, 4], [3.63, 7.21, 4], [5.11, 6.55, 4], [6.89, 3.12, 4], [5.1, 1.06, 4]], '1': [[1.99, 8.67, 6], [11.82, 13.5, 10], [3.47, 7.3, 4], [10.02, 11.88, 5], [8.37, 9.9, 10], [1.96, 1.63, 10], [11.16, 12.73, 10], [1.73, 2.34, 6], [0.61, 4.05, 7], [2.33, 1.87, 10], [12.24, 13.66, 10], [0.33, 3.2, 10], [12.37, 13.63, 10], [9.97, 11.66, 10], [3.48, 5.48, 4], [7.45, 6.08, 5], [8.41, 7.24, 8]]}
SPEED = {'3': 1.0, '4': 0.99, '7': 0.41, '1': 0.84}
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
