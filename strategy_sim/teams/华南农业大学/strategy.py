"""华南农业大学 2027 策略 v4 — 由 RMUC 2026 区域赛数据导出(自动生成,勿手改)。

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

ROUTES = {'3': [[10.0, 4.57, 10], [1.87, 2.79, 5], [9.71, 3.82, 6], [17.17, 6.35, 5], [1.76, 1.09, 7], [9.96, 3.48, 6], [18.96, 14.26, 10], [21.28, 7.71, 5], [22.43, 7.57, 10], [22.48, 9.53, 4], [2.98, 1.12, 4], [12.69, 10.73, 9], [11.41, 9.59, 6], [17.81, 14.3, 4], [21.29, 10.32, 10], [20.23, 7.97, 10], [26.29, 6.33, 6]], '4': [[11.08, 12.12, 7], [9.84, 4.29, 9], [8.22, 7.31, 10], [2.67, 1.52, 5], [17.37, 9.89, 7], [2.72, 0.51, 5], [17.26, 10.53, 5], [12.07, 9.32, 8], [19.63, 8.33, 5], [22.36, 7.09, 10], [22.13, 5.15, 4], [2.49, 1.25, 7], [10.79, 11.56, 10], [12.26, 9.13, 7], [24.45, 0.28, 9], [21.21, 5.36, 7], [19.4, 6.9, 6], [3.06, 0.8, 4], [27.38, 5.55, 8]], '7': [[3.76, 7.32, 4], [9.32, 10.76, 4], [8.64, 5.77, 4], [1.62, 2.46, 4], [2.71, 2.58, 4]], '1': [[19.9, 14.39, 10], [15.71, 4.9, 6], [17.25, 14.45, 5], [2.54, 1.72, 6], [8.76, 7.44, 10], [7.07, 3.17, 10], [9.75, 3.87, 10]]}
SPEED = {'3': 1.06, '4': 1.14, '7': 0.84, '1': 0.87}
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
