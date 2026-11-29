"""广州城市理工学院 2027 策略 v4 — 由 RMUC 2026 区域赛数据导出(自动生成,勿手改)。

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

ROUTES = {'3': [[2.51, 6.25, 4], [9.97, 9.97, 5], [10.47, 10.87, 10], [11.77, 13.4, 10], [8.82, 11.49, 7], [2.65, 1.93, 9], [10.98, 11.11, 10], [9.11, 6.79, 4], [8.9, 9.7, 10], [9.72, 4.33, 10], [10.07, 10.59, 10], [9.65, 4.63, 9], [7.6, 10.31, 5], [4.44, 9.23, 10], [2.68, 2.11, 4], [10.02, 12.05, 10]], '4': [[16.0, 14.3, 9], [2.41, 2.34, 10], [16.51, 6.17, 5], [9.39, 0.86, 10], [1.33, 2.29, 10], [7.99, 9.32, 9], [1.47, 2.38, 9], [25.51, 5.66, 10], [19.36, 10.96, 10], [1.34, 2.38, 6], [6.86, 9.73, 5]], '7': [[8.93, 8.59, 4], [2.33, 2.53, 4], [9.58, 12.55, 4], [7.1, 11.65, 4], [7.1, 12.66, 4]], '1': [[3.43, 6.79, 6], [11.51, 12.75, 10], [9.36, 11.05, 4], [11.17, 12.27, 10], [9.15, 10.68, 8], [2.29, 3.98, 10], [4.61, 12.76, 10]]}
SPEED = {'3': 1.03, '4': 1.12, '7': 0.68, '1': 0.92}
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
