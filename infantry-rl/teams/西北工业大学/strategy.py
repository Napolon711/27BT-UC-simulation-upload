"""西北工业大学 2027 策略 v4 — 由 RMUC 2026 区域赛数据导出(自动生成,勿手改)。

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

ROUTES = {'3': [[16.94, 2.19, 9], [3.2, 2.26, 8], [9.02, 3.7, 7], [12.26, 1.36, 6], [16.91, 2.49, 5], [13.74, 3.92, 4], [12.82, 1.38, 5], [20.27, 9.91, 4], [2.34, 2.0, 4], [18.73, 13.83, 5], [24.71, 5.96, 7], [3.05, 2.25, 4], [9.05, 3.09, 10], [11.32, 12.74, 7], [17.28, 14.47, 5], [18.69, 10.83, 6], [24.51, 5.68, 4]], '4': [[2.85, 6.21, 6], [15.67, 4.19, 10], [11.62, 10.35, 8], [2.07, 1.83, 10], [13.29, 3.21, 10], [1.62, 2.13, 7], [9.66, 3.34, 9], [8.16, 3.21, 8], [8.55, 1.16, 6], [24.22, 1.23, 10], [9.7, 0.5, 10]], '7': [[3.42, 8.16, 10]], '1': [[2.25, 8.81, 9], [11.11, 12.45, 10], [9.61, 4.71, 10], [7.69, 3.33, 10], [9.61, 4.46, 10]]}
SPEED = {'3': 1.02, '4': 0.97, '7': 0.61, '1': 0.86}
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
