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

ROUTES = {'3': [[9.72, 3.16, 10], [6.73, 5.22, 4], [9.53, 3.77, 5], [17.3, 8.64, 10], [2.72, 2.17, 5], [9.58, 3.92, 10], [10.16, 10.84, 6], [9.6, 3.57, 6], [10.68, 12.22, 7], [9.8, 3.5, 8], [2.01, 2.04, 8], [9.31, 4.3, 7], [6.19, 6.24, 4], [1.82, 2.58, 6], [8.2, 4.2, 6], [1.44, 3.2, 10], [8.06, 1.64, 10], [21.18, 7.12, 4]], '4': [[6.92, 11.98, 9], [10.13, 10.95, 7], [9.57, 4.07, 9], [10.97, 11.81, 10], [16.55, 9.56, 8], [2.31, 1.6, 5], [10.3, 11.39, 10], [10.06, 11.12, 10], [6.85, 12.52, 10], [4.61, 6.46, 4], [6.75, 12.28, 10], [1.73, 2.5, 4], [7.36, 5.04, 5], [7.24, 11.51, 10], [9.27, 3.14, 4], [5.41, 13.88, 6], [1.68, 2.23, 6], [8.69, 0.3, 10]], '7': [[2.51, 0.85, 4], [3.0, 5.17, 4], [3.52, 7.81, 4], [3.56, 8.03, 4], [5.04, 8.81, 4]], '1': [[4.48, 12.87, 10], [1.67, 1.65, 8], [4.69, 12.78, 10]]}
SPEED = {'3': 1.35, '4': 1.31, '7': 0.64, '1': 0.74}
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
