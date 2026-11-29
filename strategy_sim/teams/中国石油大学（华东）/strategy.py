"""中国石油大学（华东） 2027 策略 v4 — 由 RMUC 2026 区域赛数据导出(自动生成,勿手改)。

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

ROUTES = {'3': [[7.58, 12.21, 7], [9.72, 12.69, 4], [2.95, 1.96, 8], [11.21, 14.25, 5], [13.16, 10.49, 5], [14.85, 11.84, 10], [9.18, 9.57, 8], [5.9, 7.27, 4], [1.75, 2.96, 4], [9.47, 4.12, 6], [11.21, 12.64, 10], [12.41, 9.86, 10], [7.73, 7.64, 8], [2.74, 1.7, 7], [10.57, 11.4, 8], [7.13, 11.88, 10], [11.41, 10.6, 9], [14.35, 10.22, 7]], '4': [[12.16, 6.81, 10], [11.82, 7.94, 10], [2.79, 1.73, 9], [14.86, 13.27, 4], [12.59, 10.7, 10], [2.53, 2.1, 10], [7.56, 4.99, 4], [8.62, 6.12, 6], [7.94, 9.2, 10], [1.82, 2.13, 5], [5.22, 6.98, 4], [11.18, 11.92, 10], [5.31, 4.54, 4], [2.73, 2.54, 4], [9.22, 10.63, 4]], '7': [[1.78, 3.47, 4], [2.26, 2.81, 4], [1.73, 4.18, 4], [4.51, 2.28, 4], [2.28, 1.84, 4]], '1': [[1.49, 8.37, 5], [11.37, 12.33, 10], [2.97, 1.48, 10], [12.13, 13.42, 10], [9.05, 13.44, 5], [5.07, 6.16, 10], [1.96, 2.03, 4], [12.2, 13.53, 10]]}
SPEED = {'3': 1.46, '4': 1.61, '7': 0.83, '1': 1.01}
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
