"""青岛大学 2027 策略 v4 — 由 RMUC 2026 区域赛数据导出(自动生成,勿手改)。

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

ROUTES = {'3': [[12.0, 9.88, 4], [2.54, 1.52, 10], [9.13, 1.24, 5], [2.07, 1.91, 5], [12.0, 9.25, 13], [1.81, 2.05, 5], [16.91, 14.51, 8], [2.73, 1.5, 13], [13.38, 10.16, 10], [2.78, 2.07, 7], [8.83, 5.95, 5], [12.65, 10.08, 7], [15.4, 9.9, 19], [14.35, 3.76, 9], [19.83, 14.35, 12], [17.47, 14.02, 4]], '4': [[2.7, 5.91, 4], [14.41, 1.38, 8], [3.22, 0.94, 9], [15.42, 13.31, 10], [11.66, 0.67, 9], [13.19, 13.54, 5], [14.94, 1.26, 10], [3.18, 1.0, 15], [16.33, 11.87, 5], [14.26, 1.48, 21], [11.87, 3.49, 8], [15.38, 1.34, 9], [18.96, 4.55, 16], [20.63, 8.74, 5], [13.65, 1.77, 13]], '7': [[3.7, 9.41, 4], [4.83, 8.97, 4], [7.99, 9.3, 4], [9.1, 9.84, 4], [9.36, 10.47, 4]], '1': [[2.04, 8.85, 4], [9.51, 10.11, 97], [3.98, 6.45, 9], [10.2, 11.04, 31], [3.95, 8.16, 7], [10.02, 10.79, 11], [9.67, 3.2, 28], [2.54, 5.8, 14], [8.98, 5.86, 4], [9.46, 3.15, 58], [14.43, 2.64, 6], [13.4, 9.86, 47], [16.51, 12.26, 14]]}
SPEED = {'3': 1.16, '4': 1.19, '7': 0.42, '1': 0.72}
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
        if err < HOLD_RADIUS:
            if mem['arrived'] is None:
                mem['arrived'] = now
            if now - mem['arrived'] >= dwell:
                mem['wp'] = (mem['wp'] + 1) % len(route)
                mem['arrived'] = None
            # dwelling: no goal -> the driver brakes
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
