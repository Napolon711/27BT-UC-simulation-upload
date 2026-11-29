"""Reusable terrain locomotion executor (simulation side, strategy-agnostic).

Any policy hands this layer a goal point in the OFFICIAL referee frame; the
executor makes the chassis reach it legally on the 2027 map:

  * tunnels    — foldable chassis cross the six production tunnels as
                 entry-align -> bore centre -> exit-align legs, folded for the
                 WHOLE passage (unfolding inside the bore wedges against the
                 roof — probe-verified) and unfolding after the far side.
  * stairs     — stair-climbing wheel-legged chassis mount stepped terrain with
                 the probe-verified recipe: slow 0.6 m/s press, heading into the
                 flight, ``climb: 1.0`` until past the top tread. Faster speeds
                 skip the stride and wedge on the second riser.
  * rough      — road bumps are walled off in the navigation arena for every
                 robot except the heavy; wheel-legged infantry use stairs and
                 avoid the bumps.
  * separation — teammates within 0.9 m add a repulsion term to the command so
                 shared stations do not turn into robot piles.
  * recovery   — a wedged chassis backs off at an angle, then swings wide; a
                stall draws on the supercap (power 200).

Probe evidence (2026-11-26, arena1_sim rmuc2027): tunnel passage 5.5 -> 0.7 m
official in ~4 s fully folded; full stair flight band -> rim -> deck in ~6 s.

This module is the single home of those mechanics.  Strategies (exported team
policies, opponent wrappers, future trained policies) must NOT re-implement
tunnels or stairs; they call ``TerrainLocomotor.fields``.  When a strategy is
packaged for the engine sandbox, this file is concatenated ahead of the policy.
"""
from __future__ import annotations

import copy
import math

try:                                  # engine sandbox layout
    from sdk import navigate
except ImportError:                   # in-process use
    from rmuc_arena.sdk import navigate

FIELD_H = 15.0
# The six production tunnels, official frame, red template (referee_geometry.yaml).
TUNNELS = (('own_road', (9.32, 3.5), (9.32, 1.0)),
           ('enemy_far', (12.5, 0.56), (15.5, 0.56)),
           ('enemy_near', (12.5, 1.54), (16.5, 1.54)),
           ('enemy_road', (18.68, 11.5), (18.68, 14.0)),
           ('own_near', (11.5, 13.46), (15.5, 13.46)),
           ('own_far', (12.5, 14.44), (15.5, 14.44)))
HIGHLAND = (10.0, 2.6, 8.0, 9.7)      # central deck, official frame
# Stepped deck entrances (band->rim), official frame; mount along `direction`.
STAIR_BANDS = ((9.2, 5.1, 10.2, 9.6, +1),   # red side: climb travelling +x
               (17.8, 5.0, 18.8, 9.5, -1))  # blue side: climb travelling -x
VIA_DONE = 0.6                         # pop a via-point once this close
STAIR_APPROACH_TOL = 0.15
STAIR_LANE_TOL = 0.9
ROAD_STEP_APPROACH_TOL = 0.15
ROAD_STEP_SETTLE_RADIUS = 0.6
ROAD_STEP_STAGING_OFFSET = 0.4
ROAD_STEP_LANE_INSET = 1.2
ROAD_TUNNEL_CLEARANCE_X = 1.02
CLIMB_SPEED = 0.6                      # probe-verified stride speed
DESCENT_SPEED = 0.6                    # tested physical wheel-legged stair descent
HIGH_POINT_STAIRS = {
    # Official referee frame. These are the side stairs shown in the user's image.
    'red_high_point': dict(lane=(2.51, 11.58, 3.13, 12.78),
                           inside_x=2.20, outside_x=3.45, up_direction=-1),
    'blue_high_point': dict(lane=(24.87, 2.22, 25.49, 3.42),
                            inside_x=25.80, outside_x=24.55, up_direction=1),
}
SEPARATE_R = 0.9
BUMPS_BOXES = ((5.2, 0.0, 2.4, 2.1), (20.4, 11.4, 2.4, 2.1))
TERRAIN_TRANSACTIONS = frozenset((
    'tunnel', 'roadstairs', 'stairs', 'stair_exit', 'stair_realign',
    'descend', 'highpoint_stairs', 'movedown'))


def snap_to_mouth(goal):
    """Goals in the tight nooks beside a bore mouth snap onto the mouth."""
    for _, a, b in TUNNELS:
        for mouth in (a, b):
            if math.hypot(goal[0] - mouth[0], goal[1] - mouth[1]) < 1.5:
                return mouth
    return goal


def sanitize_goal(goal):
    """Push a goal out of the walled bumps boxes: a robot told to enter
    the rough grinds the wall for minutes; park it at the kerb instead."""
    x, y = goal
    for bx, by, bw, bh in BUMPS_BOXES:
        if bx - 0.2 <= x <= bx + bw + 0.2 and by - 0.2 <= y <= by + bh + 0.2:
            left = x - (bx - 0.4)
            right = (bx + bw + 0.4) - x
            up = y - (by - 0.4)
            down = (by + bh + 0.4) - y
            best = min((left, (bx - 0.4, y)), (right, (bx + bw + 0.4, y)),
                       (up, (x, by - 0.4)), (down, (x, by + bh + 0.4)))
            return best[1]
    return (x, y)
STUCK_CMD, STUCK_V, STUCK_AFTER_S, UNSTICK_S = 0.3, 0.15, 1.2, 0.8


def to_engine(x, y):
    return (x, FIELD_H - y)


def to_official(x, y):
    return (x, FIELD_H - y)


class TerrainLocomotor:
    """One instance per team; per-robot state keyed by robot id."""

    def __init__(self, arena):
        self.arena = arena
        self._nobumps = {}
        self.mem = {}
        highland = next((t for t in arena.get('terrain', [])
                         if t.get('id') == 'central_highland'), None)
        self._central_highland_polygon = [to_official(x, y)
                                          for x, y in highland.get('polygon', [])] \
            if highland else []
        self._highpoint_polygons = {
            terrain.get('id'): [to_official(x, y) for x, y in terrain.get('polygon', [])]
            for terrain in arena.get('terrain', [])
            if terrain.get('id') in HIGH_POINT_STAIRS and terrain.get('polygon')
        }

    @staticmethod
    def _point_in_polygon(point, polygon):
        x, y = point
        inside = False
        j = len(polygon) - 1
        for i, (xi, yi) in enumerate(polygon):
            xj, yj = polygon[j]
            if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
                inside = not inside
            j = i
        return inside

    def _on_highland_deck(self, point):
        inside = self._point_in_polygon(point, self._central_highland_polygon) \
            if self._central_highland_polygon else \
            HIGHLAND[1] <= point[1] <= HIGHLAND[1] + HIGHLAND[3]
        return inside and HIGHLAND[0] + 0.45 <= point[0] <= HIGHLAND[0] + HIGHLAND[2] - 0.45

    def _stably_on_highland_deck(self, robot, point):
        return self._on_highland_deck(point) and float(robot.get('upright', 0.0) or 0.0) > 0.85 \
            and bool(robot.get('grounded', False)) and not robot.get('tipped', False)

    def _highpoint_location(self, point):
        for name, bounds in HIGH_POINT_STAIRS.items():
            if self._point_in_polygon(point, self._highpoint_polygons.get(name, [])):
                return name, 'deck'
            x0, y0, x1, y1 = bounds['lane']
            if x0 <= point[0] <= x1 and y0 <= point[1] <= y1:
                return name, 'stairs'
        return None, None

    # -- navigation arena: bumps walled off for everyone but the heavy ---------
    # Road on-ramp walls (user-authorised 2026-11-27): the two production-road
    # on-ramps physically lock plain movement (climb-only band, engine probe),
    # but the nav graph never modelled them, so diagonal tunnel approaches
    # wedged against the band for minutes with a valid move command
    # (reproduced: red-4 frozen at (6.5, 4.45) official, seed 11).  Tight
    # corner-rects; verified clear of every v4 route waypoint.
    RAMP_WALLS = (
        dict(x=3.30, y=4.15, w=4.60, h=0.43),    # south road on-ramp (red side)
        dict(x=20.10, y=10.42, w=4.60, h=0.43),  # north road on-ramp (mirror)
    )

    def nav_arena(self, robot):
        if robot.get('role') == 'heavy':
            return self.arena
        rev = str(self.arena.get('layout_revision', '')) + '+nobumps'
        cached = self._nobumps.get(rev)
        if cached is None:
            cached = copy.deepcopy(self.arena)
            cached['layout_revision'] = rev
            # inset the hump cores: the graph adds its own 0.36 m margin, and a
            # full-size box walls off the legal shoulder corridor
            bumps = [
                dict(x=t['x'] + 0.1, y=t['y'] + 0.1,
                     w=max(0.2, t['w'] - 0.2), h=max(0.2, t['h'] - 0.2))
                for t in self.arena.get('terrain', []) if t.get('kind') == 'bumps']
            cached['obstacles'] = list(cached.get('obstacles', [])) + bumps \
                + [dict(r) for r in self.RAMP_WALLS]
            self._nobumps[rev] = cached
        return cached

    # -- terrain leg detection ------------------------------------------------
    @staticmethod
    def _tunnel_leg(pos, goal):
        route = (goal[0] - pos[0], goal[1] - pos[1])
        route_sq = route[0] * route[0] + route[1] * route[1]
        if route_sq <= 1e-18:
            return None

        cross = lambda u, v: u[0] * v[1] - u[1] * v[0]
        for _, a, b in TUNNELS:
            bore = (b[0] - a[0], b[1] - a[1])
            offset = (a[0] - pos[0], a[1] - pos[1])
            bore_sq = bore[0] * bore[0] + bore[1] * bore[1]
            pos_t = ((pos[0] - a[0]) * bore[0] + (pos[1] - a[1]) * bore[1]) / bore_sq
            goal_t = ((goal[0] - a[0]) * bore[0] + (goal[1] - a[1]) * bore[1]) / bore_sq
            denominator = cross(route, bore)
            if abs(denominator) > 1e-9:
                route_t = cross(offset, bore) / denominator
                bore_t = cross(offset, route) / denominator
                intersects = 1e-9 < route_t <= 1.0 + 1e-9 \
                    and 1e-9 < bore_t < 1.0 - 1e-9
                if not intersects and abs(route_t) <= 1e-9:
                    starts_at_mouth = abs(bore_t) <= 1e-9 and goal_t > 1e-9 \
                        or abs(bore_t - 1.0) <= 1e-9 and goal_t < 1.0 - 1e-9
                    intersects = starts_at_mouth
            else:
                # Parallel segments intersect only when collinear and their
                # finite projections onto the bore overlap with positive length.
                collinear = abs(cross(offset, bore)) <= 1e-9
                overlap = min(max(pos_t, goal_t), 1.0) - max(min(pos_t, goal_t), 0.0)
                starts_at_mouth = abs(pos_t) <= 1e-9 and goal_t > 1e-9 \
                    or abs(pos_t - 1.0) <= 1e-9 and goal_t < 1.0 - 1e-9
                starts_outside = pos_t < -1e-9 or pos_t > 1.0 + 1e-9
                intersects = collinear and overlap > 1e-9 and (starts_outside or starts_at_mouth)
            if not intersects:
                continue
            start = a if math.hypot(pos[0] - a[0], pos[1] - a[1]) < \
                math.hypot(pos[0] - b[0], pos[1] - b[1]) else b
            end = b if start == a else a
            return ['tunnel', start, ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2), end]
        return None

    @staticmethod
    def _stair_approach_points(pos, band):
        bx0, _, bx1, _, direction = band
        lo, hi = 7.1, 8.4
        # The blue-side climb drifts toward larger y; begin at the southern edge.
        mid_y = (lo + hi) / 2 if direction > 0 else lo
        lane_y = mid_y
        if direction > 0:
            return [(bx0 - 1.8, lane_y), (bx0 - 0.9, lane_y),
                    (bx1 - 0.25, mid_y)]
        return [(bx1 + 1.8, lane_y), (bx1 + 0.9, lane_y),
                (bx0 - 0.35, mid_y)]

    def _stair_leg(self, pos, goal):
        goal_in, pos_in = self._on_highland_deck(goal), self._on_highland_deck(pos)
        if goal_in != pos_in and goal_in:
            candidates = []
            for band in STAIR_BANDS:
                points = self._stair_approach_points(pos, band)
                distance = math.hypot(pos[0] - points[0][0], pos[1] - points[0][1])
                candidates.append((distance, ['stairs'] + points))
            return min(candidates, key=lambda candidate: candidate[0])[1]
        if goal_in != pos_in and pos_in:
            stair_y = 7.75
            candidates = []
            for bx0, _by0, bx1, _by1, direction in STAIR_BANDS:
                if direction > 0:
                    stage = (bx1 + 0.65, stair_y)
                    landing = (bx0 - 0.45, stair_y)
                else:
                    stage = (bx0 - 0.65, stair_y)
                    landing = (bx1 + 0.45, stair_y)
                route_cost = math.hypot(pos[0] - stage[0], pos[1] - stage[1]) \
                    + math.hypot(goal[0] - landing[0], goal[1] - landing[1])
                candidates.append((route_cost, ['descend', stage, landing]))
            return min(candidates, key=lambda candidate: candidate[0])[1]

        return self._highpoint_stair_leg(pos, goal)

    def _highpoint_stair_leg(self, pos, goal):
        pos_name, pos_part = self._highpoint_location(pos)
        goal_name, goal_part = self._highpoint_location(goal)
        if pos_name is None and goal_name is None:
            return None
        if pos_name == goal_name and pos_part == 'deck' and goal_part in ('deck', 'stairs'):
            return None

        name = pos_name or goal_name
        stair = HIGH_POINT_STAIRS[name]
        lane = stair['lane']
        lane_y = (lane[1] + lane[3]) / 2
        going_up = goal_name == name and goal_part in ('deck', 'stairs') \
            and (pos_name is None or pos_part == 'stairs')
        direction = stair['up_direction'] if going_up else -stair['up_direction']
        target_x = stair['inside_x'] if going_up else stair['outside_x']
        if pos_name == name and pos_part == 'stairs':
            stage_x = max(lane[0], min(lane[2], pos[0]))
        else:
            stage_x = stair['outside_x'] if going_up else stair['inside_x']
        return ['highpoint_stairs', (stage_x, lane_y), (target_x, lane_y),
                direction, going_up]

    def _reachable_stair_leg(self, robot, pos, goal, now, memory):
        if now < memory.get('no_stair_until', 0.0):
            return None
        leg = self._stair_leg(pos, goal)
        if not leg or leg[0] != 'stairs':
            return leg
        staging = leg[1]
        distance = math.hypot(pos[0] - staging[0], pos[1] - staging[1])
        if distance > VIA_DONE:
            arena = self.nav_arena(robot)
            nav = navigate(robot, to_engine(*staging), arena)
            if math.hypot(*nav) <= 0.05:
                nav_goal = navigate(robot, to_engine(*goal), arena)
                if math.hypot(*nav_goal) > 0.05:
                    memory['no_stair_until'] = now + 8.0
                    return None
        return leg

    @staticmethod
    def _road_step_leg(pos, goal):
        """Climb the road edge where the requested route actually crosses it."""
        cases = (
            # Road boundary, whether the road is the lower side, legal x interval.
            (2.09, True, 6.8, 11.8),
            (12.91, False, 16.2, 21.2),
        )
        for boundary_y, road_is_low, x0, x1 in cases:
            dy = goal[1] - pos[1]
            if abs(dy) < 1e-6:
                continue
            pos_on_road = pos[1] < boundary_y if road_is_low else pos[1] > boundary_y
            goal_on_road = goal[1] < boundary_y if road_is_low else goal[1] > boundary_y
            if pos_on_road == goal_on_road:
                continue
            fraction = (boundary_y - pos[1]) / dy
            if not 0.0 <= fraction <= 1.0:
                continue
            crossing_x = pos[0] + (goal[0] - pos[0]) * fraction
            if not x0 <= crossing_x <= x1:
                continue
            lane_x = max(x0 + ROAD_STEP_LANE_INSET,
                         min(x1 - ROAD_STEP_LANE_INSET, crossing_x))
            portal_x = 9.32 if boundary_y < FIELD_H / 2 else 18.68
            if abs(lane_x - portal_x) < ROAD_TUNNEL_CLEARANCE_X:
                west, east = portal_x - ROAD_TUNNEL_CLEARANCE_X, portal_x + ROAD_TUNNEL_CLEARANCE_X
                west_distance, east_distance = abs(lane_x - west), abs(east - lane_x)
                if abs(west_distance - east_distance) < 1e-9:
                    lane_x = west if boundary_y < FIELD_H / 2 else east
                else:
                    lane_x = west if west_distance < east_distance else east
            ground_y = boundary_y + ROAD_STEP_STAGING_OFFSET if road_is_low \
                else boundary_y - ROAD_STEP_STAGING_OFFSET
            road_y = boundary_y - 0.59 if road_is_low else boundary_y + 0.59
            approach_y, exit_y = (ground_y, road_y) if goal_on_road else (road_y, ground_y)
            direction = 1.0 if approach_y > exit_y else -1.0
            return ['roadstairs', (lane_x, approach_y), (lane_x, exit_y), direction, goal_on_road]
        return None

    # -- helpers ----------------------------------------------------------------
    @staticmethod
    def _direct(robot, goal_e, speed):
        dx, dy = goal_e[0] - robot['x'], goal_e[1] - robot['y']
        d = math.hypot(dx, dy) or 1.0
        return [round(dx / d * speed, 3), round(dy / d * speed, 3)]

    @staticmethod
    def _cap(move, cap):
        mag = math.hypot(*move)
        if mag > cap:
            return [move[0] / mag * cap, move[1] / mag * cap]
        return move

    def _separate(self, out, robot, mates_official):
        px, py = to_official(robot['x'], robot['y'])
        rx = ry = 0.0
        for mx, my in mates_official:
            dx, dy = px - mx, py - my
            d = math.hypot(dx, dy)
            if 0.05 < d < SEPARATE_R:
                push = (SEPARATE_R - d) / SEPARATE_R
                rx += dx / d * push
                ry += dy / d * push
        if rx or ry:
            move = out.get('move', [0.0, 0.0])
            factor = 0.8
            out['move'] = [round(move[0] + rx * factor, 3), round(move[1] + ry * factor, 3)]
        # never linger on the road humps themselves: push out of the full box
        for bx, by, bw, bh in BUMPS_BOXES:
            if bx - 0.2 <= px < bx + bw + 0.2 and by - 0.2 <= py < by + bh + 0.2:
                left = px - (bx - 0.4)
                right = (bx + bw + 0.4) - px
                up = py - (by - 0.4)
                down = (by + bh + 0.4) - py
                best = min((left, (-1, 0)), (right, (1, 0)), (up, (0, 1)), (down, (0, -1)))
                move = out.get('move', [0.0, 0.0])
                out['move'] = [round(move[0] + best[1][0] * 0.5, 3),
                               round(move[1] + best[1][1] * 0.5, 3)]
                break

    # -- main entry --------------------------------------------------------------
    def fields(self, robot, goal_official, speed, mates_official=(), now=0.0):
        """Movement fields for one robot toward goal_official (official frame)."""
        rid = robot['id']
        m = self.mem.setdefault(rid, {'leg': None, 'stuck_since': None,
                                      'tries': 0, 'detour_until': 0.0,
                                      'detour': (0.0, 0.0),
                                      'watch_pos': None, 'watch_t': 0.0})
        pos = to_official(robot['x'], robot['y'])
        foldable = bool(robot.get('transform_allowed'))
        climber = float(robot.get('step_climb_m', 0) or 0) > 0
        out = {}

        active = m.get('leg')
        if isinstance(active, (list, tuple)) and active:
            kind = active[0]
            leaving_highland = self._on_highland_deck(pos) \
                and not self._on_highland_deck(goal_official)
            if kind == 'roadstairs' and m.get('roadstairs_phase') != 'climb' \
                    and (leaving_highland or self._road_step_leg(pos, goal_official) is None):
                m['leg'] = None
                m.pop('roadstairs_phase', None)
            elif kind in ('stairs', 'stair_realign') \
                    and self._stably_on_highland_deck(robot, pos):
                m['leg'] = None
                m['no_stair_until'] = now + 8.0 if self._on_highland_deck(goal_official) else now

        # watchdog: any class of freeze (not just low-velocity wedges) trips a
        # leg reset plus a wide swing, so no robot ever parks for minutes again
        if m.get('watch_pos') is not None:
            step_d = math.hypot(pos[0] - m['watch_pos'][0], pos[1] - m['watch_pos'][1])
            m['watch_path'] = m.get('watch_path', 0.0) + step_d
        if m['watch_pos'] is None or now - m['watch_t'] > 12.0:
            # grinding in place oscillates >0.4 m: judge by TRAVELLED PATH,
            # which stays tiny whether the robot wedges still or shivers
            if m['watch_pos'] is not None and now - m['watch_t'] > 12.0 \
                    and m.get('watch_path', 9.9) < 1.2:
                active = m.get('leg')
                kind = active[0] if isinstance(active, (list, tuple)) and active else None
                if kind not in TERRAIN_TRANSACTIONS:
                    m['leg'] = None
                    m.pop('roadstairs_phase', None)
                    m['stuck_since'] = None
                    m['tries'] = 0
                    gd0 = (goal_official[0] - pos[0], goal_official[1] - pos[1])
                    d0 = math.hypot(*gd0) or 1.0
                    m['detour'] = (-gd0[1] / d0 * 1.5, gd0[0] / d0 * 1.5)
                    m['detour_until'] = now + 2.5
            m['watch_pos'] = pos
            m['watch_t'] = now
            m['watch_path'] = 0.0

        if m['leg'] is None:
            leg = None
            if foldable:
                leg = self._tunnel_leg(pos, goal_official)
            if leg is None and climber:
                leg = self._reachable_stair_leg(robot, pos, goal_official, now, m)
            if leg is None and climber:
                leg = self._road_step_leg(pos, goal_official)
            m['leg'] = leg
            if leg is not None and leg[0] == 'tunnel':
                m.pop('tunnel_exit_committed', None)

        if m['leg'] is not None and m['leg'][0] == 'roadstairs':
            _, approach, exit_, direction, climb = m['leg']
            phase = m.setdefault('roadstairs_phase', 'approach')
            axis = math.pi / 2 if direction > 0 else -math.pi / 2
            heading_error = abs((axis - robot.get('heading', axis) + math.pi) % (2 * math.pi) - math.pi)
            upright = float(robot.get('upright', 0.0) or 0.0)
            grounded = bool(robot.get('grounded', False))
            speed_now = math.hypot(robot.get('vx', 0.0), robot.get('vy', 0.0))
            approach_distance = math.hypot(pos[0] - approach[0], pos[1] - approach[1])
            exit_distance = math.hypot(pos[0] - exit_[0], pos[1] - exit_[1])
            boundary = min((2.09, 12.91), key=lambda y: abs(y - (approach[1] + exit_[1]) / 2))
            road_side = pos[1] < boundary if boundary < FIELD_H / 2 else pos[1] > boundary
            target_side = road_side if m['leg'][4] else not road_side
            passed_exit = target_side and exit_distance <= ROAD_STEP_SETTLE_RADIUS
            if (exit_distance <= ROAD_STEP_APPROACH_TOL or passed_exit) \
                    and upright > 0.85 and grounded and not robot.get('tipped', False):
                m['leg'] = None
                m.pop('roadstairs_phase', None)
                out = {'move': [0.0, 0.0], 'brake': True}
            else:
                if phase != 'climb' and approach_distance > ROAD_STEP_APPROACH_TOL:
                    approach_e = to_engine(*approach)
                    nav = navigate(robot, approach_e, self.nav_arena(robot))
                    mag = math.hypot(*nav)
                    if mag > 0.05:
                        out['move'] = [nav[0] / mag * speed, nav[1] / mag * speed]
                    else:
                        out['move'] = self._direct(robot, approach_e, speed)
                    if approach_distance < 0.45:
                        out['heading'] = axis
                    self._separate(out, robot, mates_official)
                    return out
                if phase != 'climb' and (heading_error > 0.15 or upright <= 0.85
                                         or not grounded or speed_now > 0.2):
                    out = {'move': [0.0, 0.0], 'heading': axis, 'brake': True}
                    return out
                m['roadstairs_phase'] = 'climb'
                out = {'move': [0.0, direction * CLIMB_SPEED], 'heading': axis, 'power': 200}
                if climb:
                    out['climb'] = 1.0
            return out

        if m['leg'] is not None and m['leg'][0] == 'descend':
            stage, landing = m['leg'][1], m['leg'][2]
            direction = 1 if landing[0] > stage[0] else -1
            axis = 0.0 if direction > 0 else math.pi
            stage_e = to_engine(*stage)
            stage_distance = math.hypot(pos[0] - stage[0], pos[1] - stage[1])
            heading_error = abs((axis - robot.get('heading', axis) + math.pi)
                                % (2 * math.pi) - math.pi)
            upright = float(robot.get('upright', 0.0) or 0.0)
            grounded = bool(robot.get('grounded', False))
            speed_now = math.hypot(robot.get('vx', 0.0), robot.get('vy', 0.0))
            phase = m.setdefault('descend_phase', 'approach')
            passed = (pos[0] - landing[0]) * direction >= 0.0
            if passed and upright > 0.85 and grounded and not robot.get('tipped', False):
                m['leg'] = None
                m.pop('descend_phase', None)
                m['no_stair_until'] = now + 8.0 if self._on_highland_deck(goal_official) else now
                out = {'move': [0.0, 0.0], 'brake': True}
            elif phase == 'approach' and stage_distance > STAIR_APPROACH_TOL:
                nav = navigate(robot, stage_e, self.nav_arena(robot))
                mag = math.hypot(*nav)
                if mag > 0.05:
                    out['move'] = [nav[0] / mag * min(speed, 1.0),
                                   nav[1] / mag * min(speed, 1.0)]
                else:
                    out['move'] = self._direct(robot, stage_e, min(speed, 0.6))
                if climber:
                    out['heading'] = math.atan2(out['move'][1], out['move'][0])
            elif phase == 'approach' and (heading_error > 0.15 or upright <= 0.85
                                          or not grounded or robot.get('tipped', False)
                                          or speed_now > 0.2):
                out = {'move': [0.0, 0.0], 'heading': axis, 'brake': True}
            else:
                m['descend_phase'] = 'crossing'
                out = {'move': [direction * DESCENT_SPEED, 0.0],
                       'heading': axis, 'power': 200, 'climb': 1.0}
            self._separate(out, robot, mates_official)
            return out

        if m['leg'] is not None and m['leg'][0] == 'highpoint_stairs':
            _, stage, exit_, direction, going_up = m['leg']
            axis = 0.0 if direction > 0 else math.pi
            stage_distance = math.hypot(pos[0] - stage[0], pos[1] - stage[1])
            exit_distance = math.hypot(pos[0] - exit_[0], pos[1] - exit_[1])
            heading_error = abs((axis - robot.get('heading', axis) + math.pi)
                                % (2 * math.pi) - math.pi)
            upright = float(robot.get('upright', 0.0) or 0.0)
            grounded = bool(robot.get('grounded', False))
            speed_now = math.hypot(robot.get('vx', 0.0), robot.get('vy', 0.0))
            phase = m.setdefault('highpoint_phase', 'approach')
            passed = (pos[0] - exit_[0]) * direction >= 0.0
            if passed and upright > 0.85 and grounded and not robot.get('tipped', False):
                m['leg'] = None
                m.pop('highpoint_phase', None)
                m['no_stair_until'] = now + 8.0 if going_up else now
                out = {'move': [0.0, 0.0], 'brake': True}
            elif phase == 'approach' and stage_distance > STAIR_APPROACH_TOL:
                nav = navigate(robot, to_engine(*stage), self.nav_arena(robot))
                mag = math.hypot(*nav)
                if mag > 0.05:
                    out['move'] = [nav[0] / mag * min(speed, 1.0),
                                   nav[1] / mag * min(speed, 1.0)]
                else:
                    out['move'] = self._direct(robot, to_engine(*stage), min(speed, 0.6))
                if stage_distance < 1.5:
                    out['heading'] = axis
            elif phase == 'approach' and (heading_error > 0.15 or upright <= 0.85
                                          or not grounded or robot.get('tipped', False)
                                          or speed_now > 0.2):
                out = {'move': [0.0, 0.0], 'heading': axis, 'brake': True}
            else:
                m['highpoint_phase'] = 'crossing'
                cross_speed = CLIMB_SPEED if going_up else DESCENT_SPEED
                out = {'move': [direction * cross_speed, 0.0],
                       'heading': axis, 'power': 200}
                if going_up:
                    out['climb'] = 1.0
            self._separate(out, robot, mates_official)
            return out

        if m['leg'] is not None and m['leg'][0] == 'stair_realign':
            _, direction, safe_x, target_x, target_y = m['leg']
            axis = 0.0 if direction > 0 else math.pi
            heading_error = abs((axis - robot.get('heading', axis) + math.pi)
                                % (2 * math.pi) - math.pi)
            upright = float(robot.get('upright', 0.0) or 0.0)
            grounded = bool(robot.get('grounded', False))
            speed_now = math.hypot(robot.get('vx', 0.0), robot.get('vy', 0.0))
            passed_top = (pos[0] - target_x) * direction >= 0.0
            if passed_top and upright > 0.85 and grounded and not robot.get('tipped', False):
                exit_x = 10.45 if direction > 0 else 17.55
                m['leg'] = ['stair_exit', direction, exit_x, now + 0.5]
                out = {'move': [0.0, 0.0], 'heading': axis, 'brake': True}
            elif upright <= 0.85 or not grounded or robot.get('tipped', False):
                out = {'move': [0.0, 0.0], 'heading': axis, 'brake': True}
            elif heading_error > 0.20 or speed_now > 0.2:
                out = {'move': [0.0, 0.0], 'heading': axis, 'brake': True}
            elif (pos[0] - safe_x) * direction > 0.12:
                out = {'move': [-direction * 0.4, 0.0], 'heading': axis, 'power': 200}
            else:
                m['leg'] = ['stairs', (target_x, target_y)]
                out = {'move': [0.0, 0.0], 'brake': True}
            self._separate(out, robot, mates_official)
            return out

        if m['leg'] is not None and m['leg'][0] == 'stair_exit':
            _, direction, target_x, settle_until = m['leg']
            axis = 0.0 if direction > 0 else math.pi
            upright = float(robot.get('upright', 0.0) or 0.0)
            grounded = bool(robot.get('grounded', False))
            passed = (pos[0] - target_x) * direction >= 0.0
            if passed and upright > 0.85 and grounded and not robot.get('tipped', False):
                m['leg'] = None
                m['no_stair_until'] = now + 8.0 if self._on_highland_deck(goal_official) else now
                out = {'move': [0.0, 0.0], 'brake': True}
            elif now < settle_until or upright <= 0.85 or not grounded or robot.get('tipped', False):
                out = {'move': [0.0, 0.0], 'heading': axis, 'brake': True}
            else:
                out = {'move': [direction * CLIMB_SPEED, 0.0], 'heading': axis,
                       'climb': 1.0, 'power': 200}
            self._separate(out, robot, mates_official)
            return out

        if m['leg'] is not None and m['leg'][0] == 'movedown':
            vias = m['leg'][1:]
            bottom = vias[-1]
            while len(vias) > 1 and math.hypot(pos[0] - vias[0][0],
                                               pos[1] - vias[0][1]) < VIA_DONE:
                vias.pop(0)
            m['leg'] = ['movedown'] + vias
            bottom = vias[-1]
            target = vias[0] if len(vias) > 1 else bottom
            if math.hypot(pos[0] - bottom[0], pos[1] - bottom[1]) < VIA_DONE:
                m['leg'] = None
                m['no_stair_until'] = now + 8.0        # landed: no re-detection
                out = {'move': [0.0, 0.0], 'brake': True}
            else:
                tgt_e = to_engine(*target)
                nav = navigate(robot, tgt_e, self.nav_arena(robot))
                mag = math.hypot(*nav)
                if mag > 0.05:
                    out['move'] = [nav[0] / mag * speed, nav[1] / mag * speed]
                else:
                    out['move'] = self._direct(robot, tgt_e, speed)
            self._separate(out, robot, mates_official)
            return out

        if m['leg'] is not None:
            kind = m['leg'][0]
            if kind == 'tunnel':
                _, entry, centre, exit_ = m['leg']
                d_entry = math.hypot(pos[0] - entry[0], pos[1] - entry[1])
                if math.hypot(pos[0] - exit_[0], pos[1] - exit_[1]) < VIA_DONE:
                    m['leg'] = None
                    m.pop('tunnel_exit_committed', None)
                    out = {'move': [0.0, 0.0], 'transform': False}  # far side: unfold
                elif d_entry > 5.0:
                    # approach: aim at a standoff 2.2 m short of the mouth ON the
                    # bore axis (user direction: come at the align point straight,
                    # never diagonally), folding on the way
                    ex, ey = to_engine(*entry)
                    cx, cy = to_engine(*centre)
                    ax, ay = cx - ex, cy - ey
                    L = math.hypot(ax, ay) or 1.0
                    standoff_e = (ex - ax / L * 2.2, ey - ay / L * 2.2)
                    entry_e = standoff_e
                    nav = navigate(robot, entry_e, self.nav_arena(robot))
                    mag = math.hypot(*nav)
                    if mag <= 0.05 and foldable:
                        # the unfolded graph cannot reach the mouth (lobes/roofs
                        # wall it off): retry folded — the bore is the only way
                        folded = dict(robot)
                        folded['transform_progress'] = 1.0
                        nav = navigate(folded, entry_e, self.nav_arena(robot))
                        mag = math.hypot(*nav)
                        if mag > 0.05:
                            out['transform'] = True
                    if mag > 0.05:
                        out['move'] = [nav[0] / mag * speed, nav[1] / mag * speed]
                    else:
                        out['move'] = self._direct(robot, entry_e, speed)
                    if d_entry < 4.0:
                        out['transform'] = True
                else:
                    # Alignment-first entry (game7-measured-best variant): reach
                    # the mouth, pivot onto the bore axis when badly misaligned,
                    # drive straight through otherwise; fold the whole transit.
                    bore_e = to_engine(*centre)
                    axis = math.atan2(bore_e[1] - to_engine(*entry)[1],
                                      bore_e[0] - to_engine(*entry)[0])
                    heading = robot.get('heading', 0.0)
                    def _wrap(a):
                        return (a + math.pi) % (2 * math.pi) - math.pi
                    aligned = abs(_wrap(axis - heading)) < 0.15
                    if not aligned and d_entry > 0.45:
                        entry_e = to_engine(*entry)
                        out['transform'] = True          # fold before the mouth
                        out['move'] = self._direct(robot, entry_e, max(speed, 0.8))
                        out['heading'] = axis
                    elif not aligned:
                        out = {'move': [0.0, 0.0], 'transform': True,
                               'heading': axis}          # pivot on the align point
                    else:
                        if math.hypot(pos[0] - centre[0], pos[1] - centre[1]) < VIA_DONE:
                            m['tunnel_exit_committed'] = True
                        tgt = exit_ if m.get('tunnel_exit_committed') else centre
                        out['transform'] = True          # folded for the WHOLE bore
                        goal_e = to_engine(*tgt)
                        out['move'] = self._direct(robot, goal_e, max(speed, 1.0))
                        out['heading'] = axis
            else:                                        # stairs
                chain = m['leg'][1:]
                if len(chain) == 1 and not self._on_highland_deck(pos) \
                        and float(robot.get('z', 0.0) or 0.0) < 0.30 \
                        and abs(pos[1] - chain[0][1]) > STAIR_LANE_TOL:
                    target_x, target_y = chain[0]
                    def endpoint_x(band):
                        bx0, _, bx1, _, direction = band
                        return bx1 - 0.25 if direction > 0 else bx0 - 0.35
                    band = min(STAIR_BANDS,
                               key=lambda item: abs(endpoint_x(item) - target_x))
                    if abs(endpoint_x(band) - target_x) <= STAIR_APPROACH_TOL:
                        points = self._stair_approach_points(pos, band)
                        m['leg'] = ['stairs'] + points
                        return self.fields(robot, goal_official, speed,
                                           mates_official, now)
                while len(chain) > 1:
                    if math.hypot(pos[0] - chain[0][0], pos[1] - chain[0][1]) <= STAIR_APPROACH_TOL:
                        chain.pop(0)
                        continue
                    direction = 1 if chain[-1][0] > chain[0][0] else -1
                    passed_stage = (pos[0] - chain[0][0]) * direction >= -STAIR_APPROACH_TOL
                    on_lane = abs(pos[1] - chain[0][1]) <= STAIR_LANE_TOL
                    if passed_stage and on_lane:
                        chain.pop(0)
                        continue
                    break
                m['leg'] = ['stairs'] + chain
                if len(chain) > 1:
                    direction = 1 if chain[-1][0] > chain[0][0] else -1
                    axis = 0.0 if direction > 0 else math.pi
                    approach_distance = math.hypot(pos[0] - chain[0][0], pos[1] - chain[0][1])
                    step_approach = len(chain) == 2
                    heading_error = abs((axis - robot.get('heading', axis) + math.pi)
                                        % (2 * math.pi) - math.pi)
                    upright = float(robot.get('upright', 0.0) or 0.0)
                    grounded = bool(robot.get('grounded', False))
                    speed_now = math.hypot(robot.get('vx', 0.0), robot.get('vy', 0.0))
                    if approach_distance > STAIR_APPROACH_TOL:
                        top = chain[0]
                        top_e = to_engine(*top)
                        prealigning = step_approach and approach_distance < 1.5
                        if prealigning and (heading_error > 0.20 or upright <= 0.85
                                            or not grounded or speed_now > 0.2):
                            out = {'move': [0.0, 0.0], 'heading': axis, 'brake': True}
                        elif step_approach:
                            out = {'move': [direction * min(speed, CLIMB_SPEED), 0.0],
                                   'heading': axis}
                        elif climber and approach_distance < 1.8:
                            out['move'] = self._direct(robot, top_e, speed)
                            out['heading'] = math.atan2(out['move'][1], out['move'][0])
                        else:
                            nav = navigate(robot, top_e, self.nav_arena(robot))
                            mag = math.hypot(*nav)
                            if mag > 0.05:
                                out['move'] = [nav[0] / mag * speed,
                                               nav[1] / mag * speed]
                            else:
                                out['move'] = self._direct(robot, top_e, speed)
                            if climber:
                                out['heading'] = math.atan2(out['move'][1], out['move'][0])
                        if prealigning:
                            out['heading'] = axis
                        self._separate(out, robot, mates_official)
                        return out
                top_x, top_y = chain[0]
                for bx0, by0, bx1, by1, direction in STAIR_BANDS:
                    if bx0 - 1.6 <= pos[0] <= bx1 + 1.6:
                        # ON the flight: press PURELY along its axis.  A
                        # wheel-legged chassis cannot strafe; aiming at a distant
                        # diagonal goal makes the stride walk it off the rim.
                        done = (pos[0] > top_x) if direction > 0 else (pos[0] < top_x)
                        axis = 0.0 if direction > 0 else math.pi
                        heading_error = abs((axis - robot.get('heading', axis) + math.pi)
                                            % (2 * math.pi) - math.pi)
                        upright = float(robot.get('upright', 0.0) or 0.0)
                        grounded = bool(robot.get('grounded', False))
                        speed_now = math.hypot(robot.get('vx', 0.0), robot.get('vy', 0.0))
                        safe_pivot_x = bx0 - 0.45 if direction > 0 else bx1 + 0.45
                        before_top = (pos[0] - top_x) * direction < -0.25
                        if done:
                            if upright > 0.85 and grounded and not robot.get('tipped', False):
                                exit_x = 10.45 if direction > 0 else 17.55
                                m['leg'] = ['stair_exit', direction, exit_x, now + 0.5]
                                out = {'move': [0.0, 0.0], 'heading': axis, 'brake': True}
                            else:
                                out = {'move': [0.0, 0.0], 'heading': axis, 'brake': True}
                        elif grounded and upright > 0.85 and not robot.get('tipped', False) \
                                and float(robot.get('z', 0.0) or 0.0) >= 0.30 \
                                and before_top and heading_error > 0.20:
                            out = {'move': [0.0, 0.0], 'heading': axis, 'brake': True}
                        elif grounded and upright > 0.85 and not robot.get('tipped', False) \
                                and heading_error > 0.20 \
                                and (pos[0] - safe_pivot_x) * direction > 0.12:
                            m['leg'] = ['stair_realign', direction, safe_pivot_x,
                                        top_x, top_y]
                            out = {'move': [0.0, 0.0], 'heading': axis, 'brake': True}
                            self._separate(out, robot, mates_official)
                            return out
                        elif heading_error > 0.20 or upright <= 0.85 or not grounded or speed_now > 0.2:
                            out = {'move': [0.0, 0.0], 'heading': axis, 'brake': True}
                        else:
                            out['move'] = [direction * CLIMB_SPEED, 0.0]
                            out['heading'] = axis
                            out['climb'] = 1.0
                            out['power'] = 200
                        return out
                # not aligned with a flight any more: drop the leg, re-plan
                m['leg'] = None
            self._separate(out, robot, mates_official)
            return out

        # ordinary leg: navigator (bumps walled unless heavy)
        if foldable:
            goal_official = snap_to_mouth(goal_official)
        goal_official = sanitize_goal(goal_official)
        goal_e = to_engine(*goal_official)
        err = math.hypot(goal_e[0] - robot['x'], goal_e[1] - robot['y'])
        if err <= VIA_DONE:
            if err <= 0.05:
                out = {'move': [0.0, 0.0], 'brake': True}
            elif now < m['detour_until']:
                out['move'] = list(m['detour'])
            else:
                out['move'] = self._direct(robot, goal_e, min(speed, max(0.15, err)))
            self._separate(out, robot, mates_official)
            return out
        nav = navigate(robot, goal_e, self.nav_arena(robot))
        mag = math.hypot(*nav)
        if mag <= 0.05:
            # near a wall the short intent never crosses it: extend the goal
            # along its own direction and re-detect a terrain leg
            pos = to_official(robot['x'], robot['y'])
            dx, dy = goal_official[0] - pos[0], goal_official[1] - pos[1]
            d = math.hypot(dx, dy) or 1.0
            far = (pos[0] + dx / d * (d + 2.5), pos[1] + dy / d * (d + 2.5))
            retry = self._tunnel_leg(pos, far) if foldable else None
            if retry is None and climber:
                retry = self._reachable_stair_leg(robot, pos, far, now, m)
            if retry is not None:
                m['leg'] = retry
                return self.fields(robot, goal_official, speed,
                                   mates_official, now)
            # graph-blind spot (e.g. a nook beside a bore mouth): creep at the
            # sanitized goal — the wedge recovery below handles any pinning
            v = min(speed, 0.5 + 0.15 * math.hypot(
                goal_official[0] - pos[0], goal_official[1] - pos[1]))
            d = math.hypot(goal_e[0] - robot['x'], goal_e[1] - robot['y']) or 1.0
            move = [(goal_e[0] - robot['x']) / d * v,
                    (goal_e[1] - robot['y']) / d * v]
        else:
            move = [nav[0] / mag * speed, nav[1] / mag * speed]
        out['move'] = move

        # stall -> supercap; wedge -> angled escape -> wide detour
        v_now = math.hypot(robot.get('vx', 0.0), robot.get('vy', 0.0))
        commanded = math.hypot(*move)
        if commanded > 0.2 and v_now < 0.3:
            out['power'] = 200
        if now < m['detour_until']:
            out['move'] = [round(m['detour'][0], 3), round(m['detour'][1], 3)]
        elif commanded > STUCK_CMD and v_now < STUCK_V:
            if m['stuck_since'] is None:
                m['stuck_since'] = now
            elif now - m['stuck_since'] >= STUCK_AFTER_S:
                m['tries'] = m.get('tries', 0) + 1
                if m['tries'] >= 3:
                    gd = ((goal_e[0] - robot['x']) / (err or 1.0),
                          (goal_e[1] - robot['y']) / (err or 1.0))
                    side = 1.0 if m['tries'] % 2 else -1.0
                    m['detour'] = (-gd[1] * side * 1.5, gd[0] * side * 1.5)
                    m['detour_until'] = now + 3.0
                    m['tries'] = 0
                else:
                    ang = math.atan2(goal_e[1] - robot['y'],
                                     goal_e[0] - robot['x']) + math.pi \
                        + (0.9 if m['tries'] % 2 else -0.9)
                    out['move'] = [round(math.cos(ang) * 0.7, 3),
                                   round(math.sin(ang) * 0.7, 3)]
                m['stuck_since'] = None
        else:
            m['stuck_since'] = None
            if v_now > 0.4:
                m['tries'] = 0
        self._separate(out, robot, mates_official)
        return out

    # -- policy-agnostic takeover: wrap ANY strategy's commanded motion -------
    def override(self, robot, intent_official, now=0.0):
        """If the straight line from the robot to its commanded intent crosses a
        tunnel bore or a stair flight, take over the motion fields for that leg
        (fold / climb as needed).  Returns None to leave the policy in control."""
        pos = to_official(robot['x'], robot['y'])
        leg = None
        if robot.get('transform_allowed'):
            leg = self._tunnel_leg(pos, intent_official)
        if leg is None and float(robot.get('step_climb_m', 0) or 0) > 0:
            leg = self._stair_leg(pos, intent_official)
        if leg is None:
            return None
        m = self.mem.setdefault(robot['id'], {'leg': None, 'stuck_since': None,
                                              'tries': 0, 'detour_until': 0.0,
                                              'detour': (0.0, 0.0)})
        m['leg'] = leg
        return self.fields(robot, intent_official, 1.5, (), now)
