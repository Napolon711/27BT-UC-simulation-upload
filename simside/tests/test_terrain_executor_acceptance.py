import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from simulation_paths import ARENA_ROOT, INFANTRY_ROOT, SIMSIDE_ROOT

sys.path.insert(0, str(SIMSIDE_ROOT / "tools" / "strategy_validation"))
sys.path.insert(0, str(INFANTRY_ROOT / "tools"))
sys.path.insert(0, str(ARENA_ROOT))

from rmuc_arena.env import ArenaEnv
from run_tdt_match import build as build_tdt_actions
from run_exported_2027_match import build_actions
from terrain_executor import TerrainLocomotor


class TerrainExecutorAcceptanceTest(unittest.TestCase):
    def make_env(self, x, engine_y, heading, model=2731, duration=30, side="red"):
        lineup = [{"slot": 3, "model": model}]
        env = ArenaEnv(
            season="2027",
            duration=duration,
            lineups={"red": lineup, "blue": [dict(lineup[0])]},
        )
        env.reset(
            seed=7,
            scenario={"robots": {f"{side}-3": {"x": x, "y": engine_y,
                                                   "heading": heading}}},
        )
        return env

    def test_central_highland_descent_is_physical_and_settles_on_ground(self):
        env = self.make_env(13.0, 7.6, math.pi, duration=45)
        try:
            loco = TerrainLocomotor(env.match.arena)
            goal = (7.0, 7.4)
            stable = 0
            saw_descent = False
            for _ in range(700):
                now = float(env.match.time)
                robot = next(r for r in env.match.robots if r["id"] == "red-3")
                action = loco.fields(robot, goal, 1.0, (), now)
                saw_descent |= bool(loco.mem["red-3"].get("leg")
                                    and loco.mem["red-3"]["leg"][0] == "descend")
                self.assertNotIn("teleport", loco.mem["red-3"])
                env.step({"red": {"3": action}, "blue": {}})
                robot = next(r for r in env.match.robots if r["id"] == "red-3")
                pos = (robot["x"], 15.0 - robot["y"])
                on_deck = loco._on_highland_deck(pos)
                settled = robot.get("upright", 0.0) > 0.85 and robot.get("grounded") \
                    and not robot.get("tipped") and robot.get("z", 1.0) < 0.35
                stable = stable + 1 if settled and not on_deck else 0
                if stable >= 20:
                    break
            self.assertTrue(saw_descent)
            self.assertGreaterEqual(stable, 20, "did not physically reach and settle below the deck")
        finally:
            env.close()

    def test_high_point_side_stairs_work_up_and_down_on_both_sides(self):
        cases = (
            ("red", 3.55, 2.82, math.pi, 2.20, 12.18, True),
            ("red", 2.35, 2.90, 0.0, 3.60, 12.10, False),
            ("blue", 24.60, 12.18, 0.0, 25.80, 2.82, True),
            ("blue", 25.65, 12.18, math.pi, 24.55, 2.82, False),
        )
        for side, sx, sy, heading, gx, gy, going_up in cases:
            with self.subTest(side=side, going_up=going_up):
                env = self.make_env(sx, sy, heading, duration=45, side=side)
                try:
                    loco = TerrainLocomotor(env.match.arena)
                    rid = f"{side}-3"
                    goal = (gx, gy)
                    stable = 0
                    climbs = 0
                    saw_stair_leg = False
                    for _ in range(700):
                        now = float(env.match.time)
                        robot = next(r for r in env.match.robots if r["id"] == rid)
                        action = loco.fields(robot, goal, 0.6, (), now)
                        mem = loco.mem[rid]
                        saw_stair_leg |= bool(mem.get("leg")
                                              and mem["leg"][0] == "highpoint_stairs")
                        self.assertNotIn("teleport", mem)
                        transition = env.step({side: {"3": action},
                                               ("blue" if side == "red" else "red"): {}})
                        climbs += sum(e.get("type") == "step_climb"
                                      and e.get("robot") == rid
                                      for e in transition["info"].get("events", []))
                        robot = next(r for r in env.match.robots if r["id"] == rid)
                        pos = (robot["x"], 15.0 - robot["y"])
                        stable_pose = robot.get("upright", 0.0) > 0.85 \
                            and robot.get("grounded") and not robot.get("tipped")
                        in_lane = loco._highpoint_location(pos)[1] == "stairs"
                        if going_up:
                            passed = pos[0] < gx + 0.1 if side == "red" else pos[0] > gx - 0.1
                        else:
                            passed = pos[0] > gx - 0.1 if side == "red" else pos[0] < gx + 0.1
                        stable = stable + 1 if stable_pose and passed and not in_lane else 0
                        if stable >= 20:
                            break
                    self.assertTrue(saw_stair_leg, "high-point side stair was not selected")
                    if going_up:
                        self.assertGreaterEqual(climbs, 3, f"only {climbs} side-step rises")
                    self.assertGreaterEqual(stable, 20,
                                            "did not settle beyond the high-point side stairs")
                finally:
                    env.close()

    def test_policy_dwell_keeps_an_active_terrain_leg_running(self):
        seen = []
        loco = SimpleNamespace(
            mem={"red-3": {"leg": ["roadstairs"], "last_goal": (8.0, 1.5)}},
            fields=lambda robot, goal, speed, mates, now: seen.append(goal) or
                {"move": [0.0, 0.6], "climb": 1.0},
        )
        robot = {"id": "red-3", "x": 8.0, "y": 13.6}

        actions = build_actions({"3": {"goal": None}}, "red", loco,
                                {"red-3": robot}, {"3": 1.6}, 10.0)

        self.assertEqual(seen, [(8.0, 1.5)])
        self.assertEqual(actions["3"]["climb"], 1.0)

    def test_tdt_match_driver_keeps_an_active_tunnel_leg_during_policy_dwell(self):
        calls = []
        robot = {"id": "red-4", "x": 9.32, "y": 12.5}
        goal = (9.32, 1.0)
        loco = SimpleNamespace(
            mem={"red-4": {"leg": ["tunnel", (9.32, 3.5), (9.32, 2.25),
                                     (9.32, 1.0)], "last_goal": goal}},
            fields=lambda current, target, speed, mates, now: calls.append(
                (current["id"], target, speed, now)
            ) or {"move": [0.0, 1.2], "transform": True},
        )

        actions = build_tdt_actions({"4": {"goal": None}}, "red", loco,
                                    {"red-4": robot}, {"4": 1.2}, 20.0)

        self.assertEqual(calls, [("red-4", goal, 1.2, 20.0)])
        self.assertTrue(actions["4"]["transform"])

    def test_wheel_leg_navigation_keeps_road_bumps_walled_off(self):
        env = self.make_env(3.54, 0.7, 0.0)
        try:
            robot = next(r for r in env.match.robots if r["id"] == "red-3")
            robot = dict(robot, x=3.54, y=14.3)
            loco = TerrainLocomotor(env.match.arena)
            arena = loco.nav_arena(robot)
            bump_wall = any(abs(w.get("x", 0.0) - 5.31) < 1e-6
                            and abs(w.get("y", 0.0) - 13.01) < 1e-6
                            for w in arena["obstacles"])

            self.assertTrue(bump_wall)
        finally:
            env.close()

    def test_road_step_lanes_are_inset_from_the_bump_and_guard_ends(self):
        leg = TerrainLocomotor._road_step_leg((4.57, 5.19), (9.13, 1.24))

        self.assertEqual(leg[0], "roadstairs")
        self.assertGreaterEqual(leg[1][0], 8.0)

    @staticmethod
    def point_in_polygon(point, polygon):
        x, y = point
        inside = False
        j = len(polygon) - 1
        for i, (xi, yi) in enumerate(polygon):
            xj, yj = polygon[j]
            if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
                inside = not inside
            j = i
        return inside

    def stable_highland_pose(self, env, robot):
        terrain = next(t for t in env.match.arena["terrain"]
                       if t.get("id") == "central_highland")
        polygon = [(x, 15.0 - y) for x, y in terrain["polygon"]]
        official = (robot["x"], 15.0 - robot["y"])
        return (10.45 <= official[0] <= 17.55
                and self.point_in_polygon(official, polygon)
                and robot.get("upright", 0.0) > 0.85
                and robot.get("grounded") and not robot.get("tipped"))

    def test_highland_climb_waits_for_upright_heading_alignment(self):
        env = self.make_env(7.4, 8.2, math.pi / 2)
        try:
            robot = next(r for r in env.match.robots if r["id"] == "red-3")
            loco = TerrainLocomotor(env.match.arena)
            goal = (13.0, 7.4)
            loco.fields(robot, goal, 0.6, (), 0.0)
            loco.mem["red-3"]["leg"] = ["stairs", (10.0, 7.4)]

            action = loco.fields(robot, goal, 0.6, (), 0.1)
            self.assertNotIn("climb", action)
            self.assertAlmostEqual(action.get("heading", 0.0), 0.0, places=6)

            aligned = dict(robot, x=9.0, y=7.6, heading=0.0,
                           upright=1.0, grounded=True, vx=0.0, vy=0.0)
            loco.mem["red-3"]["leg"] = ["stairs", (10.0, 7.4)]
            action = loco.fields(aligned, goal, 0.6, (), 0.2)
            self.assertEqual(action.get("climb"), 1.0)
        finally:
            env.close()

    def test_last_highland_approach_uses_climb_speed_after_overshooting_staging_point(self):
        env = self.make_env(9.36, 8.63, 0.0)
        try:
            robot = next(r for r in env.match.robots if r["id"] == "red-3")
            loco = TerrainLocomotor(env.match.arena)
            loco.fields(robot, (16.51, 6.98), 1.35, (), 0.0)
            loco.mem["red-3"]["leg"] = ["stairs", (8.3, 6.8), (9.95, 6.98)]

            action = loco.fields(robot, (16.51, 6.98), 1.35, (), 0.1)

            self.assertAlmostEqual(action["move"][0], 0.6, places=6)
            self.assertAlmostEqual(action["move"][1], 0.0, places=6)
            self.assertAlmostEqual(action["heading"], 0.0, places=6)
        finally:
            env.close()

    def test_last_highland_stage_advances_after_the_robot_passes_it_in_lane(self):
        env = self.make_env(9.25, 8.95, 0.0)
        try:
            robot = next(r for r in env.match.robots if r["id"] == "red-3")
            robot = dict(robot, x=9.25, y=8.95, heading=0.0, upright=1.0,
                         grounded=True, tipped=False, vx=0.0, vy=0.0)
            loco = TerrainLocomotor(env.match.arena)
            goal = (16.51, 6.98)
            loco.fields(robot, goal, 0.6, (), 0.0)
            loco.mem["red-3"]["leg"] = ["stairs", (8.3, 6.8), (9.95, 6.98)]

            action = loco.fields(robot, goal, 0.6, (), 0.1)

            self.assertEqual(loco.mem["red-3"]["leg"], ["stairs", (9.95, 6.98)])
            self.assertEqual(action.get("climb"), 1.0)
        finally:
            env.close()

    def test_detector_generated_stair_chain_skips_prepassed_stages_in_lane(self):
        env = self.make_env(9.0, 7.5, 0.0)
        try:
            robot = next(r for r in env.match.robots if r["id"] == "red-3")
            robot = dict(robot, x=9.0, y=7.5, heading=0.0, upright=1.0,
                         grounded=True, tipped=False, vx=0.0, vy=0.0)
            loco = TerrainLocomotor(env.match.arena)

            action = loco.fields(robot, (16.51, 6.98), 0.6, (), 0.1)

            self.assertEqual(loco.mem["red-3"]["leg"], ["stairs", (9.95, 7.75)])
            self.assertEqual(action.get("climb"), 1.0)
        finally:
            env.close()

    def test_highland_goal_from_off_lane_stair_band_uses_a_stair_funnel(self):
        cases = (
            ("red-3", 10.32, 15.0 - 3.60, (16.03, 4.58),
             (7.4, 7.75), (8.3, 7.75)),
            ("blue-3", 17.68, 15.0 - 11.40, (11.97, 10.42),
             (20.6, 7.1), (19.7, 7.1)),
        )
        for robot_id, x, engine_y, goal, first, second in cases:
            env = self.make_env(x, engine_y, 0.0)
            try:
                robot = next(r for r in env.match.robots if r["id"] == robot_id)
                robot = dict(robot, x=x, y=engine_y, heading=0.0, upright=1.0,
                             grounded=True, tipped=False, vx=0.0, vy=0.0)
                loco = TerrainLocomotor(env.match.arena)

                action = loco.fields(robot, goal, 0.6, (), 0.0)

                leg = loco.mem[robot_id]["leg"]
                self.assertEqual(leg[0], "stairs")
                for actual, expected in zip(leg[1:3], (first, second)):
                    self.assertAlmostEqual(actual[0], expected[0])
                    self.assertAlmostEqual(actual[1], expected[1])
                self.assertNotIn("climb", action)
            finally:
                env.close()

    def test_unreachable_stair_staging_falls_back_to_a_reachable_highland_route(self):
        env = self.make_env(10.35, 15.0 - 2.79, 0.0)
        try:
            robot = next(r for r in env.match.robots if r["id"] == "red-3")
            robot = dict(robot, x=10.35, y=15.0 - 2.79, heading=0.0,
                         upright=1.0, grounded=True, tipped=False, vx=0.0, vy=0.0)
            loco = TerrainLocomotor(env.match.arena)
            goal = (16.85, 5.59)

            action = loco.fields(robot, goal, 1.35, (), 0.0)

            self.assertIsNone(loco.mem["red-3"]["leg"])
            self.assertGreater(math.hypot(*action["move"]), 0.5)
            self.assertNotIn("climb", action)
        finally:
            env.close()

    def test_highland_exit_from_the_recorded_position_uses_the_side_stair(self):
        env = self.make_env(11.561, 15.0 - 8.555, 1.605)
        try:
            original = next(r for r in env.match.robots if r["id"] == "blue-3")
            robot = dict(original, x=11.561, y=15.0 - 8.555, heading=1.605,
                         upright=0.997, grounded=True, tipped=False,
                         vx=-0.052, vy=1.103)
            loco = TerrainLocomotor(env.match.arena)

            action = loco.fields(robot, (10.07, 0.83), 1.35, (), 53.0)

            leg = loco.mem["blue-3"]["leg"]
            self.assertEqual(leg[0], "descend")
            stage = leg[1]
            target_engine = (stage[0], 15.0 - stage[1])
            stage_delta = (target_engine[0] - robot["x"],
                           target_engine[1] - robot["y"])
            self.assertGreater(
                action["move"][0] * stage_delta[0] + action["move"][1] * stage_delta[1],
                0.0,
                "descent must first move the robot to the selected stair staging point",
            )
        finally:
            env.close()

    def test_highland_descent_waits_until_the_stair_stage_is_reached(self):
        env = self.make_env(10.769, 15.0 - 7.231, math.pi)
        try:
            original = next(r for r in env.match.robots if r["id"] == "red-3")
            robot = dict(original, x=10.769, y=15.0 - 7.231, heading=math.pi,
                         upright=1.0, grounded=True, tipped=False, vx=0.0, vy=0.0)
            loco = TerrainLocomotor(env.match.arena)

            action = loco.fields(robot, (10.07, 0.83), 0.6, (), 10.0)

            mem = loco.mem["red-3"]
            self.assertEqual(mem["leg"][0], "descend")
            self.assertNotIn("descend_until", mem)
            stage = mem["leg"][1]
            stage_engine = (stage[0], 15.0 - stage[1])
            delta = (stage_engine[0] - robot["x"], stage_engine[1] - robot["y"])
            self.assertGreater(action["move"][0] * delta[0] + action["move"][1] * delta[1], 0.0)
        finally:
            env.close()

    def test_single_stage_stair_leg_reenters_the_lane_before_climbing(self):
        env = self.make_env(18.71, 15.0 - 5.59, -3.06)
        try:
            robot = next(r for r in env.match.robots if r["id"] == "blue-3")
            robot = dict(robot, x=18.71, y=15.0 - 5.59, z=0.15,
                         heading=-3.06, upright=1.0, grounded=True, tipped=False,
                         vx=0.0, vy=0.0)
            loco = TerrainLocomotor(env.match.arena)
            loco.fields(robot, (8.0, 1.5), 0.6, (), 126.5)
            loco.mem["blue-3"]["leg"] = ["stairs", (17.45, 8.02)]

            action = loco.fields(robot, (8.0, 1.5), 0.6, (), 126.6)

            self.assertEqual(loco.mem["blue-3"]["leg"][0], "stairs")
            self.assertGreater(len(loco.mem["blue-3"]["leg"]), 2)
            self.assertNotIn("climb", action)
        finally:
            env.close()

    def test_highland_crossing_finishes_even_if_the_policy_goal_changes_mid_step(self):
        env = self.make_env(9.25, 8.5, 0.0)
        try:
            robot = next(r for r in env.match.robots if r["id"] == "red-3")
            robot = dict(robot, x=9.25, y=8.5, heading=0.0, upright=1.0,
                         grounded=True, tipped=False, vx=0.0, vy=0.0)
            loco = TerrainLocomotor(env.match.arena)
            loco.fields(robot, (16.51, 6.98), 0.6, (), 0.0)
            loco.mem["red-3"]["leg"] = ["stairs", (8.3, 6.8), (9.95, 6.98)]

            action = loco.fields(robot, (17.93, 14.17), 0.6, (), 0.1)

            self.assertEqual(loco.mem["red-3"]["leg"][0], "stairs")
            self.assertEqual(action.get("climb"), 1.0)
        finally:
            env.close()

    def test_stair_realign_releases_a_stable_robot_already_on_the_deck(self):
        env = self.make_env(10.5, 9.714, -1.05)
        try:
            robot = next(r for r in env.match.robots if r["id"] == "red-3")
            robot = dict(robot, x=10.5, y=9.714, z=0.38, heading=-1.05,
                         upright=0.98, grounded=True, tipped=False, vx=0.0, vy=0.0)
            loco = TerrainLocomotor(env.match.arena)
            goal = (16.51, 6.98)
            loco.fields(robot, goal, 0.6, (), 0.0)
            loco.mem["red-3"]["leg"] = ["stair_realign", 1, 8.75, 9.95, 6.8]

            action = loco.fields(robot, goal, 0.6, (), 0.1)

            self.assertIsNone(loco.mem["red-3"]["leg"])
            self.assertGreater(math.hypot(*action["move"]), 0.05)
        finally:
            env.close()

    def test_highland_pre_alignment_accepts_the_engine_climb_heading_tolerance(self):
        env = self.make_env(7.31, 8.13, 0.174)
        try:
            robot = next(r for r in env.match.robots if r["id"] == "red-3")
            loco = TerrainLocomotor(env.match.arena)
            loco.fields(robot, (16.51, 6.98), 1.35, (), 0.0)
            loco.mem["red-3"]["leg"] = ["stairs", (8.3, 6.8), (9.95, 6.98)]

            action = loco.fields(robot, (16.51, 6.98), 1.35, (), 0.1)

            self.assertEqual(action["move"], [0.6, 0.0])
            self.assertNotIn("brake", action)
        finally:
            env.close()

    def test_stair_exit_watchdog_preserves_the_exit_transaction(self):
        env = self.make_env(10.0, 8.0, 0.0)
        try:
            robot = next(r for r in env.match.robots if r["id"] == "red-3")
            robot = dict(robot, upright=0.6, grounded=False, tipped=True)
            loco = TerrainLocomotor(env.match.arena)
            loco.fields(robot, (16.51, 6.98), 0.6, (), 0.0)
            mem = loco.mem["red-3"]
            mem["leg"] = ["stair_exit", 1, 10.45, 20.0]
            mem["watch_pos"] = (10.0, 7.0)
            mem["watch_t"] = 0.0
            mem["watch_path"] = 0.0

            action = loco.fields(robot, (16.51, 6.98), 0.6, (), 13.0)

            self.assertEqual(mem["leg"][0], "stair_exit")
            self.assertEqual(action.get("move"), [0.0, 0.0])
            self.assertTrue(action.get("brake"))
        finally:
            env.close()

    def test_stair_exit_remains_active_until_the_safe_deck_point_is_passed(self):
        env = self.make_env(10.2, 8.0, 0.0)
        try:
            robot = next(r for r in env.match.robots if r["id"] == "red-3")
            robot = dict(robot, x=10.2, y=8.0, upright=1.0, grounded=True,
                         tipped=False, vx=0.0, vy=0.0)
            loco = TerrainLocomotor(env.match.arena)
            loco.fields(robot, (16.51, 6.98), 0.6, (), 0.0)
            loco.mem["red-3"]["leg"] = ["stair_exit", 1, 10.45, 0.0]

            action = loco.fields(robot, (16.51, 6.98), 0.6, (), 0.1)

            self.assertEqual(loco.mem["red-3"]["leg"][0], "stair_exit")
            self.assertEqual(action.get("move"), [0.6, 0.0])
            self.assertEqual(action.get("climb"), 1.0)
        finally:
            env.close()

    def test_obsolete_road_stair_approach_is_replanned_when_the_goal_changes(self):
        env = self.make_env(17.526, 3.527, 0.0)
        try:
            robot = next(r for r in env.match.robots if r["id"] == "red-3")
            loco = TerrainLocomotor(env.match.arena)
            loco.fields(robot, (18.57, 3.84), 1.35, (), 0.0)
            loco.mem["red-3"]["leg"] = [
                "roadstairs", (8.0, 2.49), (8.0, 1.5), 1.0, True]

            action = loco.fields(robot, (18.57, 3.84), 1.35, (), 0.1)

            self.assertEqual(loco.mem["red-3"]["leg"][0], "descend")
            self.assertAlmostEqual(loco.mem["red-3"]["leg"][1][0], 17.1, delta=0.1)
            self.assertAlmostEqual(loco.mem["red-3"]["leg"][1][1], 7.75)
            self.assertGreater(math.hypot(*action["move"]), 0.05)
        finally:
            env.close()

    def test_misaligned_highland_climb_aligns_before_backing_off(self):
        env = self.make_env(9.31, 8.4, 0.5)
        try:
            robot = next(r for r in env.match.robots if r["id"] == "red-3")
            robot = dict(robot, z=0.15)
            loco = TerrainLocomotor(env.match.arena)
            loco.fields(robot, (16.51, 6.98), 0.6, (), 0.0)
            loco.mem["red-3"]["leg"] = ["stairs", (9.95, 6.98)]

            action = loco.fields(robot, (16.51, 6.98), 0.6, (), 0.1)

            self.assertEqual(loco.mem["red-3"]["leg"][0], "stair_realign")
            self.assertEqual(action["move"], [0.0, 0.0])
            self.assertEqual(action["heading"], 0.0)
            aligned = dict(robot, heading=0.0, upright=1.0, grounded=True,
                           tipped=False, vx=0.0, vy=0.0)
            retreat = loco.fields(aligned, (16.51, 6.98), 0.6, (), 0.2)
            self.assertEqual(retreat["move"], [-0.4, 0.0])
        finally:
            env.close()

    def test_stable_lower_tread_aligns_before_the_second_step(self):
        env = self.make_env(9.4, 8.0, -0.5)
        try:
            robot = next(r for r in env.match.robots if r["id"] == "red-3")
            robot = dict(robot, x=9.4, y=8.0, z=0.38, heading=-0.5,
                         upright=0.98, grounded=True, tipped=False, vx=0.0, vy=0.0)
            loco = TerrainLocomotor(env.match.arena)
            goal = (16.51, 6.98)
            loco.fields(robot, goal, 0.6, (), 0.0)
            loco.mem["red-3"]["leg"] = ["stairs", (9.95, 7.1)]

            action = loco.fields(robot, goal, 0.6, (), 0.1)

            self.assertEqual(loco.mem["red-3"]["leg"][0], "stairs")
            self.assertEqual(action.get("move"), [0.0, 0.0])
            self.assertEqual(action.get("heading"), 0.0)
            self.assertTrue(action.get("brake"))
        finally:
            env.close()

    def test_blue_side_stair_climb_aligns_on_the_tread_without_restarting(self):
        env = self.make_env(18.6, 15.0 - 8.02, 2.7)
        try:
            robot = next(r for r in env.match.robots if r["id"] == "red-3")
            robot = dict(robot, x=18.6, y=15.0 - 8.02, z=0.38, heading=2.7,
                         upright=0.95, grounded=True, tipped=False, vx=0.0, vy=0.0)
            loco = TerrainLocomotor(env.match.arena)
            goal = (11.97, 10.42)
            loco.fields(robot, goal, 0.6, (), 1.0)
            loco.mem["red-3"]["leg"] = ["stairs", (17.45, 7.1)]

            action = loco.fields(robot, goal, 0.6, (), 1.1)

            self.assertEqual(loco.mem["red-3"]["leg"], ["stairs", (17.45, 7.1)])
            self.assertTrue(action.get("brake"))
            self.assertAlmostEqual(action.get("heading"), math.pi)
            self.assertNotIn("climb", action)
        finally:
            env.close()

    def test_airborne_highland_climb_waits_before_entering_realign(self):
        env = self.make_env(9.4, 8.0, -0.5)
        try:
            robot = next(r for r in env.match.robots if r["id"] == "red-3")
            robot = dict(robot, x=9.4, y=8.0, heading=-0.5, upright=0.7,
                         grounded=False, tipped=False, vx=0.0, vy=0.0)
            loco = TerrainLocomotor(env.match.arena)
            goal = (16.51, 6.98)
            loco.fields(robot, goal, 0.6, (), 0.0)
            loco.mem["red-3"]["leg"] = ["stairs", (9.95, 7.1)]

            action = loco.fields(robot, goal, 0.6, (), 0.1)

            self.assertEqual(loco.mem["red-3"]["leg"][0], "stairs")
            self.assertNotIn("climb", action)
            self.assertTrue(action.get("brake"))
        finally:
            env.close()

    def test_stair_realign_becomes_exit_after_the_robot_passes_the_last_step(self):
        env = self.make_env(10.1, 9.3, 0.0)
        try:
            robot = next(r for r in env.match.robots if r["id"] == "red-3")
            robot = dict(robot, x=10.1, y=9.3, z=0.38, upright=0.98,
                         grounded=True, tipped=False, vx=0.0, vy=0.0)
            loco = TerrainLocomotor(env.match.arena)
            goal = (16.51, 6.98)
            loco.fields(robot, goal, 0.6, (), 0.0)
            loco.mem["red-3"]["leg"] = ["stair_realign", 1, 8.75, 9.95, 7.1]

            action = loco.fields(robot, goal, 0.6, (), 0.1)

            self.assertEqual(loco.mem["red-3"]["leg"], ["stair_exit", 1, 10.45, 0.6])
            self.assertTrue(action.get("brake"))
        finally:
            env.close()

    def test_highland_realign_transaction_releases_after_the_policy_leaves_the_deck(self):
        env = self.make_env(10.5, 9.4, 0.0)
        try:
            robot = next(r for r in env.match.robots if r["id"] == "red-3")
            loco = TerrainLocomotor(env.match.arena)
            loco.fields(robot, (27.27, 8.49), 1.35, (), 0.0)
            loco.mem["red-3"]["leg"] = ["stair_realign", 1, 8.75, 9.95, 6.8]

            action = loco.fields(robot, (27.27, 8.49), 1.35, (), 0.1)

            self.assertEqual(loco.mem["red-3"]["leg"][0], "descend")
            self.assertNotEqual(action.get("move"), [-0.4, 0.0])
        finally:
            env.close()

    def test_wheel_leg_steps_onto_both_road_sections_from_outside_tunnel_roofs(self):
        cases = (
            (8.0, 12.51, math.pi / 2, (8.0, 1.5), 1.0),
            (20.0, 2.49, -math.pi / 2, (20.0, 13.5), -1.0),
        )
        for x, engine_y, heading, goal, direction in cases:
            env = self.make_env(x, engine_y, heading)
            try:
                robot = next(r for r in env.match.robots if r["id"] == "red-3")
                loco = TerrainLocomotor(env.match.arena)
                action = loco.fields(robot, goal, 0.6, (), 0.0)
                self.assertEqual(action.get("climb"), 1.0)
                self.assertAlmostEqual(action.get("heading"), heading, places=6)
                self.assertGreater(action["move"][1] * direction, 0.0)
            finally:
                env.close()

    def test_nearby_road_step_goal_does_not_extend_into_a_highland_stair_leg(self):
        env = self.make_env(7.85, 15.0 - 2.47, 0.0)
        try:
            robot = next(r for r in env.match.robots if r["id"] == "red-3")
            loco = TerrainLocomotor(env.match.arena)

            action = loco.fields(robot, (8.0, 2.49), 1.6, (), 0.0)

            self.assertIsNone(loco.mem["red-3"]["leg"])
            self.assertGreater(action["move"][0], 0.0)
            self.assertLessEqual(math.hypot(*action["move"]), 0.2)
        finally:
            env.close()

    def test_near_goal_honors_an_active_watchdog_detour(self):
        env = self.make_env(7.85, 15.0 - 2.47, 0.0)
        try:
            robot = next(r for r in env.match.robots if r["id"] == "red-3")
            loco = TerrainLocomotor(env.match.arena)
            goal = (8.0, 2.49)
            loco.fields(robot, goal, 1.6, (), 0.0)
            loco.mem["red-3"]["detour"] = [-0.4, 0.0]
            loco.mem["red-3"]["detour_until"] = 2.0

            action = loco.fields(robot, goal, 1.6, (), 1.0)

            self.assertEqual(action["move"], [-0.4, 0.0])
        finally:
            env.close()

    def test_wheel_legged_executor_crosses_both_road_edges_and_settles_on_the_deck(self):
        cases = (
            (8.0, 12.3, math.pi / 2, (8.0, 1.5), 2.09, -1),
            (20.0, 2.7, -math.pi / 2, (20.0, 13.5), 12.91, 1),
        )
        for x, engine_y, heading, goal, boundary, road_sign in cases:
            env = self.make_env(x, engine_y, heading)
            try:
                loco = TerrainLocomotor(env.match.arena)
                crossed = False
                for _ in range(180):
                    now = float(env.match.time)
                    robot = next(r for r in env.match.robots if r["id"] == "red-3")
                    action = loco.fields(robot, goal, 0.6, (), now)
                    transition = env.step({"red": {"3": action}, "blue": {}})
                    crossed |= any(
                        e.get("type") == "terrain_buff"
                        and e.get("kind") == "road"
                        and e.get("robot") == "red-3"
                        for e in transition["info"]["events"]
                    )
                    robot = next(r for r in env.match.robots if r["id"] == "red-3")
                    if crossed and robot.get("upright", 0.0) > 0.85 and robot.get("grounded"):
                        break
                robot = next(r for r in env.match.robots if r["id"] == "red-3")
                self.assertTrue(crossed, f"no road crossing from x={x} y={engine_y}")
                self.assertGreater(robot.get("upright", 0.0), 0.85)
                self.assertTrue(robot.get("grounded"))
                self.assertFalse(robot.get("tipped"))
                official_y = 15.0 - robot["y"]
                self.assertGreater((official_y - boundary) * road_sign, 0.15,
                                   f"did not settle on the road deck: y={official_y}")
            finally:
                env.close()

    def test_road_stair_leg_finishes_when_stable_just_past_the_exit_point(self):
        env = self.make_env(8.3, 15.0 - 1.62, math.pi / 2)
        try:
            robot = next(r for r in env.match.robots if r["id"] == "red-3")
            robot = dict(robot, x=8.3, y=15.0 - 1.62, z=0.28, upright=0.98,
                         grounded=True, tipped=False, vx=0.1, vy=0.0)
            loco = TerrainLocomotor(env.match.arena)
            loco.mem["red-3"] = {
                "leg": ["roadstairs", (8.0, 2.49), (8.0, 1.5), 1.0, True],
                "roadstairs_phase": "climb",
                "watch_pos": None,
                "watch_t": 1.0,
            }

            action = loco.fields(robot, (9.13, 1.24), 1.6, (), 1.1)

            self.assertIsNone(loco.mem["red-3"]["leg"])
            self.assertEqual(action["move"], [0.0, 0.0])
            self.assertTrue(action.get("brake"))
        finally:
            env.close()

    def test_tunnel_centerline_road_routes_shift_to_clear_lanes_and_complete(self):
        cases = (
            (9.32, 12.0, math.pi / 2, (9.32, 1.0), 2.09, -1),
            (18.68, 3.0, -math.pi / 2, (18.68, 14.0), 12.91, 1),
        )
        for x, engine_y, heading, goal, boundary, road_sign in cases:
            env = self.make_env(x, engine_y, heading)
            try:
                loco = TerrainLocomotor(env.match.arena)
                crossed = False
                for _ in range(400):
                    now = float(env.match.time)
                    robot = next(r for r in env.match.robots if r["id"] == "red-3")
                    action = loco.fields(robot, goal, 0.6, (), now)
                    transition = env.step({"red": {"3": action}, "blue": {}})
                    crossed |= any(
                        e.get("type") == "terrain_buff" and e.get("kind") == "road"
                        and e.get("robot") == "red-3"
                        for e in transition["info"]["events"]
                    )
                    robot = next(r for r in env.match.robots if r["id"] == "red-3")
                    official_y = 15.0 - robot["y"]
                    if crossed and (official_y - boundary) * road_sign > 0.15 \
                            and robot.get("upright", 0.0) > 0.85 and robot.get("grounded"):
                        break
                robot = next(r for r in env.match.robots if r["id"] == "red-3")
                official_y = 15.0 - robot["y"]
                self.assertTrue(crossed, f"no engine-confirmed road crossing from x={x}")
                self.assertGreater((official_y - boundary) * road_sign, 0.15)
                self.assertGreater(robot.get("upright", 0.0), 0.85)
                self.assertTrue(robot.get("grounded"))
                self.assertFalse(robot.get("tipped"))
            finally:
                env.close()

    def test_road_climb_watchdog_preserves_active_phase_and_direction(self):
        env = self.make_env(8.0, 12.3, math.pi / 2)
        try:
            robot = next(r for r in env.match.robots if r["id"] == "red-3")
            loco = TerrainLocomotor(env.match.arena)
            goal = (8.0, 1.5)
            loco.fields(robot, goal, 0.6, (), 0.0)
            mem = loco.mem["red-3"]
            mem["roadstairs_phase"] = "climb"
            mem["watch_pos"] = (8.0, 2.7)
            mem["watch_t"] = 0.0
            mem["watch_path"] = 0.0

            action = loco.fields(robot, goal, 0.6, (), 13.0)

            self.assertEqual(mem["roadstairs_phase"], "climb")
            self.assertEqual(action.get("climb"), 1.0)
            self.assertGreater(action["move"][1], 0.0)
        finally:
            env.close()

    def test_tunnel_watchdog_preserves_the_selected_crossing_direction(self):
        env = self.make_env(14.0, 13.46, math.pi, model=2732)
        try:
            robot = next(r for r in env.match.robots if r["id"] == "red-3")
            loco = TerrainLocomotor(env.match.arena)
            goal = (9.09, 0.36)
            loco.fields(robot, goal, 1.3, (), 0.0)
            mem = loco.mem["red-3"]
            crossing = ["tunnel", (16.5, 1.54), (14.5, 1.54), (12.5, 1.54)]
            mem["leg"] = crossing
            mem["watch_pos"] = (14.0, 1.54)
            mem["watch_t"] = 0.0
            mem["watch_path"] = 0.0

            action = loco.fields(robot, goal, 1.3, (), 13.0)

            self.assertEqual(mem["leg"], crossing)
            self.assertTrue(action.get("transform"))
            self.assertLess(action["move"][0], 0.0)
        finally:
            env.close()

    def test_tunnel_exit_target_stays_committed_after_the_robot_passes_the_center(self):
        env = self.make_env(14.5, 13.46, math.pi, model=2732)
        try:
            robot = next(r for r in env.match.robots if r["id"] == "red-3")
            loco = TerrainLocomotor(env.match.arena)
            goal = (12.0, 1.54)
            loco.fields(robot, goal, 1.3, (), 0.0)
            mem = loco.mem["red-3"]
            mem["leg"] = ["tunnel", (16.5, 1.54), (14.5, 1.54), (12.5, 1.54)]

            at_center = loco.fields(robot, goal, 1.3, (), 0.1)
            robot = dict(robot, x=13.2)
            past_center = loco.fields(robot, goal, 1.3, (), 0.2)

            self.assertTrue(mem["tunnel_exit_committed"])
            self.assertLess(at_center["move"][0], 0.0)
            self.assertLess(past_center["move"][0], 0.0)
        finally:
            env.close()

    def test_wheel_leg_goal_near_tunnel_mouth_does_not_snap_into_the_bore(self):
        env = self.make_env(9.8, 11.46, 0.0)
        try:
            robot = next(r for r in env.match.robots if r["id"] == "red-3")
            loco = TerrainLocomotor(env.match.arena)

            action = loco.fields(robot, (9.92, 3.54), 0.6, (), 0.0)

            self.assertIsNone(loco.mem["red-3"]["leg"])
            self.assertGreater(action["move"][0], 0.0)
        finally:
            env.close()

    def test_tunnel_detection_ignores_a_line_crossing_only_the_bore_axis_extension(self):
        self.assertIsNone(
            TerrainLocomotor._tunnel_leg((12.488, 0.548), (9.09, 0.36)))

    def test_tunnel_detection_accepts_a_finite_bore_segment_crossing(self):
        leg = TerrainLocomotor._tunnel_leg((12.488, 2.5), (9.09, 2.4))

        self.assertIsNotNone(leg)
        self.assertEqual(leg[0], "tunnel")
        self.assertEqual(leg[1], (9.32, 3.5))

    def test_tunnel_detection_rejects_a_stationary_point_on_the_bore(self):
        self.assertIsNone(TerrainLocomotor._tunnel_leg((14.0, 0.56), (14.0, 0.56)))

    def test_tunnel_detection_rejects_leaving_a_mouth_without_entering_the_bore(self):
        self.assertIsNone(TerrainLocomotor._tunnel_leg((12.5, 0.56), (12.5, 0.2)))

    def test_tunnel_detection_rejects_a_route_ending_at_a_mouth_from_the_side(self):
        self.assertIsNone(TerrainLocomotor._tunnel_leg((19.5, 12.5), (18.68, 14.0)))

    def test_tunnel_detection_does_not_restart_from_inside_the_bore(self):
        self.assertIsNone(TerrainLocomotor._tunnel_leg((15.0, 0.56), (16.0, 0.56)))

    def test_tunnel_detection_accepts_a_collinear_passage_and_entry_from_a_mouth(self):
        crossing = TerrainLocomotor._tunnel_leg((12.0, 0.56), (16.0, 0.56))
        entering = TerrainLocomotor._tunnel_leg((12.5, 0.56), (13.0, 0.56))

        self.assertIsNotNone(crossing)
        self.assertEqual(crossing[0], "tunnel")
        self.assertEqual(crossing[1], (12.5, 0.56))
        self.assertIsNotNone(entering)
        self.assertEqual(entering[0], "tunnel")
        self.assertEqual(entering[1], (12.5, 0.56))

    def test_road_step_uses_the_route_boundary_intersection_not_a_fixed_tunnel_lane(self):
        pos = (17.526, 11.473)
        goal = (10.07, 0.83)

        leg = TerrainLocomotor._road_step_leg(pos, goal)

        self.assertIsNotNone(leg)
        self.assertEqual(leg[0], "roadstairs")
        self.assertAlmostEqual(leg[1][0], 10.6, delta=0.03)
        self.assertGreater(leg[1][0], 9.95)

    def test_road_step_shifts_tunnel_center_crossings_to_clear_lanes_on_both_sides(self):
        red = TerrainLocomotor._road_step_leg((9.32, 3.0), (9.32, 1.0))
        blue = TerrainLocomotor._road_step_leg((18.68, 12.0), (18.68, 14.0))

        self.assertIsNotNone(red)
        self.assertIsNotNone(blue)
        self.assertAlmostEqual(red[1][0], 8.3, places=2)
        self.assertAlmostEqual(blue[1][0], 19.7, places=2)
        self.assertAlmostEqual(red[1][0] + blue[1][0], 28.0, places=2)

    def test_wheel_legged_executor_completes_and_settles_on_the_central_highland(self):
        env = self.make_env(8.7, 7.6, 0.0)
        try:
            loco = TerrainLocomotor(env.match.arena)
            goal = (13.0, 7.4)
            climbs = 0
            stable = 0
            for _ in range(260):
                now = float(env.match.time)
                robot = next(r for r in env.match.robots if r["id"] == "red-3")
                action = loco.fields(robot, goal, 0.6, (), now)
                transition = env.step({"red": {"3": action}, "blue": {}})
                climbs += sum(
                    e.get("type") == "step_climb" and e.get("robot") == "red-3"
                    for e in transition["info"]["events"]
                )
                robot = next(r for r in env.match.robots if r["id"] == "red-3")
                if self.stable_highland_pose(env, robot):
                    stable += 1
                else:
                    stable = 0
                if stable >= 20:
                    break
            self.assertGreaterEqual(climbs, 2, f"only {climbs} step levels were mounted")
            self.assertGreaterEqual(stable, 20, "did not settle upright beyond the highland lip for 1 s")
        finally:
            env.close()

    def test_wheel_legged_south_lane_start_reaches_the_central_deck(self):
        env = self.make_env(7.0, 8.3, 0.0, duration=45)
        try:
            loco = TerrainLocomotor(env.match.arena)
            goal = (13.0, 6.7)
            climbs = 0
            stable = 0
            for _ in range(450):
                now = float(env.match.time)
                robot = next(r for r in env.match.robots if r["id"] == "red-3")
                action = loco.fields(robot, goal, 1.6, (), now)
                transition = env.step({"red": {"3": action}, "blue": {}})
                climbs += sum(
                    e.get("type") == "step_climb" and e.get("robot") == "red-3"
                    for e in transition["info"]["events"]
                )
                robot = next(r for r in env.match.robots if r["id"] == "red-3")
                stable = stable + 1 if self.stable_highland_pose(env, robot) else 0
                if stable >= 20:
                    break
            self.assertGreaterEqual(climbs, 2, f"only {climbs} step levels were mounted")
            self.assertGreaterEqual(stable, 20, "did not settle upright beyond the stair lip")
        finally:
            env.close()

    def test_wheel_legged_executor_aligns_before_a_tdt_diagonal_highland_approach(self):
        env = self.make_env(9.181, 12.414, 1.976, duration=60)
        try:
            loco = TerrainLocomotor(env.match.arena)
            goal = (16.51, 6.98)
            climbs = 0
            stable = 0
            for _ in range(600):
                now = float(env.match.time)
                robot = next(r for r in env.match.robots if r["id"] == "red-3")
                action = loco.fields(robot, goal, 1.35, (), now)
                transition = env.step({"red": {"3": action}, "blue": {}})
                climbs += sum(
                    e.get("type") == "step_climb" and e.get("robot") == "red-3"
                    for e in transition["info"]["events"]
                )
                robot = next(r for r in env.match.robots if r["id"] == "red-3")
                if self.stable_highland_pose(env, robot):
                    stable += 1
                else:
                    stable = 0
                if stable >= 20:
                    break
            self.assertGreaterEqual(climbs, 2, f"only {climbs} step levels were mounted")
            self.assertGreaterEqual(stable, 20, "did not settle upright on the highland for 1 s")
            robot = next(r for r in env.match.robots if r["id"] == "red-3")
            before = (robot["x"], robot["y"])
            action = loco.fields(robot, goal, 1.35, (), float(env.match.time))
            self.assertIsNone(loco.mem["red-3"].get("leg"), "stale stair transaction after deck entry")
            env.step({"red": {"3": action}, "blue": {}})
            robot = next(r for r in env.match.robots if r["id"] == "red-3")
            self.assertGreater(math.hypot(robot["x"] - before[0], robot["y"] - before[1]),
                               0.02, "policy route did not resume on the deck")
        finally:
            env.close()


if __name__ == "__main__":
    unittest.main()
