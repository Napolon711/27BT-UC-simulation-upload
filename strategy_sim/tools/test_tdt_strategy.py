import copy
import importlib.util
import sys
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from simulation_paths import ARENA_ROOT, STRATEGY_ROOT

sys.path.insert(0, str(ARENA_ROOT))
spec = importlib.util.spec_from_file_location("tdt_strategy", STRATEGY_ROOT / "tdt2027" / "strategy.py")
strategy = importlib.util.module_from_spec(spec)
spec.loader.exec_module(strategy)


SUPPLY_ZONES = [
    {"id": "red_supply", "x": 1.4, "y": 13.0,
     "polygon": [[0.0, 11.805], [2.662, 11.805], [3.51, 12.296],
                 [3.51, 15.0], [0.0, 15.0]]},
    {"id": "blue_supply", "x": 26.6, "y": 2.0,
     "polygon": [[28.0, 3.195], [25.338, 3.195], [24.49, 2.704],
                 [24.49, 0.0], [28.0, 0.0]]},
]


def observation(team, local_pos, hp_fraction=1.0, now=0.0):
    lx, ly = local_pos
    if team == "red":
        x, engine_y = lx, 15.0 - ly
    else:
        x, engine_y = 28.0 - lx, ly
    robot = {"slot": "3", "team": team, "x": x, "y": engine_y,
             "hp": 400.0 * hp_fraction, "max_hp": 400.0, "alive": True,
             "heat": 0.0, "ammo": 100, "pending_ammo": []}
    return {"team": team, "time": now, "duration": 420,
            "controlled_ids": ["3"], "robots": [robot], "enemies": [],
            "arena": {"zones": copy.deepcopy(SUPPLY_ZONES)}}


def mirror_observation(obs):
    result = copy.deepcopy(obs)
    for group in ("robots", "enemies"):
        for robot in result.get(group, []):
            robot["x"] = 28.0 - robot["x"]
            robot["y"] = 15.0 - robot["y"]
    return result


class TdtStrategyTests(unittest.TestCase):
    def test_red_and_blue_low_health_go_to_their_own_supply_in_strategy_frame(self):
        for team in ("red", "blue"):
            with self.subTest(team=team):
                obs = observation(team, (16.0, 7.0), hp_fraction=0.30, now=120.0)
                if team == "blue":
                    obs = mirror_observation(obs)
                state = {"3": {"wp": 5, "arrived": None}}

                actions, state = strategy.act(obs, state)

                self.assertTrue(state["3"]["returning_home"])
                self.assertEqual(state["3"]["resume_wp"], 5)
                self.assertAlmostEqual(actions["3"]["goal"][0], 1.4)
                self.assertAlmostEqual(actions["3"]["goal"][1], 2.0)

    def test_robot_waits_for_supply_healing_then_resumes_saved_waypoint(self):
        obs = observation("red", (1.4, 2.0), hp_fraction=0.75, now=140.0)
        state = {"3": {"wp": 5, "arrived": None, "returning_home": True,
                        "resume_wp": 5}}

        actions, state = strategy.act(obs, state)

        self.assertNotIn("goal", actions["3"])
        self.assertTrue(state["3"]["returning_home"])
        self.assertEqual(state["3"]["wp"], 5)

        obs["robots"][0]["hp"] = 0.92 * obs["robots"][0]["max_hp"]
        obs["time"] = 141.0
        actions, state = strategy.act(obs, state)

        self.assertFalse(state["3"]["returning_home"])
        self.assertEqual(state["3"]["wp"], 5)

        obs["time"] = 142.0
        actions, state = strategy.act(obs, state)
        self.assertEqual(state["3"]["wp"], 5)
        self.assertEqual(actions["3"]["goal"], tuple(strategy.ROUTES["3"][5][:2]))

    def test_schedule_skips_stale_route_stops_after_a_long_delay(self):
        obs = observation("red", (12.0, 8.0), now=100.0)
        state = {"3": {"wp": 0, "arrived": None}}

        actions, state = strategy.act(obs, state)

        self.assertEqual(state["3"]["wp"], 3)
        self.assertEqual(actions["3"]["goal"], tuple(strategy.ROUTES["3"][3][:2]))

    def test_final_infantry_waypoint_does_not_wrap_to_the_opening_route(self):
        last = strategy.ROUTES["3"][-1]
        obs = observation("red", tuple(last[:2]), now=419.0)
        state = {"3": {"wp": len(strategy.ROUTES["3"]) - 1,
                        "arrived": 412.0, "wp_t": 412.0}}

        actions, state = strategy.act(obs, state)

        self.assertEqual(state["3"]["wp"], len(strategy.ROUTES["3"]) - 1)
        self.assertTrue(state["3"]["route_done"])
        self.assertNotIn("goal", actions["3"])


if __name__ == "__main__":
    unittest.main()
