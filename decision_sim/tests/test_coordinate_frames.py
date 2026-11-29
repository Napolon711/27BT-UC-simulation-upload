"""The simulator has global physics; NAV follows spawn while decision stays in the referee frame."""
import copy
import math
from pathlib import Path
import sys
import unittest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
from arena_ros_bridge import FrameMap, serial_chassis_action
from run_tunnel_suite import case_config, preparation_route


class CoordinateFramesTest(unittest.TestCase):
    def test_symmetric_physical_poses_share_local_map_but_not_referee_origin(self):
        red, blue = FrameMap('red'), FrameMap('blue')
        for x,y in ((1.55,6.15),(9.32,12.735),(14.92,13.3975)):
            local = red.to_nav_xy(x,y)
            mirrored = (28-x,15-y)
            for actual,expected in ((blue.to_nav_xy(*mirrored),local),
                                    (red.nav_to_arena_xy(*local),(x,y)),
                                    (blue.nav_to_arena_xy(*local),mirrored),
                                    (blue.to_referee_xy(*mirrored),(28-x,y))):
                for a,b in zip(actual,expected): self.assertAlmostEqual(a,b,places=12)
        self.assertEqual(red.to_nav_vec(.4,.2),blue.to_nav_vec(-.4,-.2))
        self.assertAlmostEqual(red.to_nav_yaw(.4),blue.to_nav_yaw(.4+math.pi))

    def test_same_received_pty_velocity_drives_opposite_global_directions(self):
        from types import SimpleNamespace
        serial=SimpleNamespace(velocity=lambda:(.4,-.2,0.),mode=1)
        robot=dict(speed_reference_mps=4.,crouched=False)
        red,_=serial_chassis_action(serial,robot,FrameMap('red'))
        blue,_=serial_chassis_action(serial,robot,FrameMap('blue'))
        self.assertEqual(red['move'],[-v for v in blue['move']])
        self.assertEqual(red['yaw_rate'],blue['yaw_rate'])

    def test_blue_global_tunnel_goals_use_one_nonidentity_red_calibration(self):
        cfg=yaml.safe_load(Path('/home/chengdong/27BT-UC/src/sentry_decide/config/decision.yaml').read_text())
        before=copy.deepcopy(cfg)
        calibration=(2.61,1.52,23.)
        for index in range(6):
            red,red_case=case_config(cfg,index,'forward','red',calibration)
            blue,blue_case=case_config(cfg,index,'forward','blue',calibration)
            self.assertEqual(red,blue,'YAML keeps one red tactical template and calibration')
            maps=[FrameMap(team,red['nav_to_field']) for team in ('red','blue')]
            for key in ('entry','exit','center','target_xy','staging'):
                self.assertAlmostEqual(red_case[key][0]+blue_case[key][0],28.)
                self.assertAlmostEqual(red_case[key][1]+blue_case[key][1],15.)
                nav=[fmap.referee_to_nav_xy(*case[key]) for fmap,case in zip(maps,(red_case,blue_case))]
                for a,b in zip(*nav):self.assertAlmostEqual(a,b)
            red_route=preparation_route(cfg['tunnels'],red_case['entry_region'],'red')
            blue_route=preparation_route(cfg['tunnels'],blue_case['entry_region'],'blue')
            for a,b in zip(red_route,blue_route):
                self.assertAlmostEqual(a['goal'][0]+b['goal'][0],28.)
                self.assertAlmostEqual(a['goal'][1]+b['goal'][1],15.)
        self.assertEqual(cfg,before)

    def test_nonidentity_calibration_round_trips_vectors_points_and_yaw(self):
        for team in ('red','blue'):
            fmap=FrameMap(team,dict(dx=2.61,dy=1.52,dyaw_deg=23.))
            for x,y in ((1.55,6.15),(9.32,12.735),(14.92,13.3975)):
                nav=fmap.to_nav_xy(x,y)
                for a,b in zip(fmap.nav_to_arena_xy(*nav),(x,y)):self.assertAlmostEqual(a,b)
                for a,b in zip(fmap.nav_to_referee_xy(*nav),fmap.to_referee_xy(x,y)):self.assertAlmostEqual(a,b)
            vec=(.4,-.2)
            for a,b in zip(fmap.nav_to_arena_vec(*fmap.to_nav_vec(*vec)),vec):self.assertAlmostEqual(a,b)
            yaw=.7
            self.assertAlmostEqual(fmap.nav_to_arena_yaw(fmap.to_nav_yaw(yaw)),yaw)
            red_point=(2.61,1.52) if team=='red' else (25.39,13.48)
            for v in fmap.referee_to_nav_xy(*red_point):self.assertAlmostEqual(v,0.)


if __name__=='__main__':unittest.main()
