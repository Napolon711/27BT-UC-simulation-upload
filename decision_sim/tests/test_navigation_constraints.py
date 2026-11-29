import copy
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from navigation_constraints import bumps_clearance,sentry_routing_map
import arena_ros_bridge as bridge


class NoBumpsTest(unittest.TestCase):
    def setUp(self):
        self.arena={'layout_revision':'physical-v1','obstacles':[], 'terrain':[
            dict(id='road_bumps',kind='bumps',x=1.,y=1.,w=2.,h=1.,
                 polygon=[[1.,1.],[3.,1.],[3.,2.],[1.,2.]])]}
    def test_swept_footprint_catches_edges_and_crossings(self):
        self.assertLess(bumps_clearance(self.arena,(.5,.5),(3.5,2.5),.3),0)
        self.assertAlmostEqual(bumps_clearance(self.arena,(.5,.8),(3.5,.8),.3),-.1)
        self.assertGreater(bumps_clearance(self.arena,(.5,.6),(3.5,.6),.3),0)
    def test_restriction_changes_only_routing_copy_and_cache_key(self):
        original=copy.deepcopy(self.arena);routing=sentry_routing_map(self.arena)
        self.assertEqual(self.arena,original)
        self.assertNotEqual(routing['layout_revision'],self.arena['layout_revision'])
        self.assertEqual(len(routing['obstacles']),1)
        self.assertEqual(routing['terrain'],self.arena['terrain'])
        obstacle=routing['obstacles'][0]
        self.assertEqual(obstacle['x'],.88)
        self.assertEqual(obstacle['y'],.88)
        self.assertEqual(obstacle['w'],2.24)
        self.assertEqual(obstacle['h'],1.24)
        self.assertIn('sentry-no-bumps-v2',routing['layout_revision'])
    def test_goal_on_bumps_rejected_even_when_sdk_graph_would_accept(self):
        bridge.sdk=SimpleNamespace(_prepare_chapter4=lambda *args:
            ([],[],lambda *args:True,lambda p,keep=False:{} if keep else set()))
        nav=bridge.NavController(bridge.FrameMap('red'))
        robot=dict(x=0.,y=1.5,vx=0.,vy=0.,radius=.3,team='red')
        self.assertEqual(nav.update((2.,13.5),(0.,13.5),robot,self.arena),(0.,0.))
        self.assertEqual(nav.state,3)
    def test_direct_tunnel_command_also_obeys_bumps_guard(self):
        nav=bridge.NavController(bridge.FrameMap('red'))
        robot=dict(x=.65,y=1.5,vx=0.,vy=0.,radius=.3)
        velocity=nav.update((4.,13.5),(.65,13.5),robot,self.arena,straight=True)
        self.assertEqual(velocity,(0.,0.))
        self.assertEqual(nav.state,3)
    def test_planner_receives_restricted_map(self):
        seen=[]
        def prepare(arena,team,folded=True):
            seen.append(arena)
            return ([],[],lambda *args:True,lambda p,keep=False:{} if keep else set())
        bridge.sdk=SimpleNamespace(_prepare_chapter4=prepare)
        nav=bridge.NavController(bridge.FrameMap('red'))
        robot=dict(x=0.,y=0.,vx=0.,vy=0.,radius=.3,team='red')
        nav.update((4.,15.),(0.,15.),robot,self.arena)
        self.assertIn('sentry_no_bumps',seen[0]['obstacles'][0]['id'])
        self.assertEqual(len(self.arena['obstacles']),0)

if __name__=='__main__':unittest.main()
