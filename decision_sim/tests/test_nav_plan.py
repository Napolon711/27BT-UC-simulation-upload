import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from nav_plan import remaining_route,route_via_exit
from navigation_constraints import bumps_clearance


class CompleteRouteTest(unittest.TestCase):
    def fixture(self):
        arena=dict(terrain=[dict(kind='bumps',x=1.,y=-.5,w=2.,h=1.)])
        nodes=[(0.,1.5),(4.,1.5),(2.,0.)]
        edges=[[(1,4.)],[(0,4.)],[]]
        def clear(a,b,ignore=(),strict=True):
            # A public SDK graph edge connects the two upper waypoints. Direct
            # start/goal visibility through bumps is rejected by our extra gate.
            return True
        graph=(nodes,edges,clear,lambda point,keep=False: {} if keep else set())
        sdk=SimpleNamespace(_prepare_chapter4=lambda *args:graph)
        return arena,sdk,dict(x=0.,y=0.,team='red')

    def test_complete_detour_is_preserved_and_every_segment_clear(self):
        arena,sdk,robot=self.fixture()
        route=remaining_route(sdk,robot,(4.,0.),arena)
        self.assertEqual(route,[(0.,0.),(0.,1.5),(4.,1.5),(4.,0.)])
        self.assertTrue(all(bumps_clearance(arena,a,b,.47)>0 for a,b in zip(route,route[1:])))

    def test_endpoint_on_bumps_and_missing_graph_fail_closed(self):
        arena,sdk,robot=self.fixture()
        self.assertEqual(remaining_route(sdk,robot,(2.,0.),arena),[])
        self.assertEqual(remaining_route(SimpleNamespace(),robot,(4.,0.),arena),[])
        self.assertEqual(remaining_route(sdk,robot,(4.,0.),arena,clearance=.3),[])

    def test_unreachable_graph_does_not_fabricate_a_route(self):
        arena,sdk,robot=self.fixture()
        graph=sdk._prepare_chapter4(None,None)
        graph[1][0].clear();graph[1][1].clear()
        self.assertEqual(remaining_route(sdk,robot,(4.,0.),arena),[])

    def test_direct_visible_goal_keeps_exact_endpoint(self):
        arena,sdk,robot=self.fixture()
        self.assertEqual(remaining_route(sdk,robot,(.2,0.),arena),[(0.,0.),(.2,0.)])

    def test_exit_waypoint_preserves_actual_start_goal_and_robot_state(self):
        arena,sdk,robot=self.fixture();before=dict(robot)
        route=route_via_exit(sdk,robot,(4.,0.),arena,(0.,1.5))
        self.assertEqual(robot,before)
        self.assertEqual(route,[(0.,0.),(0.,1.5),(4.,1.5),(4.,0.)])
        self.assertEqual(route_via_exit(sdk,robot,(4.,0.),arena,(2.,0.)),[])

    def test_nearby_corner_is_retained_when_skipping_it_cuts_a_wall(self):
        start=(0.,0.);corner=(.2,0.);next_corner=(.2,2.);goal=(2.,2.)
        allowed={frozenset((start,corner)),frozenset((corner,next_corner)),
                 frozenset((next_corner,goal))}
        graph=([corner,next_corner],[[(1,2.)],[(0,2.)]],
               lambda a,b,*args:frozenset((tuple(a),tuple(b))) in allowed,
               lambda p,keep=False:{} if keep else set())
        sdk=SimpleNamespace(_prepare_chapter4=lambda *args:graph)
        route=remaining_route(sdk,dict(x=0.,y=0.,team='red'),goal,{'terrain':[]})
        self.assertEqual(route,[start,corner,next_corner,goal])


    def test_graph_selection_respects_actual_folded_envelope(self):
        seen=[]
        graph=([],[],lambda *args:True,lambda point,keep=False:{} if keep else set())
        sdk=SimpleNamespace(_prepare_chapter4=lambda arena,team,folded:seen.append(folded) or graph)
        robot=dict(x=0.,y=0.,team='red',transform_progress=0.)
        self.assertEqual(remaining_route(sdk,robot,(1.,0.),{'terrain':[]}),[(0.,0.),(1.,0.)])
        robot['transform_progress']=1.
        remaining_route(sdk,robot,(1.,0.),{'terrain':[]})
        self.assertEqual(seen,[False,True])

if __name__=='__main__':unittest.main()
