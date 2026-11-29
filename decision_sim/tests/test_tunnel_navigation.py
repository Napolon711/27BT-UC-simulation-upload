import sys
import math
import unittest
from pathlib import Path
from types import SimpleNamespace
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import arena_ros_bridge as bridge

class TunnelNavigationTest(unittest.TestCase):
    def setUp(self):
        self.planner_calls=0
        def prepare(*args):
            self.planner_calls+=1
            return ([],[],lambda *args:True,lambda p,keep=False:{} if keep else set())
        bridge.sdk=SimpleNamespace(_prepare_chapter4=prepare)
        self.nav=bridge.NavController(bridge.FrameMap('red'))
    def robot(self,x,y,vx=0.,vy=0.):return dict(x=x,y=15-y,vx=vx,vy=vy,team='red')
    def test_crossing_survives_leaving_entry_band(self):
        self.nav.update((9.32,1.),(9.32,3.5),self.robot(9.32,3.5),{},straight=True,precise=True,revision=1)
        vx,vy=self.nav.update((9.32,1.),(9.32,3.1),self.robot(9.32,3.1),{},straight=False,precise=True,revision=1)
        self.assertTrue(self.nav.straight)
        self.assertEqual(self.nav.plan_arena,[(9.32,11.9),(9.32,14.)])
        self.assertAlmostEqual(vx,0.)
        self.assertGreater(vy,0.) # Arena +y is referee -y, toward exit.
    def test_cancel_and_same_goal_reset_path(self):
        self.nav.update((9.32,1.),(9.32,3.5),self.robot(9.32,3.5),{},straight=True,revision=1)
        self.nav.update(None,(8.,5.),self.robot(8.,5.),{},revision=2)
        self.nav.update((9.32,1.),(8.,5.),self.robot(8.,5.),{},straight=False,revision=3)
        self.assertFalse(self.nav.straight)
        self.assertGreater(self.planner_calls,0)
    def test_velocity_cap_and_published_path_share_the_actual_first_leg(self):
        nav=bridge.NavController(bridge.FrameMap('red'),arrive_m=.08,max_speed=1.)
        vx,vy=nav.update((.4,0.),(0.,0.),self.robot(0.,0.),{})
        self.assertAlmostEqual(vx,.48)
        self.assertAlmostEqual(vy,0.)
        self.assertEqual(nav.plan_arena,[(0.,15.),(.4,15.)])
        vx,vy=nav.update((2.,2.),(0.,0.),self.robot(0.,0.),{},revision=1)
        self.assertAlmostEqual(math.hypot(vx,vy),1.)
        first,last=nav.plan_arena
        self.assertAlmostEqual(vx/(last[0]-first[0]),vy/(last[1]-first[1]))

    def test_alignment_requires_precision_and_stop(self):
        self.nav.update((9.32,1.),(9.55,1.1),self.robot(9.55,1.1),{},precise=True,revision=1)
        self.assertEqual(self.nav.state,1) # Old 35cm success would incorrectly pass here.
        self.nav.update((9.32,1.),(9.32,1.01),self.robot(9.32,1.01,vy=.3),{},precise=True,revision=1)
        self.assertEqual(self.nav.state,1)
        self.nav.update((9.32,1.),(9.32,1.01),self.robot(9.32,1.01),{},precise=True,revision=1)
        self.assertEqual(self.nav.state,2)
        self.assertEqual(self.nav.update((9.32,1.),(9.32,1.09),self.robot(9.32,1.09),{},precise=True,revision=1),(0.,0.))

    def test_zero_pty_yaw_rate_is_explicit_and_si_velocity_is_scaled_once(self):
        serial=SimpleNamespace(velocity=lambda:(1.,-.5,0.),mode=1)
        sentry=dict(speed_reference_mps=4.,crouched=False)
        action,received=bridge.serial_chassis_action(serial,sentry,bridge.FrameMap('red'))
        self.assertEqual(action['yaw_rate'],0.)
        self.assertEqual(action['move'],[.25,.125])
        self.assertEqual(received,[1.,-.5,0.])
        sentry['crouched']=True
        action,_=bridge.serial_chassis_action(serial,sentry,bridge.FrameMap('red'))
        self.assertEqual(action['move'],[.5,.25])
        serial.velocity=lambda:(0.,0.,.7)
        action,_=bridge.serial_chassis_action(serial,sentry,bridge.FrameMap('red'))
        self.assertEqual(action['yaw_rate'],-.7)
        serial.mode=0
        action,_=bridge.serial_chassis_action(serial,sentry,bridge.FrameMap('red'))
        self.assertEqual(action,dict(move=[0.,0.],yaw_rate=0.))

    def test_entry_center_exit_legs_use_exact_configured_corridor_goals(self):
        monitor=bridge.TunnelMonitor([dict(name='road',center=[9.32,2.15],
            align=[dict(p=[9.32,3.5]),dict(p=[9.32,1.])],
            corners=[[8.82,1.],[9.82,1.],[9.82,3.5],[8.82,3.5]])])
        self.assertTrue(monitor.is_alignment((9.32,2.15)))
        self.assertEqual(monitor.crossing(9.32,3.5,9.32,2.15),'road')
        self.assertEqual(monitor.crossing(9.32,2.15,9.32,1.),'road')
        self.assertEqual(monitor.crossing(9.32,1.,9.32,2.15),'road')
        self.assertEqual(monitor.crossing(9.32,2.15,9.32,3.5),'road')
        self.assertIsNone(monitor.crossing(9.32,6.,9.32,2.15))
        self.assertIsNone(monitor.crossing(8.8,3.5,9.32,2.15))
        self.assertIsNone(monitor.crossing(9.32,3.5,11.,2.15))

    def test_corridor_lateral_alignment_precedes_forward_motion(self):
        corridor=('near',(12.5,1.54),(15.37,1.54),(16.5,1.54),(1.,0.),4.)
        vx,vy=self.nav.update((15.37,1.54),(12.46,1.486),self.robot(12.46,1.486),{},
                              straight=True,precise=True,revision=1,corridor=corridor)
        self.assertAlmostEqual(vx,0.)
        self.assertLess(vy,0.) # Referee +y correction is Arena -y.
        self.assertGreaterEqual(abs(vy),.22)
        vx,vy=self.nav.update((15.37,1.54),(12.46,1.535),self.robot(12.46,1.535),{},
                              straight=False,precise=True,revision=1,corridor=corridor)
        self.assertGreater(vx,.7)
        self.assertLess(abs(vy),.03)
        self.assertLessEqual(math.hypot(vx,vy),.8)

    def test_entry_arrival_requires_lateral_alignment_and_actual_stop(self):
        corridor=('near',(12.5,1.54),(15.37,1.54),(16.5,1.54),(1.,0.),4.)
        self.nav.update((12.5,1.54),(12.46,1.486),self.robot(12.46,1.486),{},
                        precise=True,revision=1,corridor=corridor)
        self.assertEqual(self.nav.state,1)
        self.nav.update((12.5,1.54),(12.49,1.535),self.robot(12.49,1.535),{},
                        precise=True,revision=1,corridor=corridor)
        self.assertEqual(self.nav.state,2)

    def test_lateral_effort_recovers_static_stall_and_damps_real_motion(self):
        corridor=('road',(18.68,11.5),(18.68,12.85),(18.68,14.),(0.,1.),2.5)
        robot=self.robot(18.704,12.332)
        initial=self.nav.update((18.68,12.85),(18.704,12.332),robot,{},straight=True,
            precise=True,revision=1,corridor=corridor)
        for _ in range(70):
            recovered=self.nav.update((18.68,12.85),(18.704,12.332),robot,{},straight=True,
                precise=True,revision=1,corridor=corridor)
        self.assertGreater(abs(recovered[0]),abs(initial[0])+.15)
        self.assertLessEqual(math.hypot(*recovered),.8)
        # Measured motion toward the axis reduces force before overshoot.
        robot['vx']=-.3
        damped=self.nav.update((18.68,12.85),(18.704,12.332),robot,{},straight=True,
            precise=True,revision=1,corridor=corridor)
        self.assertGreater(damped[0],recovered[0])
        self.nav.update((18.68,12.85),(18.681,12.332),self.robot(18.681,12.332),{},
            straight=True,precise=True,revision=1,corridor=corridor)
        self.assertEqual(self.nav.lateral_integral,0.)

    def test_longitudinal_feedback_overcomes_ramp_stall_and_stops_at_goal(self):
        corridor=('road',(9.32,3.5),(9.32,2.15),(9.32,1.),(0.,-1.),2.5)
        robot=self.robot(9.32,2.6)
        first=self.nav.update((9.32,2.15),(9.32,2.6),robot,{},straight=True,
                              precise=True,revision=1,corridor=corridor)
        for _ in range(30):
            effort=self.nav.update((9.32,2.15),(9.32,2.6),robot,{},straight=True,
                                   precise=True,revision=1,corridor=corridor)
        self.assertGreater(effort[1],first[1])
        self.assertAlmostEqual(effort[1],.8)
        self.assertEqual(self.nav.update((9.32,2.15),(9.32,2.15),self.robot(9.32,2.15),{},
                         straight=True,precise=True,revision=1,corridor=corridor),(0.,0.))
        self.assertEqual(self.nav.state,2)

if __name__=='__main__':unittest.main()
