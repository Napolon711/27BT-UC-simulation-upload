import copy
import sys
import unittest
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from check_tunnel_suite import roof_for,validate
from run_tunnel_suite import preparation_route


class TunnelSuiteTest(unittest.TestCase):
    def fixture(self):
        roof=dict(id='test_tunnel_roof',centre=[2.,1.],half_axis=.175,
                  half_width=.5,axis=[1.,0.],lateral=[0.,1.])
        case=dict(routing_constraint='sentry-no-bumps-v1',navigation_interface='ros-nav-goal-cmd-vel-v1',
                  navigation_clearance_radius_m=.47,decision_frame='referee_field',
                  navigation_frame='spawn-relative-v1',team='red',
                  nav_to_field=dict(enabled=True,dx=0.,dy=0.,dyaw_deg=0.),
                  preparation_route=[dict(goal=[1.,1.],actual_pose=[1.,1.],reached_s=-.1)],
                  roof=roof,test_start_s=0.,entry=[1.55,1.],staging=[1.,1.],exit=[3.,1.],
                  target_xy=[3.,1.],
                  center=[2.,1.],goal_events=[dict(time_s=t,xy=p,frame_id='map') for t,p in
                                            [(0.,[1.55,1.]),(.1,[2.,1.]),(.2,[3.,1.])]],
                  vehicle_width_m=.592,exit_region_code=2,input_count=30,
                  serial_at_test_start={},serial_rx={'chassis_data':50,'fold_cmd':2},
                  tunnel_name='fixture',direction='forward')
        rows=[]
        for i in range(81):
            x=1. if i<10 else min(3.,1.+(i-10)*.04)
            progress=0. if i<2 or i>=65 else 1.
            trace=dict(source=0,seq=i,obs=[0.]*14,safe={'tunnel':0})
            if i>=68:trace['obs'][13]=2;trace['safe']['tunnel']=-1
            rows.append(dict(time=i*.05,position=[x,1.],model=2773,
                             transform_progress=progress,upright=1.,tipped=False,
                             speed=0. if x==3. else .8,trace=trace,bumps_clearance_m=1.,
                             swept_bumps_clearance_m=1.,nav_state=2 if x==3. else 1))
            rows[-1]['navigation_swept_bumps_clearance_m']=1.
        return rows,case

    def test_physical_pass_and_delayed_ros_ack(self):
        rows,case=self.fixture()
        result=validate(rows,case)
        self.assertTrue(result['passed'])
        self.assertAlmostEqual(result['feedback_delay_s'],.15)

    def test_validator_checks_nonidentity_nav_goals_and_rejects_reversed_composition(self):
        import math
        for team in ('red','blue'):
            rows,case=self.fixture()
            case['team']=team
            case['nav_to_field'].update(dx=2.61,dy=1.52,dyaw_deg=23.)
            a=math.radians(23.);c,s=math.cos(a),math.sin(a)
            for goal in case['goal_events']:
                x,y=goal['xy']
                if team=='blue':x,y=28-x,15-y
                x,y=x-2.61,y-1.52
                goal['xy']=[c*x+s*y,-s*x+c*y]
            self.assertTrue(validate(rows,case)['passed'])
            case['nav_to_field']['dx']+=.5
            with self.assertRaisesRegex(AssertionError,'entry/center/exit'):validate(rows,case)

    def test_region_change_without_roof_crossing_is_rejected(self):
        rows,case=self.fixture()
        for row in rows:row['position'][1]=2.
        with self.assertRaisesRegex(AssertionError,'staging|axis'):
            validate(rows,case)

    def test_preparation_touching_bumps_invalidates_the_pass(self):
        rows,case=self.fixture();rows[0]['bumps_clearance_m']=-.01
        with self.assertRaisesRegex(AssertionError,'bumps'):
            validate(rows,case)

    def test_between_sample_bumps_contact_invalidates_pass(self):
        rows,case=self.fixture();rows[10]['swept_bumps_clearance_m']=-.001
        with self.assertRaisesRegex(AssertionError,'swept'):
            validate(rows,case)

    def test_navigation_clearance_circle_is_checked_beyond_actual_footprint(self):
        rows,case=self.fixture();rows[10]['navigation_swept_bumps_clearance_m']=-.001
        with self.assertRaisesRegex(AssertionError,'clearance circle'):
            validate(rows,case)

    def test_preparation_uses_tunnel_alignments_to_cross_regions(self):
        tunnels=[dict(name='road',align=[dict(region='own_low',p=[9.,3.]),dict(region='mid',p=[9.,1.])]),
                 dict(name='near',align=[dict(region='mid',p=[12.,1.]),dict(region='enemy_low',p=[16.,1.])])]
        route=preparation_route(tunnels,'enemy_low','red')
        self.assertEqual([r['tunnel'] for r in route],['road','road','road','near','near','near'])
        self.assertEqual([r['side'] for r in route],['entry','exit','exit_clear','entry','exit','exit_clear'])
        self.assertEqual(route[-1]['goal'],[16.55,1.])
        self.assertEqual(preparation_route(tunnels,'own_low','red'),[])
        blue=preparation_route(tunnels,'mid','blue')
        for a,b in zip(blue,preparation_route(tunnels,'mid','red')):
            self.assertAlmostEqual(a['goal'][0]+b['goal'][0],28.)
            self.assertAlmostEqual(a['goal'][1]+b['goal'][1],15.)
        with self.assertRaisesRegex(ValueError,'no legal tunnel route'):
            preparation_route(tunnels,'enemy_high','red')

    def test_missing_pty_fold_traffic_is_rejected(self):
        rows,case=self.fixture();case['serial_rx']['fold_cmd']=1
        with self.assertRaisesRegex(AssertionError,'PTY'):
            validate(rows,case)

    def test_post_exit_navigation_failure_is_rejected(self):
        rows,case=self.fixture();rows[-1]['nav_state']=3
        with self.assertRaisesRegex(AssertionError,'after tunnel exit'):
            validate(rows,case)

    def test_missing_or_out_of_order_center_goal_is_rejected(self):
        rows,case=self.fixture();case['goal_events'].pop(1)
        with self.assertRaisesRegex(AssertionError,'entry/center/exit'):
            validate(rows,case)
        rows,case=self.fixture();case['goal_events'][1:]=case['goal_events'][1:][::-1]
        with self.assertRaisesRegex(AssertionError,'entry/center/exit'):
            validate(rows,case)

    def test_unfolding_under_roof_is_rejected(self):
        rows,case=self.fixture();rows[35]['transform_progress']=0.
        with self.assertRaisesRegex(AssertionError,'roof|unsafe|exit'):
            validate(rows,case)

    def test_physical_roof_centre_includes_half_extents_before_rotation(self):
        arena={'obstacles':[dict(id='red_near_tunnel_roof',x=14.54,y=13.285,
                                w=.76,h=.35,rotation=1.5707963267948966)]}
        roof=roof_for(arena,[12.5,1.54],[16.5,1.54])
        self.assertAlmostEqual(roof['centre'][0],14.92)
        self.assertAlmostEqual(roof['centre'][1],1.54)
        self.assertAlmostEqual(roof['half_axis'],.175)
        self.assertAlmostEqual(roof['half_width'],.38)


if __name__=='__main__':unittest.main()
