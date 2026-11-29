"""Offline interface checks only: never start ROS, Arena or a simulation."""
import ast
from pathlib import Path
import struct
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'tools/executor_sim'))
import protocol
from lower_machine import LowerMachine, official_outpost_control
from adapter import OwnMap


class ProtocolTests(unittest.TestCase):
    def test_control_uses_official_position_and_changes_with_perspective(self):
        ref=dict(positions=dict(red_outpost=dict(controller='red',control='full'),
                                blue_outpost=dict(controller='blue',control='temporary')))
        self.assertEqual([official_outpost_control(ref,s,'red') for s in ('red','blue')],[0,2])
        self.assertEqual([official_outpost_control(ref,s,'blue') for s in ('red','blue')],[2,1])
        ref['positions']['red_outpost']['control']='unknown'
        with self.assertRaises(ValueError):official_outpost_control(ref,'red','red')

    def test_only_real_destruction_event_updates_latched_wire_event(self):
        records=[];lower=LowerMachine('red',lambda *row: records.append(row))
        try:
            lower.observe_referee_events([dict(type='damage',id='1:0',team='blue',hp=0)])
            self.assertEqual(lower.latest_event,(0,0,0))
            event=dict(type='outpost_destroyed',id='2:0',team='blue')
            lower.observe_referee_events([event]);lower.observe_referee_events([event])
            self.assertEqual(lower.latest_event,(2,111,0))
            self.assertEqual(len(records),1)
            lower.observe_referee_events([dict(type='outpost_destroyed',id='3:0',team='red')])
            self.assertEqual(lower.latest_event,(2,11,0))
            lower.reset_for_new_match()
            self.assertEqual(lower.latest_event,(0,0,0))
            self.assertFalse(lower.referee_event_ids)
        finally:lower.close()

    def test_red_blue_own_map_matches_same_decision_pose(self):
        red = OwnMap('red')
        blue = OwnMap('blue')
        red_pose = red.to_nav_xy(1.55, 6.15)
        blue_pose = blue.to_nav_xy(26.45, 8.85)
        self.assertEqual(red_pose, (1.55, 8.85))
        for actual, expected in zip(blue_pose, red_pose):
            self.assertAlmostEqual(actual, expected, places=9)
        for actual, expected in zip(red.nav_to_arena_xy(*red_pose), (1.55, 6.15)):
            self.assertAlmostEqual(actual, expected, places=9)
        for actual, expected in zip(blue.nav_to_arena_xy(*blue_pose), (26.45, 8.85)):
            self.assertAlmostEqual(actual, expected, places=9)

    def test_pinned_layout_matches_independent_production_fixture(self):
        source = Path('/home/chengdong/27BT-UC/src/ros2_libxr/test/bridge_integration_test.py')
        tree = ast.parse(source.read_text())
        fixture = next(ast.literal_eval(n.value) for n in tree.body if isinstance(n, ast.Assign)
            and any(isinstance(t,ast.Name) and t.id == 'WIRE_FIELDS' for t in n.targets))
        self.assertEqual(protocol.FIELDS, [[n,f] for n,f,_ in fixture])
        payload = protocol.pack_summary(dict(referee_alive=1, game_progress=4,
            current_state=3, exchanged_blood_times=513))
        self.assertEqual(len(payload), 310)
        self.assertEqual(struct.unpack_from('<H', payload, 13)[0], 513)

    def test_fragmentation_crc_recovery_and_timestamp_wrap(self):
        packet = protocol.encode('sentry_ref', protocol.pack_summary({}), (1 << 48)+10)
        parser = protocol.Parser()
        damaged = bytearray(packet); damaged[-1] ^= 1
        frames = []
        for byte in b'noise'+damaged+packet:
            frames.extend(parser.feed(bytes([byte])))
        self.assertEqual(frames, [(protocol.topic_crc('sentry_ref'), protocol.pack_summary({}))])
        self.assertEqual(int.from_bytes(packet[8:14], 'little'), 10)

    def test_ack_requires_engine_acceptance_not_serial_reception(self):
        lower = LowerMachine('red', lambda *args: None)
        try:
            robot = dict(pending_ammo=[], pending_heal=None, ammo=10)
            self.assertEqual(lower.action(robot), {'crouch': False})
            lower.targets['sentry_remote_buy_hp_times'] = 1
            self.assertTrue(lower.action(robot)['remote_heal'])
            lower.observe_acceptance(robot)
            self.assertEqual(lower.counts['hp'], 0)
            lower.action(robot)
            lower.observe_acceptance(dict(robot, pending_heal=7.))
            self.assertEqual(lower.counts['hp'], 1)
            self.assertNotIn('remote_heal', lower.action(dict(robot, pending_heal=7.)))
        finally:
            lower.close()


if __name__ == '__main__':
    unittest.main()
