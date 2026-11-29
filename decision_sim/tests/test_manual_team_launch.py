import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from arena_serial import ArenaSerial


class ManualTeamLaunchTest(unittest.TestCase):
    def test_bridge_and_serial_sender_use_the_same_operator_team(self):
        for team, robot_id, enemy in [('red', 7, 'blue'), ('blue', 107, 'red')]:
            with self.subTest(team=team), tempfile.TemporaryDirectory() as folder:
                with patch('arena_serial.subprocess.Popen') as spawn, \
                     patch('arena_serial.atexit.register'):
                    serial = ArenaSerial(team, Path(folder) / 'serial.log')
                    try:
                        command = spawn.call_args.args[0]
                        self.assertIn(f'own_team:={team}', command)
                        self.assertEqual(serial.robot_id, robot_id)
                        self.assertEqual(serial.enemy, enemy)
                        self.assertEqual(sum(arg.startswith('own_team:=') for arg in command), 1)
                    finally:
                        serial.close()

    def test_unknown_or_automatic_identity_never_spawns_a_bridge(self):
        with patch('arena_serial.subprocess.Popen') as spawn:
            for team in ('auto', '', None):
                with self.subTest(team=team), self.assertRaises(ValueError):
                    ArenaSerial(team, '/dev/null')
            spawn.assert_not_called()


if __name__ == '__main__':
    unittest.main()
