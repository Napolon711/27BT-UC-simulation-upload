import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
from check_tunnel_replay import validate


class TunnelReplayTest(unittest.TestCase):
    def replay(self, ack_time=None):
        frames = []
        for time, y, progress in ((0., 3.5, 1.), (.2, 3., 1.),
                                  (.4, 2., 1.), (.6, 1.1, 1.), (.8, 1., 0.)):
            frames.append(self.frame(time, y, progress, False))
        if ack_time is not None:
            frames.append(self.frame(ack_time, 1., 0., True))
        return {'frames': frames}

    def frame(self, time, y, progress, complete):
        obs = [0]*14
        obs[13] = 2 if complete else 0
        return dict(time=time, robots=[dict(id='red-7', x=9.32, y=15-y,
                    model_slot=2773, transform_progress=progress, upright=1.)],
                    sentry_decision=dict(source=0, obs=obs,
                                         safe={'tunnel': -1 if complete else 0}))

    def test_next_replay_frame_can_acknowledge_physical_completion(self):
        result = validate(self.replay(1.))
        self.assertAlmostEqual(result['feedback_delay_s'], .2)

    def test_missing_completion_feedback_fails(self):
        with self.assertRaisesRegex(AssertionError, 'completion feedback'):
            validate(self.replay())

    def test_late_feedback_still_fails(self):
        with self.assertRaisesRegex(AssertionError, 'completion feedback'):
            validate(self.replay(2.))


if __name__ == '__main__':
    unittest.main()
