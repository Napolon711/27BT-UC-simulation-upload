#!/usr/bin/env python3
"""Verify tunnel physics and subsequent asynchronous ROS completion feedback.

Reported feedback delays are replay sample gaps, not precise transport latency.
"""
import json
import math
import sys
from pathlib import Path


def validate(data, team='red', feedback_window_s=1.):
    assert math.isfinite(feedback_window_s) and feedback_window_s > 0

    def canonical(robot):
        x, y = robot['x'], 15-robot['y']
        return (x, y) if team == 'red' else (28-x, 15-y)

    samples = []
    for frame in data['frames']:
        robot = next(r for r in frame['robots'] if r['id'] == team+'-7')
        assert robot['model_slot'] == 2773, 'sentry must remain folding mecanum'
        decision = frame.get('sentry_decision', {})
        if decision:
            assert decision['source'] == 0, 'only fallback may execute'
        samples.append((frame['time'], robot, decision, canonical(robot)))
    folded = next(row for row in samples if row[1]['transform_progress'] >= .999)
    # Actual axis traversal at three positions, not merely entering a box.
    passed = []
    for gate in (3., 2.15, 1.15):
        row = next(row for row in samples if row[0] > folded[0] and
                   abs(row[3][0]-9.32) < .15 and row[3][1] <= gate)
        assert row[1]['transform_progress'] >= .999 and row[1]['upright'] > .9
        passed.append(row)
    end = next(row for row in samples if row[0] > passed[-1][0] and
               row[1]['transform_progress'] <= .001)
    error = math.hypot(end[3][0]-9.32, end[3][1]-1.)
    assert error < .12, 'unfold only near exit'
    assert end[0]-folded[0] < 25
    # Physical completion precedes PTY -> ROS -> BT -> replay delivery. Require
    # acknowledgment within the configured fold feedback freshness window,
    # rather than incorrectly requiring the same 5 Hz replay sample.
    completed = next((row for row in samples if
                      end[0] <= row[0] <= end[0]+feedback_window_s and row[2] and
                      row[2]['obs'][13] == 2 and row[2]['safe']['tunnel'] == -1), None)
    assert completed is not None, 'missing timely ROS tunnel completion feedback'
    return dict(team=team, model=2773, folded_s=folded[0],
                gate_times_s=[row[0] for row in passed], unfolded_s=end[0],
                completion_feedback_s=completed[0],
                feedback_delay_s=completed[0]-end[0],
                feedback_window_s=feedback_window_s, exit_error_m=error,
                cross_and_unfold_s=end[0]-folded[0], **{'pass': True})


def main():
    import yaml
    folder = Path(sys.argv[1])
    team = sys.argv[2] if len(sys.argv) > 2 else 'red'
    config = yaml.safe_load((folder/'decision.sim.yaml').read_text())
    result = validate(json.loads((folder/'replay.json').read_text()), team,
                      float(config['safety']['fold_stale_ms'])/1000.)
    (folder/'tunnel_validation.json').write_text(json.dumps(result, indent=2))
    print(json.dumps(result))


if __name__ == '__main__':
    main()
