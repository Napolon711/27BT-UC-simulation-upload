"""Scan route coverage and engine-confirmed terrain crossings.

Usage: python3 tools/traj_scan.py runs/popval/game*/match_result.json ...
Reports per robot: distance, upright highland dwell, step-climb events, route
waypoints, frozen-20s windows and terrain-buff events. Proximity is not a pass.
"""
from collections import Counter
import glob
import json
import math
import sys

HIGHLAND = (
    (11.9602, 12.351), (9.99, 9.5271), (9.99, 5.071),
    (10.455, 4.007), (10.455, 3.305), (10.0174, 2.649),
    (16.0398, 2.649), (18.01, 5.4729), (18.01, 9.929),
    (17.545, 10.993), (17.545, 11.695), (17.9826, 12.351),
)


def inside_highland(x, y):
    inside = False
    j = len(HIGHLAND) - 1
    for i, (xi, yi) in enumerate(HIGHLAND):
        xj, yj = HIGHLAND[j]
        if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
            inside = not inside
        j = i
    return inside


def scan(path):
    d = json.load(open(path, encoding='utf-8'))
    traj = d.get('traj', [])
    stats = {}
    for snap in traj:
        for rid, r in snap['robots'].items():
            s = stats.setdefault(rid, {'dist': 0.0, 'last': None, 'zmax': 0.0,
                                       'stable_highland': 0, 'x': [], 'y': [],
                                       'waypoints': set(), 'crossings': Counter(),
                                       'step_climbs': 0})
            s['zmax'] = max(s['zmax'], r['z'])
            if (inside_highland(r['x'], r['y'])
                    and r.get('upright', 0.0) > 0.85
                    and r.get('grounded', False)
                    and not r.get('tipped', False)):
                s['stable_highland'] += 1
            if r.get('wp') is not None:
                s['waypoints'].add(r['wp'])
            if s['last']:
                s['dist'] += math.hypot(r['x'] - s['last'][0], r['y'] - s['last'][1])
            s['last'] = (r['x'], r['y'])
            s['x'].append(r['x'])
            s['y'].append(r['y'])
    for event in d.get('events', []):
        rid = event.get('robot')
        if not rid:
            continue
        s = stats.setdefault(rid, {'dist': 0.0, 'last': None, 'zmax': 0.0,
                                   'stable_highland': 0, 'x': [], 'y': [],
                                   'waypoints': set(), 'crossings': Counter(),
                                   'step_climbs': 0})
        if event.get('type') == 'terrain_buff':
            s['crossings'][event.get('kind', 'unknown')] += 1
        elif event.get('type') == 'step_climb':
            s['step_climbs'] += 1
    out = {'file': path, 'winner': d.get('winner'), 'score': {t: d.get('teams', {}).get(t, {}).get('score') for t in ('red', 'blue')},
           'policy_errors': d.get('policy_errors'), 'robots': {}}
    for rid, s in sorted(stats.items()):
        xs, ys = s['x'], s['y']
        frozen = sum(1 for i in range(0, max(len(xs) - 20, 0))
                     if math.hypot(xs[i + 20] - xs[i], ys[i + 20] - ys[i]) < 0.2)
        out['robots'][rid] = dict(
            dist=round(s['dist'], 1), stable_highland_s=s['stable_highland'],
            step_climbs=s['step_climbs'], route_waypoints=len(s['waypoints']),
            crossings=dict(s['crossings']), frozen_20s=frozen,
            zmax=round(s['zmax'], 2), n=len(xs))
    ev = d.get('events', [])
    out['shots'] = {t: sum(1 for e in ev if e.get('type') == 'shot' and e.get('team') == t)
                    for t in ('red', 'blue')}
    return out


def main():
    paths = []
    for a in sys.argv[1:]:
        paths += sorted(glob.glob(a)) if any(c in a for c in '*?[') else [a]
    for p in paths:
        r = scan(p)
        print(f"\n== {p.split('/')[-2]}: winner={r['winner']} score={r['score']} "
              f"err={r['policy_errors']} shots={r['shots']}")
        for rid, s in r['robots'].items():
            tunnels = {k: v for k, v in s['crossings'].items()
                       if k in ('tunnel_through', 'tunnel_over')}
            print(f"  {rid:7s} dist={s['dist']:6.1f} highland={s['stable_highland_s']:3d}s "
                  f"steps={s['step_climbs']:2d} wp={s['route_waypoints']:2d} "
                  f"frozen20={s['frozen_20s']:3d} tunnels={tunnels or '-'} "
                  f"crossings={s['crossings'] or '-'}")


if __name__ == '__main__':
    main()
