"""Post-process an exported strategy without discarding source route timing.

The strategy template now exports each stop's original timing and uses it to
resynchronize late routes. Dwell capping remains an optional experiment only.

Usage: python3 tools/postprocess_export.py tdt2027/strategy.py [--dwell-cap 10]
"""
import argparse
import re
from pathlib import Path

TIMEOUT_PATCH = """        if err < HOLD_RADIUS:
            if mem['arrived'] is None:
                mem['arrived'] = now
            if now - mem['arrived'] >= dwell:
                mem['wp'] = (mem['wp'] + 1) % len(route)
                mem['arrived'] = None
            # dwelling: no goal -> the driver brakes
        else:
            mem['arrived'] = None
            fields['goal'] = (gx, gy)"""

TIMEOUT_REPL = """        if mem.get('wp_t') is None:
            mem['wp_t'] = now
        if err >= HOLD_RADIUS and now - mem['wp_t'] > WAYPOINT_TIMEOUT_S:
            mem['wp'] = (mem['wp'] + 1) % len(route)   # skip the stalled leg
            mem['wp_t'] = now
            gx, gy, dwell = route[mem['wp'] % len(route)]
            err = math.hypot(gx - robot['x'], (15.0 - robot['y']) - gy)
        if err < HOLD_RADIUS:
            if mem['arrived'] is None:
                mem['arrived'] = now
            if now - mem['arrived'] >= dwell:
                mem['wp'] = (mem['wp'] + 1) % len(route)
                mem['arrived'] = None
                mem['wp_t'] = now
        else:
            mem['arrived'] = None
            fields['goal'] = (gx, gy)"""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('path')
    ap.add_argument('--dwell-cap', type=float, default=None,
                    help='optional maximum waypoint dwell; default preserves the source route')
    ap.add_argument('--timeout', type=float, default=45.0)
    a = ap.parse_args()
    p = Path(a.path)
    src = p.read_text(encoding='utf-8')

    if 'WAYPOINT_TIMEOUT_S' not in src:
        assert TIMEOUT_PATCH in src, 'waypoint block not found'
        src = src.replace(TIMEOUT_PATCH, TIMEOUT_REPL, 1)
        src = src.replace('HOLD_RADIUS', 'WAYPOINT_TIMEOUT_S = %.1f\nHOLD_RADIUS' % a.timeout, 1)

    def cap(m):
        inner = m.group(0)
        return re.sub(r'(\d+(?:\.\d+)?)\]', '%g]' % a.dwell_cap if False else
                      lambda mm: str(min(float(mm.group(1)), a.dwell_cap)) + ']', inner)

    # cap only the dwell literal: third element of each [x, y, dwell] triple
    def cap_routes(m):
        block = m.group(0)
        return re.sub(r"(\[[0-9.\s,]+\])",
                      lambda t: re.sub(r",\s*(\d+(?:\.\d+)?)\]",
                                       lambda d: ", %g]" % min(float(d.group(1)), a.dwell_cap),
                                       t.group(0)), block)

    if a.dwell_cap is not None:
        src = re.sub(r"ROUTES = \{[^=]+\}\n", cap_routes, src, count=1)
    p.write_text(src, encoding='utf-8')
    dwell = 'source values' if a.dwell_cap is None else f'cap {a.dwell_cap}s'
    print(f'postprocessed {p}: dwell {dwell}, waypoint timeout {a.timeout}s')


if __name__ == '__main__':
    main()
