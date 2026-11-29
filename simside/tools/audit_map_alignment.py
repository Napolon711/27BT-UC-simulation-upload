#!/usr/bin/env python3
"""Read-only comparison of vehicle tactical geometry and live Arena physics map."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import yaml
from check_tunnel_suite import roof_for

ROOT=Path(__file__).resolve().parents[1]
BUNDLE_ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(BUNDLE_ROOT))
from simulation_paths import ARENA_ROOT  # noqa: E402
DECISION=Path(os.environ.get('DECISION_ROOT',BUNDLE_ROOT/'external-decision')).resolve()
ARENA=ARENA_ROOT

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    config_path=DECISION/'src/sentry_decide/config/decision.yaml'
    config=yaml.safe_load(config_path.read_text())
    canonical=yaml.safe_load((ROOT/'docs/field/referee_geometry.yaml').read_text())
    sys.path.insert(0,str(ARENA))
    from rmuc_arena.engine import Match
    with Match(seed=61101,duration=1,map_name='rmuc2027') as match:
        snapshot=match.snapshot()
    arena=snapshot['arena']
    tunnels=[]
    for index,t in enumerate(config['tunnels']):
        entry,exit=[a['p'] for a in t['align']]
        roof=roof_for(arena,entry,exit)
        offset=[t['center'][i]-roof['centre'][i] for i in range(2)]
        tunnels.append(dict(index=index,name=t['name'],entry=entry,exit=exit,roof=roof,
            configured_center=t['center'],center_offset_m=math.hypot(*offset),
            lateral_center_offset_m=abs(sum(offset[i]*roof['lateral'][i] for i in range(2)))))
    from matplotlib.path import Path as PolygonPath
    home=next(p for p in config['points'] if p['zone']=='home')
    supply=next(z for z in arena['zones'] if z['id']=='red_supply')
    home_inside=bool(PolygonPath([(x,15-y) for x,y in supply['polygon']]).contains_point((home['x'],home['y'])))
    outposts=[]
    for point,team in zip(config['outposts'],('red','blue')):
        z=next(z for z in arena['zones'] if z['id']==team+'_outpost')
        physical=[z['x'],15-z['y']]
        outposts.append(dict(team=team,configured=point,physical=physical,error_m=math.dist(point,physical)))
    terrain=next(t for t in arena['terrain'] if t['id']=='central_highland')
    report=dict(engine_hash=snapshot['engine_hash'],rules_hash=snapshot['rules_hash'],
        config_sha256=hashlib.sha256(config_path.read_bytes()).hexdigest(),
        field_size_m=[arena['width'],arena['height']],arena_to_referee='(x,15-y), independent of own team',
        canonical_equal={k:config[k]==canonical[k] for k in ('points','tunnels','outposts','high_ground')},
        point_count=len(config['points']),home=home,home_inside_physical_supply=home_inside,
        outposts=outposts,tunnels=tunnels,tactical_high_ground=config['high_ground'],
        physical_central_highland=[(x,15-y) for x,y in terrain['polygon']],
        limitations=['Tactical areas are not collision polygons.',
            'Configured tunnel center is a reference, not necessarily the roof or folding-area centroid.',
            'Axis alignment does not prove clearance, reachability or complete physical passage.',
            'Vehicle nav-to-field calibration remains disabled until measured.'])
    (args.output/'alignment.json').write_text(json.dumps(report,indent=2))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon
    fig,ax=plt.subplots(figsize=(14,8))
    for t in arena['terrain']:
        if t.get('polygon'):
            ax.add_patch(Polygon([(x,15-y) for x,y in t['polygon']],color='#64748b',alpha=.16))
    for o in arena['obstacles']:
        cx,cy=o['x']+o['w']/2,o['y']+o['h']/2
        angle=o.get('rotation',0.);c,s=math.cos(angle),math.sin(angle)
        xy=[(cx+c*x-s*y,15-(cy+s*x+c*y)) for x,y in
            [(-o['w']/2,-o['h']/2),(o['w']/2,-o['h']/2),(o['w']/2,o['h']/2),(-o['w']/2,o['h']/2)]]
        ax.add_patch(Polygon(xy,color='#334155',alpha=.65))
    ax.add_patch(Polygon(config['high_ground'],fill=False,edgecolor='#a855f7',linestyle='--',linewidth=2,label='Tactical high ground (user rectangle)'))
    for t,proof in zip(config['tunnels'],tunnels):
        ax.add_patch(Polygon(t['corners'],fill=False,edgecolor='#f97316',linewidth=1.4))
        a,b=[p['p'] for p in t['align']]
        ax.plot([a[0],b[0]],[a[1],b[1]],color='#f97316',marker='o',ms=3)
        cx,cy=proof['roof']['centre'];ax.text(cx,cy+.22,f"T{proof['index']}",color='#9a3412',weight='bold')
    ax.scatter([p['x'] for p in config['points']],[p['y'] for p in config['points']],s=17,color='#0284c7',label='39 discrete decision points')
    for p in config['points']:ax.annotate(str(p['id']),(p['x'],p['y']),xytext=(3,3),textcoords='offset points',fontsize=6)
    ax.scatter([home['x']],[home['y']],color='#dc2626',marker='*',s=140,label='Home inside supply polygon')
    ax.add_patch(Polygon([(x,15-y) for x,y in supply['polygon']],fill=False,edgecolor='#16a34a',linewidth=2))
    ax.set(xlim=(0,28),ylim=(0,15),xlabel='Referee X (m)',ylabel='Referee Y (m)',
        title='Decision geometry over live Arena rmuc2027 physics map\nGray: physical terrain / obstacles; orange: folding zones and axes; purple: tactical region')
    ax.set_aspect('equal');ax.grid(alpha=.15);ax.legend(loc='upper center',bbox_to_anchor=(.5,-.1),ncol=3)
    fig.tight_layout();fig.savefig(args.output/'alignment.png',dpi=150,bbox_inches='tight');plt.close(fig)
    print(json.dumps(dict(canonical_equal=report['canonical_equal'],home_inside_supply=home_inside,
        outpost_errors_m=[o['error_m'] for o in outposts],
        tunnel_axis_errors_m=[t['lateral_center_offset_m'] for t in tunnels],
        tunnel_center_offsets_m=[round(t['center_offset_m'],3) for t in tunnels]),indent=2))

if __name__=='__main__':main()
