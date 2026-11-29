#!/usr/bin/env python3
"""Assert recorded production interface evidence; never equate this with policy quality."""
import argparse,json
from pathlib import Path
from collections import Counter
p=argparse.ArgumentParser();p.add_argument('run',type=Path);p.add_argument('--faults',action='store_true');p.add_argument('--shadow',action='store_true');p.add_argument('--purchase',action='store_true')
p.add_argument('--own-team',choices=['red','blue'],help='Expected operator-selected side for this run')
args=p.parse_args()
rows=[json.loads(s) for s in (args.run/'decisions.jsonl').read_text().splitlines()]
inputs=[json.loads(s) for s in (args.run/'interfaces.jsonl').read_text().splitlines()]
result=json.loads((args.run/'result.json').read_text())
packets=[r['data'] for r in inputs if r['kind']=='input']
assert len(packets)>20
assert all(len(p['observation'])==103 and p['sequence']==p['observation'][0] and p['schema_hash']=='sentry-obs-v8-103' for p in packets)
# Manual identity is fixed even while referee telemetry is unavailable. Unknown
# identity is no longer an expected startup/fault state in the production node.
faction={'red':1,'blue':2}[args.own_team] if args.own_team else packets[0]['observation'][101]
assert faction in (1,2) and all(p['observation'][101]==faction for p in packets),'manual own team must stay known and constant'
assert any(p['observation'][10]==1 and p['observation'][64]==1 for p in packets),'real pose and enemy slots must arrive'
assert result['serial_rx'].get('chassis_data',0)>0 and result['serial_tx'].get('ref_frame',0)>0
assert result['bad_commands']==0
if args.shadow:assert all(r['source']==0 for r in rows),'YAML shadow must never adopt RL'
if args.faults:
    for reason in ('missing_or_stale','point_not_allowed','critical_input','referee_stale','radar_degraded_disagreement','recovering','accepted'):
        subset=[r for r in rows if r['rl_reason']==reason];assert subset,reason
        if reason!='accepted':assert all(r['source']==0 for r in subset),reason
        if reason in ('critical_input','referee_stale'):
            assert all(r['safe']['point']==-1 and not r['safe']['fire'] and not r['safe']['buy_hp'] and not r['safe']['buy_ammo'] for r in subset),reason
if args.purchase:
    assert result['purchases']['ammo']==1 and result['serial_rx']['ref_tx']>1,'retransmission must not duplicate purchase'
    ammo=[r['data'][3] for r in inputs if r['kind']=='referee']
    assert 300 in ammo and 400 in ammo,'engine must deliver the actual ammo increment'
    assert any(r['kind']=='purchase_ack' and r['data'][0]==1 for r in inputs)
print(json.dumps({'passed':True,'inputs':len(packets),'own_team':'red' if faction==1 else 'blue','reasons':dict(Counter(r['rl_reason'] for r in rows)), 'serial':result['serial_rx']},ensure_ascii=False))
