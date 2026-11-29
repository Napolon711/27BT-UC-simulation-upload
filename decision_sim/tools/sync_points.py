#!/usr/bin/env python3
"""Regenerate canonical decision geometry from reviewed referee-field source.

Default is read-only verification. --output writes a new candidate config; inspect
its diff before using on the vehicle. Old candidates.yaml uses a legacy frame and
is deliberately not accepted as current geometry.
"""
import argparse
import os
from pathlib import Path
import yaml
ROOT=Path(__file__).resolve().parents[1]
BUNDLE_ROOT=Path(__file__).resolve().parents[2]
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--source',type=Path,default=ROOT/'docs/field/referee_geometry.yaml')
p.add_argument('--config',type=Path,default=Path(os.environ.get('DECISION_ROOT',BUNDLE_ROOT/'external-decision'))/'src/sentry_decide/config/decision.yaml')
p.add_argument('--output',type=Path)
p.add_argument('--dry-run',action='store_true')
a=p.parse_args();source=yaml.safe_load(a.source.read_text());config=yaml.safe_load(a.config.read_text())
if source.get('frame')!='referee_field' or source.get('tactical_reference')!='red':
 p.error('source must be reviewed referee_field geometry with red tactical reference')
keys=['points','tunnels','outposts','high_ground'];changed=[k for k in keys if config.get(k)!=source[k]]
print(f"{len(source['points'])} points / {len(source['tunnels'])} tunnels; changed: {changed}")
if a.output and not a.dry_run:
 if a.output.resolve()==a.config.resolve():p.error('write a candidate path; do not silently overwrite vehicle config')
 if a.output.exists():p.error('output exists')
 config.update({k:source[k] for k in keys});a.output.write_text(yaml.safe_dump(config,allow_unicode=True,sort_keys=False))
