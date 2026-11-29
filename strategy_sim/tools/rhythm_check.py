"""Match-rhythm comparison vs the 613-game real baseline (M6 gate).

Real baselines (RMUC 2026, 613 games): outpost first-death median 162 s
(p10 43 s); base first-death within 60 s in only 2/613 games (median 245 s).

Usage: python3 tools/rhythm_check.py runs/popval/game4*/match_result.json ...
"""
import glob
import json
import sys


def first_times(path):
    d = json.load(open(path, encoding='utf-8'))
    traj = d.get('traj', [])
    out = {'file': path.rsplit('/', 2)[-2]}
    seen = {}
    for snap in traj:
        t = snap['t']
        for side, o in (snap.get('outposts') or {}).items():
            key = f'outpost_{side}_death'
            if o.get('hp', 1) <= 0 and key not in seen:
                seen[key] = t
        for side, b in (snap.get('bases') or {}).items():
            hp, mx = b.get('hp', 0), b.get('max_hp', 1)
            kd = f'base_{side}_dmg'
            if hp < mx and kd not in seen:
                seen[kd] = t
            kb = f'base_{side}_death'
            if hp <= 0 and kb not in seen:
                seen[kb] = t
    out.update({k: round(v, 1) for k, v in seen.items()})
    return out


def main():
    paths = []
    for a in sys.argv[1:]:
        paths += sorted(glob.glob(a)) if any(c in a for c in '*?[') else [a]
    deaths = []
    for p in paths:
        r = first_times(p)
        deaths.append(r)
        od = [v for k, v in r.items() if k.startswith('outpost_') and k.endswith('_death')]
        bd = [v for k, v in r.items() if k.startswith('base_') and k.endswith('_death')]
        print(f"{r['file']:12s} 前哨首亡={od or '-'}  基地首亡={bd or '-'}  "
              f"基地首伤={[v for k, v in r.items() if k.endswith('_dmg')] or '-'}")
    allo = sorted(v for r in deaths for k, v in r.items()
                  if k.startswith('outpost_') and k.endswith('_death'))
    if allo:
        mid = allo[len(allo) // 2]
        print(f"\n前哨首亡: n={len(allo)} 中位={mid:.0f}s (真实基线 162s, p10 43s)")
    allb = sorted(v for r in deaths for k, v in r.items()
                  if k.startswith('base_') and k.endswith('_death'))
    if allb:
        print(f"基地首亡: n={len(allb)} 中位={allb[len(allb)//2]:.0f}s "
              f"(真实基线 245s); 60s内={sum(1 for v in allb if v <= 60)} (真实 2/613≈0)")
    else:
        print("\n基地首亡: 无（对照真实基线：60s 内首掉应≈0）")


if __name__ == '__main__':
    main()
