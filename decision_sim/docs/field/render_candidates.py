#!/usr/bin/env python3
"""从 candidates.yaml（唯一的真源）重出 csv / png。

zone 用数字写也可以：0 home / 1 patrol / 2 outpost / 3 hole / 4 defend / 5 harass / 6 retake
（和 src/sentry_decide/include/sentry_decide/types.hpp 的枚举值一一对应）

画图规则（按之前定的）：
- 同一个 region 同一个颜色，不同 region 不同颜色
- 点上标 id + zone 缩写，隧道折叠区画框，家/补给、前哨、高地多边形一起画
"""
import csv, io, sys
import yaml

BASE = '/home/chengdong/27BT-UC/docs/field/'
ZONE_NAMES = {0: 'home', 1: 'patrol', 2: 'outpost', 3: 'hole',
              4: 'defend', 5: 'harass', 6: 'retake'}
REGION_COLORS = {'own_low': '#1f77b4', 'own_high': '#17becf', 'mid': '#2ca02c',
                 'enemy_low': '#d62728', 'enemy_high': '#ff7f0e'}
ZONE_MARK = {'home': 's', 'patrol': 'o', 'outpost': '^', 'hole': 'v',
             'defend': 'D', 'harass': 'P', 'retake': 'X'}

def load():
    doc = yaml.safe_load(io.open(BASE + 'candidates.yaml', encoding='utf-8'))
    out = []
    for p in doc['points']:
        z = p['zone']
        if isinstance(z, int) or (isinstance(z, str) and z.isdigit()):
            z = ZONE_NAMES[int(z)]
        out.append({'id': p['id'], 'x': float(p['x']), 'y': float(p['y']),
                    'region': p['region'], 'zone': z,
                    'phases': p.get('phases') or ['outpost', 'post', 'late']})
    return out

def write_yaml(pts):
    with io.open(BASE + 'candidates.yaml', 'w', encoding='utf-8') as f:
        f.write("# 已标 region 和 zone 的点（zone 用名字写，枚举值见 types.hpp）\n")
        f.write("# region: own_low / own_high / mid / enemy_low / enemy_high\n")
        f.write("# zone:   home / patrol / outpost / hole / defend / harass / retake\n")
        f.write("points:\n")
        for p in pts:
            ph = ', '.join(p['phases'])
            f.write(f"  - {{id: {p['id']}, x: {p['x']:.2f}, y: {p['y']:.2f}, "
                    f"region: {p['region']}, zone: {p['zone']}, phases: [{ph}]}}\n")

def write_csv(pts):
    with io.open(BASE + 'candidates.csv', 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['id', 'x', 'y', 'region', 'zone'])
        for p in pts:
            w.writerow([p['id'], f"{p['x']:.2f}", f"{p['y']:.2f}", p['region'], p['zone']])

def draw(pts):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle, Polygon
    cfg = yaml.safe_load(io.open('/home/chengdong/27BT-UC/src/sentry_decide/config/decision.yaml',
                                 encoding='utf-8'))
    fig, ax = plt.subplots(figsize=(15, 8.6))
    ax.set_facecolor('#f2f2f2')
    for t in cfg.get('tunnels', []):
        c = t['corners']
        ax.add_patch(Rectangle((min(p[0] for p in c), min(p[1] for p in c)),
                               max(p[0] for p in c) - min(p[0] for p in c),
                               max(p[1] for p in c) - min(p[1] for p in c),
                               fill=False, ec='#888', ls='--', lw=1.2))
        ax.text(t['center'][0], t['center'][1], t['name'].replace('_tunnel', ''), fontsize=7,
                color='#555', ha='center')
    # 对正点 A01–A12：从 decision.yaml 的 tunnels[].align 取坐标，region 一并标出来
    align_rows = list(csv.DictReader(io.open(BASE + 'align_points.csv', encoding='utf-8')))
    aid = {(r['tunnel'], r['end']): r['id'] for r in align_rows}
    for t in cfg.get('tunnels', []):
        for i, a in enumerate(t['align']):
            px, py = a['p']
            reg = a.get('region', 'TO_FILL')
            name = aid.get((t['name'], 'a' if i == 0 else 'b'), f"{t['name'][:3]}{i}")
            ax.plot(px, py, 'o', ms=8, mfc='white', mec='#333', mew=1.4, ls='none')
            ax.annotate(f"{name}\n{reg}", (px, py), fontsize=5.8, color='#333', ha='center',
                        xytext=(0, 9), textcoords='offset points')
    if cfg.get('high_ground'):
        ax.add_patch(Polygon(cfg['high_ground'], closed=True, fill=True, alpha=0.10, fc='green',
                             ec='green', ls=':'))
    # 双方关键点：敌方一律 = 绕场心 (14, 7.5) 旋转 180°（这一层以前漏画，导致坐标错了看不出来）
    cf = lambda x, y: (28.0 - x, 15.0 - y)      # noqa: E731
    pts_own = {'our base': (25.59, 7.50), 'our fort': (21.43, 7.50),
               'our supply/home': (25.39, 13.48)}
    ops = cfg.get('outposts') or []
    if len(ops) == 2:
        pts_own['our outpost'] = tuple(ops[0])
    for name, (x, y) in pts_own.items():
        ax.plot(x, y, 'k*', ms=13)
        ax.annotate(name, (x, y), fontsize=7.5, xytext=(3, 5), textcoords='offset points')
        mx, my = cf(x, y)
        ax.plot(mx, my, 'o', ms=11, mfc='none', mec='k', mew=1.2, ls='none')
        ax.plot([x, mx], [y, my], ':', color='#999', lw=0.8)
        ax.annotate('enemy ' + name.replace('our ', ''), (mx, my), fontsize=7.5, color='#444',
                    xytext=(3, 5), textcoords='offset points')
    if len(ops) == 2:      # 配置里的对方前哨（应与上面镜像圈重合）
        ax.plot(ops[1][0], ops[1][1], 'x', ms=10, color='m', mew=2)
        ax.annotate('cfg ops[1]', tuple(ops[1]), fontsize=7, color='m', xytext=(3, -10),
                    textcoords='offset points')
    ax.plot(14, 7.5, 'k+', ms=16, mew=1.5)
    ax.annotate('180° center', (14, 7.5), fontsize=7, color='#555', xytext=(4, -12),
                textcoords='offset points')
    for p in pts:
        col = REGION_COLORS.get(p['region'], '#444')
        ax.plot(p['x'], p['y'], marker=ZONE_MARK.get(p['zone'], 'o'), ms=9, mfc=col,
                mec='k', mew=0.6, ls='none')
        ax.annotate(f"{p['id']}·{p['zone'][:3]}", (p['x'], p['y']), fontsize=6.5, color='#222',
                    xytext=(4, -8), textcoords='offset points')
    handles = [plt.Line2D([], [], marker='o', ls='none', mfc=c, mec='k', ms=9, label=r)
               for r, c in REGION_COLORS.items()]
    handles += [plt.Line2D([], [], marker=m, ls='none', mfc='w', mec='k', ms=9, label=z)
                for z, m in ZONE_MARK.items()]
    ax.legend(handles=handles, fontsize=7, ncol=2, loc='upper left', framealpha=.9)
    ax.set_xlim(0, 28); ax.set_ylim(0, 15)
    ax.set_xticks(range(0, 29, 2)); ax.set_yticks(range(0, 16, 2)); ax.grid(alpha=.3)
    ax.set_title(f'candidates: {len(pts)} points · color = region · marker = zone')
    fig.tight_layout(); fig.savefig(BASE + 'candidates.png', dpi=115)
    print('png saved')

if __name__ == '__main__':
    pts = load()
    for p in pts:                      # 按你的要求：P030 改成 retake
        if p['id'] == 'P030':
            p['zone'] = 'retake'
    write_yaml(pts); write_csv(pts); draw(pts)
    from collections import Counter
    print('points:', len(pts))
    print('region:', dict(Counter(p['region'] for p in pts)))
    print('zone:  ', dict(Counter(p['zone'] for p in pts)))
