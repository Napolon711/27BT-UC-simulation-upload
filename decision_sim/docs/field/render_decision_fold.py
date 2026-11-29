#!/usr/bin/env python3
"""把 decision.yaml 里的东西画成一张总览图：

- points：全部导航点位（颜色 = region，形状 = zone，标注 id·zone）
- tunnels：6 条过洞隧道的**折叠区**（corners 矩形，橙色阴影）+ 洞中心 + 对正点 A01–A12
- 附带：中央高地多边形、双方前哨、180° 对称中心

输出：docs/field/decision_points_fold.png
"""
import csv
import io

import yaml
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle
from matplotlib.lines import Line2D

BASE = '/home/chengdong/27BT-UC/docs/field/'
CFG = '/home/chengdong/27BT-UC/src/sentry_decide/config/decision.yaml'

plt.rcParams['font.sans-serif'] = ['Noto Sans CJK JP', 'AR PL UMing CN']
plt.rcParams['axes.unicode_minus'] = False

ZONE_NAMES = {0: 'home', 1: 'patrol', 2: 'outpost', 3: 'hole',
              4: 'defend', 5: 'harass', 6: 'retake'}
ZONE_CN = {'home': '家/补给', 'patrol': '巡逻', 'outpost': '前哨', 'hole': '过洞',
           'defend': '防守', 'harass': '骚扰', 'retake': '反攻'}
REGION_COLORS = {'own_low': '#1f77b4', 'own_high': '#17becf', 'mid': '#2ca02c',
                 'enemy_low': '#d62728', 'enemy_high': '#ff7f0e'}
REGION_CN = {'own_low': '我方低地', 'own_high': '我方高地', 'mid': '中央',
             'enemy_low': '敌方低地', 'enemy_high': '敌方高地'}
ZONE_MARK = {'home': 's', 'patrol': 'o', 'outpost': '^', 'hole': 'v',
             'defend': 'D', 'harass': 'P', 'retake': 'X'}

cfg = yaml.safe_load(io.open(CFG, encoding='utf-8'))

fig, ax = plt.subplots(figsize=(15, 8.6))
ax.set_facecolor('#f7f7f7')

# ---- 中央高地 ----
if cfg.get('high_ground'):
    ax.add_patch(Polygon(cfg['high_ground'], closed=True, fill=True, alpha=0.10,
                         fc='green', ec='green', ls=':'))
    ax.annotate('中央高地', (10.3, 6.2), fontsize=8, color='green', rotation=90)

# ---- 过洞折叠区（tunnels.corners）+ 洞中心 + 对正点 ----
align_rows = list(csv.DictReader(io.open(BASE + 'align_points.csv', encoding='utf-8')))
aid = {(r['tunnel'], r['end']): r['id'] for r in align_rows}
for t in cfg.get('tunnels', []):
    c = t['corners']
    x0 = min(p[0] for p in c); x1 = max(p[0] for p in c)
    y0 = min(p[1] for p in c); y1 = max(p[1] for p in c)
    north = t['center'][1] >= 7.5          # 北侧 3 条实线，南侧 3 条虚线
    ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fill=True, fc='#ff8c00',
                           alpha=0.22, ec='#d2691e', lw=2.0,
                           ls='-' if north else '--', hatch='///', zorder=1))
    # 隧道名避开中心的 ×：横向隧道放上边缘外，竖向隧道放左外侧竖排
    # （竖向的上/下边缘正好是对正点 A0x 所在地，放边缘外会压 A 点标签）
    if (y1 - y0) > (x1 - x0):
        ax.text(x0 - 0.12, (y0 + y1) / 2, t['name'].replace('_tunnel', ''),
                fontsize=6.5, color='#8b4513', ha='right', va='center',
                rotation=90, zorder=6)
    elif y1 >= 14.4:
        ax.text((x0 + x1) / 2, y1 - 0.08, t['name'].replace('_tunnel', ''),
                fontsize=6.5, color='#8b4513', ha='center', va='top', zorder=6)
    else:
        ax.text((x0 + x1) / 2, y1 + 0.10, t['name'].replace('_tunnel', ''),
                fontsize=6.5, color='#8b4513', ha='center', va='bottom', zorder=6)
    cx, cy = t['center']
    ax.plot(cx, cy, 'x', ms=9, mec='k', mew=1.6, zorder=6)
    for i, a in enumerate(t['align']):
        px, py = a['p']
        name = aid.get((t['name'], 'a' if i == 0 else 'b'), '')
        ax.plot(px, py, 'o', ms=7, mfc='white', mec='#333', mew=1.3, ls='none', zorder=6)
        ax.annotate(f"{name}·{a.get('region', '')}", (px, py), fontsize=5.6, color='#333',
                    ha='center', xytext=(0, 8), textcoords='offset points', zorder=6)

# ---- 导航点位（decision.yaml points，含家 id 100）----
pts = []
for p in cfg['points']:
    z = p['zone']
    if isinstance(z, int) or (isinstance(z, str) and z.isdigit()):
        z = ZONE_NAMES[int(z)]
    pts.append((p['id'], float(p['x']), float(p['y']), p['region'], z))
for pid, x, y, reg, zone in pts:
    col = REGION_COLORS.get(reg, '#444')
    ax.plot(x, y, marker=ZONE_MARK.get(zone, 'o'), ms=9, mfc=col, mec='k',
            mew=0.6, ls='none', zorder=5)
    ax.annotate(f"{pid}·{ZONE_CN.get(zone, zone)}", (x, y), fontsize=6.2, color='#222',
                xytext=(4, -9), textcoords='offset points', zorder=5)

# ---- 前哨 / 180° 中心 ----
ops = cfg.get('outposts') or []
ax.plot(ops[0][0], ops[0][1], 'k*', ms=14, zorder=7)
ax.annotate('我方前哨', ops[0], fontsize=8, xytext=(4, 4), textcoords='offset points')
ax.plot(ops[1][0], ops[1][1], '*', ms=14, mfc='white', mec='k', mew=1.2, zorder=7)
ax.annotate('敌方前哨', ops[1], fontsize=8, color='k', xytext=(4, 4), textcoords='offset points')
ax.plot(14, 7.5, 'k+', ms=16, mew=1.5)

# ---- 图例 ----
h = [Line2D([], [], marker='o', ls='none', mfc=c, mec='k', ms=9, label=f'{REGION_CN[r]}({r})')
     for r, c in REGION_COLORS.items()]
h += [Line2D([], [], marker=m, ls='none', mfc='w', mec='k', ms=9, label=f'{ZONE_CN[z]}({z})')
      for z, m in ZONE_MARK.items()]
h += [Line2D([], [], marker='s', ls='none', mfc='#ff8c00', alpha=.4, mec='#d2691e', ms=10,
             label='过洞折叠区(北侧实线/南侧虚线)'),
      Line2D([], [], marker='o', ls='none', mfc='w', mec='#333', ms=8, label='对正点 A01–A12'),
      Line2D([], [], marker='x', ls='none', mec='k', ms=9, label='洞中心')]
ax.legend(handles=h, fontsize=7, ncol=3, loc='upper center', bbox_to_anchor=(0.5, -0.07),
          framealpha=.9)

ax.set_xlim(0, 28); ax.set_ylim(0, 15)
ax.set_xticks(range(0, 29, 2)); ax.set_yticks(range(0, 16, 2))
ax.grid(alpha=.3)
ax.set_xlabel('x / m'); ax.set_ylabel('y / m')
ax.set_title(f'decision.yaml 总览：{len(pts)} 个导航点位 × 6 条过洞折叠区（28 m × 15 m，'
             f'颜色=region，形状=zone）')
fig.tight_layout()
fig.savefig(BASE + 'decision_points_fold.png', dpi=130)
print(f'saved {BASE}decision_points_fold.png  ({len(pts)} points, '
      f'{len(cfg["tunnels"])} tunnels)')
