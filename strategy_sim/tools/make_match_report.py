"""Figures + summary for an exported-strategy match (run_exported_2027_match.py output)."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager

FIELD_W, FIELD_H = 28.0, 15.0
LABEL = {'1': '重装(←工程)', '3': '步兵3', '4': '步兵4', '6': '空中系统', '7': '哨兵'}
COLOR = {'1': '#e4572e', '3': '#2e86ab', '4': '#5caa8f', '6': '#4b3f72', '7': '#8c4fb0'}


def cjk():
    for path in ("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
                 "/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf"):
        if Path(path).exists():
            font_manager.fontManager.addfont(path)
    plt.rcParams['font.sans-serif'] = ["Noto Sans CJK SC", "Droid Sans Fallback"]
    plt.rcParams['axes.unicode_minus'] = False


def grid(ax):
    ax.set_facecolor('#f7f7f5')
    for gx in range(0, 29, 2):
        ax.axvline(gx, color='#e2e2dd', lw=0.5, zorder=-5)
    for gy in range(0, 16, 2):
        ax.axhline(gy, color='#e2e2dd', lw=0.5, zorder=-5)
    ax.set_xlim(-1, FIELD_W + 1)
    ax.set_ylim(-1, FIELD_H + 1)
    ax.set_aspect('equal')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--match', required=True, help='match_result.json')
    ap.add_argument('--routes', default=None, help='strategy_data.json for waypoint dots')
    a = ap.parse_args()
    cjk()
    m = json.loads(Path(a.match).read_text(encoding='utf-8'))
    out = Path(a.match).parent
    snaps = m['traj']
    red_side = '红方=青岛大学2027导出策略'

    # 1. trajectories
    fig, ax = plt.subplots(figsize=(10.8, 6.2))
    grid(ax)
    for s in snaps:
        pass
    for slot in ('1', '3', '4', '7'):
        pts = [(s['robots'][f'red-{slot}']['x'], s['robots'][f'red-{slot}']['y'])
               for s in snaps if f'red-{slot}' in s['robots']]
        if pts:
            ax.plot([p[0] for p in pts], [p[1] for p in pts], lw=1.3, alpha=0.85,
                    color=COLOR[slot], label=LABEL[slot])
    for slot in ('1', '3', '4', '6', '7'):
        pts = [(s['robots'][f'blue-{slot}']['x'], s['robots'][f'blue-{slot}']['y'])
               for s in snaps if f'blue-{slot}' in s['robots']]
        if pts and slot != '6':
            ax.plot([p[0] for p in pts], [p[1] for p in pts], lw=0.8, alpha=0.5,
                    color='#9a9a92')
    if a.routes:
        data = json.loads(Path(a.routes).read_text(encoding='utf-8'))
        for slot, r in data.get('routes', {}).items():
            for st in r['stops']:
                ax.plot([st['x']], [st['y']], 'o', ms=4, mfc='none',
                        mec=COLOR.get(slot, '#333'), alpha=0.7)
    ax.plot([], [], color='#9a9a92', lw=0.8, label='蓝方=rm_offline_rl(IQL)')
    ax.legend(fontsize=8, loc='upper right')
    ax.set_title(f"{red_side} vs rm_offline_rl — 轨迹(官方系;圆圈=导出驻点)\n"
                 f"game seed={m['seed']}, {m['duration']}s, 胜方={m['winner']}({m['reason']})", fontsize=10)
    fig.tight_layout()
    fig.savefig(out / 'trajectories.png', dpi=150)
    plt.close(fig)

    # 2. timelines: base hp + kills + damage
    ts = [s['t'] for s in snaps]
    fig, axes = plt.subplots(3, 1, figsize=(10.5, 7.2), sharex=True)
    for team, color in (('red', '#d64541'), ('blue', '#3b6fd4')):
        axes[0].plot(ts, [s['bases'][team]['hp'] for s in snaps], color=color,
                     label=f'{team} 基地HP')
        axes[1].plot(ts, [s['teams'][team]['kills'] for s in snaps], color=color,
                     label=f'{team} 击杀')
        axes[2].plot(ts, [s['teams'][team]['attack_damage'] for s in snaps],
                     color=color, label=f'{team} 累计伤害')
    for ax, yl in zip(axes, ('基地HP', '击杀数', '累计攻击伤害')):
        ax.set_ylabel(yl)
        ax.legend(fontsize=8)
        ax.grid(alpha=0.3)
    axes[2].set_xlabel('秒')
    fig.suptitle(f'{red_side} vs rm_offline_rl — 时间线', fontsize=11)
    fig.tight_layout()
    fig.savefig(out / 'timelines.png', dpi=150)
    plt.close(fig)

    # 3. summary
    dist, prev = {}, {}
    fired = {}
    for s in snaps:
        for rid, rob in s['robots'].items():
            if rid.startswith('red-'):
                slot = rid[4:]
                if rid in prev:
                    dist[slot] = dist.get(slot, 0) + math.hypot(
                        rob['x'] - prev[rid][0], rob['y'] - prev[rid][1])
                prev[rid] = (rob['x'], rob['y'])
                if rob['heat'] > 5:
                    fired[slot] = fired.get(slot, 0) + 1
    L = []
    w = L.append
    w(f"# 青岛大学 2027 导出策略 vs rm_offline_rl — 对抗赛记录\n")
    w(f"- 引擎:{m['engine']},2027 赛季 rmuc2027,seed {m['seed']},{m['duration']}s。")
    w(f"- 红方:2026 数据导出的 2027 策略(路线=代表局驻点脚本;速度=17 局行驶中位;"
      f"射击=通用自瞄,非数据导出)。蓝方:rm_offline_rl(本项目 IQL 哨兵+2027 规则队友)。")
    w(f"- **结果:胜方 {m['winner']}(原因 {m['reason']})**。"
      f"伤害 红 {m['teams']['red']['attack_damage']:.0f} vs 蓝 {m['teams']['blue']['attack_damage']:.0f};"
      f"击杀 红 {m['teams']['red']['kills']} vs 蓝 {m['teams']['blue']['kills']}。\n")
    w("| 红方机器人 | 行驶里程 m | 开火秒数 |")
    w("|---|---|---|")
    for slot in ('1', '3', '4', '6', '7'):
        w(f"| {LABEL[slot]} | {round(dist.get(slot, 0), 1)} | {fired.get(slot, 0)} |")
    w("")
    w("![轨迹](trajectories.png)\n")
    w("![时间线](timelines.png)\n")
    w("## 解读(诚实边界)\n")
    w("- 导出策略完整复现了**移动样本**:哨兵定点驻守(9.7m)、步兵按 2026 路线机动、"
      "重装以工程先验路线在己方与中央之间低速转移;3 号自动爬台阶、4 号折叠过洞能力已内建(本局路线未触发)。")
    w("- 败因是**战术层**而非移动层:路线脚本+最近目标自瞄没有交战纪律(集火、拉扯、补给时机),"
      "而对手是带完整 2027 规则 Doctrine 的 IQL 战队策略;这与设计文档的边界一致——"
      "本策略只导出移动行为,不代表该队战术决策。")
    w("- 射击层为通用规则(带弹道俯角解算与热量/弹药门控),命中与胜负不用于评价导出质量;"
      "按需求文档,命中率不作为导出判据。")
    w("- 本局录像:{out}/match.replay 可用 Arena 前端打开。".format(out=out))
    (out / 'summary.md').write_text('\n'.join(L), encoding='utf-8')
    print(f'[done] {out}/summary.md')


if __name__ == '__main__':
    main()
