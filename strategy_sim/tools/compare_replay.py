"""Compare a simulated movement-replay game against its historical source.

Inputs : the historical replay JSON (official referee frame, per second) and the
         simulated_game.json written by run_replay_match.py.
Outputs: comparison.json (per-robot error/speed statistics), an overlay figure
         per team (history solid vs simulation dashed) and comparison.md.

The comparison only judges the *exported movement sample*: position error on
historically-alive seconds, and per-role speed distributions.  It makes no
statement about combat, HP causality or the game outcome — the replay run does
not fire.
"""
from __future__ import annotations

import argparse
import json
import math
import statistics as st
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager

FIELD_W, FIELD_H = 28.0, 15.0
ROLE_OF_SLOT = {'1': '英雄', '2': '工程', '3': '步兵3', '4': '步兵4',
                '6': '空中(2026)', '7': '哨兵'}
ROLE_COLOR = {'1': '#e4572e', '2': '#f3a712', '3': '#2e86ab',
              '4': '#5caa8f', '6': '#4b3f72', '7': '#8c4fb0'}
SPEED_CAP = 4.5


def setup_cjk_font() -> None:
    for path in ("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
                 "/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf"):
        if Path(path).exists():
            font_manager.fontManager.addfont(path)
    plt.rcParams["font.sans-serif"] = ["Noto Sans CJK SC", "Droid Sans Fallback",
                                       "sans-serif"]
    plt.rcParams["axes.unicode_minus"] = False


def hist_map(replay):
    out = {}
    for rid, r in replay['robots'].items():
        rid = int(rid)
        team = 'red' if rid < 100 else 'blue'
        slot = rid - 100 if rid >= 100 else rid
        if str(slot) in ROLE_OF_SLOT:
            out[(team, str(slot))] = {int(f[0]): f for f in r['frames']}
    return out


def speeds_of(points):
    """points: [(t, x, y)] consecutive seconds -> per-second displacements."""
    pts = sorted(points)
    out = []
    for a, b in zip(pts, pts[1:]):
        if b[0] - a[0] != 1:
            continue
        d = math.hypot(b[1] - a[1], b[2] - a[2])
        if d <= SPEED_CAP:
            out.append(d)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--replay', required=True)
    ap.add_argument('--sim', required=True)
    ap.add_argument('--out', required=True, help='comparison output directory')
    a = ap.parse_args()
    setup_cjk_font()

    replay = json.loads(Path(a.replay).read_text(encoding='utf-8'))
    sim = json.loads(Path(a.sim).read_text(encoding='utf-8'))
    hist = hist_map(replay)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)

    sim_pts, hist_pts = {}, {}        # (team, slot) -> [(t, x, y)]
    errors = {}                       # (team, slot) -> [err on alive seconds]
    for snap in sim['traj']:
        t = int(snap['t'])
        for rid, r in snap['robots'].items():
            team, slot = rid.split('-')
            key = (team, slot)
            sim_pts.setdefault(key, []).append((t, r['x'], r['y']))
            hf = hist.get(key, {}).get(t)
            if not hf or hf[1] is None or (hf[1] == 0 and hf[2] == 0):
                continue
            hist_pts.setdefault(key, []).append((t, hf[1], hf[2]))
            if hf[4] is not None and hf[4] > 0:
                errors.setdefault(key, []).append(
                    math.hypot(r['x'] - hf[1], r['y'] - hf[2]))

    def pct(v, p):
        return round(sorted(v)[min(int(p * len(v)), len(v) - 1)], 2) if v else None

    stats = {}
    for key in sorted(sim_pts):
        e = errors.get(key, [])
        hs, ss = speeds_of(hist_pts.get(key, [])), speeds_of(sim_pts[key])
        team, slot = key
        stats[f'{team}-{slot}'] = dict(
            role=ROLE_OF_SLOT[slot],
            compared_seconds=len(e),
            err_mean=round(st.mean(e), 2) if e else None,
            err_median=round(st.median(e), 2) if e else None,
            err_p90=pct(e, .9), err_max=round(max(e), 2) if e else None,
            within_1m=round(sum(v < 1 for v in e) / len(e), 3) if e else None,
            within_3m=round(sum(v < 3 for v in e) / len(e), 3) if e else None,
            hist_speed_median=round(st.median(hs), 2) if hs else None,
            sim_speed_median=round(st.median(ss), 2) if ss else None,
            hist_speed_p90=pct(hs, .9), sim_speed_p90=pct(ss, .9),
        )

    all_err = [v for e in errors.values() for v in e]
    summary = dict(
        game_id=sim.get('game_id'), school=sim.get('school'),
        opponent=sim.get('opponent'), seed=sim.get('seed'),
        engine=sim.get('engine'), season=sim.get('season'),
        mode=sim.get('mode'),
        overall=dict(
            compared_seconds=len(all_err),
            err_mean=round(st.mean(all_err), 2),
            err_median=round(st.median(all_err), 2),
            err_p90=pct(all_err, .9),
            within_1m=round(sum(v < 1 for v in all_err) / len(all_err), 3),
            within_3m=round(sum(v < 3 for v in all_err) / len(all_err), 3)),
        engine_notes=sim.get('engine_notes', []),
        robots=stats)
    (out / 'comparison.json').write_text(
        json.dumps(summary, ensure_ascii=False, indent=1), encoding='utf-8')

    # ---- overlay figures (own perspective: red frame; blue team kept in place,
    #      shown in its own panel — both already in the official global frame)
    for team, label in (('red', '红方'), ('blue', '蓝方')):
        fig, ax = plt.subplots(figsize=(10.8, 6.2))
        ax.set_facecolor('#f7f7f5')
        for gx in range(0, 29, 2):
            ax.axvline(gx, color='#e2e2dd', lw=0.5, zorder=-5)
        for gy in range(0, 16, 2):
            ax.axhline(gy, color='#e2e2dd', lw=0.5, zorder=-5)
        ax.set_xlim(-1, FIELD_W + 1)
        ax.set_ylim(-1, FIELD_H + 1)
        ax.set_aspect('equal')
        for slot in ('1', '2', '3', '4', '6', '7'):
            key = (team, slot)
            h = sorted(hist_pts.get(key, []))
            s = sorted(sim_pts.get(key, []))
            if h:
                ax.plot([p[1] for p in h], [p[2] for p in h], lw=1.4, alpha=0.8,
                        color=ROLE_COLOR[slot],
                        label=f'{ROLE_OF_SLOT[slot]} 历史')
            if s:
                ax.plot([p[1] for p in s], [p[2] for p in s], lw=1.0, alpha=0.9,
                        color=ROLE_COLOR[slot], ls='--',
                        label=f'{ROLE_OF_SLOT[slot]} 仿真')
        ax.legend(fontsize=6.5, ncol=4, loc='upper center')
        school = sim.get('school') if team == 'red' or sim.get('camp') != '红' else sim.get('opponent')
        ax.set_title(f'{label} 历史轨迹(实线) vs 仿真轨迹(虚线) game {sim.get("game_id")}',
                     fontsize=11)
        fig.tight_layout()
        fig.savefig(out / f'overlay_{team}.png', dpi=150)
        plt.close(fig)

    # ---- markdown summary
    L = []
    w = L.append
    w(f"# 仿真回放对照摘要 — game {sim.get('game_id')}\n")
    w(f"- 对局:{sim.get('school')} vs {sim.get('opponent')}(2026 东部区域赛原始数据);"
      f"仿真引擎 {sim.get('engine')},2026 赛季/rmuc2026 地图,seed {sim.get('seed')}。")
    w(f"- 模式:{sim.get('mode')}。比较仅针对**移动样本**(路线与速度),"
      "不比较交战、血量因果与胜负。")
    o = summary['overall']
    w(f"- 总体(仅历史存活秒,全部 12 台移动机器人):比较 {o['compared_seconds']} 秒,"
      f"平均误差 {o['err_mean']} m,中位 {o['err_median']} m,p90 {o['err_p90']} m,"
      f"1 m 内占比 {o['within_1m']*100:.0f}%,3 m 内 {o['within_3m']*100:.0f}%。\n")
    w("## 分机器人误差与速度\n")
    w("| 机器人 | 角色 | 比较秒 | 误差均值 | 中位 | p90 | <1m | <3m | 历史速度中位 | 仿真速度中位 |")
    w("|---|---|---|---|---|---|---|---|---|---|")
    for rid, s in stats.items():
        w(f"| {rid} | {s['role']} | {s['compared_seconds']} | {s['err_mean']} | "
          f"{s['err_median']} | {s['err_p90']} | {s['within_1m']*100:.0f}% | "
          f"{s['within_3m']*100:.0f}% | {s['hist_speed_median']} | {s['sim_speed_median']} |")
    w("")
    w("## 引擎差异与已知限制\n")
    for note in sim.get('engine_notes', []):
        w(f"- {note}")
    w("- 仿真不射击:机器人不会死亡,历史死亡/复活时段仿真机器人原地待命,"
      "复活后追赶会产生短时大误差;血量列不参与比较。")
    w("- 高速步兵(双方 3/4 号)转场时因 1 Hz 参考轨迹、引擎限速与绕障,"
      "位置滞后可达数米,但路线形态一致;详见 overlay 图。")
    w("- 无人机受引擎飞行航道约束(己方半场固定走廊)与 1.5–2.08 m 高度钳制,"
      "历史轨迹超出航道的部分无法复现。")
    (out / 'comparison.md').write_text('\n'.join(L), encoding='utf-8')
    print(f'[done] {out}/comparison.md')


if __name__ == '__main__':
    main()
