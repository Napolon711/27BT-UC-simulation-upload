#!/usr/bin/env python3
"""把 Arena-1 引擎的真实场地几何画出来，并与 decision.yaml 的隧道/点位叠加对比。

为什么需要这个脚本：
  决策层的坐标是"场地系"（来自 STL/图纸），Arena-1 的坐标是引擎自己的系。
  两者是否差一个 y 镜像（场地_y = 15 − Arena_y）必须**用几何实证**确认，
  不能靠猜 —— 猜错会让哨兵往镜像后的错误位置跑，而且很难在日志里发现。

本脚本做三件事：
  1. 从 Arena-1 引擎取真实几何（zones 多边形 / obstacles / terrain / 前哨 / 出生点）；
  2. 把 decision.yaml 的 6 条隧道、点位、前哨、基地、补给区叠上去，画两个面板：
       左 = 原样（恒等映射）      右 = y 镜像（场地_y = 15 − Arena_y）
  3. 打印客观距离表：decision.yaml 每条隧道在两种假设下到 Arena 同名隧道的距离。

用法：
  python3 tools/arena_map_dump.py                 # 默认输出 docs/field/arena_vs_decision.png
  python3 tools/arena_map_dump.py --out /tmp/x.png
  python3 tools/arena_map_dump.py --json /tmp/arena_geometry.json

依赖：matplotlib、numpy、pyyaml；Arena-1 源码（默认 ~/rl_workspace/arena1_sim）。
"""
import argparse
import json
import math
import os
import sys
from pathlib import Path

import numpy as np

BUNDLE_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(BUNDLE_ROOT))
from simulation_paths import ARENA_ROOT  # noqa: E402

WORKSPACE = Path(__file__).resolve().parent.parent
DEFAULT_YAML = WORKSPACE / "src/sentry_decide/config/decision.yaml"
DEFAULT_OUT = WORKSPACE / "docs/field/arena_vs_decision.png"
FIELD_H = 15.0  # Arena 场地高度（m）；镜像用 15 − y

# 画图用：区域类别 → 颜色
ZONE_COLORS = {
    "base": "#c8c8c8", "fortress": "#b0b0b0", "outpost": "#ff9f43",
    "supply": "#54a0ff", "resource": "#5fd35f", "workbench": "#8e6f4e",
    "high_point": "#ff6b6b", "highland": "#ffe08a", "central": "#dcdcdc",
    "assembly": "#c39bd3", "road": "#a9a9a9", "tunnel": "#2ecc71",
}


def load_arena_geometry():
    """从 Arena-1 引擎取一帧 observation 里的场地几何。

    返回：dict，含 zones / obstacles / terrain / outposts / spawn_points / width / height。
    副作用：会启动一次 Arena 引擎子进程（约 1 s），读完即关。
    """
    sys.path.insert(0, str(ARENA_ROOT))
    from rmuc_arena.engine import Match  # noqa: E402  延迟导入：只有本脚本需要 Arena

    match = Match(seed=1, duration=10, map_name="rmuc2027")
    try:
        obs = match.observation("red")
        arena = obs["arena"]
        return {
            "width": arena.get("width"),
            "height": arena.get("height"),
            "zones": arena["zones"],
            "obstacles": arena.get("obstacles", []),
            "terrain": arena.get("terrain", []),
            "outposts": {t: {"x": o["x"], "y": o["y"], "hp": o["hp"], "owner": o["owner"]}
                         for t, o in obs["referee"]["outposts"].items()},
            "spawn_points": arena.get("spawn_points", {}),
        }
    finally:
        match.close()


def load_decision_yaml(path):
    """读 decision.yaml，取出隧道 / 点位 / 前哨 / 制高点，用于叠加。"""
    import yaml

    doc = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    root = doc.get("sentry_decide", doc)
    return {
        "tunnels": root.get("tunnels", []),
        "points": root.get("points", []),
        "outposts": root.get("outposts", []),
        "high_ground": root.get("high_ground", []),
    }


def mirror(points):
    """场地系 → Arena 系（y 镜像）：(x, y) → (x, 15 − y)。"""
    return [(x, FIELD_H - y) for x, y in points]


def _center_of(zone):
    """取 zone 的参考中心：优先 x/y，否则用多边形顶点均值。"""
    if zone.get("x") is not None and zone.get("y") is not None:
        return (zone["x"], zone["y"])
    poly = zone.get("polygon") or []
    if not poly:
        return None
    return (sum(p[0] for p in poly) / len(poly), sum(p[1] for p in poly) / len(poly))


def nearest_tunnel_distance(cfg_tunnels, arena_zones, flip):
    """算 decision.yaml 每条隧道到 Arena 同前缀隧道族的最近距离。

    参数：
      cfg_tunnels — decision.yaml 的 tunnels 列表
      arena_zones — Arena zones 列表
      flip        — True 表示先把 decision.yaml 的点做 y 镜像再比
    返回：list of (隧道名, 最近距离 m, 命中的 Arena zone id)
    """
    fams = {}
    for z in arena_zones:
        if z["kind"] != "tunnel":
            continue
        # blue_road_tunnel_0 → 族名 "road"；red_near_tunnel_1 → "near"
        parts = z["id"].split("_")
        fams.setdefault(parts[1], []).append(z)

    rows = []
    for t in cfg_tunnels:
        name = t["name"]
        # own_road_tunnel → 族名 "road"；enemy_near_tunnel → "near"
        fam = name.split("_")[1]
        c = tuple(t["center"])
        c = mirror([c])[0] if flip else c
        best, best_id = float("inf"), "-"
        for z in fams.get(fam, []):
            zc = _center_of(z)
            if zc is None:
                continue
            d = math.dist(c, zc)
            if d < best:
                best, best_id = d, z["id"]
        rows.append((name, best, best_id))
    return rows


def draw(ax, geom, cfg, flip, title):
    """画一个面板。flip=True 时把 Arena 几何做 y 镜像（等价于把决策层点原样放上去）。"""
    def T(pts):
        return mirror(pts) if flip else list(pts)

    # 1) 场地边框
    w, h = geom["width"], geom["height"]
    ax.add_patch(plt.Rectangle((0, 0), w, h, fill=False, ec="#333", lw=1.6, zorder=5))

    # 2) 障碍/墙（矩形 + 旋转）
    for ob in geom["obstacles"]:
        cx, cy = T([(ob["x"], ob["y"])])[0]
        rot = -ob.get("rotation", 0.0) if flip else ob.get("rotation", 0.0)
        ax.add_patch(plt.Rectangle((cx - ob["w"] / 2, cy - ob["h"] / 2), ob["w"], ob["h"],
                                   angle=math.degrees(rot), fill=True, fc="#e8e8e8",
                                   ec="#bbb", lw=0.4, zorder=1))

    # 3) 区域多边形
    for z in geom["zones"]:
        poly = z.get("polygon")
        if not poly:
            continue
        pts = T(poly)
        color = ZONE_COLORS.get(z["kind"], "#dddddd")
        ax.add_patch(plt.Polygon(pts, closed=True, fc=color, ec="#888", lw=0.5,
                                 alpha=0.75, zorder=2))
        if z["kind"] in ("tunnel", "outpost", "supply", "high_point", "base"):
            cx = sum(p[0] for p in pts) / len(pts)
            cy = sum(p[1] for p in pts) / len(pts)
            ax.text(cx, cy, z["id"].replace("_", "\n", 1), fontsize=4.2, ha="center",
                    va="center", color="#111", zorder=6)

    # 4) 前哨 / 出生点
    for team, o in geom["outposts"].items():
        x, y = T([(o["x"], o["y"])])[0]
        ax.plot([x], [y], marker="*", ms=13, color="#ff9f43", mec="k", mew=0.6, zorder=8)
        ax.text(x, y + 0.45, f"{team}前哨", fontsize=6, ha="center", zorder=8)
    for team, slots in geom["spawn_points"].items():
        for slot, (x, y) in slots.items():
            x, y = T([(x, y)])[0]
            ax.plot([x], [y], marker="o", ms=3.5, color="#e74c3c" if team == "red" else "#2980b9",
                    zorder=7)

    # 5) 叠加 decision.yaml：隧道（原样，因为 Arena 已经翻转过）
    for t in cfg["tunnels"]:
        poly = t.get("corners") or []
        if poly:
            ax.add_patch(plt.Polygon(poly, closed=True, fill=False, ec="#c0392b",
                                     lw=1.5, ls="-", zorder=9))
        cx, cy = t["center"]
        ax.plot([cx], [cy], marker="x", ms=6, color="#c0392b", mew=1.6, zorder=10)
        ax.text(cx, cy - 0.55, t["name"], fontsize=5.5, ha="center", color="#c0392b", zorder=10)

    # 6) 叠加点位
    pts = [(p["p"][0], p["p"][1]) for p in cfg["points"] if "p" in p]
    if pts:
        ax.plot([p[0] for p in pts], [p[1] for p in pts], "o", ms=2.2,
                color="#2c3e50", zorder=6)
    # 7) 前哨 / 制高点
    if cfg["outposts"]:
        ax.plot([p[0] for p in cfg["outposts"]], [p[1] for p in cfg["outposts"]], "D",
                ms=6, mfc="none", mec="#8e44ad", mew=1.4, zorder=9)
    if cfg["high_ground"]:
        ax.add_patch(plt.Polygon(cfg["high_ground"], closed=True, fill=False,
                                 ec="#8e44ad", lw=1.2, ls="--", zorder=9))

    ax.set_xlim(-0.5, w + 0.5)
    ax.set_ylim(-0.5, h + 0.5)
    ax.set_aspect("equal")
    ax.set_title(title, fontsize=10)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.grid(alpha=0.15, lw=0.4)


def main():
    ap = argparse.ArgumentParser(description="Arena 几何 vs decision.yaml 对比图")
    ap.add_argument("--yaml", default=str(DEFAULT_YAML))
    ap.add_argument("--out", default=str(DEFAULT_OUT))
    ap.add_argument("--json", default=None, help="把 Arena 几何 dump 成 JSON")
    args = ap.parse_args()

    geom = load_arena_geometry()
    cfg = load_decision_yaml(args.yaml)
    print(f"Arena 场地 {geom['width']} x {geom['height']} m，"
          f"zones={len(geom['zones'])} obstacles={len(geom['obstacles'])}")

    if args.json:
        Path(args.json).write_text(json.dumps(geom, ensure_ascii=False, indent=1), encoding="utf-8")
        print(f"几何已写入 {args.json}")

    print("\n=== decision.yaml 每条隧道 → Arena 同族隧道最近距离 ===")
    print(f"{'隧道名':<20} {'恒等映射':>18} {'y 镜像':>18}")
    ident = nearest_tunnel_distance(cfg["tunnels"], geom["zones"], flip=False)
    flpd = nearest_tunnel_distance(cfg["tunnels"], geom["zones"], flip=True)
    for (n, d0, id0), (_, d1, id1) in zip(ident, flpd):
        print(f"{n:<20} {d0:7.2f} m {id0:<22} {d1:7.2f} m {id1:<22}")

    global plt
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt  # noqa: E402
    from matplotlib import font_manager  # noqa: E402

    # 中文字体：matplotlib 默认不索引 .ttc，必须显式注册，否则中文变成方框
    for cand in ("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
                 "/usr/share/fonts/opentype/noto/NotoSerifCJK-Regular.ttc"):
        if Path(cand).exists():
            font_manager.fontManager.addfont(cand)
            plt.rcParams["font.sans-serif"] = [font_manager.FontProperties(fname=cand).get_name()]
            break
    plt.rcParams["font.sans-serif"] += ["DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False

    fig, axes = plt.subplots(1, 2, figsize=(26, 8.2))
    draw(axes[0], geom, cfg, flip=False,
         title="假设 A：恒等映射（Arena 系 = 场地系）\n红框 = decision.yaml 隧道原样")
    draw(axes[1], geom, cfg, flip=True,
         title="假设 B：y 镜像（场地_y = 15 − Arena_y）\n红框 = decision.yaml 隧道原样，Arena 几何已翻转")
    fig.suptitle("Arena-1 引擎真实几何  vs  decision.yaml 隧道/点位", fontsize=13)
    fig.tight_layout()
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.out, dpi=150)
    print(f"\n对比图已写入 {args.out}")


if __name__ == "__main__":
    main()
