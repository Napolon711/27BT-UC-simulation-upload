"""重新生成候选点（均匀撒点）。

要点：
- 分层网格 + 抖动，保证间距接近，不再"随机抽 120 个"导致有的地方挤、有的地方空；
- 排除：结构体、三条隧道折叠区（含 0.45 m 余量）、关键设施 0.9 m、Arena forbidden 区；
- 坐标系与 docs/field/README.md 一致：我方在 x 大的一侧。
用法：python3 docs/field/gen_candidates.py
"""
import csv
import math
import os
from pathlib import Path
import random
import sys

# Historical exploration only; current vehicle points come from referee_geometry.yaml.
sys.path.insert(0, str(Path(os.environ.get('ARENA_ROOT', '/home/chengdong/rl_workspace/arena1_sim')) / 'scripts'))
import chapter4_2027_layout as L                      # noqa: E402

A = L.make_arena()
W, H = 28.0, 15.0
MIR = lambda x: W - x                                # noqa: E731
random.seed(2027)

def in_poly(x, y, poly):
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            if x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
                inside = not inside
    return inside

def elevation(x, y):
    z = 0.0
    for t in A['terrain']:
        if t.get('elevation', 0) > z and in_poly(x, y, t['polygon']):
            z = t['elevation']
    return z

# 6 条隧道的折叠区（我方 3 条 + 敌方 3 条），与 tunnels.yaml 一致
TUNNELS = [((18.18, 11.50), (19.18, 14.00)),   # own_road（北）
           ((11.50, 13.08), (15.50, 13.84)),   # own_near
           ((12.50, 13.94), (15.50, 14.94)),   # own_far
           ((8.82, 1.00), (9.82, 3.50)),       # enemy_road（南，旋转 180°）
           ((12.50, 1.16), (16.50, 1.92)),     # enemy_near
           ((12.50, 0.06), (15.50, 1.06))]     # enemy_far

def tunnel_dist(x, y):
    """到最近隧道折叠区矩形的距离（在区内为 0）"""
    best = 1e9
    for (x0, y0), (x1, y1) in TUNNELS:
        dx = max(x0 - x, 0.0, x - x1)
        dy = max(y0 - y, 0.0, y - y1)
        best = min(best, math.hypot(dx, dy))
    return best

def near_tunnel(x, y, m=0.45):
    return tunnel_dist(x, y) < m

# 关键设施（我方 + 敌方，已镜像到本坐标系）
KEY = [(17.02, 11.40), (25.59, 7.50), (21.43, 7.50), (26.60, 13.00),
       (26.70, 2.90), (14.00, 7.50), (10.98, 3.60), (2.41, 7.50),
       (6.57, 7.50), (1.40, 2.00), (1.30, 12.10)]

def near_key(x, y, m=0.9):
    return any(math.hypot(x - a, y - b) < m for a, b in KEY)

# Arena 的 forbidden 矩形（镜像 x）
FORB = []
for f in A['forbidden']:
    x0, x1 = MIR(f['x'] + f['w']), MIR(f['x'])
    FORB.append((x0, f['y'], x1, f['y'] + f['h']))

def in_forbidden(x, y, m=0.30):
    return any(x0 - m <= x <= x1 + m and y0 - m <= y <= y1 + m
               for x0, y0, x1, y1 in FORB)

# 起伏路段（坡道 + 颠簸段）：不撒点
RAMPS = []
for t in A['terrain']:
    if t.get('kind') in ('ramp', 'bumps'):
        poly = [(MIR(px), py) for px, py in t['polygon']]
        RAMPS.append(poly)

def in_ramp(x, y):
    return any(in_poly(x, y, poly) for poly in RAMPS)

def free(x, y):
    if not (0.55 <= x <= W - 0.55 and 0.55 <= y <= H - 0.55):
        return False
    if near_tunnel(x, y) or near_key(x, y) or in_forbidden(x, y):
        return False
    if in_ramp(x, y):                    # 起伏路段（坡道/颠簸）不撒点
        return False
    if elevation(x, y) >= 0.55:          # 0.15~0.40 是能开的抬升面，0.6+ 才是爬不上去的台子
        return False
    return True

def scatter(pts, step, jit, min_d, zone=None):
    """zone=(内层判断函数, 外圈排除带宽)：None = 全场地粗撒"""
    y = 0.6 + step / 2
    while y < H - 0.5:
        x = 0.6 + step / 2
        while x < W - 0.5:
            jx = x + random.uniform(-jit, jit)
            jy = y + random.uniform(-jit, jit)
            ok_zone = True
            if zone is not None:
                ok_zone = zone(jx, jy)
            if ok_zone and free(jx, jy) and \
               all(math.hypot(jx - px, jy - py) >= min_d for px, py in pts):
                pts.append((round(jx, 2), round(jy, 2)))
            x += step
        y += step

BAND = 3.2          # 隧道附近 3.2 m 内加密
ROAD_BAND = 2.2     # 公路隧道附近再加密一次
ROAD = [((18.18, 11.50), (19.18, 14.00)), ((8.82, 1.00), (9.82, 3.50))]

def road_dist(x, y):
    best = 1e9
    for (x0, y0), (x1, y1) in ROAD:
        dx = max(x0 - x, 0.0, x - x1)
        dy = max(y0 - y, 0.0, y - y1)
        best = min(best, math.hypot(dx, dy))
    return best
pts = []
# 第一遍：全场地粗撒，隧道附近留白给第二遍
scatter(pts, 1.88, 0.50, 1.15, zone=lambda x, y: tunnel_dist(x, y) > BAND)
# 第二遍：隧道附近加密（公路隧道留出来给第三遍）
scatter(pts, 0.95, 0.20, 0.70,
        zone=lambda x, y: tunnel_dist(x, y) <= BAND and road_dist(x, y) > ROAD_BAND)
# 第三遍：公路隧道附近再加密
scatter(pts, 0.78, 0.15, 0.55, zone=lambda x, y: road_dist(x, y) <= ROAD_BAND)

pts.sort(key=lambda p: (-p[1], p[0]))    # 从上到下、从左到右编号
side = lambda x: 'own' if x >= 17.0 else ('enemy' if x <= 11.0 else 'mid')  # noqa: E731

base = '/home/chengdong/27BT-UC/docs/field/'
with open(base + 'candidates.csv', 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['id', 'x', 'y', 'terrain_hint', 'x_side_hint'])
    for i, (x, y) in enumerate(pts, 1):
        th = 'high' if elevation(x, y) >= 0.15 else 'low'
        w.writerow([f'P{i:03d}', f'{x:.2f}', f'{y:.2f}', th, side(x)])

with open(base + 'candidates.yaml', 'w') as f:
    f.write("# 候选点位（均匀撒点，已避开结构/隧道/关键设施/forbidden 区）\n")
    f.write("# 坐标系：我方在 x 大的一侧；敌方 = x → 28−x\n")
    f.write("# 需要你判断每个点的 region / zone / phases\n")
    f.write("#   region: own_low / own_high / mid / enemy_low / enemy_high\n")
    f.write("#   zone:   home / patrol / outpost / hole / supply / high\n")
    f.write("#   phases: [pre, outpost, post, late]\n")
    f.write("# 提示：terrain_hint=该点地形高度（high≥0.15m）；x_side_hint=按 x 粗分（我方 x≥17 / mid 11~17 / 敌方 x≤11）\n")
    f.write("points:\n")
    for i, (x, y) in enumerate(pts, 1):
        th = 'high' if elevation(x, y) >= 0.15 else 'low'
        f.write(f"  - {{id: P{i:03d}, x: {x}, y: {y}, region: TO_FILL, zone: TO_FILL, "
                f"phases: [pre, outpost, post, late]}}   # {th}, {side(x)}\n")

print(f"候选点 {len(pts)} 个（隧道 3.2 m 内加密）")
print("我方", sum(1 for x, _ in pts if side(x) == 'own'),
      "中路", sum(1 for x, _ in pts if side(x) == 'mid'),
      "敌方", sum(1 for x, _ in pts if side(x) == 'enemy'))
