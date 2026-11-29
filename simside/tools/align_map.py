#!/usr/bin/env python3
"""把"导航建图坐标系"对齐到"现在的场地坐标系"。

用法：
  # 1) 写一个对应表（**洞中心**：隧道名 → 建图系里的坐标），至少 2 个，建议 3 个以上分散的洞
  cat > pairs.csv <<'EOF'
  id,map_x,map_y
  own_road_tunnel,3.42,1.05
  enemy_road_tunnel,-2.10,4.77
  enemy_near_tunnel,1.20,-3.31
  EOF

  # 2) 解算（场地系坐标自动从 decision.yaml 的 tunnels[].center「洞中心」取）
  python3 tools/align_map.py pairs.csv

  # 3) 结果直接写进 decision.yaml
  python3 tools/align_map.py pairs.csv --write

说明：
- 只解 **旋转 + 平移**（dx, dy, dyaw_deg），不解缩放：两边都是米制，建图不该有尺度差；
  若确实有尺度漂移，加 --scale 会同时解出 s，并提示写进 yaml 前需要扩展字段。
- 2 个点 → 唯一解；≥3 个点 → 最小二乘，并给出每个点的残差（超 5 cm 就要查是哪个点标错了）。
- 对齐后 apply_frame_transform() 会把 points / tunnels / keepouts / high_ground / outposts 一起搬过去。
"""
import argparse, csv, io, math, sys

YAML = '/home/chengdong/27BT-UC/src/sentry_decide/config/decision.yaml'


def load_field():
    """用**洞中心**当对齐基准：场地系坐标取自 decision.yaml 的 tunnels[].center。"""
    import yaml as _yaml
    cfg = _yaml.safe_load(io.open(YAML, encoding='utf-8'))
    return {t['name']: (float(t['center'][0]), float(t['center'][1]))
            for t in cfg.get('tunnels', [])}


def solve(pairs, use_scale=False):
    n = len(pairs)
    px = sum(p[0] for p, _ in pairs) / n
    py = sum(p[1] for p, _ in pairs) / n
    qx = sum(q[0] for _, q in pairs) / n
    qy = sum(q[1] for _, q in pairs) / n
    sxx = sxy = 0.0
    num = den = 0.0
    for (p, q) in pairs:
        ax, ay = p[0] - px, p[1] - py
        bx, by = q[0] - qx, q[1] - qy
        num += ax * by - ay * bx          # 叉积：解 θ
        den += ax * bx + ay * by          # 点积
        sxx += ax * ax + ay * ay
    theta = math.atan2(num, den)
    s = 1.0
    if use_scale:
        s = math.hypot(num, den) / sxx if sxx > 0 else 1.0
    c, sn = math.cos(theta), math.sin(theta)
    tx = qx - s * (c * px - sn * py)
    ty = qy - s * (sn * px + c * py)
    return theta, s, tx, ty


def residuals(pairs, theta, s, tx, ty):
    c, sn = math.cos(theta), math.sin(theta)
    out = []
    for (p, q) in pairs:
        mx = s * (c * p[0] - sn * p[1]) + tx
        my = s * (sn * p[0] + c * p[1]) + ty
        out.append((math.hypot(mx - q[0], my - q[1])))
    return out


def write_yaml(dx, dy, dyaw):
    """把 field_to_map 写进 decision.yaml（只改那 4 行，不碰别的）。"""
    import re
    s = io.open(YAML, encoding='utf-8').read()
    block = (f"field_to_map:\n  enabled: true\n  dx: {dx:.4f}\n"
             f"  dy: {dy:.4f}\n  dyaw_deg: {dyaw:.4f}\n")
    new, n = re.subn(r"field_to_map:\n(?:  .*\n)+", block, s, count=1)
    if n != 1:
        sys.exit('没找到 field_to_map 块，请手工改')
    io.open(YAML, 'w', encoding='utf-8').write(new)
    print(f'已写入 {YAML}：dx={dx:.4f} dy={dy:.4f} dyaw_deg={dyaw:.4f}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('pairs', help='CSV：id,map_x,map_y（建图坐标系下的对正点）')
    ap.add_argument('--scale', action='store_true', help='同时解尺度（默认不解）')
    ap.add_argument('--write', action='store_true', help='写回 decision.yaml 的 field_to_map')
    a = ap.parse_args()

    field = load_field()
    pairs, ids = [], []
    for r in csv.DictReader(io.open(a.pairs, encoding='utf-8')):
        i = r['id'].strip()
        if i.startswith('#'):
            continue
        if i not in field:
            sys.exit(f'未知隧道名: {i}（可选：' + ', '.join(field) + '）')
        pairs.append((field[i], (float(r['map_x']), float(r['map_y']))))
        ids.append(i)
    if len(pairs) < 2:
        sys.exit('至少给 2 个洞中心；建议 3 个以上分散的洞')

    theta, s, tx, ty = solve(pairs, a.scale)
    res = residuals(pairs, theta, s, tx, ty)
    deg = math.degrees(theta)
    print(f'解算结果（{len(pairs)} 个点）')
    print(f'  dx      = {tx:+.4f} m')
    print(f'  dy      = {ty:+.4f} m')
    print(f'  dyaw    = {deg:+.4f} deg')
    if a.scale:
        print(f'  scale   = {s:.5f}   ← 非 1 说明建图有尺度漂移，yaml 需要扩字段')
    print('  残差（每个点，超 0.05 m 说明该点标错或建图严重失真）：')
    for i, r in zip(ids, res):
        print(f'    {i}: {r*100:.1f} cm')
    print(f'  最大残差 {max(res)*100:.1f} cm')
    if a.write:
        write_yaml(tx, ty, deg)


if __name__ == '__main__':
    main()
