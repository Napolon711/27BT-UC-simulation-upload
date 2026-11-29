#!/usr/bin/env python3
"""从 STL 生成"高地"几何候选（供 decision.yaml 的 high_ground 多边形用）。

用法:
    python3 gen_high_ground.py --stl /home/chengdong/RMUC2027_V1.0.0.STL \
        --band 0.45 0.65 --res 0.10 --out high_ground_check.png

做的事（三步，每步都能单独看）：
 1. 顶面栅格：只取法向近竖直(|nz|>0.85)的三角面，把它们的 z 刷进 0.1 m 栅格，取最大值。
    → 得到"俯视高度图"（含头顶结构，所以高位结构会污染，见注意事项）
 2. 连通域：在 [band_lo, band_hi] 高度带里取掩码，形态学闭/开各 2 次，取最大连通块。
 3. 轮廓：取掩码边界格，按 0.5 m 网格简化成顶点序列（写进 yaml 的格式）。

注意事项（重要）：
 - STL 坐标是 mm，x 0–28 m、y 0–16 m；**场地 y = STL y − 0.5**（交接文档 §2.2）。
 - "顶面"用 max z，会把头顶横梁/灯架算进来（例：中央高地中心 (14,7.5) 顶面 3.11 m）。
   所以判"可站高度"要么把 z 上限卡在 ~1.5 m，要么用"该格最大水平面"而不是最大 z。
 - 高度带阈值决定轮廓：0.45 m 与 0.30 m 得到的形状完全不同，**必须由用户指定口径**。
"""
import argparse
import numpy as np

def load_top(stl, res, zmax):
    N = 7522648
    dt = np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
    mm = np.memmap(stl, dtype=dt, mode='r', offset=84, shape=(N,))
    NX, NY = int(28.0 / res), int(16.0 / res)
    top = np.zeros((NY, NX), dtype=np.float32)
    for i in range(0, N, 400_000):
        t = mm[i:i + 400_000]
        flat = t[np.abs(t['n'][:, 2]) > 0.85]
        if not len(flat):
            continue
        v = flat['v'].astype(np.float32) / 1000.0
        z = v[:, :, 2].mean(1)
        keep = z <= zmax
        if not keep.any():
            continue
        v, z = v[keep], z[keep]
        cx = np.clip((v[:, :, 0].mean(1) / res).astype(np.int32), 0, NX - 1)
        cy = np.clip((v[:, :, 1].mean(1) / res).astype(np.int32), 0, NY - 1)
        x0 = np.clip((v[:, :, 0].min(1) / res).astype(np.int32), 0, NX - 1)
        x1 = np.clip((v[:, :, 0].max(1) / res).astype(np.int32), 0, NX - 1)
        y0 = np.clip((v[:, :, 1].min(1) / res).astype(np.int32), 0, NY - 1)
        y1 = np.clip((v[:, :, 1].max(1) / res).astype(np.int32), 0, NY - 1)
        small = (x1 - x0 <= 1) & (y1 - y0 <= 1)
        np.maximum.at(top, (cy[small], cx[small]), z[small])
        for k in np.nonzero(~small)[0]:
            top[y0[k]:y1[k] + 1, x0[k]:x1[k] + 1] = np.maximum(
                top[y0[k]:y1[k] + 1, x0[k]:x1[k] + 1], z[k])
    return top

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--stl', required=True)
    ap.add_argument('--band', nargs=2, type=float, default=[0.45, 0.65])
    ap.add_argument('--res', type=float, default=0.10)
    ap.add_argument('--zmax', type=float, default=1.5, help='忽略高于此值的面（挡头顶结构）')
    ap.add_argument('--out', default='high_ground_check.png')
    a = ap.parse_args()

    from scipy import ndimage
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    top = load_top(a.stl, a.res, a.zmax)
    mask = (top >= a.band[0]) & (top <= a.band[1])
    mask = ndimage.binary_opening(ndimage.binary_closing(mask, iterations=2), iterations=2)
    lab, n = ndimage.label(mask)
    if n == 0:
        print('该高度带内没有连通块，换个 band 试试')
        return
    sizes = ndimage.sum(mask, lab, range(1, n + 1))
    order = np.argsort(sizes)[::-1]
    NY, NX = top.shape
    print(f'高度带 {a.band[0]}–{a.band[1]} m，连通块 {n} 个，最大：')
    for k in order[:5]:
        ys, xs = np.nonzero(lab == k + 1)
        print(f'  面积 {sizes[k]*a.res*a.res:6.1f} m²  x {xs.min()*a.res:5.2f}–{xs.max()*a.res:5.2f}'
              f'  y {ys.min()*a.res-0.5:5.2f}–{ys.max()*a.res-0.5:5.2f}')

    fig, ax = plt.subplots(figsize=(13, 7.5))
    ax.imshow(np.where(top < 0.02, np.nan, top), origin='lower',
              extent=[0, 28, -0.5, 15.5], cmap='terrain', vmin=0, vmax=1.6)
    ax.contour(np.linspace(0.05, 27.95, NX), np.linspace(-0.45, 15.45, NY),
               np.nan_to_num(top, nan=-9), [a.band[0]], colors='m', linewidths=2)
    ax.contourf(np.linspace(0.05, 27.95, NX), np.linspace(-0.45, 15.45, NY),
                (lab == order[0] + 1).astype(float), [0.5, 1.5], colors='none', hatches=['///'])
    ax.set_xticks(range(0, 29, 2)); ax.set_yticks(range(0, 16, 2)); ax.grid(alpha=.25)
    ax.set_title(f'high band {a.band[0]}-{a.band[1]} m (hatched) / magenta = {a.band[0]} m contour')
    fig.tight_layout(); fig.savefig(a.out, dpi=110)
    print('saved', a.out)

if __name__ == '__main__':
    main()
