# -*- coding: utf-8 -*-
"""stl/print/*.stl (刷る向き) → 3mf/部品ごと + Neptune 4 Plus の台に並べた 一式.3mf (カラーは 4 個)
並べた様子は 3mf/配置.png"""
import os, json
import numpy as np
import trimesh
from orient_stl import DOWN
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
from matplotlib import font_manager

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, 'stl', 'print')
OUT = os.path.join(HERE, '3mf')
BED = 320.0          # Neptune 4 Plus 320×320
MARGIN, GAP = 15.0, 8.0

os.makedirs(OUT, exist_ok=True)
for f in os.listdir(OUT):
    if f.endswith('.3mf') or f.endswith('.png'):
        os.remove(os.path.join(OUT, f))

parts, res = [], {}
for f in sorted(os.listdir(SRC)):
    if not f.endswith('.stl'):
        continue
    name = f[:-4]
    # 組立位置の STL から刷る向きまでの変換を 1 本の行列にまとめる (Fusion に並べるとき使う)
    m = trimesh.load(os.path.join(HERE, 'stl', name + '_asm.stl'))
    M = trimesh.geometry.align_vectors(np.array(DOWN[name], float), np.array([0, 0, -1.0]))
    m.apply_transform(M)
    T = trimesh.transformations.translation_matrix(-m.bounds[0]); m.apply_transform(T); M = T @ M
    # 台の上で長い辺を x に (棚詰めの効率のため)
    if m.extents[1] > m.extents[0] * 1.15:
        Rz = trimesh.transformations.rotation_matrix(np.pi / 2, [0, 0, 1]); m.apply_transform(Rz); M = Rz @ M
        T = trimesh.transformations.translation_matrix(-m.bounds[0]); m.apply_transform(T); M = T @ M
    m.metadata['M'] = M
    m.export(os.path.join(OUT, name + '.3mf'))
    n = 4 if name == 'カラー' else 1
    for k in range(n):
        parts.append((name if n == 1 else '%s%d' % (name, k + 1), m))
    res[name] = {'count': n, 'size_mm': [round(v, 1) for v in m.extents]}

# 棚詰め: 奥行きの大きい順
parts.sort(key=lambda p: (-p[1].extents[1], -p[1].extents[0]))
use = BED - 2 * MARGIN
placed, x, y, row_h = [], 0.0, 0.0, 0.0
for name, m in parts:
    w, d = m.extents[0], m.extents[1]
    if x > 0 and x + w > use:
        x, y, row_h = 0.0, y + row_h + GAP, 0.0
    placed.append((name, m, x, y))
    x += w + GAP
    row_h = max(row_h, d)
tot_w = max(px + m.extents[0] for _, m, px, _ in placed)
tot_d = max(py + m.extents[1] for _, m, _, py in placed)
ox, oy = (BED - tot_w) / 2, (BED - tot_d) / 2     # 台の中央に寄せる
if tot_w > use or tot_d > use:
    raise SystemExit('台に乗らない: %.1f x %.1f' % (tot_w, tot_d))

scene = trimesh.Scene()
fp = font_manager.FontProperties(fname=r'C:\Windows\Fonts\meiryo.ttc')
fig, ax = plt.subplots(figsize=(8, 8), dpi=130)
ax.add_patch(plt.Rectangle((0, 0), BED, BED, fill=False, lw=1.5, ec='#555'))
ax.add_patch(plt.Rectangle((MARGIN, MARGIN), use, use, fill=False, lw=0.8, ls='--', ec='#aaa'))
cols = plt.cm.tab10.colors
layout = []
for i, (name, m, px, py) in enumerate(placed):
    mm = m.copy()
    mm.apply_translation([ox + px, oy + py, 0])
    scene.add_geometry(mm, node_name=name, geom_name=name)
    tri = mm.vertices[mm.faces][:, :, :2]
    up = mm.face_normals[:, 2] > 1e-3
    ax.add_collection(PolyCollection(tri[up], facecolors=cols[i % 10], edgecolors='none', alpha=0.55))
    b = mm.bounds
    ax.text((b[0][0] + b[1][0]) / 2, (b[0][1] + b[1][1]) / 2, '%s\n高さ %.0f' % (name, mm.extents[2]),
            ha='center', va='center', fontproperties=fp, fontsize=8)
    Mt = trimesh.transformations.translation_matrix([ox + px, oy + py, 0]) @ m.metadata['M']
    layout.append({'name': name, 'x': round(b[0][0], 1), 'y': round(b[0][1], 1),
                   'size': [round(v, 1) for v in mm.extents],
                   'src': 'カラー0' if name.startswith('カラー') else name, 'M_mm': Mt.tolist()})
ax.set_xlim(-5, BED + 5)
ax.set_ylim(-5, BED + 5)
ax.set_aspect('equal')
ax.set_title('Neptune 4 Plus 320×320 に並べた印刷部品 (上から見た図、点線は端から 15mm)', fontproperties=fp, fontsize=10)
ax.set_xlabel('x mm')
ax.set_ylabel('y mm')
fig.tight_layout()
fig.savefig(os.path.join(OUT, '配置.png'))

scene.export(os.path.join(OUT, '一式.3mf'))
chk = trimesh.load(os.path.join(OUT, '一式.3mf'))
res['一式'] = {'objects': len(chk.geometry), 'footprint_mm': [round(tot_w, 1), round(tot_d, 1)],
              'max_h_mm': round(max(m.extents[2] for _, m, _, _ in placed), 1)}
res['layout'] = layout
# 重なり確認 (外接箱どうし)
ov = []
for i in range(len(layout)):
    for j in range(i + 1, len(layout)):
        a, b = layout[i], layout[j]
        if a['x'] < b['x'] + b['size'][0] and b['x'] < a['x'] + a['size'][0] and \
           a['y'] < b['y'] + b['size'][1] and b['y'] < a['y'] + a['size'][1]:
            ov.append((a['name'], b['name']))
res['overlap'] = ov
with open(os.path.join(OUT, 'layout.json'), 'w', encoding='utf-8') as f:
    json.dump({'bed': BED, 'parts': layout}, f, ensure_ascii=False, indent=1)
for l in layout:
    l.pop('M_mm')
print(json.dumps(res, ensure_ascii=False))
