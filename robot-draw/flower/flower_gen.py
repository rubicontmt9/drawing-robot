# -*- coding: utf-8 -*-
"""4 色の花 (植木鉢つき) の線を作り、2 分に入るかを見積もる。
色ごとに 1 筆ずつ: 黒 = 鉢、緑 = 茎と葉 2 枚、赤 = 花びら (バラ曲線)、黄 = 真ん中のうずまき。
出力: flower_preview.png、flower_paths.json (単位 m、高さ HEIGHT に合わせる)"""
import json, math, os, sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager

HERE = os.path.dirname(os.path.abspath(__file__))
HEIGHT = float(sys.argv[1]) if len(sys.argv) > 1 else 0.60    # 絵の高さ [m]
PETALS = 5

# ---- 形 (花びらの長さ = 1 の単位で作り、あとで縮める) ----
def rose():
    # r = cos(5θ)、θ 0..π で 5 枚の花びらを 1 筆で
    # 真ん中 (r=0) から書き始めて真ん中で終える: 茎の先 → 花びら → うずまき の移動がほぼ 0 になる
    t0 = math.pi / (2 * PETALS)
    t = np.linspace(t0, t0 + math.pi, 600)
    r = np.cos(PETALS * t)
    p = np.stack([r * np.cos(t), r * np.sin(t)], 1)
    # 花びらの先を上に向ける (1 枚目の先が +x にあるので 90° 回す)
    c, s = math.cos(math.pi / 2), math.sin(math.pi / 2)
    return p @ np.array([[c, s], [-s, c]])


def spiral():
    t = np.linspace(0, 2.5 * 2 * math.pi, 300)
    r = 0.04 + 0.20 * t / t[-1]
    return np.stack([r * np.cos(t), r * np.sin(t)], 1)


def leaf(base, ang_deg, L, w, n=40):
    """茎の base から ang 方向に、長さ L・幅 w の葉を 1 周 (base に戻る)"""
    a = math.radians(ang_deg)
    d, nrm = np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])
    t = np.linspace(0, 1, n)
    out = [base + d * L * ti + nrm * w * math.sin(math.pi * ti) for ti in t]
    back = [base + d * L * ti - nrm * w * math.sin(math.pi * ti) for ti in t[::-1]]
    return np.array(out + back[1:])


def stem_with_leaves():
    # 鉢の口 (0,-2.2) から花の下 (0,-0.25) まで、ゆるい S 字。途中で葉を 2 枚
    ys = np.linspace(-2.2, -0.25, 200)
    xs = 0.08 * np.sin((ys + 2.2) / 1.95 * 2 * math.pi)
    stem = np.stack([xs, ys], 1)
    i1, i2 = 45, 95          # 葉の付け根 (花びらに掛からない高さ)
    return np.vstack([stem[:i1], leaf(stem[i1], 35, 0.75, 0.22), stem[i1 + 1:i2],
                      leaf(stem[i2], 160, 0.6, 0.2), stem[i2 + 1:]])


def pot():
    # 台形の鉢 + 縁。奇数の辺が集まる (±0.5,-2.4) を始点と終点にすると 1 筆で描ける。
    # 終点 (0.5,-2.4) は茎の書き始め (0,-2.2) の近く
    return np.array([[-0.5, -2.4], [-0.4, -3.0], [0.4, -3.0], [0.5, -2.4], [0.6, -2.4], [0.6, -2.2],
                     [-0.6, -2.2], [-0.6, -2.4], [-0.5, -2.4], [0.5, -2.4]])


STROKES = [('黒', pot()), ('緑', stem_with_leaves()), ('赤', rose()), ('黄', spiral())]
COL = {'黒': '#222222', '緑': '#2e9e44', '赤': '#e02828', '黄': '#e8b400'}

allp = np.vstack([s for _, s in STROKES])
lo, hi = allp.min(0), allp.max(0)
k = HEIGHT / (hi[1] - lo[1])
STROKES = [(c, (s - [0, lo[1]]) * k) for c, s in STROKES]      # 鉢の底を y=0 に

# スタート地点 (ペン先の位置) と向き。ここから出て、描き終わったらここへ戻り、同じ向きに直す
START = np.array([0.0, -0.05])          # 鉢の底の 5cm 下
START_HEAD = math.pi / 2                # +y (絵の上) を向いて置く

# ---- 2 分の見積り (cowtion/trace.py と同じ考え方) ----
TREAD, T_LIMIT, T_PEN, T_COLOR = 0.12, 120.0, 0.4, 1.5


def turn(a, b):
    return abs((b - a + math.pi) % (2 * math.pi) - math.pi)


draw = jump = theta = 0.0
pos, head = START.copy(), START_HEAD
for _, s in STROKES:
    v = s[0] - pos
    if np.hypot(*v) > 1e-6:                      # ペンを上げて書き始めへ
        h = math.atan2(v[1], v[0]); theta += turn(head, h); head = h
        jump += float(np.hypot(*v))
    d = np.diff(s, axis=0)
    d = d[np.hypot(d[:, 0], d[:, 1]) > 1e-9]
    for dx, dy in d:
        h = math.atan2(dy, dx); theta += turn(head, h); head = h
    draw += float(np.hypot(d[:, 0], d[:, 1]).sum())
    pos = s[-1]
# 帰還: ペンを上げたままスタートへ戻り、置いたときの向きに直す
v = START - pos
h = math.atan2(v[1], v[0]); theta += turn(head, h)
theta += turn(h, START_HEAD)
ret = float(np.hypot(*v))
jump += ret
n_pen = len(STROKES) * 2
t_fixed = n_pen * T_PEN + (len(STROKES) - 1) * T_COLOR
wheel = draw + jump + TREAD / 2 * theta
v_need = wheel / (T_LIMIT - t_fixed)
rep = {'高さ_m': HEIGHT, '幅_m': round(float((hi[0] - lo[0]) * k), 3), '描く_m': round(draw, 2), '移動_m': round(jump, 2),
       '向き変え_回転': round(theta / 2 / math.pi, 1), '回転ぶん_m': round(TREAD / 2 * theta, 2),
       '帰還_m': round(ret, 2), '固定時間_s': t_fixed, '要る平均速度_mm_s': round(v_need * 1000)}
for c, s in STROKES:
    dd = np.diff(s, axis=0)
    rep[c + '_長さ_m'] = round(float(np.hypot(dd[:, 0], dd[:, 1]).sum()), 2)
print(json.dumps(rep, ensure_ascii=False))

# ---- 出力 ----
with open(os.path.join(HERE, 'flower_paths.json'), 'w', encoding='utf-8') as f:
    json.dump({'unit': 'm', 'start': START.tolist(), 'start_heading_deg': math.degrees(START_HEAD), 'return_to_start': True, 'order': [c for c, _ in STROKES], 'strokes': [{'pen': c, 'pts': s.round(5).tolist()} for c, s in STROKES]},
              f, ensure_ascii=False)
fp = font_manager.FontProperties(fname=r'C:\Windows\Fonts\meiryo.ttc')
fig, ax = plt.subplots(figsize=(5, 7), dpi=130)
prev = START.copy()
for i, (c, s) in enumerate(STROKES):
    ax.plot([prev[0], s[0, 0]], [prev[1], s[0, 1]], ls=':', lw=0.8, c='#999')
    ax.plot(s[:, 0], s[:, 1], c=COL[c], lw=2.2)
    ax.annotate('%d %s' % (i + 1, c), s[0], fontproperties=fp, fontsize=8, xytext=(4, -10), textcoords='offset points')
    prev = s[-1]
ax.plot([prev[0], START[0]], [prev[1], START[1]], ls='--', lw=0.8, c='#4a7fd4')
ax.annotate('', START + [0, 0.035], START, arrowprops=dict(arrowstyle='->', color='#4a7fd4', lw=1.5))
ax.plot(*START, 'o', c='#4a7fd4', ms=6)
ax.annotate('スタート / ゴール', START, fontproperties=fp, fontsize=8, xytext=(8, -4), textcoords='offset points', color='#4a7fd4')
ax.set_aspect('equal')
ax.set_title('花 高さ %.0f cm: 要る平均速度 %d mm/s (点線: ペンを上げて移動、青の破線: 帰還)' % (HEIGHT * 100, rep['要る平均速度_mm_s']),
             fontproperties=fp, fontsize=9)
ax.set_xlabel('m'); ax.grid(alpha=0.3)
fig.tight_layout()
fig.savefig(os.path.join(HERE, 'flower_preview.png'))
