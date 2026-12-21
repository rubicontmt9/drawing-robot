"""鉢つきの花 (4 色) の軌道計画 (設計製作論1 軌道計画レポート用).

図形は robot-draw/flower/flower_paths.json (flower_gen.py が作る, 高さ 0.60 m, 単位 m) を使う.
車軸中心 (= ペン先) が線の上を走るように, 線を
  直線 / 曲線 (曲率に合わせて減速) / その場回転 (角で向きを変える) / 停止 (色替え・ペン上げ下げ)
のサブ軌道に分け, それぞれを加減速つきの速度パターンで計画する.
逆運動学で左右の車輪速度 Vr, Vl を求め, 順運動学 + 数値積分 (Excel シートと同じ中点法) で軌跡を確かめる.

出力 (このフォルダ):
  plan.csv       時刻, Vr, Vl, v, ω, サブ軌道番号, ペン
  Data.csv       Vr, Vl [m/s] だけ (Excel の B, C 列に貼れる / Lect-3 の Data.csv と同じ形)
  path_data.h    Lect-3 の形式 (velo_data[] = {右, 左} [mm/s], MaxNum)
  segments.csv   サブ軌道の一覧
  fig_*.png      レポート用の図
"""
import csv
import json
import sys
import math
from pathlib import Path

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

# LaTeX 風の白背景の図: 欧文と数式は Computer Modern, 和文はメイリオ
plt.rcParams.update({
    "font.family": ["cmr10", "Meiryo"],
    "mathtext.fontset": "cm",
    "axes.formatter.use_mathtext": True,
    "axes.unicode_minus": True,
    "font.size": 10,
    "axes.linewidth": 0.8,
    "axes.facecolor": "white",
    "figure.facecolor": "white",
    "xtick.direction": "in", "ytick.direction": "in",
    "xtick.top": True, "ytick.right": True,
    "legend.frameon": True, "legend.edgecolor": "black", "legend.fancybox": False,
    "legend.framealpha": 1.0,
    "pdf.fonttype": 42,
    "savefig.dpi": 300,
})
HERE = Path(__file__).parent
SRC = HERE.parent / "robot-draw" / "flower" / "flower_paths.json"

# ===== ロボットの諸元 (実測) =====
L = 0.146          # 車輪間距離 [m] (左右タイヤの中心間)
D = 0.051          # 車輪径 [m]

# ===== 計画の条件 =====
DT = 0.1           # 速度指令の周期 [s] (軌道制御プログラムは 100 ms ごとに次のデータへ進む)
V_MAX = 0.15       # 車軸中心の最高速度 [m/s]
VW_MAX = 0.25      # 車輪速度の上限 [m/s] (曲線で外側の車輪がこれを超えないよう減速する)
A_MAX = 0.3        # 加速度 [m/s^2] (0 → 0.15 m/s に 0.5 s)
W_SPIN = 1.5       # その場回転の角速度 [rad/s] (車輪 ±0.11 m/s)
AW_MAX = 3.0       # その場回転の角加速度 [rad/s^2]
SMOOTH = 0.015     # 曲線の向きをならす幅 [m]
CORNER_DEG = 12.0  # 線の向きがこれ以上折れる所は「角」としてその場回転にする
T_DOWN = 2.0       # 色を選んでペンを下ろす停止 [s]
T_UP = 1.0         # ペンを上げる停止 [s]

PEN_COL = {"黒": "#222222", "緑": "#2e9e44", "赤": "#e02828", "黄": "#e8b400", "上": None}
PEN_NAME = {"黒": "黒 (鉢)", "緑": "緑 (茎・葉)", "赤": "赤 (花びら)", "黄": "黄 (中心)", "上": "ペン上げ"}

src = json.load(open(SRC, encoding="utf-8"))
START = np.array(src["start"])
H0 = math.radians(src["start_heading_deg"])
# 使い方: python plan_flower.py [倍率] [出力フォルダ]  (省略で 1.0 倍, このフォルダ = レポートの図)
# 倍率はスタート点を中心に図形を縮める/広げる (課題5 で小さく描く用)
SCALE = float(sys.argv[1]) if len(sys.argv) > 1 else 1.0
OUT = Path(sys.argv[2]) if len(sys.argv) > 2 else HERE
OUT.mkdir(parents=True, exist_ok=True)
# 3 つ目の引数: 車輪速度の上限 [m/s] (曲線だけ遅くする。省略で 0.25 = レポートの計画)
if len(sys.argv) > 5:      # 車輪間距離の実効値 [m] (回転テストで合わせた値. 実機用のデータだけに使う)
    L = float(sys.argv[5])
if len(sys.argv) > 3:
    VW_MAX = float(sys.argv[3])
STROKES = [(s["pen"], START + (np.array(s["pts"]) - START) * SCALE) for s in src["strokes"]]


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ---------------------------------------------------------------------------
# サブ軌道 = 進む量 s と向き θ を, 進み具合 u (0..U) の関数として持つ. 速度の上限 vlim(u) もつける.
segments = []


def add_path(pts, pen, kind, note):
    """点列に沿って進むサブ軌道 (直線 / 曲線)."""
    d = np.diff(pts, axis=0)
    ds = np.hypot(d[:, 0], d[:, 1])
    keep = ds > 1e-7
    d, ds = d[keep], ds[keep]
    h = np.unwrap(np.arctan2(d[:, 1], d[:, 0]))
    s = np.concatenate([[0], np.cumsum(ds)])
    if len(h) == 1:          # 直線
        us = np.array([0.0, s[-1]])
        th = np.array([h[0], h[0]])
    else:
        # 曲線: 1 mm ごとに取り直し, 向きを SMOOTH [m] の幅でならす (点列の折れを滑らかな曲率にする)
        us = np.linspace(0, s[-1], max(int(s[-1] / 1e-3), 3) + 1)
        th = h[np.minimum(np.searchsorted(s, us, side="right") - 1, len(h) - 1)]
        k = max(int(SMOOTH / (us[1] - us[0])), 1) | 1
        pad = np.concatenate([np.full(k // 2, th[0]), th, np.full(k // 2, th[-1])])
        th = np.convolve(pad, np.ones(k) / k, mode="valid")
        # 始めと終わりの向きは元の線と同じにする (角での回転角がずれないように)
        f = us / us[-1]
        th = th + (h[0] - th[0]) * (1 - f) + (h[-1] - th[-1]) * f
    kap = np.gradient(th, us) if len(us) > 2 else np.zeros_like(us)
    vlim = np.minimum(V_MAX, VW_MAX / (1 + L / 2 * np.abs(kap)))
    segments.append(dict(kind=kind, pen=pen, note=note, u=us, s=us.copy(), th=th, vlim=vlim,
                         amax=A_MAX, length=float(s[-1]), angle=float(th[-1] - th[0]),
                         kmax=float(np.abs(kap).max()), p0=pts[0], p1=pts[-1]))


def add_spin(dth, pen, note):
    if abs(dth) < 1e-6:
        return
    u = np.array([0, abs(dth)])
    segments.append(dict(kind="回転", pen=pen, note=note, u=u, s=np.zeros(2),
                         th=np.array([0, dth]), vlim=np.full(2, W_SPIN), amax=AW_MAX,
                         length=0.0, angle=float(dth), kmax=math.inf))


def add_pause(t, pen, note):
    segments.append(dict(kind="停止", pen=pen, note=note, T=t, length=0.0, angle=0.0))


# ---------------------------------------------------------------------------
# 図形をサブ軌道に分ける
def split_corners(pts):
    """向きが CORNER_DEG 以上折れる点で点列を分ける. [(点列, 次の角での回転角), ...]"""
    d = np.diff(pts, axis=0)
    ds = np.hypot(d[:, 0], d[:, 1])
    pts = np.vstack([pts[0], pts[1:][ds > 1e-7]])
    d = np.diff(pts, axis=0)
    h = np.arctan2(d[:, 1], d[:, 0])
    turn = wrap(np.diff(h))
    cuts = [0] + [i + 1 for i, a in enumerate(turn) if abs(a) > math.radians(CORNER_DEG)] + [len(pts) - 1]
    out = []
    for a, b in zip(cuts[:-1], cuts[1:]):
        tr = float(turn[b - 1]) if b < len(pts) - 1 else 0.0
        out.append((pts[a:b + 1], tr))
    return out, h


def kind_of(piece):
    d = np.diff(piece, axis=0)
    h = np.arctan2(d[:, 1], d[:, 0])
    return "直線" if len(piece) == 2 or np.ptp(np.unwrap(h)) < math.radians(2) else "曲線"


NOTES = {
    "黒": lambda i, n: f"鉢 辺 {i + 1}",
    "緑": None, "赤": lambda i, n: "花びら 5 枚 (バラ曲線 r = cos 5φ)", "黄": lambda i, n: "中心のうずまき",
}


GREEN_NOTES = ["茎 → 葉 1 (行き)", "葉 1 (帰り)", "茎", "葉 2 (行き)", "葉 2 (帰り)", "茎"]


def green_note(piece):
    """緑の 1 筆の中で, 茎か葉かを形から決める (葉の付け根は茎の上)."""
    x = piece[:, 0]
    return "茎" if np.abs(x).max() < 0.02 else "葉"


pos, head = START.copy(), H0
for pen, pts in STROKES:
    # ペンを上げたまま書き始めへ: 向く → 進む → 線の向きに合わせる → 色を選んでペンを下ろす
    v = pts[0] - pos
    if np.hypot(*v) > 1e-6:
        h = math.atan2(v[1], v[0])
        add_spin(wrap(h - head), "上", f"{PEN_NAME[pen]} の書き始めへ向く")
        add_path(np.array([pos, pts[0]]), "上", "直線", f"{PEN_NAME[pen]} の書き始めへ移動")
        head = h
    pieces, h = split_corners(pts)
    first = np.arctan2(*(pieces[0][0][1] - pieces[0][0][0])[::-1])
    add_spin(wrap(first - head), "上", "線の向きに合わせる")
    head = first
    add_pause(T_DOWN, "上", f"色を選ぶ ({pen})・ペンを下ろす")
    segments[-1]["color"] = pen
    for i, (piece, tr) in enumerate(pieces):
        k = kind_of(piece)
        if pen == "黒":
            note = f"鉢 {i + 1}"
        elif pen == "緑":
            note = GREEN_NOTES[i] if len(pieces) == len(GREEN_NOTES) else green_note(piece)
        else:
            note = NOTES[pen](i, len(pieces))
        add_path(piece, pen, k, note)
        dd = piece[-1] - piece[-2]
        head = math.atan2(dd[1], dd[0])
        if tr:
            add_spin(tr, pen, "角で向きを変える")
            head += tr
    pos = pts[-1]
    add_pause(T_UP, "上", "ペンを上げる")

# 帰還: スタートへ戻り, 置いたときの向きに直す
# 4 つ目の引数に noreturn を付けると, 描き終わった所で止まる (スタートへ戻らない)
if not (len(sys.argv) > 4 and sys.argv[4] == "noreturn"):
    v = START - pos
    h = math.atan2(v[1], v[0])
    add_spin(wrap(h - head), "上", "スタートへ向く")
    add_path(np.array([pos, START]), "上", "直線", "スタートへ戻る")
    add_spin(wrap(H0 - h), "上", "置いたときの向きに直す")

# ---------------------------------------------------------------------------
# 速度パターン: 上限 vlim(u) と加速度 amax で, 前後から台形を当てる (始めと終わりは 0)
def profile(seg):
    u, vlim, a = seg["u"], seg["vlim"], seg["amax"]
    # 細かく分けてから前進・後退パス
    n = max(int(math.ceil((u[-1] - u[0]) / 2e-4)), 50)
    uu = np.linspace(u[0], u[-1], n + 1)
    vl = np.interp(uu, u, vlim)
    du = np.diff(uu)
    vf = vl.copy(); vf[0] = 0
    for i in range(1, len(uu)):
        vf[i] = min(vl[i], math.sqrt(vf[i - 1] ** 2 + 2 * a * du[i - 1]))
    vb = vf.copy(); vb[-1] = 0
    for i in range(len(uu) - 2, -1, -1):
        vb[i] = min(vf[i], math.sqrt(vb[i + 1] ** 2 + 2 * a * du[i]))
    vm = np.maximum((vb[:-1] + vb[1:]) / 2, 1e-4)
    t = np.concatenate([[0], np.cumsum(du / vm)])
    return uu, t


rows = []          # 1 行 = DT ごとの指令
t_now = 0.0
for n, seg in enumerate(segments, 1):
    seg["t0"] = t_now
    if seg["kind"] == "停止":
        k = int(round(seg["T"] / DT))
        for _ in range(k):
            rows.append((0.0, 0.0, n, seg["pen"]))
    else:
        uu, tt = profile(seg)
        k = max(int(math.ceil(tt[-1] / DT - 1e-9)), 1)
        # 全体の時間を k*DT に合わせて少しだけ引き延ばし, 各刻みの終わりでの s, θ を取る
        tq = np.linspace(0, tt[-1], k + 1)
        uq = np.interp(tq, tt, uu)
        sq = np.interp(uq, seg["u"], seg["s"])
        thq = np.interp(uq, seg["u"], seg["th"])
        for i in range(k):
            rows.append(((sq[i + 1] - sq[i]) / DT, (thq[i + 1] - thq[i]) / DT, n, seg["pen"]))
    t_now = len(rows) * DT
    seg["t1"] = t_now

v = np.array([r[0] for r in rows])
w = np.array([r[1] for r in rows])
seg_id = np.array([r[2] for r in rows])
pens = [r[3] for r in rows]
VR = v + L / 2 * w        # 逆運動学
VL = v - L / 2 * w
N = len(rows)
T = np.arange(N) * DT

# ---------------------------------------------------------------------------
# 順運動学 + 中点法 (Excel シートと同じ式) で軌跡を計算
vv = (VR + VL) / 2
ww = (VR - VL) / L
x = np.zeros(N + 1); y = np.zeros(N + 1); th = np.zeros(N + 1)
x[0], y[0], th[0] = START[0], START[1], H0
for i in range(N):
    th[i + 1] = th[i] + ww[i] * DT
    m = (th[i] + th[i + 1]) / 2
    x[i + 1] = x[i] + vv[i] * math.cos(m) * DT
    y[i + 1] = y[i] + vv[i] * math.sin(m) * DT


def dist_to_poly(p, poly):
    a, b = poly[:-1], poly[1:]
    ab = b - a
    L2 = np.maximum((ab ** 2).sum(1), 1e-12)
    t = np.clip(((p - a) * ab).sum(1) / L2, 0, 1)
    q = a + ab * t[:, None]
    return np.hypot(*(p - q).T).min()


# 描いた点が元の線からどれだけ離れたか
dev = {}
for pen, pts in STROKES:
    idx = [i for i in range(N) if pens[i] == pen]
    dmax = max(dist_to_poly(np.array([x[i + 1], y[i + 1]]), pts) for i in idx)
    dev[pen] = dmax

# ---------------------------------------------------------------------------
# 出力
with open(OUT / "plan.csv", "w", newline="", encoding="utf-8-sig") as f:
    wr = csv.writer(f)
    wr.writerow(["t[s]", "Vr[m/s]", "Vl[m/s]", "v[m/s]", "omega[rad/s]", "サブ軌道", "ペン", "x[m]", "y[m]", "theta[deg]"])
    for i in range(N):
        wr.writerow([f"{T[i]:.1f}", f"{VR[i]:.4f}", f"{VL[i]:.4f}", f"{v[i]:.4f}", f"{w[i]:.4f}", seg_id[i],
                     PEN_NAME[pens[i]], f"{x[i + 1]:.4f}", f"{y[i + 1]:.4f}", f"{math.degrees(th[i + 1]):.1f}"])
with open(OUT / "Data.csv", "w", newline="") as f:
    wr = csv.writer(f)
    for i in range(N):
        wr.writerow([f"{VR[i]:.4f}", f"{VL[i]:.4f}"])
with open(OUT / "path_data.h", "w", encoding="utf-8") as f:
    f.write("// 鉢つきの花 (4 色) の速度データ. plan_flower.py で生成\n")
    f.write(f"// {N} 行 x {DT * 1000:.0f} ms = {N * DT:.1f} s, L = {L * 1000:.0f} mm\n")
    f.write("// 1 行 = {右車輪, 左車輪} [mm/s]\n")
    f.write(f"#define MaxNum {N}\n")
    f.write("const short int velo_data[MaxNum * 2] = {\n")
    for i in range(N):
        f.write(f"    {int(round(VR[i] * 1000)):5d}, {int(round(VL[i] * 1000)):5d},\n")
    f.write("};\n")

with open(OUT / "segments.csv", "w", newline="", encoding="utf-8-sig") as f:
    wr = csv.writer(f)
    wr.writerow(["番号", "種類", "内容", "ペン", "長さ[m]", "回転角[deg]", "最小曲率半径[mm]", "開始[s]", "終了[s]",
                 "Vr最大[m/s]", "Vr最小[m/s]", "Vl最大[m/s]", "Vl最小[m/s]"])
    for n, seg in enumerate(segments, 1):
        m = seg_id == n
        rr = (f"{1000 / seg['kmax']:.0f}" if seg["kind"] == "曲線" and seg["kmax"] > 0 else "")
        wr.writerow([n, seg["kind"], seg["note"], PEN_NAME[seg["pen"]], f"{seg['length']:.3f}",
                     f"{math.degrees(seg['angle']):.0f}" if seg["kind"] != "停止" else "", rr,
                     f"{seg['t0']:.1f}", f"{seg['t1']:.1f}",
                     f"{VR[m].max():.3f}", f"{VR[m].min():.3f}", f"{VL[m].max():.3f}", f"{VL[m].min():.3f}"])

# まとめ (レポートの表用)
summary = {}
for kind in ["直線", "曲線", "回転", "停止"]:
    ss = [s for s in segments if s["kind"] == kind]
    summary[kind] = dict(count=len(ss), time=sum(s["t1"] - s["t0"] for s in ss),
                         length=sum(s["length"] for s in ss), angle=sum(abs(s["angle"]) for s in ss))
by_pen = {}
for pen in ["黒", "緑", "赤", "黄", "上"]:
    ss = [s for s in segments if s["pen"] == pen]
    by_pen[pen] = dict(count=len(ss), time=sum(s["t1"] - s["t0"] for s in ss), length=sum(s["length"] for s in ss))
info = dict(N=N, T=N * DT, nseg=len(segments), vr=(float(VR.min()), float(VR.max())),
            vl=(float(VL.min()), float(VL.max())), end=(float(x[-1]), float(y[-1]), math.degrees(th[-1])),
            dev={k: float(v_) for k, v_ in dev.items()}, kind=summary, pen=by_pen,
            xr=(float(x.min()), float(x.max())), yr=(float(y.min()), float(y.max())))
json.dump(info, open(OUT / "plan_info.json", "w", encoding="utf-8"), ensure_ascii=False, indent=1)

print(f"サブ軌道 {len(segments)} 個, データ {N} 行 ({N * DT:.1f} s)")
for k_, s_ in summary.items():
    print(f"  {k_}: {s_['count']} 個, {s_['time']:.1f} s, 長さ {s_['length']:.2f} m, 回転 {math.degrees(s_['angle']):.0f} deg")
print(f"Vr {VR.min():.3f}～{VR.max():.3f}, Vl {VL.min():.3f}～{VL.max():.3f} m/s")
print(f"終点 ({x[-1]:.4f}, {y[-1]:.4f}), θ = {math.degrees(th[-1]):.1f} deg (スタート {START}, {math.degrees(H0):.0f} deg)")
print("元の線からのずれ [mm]:", {k: round(v_ * 1000, 2) for k, v_ in dev.items()})

# ---------------------------------------------------------------------------
# 図
KIND_COL = {"直線": "#dbe9f6", "曲線": "#fbe0e4", "回転": "#e6e6e6", "停止": "#fff4cc"}


def shade(ax, t0=0, t1=None):
    """サブ軌道の境目に細い点線を引く (白背景のまま区切りだけ見せる)"""
    for seg in segments:
        if seg["t0"] < t0 or (t1 is not None and seg["t0"] > t1):
            continue
        ax.axvline(seg["t0"], c="0.7", lw=0.5, ls=":", zorder=0)


# 1) 描く図形とサブ軌道への分割
fig, ax = plt.subplots(figsize=(6, 8.2))
prev = START
for pen, pts in STROKES:
    ax.plot([prev[0], pts[0, 0]], [prev[1], pts[0, 1]], ls=":", c="#999", lw=1)
    ax.plot(pts[:, 0], pts[:, 1], c=PEN_COL[pen], lw=2.2, label=PEN_NAME[pen])
    prev = pts[-1]
ax.plot([prev[0], START[0]], [prev[1], START[1]], ls="--", c="#4a7fd4", lw=1, label="帰還 (ペン上げ)")
corners = [s for s in segments if s["kind"] == "回転" and s["pen"] != "上"]
cp = []
pos_ = START.copy()
for s in segments:
    if "p1" in s:
        pos_ = s["p1"]
    if any(s is c_ for c_ in corners):
        cp.append(pos_)
cp = np.array(cp)
ax.plot(cp[:, 0], cp[:, 1], "o", mfc="white", mec="#555", ms=6, label="角 (その場回転)")
ax.annotate("", START + [0, 0.04], START, arrowprops=dict(arrowstyle="->", color="#4a7fd4", lw=1.5))
ax.plot(*START, "o", c="#4a7fd4", ms=7)
ax.annotate("スタート / ゴール", START, xytext=(10, -4), textcoords="offset points", color="#4a7fd4", fontsize=9)
for i, (pen, pts) in enumerate(STROKES):
    ax.annotate(f"{i + 1}", pts[0], xytext=(-16, 6) if i != 3 else (10, 10), textcoords="offset points",
                fontsize=11, color=PEN_COL[pen], zorder=6,
                bbox=dict(boxstyle="circle,pad=0.15", fc="white", ec=PEN_COL[pen], lw=0.8))
ax.set_aspect("equal"); ax.grid(alpha=0.25, lw=0.5)
ax.set_xlabel(r"$x$ [m]"); ax.set_ylabel(r"$y$ [m]")
ax.legend(loc="upper left", fontsize=8)
fig.tight_layout(); fig.savefig(OUT / "fig_shape.png"); fig.savefig(OUT / "fig_shape.pdf"); plt.close(fig)

# 2) 各車輪の速度曲線 (全体 + 拡大)
fig, axs = plt.subplots(3, 1, figsize=(10, 10))
ax = axs[0]
ax.step(T, VR, where="post", c="#d62728", lw=1, label="右車輪")
ax.step(T, VL, where="post", c="#1f77b4", lw=1, label="左車輪")
for n, seg in enumerate(segments):
    if "color" in seg:
        ax.text(seg["t0"], 0.255, PEN_NAME[seg["color"]], fontsize=8, color=PEN_COL[seg["color"]], weight="bold")
ax.axhline(0, c="k", lw=0.6)
ax.set_xlim(0, T[-1] + DT); ax.set_ylim(-0.25, 0.3)
ax.set_title("(a) 全体", loc="left", fontsize=10)
ax.set_ylabel("車輪速度 [m/s]")
from matplotlib.patches import Patch  # noqa: E402
hs, ls_ = ax.get_legend_handles_labels()
ax.legend(handles=hs, ncol=2, fontsize=9, loc="lower right")


def zoom(ax, pen, title):
    idx = np.where(np.array(pens) == pen)[0]
    t0, t1 = T[idx[0]] - 1.0, T[idx[-1]] + 1.5
    shade(ax, t0, t1)
    ax.step(T, VR, where="post", c="#d62728", lw=1.2)
    ax.step(T, VL, where="post", c="#1f77b4", lw=1.2)
    ax.axhline(0, c="k", lw=0.6)
    ax.set_xlim(t0, t1)
    ax.set_title(title, loc="left", fontsize=10); ax.set_ylabel("車輪速度 [m/s]")


zoom(axs[1], "緑", "(b) 拡大: 茎と葉")
zoom(axs[2], "赤", "(c) 拡大: 花びら")
axs[2].set_xlabel("時刻 [s]")
for a_ in axs:
    a_.grid(alpha=0.25, lw=0.5)
fig.tight_layout(); fig.savefig(OUT / "fig_velocity.png"); fig.savefig(OUT / "fig_velocity.pdf"); plt.close(fig)

# 3) 速度曲線から計算した軌跡 (計画した線と重ねる)
fig, ax = plt.subplots(figsize=(6, 8.2))
for pen, pts in STROKES:
    ax.plot(pts[:, 0], pts[:, 1], c="#bbbbbb", lw=5, solid_capstyle="round", zorder=1)
for i in range(N):
    c_ = PEN_COL[pens[i]]
    if c_ is None:
        ax.plot(x[i:i + 2], y[i:i + 2], c="#999", ls=":", lw=1, zorder=2)
    else:
        ax.plot(x[i:i + 2], y[i:i + 2], c=c_, lw=1.6, zorder=3)
ax.plot(*START, "o", c="#4a7fd4", ms=7, zorder=4)
ax.plot(x[-1], y[-1], "x", c="k", ms=9, zorder=5)
from matplotlib.lines import Line2D  # noqa: E402
hs = [Line2D([], [], c="#bbbbbb", lw=5, label="計画した線 (図形)")]
hs += [Line2D([], [], c=PEN_COL[p], lw=1.6, label=PEN_NAME[p] + " (計算)") for p in ["黒", "緑", "赤", "黄"]]
hs += [Line2D([], [], c="#999", ls=":", label="ペン上げで移動"),
       Line2D([], [], marker="o", c="#4a7fd4", ls="", label="スタート"),
       Line2D([], [], marker="x", c="k", ls="", label="計算した終点")]
ax.legend(handles=hs, loc="upper left", fontsize=8)
ax.set_aspect("equal"); ax.grid(alpha=0.25, lw=0.5)
ax.set_xlabel(r"$x$ [m]"); ax.set_ylabel(r"$y$ [m]")
fig.tight_layout(); fig.savefig(OUT / "fig_trajectory.png"); fig.savefig(OUT / "fig_trajectory.pdf"); plt.close(fig)

# 4) v, ω と姿勢角
fig, axs = plt.subplots(2, 1, figsize=(10, 5.5), sharex=True)
axs[0].step(T, vv, where="post", c="#2ca02c", lw=1, label="v")
a2 = axs[0].twinx()
a2.step(T, ww, where="post", c="#9467bd", lw=0.8, label="ω")
axs[0].set_ylabel(r"$v$ [m/s]", color="#2ca02c"); a2.set_ylabel(r"$\omega$ [rad/s]", color="#9467bd")
axs[1].plot(np.arange(N + 1) * DT, np.degrees(th), c="k", lw=1.2)
axs[1].set_ylabel("姿勢角 [deg]"); axs[1].set_xlabel("時刻 [s]")
for a_ in axs:
    a_.grid(alpha=0.25, lw=0.5)
fig.tight_layout(); fig.savefig(OUT / "fig_v_omega.png"); fig.savefig(OUT / "fig_v_omega.pdf"); plt.close(fig)
