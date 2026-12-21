"""grab_dump.py の記録 (logs/5_raw_*.csv) を計画と比べる. 使い方: python analyze_dump.py [csv] (省略で最新)"""
import sys, csv, math
from pathlib import Path
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
plt.rcParams["font.family"] = ["Meiryo"]
D = Path(__file__).parent / "logs"
f = Path(sys.argv[1]) if len(sys.argv) > 1 else sorted(D.glob("5_raw_*.csv"))[-1]
r = np.array([[float(x) for x in row] for row in list(csv.reader(open(f)))[1:]])
pr, pl, ar, al = (r[:, i] / 1000 for i in (1, 2, 3, 4))
L, DT = (float(sys.argv[2]) if len(sys.argv) > 2 else 0.1502), 0.1
def integ(vr, vl):
    x, y, th = 0.0, -0.05, math.pi / 2; out = [(x, y, th)]
    for a, b in zip(vr, vl):
        v = (a + b) / 2; w = (a - b) / L; m = th + w * DT / 2
        x += v * math.cos(m) * DT; y += v * math.sin(m) * DT; th += w * DT; out.append((x, y, th))
    return np.array(out)
P, A = integ(pr, pl), integ(ar, al)
cr = np.cumsum(pr - ar) * DT * 1000; cl = np.cumsum(pl - al) * DT * 1000
d = np.hypot(*(P[:, :2] - A[:, :2]).T) * 1000; dth = np.degrees(A[:, 2] - P[:, 2])
print(f.name, "rows", len(r))
print("終点 計画 (%.1f, %.1f) mm %.1f deg / 実際 (%.1f, %.1f) mm %.1f deg" % (*P[-1, :2] * 1000, math.degrees(P[-1, 2]), *A[-1, :2] * 1000, math.degrees(A[-1, 2])))
print("車輪の位置の遅れ 右 %.1f〜%.1f mm (終 %.1f) / 左 %.1f〜%.1f mm (終 %.1f)" % (cr.min(), cr.max(), cr[-1], cl.min(), cl.max(), cl[-1]))
print("位置のずれ 最大 %.1f 平均 %.1f mm / 向きのずれ %.1f〜%.1f deg" % (d.max(), d.mean(), dth.min(), dth.max()))
print("速度の差 RMS 右 %.3f 左 %.3f m/s" % (np.sqrt(np.mean((pr - ar) ** 2)), np.sqrt(np.mean((pl - al) ** 2))))
fig, ax = plt.subplots(1, 3, figsize=(15, 6), gridspec_kw=dict(width_ratios=[1, 1.6, 1.6]))
ax[0].plot(P[:, 0], P[:, 1], c="#999", lw=3, label="計画"); ax[0].plot(A[:, 0], A[:, 1], c="C3", lw=1, label="実際 (エンコーダ)")
ax[0].set_aspect("equal"); ax[0].legend(); ax[0].grid(alpha=.3)
t = np.arange(len(r)) * DT
ax[1].plot(t, pr, c="#999", lw=2, label="計画 右"); ax[1].plot(t, ar, c="C3", lw=.8, label="実際 右")
ax[1].plot(t, pl - 0.6, c="#999", lw=2); ax[1].plot(t, al - 0.6, c="C0", lw=.8, label="実際 左 (-0.6)"); ax[1].legend(); ax[1].set_xlabel("t [s]")
ax[2].plot(t, cr, c="C3", label="遅れ 右 [mm]"); ax[2].plot(t, cl, c="C0", label="遅れ 左 [mm]"); ax[2].plot(t, dth[1:], c="k", lw=.8, label="向きのずれ [deg]"); ax[2].legend(); ax[2].grid(alpha=.3); ax[2].set_xlabel("t [s]")
out = f.with_suffix(".png"); plt.tight_layout(); plt.savefig(out, dpi=90); print(out)
