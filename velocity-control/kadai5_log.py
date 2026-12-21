"""kadai5.cpp (軌道制御) の記録を受け取り, 実際の車輪速度から軌跡を計算して計画と重ねる.

使い方: python kadai5_log.py [COMポート]
  走り終わると自動で送られてくる (USB を後から挿したときは S2 で送り直す). Ctrl+C で終了.
  保存先: logs/5_<連番>.csv (100 ms ごとの計画と実際の車輪速度, 計算した位置) と .png / .pdf
  計算は軌道計画と同じ順運動学 + 中点法. 実際の速度はエンコーダで測った値なので,
  車輪の滑りや車輪間距離の誤差は入らない (描いた図形とのずれは写真と比べる).
"""
import csv
import math
import sys
import time
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import serial  # noqa: E402

plt.rcParams.update({
    "font.family": ["cmr10", "Meiryo"], "mathtext.fontset": "cm", "axes.formatter.use_mathtext": True,
    "axes.unicode_minus": True, "font.size": 10, "xtick.direction": "in", "ytick.direction": "in",
    "xtick.top": True, "ytick.right": True, "legend.edgecolor": "black", "legend.fancybox": False,
    "legend.framealpha": 1.0, "pdf.fonttype": 42, "savefig.dpi": 300,
})

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM21"
HERE = Path(__file__).parent
DIR = HERE / "logs"
DIR.mkdir(exist_ok=True)
PLAN = HERE.parent / "trajectory-plan" / "plan.csv"
L, DT = 0.146, 0.1
START = (0.0, -0.05, math.radians(90))
PEN_COL = {"黒": "#222222", "緑": "#2e9e44", "赤": "#e02828", "黄": "#e8b400"}

with PLAN.open(encoding="utf-8-sig") as fp:
    PENS = [r["ペン"][0] for r in csv.DictReader(fp)]   # 先頭の 1 文字 (黒・緑・赤・黄, ペン上げは「ペ」)


def integrate(vr, vl):
    x, y, th = START
    out = [(x, y, th)]
    for r, l_ in zip(vr, vl):
        v, w = (r + l_) / 2, (r - l_) / L
        th2 = th + w * DT
        x += v * math.cos((th + th2) / 2) * DT
        y += v * math.sin((th + th2) / 2) * DT
        th = th2
        out.append((x, y, th))
    return out


def next_base():
    n = 1
    while (DIR / f"5_{n}.csv").exists():
        n += 1
    return DIR / f"5_{n}"


def save(rows):
    base = next_base()
    pr = [r[1] / 1000 for r in rows]; pl = [r[2] / 1000 for r in rows]
    ar = [r[3] / 1000 for r in rows]; al = [r[4] / 1000 for r in rows]
    plan, act = integrate(pr, pl), integrate(ar, al)
    with base.with_name(base.name + ".csv").open("w", encoding="utf-8-sig", newline="") as fp:
        w = csv.writer(fp)
        w.writerow(["t[s]", "計画Vr[m/s]", "計画Vl[m/s]", "実際Vr[m/s]", "実際Vl[m/s]", "ペン",
                    "計画x[m]", "計画y[m]", "実際x[m]", "実際y[m]", "実際theta[deg]"])
        for k, r in enumerate(rows):
            w.writerow([f"{k * DT:.1f}", pr[k], pl[k], ar[k], al[k], PENS[k] if k < len(PENS) else "",
                        f"{plan[k + 1][0]:.4f}", f"{plan[k + 1][1]:.4f}",
                        f"{act[k + 1][0]:.4f}", f"{act[k + 1][1]:.4f}", f"{math.degrees(act[k + 1][2]):.1f}"])

    fig, ax = plt.subplots(figsize=(6, 8.2))
    ax.plot([p[0] for p in plan], [p[1] for p in plan], c="#bbbbbb", lw=4, solid_capstyle="round",
            label="計画 (速度指令から計算)")
    for k in range(len(rows)):
        c = PEN_COL.get(PENS[k] if k < len(PENS) else "", None)
        ax.plot([act[k][0], act[k + 1][0]], [act[k][1], act[k + 1][1]],
                c=c or "#999999", ls="-" if c else ":", lw=1.4 if c else 0.8)
    ax.plot([], [], c="k", lw=1.4, label="実際 (エンコーダから計算)")
    ax.plot(*START[:2], "o", c="#4a7fd4", ms=6, label="スタート")
    ax.plot(act[-1][0], act[-1][1], "x", c="k", ms=8, label="実際の終点")
    ax.set_aspect("equal"); ax.grid(alpha=0.25, lw=0.5)
    ax.set_xlabel(r"$x$ [m]"); ax.set_ylabel(r"$y$ [m]"); ax.legend(loc="upper left", fontsize=8)
    fig.tight_layout()
    for ext in ("png", "pdf"):
        fig.savefig(base.with_name(base.name + "." + ext))
    plt.close(fig)

    err_r = max(abs(a - p) for a, p in zip(ar, pr)); err_l = max(abs(a - p) for a, p in zip(al, pl))
    ex, ey = act[-1][0] - START[0], act[-1][1] - START[1]
    print(f"  {len(rows)} 行 ({len(rows) * DT:.1f} s)")
    print(f"  車輪速度の計画との差の最大: 右 {err_r:.3f}  左 {err_l:.3f} m/s")
    print(f"  終点のずれ (エンコーダから計算): {math.hypot(ex, ey) * 1000:.0f} mm, "
          f"向き {math.degrees(act[-1][2]):.1f} deg (計画 {math.degrees(plan[-1][2]):.1f})")
    print(f"  保存: {base}.csv / .png / .pdf\n")


def lines():
    while True:
        try:
            with serial.Serial(PORT, 9600, timeout=1) as ser:
                print(f"{PORT} を開きました (Ctrl+C で終了)")
                while True:
                    yield ser.readline().decode(errors="replace").strip()
        except serial.SerialException:
            print(f"{PORT} が切れました. 挿し直すのを待っています...")
            while True:
                time.sleep(1)
                try:
                    serial.Serial(PORT).close()
                    break
                except serial.SerialException:
                    pass


if __name__ == "__main__":
    rows, receiving = [], False
    for line in lines():
        if not line:
            continue
        f = line.split(",")
        try:
            if f[0] == "PATH":
                rows, receiving = [], True
                print(f"受信中... {f[2]} 行")
            elif f[0] == "P" and receiving:
                rows.append(tuple(int(x) for x in f[1:6]))
            elif f[0] == "END" and receiving:
                receiving = False
                if rows:
                    save(rows)
            elif f[0] != "P":
                print(line)
        except (ValueError, IndexError):
            print("読めない行:", line)
