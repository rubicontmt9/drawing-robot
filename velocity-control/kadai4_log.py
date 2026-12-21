"""kadai4.cpp の記録を受け取り, CSV とグラフ (PNG) を保存して要約を出す.

使い方: python kadai4_log.py <ラベル> [COMポート]
  例:   python kadai4_log.py 4-1_無負荷
  ロボットが走り終わると自動で送られてくる. USB を後から挿した場合は S1 を押す.
  受け取るたびに保存するので, 続けて何回走らせてもよい (Ctrl+C で終了).
  保存先: logs/<ラベル>_<連番>.csv / .png  と  logs/summary.csv (全試行の要約を追記)
"""
import csv
import statistics
import sys
import time
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import serial  # noqa: E402

plt.rcParams["font.family"] = ["Yu Gothic", "Meiryo", "sans-serif"]

LABEL = sys.argv[1] if len(sys.argv) > 1 else "run"
PORT = sys.argv[2] if len(sys.argv) > 2 else "COM21"
DIR = Path(__file__).with_name("logs")
DIR.mkdir(exist_ok=True)
STEADY_FROM = 1.0  # [s] これ以降を定常として統計をとる


def next_path(label):
    k = 1
    while (DIR / f"{label}_{k}.csv").exists():
        k += 1
    return DIR / f"{label}_{k}"


def save(param, rows, dist):
    kp, ki, vref, run = param
    base = next_path(f"{LABEL}_Kp{kp:g}_Ki{ki:g}_V{vref:g}")
    with base.with_name(base.name + ".csv").open("w", newline="", encoding="utf-8-sig") as fp:
        w = csv.writer(fp)
        w.writerow(["Kp", kp, "Ki", ki, "目標[m/s]", vref, "距離L[m]", dist[0], "距離R[m]", dist[1]])
        w.writerow(["時刻[s]", "左速度[m/s]", "右速度[m/s]", "左出力", "右出力"])
        w.writerows(rows)

    t = [r[0] for r in rows]
    st = [r for r in rows if r[0] >= STEADY_FROM]
    summ, osc = {}, {}
    dur = (st[-1][0] - st[0][0]) if len(st) >= 2 else 0
    for name, i in (("左", 1), ("右", 2)):
        v = [r[i] for r in st]
        u = [r[i + 2] for r in st]
        if len(v) >= 2:
            summ[name] = (statistics.mean(v), statistics.pstdev(v), max(abs(x - vref) for x in v))
            # 発振の目安: 出力の揺れ幅 (標準偏差) と, 速度が平均を上下に横切る回数 [回/秒]
            m, cross, side = summ[name][0], 0, 0
            for x in v:
                s_ = 1 if x > m + 0.02 else (-1 if x < m - 0.02 else 0)
                if s_ and side and s_ != side:
                    cross += 1
                if s_:
                    side = s_
            osc[name] = (statistics.pstdev(u), cross / 2 / dur if dur else 0)
    for name, (m, sd, e) in summ.items():
        usd, f = osc[name]
        print(f"  {name}: 平均 {m:.3f} m/s  標準偏差 {sd:.3f}  最大誤差 {e:.3f}  (目標 {vref:.3f}, {STEADY_FROM:.0f}秒以降)"
              f"  | 出力の揺れ {usd:.3f}  振動 {f:.1f} 回/秒")
    print(f"  エンコーダ距離: 左 {dist[0]:.3f} m  右 {dist[1]:.3f} m")

    fig, (a1, a2) = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
    a1.plot(t, [r[1] for r in rows], label="左")
    a1.plot(t, [r[2] for r in rows], label="右")
    a1.axhline(vref, color="k", ls="--", lw=1, label="目標")
    a1.set_ylabel("速度 [m/s]")
    a1.set_title(f"{LABEL}  Kp={kp:g}  Ki={ki:g}  目標 {vref:g} m/s")
    a1.legend()
    a1.grid(alpha=0.3)
    a2.plot(t, [r[3] for r in rows], label="左")
    a2.plot(t, [r[4] for r in rows], label="右")
    a2.set_ylabel("モーター出力 (デューティ)")
    a2.set_xlabel("時刻 [s]")
    a2.legend()
    a2.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(base.with_name(base.name + ".png"), dpi=120)
    plt.close(fig)

    sp = DIR / "summary.csv"
    new = not sp.exists()
    with sp.open("a", newline="", encoding="utf-8-sig") as fp:
        w = csv.writer(fp)
        if new:
            w.writerow(["ファイル", "Kp", "Ki", "目標", "左平均", "左標準偏差", "左最大誤差",
                        "右平均", "右標準偏差", "右最大誤差", "距離L", "距離R",
                        "左出力の揺れ", "左振動[回/秒]", "右出力の揺れ", "右振動[回/秒]"])
        L, R = summ.get("左", ("", "", "")), summ.get("右", ("", "", ""))
        OL, OR = osc.get("左", ("", "")), osc.get("右", ("", ""))
        w.writerow([base.name, kp, ki, vref, *[round(x, 4) if x != "" else "" for x in (*L, *R)], *dist,
                    *[round(x, 3) if x != "" else "" for x in (*OL, *OR)]])
    print(f"  保存: {base}.csv / .png\n")


def lines():
    """USB を抜き挿ししても止まらずに行を返し続ける."""
    while True:
        try:
            with serial.Serial(PORT, 9600, timeout=1) as ser:
                print(f"{PORT} を開きました. ラベル「{LABEL}」で記録します (Ctrl+C で終了)")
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


if True:
    param, rows, dist = None, [], (0.0, 0.0)
    for line in lines():
        if not line:
            continue
        f = line.split(",")
        try:
            if f[0] == "PARAM":
                kp, ki, vref, run = (int(x) / 1000 for x in f[1:5])
                param, rows = (kp, ki, vref, run), []
                print(f"受信中... Kp={kp:g} Ki={ki:g} 目標 {vref:g} m/s")
            elif f[0] == "S" and param:
                ms, vl, vr, ul, ur = map(int, f[1:6])
                rows.append((ms / 1000, vl / 1000, vr / 1000, ul / 1000, ur / 1000))
            elif f[0] == "DIST":
                dist = (int(f[1]) / 1000, int(f[2]) / 1000)
            elif f[0] == "END" and param and rows:
                save(param, rows, dist)
                param = None
            elif f[0] not in ("S", "PARAM", "DIST", "END"):
                print(line)          # READY / Kp = ... などはそのまま表示
        except (ValueError, IndexError):
            print("読めない行:", line)
