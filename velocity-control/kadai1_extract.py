"""課題1: logs/1_*.csv (kadai1.cpp の記録) から最高速度を出し, data_kadai1.csv に書く.

加速が終わって速度が頭打ちになった区間 (T0〜T1 秒) について, エンコーダで測った距離と時間を使う.
距離は左右の車輪の平均. 使い方: python kadai1_extract.py
"""
import csv
import re
from pathlib import Path

HERE = Path(__file__).parent
T0, T1 = 0.6, 1.0   # [s] 加速が終わって速度が頭打ちになっている区間 (各回の速度の記録から決めた)
RUNS = [3, 4, 5, 6, 7]   # レポートに使う回 (最後の 5 回. 1・2 回目は練習)

files = sorted((HERE / "logs").glob("1_*.csv"), key=lambda p: int(re.search(r"_(\d+)\.csv$", p.name).group(1)))
files = [p for p in files if int(re.search(r"_(\d+)\.csv$", p.name).group(1)) in RUNS]
out = []
for i, p in enumerate(files, 1):
    with p.open(encoding="utf-8-sig") as fp:
        rows = [[float(x) for x in r] for r in list(csv.reader(fp))[2:] if r]
    dt = rows[1][0] - rows[0][0]
    st = [r for r in rows if T0 - 1e-9 <= r[0] < T1 - 1e-9]
    t_sec = len(st) * dt
    d_l = sum(r[1] for r in st) * dt
    d_r = sum(r[2] for r in st) * dt
    d = (d_l + d_r) / 2
    # 加速にかかった時間 (左右平均の速度が区間平均の 95 % に届くまで)
    v_mean = d / t_sec
    t_acc = next(r[0] for r in rows if (r[1] + r[2]) / 2 >= 0.95 * v_mean)
    print(f"{p.name}: 区間 {T0}〜{T1} s, 距離 左 {d_l:.3f} 右 {d_r:.3f} m, "
          f"速度 {v_mean:.3f} m/s (左 {d_l / t_sec:.3f}, 右 {d_r / t_sec:.3f}), 加速 {t_acc:.2f} s")
    out.append([i, f"{d:.3f}", f"{t_sec:.2f}"])

if out:
    with (HERE / "data_kadai1.csv").open("w", encoding="utf-8", newline="") as fp:
        w = csv.writer(fp)
        w.writerow(["回", "距離[m]", "時間[s]"])
        w.writerows(out)
    print(f"data_kadai1.csv に {len(out)} 回分を書いた")
else:
    print("logs/1_*.csv がない")
