"""wheel_test.cpp の出力を受け取り, CSV に保存して CN1 / CN2 を比べる.

使い方: python wheel_log.py [COMポート]   (省略時 COM21)
  起動したらロボットの車輪を浮かせて S1 を押す. END で終了.
"""
import csv
import sys
import time
from pathlib import Path

import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM21"
OUT = Path(__file__).with_name(time.strftime("wheel_%Y%m%d_%H%M%S.csv"))
NAME = {1: "CN1", 2: "CN2"}
DIR = {1: "正", -1: "逆"}

starts, data = {}, {}
with serial.Serial(PORT, 9600, timeout=1) as ser:
    print(f"{PORT} を開きました. 車輪を浮かせて S1 を押してください (Ctrl+C で中断)")
    while True:
        line = ser.readline().decode(errors="replace").strip()
        if not line:
            continue
        print(line)
        f = line.split(",")
        if f[0] == "START" and len(f) == 5:
            m, d, s, e = map(int, f[1:])
            starts[(m, d)] = (s, e)
        elif f[0] == "DATA" and len(f) == 8:
            m, d, duty, mean, vmin, vmax, sd = map(int, f[1:])
            data[(m, d, duty)] = (mean, vmin, vmax, sd)
        elif f[0] == "END":
            break

with OUT.open("w", newline="", encoding="utf-8-sig") as fp:
    w = csv.writer(fp)
    w.writerow(["コネクタ", "向き", "動き出すduty", "止まるduty"])
    for (m, d), (s, e) in sorted(starts.items()):
        w.writerow([NAME[m], DIR[d], s / 1000, e / 1000])
    w.writerow([])
    w.writerow(["コネクタ", "向き", "duty", "平均[mm/s]", "最小", "最大", "標準偏差", "リップル(最大-最小)/平均[%]"])
    for (m, d, duty), (mean, vmin, vmax, sd) in sorted(data.items()):
        rip = 100 * (vmax - vmin) / mean if mean else float("nan")
        w.writerow([NAME[m], DIR[d], duty / 1000, mean, vmin, vmax, sd, round(rip, 1)])
print(f"\n保存: {OUT}")

print("\n■ 不感帯 (動き出す / 止まる デューティ)")
for d in (1, -1):
    row = []
    for m in (1, 2):
        s, e = starts.get((m, d), (-1, -1))
        row.append(f"{NAME[m]} {s / 1000:.2f} / {e / 1000:.2f}")
    print(f"  {DIR[d]}転: " + "   ".join(row))

print("\n■ 定速 (平均 mm/s, リップル%)   CN2/CN1 が 1 から離れるほど左右差が大きい")
for d in (1, -1):
    for duty in sorted({k[2] for k in data}):
        a, b = data.get((1, d, duty)), data.get((2, d, duty))
        if not a or not b:
            continue
        ra = 100 * (a[2] - a[1]) / a[0] if a[0] else float("nan")
        rb = 100 * (b[2] - b[1]) / b[0] if b[0] else float("nan")
        ratio = b[0] / a[0] if a[0] else float("nan")
        print(f"  {DIR[d]}転 duty {duty / 1000:.2f}: CN1 {a[0]:4d} ({ra:4.0f}%)  CN2 {b[0]:4d} ({rb:4.0f}%)  CN2/CN1 = {ratio:.2f}")
print("\nリップルが片側だけ大きい → 1回転の中にきつい所がある (偏心・かみ合い) 可能性が高い")
