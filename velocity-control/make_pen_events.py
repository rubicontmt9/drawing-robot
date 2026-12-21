"""軌道計画 (trajectory-plan/segments.csv) から, ペンを上げ下げ・色替えする行を pen_events.h に書く.

「色を選ぶ (X)・ペンを下ろす」の停止区間の最初の行で, ドラムを X に回してからペンを下ろす.
「ペンを上げる」の停止区間の最初の行で, ペンを上げる.
使い方: python make_pen_events.py   (pen_events.h と path_data.h を Keil のプロジェクトにもコピーする)
"""
import csv
import re
import shutil
from pathlib import Path

HERE = Path(__file__).parent
import sys
PLAN = Path(sys.argv[1]) if len(sys.argv) > 1 else HERE.parent / "trajectory-plan"   # 計画のフォルダ (縮小版は trajectory-plan/scaled_XX)
KEIL = Path(r"C:\work\adrobo_template_uvision6_nucleo_f303k8\adrobo_template")
DT = 0.1
COLORS = {"黒": 0, "緑": 1, "赤": 2, "黄": 3}

events = []
with (PLAN / "segments.csv").open(encoding="utf-8-sig") as fp:
    for s in csv.DictReader(fp):
        if s["種類"] != "停止":
            continue
        row = round(float(s["開始[s]"]) / DT)
        m = re.search(r"色を選ぶ \((.)", s["内容"])
        if m:
            events.append((row, COLORS[m.group(1)], f"{m.group(1)} を選んでペンを下ろす"))
        elif "ペンを上げる" in s["内容"]:
            events.append((row, -1, "ペンを上げる"))

lines = ["// ペンの動作 (make_pen_events.py で生成). 行 = path_data.h の行番号 (100 ms 単位)",
         "#define PEN_UP (-1)",
         f"#define PEN_EVENT_NUM {len(events)}",
         "const short pen_event_row[PEN_EVENT_NUM] = { " + ", ".join(str(r) for r, _, _ in events) + " };",
         "// 0 = 黒, 1 = 緑, 2 = 赤, 3 = 黄 (色を選んでペンを下ろす), PEN_UP = ペンを上げる",
         "const short pen_event_act[PEN_EVENT_NUM] = { "
         + ", ".join("PEN_UP" if a < 0 else str(a) for _, a, _ in events) + " };"]
for r, a, note in events:
    lines.append(f"//   行 {r:4d} ({r * DT:5.1f} s): {note}")
(HERE / "pen_events.h").write_text("\n".join(lines) + "\n", encoding="utf-8")
print("\n".join(lines))

shutil.copy(PLAN / "path_data.h", HERE / "path_data.h")
if KEIL.exists():
    for name in ("pen_events.h", "path_data.h"):
        shutil.copy(HERE / name, KEIL / name)
    print("Keil のプロジェクトに pen_events.h と path_data.h をコピーした")
