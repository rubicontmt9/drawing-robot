"""軌道計画 (trajectory-plan/segments.csv) から, ペンを上げ下げ・色替えする行を pen_events.h に書く.

「色を選ぶ (X)・ペンを下ろす」の停止区間の最初の行で, ドラムを X に回してからペンを下ろす.
「ペンを上げる」の停止区間の最初の行で, ペンを上げる.
使い方: python make_pen_events.py [計画のフォルダ] [--slots 1,2,3,4] [--out pen_events.h]
  --slots: 鉢, 茎と葉, 花びら, 中心 の順に, ドラムの何番 (1〜4) のペンで描くか. 省略で 1,2,3,4
           例: --slots 1,1,2,2 は 2 本だけで描く / --slots 4,3,2,1 は逆順
  --out:   書き出すファイル名. 指定したときは path_data.h のコピーと Keil へのコピーをしない
pen_events.h と path_data.h は, Keil のプロジェクト (下の KEIL) があればそこにもコピーする.
"""
import csv
import re
import shutil
from pathlib import Path

HERE = Path(__file__).parent
import sys
args = sys.argv[1:]
def opt(name):
    if name in args:
        i = args.index(name); v = args[i + 1]; del args[i:i + 2]; return v
    return None
SLOTS = [int(x) - 1 for x in (opt("--slots") or "1,2,3,4").split(",")]
OUTFILE = opt("--out")
assert len(SLOTS) == 4 and all(0 <= x <= 3 for x in SLOTS), "--slots は 1〜4 を 4 つ"
PLAN = Path(args[0]) if args else HERE.parent / "trajectory-plan"   # 計画のフォルダ (縮小版は trajectory-plan/scaled_XX)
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
            part = {"黒": "鉢", "緑": "茎と葉", "赤": "花びら", "黄": "中心"}[m.group(1)]
            slot = SLOTS[COLORS[m.group(1)]]
            events.append((row, slot, f"{part}: ドラムの {slot + 1} 番を選んでペンを下ろす"))
        elif "ペンを上げる" in s["内容"]:
            events.append((row, -1, "ペンを上げる"))

lines = ["// ペンの動作 (make_pen_events.py で生成). 行 = path_data.h の行番号 (100 ms 単位)",
         "#define PEN_UP (-1)",
         f"#define PEN_EVENT_NUM {len(events)}",
         "const short pen_event_row[PEN_EVENT_NUM] = { " + ", ".join(str(r) for r, _, _ in events) + " };",
         "// 0〜3 = ドラムの 1〜4 番 (標準は 1 = 黒, 2 = 緑, 3 = 赤, 4 = 黄) を選んでペンを下ろす, PEN_UP = ペンを上げる",
         "const short pen_event_act[PEN_EVENT_NUM] = { "
         + ", ".join("PEN_UP" if a < 0 else str(a) for _, a, _ in events) + " };"]
for r, a, note in events:
    lines.append(f"//   行 {r:4d} ({r * DT:5.1f} s): {note}")
out = Path(OUTFILE) if OUTFILE else HERE / "pen_events.h"
out.write_text("\n".join(lines) + "\n", encoding="utf-8")
print("\n".join(lines))
if OUTFILE:
    sys.exit()

shutil.copy(PLAN / "path_data.h", HERE / "path_data.h")
if KEIL.exists():
    for name in ("pen_events.h", "path_data.h"):
        shutil.copy(HERE / name, KEIL / name)
    print("Keil のプロジェクトに pen_events.h と path_data.h をコピーした")
