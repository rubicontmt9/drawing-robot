"""kadai5 の記録 (S2 で送り直し) を受け取って logs/5_raw_<時刻>.csv に保存する. 10 分待つ."""
import sys, time, serial
from pathlib import Path
out = Path(__file__).parent / "logs" / time.strftime("5_raw_%m%d_%H%M%S.csv")
rows = []; t0 = time.time()
with serial.Serial(sys.argv[1] if len(sys.argv) > 1 else "COM21", 9600, timeout=1) as s:
    print("waiting (USB をつないだまま走らせる。10 分待つ)", flush=True)
    while time.time() - t0 < 600:
        ln = s.readline().decode(errors="replace").strip()
        if ln and not ln.startswith("P,"):
            print("基板:", ln, flush=True)          # READY / PATH / END などをそのまま表示
        if ln.startswith("PATH,") and ln.endswith(",0"):
            print("記録は空です (リセットか電源の入れ直しで消えた)。USB をつないだまま走らせてください。", flush=True)
        if ln.startswith("P,"):
            rows.append(ln[2:])
        elif ln.startswith("END") and rows:
            break
if rows:
    out.write_text("row,plan_r,plan_l,act_r,act_l\n" + "\n".join(rows) + "\n", encoding="utf-8")
    print("saved", out, len(rows))
else:
    print("no data")
