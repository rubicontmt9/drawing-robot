"""path_data.h (車輪の速度) と pen_events.h (ペンの上げ下げ・色) から, ロボットの動きのアニメーション (HTML 1 枚) を作る.

速度を 100 ms ごとに積分して位置と向きを出す (計画どおりに車輪が回ったときの動き). ペン先は車軸の中心.
使い方: python make_anim.py   → flower_anim.html
"""
import json
import math
import re
from pathlib import Path

HERE = Path(__file__).parent
L = 0.1502
DT = 0.1
START = (0.0, -0.05)
H0 = math.pi / 2

src = (HERE / "path_data.h").read_text(encoding="utf-8")
i0 = src.index("{", src.index("velo_data"))
body = src[i0 + 1:src.rindex("}")]
nums = [int(x) for x in re.findall(r"-?\d+", body)]
vel = [(nums[i] / 1000, nums[i + 1] / 1000) for i in range(0, len(nums), 2)]   # (右, 左) [m/s]
pe = (HERE / "pen_events.h").read_text(encoding="utf-8")
rows = [int(x) for x in re.search(r"pen_event_row\[PEN_EVENT_NUM\] = \{([^}]*)\}", pe).group(1).split(",")]
acts = [x.strip() for x in re.search(r"pen_event_act\[PEN_EVENT_NUM\] = \{([^}]*)\}", pe).group(1).split(",")]
acts = [-1 if a == "PEN_UP" else int(a) for a in acts]

x, y, th = START[0], START[1], H0
pen = -1
ev = dict(zip(rows, acts))
frames = []
for k, (vr, vl) in enumerate(vel):
    if k in ev:
        pen = ev[k]
    frames.append([round(x * 1000, 1), round(y * 1000, 1), round(th, 4), pen])
    v, w = (vr + vl) / 2, (vr - vl) / L
    # 1 周期の間は速度一定として円弧で進める
    if abs(w) < 1e-9:
        x += v * DT * math.cos(th)
        y += v * DT * math.sin(th)
    else:
        x += v / w * (math.sin(th + w * DT) - math.sin(th))
        y -= v / w * (math.cos(th + w * DT) - math.cos(th))
    th += w * DT
frames.append([round(x * 1000, 1), round(y * 1000, 1), round(th, 4), pen])
xs = [f[0] for f in frames]
ys = [f[1] for f in frames]
info = dict(n=len(frames) - 1, end=[round(x * 1000, 1), round(y * 1000, 1)],
            bbox=[min(xs), min(ys), max(xs), max(ys)])
print(info)

html = """<!DOCTYPE html>
<html lang="ja"><head><meta charset="utf-8"><title>花を描く動き</title>
<style>
 body{margin:0;font:14px/1.5 "Meiryo",system-ui,sans-serif;background:#fafafa;color:#222}
 main{max-width:900px;margin:0 auto;padding:16px}
 h1{font-size:18px;margin:0 0 6px} .note{color:#666;font-size:12px;margin:0 0 10px}
 .bar{display:flex;gap:10px;align-items:center;flex-wrap:wrap;margin-bottom:8px}
 button{font:inherit;padding:4px 12px;border:1px solid #ccc;border-radius:5px;background:#fff;cursor:pointer}
 #t{font-variant-numeric:tabular-nums;min-width:210px}
 canvas{background:#fff;border:1px solid #ddd;border-radius:6px;width:100%;height:auto;display:block}
 input[type=range]{flex:1;min-width:200px}
</style></head><body><main>
<h1>花を描く動き（計画どおりに車輪が回ったとき）</h1>
<p class="note">path_data.h の車輪の速度を 100 ms ごとに積分した軌跡です。ペン先は車軸の中心。灰色の点線はペンを上げて動いた所。方眼は 50 mm。</p>
<div class="bar">
 <button id="play">再生</button>
 <label>速さ <select id="speed"><option>1</option><option selected>4</option><option>10</option><option>30</option></select> 倍</label>
 <input id="seek" type="range" min="0" max="__N__" value="0">
 <span id="t"></span>
</div>
<canvas id="c" width="900" height="1100"></canvas>
</main><script>
const F = __FRAMES__, INFO = __INFO__, DT = 0.1, LW = 146, ROB_L = 120;
const COL = ['#222222', '#2e9e44', '#e02828', '#e8b400'], NAME = ['黒', '緑', '赤', '黄'];
const c = document.getElementById('c'), g = c.getContext('2d');
const pad = 90, [x0, y0, x1, y1] = INFO.bbox;
const s = Math.min((c.width - 2 * pad) / (x1 - x0), (c.height - 2 * pad) / (y1 - y0));
const X = (x) => pad + (x - x0) * s + ((c.width - 2 * pad) - (x1 - x0) * s) / 2;
const Y = (y) => c.height - pad - (y - y0) * s;
let k = 0, playing = false, last = 0, acc = 0;
function grid() {
  g.strokeStyle = '#eee'; g.lineWidth = 1;
  for (let gx = Math.floor((x0 - 100) / 50) * 50; gx <= x1 + 100; gx += 50) { g.beginPath(); g.moveTo(X(gx), 0); g.lineTo(X(gx), c.height); g.stroke(); }
  for (let gy = Math.floor((y0 - 100) / 50) * 50; gy <= y1 + 100; gy += 50) { g.beginPath(); g.moveTo(0, Y(gy)); g.lineTo(c.width, Y(gy)); g.stroke(); }
}
function draw() {
  g.clearRect(0, 0, c.width, c.height); grid();
  for (let i = 1; i <= k; i++) {
    const a = F[i - 1], b = F[i], p = a[3];
    g.beginPath(); g.moveTo(X(a[0]), Y(a[1])); g.lineTo(X(b[0]), Y(b[1]));
    if (p < 0) { g.strokeStyle = '#bbb'; g.lineWidth = 1; g.setLineDash([4, 4]); }
    else { g.strokeStyle = COL[p]; g.lineWidth = 3; g.setLineDash([]); }
    g.stroke();
  }
  g.setLineDash([]);
  const [x, y, th, p] = F[k];
  // ロボット (上から見た形): 車軸の中心がペン先
  g.save(); g.translate(X(x), Y(y)); g.rotate(-th);
  g.fillStyle = 'rgba(70,110,200,0.15)'; g.strokeStyle = '#4a6fc8'; g.lineWidth = 1.5;
  g.fillRect(-0.35 * ROB_L * s, -LW / 2 * s, ROB_L * s, LW * s); g.strokeRect(-0.35 * ROB_L * s, -LW / 2 * s, ROB_L * s, LW * s);
  g.fillStyle = '#333';
  for (const sy of [-1, 1]) g.fillRect(-25.5 * s, (sy * LW / 2 - 4) * s, 51 * s, 8 * s);
  g.beginPath(); g.moveTo(0.65 * ROB_L * s, 0); g.lineTo(0.45 * ROB_L * s, -12 * s); g.lineTo(0.45 * ROB_L * s, 12 * s); g.closePath(); g.fillStyle = '#4a6fc8'; g.fill();
  g.beginPath(); g.arc(0, 0, 5, 0, 7); g.fillStyle = p < 0 ? '#fff' : COL[p]; g.fill(); g.strokeStyle = '#000'; g.stroke();
  g.restore();
  document.getElementById('t').textContent = `${(k * DT).toFixed(1)} s / ${(INFO.n * DT).toFixed(1)} s　ペン: ${p < 0 ? '上げ' : NAME[p]}`;
  document.getElementById('seek').value = k;
}
function tick(ts) {
  if (!playing) return;
  acc += (ts - last) / 1000 * +document.getElementById('speed').value; last = ts;
  while (acc >= DT && k < INFO.n) { k++; acc -= DT; }
  draw();
  if (k >= INFO.n) { playing = false; document.getElementById('play').textContent = '再生'; return; }
  requestAnimationFrame(tick);
}
document.getElementById('play').onclick = () => {
  playing = !playing; document.getElementById('play').textContent = playing ? '一時停止' : '再生';
  if (playing) { if (k >= INFO.n) k = 0; last = performance.now(); acc = 0; requestAnimationFrame(tick); }
};
document.getElementById('seek').oninput = (e) => { k = +e.target.value; draw(); };
draw();
</script></body></html>
"""
html = html.replace("__FRAMES__", json.dumps(frames)).replace("__INFO__", json.dumps(info)).replace("__N__", str(info["n"]))
(HERE / "flower_anim.html").write_text(html, encoding="utf-8")
print("flower_anim.html")
