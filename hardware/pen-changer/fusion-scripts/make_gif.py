# -*- coding: utf-8 -*-
"""frames/*.png + animate.json → 動作アニメ.gif (字幕つき)"""
import json, os
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
meta = json.load(open(os.path.join(HERE, 'animate.json'), encoding='utf-8'))
font = ImageFont.truetype(r'C:\Windows\Fonts\meiryo.ttc', 24)
small = ImageFont.truetype(r'C:\Windows\Fonts\meiryo.ttc', 18)

frames, durs = [], []
for fr in meta['frames']:
    im = Image.open(os.path.join(HERE, 'frames', fr['file'])).convert('RGB')
    im = im.resize((im.width * 3 // 4, im.height * 3 // 4), Image.LANCZOS)
    d = ImageDraw.Draw(im)
    d.rectangle((0, 0, im.width, 68), fill=(30, 34, 40))
    d.text((14, 6), fr['label'], font=font, fill=(255, 255, 255))
    d.text((14, 40), 'サーボ1 (回転) %+6.1f°    サーボ2 (上下) %5.1f°' % (fr['drum'], fr['servo2']),
           font=small, fill=(190, 210, 230))
    frames.append(im.quantize(colors=128, method=Image.MEDIANCUT, dither=Image.NONE))
    durs.append(220 if '描画中' in fr['label'] or '待機' in fr['label'] else 70)

out = os.path.join(HERE, '動作アニメ.gif')
frames[0].save(out, save_all=True, append_images=frames[1:], duration=durs, loop=0, optimize=True)
print(len(frames), os.path.getsize(out) // 1024, 'KB')
