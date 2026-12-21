# -*- coding: utf-8 -*-
"""stl/*_asm.stl (組立位置) を刷る向きに回して、床 (z=0) に置いた stl/print/*.stl を作る。"""
import os, glob, json
import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, 'stl')
DST = os.path.join(SRC, 'print')

# 下に向ける面の法線 (組立座標)
DOWN = {
    'ガイド': (0, 0, 1),          # フランジ上面を床に
    '受け': (0, 0, -1),
    'ベース': (0, 0, -1),
    'ドラム': (0, 0, -1),         # ホーンの溝が上
    'レール': (0, 0, -1),         # 棚の下面を床に
    'サーボ1ホルダ': (0, -1, 0),  # 板の面を床に
    'スライダ': (-1, 0, 0),       # ヨーク板を床に
    'クランク': (1, 0, 0),        # ピンを上に
    'ピン座金': (1, 0, 0),
    'カラー': (0, 0, -1),
}


def main():
    os.makedirs(DST, exist_ok=True)
    for f in glob.glob(os.path.join(DST, '*.stl')):
        os.remove(f)
    rep = {}
    for fn in sorted(glob.glob(os.path.join(SRC, '*_asm.stl'))):
        name = os.path.basename(fn)[:-len('_asm.stl')]
        m = trimesh.load(fn)
        R = trimesh.geometry.align_vectors(np.array(DOWN[name], float), np.array([0, 0, -1.0]))
        m.apply_transform(R)
        lo = m.bounds[0]
        m.apply_translation([-lo[0], -lo[1], -lo[2]])
        out = os.path.join(DST, name + '.stl')
        m.export(out)
        rep[name] = {'size_mm': [round(v, 1) for v in m.extents], 'watertight': bool(m.is_watertight),
                     'volume_cm3': round(m.volume / 1000, 1)}
    print(json.dumps(rep, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main()
