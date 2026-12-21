# -*- coding: utf-8 -*-
"""ドラム v4: 利用者の v3 (Fusion の ペン切替/ドラム, z7.5〜27) をもとに
  1. 六角の穴の外側の切り欠きをふさぐ: 外周の帯 (半径 20.8〜23.5) を全高で足してから六角の穴を開け直す
     (六角の角は半径 22.38 なので外の壁は 1.1。帯の内側 20.8 はホーンの腕の先 (半径 20.2) より外)
  2. 下へ伸ばす: ペンの帯 (半径 12〜24.8, 100〜260°) をベースの溝 (半径 11.5〜25.5, 27〜333°, 貫通) の中へ
     z2 まで (フレーム上面 z1 の 1 上)。中心のハブはベース (z5) があるので z6 まで。
     上は伸ばせない: 下ろしたときカラーの下面が z 約 27 まで来る (上げの 2320us とペン先の高さから)
書き出し: reprint/ドラム_v4.stl (ロボット組立の座標のまま。下が z2)
"""
import adsk.core, adsk.fusion, traceback, json, os, sys, importlib

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
OUT = os.path.join(HERE, 'make_drum_v4_report.json')
STL = os.path.join(HERE, 'reprint', 'ドラム_v4.stl')

RING_Z0 = 2.0
HUB_Z0 = 6.0
RING_R0, RING_R1 = 12.0, 24.8
RING_A0, RING_A1 = 100.0, 260.0
OUT_R0 = 20.8


def bb(b):
    x = b.boundingBox
    return [round(v * 10, 2) for v in (x.minPoint.x, x.minPoint.y, x.minPoint.z, x.maxPoint.x, x.maxPoint.y, x.maxPoint.z)]


def run(context):
    res = {}
    try:
        import build_pen_changer as B
        importlib.reload(B)
        app = adsk.core.Application.get()
        design = adsk.fusion.Design.cast(app.activeProduct)
        root = design.rootComponent
        P = B.P
        cx, cy = P['CX'], P['CY']
        src = None
        bodies = {}
        for o in root.allOccurrences:
            n = o.component.name
            if o.bRepBodies.count:
                bodies[n] = o.bRepBodies.item(0)
            if n == 'ドラム':
                src = o
        if src is None:
            raise RuntimeError('ドラム が見つからない')
        v3 = B.tbm.copy(src.bRepBodies.item(0))
        res['v3_bbox'] = bb(v3)
        z_top = v3.boundingBox.maxPoint.z * 10

        d = v3
        holes = []
        for a in P['PEN_ANG']:
            x, y = B.polar(P['PEN_R'], a)
            holes.append(B.hexprism(x, y, 0.0, z_top + 1, P['HOLE_AF'], a))
        # 1. 外周の帯 (切り欠きをふさぐ)
        band = B.sector(OUT_R0, P['DRUM_R'], 94.0, 266.0, HUB_Z0, z_top)      # ベースの上 (z6) から。下は ring
        # 2. 下へ伸ばす
        ring = B.sector(RING_R0, RING_R1, RING_A0, RING_A1, RING_Z0, 7.6)
        hub = B.cyl(cx, cy, HUB_Z0, 7.6, RING_R0 + 0.01)
        B.U(d, band, ring, hub)
        for h in holes:
            B.D(d, h)
        B.D(d, B.cyl(cx, cy, 0, 9.0, 3.0))      # 中心ねじの頭の逃げ (下から)
        res['v4_bbox'] = bb(d)
        res['v4_vol_cm3'] = round(d.volume, 3)

        # 当たり検査: ドラムを -70〜+70° 回して ベース / ガイド / フレーム / サーボ1 / ホルダ / 配線の通り道
        fixed = [(n, B.tbm.copy(bodies[n])) for n in ('ベース', 'ガイド', 'フレーム', 'サーボ1', 'サーボ1ホルダ') if n in bodies]
        fixed.append(('配線の通り道', B.make_wire_space()))
        hits = []
        B.check([('ドラム_v3 (元)', B.tbm.copy(src.bRepBodies.item(0)))], fixed, 'v3 rot+0', hits)
        for rot in range(-70, 71, 5):
            B.check([('ドラム_v4', B.moved(d, rot=rot))], fixed, 'rot%+d' % rot, hits)
        res['hits'] = hits
        # ベースの溝との半径のすき間 (帯を 0.1 ずつ太らせる)
        gap = {}
        for side, mk in (('外', lambda e: B.sector(RING_R0, RING_R1 + e, RING_A0, RING_A1, RING_Z0, 4.9)),
                         ('内', lambda e: B.sector(RING_R0 - e, RING_R1, RING_A0, RING_A1, RING_Z0, 4.9))):
            for k in range(1, 15):
                if B.vol(mk(0.1 * k), bodies['ベース']) > 0.001:
                    gap[side] = round(0.1 * k, 1)
                    break
        res['base_slot_gap_mm'] = gap

        pc = src.assemblyContext
        tgt = pc.component if pc else root
        for o in list(tgt.occurrences):
            if o.component.name == 'ドラム_v4':
                o.deleteMe()
        occ = tgt.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        comp = occ.component
        comp.name = 'ドラム_v4'
        bf = comp.features.baseFeatures.add()
        bf.startEdit()
        comp.bRepBodies.add(d, bf)
        bf.finishEdit()
        body = comp.bRepBodies.item(0)
        body.name = 'ドラム_v4'
        src.isLightBulbOn = False            # v3 は隠す (消さない)
        em = design.exportManager
        opt = em.createSTLExportOptions(body, STL)
        opt.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
        em.execute(opt)
        res['stl'] = STL
        res['ok'] = True
    except Exception:
        res['error'] = traceback.format_exc()
    with open(OUT, 'w', encoding='utf-8') as f:
        json.dump(res, f, ensure_ascii=False, indent=1)
