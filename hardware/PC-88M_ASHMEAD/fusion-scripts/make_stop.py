# -*- coding: utf-8 -*-
"""ステーション (ペン穴の上) でカラーが内側へ倒れないようにする当て板。サーボ1ホルダのねじ 2 本を共有する別部品。

形 (ロボット組立の座標 [mm], ドラム軸 C=(33,60), ステーションは C から 180°)
  台:   レールの +x ブリッジの上 (z73) に載る板 x52.5〜59.5, y53〜67, 厚さ 4。ホルダのねじ穴 φ3.4 x2 (長いねじに替える)
  腕:   台から軸の上を通ってステーション側へ。y56〜64 (+x 側はペンが来ない: ペンの中心は 45〜315°)
        軸から先 (ステーション側) は 半径 11 以内 に収める (ほかのカラーは 半径 11.5 から外を通る)
  扇 (30〜330°, ペンの来る範囲を全部おおう。待っているペンも倒れない):
    当て板: 半径 7〜11, z73〜86。カラー (内側の面は半径 11.5) の内側に 0.5 のすき間で立つ
    ペンのガイド: z86〜100 (カラーより上), 半径 10〜13.6。ペンの六角の内側の面 (軸から 14) に 0.4 のすき間
  下の円錐: 扇の下 (z66〜73) に、半径 6 → 11 に広がる円錐。上がってくるカラーを外へ逃がす
  外側の壁は作れない (外側へ渡す腕が、ペンの通り道を横切るため)
書き出し: reprint/当て板.stl (z73 の面が下) と reprint/当て板_円錐.stl (別部品。接着剤で扇の下面に貼る)
"""
import adsk.core, adsk.fusion, traceback, json, os, sys, importlib, math

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
OUT = os.path.join(HERE, 'make_stop_report.json')
STL = os.path.join(HERE, 'reprint', '当て板.stl')
STL_CONE = os.path.join(HERE, 'reprint', '当て板_円錐.stl')

Z0 = 73.0          # レールのブリッジの上面
T = 4.0            # 台と腕の厚さ
STOP_R0, STOP_R1 = 7.0, 11.0
STOP_A = 15.0      # 180° ± 15°
STOP_TOP = 86.0    # 上げたカラーの上端 (2320us で 約 85.5) より上
GUIDE_Z0, GUIDE_Z1 = 86.5, 100.0
GUIDE_R1 = 13.6    # ペンの六角の内側の面は軸から 14 (平らな面が軸を向く)
GUIDE_R0 = 10.0
FAN_A0, FAN_A1 = 30.0, 330.0   # 扇の範囲 (+x 側の 腕 の所だけ空く)
CONE_Z0, CONE_R0 = 66.0, 6.0    # 下の円錐の先 (z73 から 7 下で 半径 6。傾き 約 35°)


def run(context):
    res = {}
    try:
        import build_pen_changer as B
        importlib.reload(B)
        app = adsk.core.Application.get()
        design = adsk.fusion.Design.cast(app.activeProduct)
        root = design.rootComponent
        cx, cy = B.P['CX'], B.P['CY']

        base = B.box(52.5, 53.0, Z0, 59.5, 67.0, Z0 + T)
        arm = B.box(cx, 56.0, Z0, 52.5 + 0.01, 64.0, Z0 + T)
        # 扇: ペンの来る範囲 (中心 45〜315°) を全部おおう。ステーション以外で待っているペンも倒れない
        disc = B.sector(0, STOP_R1, FAN_A0, FAN_A1, Z0, Z0 + T)               # 腕とつなぐ床 (半径 11 以内)
        hub = B.cyl(cx, cy, Z0, Z0 + T, 5.0)
        stop = B.sector(STOP_R0, STOP_R1, FAN_A0, FAN_A1, Z0, STOP_TOP)
        guide = B.sector(GUIDE_R0, GUIDE_R1, FAN_A0, FAN_A1, STOP_TOP - 0.01, GUIDE_Z1)
        # 下の円錐: ステーションのカラーが上がってくるとき、内側へ傾いていても扇の下面に引っかからず
        # 外 (棚の側) へ押し出されるように。z73 で半径 11 → CONE_Z0 で半径 CONE_R0
        cone = B.op(B.cyl(cx, cy, CONE_Z0, Z0 + 0.01, CONE_R0, STOP_R1), B.wedge(FAN_A0, FAN_A1, CONE_Z0 - 1, Z0 + 1), 'i')
        part = B.U(base, arm, disc, hub, stop, guide)     # 円錐は別部品 (接着剤で扇の下面に貼る)
        for x, y in B.HOLDER_SCREWS:
            B.D(part, B.cyl(x, y, Z0 - 1, Z0 + T + 1, 1.7))

        # 当たり検査: カラーとペンを ドラムの回転 (中心 45〜315° = 今の位置から -67.5〜+67.5°) で回し、
        # ステーションのカラーは上の位置 (2320us 相当で +1.5) でも見る
        others = {}
        for o in root.allOccurrences:
            n = o.component.name
            if n.startswith('カラー') or n.startswith('ペン') and n != 'ペン切替' or n in ('レール', 'サーボ1ホルダ', 'サーボ1', 'スライダ', 'ベース', 'ドラム'):
                if o.bRepBodies.count:
                    others[n] = B.tbm.copy(o.bRepBodies.item(0))
        hits = []
        moving = [(n, b) for n, b in others.items() if n.startswith('カラー') or n.startswith('ペン')]
        fixed = [(n, b) for n, b in others.items() if n in ('レール', 'サーボ1ホルダ', 'サーボ1', 'スライダ', 'ベース')]
        B.check([('当て板', part), ('円錐', cone)], fixed, 'fixed', hits)
        for rot in range(-75, 76, 5):
            B.check([('当て板', part), ('円錐', cone)], [(n, B.moved(b, rot=rot)) for n, b in moving], 'rot%+d' % rot, hits)
            B.check([('当て板', part), ('円錐', cone)], [(n, B.moved(b, dz=1.5, rot=rot)) for n, b in moving], 'rot%+d_up' % rot, hits)
        res['hits'] = hits
        res['found'] = sorted(others.keys())

        # 近さ: カラー (rot=0 で 180° に来るペン) との最小すき間を, 当て板を外へ 0.1 ずつ太らせて見る
        gap = None
        for k in range(1, 11):
            fat = B.sector(STOP_R0, STOP_R1 + 0.1 * k, FAN_A0, FAN_A1, Z0, STOP_TOP)
            for n, b in moving:
                if n.startswith('カラー') and B.vol(fat, b) > 0.001:
                    gap = gap or round(0.1 * k, 1)
        res['gap_to_station_collar_mm'] = gap

        pc = None
        for o in root.occurrences:
            if o.component.name == 'ペン切替':
                pc = o
        tgt = pc.component if pc else root
        for o in list(tgt.occurrences):
            if o.component.name in ('当て板', '当て板_円錐'):
                o.deleteMe()
        occ2 = tgt.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        c2 = occ2.component
        c2.name = '当て板_円錐'
        bf2 = c2.features.baseFeatures.add()
        bf2.startEdit()
        c2.bRepBodies.add(cone, bf2)
        bf2.finishEdit()
        c2.bRepBodies.item(0).name = '当て板_円錐'
        occ = tgt.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        comp = occ.component
        comp.name = '当て板'
        bf = comp.features.baseFeatures.add()
        bf.startEdit()
        comp.bRepBodies.add(part, bf)
        bf.finishEdit()
        body = comp.bRepBodies.item(0)
        body.name = '当て板'
        flog = []
        try:
            for _ in range(2):
                B.fillet_body(comp, comp.bRepBodies.item(0), 0.6, flog)
                if flog[-1].get('filleted', 0) == 0:
                    break
        except Exception:
            res['fillet_error'] = traceback.format_exc()[-400:]
        res['fillet'] = [{k: v for k, v in x.items() if k != 'edges'} for x in flog]
        body = comp.bRepBodies.item(0)
        x = body.boundingBox
        res['bbox_mm'] = [round(v * 10, 2) for v in (x.minPoint.x, x.minPoint.y, x.minPoint.z, x.maxPoint.x, x.maxPoint.y, x.maxPoint.z)]
        res['vol_cm3'] = round(body.volume, 3)
        em = design.exportManager
        opt = em.createSTLExportOptions(body, STL)
        opt.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
        em.execute(opt)
        opt2 = em.createSTLExportOptions(c2.bRepBodies.item(0), STL_CONE)
        opt2.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
        em.execute(opt2)
        res['stl'] = [STL, STL_CONE]
        res['ok'] = True
    except Exception:
        res['error'] = traceback.format_exc()
    with open(OUT, 'w', encoding='utf-8') as f:
        json.dump(res, f, ensure_ascii=False, indent=1)
