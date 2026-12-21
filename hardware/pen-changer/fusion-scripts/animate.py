# -*- coding: utf-8 -*-
"""動作アニメーション用のコマを Fusion のビューから書き出す。
ペン切替の部品 (ドラム・ペン・カラー・スライダ・クランク) を動かして 1 コマずつ保存し、
最後に全部を元の位置に戻す。GIF にまとめるのは make_gif.py。"""
import adsk.core, adsk.fusion, json, math, os, traceback

HERE = os.path.dirname(os.path.abspath(__file__))
FR = os.path.join(HERE, 'frames')

CX, CY = 3.3, 6.0                      # ドラム軸 (cm)
PEN_ANG = (112.5, 157.5, 202.5, 247.5)
S2_Y, S2_R = 9.8, 2.7                  # クランク軸 (cm)
LEDGE, SLOT_DZ = 7.3, 0.175
TH_UP = 180.0 - math.degrees(math.asin(5.05 / 2 / S2_R))
TH_DN = 360.0 - TH_UP
PIN_UP_Z = LEDGE + SLOT_DZ
S2_Z = PIN_UP_Z - S2_R * math.sin(math.radians(TH_UP))
PEN_DROP = 4.85
COLORS = ('色1', '色2', '色3', '色4')

N_ROT, N_MOVE, N_HOLD = 9, 9, 4
CAM = ((-220, 190, 160), (28, 62, 40), 215)     # eye, target (mm), 視野 (mm)
W, H = 960, 720


def ease(t):
    return 0.5 - 0.5 * math.cos(math.pi * t)


def run(context):
    app = adsk.core.Application.get()
    res = {'frames': []}
    occs = {}
    try:
        design = adsk.fusion.Design.cast(app.activeProduct)
        root = design.rootComponent
        top = None
        for o in root.occurrences:
            if o.component.name == 'ペン切替':
                top = o
        if top is None:
            raise RuntimeError('ペン切替 がない')
        for o in top.childOccurrences:
            occs[o.component.name] = o

        vp = app.activeViewport
        cam = vp.camera
        cam.isSmoothTransition = False
        eye, tgt, ext = CAM
        cam.eye = adsk.core.Point3D.create(eye[0] / 10, eye[1] / 10, eye[2] / 10)
        cam.target = adsk.core.Point3D.create(tgt[0] / 10, tgt[1] / 10, tgt[2] / 10)
        cam.upVector = adsk.core.Vector3D.create(0, 0, 1)
        cam.isFitView = False
        cam.viewExtents = ext / 10
        vp.camera = cam

        os.makedirs(FR, exist_ok=True)
        for f in os.listdir(FR):
            if f.endswith('.png'):
                os.remove(os.path.join(FR, f))

        def rot_z(deg):
            m = adsk.core.Matrix3D.create()
            m.setToRotation(math.radians(deg), adsk.core.Vector3D.create(0, 0, 1), adsk.core.Point3D.create(CX, CY, 0))
            return m

        def pose(drum_deg, th, active):
            dz = (S2_Z + S2_R * math.sin(math.radians(th))) - PIN_UP_Z
            occs['ドラム'].transform2 = rot_z(drum_deg)
            for i in range(4):
                m = rot_z(drum_deg)
                if i == active:
                    t = adsk.core.Matrix3D.create()
                    t.translation = adsk.core.Vector3D.create(0, 0, max(dz, -PEN_DROP))
                    m.transformBy(t)
                for nm in ('ペン%d' % i, 'カラー%d' % i):
                    if nm in occs:
                        occs[nm].transform2 = m
            t = adsk.core.Matrix3D.create()
            t.translation = adsk.core.Vector3D.create(0, 0, dz)
            occs['スライダ'].transform2 = t
            m = adsk.core.Matrix3D.create()
            m.setToRotation(math.radians(th - TH_UP), adsk.core.Vector3D.create(1, 0, 0),
                            adsk.core.Point3D.create(0, S2_Y, S2_Z))
            occs['クランク'].transform2 = m

        idx = [0]

        def shot(drum_deg, th, active, label):
            pose(drum_deg, th, active)
            vp.refresh()
            adsk.doEvents()
            fn = os.path.join(FR, 'f%03d.png' % idx[0])
            vp.saveAsImageFile(fn, W, H)
            res['frames'].append({'file': os.path.basename(fn), 'drum': round(drum_deg, 1),
                                  'servo2': round(th - TH_UP, 1), 'label': label})
            idx[0] += 1

        cur = 0.0
        for _ in range(3):
            shot(cur, TH_UP, -1, '待機 (サーボ1 中立)')
        for i in range(4):
            target = 180.0 - PEN_ANG[i]
            for k in range(1, N_ROT + 1):
                d = cur + (target - cur) * ease(k / N_ROT)
                shot(d, TH_UP, -1, 'サーボ1: ドラムを回して %s をペン穴の上へ' % COLORS[i])
            cur = target
            for k in range(1, N_MOVE + 1):
                th = TH_UP + (TH_DN - TH_UP) * ease(k / N_MOVE)
                shot(cur, th, i, 'サーボ2: クランクでスライダを下げる (%s ペンダウン)' % COLORS[i])
            for _ in range(N_HOLD):
                shot(cur, TH_DN, i, '%s で描画中' % COLORS[i])
            for k in range(1, N_MOVE + 1):
                th = TH_DN + (TH_UP - TH_DN) * ease(k / N_MOVE)
                shot(cur, th, i, 'サーボ2: スライダを上げる (ペンアップ)')
        for k in range(1, N_ROT + 1):
            d = cur * (1 - ease(k / N_ROT))
            shot(d, TH_UP, -1, 'サーボ1: 中立へ戻す')
        res['TH_UP'] = TH_UP
        res['TH_DN'] = TH_DN
    except Exception:
        res['error'] = traceback.format_exc()
    finally:
        try:
            for o in occs.values():
                o.transform2 = adsk.core.Matrix3D.create()
            app.activeViewport.refresh()
        except Exception:
            res['restore_error'] = traceback.format_exc()
    with open(os.path.join(HERE, 'animate.json'), 'w', encoding='utf-8') as f:
        json.dump(res, f, ensure_ascii=False, indent=1)
