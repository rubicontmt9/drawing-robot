# -*- coding: utf-8 -*-
"""4色ペン切替機構 (ロボット組立 用) を Fusion に作るスクリプト。 v2 (小型化)

座標はロボット組立のルート座標 [mm]。フレーム上面 z=1、ペン穴 (15,60) φ10。
天板の x 60〜120 (z 1〜21) には利用者の置いたボディがあるので、機構は x <= 59.5 に収める。

構成
  ドラム軸 C=(33,60)、ペンは R18 に 45° 間隔で4本。ペン穴は C から 180° の方向 (ステーション)。
  サーボ1 は軸を下に向けてドラムの真上に吊る (ホルダはレールから下がる)。ドラムはホーン直結。
  ペンに付けたカラーの外向きタブが円弧レールに乗ってペンを吊る。ステーションだけ棚 (スライダ) が
  サーボ2 のクランク (スコッチヨーク) で上下し、ペンは自重で穴を通って紙に着く。

部品 (印刷するもの)
  ガイド / ベース / ドラム / レール / サーボ1ホルダ / スライダ / クランク / カラー x4
天板中央の φ12 (55,60) は配線用。その上 z28 まで、+x の端までは何も置かない。
固定は M3 ねじ + インサートナット (下穴 φ4.0) と、サーボ付属のねじだけ。
ベースはガイドの2本と、ギヤボックスを留めている (43,30) (43,90) のねじ (長いものに替える) で共締め。
参考 (印刷しない): SG90 x2、ペン (スタビロ ポイント88 六角 8mm) x4
"""
import adsk.core, adsk.fusion, traceback, json, math, os

HERE = os.path.dirname(os.path.abspath(__file__))
REPORT = os.path.join(HERE, 'build_report.json')
STL_DIR = os.path.join(HERE, 'stl')

X_MAX = 59.5                    # これより +x には出さない (利用者のボディ x>=60)

P = dict(
    CX=33.0, CY=60.0, SX=15.0, SY=60.0,
    FLOOR=-45.5,
    BASE_Z0=1.0, BASE_Z1=5.0,
    TIP_UP=3.0,                 # 上位置のペン先 (天板上面 z1 の 2mm 上)
    PEN_AF=8.0, PEN_LEN=150.0, HOLE_AF=8.5,
    PEN_R=18.0, PEN_ANG=(112.5, 157.5, 202.5, 247.5),
    COLLAR_AF=8.4, COLLAR_R=6.5, COLLAR_H=11.0,
    TAB_W=6.0, TAB_T=3.0, TAB_R0=4.5, TAB_R1=10.0,
    DRUM_R=23.5, DRUM_Z0=6.5, DRUM_Z1=23.0,   # 24.5 だと支柱 (内面 r25) に当たった (2026-12-14). 23.5 で すき間 1.5, 六角の角の外の壁 1.1
    LEDGE_RI=25.0, LEDGE_RO=31.0, WALL_RI=29.0, RAIL_RO=34.0,
)
P['PEN_DROP'] = P['TIP_UP'] - P['FLOOR']                       # 48.5
P['STROKE'] = P['PEN_DROP'] + 2.0                               # 押し付けの余裕 2
P['LEDGE'] = P['DRUM_Z1'] + 1.5 + P['PEN_DROP']                 # 73.0 下位置でカラーがドラムの 1.5 上

app = adsk.core.Application.get()
tbm = adsk.fusion.TemporaryBRepManager.get()


def V(x, y, z):
    return adsk.core.Vector3D.create(x, y, z)


def Pt(x, y, z):
    return adsk.core.Point3D.create(x / 10.0, y / 10.0, z / 10.0)


def box(x0, y0, z0, x1, y1, z1):
    c = Pt((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)
    o = adsk.core.OrientedBoundingBox3D.create(c, V(1, 0, 0), V(0, 1, 0),
                                               abs(x1 - x0) / 10, abs(y1 - y0) / 10, abs(z1 - z0) / 10)
    return tbm.createBox(o)


def obox(cx, cy, z0, z1, ang, L, W):
    a = math.radians(ang)
    o = adsk.core.OrientedBoundingBox3D.create(Pt(cx, cy, (z0 + z1) / 2), V(math.cos(a), math.sin(a), 0),
                                               V(-math.sin(a), math.cos(a), 0), L / 10, W / 10, (z1 - z0) / 10)
    return tbm.createBox(o)


def cyl(cx, cy, z0, z1, r, r2=None):
    return tbm.createCylinderOrCone(Pt(cx, cy, z0), r / 10, Pt(cx, cy, z1), (r if r2 is None else r2) / 10)


def cylx(x0, x1, cy, cz, r):
    return tbm.createCylinderOrCone(Pt(x0, cy, cz), r / 10, Pt(x1, cy, cz), r / 10)


def cyl_pts(p0, p1, r):
    return tbm.createCylinderOrCone(Pt(*p0), r / 10, Pt(*p1), r / 10)


def op(a, b, kind):
    t = {'u': adsk.fusion.BooleanTypes.UnionBooleanType,
         'd': adsk.fusion.BooleanTypes.DifferenceBooleanType,
         'i': adsk.fusion.BooleanTypes.IntersectionBooleanType}[kind]
    if not tbm.booleanOperation(a, b, t):
        raise RuntimeError('boolean failed: ' + kind)
    return a


def U(*bs):
    a = bs[0]
    for b in bs[1:]:
        op(a, b, 'u')
    return a


def D(a, *bs):
    for b in bs:
        op(a, b, 'd')
    return a


def hexprism(cx, cy, z0, z1, af, ang):
    h = None
    for k in range(3):
        b = obox(cx, cy, z0, z1, ang + 90 + 60 * k, af * 2, af)
        h = b if h is None else op(h, b, 'i')
    return h


def wedge(a0, a1, z0, z1, R=200.0):
    """C まわり a0..a1 [deg] のくさび (180° を超えてもよい)"""
    if a1 - a0 > 179:
        m = (a0 + a1) / 2
        return U(wedge(a0, m, z0, z1, R), wedge(m, a1, z0, z1, R))
    cx, cy = P['CX'], P['CY']
    out = None
    for a, side in ((a0, 1), (a1, -1)):
        r = math.radians(a)
        d = (math.cos(r), math.sin(r))
        n = (-math.sin(r) * side, math.cos(r) * side)
        c = (cx + n[0] * R / 2, cy + n[1] * R / 2)      # 半平面 (光線の前後とも)
        b = obox(c[0], c[1], z0, z1, a, 2 * R, R)
        out = b if out is None else op(out, b, 'i')
    return out


def sector(r0, r1, a0, a1, z0, z1):
    cx, cy = P['CX'], P['CY']
    s = cyl(cx, cy, z0, z1, r1)
    if r0 > 0:
        D(s, cyl(cx, cy, z0 - 1, z1 + 1, r0))
    return op(s, wedge(a0, a1, z0 - 1, z1 + 1), 'i')


def polar(r, a):
    t = math.radians(a)
    return P['CX'] + r * math.cos(t), P['CY'] + r * math.sin(t)


def clip_x(body):
    return op(body, box(-100, -100, -100, X_MAX, 300, 300), 'i')


def moved(body, dz=0.0, rot=0.0):
    b = tbm.copy(body)
    if rot:
        m = adsk.core.Matrix3D.create()
        m.setToRotation(math.radians(rot), V(0, 0, 1), Pt(P['CX'], P['CY'], 0))
        tbm.transform(b, m)
    if dz:
        m = adsk.core.Matrix3D.create()
        m.translation = V(0, 0, dz / 10)
        tbm.transform(b, m)
    return b


# ---------------- 共通 ----------------
FRAME_HOLES = [(5, 60), (13, 5), (13, 30), (13, 90), (13, 115), (15, 60), (25, 60), (43, 5), (43, 30), (43, 90),
               (43, 115), (55, 60), (64, 24.75), (64, 95.25), (85, 48), (85, 72), (114.2, 24.75), (114.2, 95.25),
               (115, 48), (115, 72)]
BOLTS = [(5, 60), (25, 60), (43, 30), (43, 90)]   # ベースを留める (ガイド2本、ギヤボックスのねじ2本と共締め)
WIRE = (55.0, 60.0, 6.0)                     # φ12 は配線を通す穴。上を空けておく
WIRE_Z = 28.0                                # この高さまでは何も置かない
INS_R, INS_DEPTH = 2.0, 6.0                  # M3 インサート (外径 4.2〜4.6) の下穴


def insert_down(x, y, z_face, depth=INS_DEPTH):
    return U(cyl(x, y, z_face - depth, z_face + 0.01, INS_R), cyl(x, y, z_face - depth - 4, z_face, 1.7))


# SG90 ローカル: 軸 (0,0)、長手 y' (-6 .. 16.8)、幅 x' ±6.1、高さ z' 0..22.7、タブ z' 15.9..18.4
SG = [((-6.1, -6.0, 0.0), (6.1, 16.8, 22.7)), ((-6.1, -10.7, 15.9), (6.1, 21.5, 18.4)),
      ((-2.4, -2.4, 22.7), (2.4, 2.4, 29.5)), ((-5.5, -5.5, 22.7), (5.5, 5.5, 26.7))]


def sg90_down(cx, cy, zb):
    """軸を -z に向けた SG90。底面 z=zb、長手 +x"""
    return U(*[box(cx + a[1], cy + a[0], zb - b[2], cx + b[1], cy + b[0], zb - a[2]) for a, b in SG])


def sg90_mx(bot_x, y, z):
    """軸を -x に向けた SG90。底面 x=bot_x、軸 (y,z)、長手 +z"""
    return U(*[box(bot_x - b[2], y + a[0], z + a[1], bot_x - a[2], y + b[0], z + b[1]) for a, b in SG])


# ---- サーボの取付寸法 (要実測: 下の値は SG90 互換品の代表値) ----
# タブ穴: 中心間 TAB_PITCH、付属のタッピングねじ (呼び 2mm) 用の下穴。ばらつきを逃がすため長手に ±TAB_SLOT の長穴
SERVO = dict(TAB_PITCH=27.5, TAB_PILOT_D=1.6, TAB_SLOT=0.4)
# ホーン: 付属の十字ホーン (ドラム) と片腕ホーン (クランク)
#   HUB_D     ボス径 (スプライン側)          ARM_T  腕の厚さ
#   ARM_W     腕の幅 (根元)                  ARM_L  中心から腕先まで (十字は長い腕)
#   HOLES     腕の穴の中心距離 (中心から)      HOLE_PILOT  付属の小ねじ用の下穴
#   CENTER_HEAD  中心ねじの頭の径 (ドラム/クランクに逃げを開ける)
HORN = dict(HUB_D=7.0, ARM_T=1.6, ARM_W=5.6, ARM_L_CROSS=16.0, ARM_L_SINGLE=19.5,
            HOLES=(6.5, 8.5, 10.5, 12.5, 14.5), USE_HOLES=(10.5, 14.5), HOLE_PILOT=1.3, CENTER_HEAD=4.6, CLEAR=0.3)


def horn_recess_z(cx, cy, z_top, arms_deg, arm_len):
    """上面 z_top から掘るホーンの逃げ (腕 + ボス)"""
    d = HORN['ARM_T'] + 0.1
    w = HORN['ARM_W'] + 2 * HORN['CLEAR']
    out = cyl(cx, cy, z_top - d, z_top + 1, HORN['HUB_D'] / 2 + HORN['CLEAR'])
    for a in arms_deg:
        L = arm_len + HORN['CLEAR']
        t = math.radians(a)
        U(out, obox(cx + math.cos(t) * L / 2, cy + math.sin(t) * L / 2, z_top - d, z_top + 1, a, L, w),
          cyl(cx + math.cos(t) * L, cy + math.sin(t) * L, z_top - d, z_top + 1, w / 2))
    return out


def tab_slot_z(x, y, z0, z1, along_x=True):
    """タブ用の下穴 (z 方向)、長手方向 (x) に長穴"""
    r, e = SERVO['TAB_PILOT_D'] / 2, SERVO['TAB_SLOT']
    return U(cyl(x - e, y, z0, z1, r), cyl(x + e, y, z0, z1, r), box(x - e, y - r, z0, x + e, y + r, z1))


def tab_slot_x(x0, x1, y, z):
    """タブ用の下穴 (x 方向)、長手方向 (z) に長穴"""
    r, e = SERVO['TAB_PILOT_D'] / 2, SERVO['TAB_SLOT']
    return U(cylx(x0, x1, y, z - e, r), cylx(x0, x1, y, z + e, r), box(x0, y - r, z - e, x1, y + r, z + e))


# サーボ1 (吊り下げ)
S1_ZB = P['DRUM_Z1'] + 27.8                     # ホーンがドラム上面の溝 (深さ 1.7) に入る
S1_TAB_Z0, S1_TAB_Z1 = S1_ZB - 18.4, S1_ZB - 15.9
S1_TAB_MID = (21.5 - 10.7) / 2                  # 軸からタブ穴の中点まで (長手、SG ローカル)
S1_NEAR_X = P['CX'] + S1_TAB_MID - SERVO['TAB_PITCH'] / 2
S1_FAR_X = P['CX'] + S1_TAB_MID + SERVO['TAB_PITCH'] / 2

S1_WIRE_W, S1_WIRE_DZ = 6.0, 6.0               # サーボ1の線の逃げ (幅、底から下へ)

# サーボ2 (クランク)
S2 = dict(BOT_X=26.0, Y=98.0, R=27.0)
S2['HORN_X'] = S2['BOT_X'] - 29.5               # -3.5
S2['TAB_X1'] = S2['BOT_X'] - 15.9               # 10.1
SLOT_DZ = 1.75
TH_UP = 180.0 - math.degrees(math.asin(P['STROKE'] / 2 / S2['R']))
PIN_UP_Z = P['LEDGE'] + SLOT_DZ
S2['Z'] = PIN_UP_Z - S2['R'] * math.sin(math.radians(TH_UP))
PIN_R = 2.5
YOKE_X = (-11.5, -7.0)
PIN_END_X = YOKE_X[0] - 0.3                     # ピン先はヨークの外面から 0.3 出す (座金がヨークを挟まない)
PIN_PILOT_L = 7.0
WASHER_R, WASHER_T = 4.5, 1.5

# ステーションまわり
SHELF_HALF, GAP_HALF = 8.0, 9.0                 # 棚 ±8°、レールの切れ目 ±9°
TOWER_Y = ((44.0, 54.0), (66.0, 76.0))          # 案内柱 (y)。溝を深くし、インサートの肉を 1.75 取るため外へ広げた
TOWER_X = (-3.0, 8.0)
GROOVE_X = (-0.5, 2.5)                         # 溝の -x 側の壁を 2.5 残す (前は 1.2 で、丸めで消えた)
GROOVE_D = 2.5                                  # 案内溝の深さ (舌のかかり 2.2)
TONGUE_CLR = 0.25                               # 舌と溝の x のすき間 (片側)
EAR_SCREWS = ((2.0, 47.75), (2.0, 72.25))
EAR_TOP = P['LEDGE'] + 6.0
RAIL_POSTS = (50, 125, 235, 310)
HOLDER_SCREWS = ((55.75, 56.5), (55.75, 63.5))
POST_R, POST_RAD = 30.25, 10.5                  # レール支柱の中心半径・半径方向の長さ (r 25〜35.5)。インサート r31.5 の外の肉 2.0


# ---------------- 部品 ----------------
def make_guide():
    z0 = -35.0
    g = U(box(0, 52, -6, 30, 68, 0), cyl(P['SX'], P['SY'], z0, -5, 8.0))
    D(g, cyl(P['SX'], P['SY'], z0 - 1, 1, 4.8), cyl(P['SX'], P['SY'], z0 - 0.01, z0 + 1.5, 6.0, 4.8))
    for x, y in ((5, 60), (25, 60)):
        D(g, cyl(x, y, -7, 1, 1.7), cyl(x, y, -5.0, 0.01, INS_R))
    return g


def rib(x, y, ang, L, H, t, z0):
    """三角リブ: (x,y) の柱の面から ang 方向に長さ L、根元の高さ H、厚さ t、下面 z0"""
    a = math.radians(ang)
    d = (math.cos(a), math.sin(a))
    r = obox(x + d[0] * L / 2, y + d[1] * L / 2, z0 - 0.01, z0 + H, ang, L, t)
    # 斜辺 (根元の上 (0,H) → 先端 (L,0)) より上を切る
    s = math.hypot(L, H)
    ns, nz = H / s, L / s                      # 斜面の外向き法線 (進む向き s, 高さ z)
    big = 4 * s
    c = Pt(x + d[0] * (L / 2 + ns * big / 2), y + d[1] * (L / 2 + ns * big / 2), z0 + H / 2 + nz * big / 2)
    o = adsk.core.OrientedBoundingBox3D.create(c, V(d[0] * L / s, d[1] * L / s, -H / s), V(-d[1], d[0], 0),
                                               big / 10, big / 10, big / 10)
    return D(r, tbm.createBox(o))


RIB_T, RIB_H = 3.0, 20.0     # リブの厚さ・根元の高さ


def make_base_ribs(z1):
    """柱の根元のリブ (レール支柱は円周方向に左右、案内柱は外側 ±y と、y の小さい柱の -x)"""
    ribs = []
    for a in RAIL_POSTS:
        for s in (1, -1):
            # 支柱の側面 (円周方向に 4mm 先) から接線方向へ
            x, y = polar(29.0, a + s * math.degrees(4.0 / 29.0))
            ribs.append(rib(x, y, a + s * 90, 12.0, RIB_H, RIB_T, z1))
    yc = [(y0 + y1) / 2 for y0, y1 in TOWER_Y]
    xc = (TOWER_X[0] + TOWER_X[1]) / 2
    # -x 側は y の小さい柱だけ (もう一方の -x 側はスライダの腕とヨークが z6.5 まで下りてくる)
    ribs.append(rib(TOWER_X[0], yc[0], 180, 8.0, RIB_H, RIB_T, z1))
    ribs.append(rib(xc, TOWER_Y[0][0], -90, 7.0, RIB_H, RIB_T, z1))
    ribs.append(rib(xc, TOWER_Y[1][1], 90, 7.0, RIB_H, RIB_T, z1))
    return [clip_x(r) for r in ribs]


def make_base():
    z0, z1 = P['BASE_Z0'], P['BASE_Z1']
    cx, cy = P['CX'], P['CY']
    b = U(cyl(cx, cy, z0, z1, 35.5), box(TOWER_X[0], TOWER_Y[0][0] - 1, z0, 12, TOWER_Y[1][1] + 1, z1), box(3, 86, z0, 26, 108, z1))
    clip_x(b)
    # ペン先の通り道 (ペンの掃く角度 29.4〜330.6°) を抜く
    D(b, sector(11.5, 25.5, 27.0, 333.0, z0 - 1, z1 + 1))
    # 案内柱
    for (y0, y1) in TOWER_Y:
        U(b, box(TOWER_X[0], y0, z1 - 0.01, TOWER_X[1], y1, P['LEDGE'] - 3.0))
    D(b, box(GROOVE_X[0], TOWER_Y[0][1] - GROOVE_D, z1, GROOVE_X[1], TOWER_Y[0][1] + 0.01, P['LEDGE']),
      box(GROOVE_X[0], TOWER_Y[1][0] - 0.01, z1, GROOVE_X[1], TOWER_Y[1][0] + GROOVE_D, P['LEDGE']))
    # レール支柱
    for a in RAIL_POSTS:
        x, y = polar(POST_R, a)
        U(b, obox(x, y, z1 - 0.01, P['LEDGE'] - 3.0, a, POST_RAD, 8))
    # 柱の根元のリブ。案内柱の外側のリブの下は板を張り出す
    xc = (TOWER_X[0] + TOWER_X[1]) / 2
    U(b, box(TOWER_X[0] - 8.5, TOWER_Y[0][0] + 0.5, z0, TOWER_X[0] + 0.01, TOWER_Y[0][1] - 0.5, z1),
      box(xc - 3.5, TOWER_Y[0][0] - 7.5, z0, xc + 3.5, TOWER_Y[0][0] + 0.01, z1),
      box(xc - 3.5, TOWER_Y[1][1] - 0.01, z0, xc + 3.5, TOWER_Y[1][1] + 7.5, z1))
    for r in make_base_ribs(z1):
        U(b, r)
    # サーボ2 ブラケット
    t1 = S2['TAB_X1']
    U(b, box(t1, 89, z1 - 0.01, t1 + 3, 107, S2['Z'] + 22.0), box(t1, 104.5, z1 - 0.01, 24, 107, 35))
    D(b, box(t1 - 1, S2['Y'] - 6.3, S2['Z'] - 6.2, t1 + 4, S2['Y'] + 6.3, S2['Z'] + 17.0))
    for zz in (S2['Z'] + S1_TAB_MID - SERVO['TAB_PITCH'] / 2, S2['Z'] + S1_TAB_MID + SERVO['TAB_PITCH'] / 2):
        D(b, tab_slot_x(t1 - 1, t1 + 4, S2['Y'], zz))
    # インサート
    for x, y in EAR_SCREWS:
        D(b, insert_down(x, y, P['LEDGE'] - 3.0))
    for a in RAIL_POSTS:
        x, y = polar(31.5, a)
        D(b, insert_down(x, y, P['LEDGE'] - 3.0))
    # 天板の穴
    for (x, y) in FRAME_HOLES:
        if (x, y) in BOLTS:
            D(b, cyl(x, y, z0 - 1, z1 + 1, 1.7), cyl(x, y, z1 - 2.5, z1 + 2, 3.3))
        elif (x, y) == (P['SX'], P['SY']):
            D(b, cyl(x, y, z0 - 1, z1 + 1, 5.0))
        elif (x, y) == WIRE[:2]:
            # 配線穴と、+x の端まで抜いた溝 (配線を通したまま横から入れられる)
            D(b, cyl(x, y, z0 - 1, z1 + 1, WIRE[2] + 0.5), box(x, y - WIRE[2] - 0.5, z0 - 1, X_MAX + 1, y + WIRE[2] + 0.5, z1 + 1))
        else:
            D(b, cyl(x, y, z0 - 1, z1 + 0.5, 3.6))
    return b


def make_drum():
    cx, cy = P['CX'], P['CY']
    z0, z1 = P['DRUM_Z0'], P['DRUM_Z1']
    # ペンのある側 (ドラム座標 94〜266°) と中心のハブだけ。+x 側は配線の通り道として空ける
    d = U(sector(0, P['DRUM_R'], 94.0, 266.0, z0, z1), cyl(cx, cy, z0, z1, 13.0))
    # 十字ホーンの逃げ (上面)、中心ねじの頭の逃げ、ホーン止めの小ねじ (180° の腕の穴)
    D(d, horn_recess_z(cx, cy, z1, (0, 90, 180, 270), HORN['ARM_L_CROSS']))
    D(d, cyl(cx, cy, z0 - 1, z1 + 1, HORN['CENTER_HEAD'] / 2 + 0.3))
    for rr in HORN['USE_HOLES']:
        x, y = polar(rr, 180)
        D(d, cyl(x, y, z1 - 8, z1 + 1, HORN['HOLE_PILOT'] / 2))
    for a in P['PEN_ANG']:
        x, y = polar(P['PEN_R'], a)
        D(d, hexprism(x, y, z0 - 1, z1 + 1, P['HOLE_AF'], a))
        D(d, cyl(x, y, z1 - 1.2, z1 + 0.01, P['HOLE_AF'] / 2 + 0.3, P['HOLE_AF'] / 2 + 1.2))   # 面取りが外周を破らないように (DRUM_R 23.5)
    return d


def make_wire_space():
    """配線の通り道 (検査用): φ12 穴の上と、+x の端へ抜ける空間"""
    x, y, r = WIRE
    return U(cyl(x, y, -5.0, WIRE_Z, r), box(x, y - r, P['BASE_Z1'], X_MAX, y + r, WIRE_Z))


def make_holder():
    """サーボ1ホルダ。y 52〜66 の板。-y の面 (y=52) を床にして横倒しで刷る。上端の厚い所 (y 52〜68) と -y 面をそろえる"""
    y0, y1 = 52.0, 66.0
    zb, t0, t1 = S1_ZB, S1_TAB_Z0, S1_TAB_Z1
    top = P['LEDGE'] - 3.0
    near_x0 = P['CX'] - 10.7
    h = U(box(54.0, y0, t1, 58.5, y1, top),                     # 縦板 (レールのブリッジから下がる)
          box(52.0, 52.0, top - 11.0, X_MAX, 68.0, top),       # 上端の厚い所 (インサートの肉 1.75)
          box(P['CX'] + 16.9, y0, t1, 58.5, y1, t1 + 3.0),     # 遠い側のタブの上
          box(near_x0, y0, zb, 58.5, y1, zb + 3.0),            # サーボの底 (上) を押さえる
          box(near_x0, y0, t1, P['CX'] - 6.1, y1, zb + 0.01))  # 近い側の脚
    for x in (S1_NEAR_X, S1_FAR_X):
        D(h, tab_slot_z(x, P['CY'], t1 - 1, t1 + 7))
    # 線の逃げ: SG90 の線は軸のある側の端面、底 (吊り下げなので上) の近くから出る。
    # 近い側の脚と押さえ板を切り欠き、線を上へ曲げて押さえ板の上へ出す
    D(h, box(near_x0 - 1, P['CY'] - S1_WIRE_W / 2, zb - S1_WIRE_DZ, P['CX'] - 6.1 + 0.5, P['CY'] + S1_WIRE_W / 2, zb + 4))
    for x, y in HOLDER_SCREWS:
        D(h, insert_down(x, y, top))
    return h


def lprofile(r_ri, r_out, a0, a1, ledge):
    return U(sector(r_ri, r_out, a0, a1, ledge - 3.0, ledge),
             sector(P['WALL_RI'], r_out, a0, a1, ledge - 0.01, ledge + 4.5))


def make_rail():
    L = P['LEDGE']
    r = lprofile(P['LEDGE_RI'], P['RAIL_RO'], 180 + GAP_HALF, 360 + 180 - GAP_HALF, L)
    clip_x(r)
    U(r, box(53.5, 40, L - 3, X_MAX, 80, L))                  # +x 側のブリッジ (ホルダを吊る)
    # 案内柱の上の耳 (上半分はタブの通り道より外)
    for (y0, y1) in TOWER_Y:
        U(r, box(TOWER_X[0], y0, L - 3, TOWER_X[1], y1, L), box(TOWER_X[0], y0, L - 0.01, 4.5, y1, EAR_TOP))
    D(r, box(GROOVE_X[0], TOWER_Y[0][1] - GROOVE_D, L - 4, GROOVE_X[1], TOWER_Y[0][1] + 0.01, EAR_TOP + 1),
      box(GROOVE_X[0], TOWER_Y[1][0] - 0.01, L - 4, GROOVE_X[1], TOWER_Y[1][0] + GROOVE_D, EAR_TOP + 1))
    # スライダの棒の逃げ
    D(r, box(TOWER_X[0] - 1, TOWER_Y[0][1] + 0.01, L - 4, 3.0, TOWER_Y[1][0] - 0.01, EAR_TOP + 1))
    for x, y in EAR_SCREWS:
        D(r, cyl(x, y, L - 4, EAR_TOP + 1, 1.7))
    for a in RAIL_POSTS:
        x, y = polar(31.5, a)
        D(r, cyl(x, y, L - 4, L + 6, 1.7))
    for x, y in HOLDER_SCREWS:
        D(r, cyl(x, y, L - 4, L + 1, 1.7))
    return r


def make_slider():
    L = P['LEDGE']
    s = lprofile(P['LEDGE_RI'], P['LEDGE_RO'], 180 - SHELF_HALF, 180 + SHELF_HALF, L)
    ya, yb = TOWER_Y[0][1] + 0.3, TOWER_Y[1][0] - 0.3
    zlo = L - 16.0                       # 下位置でもベース (z5) より上
    U(s, box(TOWER_X[0], ya, zlo, 2.5, yb, L + 4.5))                          # 棒
    U(s, box(GROOVE_X[0] + TONGUE_CLR, ya - GROOVE_D, zlo, GROOVE_X[1] - TONGUE_CLR, yb + GROOVE_D, L + 4.5))   # 案内の舌
    U(s, box(-7.5, ya, zlo, TOWER_X[0] + 0.01, yb, L + 4.5))                 # ヨークへの腕
    zc = L + SLOT_DZ
    y_lo = S2['Y'] - S2['R']
    y_hi = S2['Y'] - S2['R'] * math.cos(math.radians(180 - TH_UP))
    yo = box(YOKE_X[0], ya + 0.7, zlo, YOKE_X[1], y_hi + PIN_R + 2.5, zc + 6)
    D(yo, box(-12, y_lo - PIN_R - 0.4, zc - PIN_R - 0.3, -6.5, y_hi + PIN_R + 0.4, zc + PIN_R + 0.3))
    U(s, yo)
    return s


def crank_at(th):
    x0, x1 = S2['HORN_X'] - 3.0, S2['HORN_X']
    cy, cz, R = S2['Y'], S2['Z'], S2['R']
    t = math.radians(th)
    py, pz = cy + R * math.cos(t), cz + R * math.sin(t)
    o = adsk.core.OrientedBoundingBox3D.create(Pt((x0 + x1) / 2, (cy + py) / 2, (cz + pz) / 2), V(0, math.cos(t), math.sin(t)),
                                               V(1, 0, 0), R / 10, 0.3, 0.7)
    c = U(cylx(x0, x1, cy, cz, 7.0), cylx(x0, x1, py, pz, 4.0), tbm.createBox(o),
          cylx(PIN_END_X, x0 + 0.01, py, pz, PIN_R))
    # 片腕ホーンの逃げ (+x 面)、中心ねじの頭の逃げ、ホーン止めの小ねじ
    d = HORN['ARM_T'] + 0.1
    w = HORN['ARM_W'] + 2 * HORN['CLEAR']
    L = HORN['ARM_L_SINGLE'] + HORN['CLEAR']
    o2 = adsk.core.OrientedBoundingBox3D.create(Pt(x1 - d / 2 + 0.05, cy + L / 2 * math.cos(t), cz + L / 2 * math.sin(t)),
                                                V(0, math.cos(t), math.sin(t)), V(1, 0, 0), L / 10, (d + 0.1) / 10, w / 10)
    D(c, tbm.createBox(o2), cylx(x1 - d, x1 + 1, cy, cz, HORN['HUB_D'] / 2 + HORN['CLEAR']),
      cylx(x1 - d, x1 + 1, cy + L * math.cos(t), cz + L * math.sin(t), w / 2),
      cylx(x0 - 1, x1 + 1, cy, cz, HORN['CENTER_HEAD'] / 2 + 0.3))
    for rr in HORN['USE_HOLES']:
        D(c, cylx(x0 - 1, x1 + 1, cy + rr * math.cos(t), cz + rr * math.sin(t), HORN['HOLE_PILOT'] / 2))
    # ピン先の M3×8 (座金 1.5 + ねじ込み 6.5) の下穴
    D(c, cylx(PIN_END_X - 1, PIN_END_X + PIN_PILOT_L, py, pz, 1.25))
    return c


def washer_at(th):
    """ピン先の座金: M3×8 でピンの端に留め、ヨークが抜けないようにする"""
    t = math.radians(th)
    py, pz = S2['Y'] + S2['R'] * math.cos(t), S2['Z'] + S2['R'] * math.sin(t)
    w = cylx(PIN_END_X - WASHER_T, PIN_END_X, py, pz, WASHER_R)
    return D(w, cylx(PIN_END_X - WASHER_T - 1, PIN_END_X + 1, py, pz, 1.7))


def make_collar(a, zb):
    x, y = polar(P['PEN_R'], a)
    t = math.radians(a)
    u = (math.cos(t), math.sin(t))                 # 外向き
    c = cyl(x, y, zb, zb + P['COLLAR_H'], P['COLLAR_R'])
    tx, ty = x + u[0] * (P['TAB_R0'] + P['TAB_R1']) / 2, y + u[1] * (P['TAB_R0'] + P['TAB_R1']) / 2
    U(c, obox(tx, ty, zb, zb + P['TAB_T'], a, P['TAB_R1'] - P['TAB_R0'], P['TAB_W']))
    U(c, obox(tx, ty, zb + P['TAB_T'] - 0.01, zb + P['COLLAR_H'], a, P['TAB_R1'] - P['TAB_R0'], 7.0))   # 止めねじのボス
    D(c, hexprism(x, y, zb - 1, zb + P['COLLAR_H'] + 1, P['COLLAR_AF'], a))
    zs = zb + 7.5
    D(c, cyl_pts((x + u[0] * 10.1, y + u[1] * 10.1, zs), (x + u[0] * 5.0, y + u[1] * 5.0, zs), INS_R),
      cyl_pts((x + u[0] * 5.0, y + u[1] * 5.0, zs), (x + u[0] * 3.0, y + u[1] * 3.0, zs), 1.7))
    return c


def make_pen(a):
    x, y = polar(P['PEN_R'], a)
    return hexprism(x, y, P['TIP_UP'], P['TIP_UP'] + P['PEN_LEN'], P['PEN_AF'], a)


# ---------------- 干渉 ----------------
def vol(a, b):
    if not a.boundingBox.intersects(b.boundingBox):
        return 0.0
    c = tbm.copy(a)
    try:
        if not tbm.booleanOperation(c, tbm.copy(b), adsk.fusion.BooleanTypes.IntersectionBooleanType):
            return -1.0
    except Exception:
        return -1.0
    return c.volume * 1000.0 if c.faces.count else 0.0


def check(set_a, set_b, tag, out, thr=0.05):
    for na, a in set_a:
        for nb, b in set_b:
            v = vol(a, b)
            if v > thr or v < 0:
                out.append({'case': tag, 'a': na, 'b': nb, 'mm3': round(v, 3)})


# ---------------- フィレット ----------------
# 凸の角だけ丸める (凹の角を丸めると肉が足されてすき間が減るため)。ねじ・インサート穴の縁は触らない
FILLET_R = {'ピン座金': 0.4, 'ベース': 1.2, 'レール': 1.0, 'ドラム': 1.2, 'サーボ1ホルダ': 1.0, 'スライダ': 0.8,
            'クランク': 0.8, 'カラー': 0.6, 'ガイド': 1.0}
CONCAVE_R = 1.5      # [mm] 付け根の丸め (サーボ1ホルダ)
HOLE_KEEP_R = 0.26   # [cm] この半径以下の円筒面の縁は丸めない (φ5.2 以下の穴)


def _convex(body, e):
    if e.faces.count != 2:
        return False
    ev = e.evaluator
    ok, p0, p1 = ev.getParameterExtents()
    ok, m = ev.getPointAtParameter((p0 + p1) / 2)
    n = []
    for f in e.faces:
        if f.geometry.surfaceType == adsk.core.SurfaceTypes.CylinderSurfaceType:
            if adsk.core.Cylinder.cast(f.geometry).radius <= HOLE_KEEP_R:
                return False
        ok, nn = f.evaluator.getNormalAtPoint(m)
        if not ok:
            return False
        n.append(nn)
    if abs(n[0].dotProduct(n[1])) > 0.9:
        return False
    eps = 0.003
    q = adsk.core.Point3D.create(m.x + eps * (n[0].x - n[1].x), m.y + eps * (n[0].y - n[1].y), m.z + eps * (n[0].z - n[1].z))
    return body.pointContainment(q) == adsk.fusion.PointContainment.PointOutsidePointContainment


def _concave(body, e):
    """凹の辺 (2 面の間が中身側に折れている)。小さい穴の縁は除く"""
    if e.faces.count != 2:
        return False
    ev = e.evaluator
    ok, p0, p1 = ev.getParameterExtents()
    ok, m = ev.getPointAtParameter((p0 + p1) / 2)
    n = []
    for f in e.faces:
        if f.geometry.surfaceType == adsk.core.SurfaceTypes.CylinderSurfaceType:
            if adsk.core.Cylinder.cast(f.geometry).radius <= HOLE_KEEP_R:
                return False
        ok, nn = f.evaluator.getNormalAtPoint(m)
        if not ok:
            return False
        n.append(nn)
    if abs(n[0].dotProduct(n[1])) > 0.9:
        return False
    eps = 0.003
    # 凸と同じ点 (法線の差の向きに少しずらす) が中身なら凹
    q = adsk.core.Point3D.create(m.x + eps * (n[0].x - n[1].x), m.y + eps * (n[0].y - n[1].y), m.z + eps * (n[0].z - n[1].z))
    return body.pointContainment(q) == adsk.fusion.PointContainment.PointInsidePointContainment


def _mid_in(e, boxes):
    ev = e.evaluator
    ok, p0, p1 = ev.getParameterExtents()
    ok, m = ev.getPointAtParameter((p0 + p1) / 2)
    x, y, z = m.x * 10, m.y * 10, m.z * 10
    return any(b[0] <= x <= b[3] and b[1] <= y <= b[4] and b[2] <= z <= b[5] for b in boxes)


def _in_keep(e):
    """案内溝と舌のまわりは丸めない (かかりが減る)"""
    ev = e.evaluator
    ok, p0, p1 = ev.getParameterExtents()
    ok, m = ev.getPointAtParameter((p0 + p1) / 2)
    x, y = m.x * 10, m.y * 10
    return (GROOVE_X[0] - 0.8 <= x <= GROOVE_X[1] + 0.8 and
            TOWER_Y[0][1] - GROOVE_D - 0.8 <= y <= TOWER_Y[1][0] + GROOVE_D + 0.8)


def fillet_body(comp, body, r_mm, log, concave_keep=None):
    """凸の角を丸める。concave_keep (箱のリスト [mm]) を渡すと、代わりに凹の角 (付け根) を丸める。箱の中の辺は除く"""
    if concave_keep is None:
        edges = [e for e in body.edges if e.length > 0.15 and _convex(body, e) and not _in_keep(e)]
    else:
        edges = [e for e in body.edges if e.length > 0.15 and _concave(body, e) and not _in_keep(e)
                 and not _mid_in(e, concave_keep)]
    done, skipped, bad = [0], [0], [0]
    feats = comp.features.filletFeatures

    def attempt(es, r):
        coll = adsk.core.ObjectCollection.create()
        for e in es:
            if e.isValid:
                coll.add(e)
        if coll.count == 0:
            return True
        v0 = sum(b.volume for b in comp.bRepBodies)
        n0 = comp.bRepBodies.count
        try:
            fi = feats.createInput()
            fi.addConstantRadiusEdgeSet(coll, adsk.core.ValueInput.createByReal(r / 10), False)
            ft = feats.add(fi)
        except Exception:
            return False
        # 丸めで形が壊れる (ボディが欠片になる・増える) ことがあるので、体積が大きく変わったら取り消す
        v1 = sum(b.volume for b in comp.bRepBodies)
        if comp.bRepBodies.count != n0 or abs(v1 - v0) > 0.02 * v0:
            ft.deleteMe()
            bad[0] += 1
            return False
        done[0] += coll.count
        return True

    def rec(es, r):
        if attempt(es, r):
            return
        if len(es) == 1:
            if r > 0.35 and attempt(es, r / 2):
                return
            skipped[0] += 1
            return
        h = len(es) // 2
        rec(es[:h], r)
        rec(es[h:], r)

    # 長い辺から (大きい面の角を確実に丸める)
    edges.sort(key=lambda e: -e.length)
    # 一度に全部やると失敗しやすいので 40 本ずつ
    for i in range(0, len(edges), 40):
        rec(edges[i:i + 40], r_mm)
    log.append({'body': body.name, 'kind': 'concave' if concave_keep is not None else 'convex',
                'convex_edges': len(edges), 'filleted': done[0], 'skipped': skipped[0], 'rolled_back': bad[0]})


def insert_wall(body, x, y, z0, z1):
    """z 向きのインサート穴 (中心 x,y、z0〜z1) のまわりの肉厚 [mm]。外まで何 mm 中身が続くか"""
    best = 9.9
    for k in range(24):
        t = 2 * math.pi * k / 24
        for z in (z0 + 0.5, (z0 + z1) / 2, z1 - 0.5):
            w = 0.0
            while w < 4.0:
                r = INS_R + w + 0.1
                q = Pt(x + r * math.cos(t), y + r * math.sin(t), z)
                if body.pointContainment(q) != adsk.fusion.PointContainment.PointInsidePointContainment:
                    break
                w += 0.1
            best = min(best, w)
    return round(best, 2)


def bbox_mm(b):
    bb = b.boundingBox
    return [round(v * 10, 1) for v in (bb.minPoint.x, bb.minPoint.y, bb.minPoint.z, bb.maxPoint.x, bb.maxPoint.y, bb.maxPoint.z)]


def run(context):
    res = {'params': P, 'TH_UP': TH_UP, 'S2_Z': S2['Z'], 'S1_ZB': S1_ZB}
    try:
        if not app.activeDocument.name.startswith('ロボット組立'):
            for d in app.documents:
                if d.name.startswith('ロボット組立'):
                    d.activate()
                    adsk.doEvents()
                    break
        if not app.activeDocument.name.startswith('ロボット組立'):
            raise RuntimeError('ロボット組立 を前に出してから実行する (今: %s)' % app.activeDocument.name)
        design = adsk.fusion.Design.cast(app.activeProduct)
        root = design.rootComponent
        for o in list(root.occurrences):
            if o.component.name == 'ペン切替':
                o.deleteMe()

        robot = []
        for o in root.allOccurrences:
            for bd in o.bRepBodies:
                robot.append((o.name, tbm.copy(bd)))
        for bd in root.bRepBodies:
            robot.append(('ルート/' + bd.name, tbm.copy(bd)))

        L = P['LEDGE']
        guide, base, drum = make_guide(), make_base(), make_drum()
        wire = make_wire_space()
        rail, holder, slider = make_rail(), make_holder(), make_slider()
        crank = crank_at(TH_UP)
        washer = washer_at(TH_UP)
        servo1 = sg90_down(P['CX'], P['CY'], S1_ZB)
        servo2 = sg90_mx(S2['BOT_X'], S2['Y'], S2['Z'])
        collars = [make_collar(a, L) for a in P['PEN_ANG']]
        pens = [make_pen(a) for a in P['PEN_ANG']]

        printed = [('ガイド', guide), ('ベース', base), ('ドラム', drum), ('レール', rail),
                   ('サーボ1ホルダ', holder), ('スライダ', slider), ('クランク', crank), ('ピン座金', washer)] + \
                  [('カラー%d' % i, c) for i, c in enumerate(collars)]
        refs = [('サーボ1', servo1), ('サーボ2', servo2)] + [('ペン%d' % i, p) for i, p in enumerate(pens)]
        hits = []
        check(printed + refs, [('配線の通り道', wire)], 'wire', hits)
        res['volumes_mm3'] = {n: round(b.volume * 1000, 1) for n, b in printed}
        allnew = printed + refs
        res['bbox'] = {n: bbox_mm(b) for n, b in allnew}
        xmax_low = max(b.boundingBox.maxPoint.x * 10 for n, b in printed + [('サーボ1', servo1), ('サーボ2', servo2)])
        res['x_max'] = round(xmax_low, 2)

        for i in range(len(allnew)):
            check([allnew[i]], allnew[i + 1:], 'static', hits)
        check(allnew, robot, 'static-robot', hits)
        fixed = [('ベース', base), ('レール', rail), ('サーボ1ホルダ', holder), ('スライダ', slider),
                 ('クランク', crank), ('ピン座金', washer), ('サーボ1', servo1), ('サーボ2', servo2), ('配線の通り道', wire)]
        for k in range(-9, 10):
            rot = k * 7.5
            if rot == 0:
                continue
            mov = [('ドラム', moved(drum, rot=rot))] + [('カラー%d' % i, moved(c, rot=rot)) for i, c in enumerate(collars)] + \
                  [('ペン%d' % i, moved(p, rot=rot)) for i, p in enumerate(pens)]
            check(mov, fixed + robot, 'rot%+.1f' % rot, hits)
        drop = P['PEN_DROP']
        for i, a in enumerate(P['PEN_ANG']):
            rot = 180.0 - a
            others = [('ペン%d' % j, moved(p, rot=rot)) for j, p in enumerate(pens) if j != i] + \
                     [('カラー%d' % j, moved(c, rot=rot)) for j, c in enumerate(collars) if j != i]
            pen_dn = moved(pens[i], dz=-drop, rot=rot)
            col_dn = moved(collars[i], dz=-drop, rot=rot)
            sl_dn = moved(slider, dz=-P['STROKE'])
            stat = [('ベース', base), ('ガイド', guide), ('ドラム', moved(drum, rot=rot)), ('レール', rail),
                    ('サーボ1ホルダ', holder), ('サーボ1', servo1), ('サーボ2', servo2)] + others
            check([('ペン%d下' % i, pen_dn), ('カラー%d下' % i, col_dn), ('スライダ下', sl_dn)], stat + robot, 'down%d' % i, hits)
            check([('ペン%d下' % i, pen_dn)], [('カラー%d下' % i, col_dn)], 'down%d-self' % i, hits)
        for k in range(0, 11):
            th = TH_UP + (360 - 2 * TH_UP) * k / 10.0
            dz = (S2['Z'] + S2['R'] * math.sin(math.radians(th))) - PIN_UP_Z
            cr, sl, wa = crank_at(th), moved(slider, dz=dz), washer_at(th)
            stat = [('ベース', base), ('レール', rail), ('サーボ2', servo2), ('ドラム', drum), ('サーボ1ホルダ', holder)] + \
                   [('カラー%d' % i, c) for i, c in enumerate(collars)] + [('ペン%d' % i, p) for i, p in enumerate(pens)]
            check([('クランク', cr), ('スライダ', sl), ('ピン座金', wa)], stat + robot, 'crank%d' % k, hits)
            check([('クランク', cr), ('ピン座金', wa)], [('スライダ', sl)], 'crank-slider%d' % k, hits)
        res['hits'] = hits
        walls = {}
        top = P['LEDGE'] - 3.0
        for x, y in EAR_SCREWS:
            walls['ベース 案内柱 (%g,%g)' % (x, y)] = insert_wall(base, x, y, top - INS_DEPTH, top)
        for a in RAIL_POSTS:
            x, y = polar(31.5, a)
            walls['ベース 支柱 %d°' % a] = insert_wall(base, x, y, top - INS_DEPTH, top)
        for x, y in HOLDER_SCREWS:
            walls['ホルダ (%g,%g)' % (x, y)] = insert_wall(holder, x, y, top - INS_DEPTH, top)
        for x, y in ((5, 60), (25, 60)):
            walls['ガイド (%g,%g)' % (x, y)] = insert_wall(guide, x, y, -5.0, 0.0)
        res['insert_wall_mm'] = walls

        top = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        top.component.name = 'ペン切替'
        made = {}
        for name, body in allnew:
            occ = top.component.occurrences.addNewComponent(adsk.core.Matrix3D.create())
            comp = occ.component
            comp.name = name
            bf = comp.features.baseFeatures.add()
            bf.startEdit()
            comp.bRepBodies.add(body, bf)
            bf.finishEdit()
            comp.bRepBodies.item(0).name = name
            made[name] = occ
        flog = []
        # サーボ1ホルダの付け根 (凹の角) を先に丸める (凸を丸めた後だと失敗しやすい)。サーボの入る所 (箱) は除く
        cx, cy, zb = P['CX'], P['CY'], S1_ZB
        keep = [(cx - 10.7 - 0.3, cy - 6.1 - 0.3, zb - 29.5 - 0.3, cx + 21.5 + 0.3, cy + 6.1 + 0.3, zb + 0.3)]
        hcomp = made['サーボ1ホルダ'].component
        for _ in range(2):
            fillet_body(hcomp, hcomp.bRepBodies.item(0), CONCAVE_R, flog, concave_keep=keep)
            flog[-1]['vol_cm3'] = round(hcomp.bRepBodies.item(0).volume, 3)
            if flog[-1]['filleted'] == 0:
                break
        for name, _ in printed:
            key = 'カラー' if name.startswith('カラー') else name
            comp = made[name].component
            for _ in range(3):      # 前の回で消えた辺が新しい辺として残るので数回まわす
                fillet_body(comp, comp.bRepBodies.item(0), FILLET_R[key], flog)
                flog[-1]['vol_cm3'] = round(comp.bRepBodies.item(0).volume, 3)
                if flog[-1]['filleted'] == 0:
                    break
        res['fillet'] = flog
        # 付け根の丸めで肉が増えたので、丸めた後のホルダで干渉を見直す
        h2 = tbm.copy(hcomp.bRepBodies.item(0))
        post = []
        check([('サーボ1ホルダ(丸め後)', h2)], [('サーボ1', servo1), ('レール', rail), ('ドラム', drum), ('配線の通り道', wire)] + robot, 'holder-fillet', post)
        for k in range(-9, 10):
            rot = k * 7.5
            mov = [('ドラム', moved(drum, rot=rot))] + [('カラー%d' % i, moved(c, rot=rot)) for i, c in enumerate(collars)] + \
                  [('ペン%d' % i, moved(p, rot=rot)) for i, p in enumerate(pens)]
            check([('サーボ1ホルダ(丸め後)', h2)], mov, 'holder-fillet-rot%+.1f' % rot, post)
        res['hits_after_fillet'] = post
        os.makedirs(STL_DIR, exist_ok=True)
        for f in os.listdir(STL_DIR):
            if f.endswith('_asm.stl'):
                os.remove(os.path.join(STL_DIR, f))
        em = design.exportManager
        exported = []
        for name, _ in printed:
            if name.startswith('カラー') and name != 'カラー0':
                continue
            fn = os.path.join(STL_DIR, ('カラー' if name == 'カラー0' else name) + '_asm.stl')
            opt = em.createSTLExportOptions(made[name].bRepBodies.item(0), fn)
            opt.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
            em.execute(opt)
            exported.append(os.path.basename(fn))
        res['stl'] = exported
    except Exception:
        res['error'] = traceback.format_exc()
    with open(REPORT, 'w', encoding='utf-8') as f:
        json.dump(res, f, ensure_ascii=False, indent=1)
