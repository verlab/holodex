"""Peças do upgrade do Holodex, já nas coordenadas do robô (mm, mesmo referencial do Fusion).
Gera STEPs por subsistema + um JSON de parâmetros para a documentação."""
import math, os, sys, json
import cadquery as cq
sys.path.insert(0, os.path.dirname(__file__))
import models as M
from models import box, text, C, COL, usb_c, header_pins

OUT = sys.argv[1] if len(sys.argv) > 1 else "."
os.makedirs(OUT, exist_ok=True)

# ----------------------------------------------------------------- referências lidas do Fusion
FRAME = dict(x0=-27.2, x1=462.9, y0=-46.7, y1=243.4, z0=-33.7, z1=76.3)
YC = 98.305                         # plano de simetria
AXLE_Z = 15.32
AXLES = {"FR": (409.83, -1), "RR": (25.83, -1), "FL": (409.82, +1), "RL": (25.82, +1)}  # lado: -1 direita (y-), +1 esquerda
MOTOR_FACE_R = -52.6                 # face do NEMA 23 (lado direito); esquerdo espelhado
SHAFT_D = 6.35
TB6600 = [(-6.7, 153.6, 90.3, 223.3), (346.3, 153.6, 443.3, 223.3), (-7.2, -26.8, 89.8, 42.9), (345.8, -26.8, 442.8, 42.9)]
ACM_T = 3.0
TOP_Z0 = 78.3                        # chapa superior sobre arruelas de 2 mm (TB6600 vai até 77,7)
TOP_Z1 = TOP_Z0 + ACM_T
BOT_Z1 = FRAME["z0"]                 # chapa inferior por baixo do perfil
BOT_Z0 = BOT_Z1 - ACM_T

# coupler
CPL_GAP = 2.0
CPL_D, CPL_L, CPL_BORE_DEPTH = 22.0, 24.0, 18.0
STUB_D, STUB_L = 6.0, 60.0
# roda 125
WHEEL_HUB_TO_CENTER = 27 * math.sin(math.radians(45)) + 6.0 + 12.0   # face interna do cubo -> plano médio dos roletes
WHEEL_R = 62.5

# bateria Tattu 22000 6S (envelope)
BAT = (91.0, 206.0, 66.0)            # x, y, z (comprida ao longo de Y)
BAT_C = (222.8, YC)
BAT_Z0 = -13.7                        # apoiada na travessa central inferior (LinkA:6)



# sensores
ORB_C = (432.0, YC)
LIDAR_C = (222.8, YC)
LIDAR_ROT = 90.0          # conector M12 (+Y local) virado para a traseira (-X); frente do sensor para +X
RISER_H = 60.0
# para-choque: o traseiro vem do Fusion (x -55,2..-27,2); o frontal é a MESMA peça girada 180° em torno do
# eixo vertical do robô e afastada 3 mm (chapa ACM frontal) -> x 465,9..493,9
BUMPER_FRONT_DX = ACM_T
LIVOX_CABLE_X = LIDAR_C[0] - 65.0      # furo Ø30 do cabo do Mid-360, atrás da flange da torre
# IMU BNO086: suporte impresso no canal-T da face traseira da travessa central superior (x 213–233, z 56,3–76,3)
IMU_C = (201.0, YC)                  # centro do chip, a 17 mm do centro do robô, sobre o eixo de yaw (y = 0)
IMU_SHELF_Z = 57.5                   # bandeja 2,5 mm; topo da bateria em 52,3

params = {}


def save(name, parts):
    a = cq.Assembly(name=name)
    for n, s, c in parts:
        a.add(s, name=n, color=COL[c] if isinstance(c, str) else c)
    a.save(os.path.join(OUT, name + ".step"))
    a.save(os.path.join(OUT, name + ".glb"), tolerance=0.05, angularTolerance=0.2)
    bb = a.toCompound().BoundingBox()
    print(name, len(parts), "bbox x %.1f..%.1f y %.1f..%.1f z %.1f..%.1f" % (bb.xmin, bb.xmax, bb.ymin, bb.ymax, bb.zmin, bb.zmax), flush=True)
    return parts


def place(shape, side, x, y, z):
    """peça modelada com eixo +Z para fora do robô -> lado direito (eixo -Y) ou esquerdo (+Y)."""
    ang = 90 if side < 0 else -90
    return shape.rotate((0, 0, 0), (1, 0, 0), ang).translate((x, y, z))


# ================================================================ COUPLER 6,35 -> 6 mm
def coupler():
    P = []
    body = cq.Workplane("XY").circle(CPL_D / 2).extrude(CPL_L).edges().chamfer(0.8)
    body = body.cut(cq.Workplane("XY").circle(SHAFT_D / 2 + 0.02).extrude(CPL_BORE_DEPTH))
    for a in (0, 90):  # 2 parafusos M4 de fixação a 90°
        hole = cq.Workplane("XZ").circle(1.65).extrude(-CPL_D).translate((0, 0, 8.0)).rotate((0, 0, 0), (0, 0, 1), a)
        body = body.cut(hole)
    P.append(("coupler_body", body, "alu"))
    stub = cq.Workplane("XY").circle(STUB_D / 2).extrude(STUB_L).translate((0, 0, CPL_L))
    stub = stub.cut(box(STUB_D / 2 - 0.5, -4, CPL_L + 4.0, 2, 8, STUB_L - 8))   # rebaixo p/ parafuso de topo
    stub = stub.edges(">Z").chamfer(0.5)
    P.append(("coupler_stub", stub, "steel"))
    for a in (0, 90):
        s = cq.Workplane("XZ").circle(2.0).extrude(-4.0).translate((0, -CPL_D / 2 + 3.4, 8.0)).rotate((0, 0, 0), (0, 0, 1), a)
        P.append((f"setscrew_M4_{a}", s, "black"))
    return P


def wheels_and_couplers():
    P = []
    cp = coupler()
    hands = {"FR": 1, "RL": 1, "FL": -1, "RR": -1}   # matches firmware IK: FL = vx - vy - K wz (verified in MuJoCo)
    w = {h: M.mecanum_wheel_125(hand=h) for h in (-1, 1)}
    for nm, (x, side) in AXLES.items():
        face = MOTOR_FACE_R if side < 0 else 2 * YC - MOTOR_FACE_R
        y_cpl = face + side * CPL_GAP
        for pn, s, c in cp:
            P.append((f"{nm}_{pn}", place(s, side, x, y_cpl, AXLE_Z), c))
        y_hub = y_cpl + side * (CPL_L + 1.0)
        y_c = y_hub + side * WHEEL_HUB_TO_CENTER
        for pn, s, c in w[hands[nm]]:
            P.append((f"{nm}_wheel_{pn}", place(s, side, x, y_c, AXLE_Z), c))
        params[f"wheel_{nm}"] = dict(x=x, y_center=round(y_c, 1), hand="L" if hands[nm] > 0 else "R")
    params["ground_z"] = AXLE_Z - WHEEL_R
    return P


# ================================================================ BATERIA + BERÇO
def battery():
    P = []
    bx, by, bz = BAT
    cx, cy = BAT_C
    b = box(cx - bx / 2, cy - by / 2, BAT_Z0, bx, by, bz).edges("|Y").fillet(6.0)
    P.append(("bateria_tattu_22000_6S", b, C(0.08, 0.09, 0.11)))
    label = box(cx - bx / 2 - 0.2, cy - 70, BAT_Z0 + 8, 0.2, 140, bz - 16)
    P.append(("bateria_rotulo", label, C(0.85, 0.12, 0.10)))
    P.append(("bateria_txt", text("TATTU 22000mAh 6S", 9, cx, cy, BAT_Z0 + bz, angle=90, h=0.3), "text"))
    # cabos de potência e balanceamento saindo pela frente (+Y)
    for k, (dx, col) in enumerate(((-8, C(0.7, 0.05, 0.05)), (8, "black"))):
        cab = cq.Workplane("XZ").circle(3.2).extrude(-12).translate((cx + dx, cy + by / 2, BAT_Z0 + bz - 12))
        P.append((f"cabo_{k}", cab, col))
    xt = box(cx - 30, cy + by / 2 + 6, BAT_Z0 + bz - 20, 30, 15.5, 16)
    P.append(("XT90", xt, C(0.95, 0.80, 0.10)))
    bal = box(cx + 20, cy + by / 2, BAT_Z0 + bz - 8, 16, 14, 5)
    P.append(("balanceamento_JST-XH", bal, "white"))
    # berço impresso (apoia na chapa inferior, encaixa na travessa central)
    m = 5.0
    cr = box(cx - bx / 2 - m, cy - by / 2 - m, BOT_Z1, bx + 2 * m, by + 2 * m, (BAT_Z0 - BOT_Z1) + 15)
    cr = cr.cut(box(cx - bx / 2 - 0.5, cy - by / 2 - 0.5, BAT_Z0, bx + 1, by + 1, 40))
    cr = cr.cut(box(212.3, cy - by / 2 - m - 1, BOT_Z1 - 1, 21.0, by + 2 * m + 2, 21.0))       # rasgo da travessa
    for yy in (cy - 60, cy + 40):                                                                # rasgos p/ cinta velcro 25 mm
        cr = cr.cut(box(cx - bx / 2 - m - 1, yy, BOT_Z1 + 4, bx + 2 * m + 2, 26, 4))
    cr = cr.cut(box(cx - bx / 2 - m - 1, cy + by / 2 - 1, BAT_Z0, bx + 2 * m + 2, m + 2, 20))     # saída dos cabos
    P.append(("berco_bateria_PETG", cr, C(0.95, 0.45, 0.10)))
    for yy in (cy - 47, cy + 53):
        strap = (cq.Workplane("XY").rect(bx + 2 * m + 3, 25).extrude(1.5).translate((cx, yy, BAT_Z0 + bz))
                 .union(box(cx - bx / 2 - m - 1.5, yy - 12.5, BOT_Z1 + 4, 1.5, 25, BAT_Z0 + bz - BOT_Z1 - 4))
                 .union(box(cx + bx / 2 + m, yy - 12.5, BOT_Z1 + 4, 1.5, 25, BAT_Z0 + bz - BOT_Z1 - 4)))
        P.append((f"cinta_velcro_{int(yy)}", strap, C(0.1, 0.1, 0.1)))
    params["battery"] = dict(x0=cx - bx / 2, x1=cx + bx / 2, y0=cy - by / 2, y1=cy + by / 2, z0=BAT_Z0, z1=BAT_Z0 + bz)
    return P



def fan50(cx, cy, z):
    """Ventoinha 50 x 50 x 10 mm (5V/12V) com grade, insuflando para dentro do case."""
    P = []
    fr = cq.Workplane("XY").rect(50, 50).extrude(10).edges("|Z").fillet(3.5)
    fr = fr.cut(cq.Workplane("XY").circle(24).extrude(10))
    fr = fr.cut(cq.Workplane("XY").rect(40, 40, forConstruction=True).vertices().circle(2.15).extrude(10))
    fr = fr.cut(cq.Workplane("XY").rect(52, 44).extrude(7).translate((0, 0, 1.5)).cut(cq.Workplane("XY").circle(25.5).extrude(10)))
    sp = None
    for a in (45, 135, 225, 315):
        b = cq.Workplane("XY").rect(16, 2.2).extrude(2.0).translate((8 + 12.5, 0, 0)).rotate((0, 0, 0), (0, 0, 1), a)
        sp = b if sp is None else sp.union(b)
    fr = fr.union(sp).union(cq.Workplane("XY").circle(13).extrude(2.0))
    P.append(("fan50_moldura", fr.translate((cx, cy, z)), C(0.07, 0.07, 0.08)))
    hub = cq.Workplane("XY").circle(12.5).extrude(8.0).edges(">Z").fillet(1.0).translate((0, 0, 1.5))
    blades = None
    for k in range(7):
        bl = (cq.Workplane("XY").rect(11.0, 1.4).extrude(6.0).translate((18.0, 0, 2.5))
              .rotate((18.0, 0, 0), (19.0, 0, 0), 28).rotate((0, 0, 0), (0, 0, 1), k * 360 / 7))
        blades = bl if blades is None else blades.union(bl)
    P.append(("fan50_rotor", hub.union(blades).translate((cx, cy, z)), C(0.10, 0.10, 0.11)))
    P.append(("fan50_etiqueta", cq.Workplane("XY").circle(11).extrude(0.1).translate((cx, cy, z + 9.5)), C(0.85, 0.85, 0.85)))
    g = cq.Workplane("XY").rect(50, 50).extrude(1.2).edges("|Z").fillet(3.5)
    g = g.cut(cq.Workplane("XY").circle(23.5).extrude(1.2))
    for r in (8, 14, 20):
        g = g.union(cq.Workplane("XY").circle(r + 0.6).circle(r - 0.6).extrude(1.2))
    g = g.union(cq.Workplane("XY").rect(48, 1.2).extrude(1.2)).union(cq.Workplane("XY").rect(1.2, 48).extrude(1.2))
    g = g.cut(cq.Workplane("XY").rect(40, 40, forConstruction=True).vertices().circle(2.15).extrude(1.2))
    P.append(("fan50_grade", g.translate((cx, cy, z + 10)), "steel"))
    scr = cq.Workplane("XY").rect(40, 40, forConstruction=True).vertices().circle(2.8).extrude(1.6)
    P.append(("fan50_parafusos_M3", scr.translate((cx, cy, z + 11.2)), "steel"))
    cab = cq.Workplane("XY").polyline([(25, -10), (32, -10), (32, -24)]).offset2D(0.9).extrude(1.8)
    P.append(("fan50_cabo", cab.translate((cx, cy, z + 4)), C(0.7, 0.1, 0.1)))
    return P



# ================================================================ JETSON ORIN NANO DEV KIT (100 x 79 x 21)
def jetson_orin_nano():
    """Dev kit: carrier 100 x 79, módulo SO-DIMM com dissipador e ventoinha; I/O na borda y=0 (local)."""
    P = []
    T = 1.6
    feet = 3.0
    pcb = box(0, 0, feet, 100, 79, T).edges("|Z").fillet(2)
    holes = [(50 + dx, 39.5 + dy) for dx in (-43, 43) for dy in (-29, 29)]      # padrão 86 x 58 (conferir)
    pcb = pcb.cut(cq.Workplane("XY").pushPoints(holes).circle(1.4).extrude(T).translate((0, 0, feet)))
    P.append(("jetson_carrier", pcb, C(0.10, 0.12, 0.10)))
    for (x, y) in holes:
        P.append((f"jetson_pe_{int(x)}_{int(y)}", cq.Workplane("XY").circle(2.5).extrude(feet).translate((x, y, 0)), "black"))
    z = feet + T
    # I/O na borda y=0
    P.append(("jetson_DC_jack", box(4, -1.5, z, 9, 13, 11), "black"))
    P.append(("jetson_DP", box(15, -1.5, z, 17, 9, 7), "steel"))
    for k, x0 in enumerate((34.0, 50.0)):
        sh = box(x0, -2.0, z, 14.5, 17.5, 15.6)
        for j in range(2):
            sh = sh.cut(box(x0 + 1.0, -2.1, z + 1.5 + j * 7.8, 12.5, 15, 5.0))
            P.append((f"jetson_usb_tongue_{k}_{j}", box(x0 + 2.2, -1.0, z + 3.5 + j * 7.8, 10.1, 14, 1.4), "usb3"))
        P.append((f"jetson_usbA_{k}", sh, "steel"))
    rj = box(67, -2.0, z, 16, 21, 13.5).cut(box(69.5, -2.1, z + 1, 11, 8, 9))
    P.append(("jetson_RJ45", rj, "steel"))
    usb_c(P, "jetson_usbc", 86, -1.0, z, along="Y")
    # módulo + dissipador + ventoinha
    P.append(("jetson_modulo", box(15, 20, z + 3.5, 69.6, 45, 1.2), C(0.05, 0.25, 0.08)))
    hs = box(17, 21, z + 4.7, 66, 43, 3.0)
    for i in range(16):
        hs = hs.union(box(18 + i * 4.1, 21, z + 7.7, 1.4, 43, 8.0))
    P.append(("jetson_dissipador", hs, C(0.10, 0.10, 0.11)))
    fan = cq.Workplane("XY").rect(40, 40).extrude(6).edges("|Z").fillet(3).cut(cq.Workplane("XY").circle(18.5).extrude(6))
    fan = fan.union(cq.Workplane("XY").circle(9).extrude(5.5))
    for k in range(7):
        fan = fan.union(cq.Workplane("XY").rect(9, 1.2).extrude(4.5).translate((13.5, 0, 0.5)).rotate((0, 0, 0), (0, 0, 1), k * 360 / 7))
    P.append(("jetson_ventoinha", fan.translate((50, 42.5, z + 15.7)), C(0.04, 0.04, 0.05)))
    header_pins(P, "jetson_gpio40", 20, 73.5, z, 20, 2)
    P.append(("jetson_txt", text("JETSON ORIN NANO", 3.2, 50, 13, z, h=0.03), "text"))
    return P


# ================================================================ CASE DA ELETRÔNICA EM 2 MÓDULOS (cabem na Creality K1C)
MOD_A = dict(x0=68.0, x1=170.0, y0=-24.0, y1=101.0)      # placa Holodex
MOD_B = dict(x0=61.0, x1=170.0, y0=125.0, y1=222.0)      # Orange Pi OU Jetson Orin Nano (bandeja trocável)
MOD_H, WALL, FLOOR = 56.0, 3.0, 3.0
TRAY_BOSS = [(70.0, 134.0), (161.0, 134.0), (70.0, 213.0), (161.0, 213.0)]
FAN_C = (115.5, 172.0)
CASE_FIX = [(MOD_A["x0"] + 8, MOD_A["y0"] + 8), (MOD_A["x1"] - 8, MOD_A["y0"] + 8), (MOD_A["x0"] + 8, MOD_A["y1"] - 8), (MOD_A["x1"] - 8, MOD_A["y1"] - 8),
            (MOD_B["x0"] + 20, MOD_B["y0"] + 8), (MOD_B["x1"] - 20, MOD_B["y0"] + 8), (MOD_B["x0"] + 20, MOD_B["y1"] - 7), (MOD_B["x1"] - 20, MOD_B["y1"] - 7)]
CASE = dict(x0=MOD_B["x0"], x1=MOD_A["x1"], y0=MOD_A["y0"], y1=MOD_B["y1"], h=MOD_H, wall=WALL, floor=FLOOR, z0=BOT_Z1)


def _shell(m, fix):
    z0 = BOT_Z1
    L, W = m["x1"] - m["x0"], m["y1"] - m["y0"]
    sh = box(m["x0"], m["y0"], z0, L, W, MOD_H).edges("|Z").fillet(4.0)
    sh = sh.cut(box(m["x0"] + WALL, m["y0"] + WALL, z0 + FLOOR, L - 2 * WALL, W - 2 * WALL, MOD_H).edges("|Z").fillet(2.0))
    for (x, y) in fix:
        sh = sh.cut(cq.Workplane("XY").circle(1.7).extrude(FLOOR).translate((x, y, z0)))
        sh = sh.cut(cq.Workplane("XY").circle(3.2).workplane(offset=1.6).circle(1.7).loft().translate((x, y, z0 + FLOOR - 1.6)))
    return sh


def _lid(m, fan=None, slots=True):
    z0 = BOT_Z1
    L, W = m["x1"] - m["x0"], m["y1"] - m["y0"]
    lid = box(m["x0"], m["y0"], z0 + MOD_H, L, W, 2.5).edges("|Z").fillet(4.0)
    lip = box(m["x0"] + WALL + 0.3, m["y0"] + WALL + 0.3, z0 + MOD_H - 3, L - 2 * WALL - 0.6, W - 2 * WALL - 0.6, 3)
    lip = lip.cut(box(m["x0"] + WALL + 2, m["y0"] + WALL + 2, z0 + MOD_H - 3.1, L - 2 * WALL - 4, W - 2 * WALL - 4, 3.2))
    lid = lid.union(lip)
    n = int((W - 28) // 15.5)
    for i in range(n):
        ys = m["y0"] + 14 + i * 15.5
        if fan and fan[1] - 34 < ys < fan[1] + 30:
            continue
        lid = lid.cut(box(m["x0"] + 12, ys, z0 + MOD_H - 1, L - 24, 5, 5).edges("|Z").fillet(2.4))
    if fan:
        lid = lid.cut(cq.Workplane("XY").circle(23.5).extrude(6).translate((fan[0], fan[1], z0 + MOD_H - 1)))
        lid = lid.cut(cq.Workplane("XY").rect(40, 40, forConstruction=True).vertices().circle(1.7).extrude(6).translate((fan[0], fan[1], z0 + MOD_H - 1)))
    return lid


def electronics_bay(compute="opi"):
    P = []
    z0 = BOT_Z1
    a, b = MOD_A, MOD_B
    # ---------------- módulo A: Holodex
    shA = _shell(a, CASE_FIX[:4])
    hx0, hy0 = 88.0, -16.0
    so = 6.0
    hol_h = [(56.642, 50.165), (56.642, 105.791), (165.608, 50.165), (165.608, 105.791)]
    hol_h = [(hx0 + (M.HW - (y - M.HY0)), hy0 + (x - M.HX0)) for (x, y) in hol_h]
    for (x, y) in hol_h:
        shA = shA.union(cq.Workplane("XY").circle(3.0).circle(1.1).extrude(so).translate((x, y, z0 + FLOOR)))
    for (y0_, y1_) in ((-8, 40), (48, 95)):          # janelas de chicote nos dois lados (conectores JST nas bordas longas)
        shA = shA.cut(box(a["x0"] - 1, y0_, z0 + FLOOR + 14, WALL + 2, y1_ - y0_, 26).edges("|X").fillet(3))
        shA = shA.cut(box(a["x1"] - WALL - 1, y0_, z0 + FLOOR + 14, WALL + 2, y1_ - y0_, 26).edges("|X").fillet(3))
    shA = shA.cut(box(a["x0"] + 20, a["y1"] - WALL - 1, z0 + FLOOR + 10, 62, WALL + 2, 30).edges("|Y").fillet(3))   # passagem p/ módulo B
    for i in range(7):
        shA = shA.cut(box(a["x0"] + 14 + i * 11, 0, z0 - 1, 4, 80, FLOOR + 2))
    P.append(("caseA_holodex_PETG", shA, C(0.20, 0.22, 0.25)))
    P.append(("caseA_tampa_PETG", _lid(a), C(0.30, 0.32, 0.36, 0.55)))
    for pn, s, col in M.holodex_carrier():
        P.append(("holodex_" + pn, s.rotate((0, 0, 0), (0, 0, 1), 90).translate((hx0 + M.HW, hy0, z0 + FLOOR + so)), col))
    # ---------------- módulo B: computador (bandeja trocável)
    shB = _shell(b, CASE_FIX[4:])
    for (x, y) in TRAY_BOSS:
        shB = shB.union(cq.Workplane("XY").circle(4.0).circle(1.6).extrude(4.0).translate((x, y, z0 + FLOOR)))   # inserto M3
    # janela de portas na parede -Y (portas da Orange Pi e do Jetson viradas para cá), laterais e ventilação
    shB = shB.cut(box(b["x0"] + 8, b["y0"] - 1, z0 + FLOOR + 4, b["x1"] - b["x0"] - 16, WALL + 2, 40).edges("|Y").fillet(3))
    shB = shB.cut(box(b["x0"] - 1, b["y0"] + 20, z0 + FLOOR + 14, WALL + 2, 55, 26).edges("|X").fillet(3))
    for i in range(8):
        shB = shB.cut(box(b["x0"] + 14 + i * 11, b["y0"] + 22, z0 - 1, 4, 60, FLOOR + 2))
    P.append(("caseB_computador_PETG", shB, C(0.20, 0.22, 0.25)))
    P.append(("caseB_tampa_PETG", _lid(b, fan=FAN_C), C(0.30, 0.32, 0.36, 0.55)))
    for pn, s_, col in fan50(FAN_C[0], FAN_C[1], z0 + MOD_H + 2.5):
        P.append((pn, s_, col))
    tz = z0 + FLOOR + 4.0
    P.extend(tray(compute, tz))
    params["case"] = dict(modA=dict(a, h=MOD_H + 2.5), modB=dict(b, h=MOD_H + 2.5), compute=compute,
                          dims_A=(b["x1"] - b["x0"], a["y1"] - a["y0"]), z0=z0)
    return P


def tray(compute, tz, with_board=True):
    """Bandeja trocável (PETG 3 mm) presa em 4 insertos M3; furação própria para Orange Pi ou Jetson."""
    P = []
    t = box(66.0, 129.0, tz, 99.0, 89.0, 3.0).edges("|Z").fillet(3)
    t = t.cut(cq.Workplane("XY").pushPoints(TRAY_BOSS).circle(1.7).extrude(3).translate((0, 0, tz)))
    t = t.cut(box(95, 150, tz - 1, 40, 45, 5).edges("|Z").fillet(4))      # alívio/ventilação
    sz = tz + 3.0
    so = 5.0
    if compute == "opi":
        X0, Y0 = 143.5, 129.5
        hol = [(X0 - y, Y0 + x) for (x, y) in ((27.5, 3.5), (85.5, 3.5), (27.5, 52.5), (85.5, 52.5))]
        r = 1.3
    else:
        jx, jy = 65.5, 131.0
        hol = [(jx + x, jy + y) for (x, y) in [(50 + dx, 39.5 + dy) for dx in (-43, 43) for dy in (-29, 29)]]
        r = 1.3
    for (x, y) in hol:
        t = t.union(cq.Workplane("XY").circle(3.0).circle(r).extrude(so).translate((x, y, sz)))
    name = "bandeja_OrangePi_PETG" if compute == "opi" else "bandeja_JetsonOrinNano_PETG"
    P.append((name, t, C(0.95, 0.45, 0.10)))
    if with_board:
        bz = sz + so
        if compute == "opi":
            for pn, s, col in M.orange_pi_4_pro():
                P.append(("opi_" + pn, s.rotate((0, 0, 0), (0, 0, 1), 90).translate((X0, Y0, bz)), col))
        else:
            for pn, s, col in jetson_orin_nano():
                P.append((pn, s.translate((jx, jy, bz - 3.0)), col))
    return P


# ================================================================ FRENTE + BOTÃO ON/OFF
def front_and_button():
    P = []
    f = FRAME
    y0, y1 = f["y0"] - SIDE_SP - ACM_T, f["y1"] + SIDE_SP + ACM_T
    z0, z1 = BOT_Z0, TOP_Z1
    x0 = f["x1"]
    p = box(x0, y0, z0, ACM_T, y1 - y0, z1 - z0).edges("|X").fillet(6.0)
    fix = [(y, z) for y in (f["y0"] + 10, 55.0, YC, 141.6, f["y1"] - 10) for z in (-23.7, 66.3)]   # longe dos fechos (y 20 e 176)
    for (y, z) in fix:
        p = p.cut(cq.Workplane("YZ").circle(2.75).extrude(ACM_T + 2).translate((x0 - 1, y, z)))
    for (a, b) in SLOT_FRT:
        p = p.cut(box(x0 - 1, a, SLOT_Z[0], ACM_T + 2, b - a, SLOT_Z[1] - SLOT_Z[0]).edges("|X").fillet(3.9))
    for yl in (LATCH_Y if LID_HINGED else ()):      # 2 x M3 por fecho rápido (só na versão basculante)
        for dy in (-8.0, 8.0):
            p = p.cut(cq.Workplane("YZ").circle(1.7).extrude(ACM_T + 2).translate((x0 - 1, yl + dy, 67.0)))
    P.append(("ACM_frontal_3mm", p, C(0.12, 0.12, 0.13)))
    # botão antivandalismo 16 mm, travante, anel de LED azul (lateral esquerda)
    bx, bz = BTN
    yo = f["y1"] + SIDE_SP + ACM_T          # face externa da lateral esquerda
    yi = f["y1"] + SIDE_SP                  # face interna
    Y = lambda r, L, y, col, nm: P.append((nm, cq.Workplane("XZ").circle(r).extrude(-L).translate((bx, y, bz)), col))
    bez = cq.Workplane("XZ").circle(9.5).extrude(-2.2).edges(">Y").fillet(0.8).translate((bx, yo, bz))
    P.append(("botao_bisel_inox", bez, "steel"))
    led = cq.Workplane("XZ").circle(7.6).circle(6.6).extrude(-2.5).translate((bx, yo + 0.1, bz))
    P.append(("botao_anel_LED_azul", led, C(0.15, 0.45, 1.0)))
    Y(6.5, 2.6, yo, "steel", "botao_atuador")
    body = cq.Workplane("XZ").circle(8.0).extrude(22).translate((bx, yi, bz))
    P.append(("botao_corpo_rosca_M16", body, "steel"))
    nut = cq.Workplane("XZ").polygon(6, 22).extrude(3.0).translate((bx, yi - 0.1, bz))
    nut = nut.cut(cq.Workplane("XZ").circle(8.0).extrude(3.2).translate((bx, yi, bz)))
    P.append(("botao_porca", nut, "steel"))
    term = box(bx - 5.5, yi - 22 - 9, bz - 5.5, 11, 9, 11)
    P.append(("botao_terminais", term, C(0.1, 0.1, 0.1)))
    for k, (dx, dz, col) in enumerate(((-3, 3, C(0.8, 0.1, 0.1)), (3, 3, "black"), (-3, -3, C(0.1, 0.3, 0.9)), (3, -3, "white"))):
        w = cq.Workplane("XZ").circle(0.8).extrude(25).translate((bx + dx, yi - 31, bz + dz))
        P.append((f"botao_fio_{k}", w, col))
    params["frente"] = dict(x=(x0, x0 + ACM_T), y=(round(y0, 1), round(y1, 1)), z=(z0, z1), holes=len(fix))
    params["botao"] = dict(x=bx, z=bz, y_face=round(yo, 1), modelo="16 mm antivandalismo, travante, LED anel")
    return P

# ================================================================ CHAPAS ACM
def acm_plates():
    P = []
    f = FRAME
    L, W = f["x1"] - f["x0"], f["y1"] - f["y0"]
    rails_y = (f["y0"] + 10, f["y1"] - 10)
    rails_x = (f["x0"] + 10, 222.8, f["x1"] - 10)
    fix = [(x, y) for x in (f["x0"] + 10, 100.0, 222.8, 345.0, f["x1"] - 10) for y in rails_y] + \
          [(x, y) for x in rails_x for y in (YC - 60, YC + 60)]
    def plate(z0):
        p = box(f["x0"], f["y0"], z0, L, W, ACM_T).edges("|Z").fillet(8.0)
        return p.cut(cq.Workplane("XY").pushPoints(fix).circle(2.75).extrude(ACM_T).translate((0, 0, z0)))
    top = plate(TOP_Z0)
    # cabo do Livox: atrás da torre (o conector M12 sai para trás); no centro ficava sobre a travessa de alumínio
    top = top.cut(cq.Workplane("XY").circle(15).extrude(ACM_T).translate((LIVOX_CABLE_X, LIDAR_C[1], TOP_Z0)))
    top = top.cut(cq.Workplane("XY").circle(3.25).extrude(ACM_T).translate((ORB_C[0], ORB_C[1], TOP_Z0)))     # M6 da Orbbec
    top = top.cut(box(ORB_C[0] - 40, ORB_C[1] + 28, TOP_Z0, 14, 30, ACM_T).edges("|Z").fillet(6.9))          # cabo USB Orbbec
    for (x0, y0, x1, y1) in TB6600:                                                                          # ventilação TB6600
        for i in range(6):
            xs = x0 + 12 + i * (x1 - x0 - 24) / 5
            top = top.cut(box(xs - 2.5, y0 + 12, TOP_Z0, 5, (y1 - y0) - 24, ACM_T).edges("|Z").fillet(2.4))
    P.append(("ACM_superior_3mm", top, C(0.12, 0.12, 0.13)))
    bot = plate(BOT_Z0)
    c = CASE
    for (x, y) in CASE_FIX:
        bot = bot.cut(cq.Workplane("XY").circle(1.7).extrude(ACM_T).translate((x, y, BOT_Z0)))
    P.append(("ACM_inferior_3mm", bot, C(0.12, 0.12, 0.13)))
    # arruelas espaçadoras de 2 mm (topo)
    sp = None
    for (x, y) in fix:
        s = cq.Workplane("XY").circle(5).circle(2.75).extrude(TOP_Z0 - f["z1"]).translate((x, y, f["z1"]))
        sp = s if sp is None else sp.union(s)
    P.append(("arruelas_nylon_2mm", sp, "white"))
    params["acm"] = dict(L=round(L, 1), W=round(W, 1), t=ACM_T, top_z=(TOP_Z0, TOP_Z1), bot_z=(BOT_Z0, BOT_Z1), holes=len(fix))
    return P


# ================================================================ IMU BNO086
def imu_bno086():
    """Breakout BNO086 (25,4 x 17,8 mm, estilo Adafruit 4754) num suporte em L impresso, aparafusado com
    porca-T M3 no canal da face traseira da travessa central superior. Placa na horizontal, chip para cima,
    eixo x da IMU para a frente do robô."""
    P = []
    cx, cy = IMU_C
    xr = 213.0                                   # face traseira da travessa
    z0 = IMU_SHELF_Z
    shelf = box(cx - 12.0, cy - 17.0, z0, xr - (cx - 12.0), 34.0, 2.5)
    web = box(xr - 3.0, cy - 17.0, z0, 3.0, 34.0, 66.0 + 7.0 - z0)
    br = shelf.union(web).edges("|Y").fillet(0.8)
    br = br.cut(cq.Workplane("YZ").pushPoints([(cy - 9, 66.0), (cy + 9, 66.0)]).circle(1.7).extrude(5).translate((xr - 4.0, 0, 0)))
    for dx in (-8.9 + 2.5, 8.9 - 2.5):
        for dy in (-12.7 + 2.5, 12.7 - 2.5):
            br = br.union(cq.Workplane("XY").circle(2.2).circle(1.1).extrude(2.0).translate((cx + dx, cy + dy, z0 + 2.5)))
    P.append(("suporte_imu_PETG", br, C(0.95, 0.45, 0.10)))
    zb = z0 + 4.5
    pcb = box(cx - 8.9, cy - 12.7, zb, 17.8, 25.4, 1.6).edges("|Z").fillet(1.5)
    for dx in (-8.9 + 2.5, 8.9 - 2.5):
        for dy in (-12.7 + 2.5, 12.7 - 2.5):
            pcb = pcb.cut(cq.Workplane("XY").circle(1.25).extrude(2).translate((cx + dx, cy + dy, zb - 0.2)))
    P.append(("bno086_pcb", pcb, C(0.05, 0.05, 0.07)))
    P.append(("bno086_chip", box(cx - 1.9, cy - 2.6, zb + 1.6, 3.8, 5.2, 1.1), C(0.12, 0.12, 0.13)))
    for k, dy in enumerate((-9.0, 9.0)):                                      # 2x STEMMA QT / Qwiic (JST-SH 4 vias)
        P.append((f"bno086_qwiic_{k}", box(cx - 6.5 + 0.5, cy + dy - 3.0, zb + 1.6, 4.2, 6.0, 2.9), "white"))
    P.append(("bno086_xtal", box(cx + 3.2, cy - 1.0, zb + 1.6, 1.6, 2.0, 0.6), C(0.75, 0.75, 0.78)))
    P.append(("bno086_header", box(cx + 6.0, cy - 10.2, zb + 1.6, 1.4, 20.4, 0.2), C(0.85, 0.68, 0.25)))
    params["imu"] = dict(model="BNO086", x=cx, y=cy, chip_z=round(zb + 1.6 + 0.55, 2), shelf_z=z0,
                         mount="T-slot M3, rear face of the upper central cross-member")
    return P


# ================================================================ SENSORES
def livox_mid360():
    """Livox Mid-360 (65 x 65 x 60 mm): base quadrada de alumínio anodizado com cantos arredondados,
    janela óptica cilíndrica escura, tampa superior arredondada, conector M12 traseiro e furos M3 na base."""
    P = []
    gray = C(0.16, 0.17, 0.19)
    # base: quadrado 65 com raio grande, chanfro superior que transiciona para o cilindro
    base = cq.Workplane("XY").rect(65, 65).extrude(27).edges("|Z").fillet(14).edges(">Z").chamfer(3.5).edges("<Z").fillet(1.0)
    base = base.cut(cq.Workplane("XY").pushPoints([(-21, -21), (21, -21), (-21, 21), (21, 21)]).circle(1.25).extrude(5))
    base = base.cut(cq.Workplane("XY").pushPoints([(0, -24), (0, 24)]).circle(1.0).extrude(3))
    # ranhura decorativa na base
    base = base.cut(cq.Workplane("XY").rect(66, 66).rect(63.4, 63.4).extrude(0.8).translate((0, 0, 9)).edges("|Z").fillet(0.5)
                    .intersect(cq.Workplane("XY").rect(65, 65).extrude(30).edges("|Z").fillet(14)))
    P.append(("mid360_base_aluminio", base, gray))
    # anel de transição
    ring = cq.Workplane("XY").circle(30.2).circle(26).extrude(1.6).translate((0, 0, 27))
    P.append(("mid360_anel", ring, C(0.10, 0.10, 0.11)))
    # janela óptica: tronco de cone escuro e brilhante
    win = cq.Workplane("XY").circle(29.6).workplane(offset=21.5).circle(28.4).loft().translate((0, 0, 28.6))
    P.append(("mid360_janela", win, C(0.02, 0.03, 0.05)))
    # reflexo interno sutil (espelho rotativo visível)
    mir = cq.Workplane("XY").circle(15).extrude(10).translate((0, 0, 34))
    P.append(("mid360_espelho_interno", mir, C(0.18, 0.20, 0.28)))
    # tampa superior
    cap = cq.Workplane("XY").circle(29.8).extrude(9.9).edges(">Z").fillet(4.5).translate((0, 0, 50.1))
    P.append(("mid360_tampa", cap, gray))
    P.append(("mid360_logo_topo", text("LIVOX", 7, 0, 0, 60.0, angle=0, h=0.05), C(0.75, 0.76, 0.78)))
    # logo frontal na base (-Y é a frente do sensor)
    lg = text("LIVOX", 5.5, 0, -32.55, 15.5, h=0.2).rotate((0, -32.55, 15.5), (1, -32.55, 15.5), 90)
    P.append(("mid360_logo_frente", lg, C(0.75, 0.76, 0.78)))
    # conector M12 traseiro (+Y) com cabo saindo para baixo
    boss = cq.Workplane("XZ").circle(8.5).extrude(-3.5).translate((0, 32.0, 12.5))
    P.append(("mid360_M12_flange", boss, gray))
    plug = cq.Workplane("XZ").circle(7.0).extrude(-14).translate((0, 35.5, 12.5))
    knurl = cq.Workplane("XZ").polygon(20, 16.2).extrude(-7).translate((0, 37.0, 12.5))
    P.append(("mid360_M12_conector", plug.union(knurl), "steel"))
    boot = cq.Workplane("XZ").circle(4.2).extrude(-12).translate((0, 49.5, 12.5))
    P.append(("mid360_cabo", boot, "black"))
    return P


def sensors():
    P = []
    # torre do Livox (impressa), parafusada na chapa e na travessa central superior
    x, y = LIDAR_C
    t = cq.Workplane("XY").rect(80, 80).extrude(RISER_H).edges("|Z").fillet(8)
    t = t.cut(cq.Workplane("XY").rect(68, 68).extrude(RISER_H - 5).edges("|Z").fillet(5))
    t = t.cut(box(-15, 30, 0, 30, 12, 30))                  # passagem do cabo M12
    t = t.union(cq.Workplane("XY").rect(96, 96).extrude(4).edges("|Z").fillet(10))
    for (px, py) in ((-40, -40), (40, -40), (-40, 40), (40, 40)):
        t = t.cut(cq.Workplane("XY").circle(2.75).extrude(5).translate((px, py, 0)))
    for (px, py) in ((-21, -21), (21, -21), (-21, 21), (21, 21)):
        t = t.cut(cq.Workplane("XY").circle(1.7).extrude(RISER_H + 1).translate((px, py, 0)))
    P.append(("torre_livox_PETG", t.rotate((0, 0, 0), (0, 0, 1), LIDAR_ROT).translate((x, y, TOP_Z1)), C(0.95, 0.45, 0.10)))
    for pn, s, c in livox_mid360():
        P.append(("livox_" + pn, s.rotate((0, 0, 0), (0, 0, 1), LIDAR_ROT).translate((x, y, TOP_Z1 + RISER_H)), c))
    # Orbbec Astra Pro, olhando para +X
    ox, oy = ORB_C
    for pn, s, c in M.orbbec_astra_pro():
        if pn == "usb_cable":
            continue
        s2 = s.rotate((0, 0, 0), (0, 0, 1), 90).translate((ox, oy, TOP_Z1 + 0.6))
        P.append(("orbbec_" + pn, s2, c))
    P += imu_bno086()
    params["lidar"] = dict(x=x, y=y, base_z=TOP_Z1 + RISER_H, optical_z=TOP_Z1 + RISER_H + 39, top_z=TOP_Z1 + RISER_H + 60)
    params["orbbec"] = dict(x=ox, y=oy, foot_z=TOP_Z1, lens_z=round(TOP_Z1 + 0.6 + 18 + 15, 1), front_x=ox + 19)
    return P


# ================================================================ LATERAIS ACM (±Y)
BTN = (300.0, 25.0)   # botão on/off na lateral esquerda: x, z (região livre entre bateria e motores dianteiros)
SIDE_SP = 0.0          # laterais parafusadas direto no perfil; o flange do NEMA 23 (5,9 mm para fora) passa por um recorte
MOTOR_CUT = 60.0       # recorte quadrado para o flange 57,2 mm do NEMA 23
def side_panels():
    P = []
    f = FRAME
    x0, x1 = f["x0"], 462.8
    z0, z1 = BOT_Z0, TOP_Z1
    Lx, Hz = x1 - x0, z1 - z0
    fix_x = (30.0, 120.0, 222.8, 320.0, 400.0)
    fix_z = (-23.7, 66.3)          # centro dos perfis inferior/superior
    for side in (-1, 1):
        yi = (f["y0"] - SIDE_SP) if side < 0 else (f["y1"] + SIDE_SP)
        y0 = yi - ACM_T if side < 0 else yi
        p = box(x0, y0, z0, Lx, ACM_T, Hz).edges("|Y").fillet(6.0)
        cut = []
        for nm, (ax, s) in AXLES.items():
            if s == side:
                if SIDE_SP < 6.0:   # recorte para o flange do motor
                    p = p.cut(box(ax - MOTOR_CUT / 2, y0 - 1, AXLE_Z - MOTOR_CUT / 2, MOTOR_CUT, ACM_T + 2, MOTOR_CUT).edges("|Y").fillet(4.0))
                else:
                    p = p.cut(cq.Workplane("XZ").circle(14.0).extrude(-ACM_T - 2).translate((ax, y0 - 1, AXLE_Z)))
        for x in fix_x:
            for z in fix_z:
                p = p.cut(cq.Workplane("XZ").circle(2.75).extrude(-ACM_T - 2).translate((x, y0 - 1, z)))
        for (a, b) in SLOT_LAT:   # rasgos de luz da fita interna
            p = p.cut(box(a, y0 - 1, SLOT_Z[0], b - a, ACM_T + 2, SLOT_Z[1] - SLOT_Z[0]).edges("|Y").fillet(3.9))
        if side > 0:   # furo do botão liga/desliga Ø16,2 e recorte do plug de carga na lateral esquerda
            p = p.cut(cq.Workplane("XZ").circle(8.1).extrude(-ACM_T - 2).translate((BTN[0], y0 - 1, BTN[1])))
            p = p.cut(box(CHG[0] - CHG_CUT[0] / 2, y0 - 1, CHG[1] - CHG_CUT[1] / 2, CHG_CUT[0], ACM_T + 2, CHG_CUT[1]).edges("|Y").fillet(3))
            for (dx, dz) in CHG_HOLES:
                p = p.cut(cq.Workplane("XZ").circle(1.7).extrude(-ACM_T - 2).translate((CHG[0] + dx, y0 - 1, CHG[1] + dz)))
        P.append((f"ACM_lateral_{'direita' if side < 0 else 'esquerda'}_3mm", p, C(0.12, 0.12, 0.13)))
        if SIDE_SP <= 0:
            continue
        sp = None
        for x in fix_x:
            for z in fix_z:
                ys = f["y0"] - SIDE_SP if side < 0 else f["y1"]
                s_ = cq.Workplane("XZ").circle(4.5).circle(2.75).extrude(-SIDE_SP).translate((x, ys, z))
                sp = s_ if sp is None else sp.union(s_)
        P.append((f"espacadores_6p5_{'dir' if side < 0 else 'esq'}", sp, "white"))
    params["laterais"] = dict(L=round(Lx, 1), H=round(Hz, 1), t=ACM_T, spacer=SIDE_SP, holes=len(fix_x) * len(fix_z),
                              y_dir=(round(f["y0"] - SIDE_SP - ACM_T, 1), round(f["y0"] - SIDE_SP, 1)),
                              y_esq=(round(f["y1"] + SIDE_SP, 1), round(f["y1"] + SIDE_SP + ACM_T, 1)))
    return P


# ================================================================ FITA DE LED WS2812B EM PERFIL DE ALUMÍNIO
LED_Z0, LED_H, LED_D = 49.8, 12.0, 7.0      # (versão externa antiga)
SLOT_Z = (41.0, 49.0)                        # rasgo de luz nas chapas (fita interna)
SLOT_LAT = ((65.0, 215.0), (230.0, 370.0))   # fora dos motores e suportes (x -7..59 e 377..443)
SLOT_FRT = ()     # sem rasgos na frente: o para-choque frontal cobre a chapa (antes: (-18, 92), (104, 214))
LED_PITCH = 1000.0 / 60                      # 60 LEDs/m
def _led_segment(L, tag):
    P = []
    ch = box(0, 0, 0, L, LED_D, LED_H).cut(box(-1, 1.0, 1.0, L + 2, LED_D, LED_H - 2.0))
    P.append((f"perfil_aluminio_{tag}", ch, "alu"))
    P.append((f"fita_pcb_{tag}", box(0.5, 1.0, 1.0, L - 1.0, 0.3, LED_H - 2.0), C(0.05, 0.05, 0.06)))
    n = int((L - 2) // LED_PITCH)
    off = (L - (n - 1) * LED_PITCH) / 2
    leds = None
    for k in range(n):
        xk = off + k * LED_PITCH
        l = box(xk - 2.5, 1.3, LED_H / 2 - 2.5, 5.0, 1.6, 5.0)
        leds = l if leds is None else leds.union(l, clean=False)
    P.append((f"leds_5050_{tag}", leds, C(0.25, 0.75, 1.0)))
    P.append((f"difusor_leitoso_{tag}", box(0, LED_D - 1.0, 1.0, L, 1.0, LED_H - 2.0), C(0.95, 0.97, 1.0, 0.45)))
    params.setdefault("led", {})[tag] = dict(L=round(L, 1), leds=n)
    return P


def led_strip():
    f = FRAME
    yr = f["y0"] - SIDE_SP - ACM_T          # face externa lateral direita  (-56.2)
    yl = f["y1"] + SIDE_SP + ACM_T          # face externa lateral esquerda (252.9)
    xf = f["x1"] + ACM_T                     # face externa da frente (465.9)
    xb = -55.2                               # face traseira do para-choque traseiro
    segs = [  # (tag, L, rot_z, translate)
        ("lateral_dir", xf - f["x0"], 180, (xf, yr, LED_Z0)),
        ("lateral_esq", xf - f["x0"], 0, (f["x0"], yl, LED_Z0)),
        ("frente", (yl + LED_D) - (yr - LED_D), -90, (xf, yl + LED_D, LED_Z0)),
        ("traseira", f["y1"] - f["y0"], 90, (xb, f["y0"], LED_Z0)),
    ]
    P = []
    for tag, L, rz, tr in segs:
        for pn, sh, c in _led_segment(L, tag):
            P.append((pn, sh.rotate((0, 0, 0), (0, 0, 1), rz).translate(tr), c))
    # jumpers de 3 vias ligando as laterais ao trecho traseiro (pontas em x = -27,2)
    for k, (y0, y1) in enumerate(((yr - LED_D / 2, f["y0"] + 3), (yl + LED_D / 2, f["y1"] - 3))):
        for j, col in enumerate((C(0.8, 0.1, 0.1), C(0.1, 0.6, 0.2), "white")):
            zz = LED_Z0 + 3 + j * 3
            w = cq.Workplane("XY").polyline([(f["x0"], y0), (xb - 3.5, y0), (xb - 3.5, y1)]).offset2D(0.6).extrude(1.2).translate((0, 0, zz))
            P.append((f"jumper_{k}_{j}", w, col))
    tot = sum(v["leds"] for v in params["led"].values())
    params["led"]["total_leds"] = tot
    return P


def led_strip_internal():
    """Fita WS2812B por dentro: LEDs atrás das chapas, luz saindo por rasgos com acrílico leitoso rente à face."""
    f = FRAME
    P = []
    tot = 0
    zc = (SLOT_Z[0] + SLOT_Z[1]) / 2
    def seg(tag, a, b, place):
        nonlocal tot
        L = b - a
        dif = box(0, 0, SLOT_Z[0], L, ACM_T, SLOT_Z[1] - SLOT_Z[0]).edges("|Y").fillet(3.9)
        P.append((f"acrilico_leitoso_{tag}", place(dif, a), C(0.97, 0.98, 1.0, 0.55)))
        pcb = box(-4, -2.2, zc - 5, L + 8, 0.3, 10)
        P.append((f"fita_pcb_{tag}", place(pcb, a), C(0.05, 0.05, 0.06)))
        n = int((L - 4) // LED_PITCH) + 1
        off = (L - (n - 1) * LED_PITCH) / 2
        leds = None
        for k in range(n):
            l = box(off + k * LED_PITCH - 2.5, -1.9, zc - 2.5, 5.0, 1.6, 5.0)
            leds = l if leds is None else leds.union(l, clean=False)
        P.append((f"leds_5050_{tag}", place(leds, a), C(0.25, 0.75, 1.0)))
        tot += n
        params.setdefault("led_int", {})[tag] = dict(L=round(L, 1), leds=n)
    yr_out = f["y0"] - SIDE_SP - ACM_T      # -56.2 face externa dir.
    yl_in = f["y1"] + SIDE_SP               # 249.9 face interna esq.
    xf_in = f["x1"]                          # 462.9 face interna frente
    # local: x ao longo do rasgo, y=0..3 espessura da chapa (y<0 = para dentro), z absoluto
    for i, (a, b) in enumerate(SLOT_LAT):
        seg(f"dir_{i}", a, b, lambda sh, a=a: sh.mirror("XZ").translate((a, yr_out + ACM_T, 0)))   # dentro = +Y
        seg(f"esq_{i}", a, b, lambda sh, a=a: sh.translate((a, yl_in, 0)))                        # dentro = -Y
    for i, (a, b) in enumerate(SLOT_FRT):
        seg(f"frente_{i}", a, b, lambda sh, a=a: sh.rotate((0, 0, 0), (0, 0, 1), 90).mirror("YZ").translate((xf_in, a, 0)))
    params["led_int"]["total_leds"] = tot
    return P


# ================================================================ TAMPA BASCULANTE VEDADA + CHAPA INFERIOR (v2)
LID_X0 = -7.2 + 0.5          # tampa começa logo após a faixa fixa traseira
LID_X1 = 462.9 - 1.0         # 1 mm de folga para a chapa frontal
LID_Y0 = -46.7 + 1.0         # 1 mm de folga para cada lateral
LID_Y1 = 243.4 - 1.0
BAND_X0, BAND_X1 = -27.2, -7.2 - 0.5
HINGE_AX = (-7.45, TOP_Z1 + 2.0)          # eixo da dobradiça (x, z)
LATCH_Y = (20.0, 176.0)
CHG = (252.0, 8.0)                        # plug de carga na lateral esquerda: x, z
CHG_CUT = (38.0, 16.0)
CHG_HOLES = ((-23, -12), (23, -12), (-23, 12), (23, 12))


def top_lid_and_bottom():
    P = []
    f = FRAME
    # ---- tampa
    lid = box(LID_X0, LID_Y0, TOP_Z0, LID_X1 - LID_X0, LID_Y1 - LID_Y0, ACM_T).edges("|Z").fillet(3.0)
    lid = lid.cut(cq.Workplane("XY").circle(15).extrude(ACM_T).translate((LIDAR_C[0], LIDAR_C[1], TOP_Z0)))
    for (px, py) in ((-40, -40), (40, -40), (-40, 40), (40, 40)):
        lid = lid.cut(cq.Workplane("XY").circle(2.25).extrude(ACM_T).translate((LIDAR_C[0] + px, LIDAR_C[1] + py, TOP_Z0)))  # M4 da torre
    lid = lid.cut(cq.Workplane("XY").circle(3.25).extrude(ACM_T).translate((ORB_C[0], ORB_C[1], TOP_Z0)))
    lid = lid.cut(box(ORB_C[0] - 40, ORB_C[1] + 28, TOP_Z0, 14, 30, ACM_T).edges("|Z").fillet(6.9))
    hinge_holes_lid = [(LID_X0 + 9.0, y) for y in (5.0, 55.0, 98.3, 141.6, 191.6)]
    for (x, y) in hinge_holes_lid:
        lid = lid.cut(cq.Workplane("XY").circle(1.7).extrude(ACM_T).translate((x, y, TOP_Z0)))
    keeper_holes = [(LID_X1 - 12.0, y + dy) for y in LATCH_Y for dy in (-8.0, 8.0)]
    for (x, y) in keeper_holes:
        lid = lid.cut(cq.Workplane("XY").circle(1.7).extrude(ACM_T).translate((x, y, TOP_Z0)))
    P.append(("ACM_tampa_basculante_3mm", lid, C(0.12, 0.12, 0.13)))
    # ---- faixa fixa traseira (aparafusada no perfil traseiro)
    band = box(BAND_X0, LID_Y0, TOP_Z0, BAND_X1 - BAND_X0, LID_Y1 - LID_Y0, ACM_T).edges("|Z").fillet(3.0)
    band_fix = [(-17.2, y) for y in (-36.7 + 12, 233.4 - 12)]                     # M5 nas pontas, fora da dobradiça
    for (x, y) in band_fix:
        band = band.cut(cq.Workplane("XY").circle(2.75).extrude(ACM_T).translate((x, y, TOP_Z0)))
    hinge_holes_band = [(BAND_X1 - 9.0, y) for y in (5.0, 55.0, 98.3, 141.6, 191.6)]
    for (x, y) in hinge_holes_band:   # 55 e 141,6: M5 passando pela folha da dobradiça até a porca T; demais M3
        r = 2.75 if y in (55.0, 141.6) else 1.7
        band = band.cut(cq.Workplane("XY").circle(r).extrude(ACM_T).translate((x, y, TOP_Z0)))
    P.append(("ACM_faixa_fixa_traseira_3mm", band, C(0.12, 0.12, 0.13)))
    # ---- dobradiça de piano (alumínio, 200 mm, folhas 2 x 13 mm)
    hx, hz = HINGE_AX
    hl0, hl1 = -5.0, 201.6
    leaf_l = box(hx + 1.6, hl0, TOP_Z1, 13.0, hl1 - hl0, 1.0)
    leaf_b = box(hx - 1.6 - 13.0, hl0, TOP_Z1, 13.0, hl1 - hl0, 1.0)
    knuckle = cq.Workplane("XZ").circle(2.2).extrude(-(hl1 - hl0)).translate((hx, hl0, hz))
    P.append(("dobradica_piano_200mm", leaf_l.union(leaf_b).union(knuckle), "alu"))
    pin = cq.Workplane("XZ").circle(0.9).extrude(-(hl1 - hl0 + 2)).translate((hx, hl0 - 1, hz))
    P.append(("dobradica_pino", pin, "steel"))
    for k, (x, y) in enumerate(hinge_holes_lid + hinge_holes_band):
        P.append((f"rebite_M3_{k}", cq.Workplane("XY").circle(2.8).extrude(1.0).edges(">Z").fillet(0.9).translate((x, y, TOP_Z1 + 1.0)), "steel"))
    # ---- junta EPDM (10 x 4 mm, comprimida a 2 mm) no topo dos perfis
    g = []
    w = 10.0
    for (x0, y0, x1, y1) in ((f["x0"] + 5, f["y0"] + 5, f["x1"] - 5, f["y0"] + 15), (f["x0"] + 5, f["y1"] - 15, f["x1"] - 5, f["y1"] - 5),
                             (f["x0"] + 5, f["y0"] + 5, f["x0"] + 15, f["y1"] - 5), (f["x1"] - 15, f["y0"] + 5, f["x1"] - 5, f["y1"] - 5)):
        g.append(box(x0, y0, f["z1"], x1 - x0, y1 - y0, TOP_Z0 - f["z1"]))
    gs = g[0]
    for gg in g[1:]:
        gs = gs.union(gg)
    P.append(("junta_EPDM_10x4", gs, C(0.03, 0.03, 0.03)))
    # ---- fechos rápidos (draw latch) na chapa frontal + contra-fechos na tampa
    xf = f["x1"] + ACM_T
    for k, y in enumerate(LATCH_Y):
        base = box(xf, y - 12, 56.0, 2.0, 24, 22).edges("|X").fillet(2)
        lever = box(xf + 2.0, y - 9, 58.0, 7.0, 18, 18).edges("|X").fillet(3).edges(">X").fillet(2)
        hook = (cq.Workplane("YZ").rect(14, 2.0).extrude(-12).translate((xf + 7, y, TOP_Z1 + 3.5))
                .union(box(xf + 5, y - 7, TOP_Z1 - 1, 2.0, 14, 5.5)))
        keeper = box(LID_X1 - 20, y - 12, TOP_Z1, 14, 24, 1.5).union(box(LID_X1 - 8, y - 12, TOP_Z1, 2.0, 24, 5.0))
        P.append((f"fecho_rapido_{k}", base.union(lever).union(hook), "steel"))
        P.append((f"contra_fecho_{k}", keeper, "steel"))
    # ---- chapa inferior (igual à anterior)
    bot = box(f["x0"], f["y0"], BOT_Z0, f["x1"] - f["x0"], f["y1"] - f["y0"], ACM_T).edges("|Z").fillet(8.0)
    fixb = [(x, y) for x in (f["x0"] + 10, 100.0, 222.8, 345.0, f["x1"] - 10) for y in (f["y0"] + 10, f["y1"] - 10)] + \
           [(x, y) for x in (f["x0"] + 10, 222.8, f["x1"] - 10) for y in (YC - 60, YC + 60)]
    bot = bot.cut(cq.Workplane("XY").pushPoints(fixb).circle(2.75).extrude(ACM_T).translate((0, 0, BOT_Z0)))
    for (x, y) in CASE_FIX:
        bot = bot.cut(cq.Workplane("XY").circle(1.7).extrude(ACM_T).translate((x, y, BOT_Z0)))
    P.append(("ACM_inferior_3mm", bot, C(0.12, 0.12, 0.13)))
    params["tampa"] = dict(lid=(round(LID_X1 - LID_X0, 1), round(LID_Y1 - LID_Y0, 1)), faixa=(round(BAND_X1 - BAND_X0, 1), round(LID_Y1 - LID_Y0, 1)),
                           hinge_axis=HINGE_AX, latches=LATCH_Y, gasket="EPDM 10x4 adesivo")
    return P


def charge_port():
    """Painel de carga externo: XT90 fêmea de painel + JST-XH 7 vias de balanceamento, tampa de borracha articulada."""
    P = []
    f = FRAME
    yo = f["y1"] + SIDE_SP + ACM_T
    x, z = CHG
    fl = box(x - 28, yo, z - 16, 56, 3.0, 32).edges("|Y").fillet(4)
    fl = fl.cut(box(x - 18, yo - 1, z - 7, 16, 5, 12))      # janela XT90
    fl = fl.cut(box(x + 4, yo - 1, z - 3, 15, 5, 6))        # janela balanceamento
    for (dx, dz) in CHG_HOLES:
        fl = fl.cut(cq.Workplane("XZ").circle(1.7).extrude(-5).translate((x + dx, yo - 1, z + dz)))
    P.append(("carga_flange_PETG", fl, C(0.15, 0.15, 0.16)))
    xt = box(x - 17.5, yo - 22, z - 6.5, 15, 25, 11).cut(box(x - 15.5, yo + 1.5, z - 4.5, 11, 3, 7))
    P.append(("carga_XT90_painel", xt, C(0.95, 0.80, 0.10)))
    bal = box(x + 4.5, yo - 14, z - 2.5, 14, 17, 5).cut(box(x + 5.5, yo + 1.5, z - 1.5, 12, 3, 3))
    P.append(("carga_JST-XH_7p", bal, "white"))
    cover = box(x - 27, yo + 3.0, z - 15, 54, 2.5, 30).edges("|Y").fillet(4).union(box(x - 27, yo + 3.0, z + 13, 54, 6, 2.0))
    P.append(("carga_tampa_borracha", cover, C(0.05, 0.05, 0.05)))
    for k, (dx, col) in enumerate(((-13, C(0.7, 0.05, 0.05)), (-7, "black"))):
        w = cq.Workplane("XZ").circle(2.0).extrude(18).translate((x + dx, yo - 22, z))
        P.append((f"carga_cabo_{k}", w, col))
    params["carga"] = dict(x=x, z=z, recorte=CHG_CUT, face_y=round(yo, 1))
    return P



def jetson_tray_only():
    return tray("jetson", BOT_Z1 + FLOOR + 4.0)


def export_print_stls(out):
    """STLs prontos para fatiar (Creality K1C: 220 x 220 x 250 mm), já deitados na mesa."""
    os.makedirs(out, exist_ok=True)
    def grab(parts, name):
        for n, s, c in parts:
            if n == name:
                return s
    bay = electronics_bay("opi")
    jt = tray("jetson", 0.0, with_board=False)
    items = {
        "caseA_holodex": (grab(bay, "caseA_holodex_PETG"), False),
        "caseA_tampa": (grab(bay, "caseA_tampa_PETG"), True),
        "caseB_computador": (grab(bay, "caseB_computador_PETG"), False),
        "caseB_tampa": (grab(bay, "caseB_tampa_PETG"), True),
        "bandeja_OrangePi": (grab(bay, "bandeja_OrangePi_PETG"), False),
        "bandeja_JetsonOrinNano": (grab(jt, "bandeja_JetsonOrinNano_PETG"), False),
        "berco_bateria": (grab(battery(), "berco_bateria_PETG"), False),
        "torre_livox": (grab(sensors(), "torre_livox_PETG"), False),
        "suporte_imu_bno086": (grab(imu_bno086(), "suporte_imu_PETG").rotate((0, 0, 0), (0, 1, 0), 90), False),
        "flange_plug_carga": (grab(charge_port(), "carga_flange_PETG").rotate((0, 0, 0), (1, 0, 0), -90), False),
    }
    rep = {}
    for n, (s, flip) in items.items():
        if flip:
            s = s.rotate((0, 0, 0), (1, 0, 0), 180)
        bb = s.val().BoundingBox()
        s = s.translate((-bb.xmin, -bb.ymin, -bb.zmin))
        bb = s.val().BoundingBox()
        cq.exporters.export(s, os.path.join(out, n + ".stl"), tolerance=0.02, angularTolerance=0.1)
        fits = bb.xlen <= 220 and bb.ylen <= 220 and bb.zlen <= 250
        rep[n] = dict(x=round(bb.xlen, 1), y=round(bb.ylen, 1), z=round(bb.zlen, 1), cabe_K1C=fits)
        print(n, rep[n], flush=True)
    params["impressao"] = rep



LID_HINGED = False   # tampa basculante descartada: chapa superior inteira, aparafusada


def top_screwed_and_bottom():
    """Chapa superior inteira aparafusada nos perfis (com junta EPDM para vedação) + chapa inferior."""
    P = []
    f = FRAME
    L, W = f["x1"] - f["x0"], f["y1"] - f["y0"]
    top = box(f["x0"], f["y0"], TOP_Z0, L, W, ACM_T).edges("|Z").fillet(3.0)
    fixt = [(x, y) for x in (f["x0"] + 10, 100.0, 222.8, 345.0, f["x1"] - 10) for y in (f["y0"] + 10, f["y1"] - 10)] + \
           [(x, y) for x in (f["x0"] + 10, f["x1"] - 10) for y in (YC - 60, YC + 60)]
    top = top.cut(cq.Workplane("XY").pushPoints(fixt).circle(2.75).extrude(ACM_T).translate((0, 0, TOP_Z0)))
    # torre do Livox: 4 x M5 com porca por baixo da chapa
    top = top.cut(cq.Workplane("XY").circle(15).extrude(ACM_T).translate((LIVOX_CABLE_X, LIDAR_C[1], TOP_Z0)))
    for (px, py) in ((-40, -40), (40, -40), (-40, 40), (40, 40)):
        top = top.cut(cq.Workplane("XY").circle(2.75).extrude(ACM_T).translate((LIDAR_C[0] + px, LIDAR_C[1] + py, TOP_Z0)))
    top = top.cut(cq.Workplane("XY").circle(3.25).extrude(ACM_T).translate((ORB_C[0], ORB_C[1], TOP_Z0)))
    top = top.cut(box(ORB_C[0] - 40, ORB_C[1] + 28, TOP_Z0, 14, 30, ACM_T).edges("|Z").fillet(6.9))
    P.append(("ACM_superior_3mm", top, C(0.12, 0.12, 0.13)))
    # junta EPDM no topo dos perfis (vedação), comprimida a 2 mm pelos parafusos
    g = []
    for (x0, y0, x1, y1) in ((f["x0"] + 5, f["y0"] + 5, f["x1"] - 5, f["y0"] + 15), (f["x0"] + 5, f["y1"] - 15, f["x1"] - 5, f["y1"] - 5),
                             (f["x0"] + 5, f["y0"] + 5, f["x0"] + 15, f["y1"] - 5), (f["x1"] - 15, f["y0"] + 5, f["x1"] - 5, f["y1"] - 5)):
        g.append(box(x0, y0, f["z1"], x1 - x0, y1 - y0, TOP_Z0 - f["z1"]))
    gs = g[0]
    for gg in g[1:]:
        gs = gs.union(gg)
    gs = gs.cut(cq.Workplane("XY").pushPoints(fixt).circle(2.75).extrude(5).translate((0, 0, f["z1"] - 1)))
    P.append(("junta_EPDM_10x4", gs, C(0.03, 0.03, 0.03)))
    # chapa inferior
    bot = box(f["x0"], f["y0"], BOT_Z0, L, W, ACM_T).edges("|Z").fillet(8.0)
    fixb = [(x, y) for x in (f["x0"] + 10, 100.0, 222.8, 345.0, f["x1"] - 10) for y in (f["y0"] + 10, f["y1"] - 10)] + \
           [(x, y) for x in (f["x0"] + 10, 222.8, f["x1"] - 10) for y in (YC - 60, YC + 60)]
    bot = bot.cut(cq.Workplane("XY").pushPoints(fixb).circle(2.75).extrude(ACM_T).translate((0, 0, BOT_Z0)))
    for (x, y) in CASE_FIX:
        bot = bot.cut(cq.Workplane("XY").circle(1.7).extrude(ACM_T).translate((x, y, BOT_Z0)))
    P.append(("ACM_inferior_3mm", bot, C(0.12, 0.12, 0.13)))
    params["tampa"] = dict(tipo="aparafusada", L=round(L, 1), W=round(W, 1), furos_M5=len(fixt), gasket="EPDM 10x4 adesivo")
    return P

if __name__ == "__main__":
    which = sys.argv[2:] or ["wheels", "battery", "bay", "acm", "sensors"]
    fn = {"wheels": ("holodex_rodas_couplers", wheels_and_couplers), "battery": ("holodex_bateria_berco", battery),
          "bay": ("holodex_case_eletronica", electronics_bay), "bayj": ("holodex_case_eletronica_jetson", lambda: electronics_bay("jetson")), "acm": ("holodex_chapas_ACM", acm_plates),
          "sensors": ("holodex_sensores", sensors), "sides": ("holodex_laterais_ACM", side_panels), "front": ("holodex_frente_botao", front_and_button), "led": ("holodex_fita_led", led_strip), "ledint": ("holodex_fita_led_interna", led_strip_internal), "lid": ("holodex_tampa_inferior", top_lid_and_bottom), "chg": ("holodex_plug_carga", charge_port), "jtray": ("holodex_bandeja_jetson", lambda: jetson_tray_only()), "top": ("holodex_superior_inferior", top_screwed_and_bottom), "imu": ("holodex_imu_bno086", imu_bno086)}
    for k in which:
        if k == "stl":
            export_print_stls(os.path.join(OUT, "impressao_K1C"))
            continue
        n, f = fn[k]
        save(n, f())
    pj = os.path.join(OUT, "params.json")
    old = json.load(open(pj)) if os.path.exists(pj) else {}
    old.update(params)
    json.dump(old, open(pj, "w"), indent=1)

