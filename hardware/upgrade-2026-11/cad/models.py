"""Modelos 3D paramétricos: Orange Pi 4 Pro, Orbbec Astra Pro, WT9932P4-TINY (ESP32-P4), roda mecanum 80 mm.
Unidades em mm. Gera STEP (com cores), STL e GLB por peça."""
import math, os, random, sys
import cadquery as cq

OUT = sys.argv[1] if len(sys.argv) > 1 else "out"
os.makedirs(OUT, exist_ok=True)
random.seed(7)

C = lambda r, g, b, a=1.0: cq.Color(r, g, b, a)
COL = dict(
    pcb_blue=C(0.05, 0.30, 0.72), pcb_black=C(0.05, 0.05, 0.06), gold=C(0.85, 0.68, 0.25),
    silver=C(0.80, 0.81, 0.83), steel=C(0.62, 0.63, 0.66), chip=C(0.08, 0.08, 0.09),
    black=C(0.03, 0.03, 0.035), plastic_dk=C(0.12, 0.12, 0.13), white=C(0.93, 0.93, 0.90),
    usb3=C(0.10, 0.35, 0.85), cream=C(0.92, 0.88, 0.78), brown=C(0.45, 0.28, 0.15),
    glass=C(0.10, 0.12, 0.18), red_glass=C(0.35, 0.05, 0.08), alu=C(0.93, 0.94, 0.95),
    text=C(0.97, 0.97, 0.97), orange=C(1.0, 0.55, 0.05), led=C(0.95, 0.95, 0.98),
    ind=C(0.25, 0.25, 0.26), rubber=C(0.02, 0.02, 0.025),
)


def box(x, y, z, l, w, h, center_xy=False):
    """box with min corner (x,y,z) unless center_xy"""
    b = cq.Workplane("XY").box(l, w, h, centered=(center_xy, center_xy, False))
    return b.translate((x, y, z))


def text(s, size, x, y, z, angle=0, h=0.04, font="Sans", kind="bold"):
    t = cq.Workplane("XY").text(s, size, h, kind=kind, font=font, halign="center", valign="center")
    return t.rotate((0, 0, 0), (0, 0, 1), angle).translate((x, y, z))


def smd_scatter(parts, region, z, n, rng_seed, avoid=()):
    """small passive components (0402/0603) scattered for realism"""
    rnd = random.Random(rng_seed)
    x0, y0, x1, y1 = region
    placed = 0
    tries = 0
    while placed < n and tries < n * 30:
        tries += 1
        x, y = rnd.uniform(x0, x1), rnd.uniform(y0, y1)
        if any(ax0 - 0.6 < x < ax1 + 0.6 and ay0 - 0.6 < y < ay1 + 0.6 for ax0, ay0, ax1, ay1 in avoid):
            continue
        big = rnd.random() < 0.35
        l, w = (1.6, 0.8) if big else (1.0, 0.5)
        rot = rnd.random() < 0.5
        if rot:
            l, w = w, l
        body = box(x, y, z, l, w, 0.45 if big else 0.35)
        kind = rnd.random()
        col = "brown" if kind < 0.45 else ("chip" if kind < 0.8 else "cream")
        parts.append((f"smd_{rng_seed}_{placed}", body, col))
        placed += 1


def header_pins(parts, name, x0, y0, z, nx, ny, pitch=2.54, h_plastic=2.5, pin_len=8.5, plastic="black"):
    L, W = nx * pitch, ny * pitch
    hb = box(x0, y0, z, L, W, h_plastic)
    parts.append((name + "_body", hb, plastic))
    pins = None
    for i in range(nx):
        for j in range(ny):
            p = box(x0 + pitch * (i + 0.5) - 0.32, y0 + pitch * (j + 0.5) - 0.32, z - 3.0, 0.64, 0.64, pin_len + 3.0)
            pins = p if pins is None else pins.union(p, clean=False)
    parts.append((name + "_pins", pins, "gold"))


def usb_a(parts, name, x, y, z, stacked=True, tongue_cols=("usb3", "black")):
    """USB-A receptacle opening toward -X. (x,y,z)=min corner"""
    L, W = 17.5, 14.7
    H = 15.6 if stacked else 7.0
    shell = box(x, y, z, L, W, H).faces("<X").workplane()
    sh = box(x, y, z, L, W, H)
    n = 2 if stacked else 1
    for k in range(n):
        zc = z + (k + 0.5) * (H / n)
        cut = box(x - 0.1, y + 1.0, zc - 2.75, 15.0, W - 2.0, 5.5)
        sh = sh.cut(cut)
        tongue = box(x + 1.5, y + 2.2, zc - 0.2 - 0.8, 13.0, W - 4.4, 1.6)
        parts.append((f"{name}_tongue{k}", tongue, tongue_cols[k % len(tongue_cols)]))
    sh = sh.edges("|X").fillet(0.4)
    parts.append((name + "_shell", sh, "steel"))


def usb_c(parts, name, x, y, z, along="X", direction=-1):
    """USB-C receptacle (8.94 x 7.35 x 3.26). opening at -X (direction=-1) or -Y."""
    w, l, h = 8.94, 7.35, 3.26
    prof = cq.Workplane("YZ").rect(w, h).extrude(l)
    prof = prof.edges("|X").fillet(1.5)
    hole = cq.Workplane("YZ").rect(w - 0.8, h - 0.8).extrude(l - 0.6).edges("|X").fillet(1.1)
    shell = prof.cut(hole)
    tongue = cq.Workplane("YZ").rect(w - 2.6, 0.7).extrude(l - 1.2)
    if along == "X":
        shell = shell.translate((x, y + w / 2, z + h / 2))
        tongue = tongue.translate((x + 0.9, y + w / 2, z + h / 2))
    else:  # opening toward -Y
        shell = shell.rotate((0, 0, 0), (0, 0, 1), 90).translate((x + w / 2, y, z + h / 2))
        tongue = tongue.rotate((0, 0, 0), (0, 0, 1), 90).translate((x + w / 2, y + 0.9, z + h / 2))
    parts.append((name + "_shell", shell, "steel"))
    parts.append((name + "_tongue", tongue, "black"))


def fpc(parts, name, x, y, z, length, depth=4.2, h=1.2, along="Y", body="plastic_dk", latch="cream"):
    if along == "Y":
        b = box(x, y, z, depth, length, h)
        l = box(x + depth - 1.2, y - 0.6, z + h, 1.4, length + 1.2, 0.5)
    else:
        b = box(x, y, z, length, depth, h)
        l = box(x - 0.6, y + depth - 1.2, z + h, length + 1.2, 1.4, 0.5)
    parts.append((name + "_body", b, body))
    parts.append((name + "_latch", l, latch))


def assemble(parts, name):
    a = cq.Assembly(name=name)
    for n, shp, col in parts:
        if shp is None:
            continue
        a.add(shp, name=n, color=COL[col] if isinstance(col, str) else col)
    return a


# ---------------------------------------------------------------- ORANGE PI 4 PRO
def orange_pi_4_pro():
    P = []
    L, W, T = 89.0, 56.0, 1.6
    holes = [(27.5, 3.5), (85.5, 3.5), (27.5, 52.5), (85.5, 52.5)]
    pcb = cq.Workplane("XY").rect(L, W, centered=False).extrude(T).edges("|Z").fillet(3.0)
    for hx, hy in holes:
        pcb = pcb.cut(cq.Workplane("XY").circle(1.375).extrude(T).translate((hx, hy, 0)))
    P.append(("pcb", pcb, "pcb_blue"))
    for i, (hx, hy) in enumerate(holes):
        for zz in (T, -0.03):
            ring = cq.Workplane("XY").circle(3.0).circle(1.375).extrude(0.03).translate((hx, hy, zz))
            P.append((f"pad{i}_{zz}", ring, "gold"))
    top = T
    # --- left edge I/O (opening to -X)
    rj = box(-2.5, 38.5, top, 21.3, 16.0, 13.5)
    rj = rj.cut(box(-2.6, 41.0, top + 1.0, 8.0, 11.0, 9.0))
    P.append(("rj45_shell", rj, "steel"))
    P.append(("rj45_insert", box(-1.0, 41.2, top + 1.2, 6.0, 10.6, 3.0), "black"))
    for k, cx in enumerate((40.0, 52.0)):
        P.append((f"rj45_led{k}", box(-2.55, cx + 0.5, top + 11.0, 0.2, 2.5, 1.6), "orange" if k else "led"))
    usb_a(P, "usb_a1", -2.5, 21.6, top, stacked=True, tongue_cols=("black", "usb3"))
    usb_a(P, "usb_a2", -2.5, 4.0, top, stacked=True, tongue_cols=("black", "black"))
    # --- top edge (+Y): audio, DSI fpc, HDMI, USB-C power
    jack = box(26.0, 44.0, top, 6.0, 12.0, 5.0)
    P.append(("audio_body", jack, "black"))
    barrel = cq.Workplane("XZ").circle(2.5).extrude(-2.5).translate((29.0, 56.0, top + 2.5))
    barrel = barrel.cut(cq.Workplane("XZ").circle(1.75).extrude(-2.6).translate((29.0, 56.0, top + 2.5)))
    P.append(("audio_barrel", barrel, "black"))
    fpc(P, "dsi", 34.0, 50.5, top, 16.0, depth=4.5, along="X")
    hd = box(52.5, 44.5, top, 15.0, 12.0, 6.2)
    hd = hd.cut(box(53.8, 52.0, top + 0.8, 12.4, 5.0, 4.6))
    P.append(("hdmi_shell", hd, "steel"))
    P.append(("hdmi_tongue", box(55.0, 51.0, top + 2.5, 10.0, 5.5, 1.4), "black"))
    usb_c(P, "usbc_pwr", 72.0, 49.5, top, along="Y")
    # flip to face +Y: reuse by mirroring the last two parts
    for i in (-1, -2):
        n, s, c = P[i]
        P[i] = (n, s.mirror("XZ", (0, 52.0, 0)), c)
    # buttons near top-right
    for k, bx in enumerate((82.5, 86.0)):
        P.append((f"btn{k}_base", box(bx - 1.5, 47.0, top, 3.0, 4.0, 1.5), "steel"))
        P.append((f"btn{k}_cap", box(bx - 0.8, 47.5, top + 1.5, 1.6, 3.0, 0.6), "black"))
    # --- right edge CSI fpc (vertical)
    fpc(P, "csi", 83.5, 16.0, top, 22.0, depth=4.5, along="Y")
    # --- core chips
    soc = box(30.0, 21.0, top, 14.0, 14.0, 1.1)
    P.append(("soc_A733", soc, "chip"))
    P.append(("soc_label", box(31.2, 22.2, top + 1.1, 11.6, 11.6, 0.03), "silver"))
    P.append(("ram_LPDDR5", box(49.0, 22.5, top, 12.5, 13.5, 1.0), "chip"))
    P.append(("pmic", box(65.0, 33.0, top, 7.0, 7.0, 0.9), "chip"))
    P.append(("emmc_ufs", box(47.0, 39.0, top, 8.0, 6.0, 0.9), "chip"))
    wifi = box(70.0, 9.0, top, 12.0, 12.0, 2.0).edges("|Z").fillet(0.5)
    P.append(("wifi6_module", wifi, "silver"))
    P.append(("eth_phy", box(22.0, 36.0, top, 6.0, 6.0, 0.9), "chip"))
    P.append(("usb_hub", box(22.0, 14.0, top, 5.0, 5.0, 0.9), "chip"))
    for k, (ix, iy) in enumerate(((60.0, 40.0), (64.5, 40.0), (69.0, 40.0))):
        ind = box(ix, iy, top, 4.0, 4.0, 2.0).edges("|Z").fillet(0.6)
        P.append((f"inductor{k}", ind, "ind"))
    # GPIO 40 pin (bottom edge, between holes)
    header_pins(P, "gpio40", 31.1, 1.0, top, 20, 2)
    # fan header + PoE header
    P.append(("fan_hdr", box(20.0, 1.5, top, 5.0, 4.0, 4.5), "white"))
    header_pins(P, "poe4", 71.0, 25.0, top, 2, 2)
    # LEDs
    P.append(("led_pwr", box(80.0, 42.0, top, 1.6, 0.8, 0.5), "red_glass"))
    P.append(("led_sts", box(80.0, 40.0, top, 1.6, 0.8, 0.5), C(0.1, 0.8, 0.2)))
    # mic
    P.append(("mic", box(76.0, 44.0, top, 2.8, 1.8, 1.0), "steel"))
    avoid = [(-3, 3, 20, 55), (30, 21, 44, 35), (49, 22.5, 61.5, 36), (65, 33, 72, 40), (47, 39, 55, 45),
             (70, 9, 82, 21), (22, 36, 28, 42), (22, 14, 27, 19), (60, 40, 73, 44), (31, 1, 82, 6.2),
             (26, 44, 32, 56), (34, 50, 50, 56), (52, 44, 68, 56), (72, 47, 81, 56), (80, 46, 89, 52),
             (83, 15, 89, 39), (71, 25, 76.5, 30.5), (20, 1.5, 25, 5.5), (76, 40, 82, 46)]
    smd_scatter(P, (19, 7, 87, 50), top, 140, 11, avoid)
    # silkscreen
    P.append(("silk_logo", text("Orange Pi", 4.0, 37.0, 16.0, top, h=0.03, kind="bold"), "text"))
    P.append(("silk_model", text("OPi 4 Pro V1.2", 2.0, 62.0, 16.0, top, h=0.03), "text"))
    P.append(("silk_gpio", text("GPIO", 1.6, 29.0, 7.6, top, h=0.03), "text"))
    P.append(("silk_soc", text("A733", 2.2, 37.0, 30.0, top + 1.13, h=0.02), "chip"))
    # bottom side: M.2 M-key slot + microSD + 2nd CSI
    m2 = box(30.0, 18.0, -2.8, 22.0, 5.8, 2.8)
    P.append(("m2_slot", m2, "black"))
    P.append(("m2_standoff", cq.Workplane("XY").circle(2.0).extrude(-3.0).translate((80.0, 21.0, 0)), "steel"))
    P.append(("microsd", box(70.0, 40.0, -1.5, 13.5, 11.0, 1.5), "steel"))
    fpc(P, "csi4_bot", 6.0, 38.0, -1.2, 18.0, depth=4.5, along="X", body="plastic_dk")
    P.append(("bot_ram2", box(49.0, 22.5, -1.0, 12.5, 13.5, 1.0), "chip"))
    return P


# ---------------------------------------------------------------- WT9932P4-TINY (ESP32-P4)
def esp32_p4_tiny(L=69.0, W=28.6, n=27, row_inset=0.8, usb_off=(5.49, -6.71), with_pins=False):
    """WT9932P4-TINY. Furos: 2 fileiras de n, passo 2,54, afastadas W-2*row_inset (27,0 mm no footprint Holodex).
    Origem: canto inferior esquerdo; USB-C na borda -X."""
    P = []
    T = 1.6
    pitch = 2.54
    x0 = (L - (n - 1) * pitch) / 2
    pcb = cq.Workplane("XY").rect(L, W, centered=False).extrude(T).edges("|Z").fillet(0.8)
    rows = (row_inset, W - row_inset)
    pts = [(x0 + i * pitch, y) for y in rows for i in range(n)]
    pcb = pcb.cut(cq.Workplane("XY").pushPoints(pts).circle(0.5).extrude(T))
    P.append(("pcb", pcb, "pcb_black"))
    pads = None
    for zz in (T, -0.03):
        for (px, py) in pts:
            r = cq.Workplane("XY").circle(0.75).circle(0.5).extrude(0.03).translate((px, py, zz))
            pads = r if pads is None else pads.union(r, clean=False)
    P.append(("th_pads", pads, "gold"))
    top = T
    cy = W / 2
    mx, my = 26.5, cy - 10.0
    P.append(("module_pcb", box(mx, my, top, 25.0, 20.0, 0.8), "pcb_black"))
    shield = box(mx + 0.9, my + 0.9, top + 0.8, 23.2, 18.2, 1.6).edges("|Z").fillet(0.4)
    P.append(("module_shield", shield, "silver"))
    castel = None
    for i in range(24):
        for yy in (my - 0.05, my + 20.0 - 0.45):
            c = box(mx + 0.6 + i * 1.0, yy, top, 0.5, 0.5, 0.85)
            castel = c if castel is None else castel.union(c, clean=False)
    for i in range(19):
        for xx in (mx - 0.05, mx + 25.0 - 0.45):
            castel = castel.union(box(xx, my + 0.6 + i * 1.0, top, 0.5, 0.5, 0.85), clean=False)
    P.append(("module_castell", castel, "gold"))
    P.append(("mod_txt1", text("WT0132P4-A1", 2.2, mx + 12.5, my + 15.0, top + 2.4, h=0.02), "chip"))
    P.append(("mod_txt2", text("Wireless-Tag", 1.9, mx + 13.5, my + 6.6, top + 2.4, h=0.02), "chip"))
    P.append(("mod_txt3", text("N16R32", 1.9, mx + 9.0, my + 3.2, top + 2.4, h=0.02), "chip"))
    P.append(("mod_logo", cq.Workplane("XY").ellipse(4.2, 1.9).extrude(0.02).translate((mx + 12.5, my + 10.7, top + 2.4)), "chip"))
    usb_c(P, "usbc_hs", -1.0, cy + usb_off[0] - 4.47, top)
    usb_c(P, "usbc_fs", -1.0, cy + usb_off[1] - 4.47, top)
    for k, by in enumerate((cy + 4.5, cy - 8.0)):
        P.append((f"btn{k}_base", box(11.0, by, top, 3.6, 3.0, 1.4), "steel"))
        P.append((f"btn{k}_cap", cq.Workplane("XY").circle(0.9).extrude(0.6).translate((12.8, by + 1.5, top + 1.4)), "white"))
    P.append(("rgb_led", box(16.0, cy - 2.5, top, 3.5, 3.5, 1.4), "white"))
    P.append(("rgb_led_win", cq.Workplane("XY").circle(1.2).extrude(0.05).translate((17.75, cy - 0.75, top + 1.4)), C(0.9, 0.85, 0.6)))
    P.append(("inductor_2R2", box(20.0, cy + 5.0, top, 4.0, 4.0, 2.0).edges("|Z").fillet(0.5), "ind"))
    P.append(("ldo", box(19.0, cy - 9.0, top, 4.5, 3.0, 1.2), "chip"))
    fpc(P, "csi", 55.0, cy - 9.3, top, 18.5, depth=5.0, h=1.2, along="Y", body="plastic_dk", latch="black")
    fpc(P, "dsi", 61.5, cy - 10.0, top, 20.0, depth=5.5, h=2.0, along="Y", body="white", latch="white")
    avoid = [(-1, cy - 11, 7, cy + 11), (11, cy - 8.5, 15, cy + 8), (16, cy - 3, 19.6, cy + 1.2), (20, cy + 5, 24, cy + 9),
             (19, cy - 9, 23.5, cy - 6), (26, my - 0.5, 52, my + 20.5), (55, cy - 11, 68, cy + 11)]
    smd_scatter(P, (7.5, 3.0, 25.5, W - 3.0), top, 30, 22, avoid)
    P.append(("silk_reset", text("RESET", 1.0, 12.8, cy + 8.6, top, h=0.03), "text"))
    P.append(("silk_boot", text("BOOT", 1.0, 12.8, cy - 9.0, top, h=0.03), "text"))
    if with_pins:  # barras macho soldadas por baixo (para encaixar em soquete fêmea)
        for j, y in enumerate(rows):
            P.append((f"male_hdr{j}_body", box(x0 - 1.27, y - 1.27, -2.5, n * pitch, 2.54, 2.5), "black"))
            pins = None
            for i in range(n):
                p = box(x0 + i * pitch - 0.32, y - 0.32, -8.5, 0.64, 0.64, 8.5 + T + 1.5)
                pins = p if pins is None else pins.union(p, clean=False)
            P.append((f"male_hdr{j}_pins", pins, "gold"))
    return P


# ---------------------------------------------------------------- ORBBEC ASTRA PRO
def orbbec_astra_pro():
    P = []
    BL, BD, BH = 165.0, 38.0, 30.0
    z0 = 18.0  # body bottom (stand height)
    body = cq.Workplane("XY").box(BL, BD, BH, centered=(True, True, False))
    body = body.edges("|Z").fillet(14.0).edges(">Z or <Z").fillet(5.0)
    body = body.translate((0, 0, z0))
    # recess on front for glossy panel
    P.append(("body", body, "plastic_dk"))
    front_y = -BD / 2
    panel = cq.Workplane("XZ").rect(140.0, 22.0).extrude(0.8).edges("|Y").fillet(10.0)
    panel = panel.translate((0, front_y + 0.5, z0 + BH / 2))
    P.append(("front_panel_glossy", panel, C(0.01, 0.01, 0.012)))
    fy = front_y - 0.3
    zc = z0 + BH / 2

    def lens(name, x, r_outer, r_glass, glass_col):
        ring = cq.Workplane("XZ").circle(r_outer).circle(r_glass).extrude(0.9).translate((x, fy + 0.3, zc))
        g = cq.Workplane("XZ").circle(r_glass).extrude(0.4).translate((x, fy + 0.6, zc))
        P.append((name + "_ring", ring, "steel"))
        P.append((name + "_glass", g, glass_col))

    lens("ir_projector", -37.5, 5.0, 3.6, "red_glass")
    lens("ir_camera", 37.5, 5.0, 3.4, "glass")
    lens("rgb_camera", 15.0, 4.2, 2.8, C(0.12, 0.14, 0.25))
    # status LED + mics (row of holes left side)
    P.append(("status_led", cq.Workplane("XZ").circle(0.8).extrude(0.4).translate((-15.0, fy + 0.5, zc)), C(0.1, 0.6, 1.0)))
    mic = None
    for k in range(6):
        h = cq.Workplane("XZ").circle(0.45).extrude(0.3).translate((-62.0 + k * 1.6, fy + 0.5, zc))
        mic = h if mic is None else mic.union(h)
    P.append(("mic_grill_L", mic, "steel"))
    mic2 = mic.mirror("YZ")
    P.append(("mic_grill_R", mic2, "steel"))
    # stand: hinge neck + foot
    neck = cq.Workplane("XY").box(34.0, 16.0, 9.0, centered=(True, True, False)).edges("|Y").fillet(3.0).translate((0, 2.0, z0 - 7.0))
    P.append(("hinge_neck", neck, "black"))
    hinge = cq.Workplane("YZ").circle(3.0).extrude(38.0).translate((-19.0, 2.0, z0 - 6.0))
    P.append(("hinge_pin", hinge, "plastic_dk"))
    foot = cq.Workplane("XY").box(84.0, 44.0, 10.0, centered=(True, True, False)).edges("|Z").fillet(10.0)
    foot = foot.edges(">Z").fillet(3.0)
    P.append(("foot", foot, "black"))
    P.append(("foot_pad", cq.Workplane("XY").box(80.0, 40.0, 0.6, centered=(True, True, False)).edges("|Z").fillet(9.0).translate((0, 0, -0.6)), "rubber"))
    # M6 insert bottom
    P.append(("m6_insert", cq.Workplane("XY").circle(4.0).circle(3.0).extrude(0.05).translate((0, 0, -0.65)), "steel"))
    logo = text("ORBBEC", 5.0, 0, -22.05, 5.0, angle=0, h=0.3, kind="regular")
    logo = logo.rotate((0, -22.05, 5.0), (1, -22.05, 5.0), 90)
    P.append(("foot_logo", logo, "text"))
    # USB cable exit on back + cable stub
    gland = cq.Workplane("XZ").circle(3.0).extrude(-6.0).translate((60.0, BD / 2 - 1.0, zc))
    P.append(("cable_gland", gland, "black"))
    cable = cq.Workplane("XZ").circle(2.0).extrude(-40.0).translate((60.0, BD / 2 + 5.0, zc))
    P.append(("usb_cable", cable, "black"))
    return P


# ---------------------------------------------------------------- MECANUM WHEEL 80 mm
def mecanum_wheel(D=80.0, Wd=38.0, n=10, bore=6.0, hand=1):
    P = []
    R = D / 2
    rmax = 7.5          # roller max radius
    rl = 38.0           # roller length
    rc = R - rmax       # roller axis distance
    ang = math.radians(45)
    # roller profile: barrel whose arc approximates the wheel envelope
    half = rl / 2
    rend = 4.0
    pts = []
    N = 24
    for i in range(N + 1):
        t = -half + rl * i / N
        r = rend + (rmax - rend) * (1 - (t / half) ** 2)
        pts.append((r, t))
    prof = cq.Workplane("XZ").polyline([(0, -half)] + pts + [(0, half)]).close()
    roller = prof.revolve(360, (0, 0, 0), (0, 1, 0))  # axis along Z (XZ workplane local Y = global Z)
    rb = rend + (rmax - rend) * (1 - ((half - 3.5) / half) ** 2) + 0.15
    collar = (cq.Workplane("XY").circle(rb).circle(rb - 0.6).extrude(0.9).translate((0, 0, half - 4.0))
              .union(cq.Workplane("XY").circle(rb).circle(rb - 0.6).extrude(0.9).translate((0, 0, -half + 3.1))))
    rollers, collars = None, None
    for k in range(n):
        th = 2 * math.pi * k / n
        # orientation: roller axis = tangent*cos45 + z*sin45
        rr = roller.rotate((0, 0, 0), (1, 0, 0), hand * 45).translate((rc, 0, 0)).rotate((0, 0, 0), (0, 0, 1), math.degrees(th))
        cc = collar.rotate((0, 0, 0), (1, 0, 0), hand * 45).translate((rc, 0, 0)).rotate((0, 0, 0), (0, 0, 1), math.degrees(th))
        P.append((f"roller{k}", rr, "black"))
        collars = cc if collars is None else collars.union(cc)
    P.append(("roller_collars", collars, "silver"))
    # side plates (black, scalloped lugs holding roller ends)
    zp = half * math.sin(ang) + 1.0
    for side, sgn in (("outer", 1), ("inner", -1)):
        plate = cq.Workplane("XY").circle(rc - 1.5).circle(bore / 2 + 4).extrude(2.6).translate((0, 0, sgn * zp - 1.3))
        rl_end = math.hypot(rc, half * math.sin(ang))
        lug = (cq.Workplane("XY").center((rl_end + rc) / 2 - 4, 0).rect(rl_end - rc + 8, 7.0).extrude(2.6)
               .edges("|Z").fillet(2.0).translate((0, 0, sgn * zp - 1.3)))
        for k in range(n):
            th = 2 * math.pi * k / n + math.atan2(-sgn * hand * half * math.sin(ang), rc)
            plate = plate.union(lug.rotate((0, 0, 0), (0, 0, 1), math.degrees(th)))
        P.append((f"plate_{side}", plate, "black"))
    # aluminium hub insert with turbine vanes (outer face)
    zf = zp + 1.3
    hub = cq.Workplane("XY").circle(R * 0.52).circle(R * 0.52 - 2.0).extrude(3.0).translate((0, 0, zf - 1.0))
    disc = cq.Workplane("XY").circle(R * 0.50).extrude(1.0).translate((0, 0, zf - 1.5))
    hub = hub.union(disc)
    for k in range(8):
        vane = (cq.Workplane("XY").center(R * 0.30, 0).rect(R * 0.42, 1.6).extrude(2.2)
                .rotate((R * 0.30, 0, 0), (R * 0.30, 0, 1), 28)
                .translate((0, 0, zf - 0.5)).rotate((0, 0, 0), (0, 0, 1), k * 45))
        hub = hub.union(vane)
    boss = cq.Workplane("XY").circle(6.0).extrude(4.0).translate((0, 0, zf - 1.5))
    hub = hub.union(boss).cut(cq.Workplane("XY").circle(bore / 2).extrude(40).translate((0, 0, -20)))
    for k in range(6):
        hub = hub.cut(cq.Workplane("XY").circle(0.9).extrude(10).translate((R * 0.44 * math.cos(k * math.pi / 3 + 0.3), R * 0.44 * math.sin(k * math.pi / 3 + 0.3), zf - 3)))
    P.append(("hub_alu", hub, "alu"))
    # inner hub core + clamp coupling (6 mm, M3 clamp)
    core = cq.Workplane("XY").circle(10.0).circle(bore / 2).extrude(2 * zp).translate((0, 0, -zp))
    P.append(("hub_core", core, "black"))
    cp = cq.Workplane("XY").circle(9.0).circle(bore / 2).extrude(12.0).translate((0, 0, -zp - 13.0))
    cp = cp.cut(box(-0.5, 0, -zp - 13.5, 1.0, 10.0, 13.0))
    cp = cp.cut(cq.Workplane("YZ").circle(1.6).extrude(20).translate((-10, 5.5, -zp - 7.0)))
    P.append(("clamp_coupling", cp, "alu"))
    screw = cq.Workplane("YZ").circle(1.5).extrude(16).translate((-8, 5.5, -zp - 7.0))
    head = cq.Workplane("YZ").circle(2.7).extrude(3.0).translate((-9.6, 5.5, -zp - 7.0))
    P.append(("clamp_screw", screw.union(head), "steel"))
    return P


def mecanum_wheel_125(D=125.0, Wd=52.0, n=14, bore=6.0, hand=1):
    """Roda mecanum metálica 125 mm do anúncio: placas pretas brilhantes com ressaltos facetados,
    calota de alumínio com aletas em espiral e anel de parafusos, cubo canelado com parafuso de topo (6 mm)."""
    P = []
    R = D / 2
    rmax, rend = 10.0, 5.5
    rl = 54.0
    rc = R - rmax
    ang = math.radians(45)
    half = rl / 2
    N = 28
    pts = [(rend + (rmax - rend) * (1 - ((-half + rl * i / N) / half) ** 2), -half + rl * i / N) for i in range(N + 1)]
    roller = cq.Workplane("XZ").polyline([(0, -half)] + pts + [(0, half)]).close().revolve(360, (0, 0, 0), (0, 1, 0))
    # anéis claros perto das pontas (como na foto)
    def rr_at(t):
        return rend + (rmax - rend) * (1 - (t / half) ** 2)
    rings = None
    for t in (half - 4.5, -half + 3.7):
        rb = rr_at(t) + 0.15
        ring = cq.Workplane("XY").circle(rb).circle(rb - 0.8).extrude(0.8).translate((0, 0, t))
        rings = ring if rings is None else rings.union(ring)
    allr = None
    for k in range(n):
        th = 360.0 * k / n
        r_k = roller.rotate((0, 0, 0), (1, 0, 0), hand * 45).translate((rc, 0, 0)).rotate((0, 0, 0), (0, 0, 1), th)
        g_k = rings.rotate((0, 0, 0), (1, 0, 0), hand * 45).translate((rc, 0, 0)).rotate((0, 0, 0), (0, 0, 1), th)
        P.append((f"roller{k:02d}", r_k, "black"))
        allr = g_k if allr is None else allr.union(g_k)
    P.append(("roller_rings", allr, "white"))
    # placas laterais pretas com ressaltos facetados sobre a ponta de cada rolete
    zend = half * math.sin(ang)
    r_end = math.hypot(rc, zend)
    for side, sgn in (("outer", 1), ("inner", -1)):
        z_in = sgn * (zend - 3.0)
        z_out = sgn * (zend + 6.0)
        zlo, zhi = min(z_in, z_out), max(z_in, z_out)
        disc = cq.Workplane("XY").circle(R - 16.0).extrude(4.0).translate((0, 0, (zhi - 4.0) if sgn > 0 else zlo))
        lug_len = r_end + 4.0 - (R - 26.0)
        lug = (cq.Workplane("XY").box(lug_len, 17.0, zhi - zlo, centered=(False, True, False))
               .edges(">X").chamfer(3.0)
               .faces(">Z" if sgn > 0 else "<Z").edges("|X").chamfer(3.5)
               .translate((R - 26.0, 0, zlo)))
        plate = disc
        for k in range(n):
            th = 2 * math.pi * k / n + math.atan2(-sgn * hand * zend, rc)
            plate = plate.union(lug.rotate((0, 0, 0), (0, 0, 1), math.degrees(th)))
        # furo de acesso no ressalto (visto no lado interno da foto)
        if sgn < 0:
            for k in range(n):
                th = 2 * math.pi * k / n + math.atan2(-sgn * hand * zend, rc)
                hcut = cq.Workplane("XY").circle(3.2).extrude(30).translate((R - 12.0, 0, zlo - 5)).rotate((0, 0, 0), (0, 0, 1), math.degrees(th))
                plate = plate.cut(hcut)
        plate = plate.cut(cq.Workplane("XY").circle(bore / 2).extrude(200).translate((0, 0, -100)))
        P.append((f"plate_{side}", plate, "black"))
    zf = zend + 6.0  # face externa
    # calota de alumínio (lado externo)
    Rc = R * 0.58
    cap = cq.Workplane("XY").circle(Rc).extrude(1.6).translate((0, 0, zf))
    rim = cq.Workplane("XY").circle(Rc).circle(Rc - 4.0).extrude(2.6).translate((0, 0, zf + 1.6))
    rim = rim.edges(">Z").fillet(0.8)
    cap = cap.union(rim)
    # furinhos (perfuração) no disco
    rnd = random.Random(3)
    holes = []
    for i in range(70):
        rr = rnd.uniform(12.0, Rc - 6.0); aa = rnd.uniform(0, 2 * math.pi)
        holes.append((rr * math.cos(aa), rr * math.sin(aa)))
    cap = cap.cut(cq.Workplane("XY").pushPoints(holes).circle(0.55).extrude(3).translate((0, 0, zf - 0.5)))
    P.append(("cap_alu", cap, "alu"))
    # aletas em espiral (turbina) — 7 lâminas curvas feitas de segmentos
    blades = None
    nb, segs = 7, 7
    for b in range(nb):
        a0 = 2 * math.pi * b / nb
        for s in range(segs):
            t0, t1 = s / segs, (s + 1) / segs
            def pt(t):
                r = 9.0 + (Rc - 13.0) * t
                a = a0 + 1.35 * t
                return r * math.cos(a), r * math.sin(a)
            (x0, y0), (x1, y1) = pt(t0), pt(t1)
            L = math.hypot(x1 - x0, y1 - y0) + 0.8
            h = 1.2 + 2.6 * (1 - abs(2 * ((t0 + t1) / 2) - 1))
            seg = (cq.Workplane("XY").box(L, 2.4, h, centered=(True, True, False))
                   .rotate((0, 0, 0), (0, 0, 1), math.degrees(math.atan2(y1 - y0, x1 - x0)))
                   .translate(((x0 + x1) / 2, (y0 + y1) / 2, zf + 1.6)))
            blades = seg if blades is None else blades.union(seg)
    P.append(("cap_blades", blades, "alu"))
    # anel de parafusos na borda da calota
    screws = None
    for i in range(24):
        a = 2 * math.pi * i / 24
        sc = cq.Workplane("XY").sphere(0.9).translate(((Rc - 2.0) * math.cos(a), (Rc - 2.0) * math.sin(a), zf + 4.2))
        screws = sc if screws is None else screws.union(sc)
    P.append(("cap_screws", screws, "steel"))
    # cubo central do lado externo
    boss = cq.Workplane("XY").circle(7.5).circle(bore / 2).extrude(5.0).translate((0, 0, zf + 1.0)).edges(">Z").fillet(1.0)
    P.append(("cap_boss", boss, "alu"))
    bolts = None
    for i in range(4):
        a = math.pi / 4 + i * math.pi / 2
        bh = cq.Workplane("XY").circle(1.6).extrude(1.2).translate((11.5 * math.cos(a), 11.5 * math.sin(a), zf + 1.6))
        bolts = bh if bolts is None else bolts.union(bh)
    P.append(("cap_bolts", bolts, "steel"))
    # lado interno: cubo canelado preto + parafuso de topo M3
    zi = -(zend + 6.0)
    hub = cq.Workplane("XY").circle(12.0).extrude(12.0).translate((0, 0, zi - 12.0))
    for k in range(10):
        a = 360.0 * k / 10
        hub = hub.cut(cq.Workplane("XY").box(3.0, 2.0, 9.0, centered=(True, True, False)).translate((12.0, 0, zi - 12.5)).rotate((0, 0, 0), (0, 0, 1), a))
    hub = hub.edges("<Z").chamfer(1.0)
    hub = hub.cut(cq.Workplane("XY").circle(bore / 2).extrude(40).translate((0, 0, zi - 20)))
    hub = hub.cut(cq.Workplane("YZ").circle(1.5).extrude(14).translate((0, 0, zi - 6.0)))
    P.append(("hub_inner", hub, "black"))
    ss = cq.Workplane("YZ").circle(1.45).extrude(4.0).translate((8.2, 0, zi - 6.0))
    ss = ss.cut(cq.Workplane("YZ").polygon(6, 1.6).extrude(1.5).translate((10.8, 0, zi - 6.0)))
    P.append(("top_screw_M3", ss, "steel"))
    return P


# ---------------------------------------------------------------- HOLODEX CARRIER (Gerber) MONTADA
HX0, HY0 = 54.483, 47.371          # origem da placa no Gerber
HL, HW = 167.64 - HX0, 108.458 - HY0


def _g(x, y):
    return x - HX0, y - HY0


def jst(P, name, pins, pitch, y, silk=None, h=7.0, col="white"):
    xs = [p for p in pins]
    xc = sum(xs) / len(xs)
    n = len(xs)
    Lb = pitch * (n - 1) + 4.9
    Db = 5.75
    if silk:
        yc = (silk[0] + silk[1]) / 2
    else:
        yc = y
    x, yy = _g(xc, yc)
    _, py = _g(0, y)
    b = cq.Workplane("XY").box(Lb, Db, h, centered=(True, True, False)).translate((x, yy, 1.6))
    # cavidades dos pinos (abertas em cima)
    for p in xs:
        px, _ = _g(p, 0)
        b = b.cut(cq.Workplane("XY").box(1.6, 1.6, h - 1.0, centered=(True, True, False)).translate((px, py, 1.6 + 1.0)))
    # trava/rasgos laterais
    b = b.cut(cq.Workplane("XY").box(Lb - 2.0, 1.0, h - 2.5, centered=(True, True, False)).translate((x, yy + Db / 2 - 0.3, 1.6 + 2.5)))
    P.append((name + "_body", b, col))
    pins_ = None
    for p in xs:
        px, _ = _g(p, 0)
        pp = box(px - 0.32, py - 0.32, -3.0, 0.64, 0.64, 3.0 + 1.6 + h - 1.5)
        pins_ = pp if pins_ is None else pins_.union(pp, clean=False)
    P.append((name + "_pins", pins_, "gold"))


def female_header(P, name, x_first, y, n, pitch=2.54, h=8.5):
    x, yy = _g(x_first, y)
    b = box(x - 1.27, yy - 1.27, 1.6, n * pitch, 2.54, h)
    b = b.cut(cq.Workplane("XY").pushPoints([(x + i * pitch, yy) for i in range(n)]).rect(1.0, 1.0).extrude(h).translate((0, 0, 1.6 + 1.0)))
    P.append((name, b, "black"))


def tca9548a_module():
    """Breakout TCA9548A (2 x 12 pinos, fileiras a 17,78 mm). Origem: centro do pino 1."""
    P = []
    L, W, T = 33.0, 22.0, 1.6
    xs = [i * 2.54 for i in range(12)]
    ox, oy = -(L - 11 * 2.54) / 2, -(W - 17.78) / 2
    pcb = box(ox, oy, 0, L, W, T).edges("|Z").fillet(1.0)
    pts = [(x, y) for y in (0, 17.78) for x in xs]
    pcb = pcb.cut(cq.Workplane("XY").pushPoints(pts).circle(0.5).extrude(T))
    pcb = pcb.cut(cq.Workplane("XY").pushPoints([(ox + 2.5, oy + W / 2), (ox + L - 2.5, oy + W / 2)]).circle(1.5).extrude(T))
    P.append(("pcb", pcb, C(0.20, 0.10, 0.45)))
    pads = None
    for (px, py) in pts:
        r = cq.Workplane("XY").circle(0.85).circle(0.5).extrude(0.03).translate((px, py, T))
        pads = r if pads is None else pads.union(r, clean=False)
    P.append(("pads", pads, "gold"))
    P.append(("tca9548a", box(11 * 1.27 - 4.0, 8.89 - 2.25, T, 8.0, 4.5, 1.1), "chip"))
    for k in range(6):
        P.append((f"r{k}", box(2.0 + k * 3.6, 12.5, T, 1.6, 0.8, 0.45), "chip" if k % 2 else "brown"))
    P.append(("silk", text("TCA9548A", 1.8, 11 * 1.27, 4.0, T, h=0.03), "text"))
    for j, y in enumerate((0, 17.78)):
        P.append((f"male{j}_body", box(-1.27, y - 1.27, -2.5, 12 * 2.54, 2.54, 2.5), "black"))
        pins = None
        for x in xs:
            p = box(x - 0.32, y - 0.32, -8.5, 0.64, 0.64, 8.5 + T + 1.5)
            pins = p if pins is None else pins.union(p, clean=False)
        P.append((f"male{j}_pins", pins, "gold"))
    return P


def holodex_carrier():
    P = []
    T = 1.6
    pcb = cq.Workplane("XY").rect(HL, HW, centered=False).extrude(T)
    import re as _re
    drills = []
    for fn, d in (("Drill_PTH_Through.DRL", None), ("Drill_NPTH_Through.DRL", None)):
        tools, cur = {}, None
        for l in open(os.path.join(GERBER_DIR, fn)):
            l = l.strip()
            m = _re.match(r"T(\d+)C([\d.]+)", l)
            if m:
                tools[m.group(1)] = float(m.group(2)); continue
            m = _re.match(r"T(\d+)$", l)
            if m:
                cur = m.group(1); continue
            m = _re.match(r"X(\d+)Y(\d+)", l)
            if m:
                drills.append((int(m.group(1)) / 1000, int(m.group(2)) / 1000, tools[cur]))
    for (x, y, dd) in drills:
        gx, gy = _g(x, y)
        pcb = pcb.cut(cq.Workplane("XY").circle(dd / 2).extrude(T).translate((gx, gy, 0)))
    P.append(("pcb", pcb, C(0.09, 0.36, 0.19)))
    # conectores (posições dos furos do Gerber)
    jst(P, "VIN1", [62.484, 65.024], 2.54, 102.997, (100.27, 106.05))
    jst(P, "DXL", [67.965, 70.397, 72.859], 2.46, 103.81, (100.27, 106.05))
    for nm, x0 in (("MUX_4", 76.327), ("MUX_3", 87.757), ("MUX_2", 99.314), ("UART_2", 126.619), ("UART_1", 153.416)):
        jst(P, nm, [x0 + i * 2.54 for i in range(4)], 2.54, 103.045, (100.0, 106.05))
    jst(P, "FR1", [110.402, 112.864, 115.296], 2.46, 102.5, (100.27, 106.05))
    jst(P, "BR1", [118.276, 120.738, 123.17], 2.46, 102.5, (100.27, 106.05))
    jst(P, "SPI1", [137.641 + i * 2.5 for i in range(6)], 2.5, 103.485, (100.26, 105.16))
    for nm, x0 in (("MUX_1", 60.833), ("ENCODER_1", 72.309), ("ENCODER_2", 83.784), ("ENCODER_3", 95.258),
                   ("ENCODER_4", 106.733), ("ADC", 118.182), ("I2C", 129.657)):
        jst(P, nm, [x0 + i * 2.54 for i in range(4)], 2.54, 52.98, (49.96, 56.01))
    jst(P, "FL", [148.19, 150.622, 153.084], 2.46, 53.65, (50.11, 55.88))
    jst(P, "BL", [156.103, 158.535, 160.997], 2.46, 53.6, (50.06, 55.84))
    # GPIO 2x3 macho
    gx, gy = _g(140.399, 50.975)
    P.append(("GPIO_body", box(gx - 1.27, gy - 1.27, T, 3 * 2.54, 2 * 2.54, 2.5), "black"))
    pins = None
    for i in range(3):
        for j in range(2):
            p = box(gx + i * 2.54 - 0.32, gy + j * 2.54 - 0.32, -3.0, 0.64, 0.64, 3 + T + 8.5)
            pins = p if pins is None else pins.union(p, clean=False)
    P.append(("GPIO_pins", pins, "gold"))
    # SMD
    for nm, x, y, l, w, h, col in (("R1", 117.72, 59.56, 1.6, 0.8, 0.45, "chip"), ("C1", 117.6, 57.785, 1.6, 0.8, 0.8, "cream"),
                                   ("R4", 127.25, 61.72, 1.6, 0.8, 0.45, "chip"), ("C4", 127.25, 58.93, 1.6, 0.8, 0.8, "cream"),
                                   ("D1", 122.68, 59.563, 2.6, 1.4, 1.0, "chip"), ("D4", 132.2, 59.182, 2.6, 1.4, 1.0, "chip")):
        gx, gy = _g(x, y)
        P.append((nm, box(gx - l / 2, gy - w / 2, T, l, w, h), col))
        if nm.startswith("D"):
            P.append((nm + "_band", box(gx - l / 2 + 0.3, gy - w / 2 - 0.01, T + h, 0.4, w + 0.02, 0.02), "text"))
    # soquetes fêmea + ESP32-P4 TINY (U1) e TCA9548A (U2)
    female_header(P, "U1_sock_a", 97.578, 66.406, 27)
    female_header(P, "U1_sock_b", 97.578, 93.406, 27)
    female_header(P, "U2_sock_a", 61.849, 71.247, 12)
    female_header(P, "U2_sock_b", 61.849, 89.027, 12)
    zmod = T + 8.5 + 2.5
    tiny = esp32_p4_tiny(with_pins=True)
    # pino 1 do TINY local: (x0, 0.8); gira 180° e encaixa com fileiras 66.406/93.406, x de 97.578..163.618
    Lt, Wt = 69.0, 28.6
    x0t = (Lt - 26 * 2.54) / 2
    for nmp, shp, col in tiny:
        s2 = shp.rotate((0, 0, 0), (0, 0, 1), 180).translate((Lt, Wt, 0))  # agora USB em +X
        gx, gy = _g(97.578, 66.406)
        s2 = s2.translate((gx - (Lt - x0t - 26 * 2.54), gy - 0.8, zmod))
        P.append(("U1_" + nmp, s2, col))
    gx, gy = _g(61.849, 71.247)
    for nmp, shp, col in tca9548a_module():
        P.append(("U2_" + nmp, shp.translate((gx, gy, zmod)), col))
    return P

GERBER_DIR = os.environ.get("GERBER_DIR", os.path.join(os.path.dirname(os.path.abspath(__file__)), "gerber_holodex"))

MODELS = {
    "orange_pi_4_pro": orange_pi_4_pro,
    "esp32_p4_wt9932p4_tiny": esp32_p4_tiny,
    "orbbec_astra_pro": orbbec_astra_pro,
    "mecanum_wheel_80mm": mecanum_wheel,
    "mecanum_wheel_125mm": mecanum_wheel_125,
    "holodex_carrier_montada": holodex_carrier,
}

if __name__ == "__main__":
    which = sys.argv[2:] or list(MODELS)
    for name in which:
        parts = MODELS[name]()
        a = assemble(parts, name)
        a.save(os.path.join(OUT, name + ".step"))
        a.save(os.path.join(OUT, name + ".glb"), tolerance=0.02, angularTolerance=0.15)
        comp = a.toCompound()
        cq.exporters.export(comp, os.path.join(OUT, name + ".stl"), tolerance=0.03, angularTolerance=0.15)
        bb = comp.BoundingBox()
        print(name, len(parts), "parts  bbox %.1f x %.1f x %.1f" % (bb.xlen, bb.ylen, bb.zlen), flush=True)
