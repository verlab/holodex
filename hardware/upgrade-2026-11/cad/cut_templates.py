"""Moldes de corte das chapas de ACM: DXF (mm, 1:1) + PDF 1:1 por chapa + PNG para o relatório."""
import sys, os, math, json
import numpy as np
sys.argv = [sys.argv[0], "."] + sys.argv[1:]
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import upgrade as U
import cadquery as cq
import ezdxf
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages

OUT = os.environ.get("ACM_OUT", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "acm_cut"))
os.makedirs(OUT, exist_ok=True)

def get(fn, name):
    for n, s, c in fn():
        if n == name:
            return s.val() if len(s.vals()) == 1 else cq.Compound.makeCompound(s.vals())
    raise KeyError(name)

lid = U.top_screwed_and_bottom()
lat = U.side_panels()
frt = U.front_and_button()
def pick(parts, name):
    for n, s, c in parts:
        if n == name:
            return s.val()
PANELS = [
    # nome, sólido, eixo normal ('x','y','z'), função (x,y,z)->(u,v) vista externa, descrição
    ("ACM_superior", pick(lid, "ACM_superior_3mm"), "z", lambda p: (p.x, p.y), "Chapa superior aparafusada — vista de cima (X para a frente →)"),
    ("ACM_inferior", pick(lid, "ACM_inferior_3mm"), "z", lambda p: (p.x, p.y), "Chapa inferior — vista de cima (X para a frente →)"),
    ("ACM_lateral_direita", pick(lat, "ACM_lateral_direita_3mm"), "y", lambda p: (p.x, p.z), "Lateral direita — vista externa (frente →)"),
    ("ACM_lateral_esquerda", pick(lat, "ACM_lateral_esquerda_3mm"), "y", lambda p: (-p.x, p.z), "Lateral esquerda — vista externa (frente ←)"),
    ("ACM_frontal", pick(frt, "ACM_frontal_3mm"), "x", lambda p: (p.y, p.z), "Frontal — vista externa (lado esquerdo do robô →)"),
]


def outer_face(solid, axis):
    best = None
    for f in solid.Faces():
        n = f.normalAt()
        comp = {"x": abs(n.x), "y": abs(n.y), "z": abs(n.z)}[axis]
        if comp > 0.99 and (best is None or f.Area() > best.Area()):
            best = f
    return best


def arc3(a, b, c):
    ax, ay = a; bx, by = b; cx, cy = c
    d = 2 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by))
    ux = ((ax**2 + ay**2) * (by - cy) + (bx**2 + by**2) * (cy - ay) + (cx**2 + cy**2) * (ay - by)) / d
    uy = ((ax**2 + ay**2) * (cx - bx) + (bx**2 + by**2) * (ax - cx) + (cx**2 + cy**2) * (bx - ax)) / d
    r = math.hypot(ax - ux, ay - uy)
    return ux, uy, r


summary = {}
for name, solid, axis, uv, desc in PANELS:
    face = outer_face(solid, axis)
    # coleta geometria
    edges = []
    for e in face.Edges():
        gt = e.geomType()
        pts = [uv(e.positionAt(t)) for t in np.linspace(0, 1, 2 if gt == "LINE" else 40)]
        edges.append((gt, e, pts))
    allp = np.array([p for _, _, ps in edges for p in ps])
    u0, v0 = allp[:, 0].min(), allp[:, 1].min()
    W, H = allp[:, 0].max() - u0, allp[:, 1].max() - v0
    norm = lambda p: (p[0] - u0, p[1] - v0)
    # DXF
    doc = ezdxf.new("R2010", setup=True); doc.units = ezdxf.units.MM
    msp = doc.modelspace()
    doc.layers.add("CORTE", color=1); doc.layers.add("FUROS", color=5)
    holes, cutouts = [], []
    outer_wire = face.outerWire()
    outer_ids = {id(x.wrapped) for x in outer_wire.Edges()}
    for w in face.innerWires():
        ws = [norm(uv(e.positionAt(t))) for e in w.Edges() for t in np.linspace(0, 1, 30)]
        es = w.Edges()
        if len(es) <= 2 and all(e.geomType() == "CIRCLE" for e in es):
            c = es[0].arcCenter(); r = es[0].radius()
            cu, cv = norm(uv(c))
            holes.append((round(cu, 2), round(cv, 2), round(2 * r, 2)))
            msp.add_circle((cu, cv), r, dxfattribs={"layer": "FUROS"})
        else:
            a = np.array(ws)
            cutouts.append((round(a[:, 0].min(), 1), round(a[:, 1].min(), 1), round(a[:, 0].max() - a[:, 0].min(), 1), round(a[:, 1].max() - a[:, 1].min(), 1)))
            for e in w.Edges():
                p = [norm(uv(e.positionAt(t))) for t in np.linspace(0, 1, 2 if e.geomType() == "LINE" else 24)]
                msp.add_lwpolyline(p, dxfattribs={"layer": "CORTE"})
    for e in outer_wire.Edges():
        p = [norm(uv(e.positionAt(t))) for t in np.linspace(0, 1, 2 if e.geomType() == "LINE" else 24)]
        msp.add_lwpolyline(p, dxfattribs={"layer": "CORTE"})
    doc.saveas(os.path.join(OUT, name + ".dxf"))

    def draw(ax, lw=0.6, annotate=True, fs=7):
        for gt, e, pts in edges:
            q = np.array([norm(p) for p in pts]); ax.plot(q[:, 0], q[:, 1], "k-", lw=lw)
        if annotate:
            for i, (hu, hv, d) in enumerate(sorted(holes, key=lambda h: (round(h[1]), h[0]))):
                ax.annotate(f"F{i+1}", (hu, hv), xytext=(3, 3), textcoords="offset points", fontsize=fs - 1.5, color="#c2410c")
            for i, (cu, cv, cw, ch) in enumerate(cutouts):
                ax.text(cu + cw / 2, cv + ch / 2, f"R{i+1}", fontsize=fs - 1, color="#1d4ed8", ha="center", va="center")
            ax.annotate("", (0, -10), (W, -10), arrowprops=dict(arrowstyle="<->", lw=0.6))
            ax.text(W / 2, -16, f"{W:.1f} mm", ha="center", va="top", fontsize=fs)
            ax.annotate("", (-10, 0), (-10, H), arrowprops=dict(arrowstyle="<->", lw=0.6))
            ax.text(-16, H / 2, f"{H:.1f} mm", ha="right", va="center", rotation=90, fontsize=fs)
        ax.set_aspect("equal"); ax.axis("off")

    sh = sorted(holes, key=lambda h: (round(h[1]), h[0]))
    # PDF 1:1 (página do tamanho da chapa + margens)
    mm = 1 / 25.4
    mL, mR, mB, mT = 35, 15, 35, 25
    fig = plt.figure(figsize=((W + mL + mR) * mm, (H + mB + mT) * mm))
    ax = fig.add_axes([mL / (W + mL + mR), mB / (H + mB + mT), W / (W + mL + mR), H / (H + mB + mT)])
    draw(ax, lw=0.35, fs=7)
    ax.set_xlim(0, W); ax.set_ylim(0, H)
    fig.text(0.01, 1 - 6 / (H + mB + mT), f"{name}  ·  ACM 3 mm  ·  {W:.1f} × {H:.1f} mm  ·  ESCALA 1:1 — imprimir em 100% (sem ajustar à página)",
             fontsize=8, va="top")
    # régua de 100 mm para conferir escala
    fig.add_artist(plt.Line2D([mL * mm / ((W + mL + mR) * mm), (mL + 100) / (W + mL + mR)], [8 / (H + mB + mT)] * 2, lw=1.2, color="k"))
    fig.text((mL + 50) / (W + mL + mR), 10 / (H + mB + mT), "100 mm (conferir com régua)", ha="center", fontsize=6)
    fig.savefig(os.path.join(OUT, name + "_1-1.pdf"))
    plt.close(fig)
    # PNG para o relatório
    fig, ax = plt.subplots(figsize=(7.5, 7.5 * (H + 40) / (W + 40)))
    draw(ax, lw=0.7, fs=8); ax.set_xlim(-30, W + 8); ax.set_ylim(-24, H + 8)
    fig.savefig(os.path.join(OUT, name + ".png"), dpi=170, bbox_inches="tight"); plt.close(fig)
    summary[name] = dict(desc=desc, W=round(W, 1), H=round(H, 1), holes=sh, cutouts=cutouts,
                         area_m2=round(face.Area() / 1e6, 4))
    print(name, f"{W:.1f} x {H:.1f}", len(holes), "furos", len(cutouts), "recortes")

json.dump(summary, open(os.path.join(OUT, "resumo_moldes.json"), "w"), indent=1)
