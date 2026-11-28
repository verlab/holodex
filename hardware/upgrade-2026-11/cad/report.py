"""Report PDF do upgrade Holodex (estado atual) + moldes de corte."""
import base64, json, os, asyncio
from PIL import Image, ImageChops

U = os.environ.get("UPG_DIR", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "build"))
P = json.load(open(f"{U}/params.json"))
MO = json.load(open(f"{U}/moldes/resumo_moldes.json"))


def crop(n):
    src = f"{U}/shots/{n}.png"
    im = Image.open(src).convert("RGB")
    bb = ImageChops.difference(im, Image.new("RGB", im.size, (255, 255, 255))).getbbox()
    if bb:
        im = im.crop((max(0, bb[0] - 25), max(0, bb[1] - 25), min(im.width, bb[2] + 25), min(im.height, bb[3] + 25)))
    out = f"{U}/shots/c_{n}.png"
    im.save(out)
    return out


def img(path, h=260, cap=""):
    b = base64.b64encode(open(path, "rb").read()).decode()
    return f'<figure><img src="data:image/png;base64,{b}" style="max-height:{h}px"><figcaption>{cap}</figcaption></figure>'


def I(n, h=260, cap=""):
    return img(crop(n), h, cap)


def tbl(head, rows, num=()):
    th = "".join(f'<th class="{"n" if i in num else ""}">{h}</th>' for i, h in enumerate(head))
    tr = "".join("<tr>" + "".join(f'<td class="{"n" if i in num else ""}">{c}</td>' for i, c in enumerate(r)) + "</tr>" for r in rows)
    return f"<table><tr>{th}</tr>{tr}</table>"


f2 = lambda v: f"{v:.1f}".replace(".", ",")
css = """
@page{size:A4;margin:15mm 14mm 17mm}
body{font:10pt/1.45 "Helvetica Neue",Arial,sans-serif;color:#15181c;margin:0}
h1{font-size:23pt;margin:0 0 4px;line-height:1.1}
h2{font-size:14.5pt;margin:18px 0 7px;border-bottom:2px solid #e8590c;padding-bottom:3px;break-after:avoid}
h3{font-size:11pt;margin:12px 0 4px;break-after:avoid}
.sub{color:#555;margin:0 0 12px}.pg{break-before:page}
table{width:100%;border-collapse:collapse;margin:5px 0 9px;font-size:8.8pt;break-inside:auto}
.sheet td,.sheet th{padding:2px 6px}
tr{break-inside:avoid}th,td{border-bottom:1px solid #ddd;padding:3.5px 6px;text-align:left;vertical-align:top}
th{background:#f3f4f6}td.n,th.n{text-align:right;white-space:nowrap}
figure{margin:5px 0 8px;break-inside:avoid;text-align:center}figure img{max-width:100%}
figcaption{font-size:8.3pt;color:#666}
.two{display:grid;grid-template-columns:1fr 1fr;gap:8px}.two img{max-height:200px}
.warn{border-left:4px solid #e8590c;background:#fff4ec;padding:7px 10px;margin:9px 0;break-inside:avoid}
.kpi{display:grid;grid-template-columns:repeat(4,1fr);gap:7px;margin:9px 0}.kpi div{border:1px solid #ddd;border-radius:6px;padding:6px 8px;font-size:8.8pt}.kpi b{display:block;font-size:13pt}
.note{font-size:8.3pt;color:#666}code{font-size:8.6pt}
.sheet h3{margin-top:4px}
"""
H = []
a = H.append
a(f"<h1>Holodex — upgrade de rodas, sensores, eletrônica e fechamento</h1>")
a('<p class="sub">Report de projeto · 27/11/2026 · Fusion 360: documento <b>Holodex</b>, componente <b>Upgrade_Nov2026</b> · unidades em mm, referencial do modelo (X = frente, Y = esquerda, Z = cima)</p>')
a(I("r_iso", 230, "Conjunto fechado: chapas de ACM 3 mm aparafusadas em cima, embaixo, nas laterais e na frente; Livox Mid-360 na torre central, Orbbec Astra Pro na frente."))
a(f"""<div class="kpi"><div>Dimensões totais<b>546 × 492 mm</b>comp. × larg. (com rodas)</div>
<div>Altura total<b>≈ 249 mm</b>do chão ao topo do Livox</div>
<div>Bitola / entre-eixos<b>430 / 384 mm</b>centro a centro das rodas</div>
<div>Vão livre<b>10,5 mm</b>sob a chapa inferior (13,5 sob o perfil)</div></div>""")
a("<h2>Resumo</h2>")
a(tbl(["Item", "Situação atual"], [
    ["Rodas", "4 × mecanum metálica 125 mm (14 roletes a 45°), coupler usinado 6,35 → 6 mm em cada NEMA 23; pares L/R em X"],
    ["Bateria", "Tattu 22000 mAh 6S (envelope 206 × 91 × 66) no centro, em berço impresso, com 2 cintas de velcro"],
    ["Eletrônica", "2 módulos impressos (cabem na Creality K1C): <b>A</b> placa Holodex; <b>B</b> computador com <b>bandeja trocável Orange Pi 4 Pro ↔ Jetson Orin Nano</b>; cooler 50 mm na tampa do B"],
    ["Sensores", "Livox Mid-360 na torre central (cabo M12 para trás); Orbbec Astra Pro na frente da tampa"],
    ["Fechamento", "ACM 3 mm <b>tudo aparafusado direto no perfil</b> com M5 + porca T: chapa superior (sobre junta EPDM para vedar), chapa inferior, 2 laterais e frente. Sem rasgos de ventilação"],
    ["Iluminação", f"Fita WS2812B <b>interna</b> ({P['led_int']['total_leds']} LEDs) aparecendo por rasgos com acrílico leitoso rentes às chapas"],
    ["Comandos", "Botão antivandalismo 16 mm com anel de LED e <b>plug externo de carga</b> (XT90 + balanceamento JST-XH 7 vias, tampa de borracha) na lateral esquerda"],
    ["Ocultos (não apagados)", "Rodas de 150 mm, câmera antiga (<code>camera_backing</code>) e para-choque frontal (<code>front_bump</code>)"],
]))
a(f"""<div class="warn"><b>Atenção — vão livre.</b> Com as rodas de 125 mm o chão fica em z = {f2(P['ground_z'])}. Sobram 13,5 mm sob o perfil e 10,5 mm sob a chapa inferior. Em piso irregular ou soleira isso tende a raspar: considere calço nos suportes dos motores ou rodas maiores.</div>""")

a('<h2 class="pg">Vistas gerais</h2>')
a('<div class="two">' + I("r_back", 200, "Traseira: LiDAR com o cabo M12 para trás; para-choque traseiro original.") +
  I("r_front", 200, "Frente: chapa frontal com rasgos de luz; Orbbec na borda da chapa superior.") + "</div>")
a('<div class="two">' + I("r_left", 200, "Lateral esquerda: rasgos de luz, botão liga/desliga (x 300, z 25) e plug de carga (x 252, z 8).") +
  I("r_side", 200, "Vista lateral ortográfica.") + "</div>")
a('<div class="two">' + I("r_interior", 200, "Interior sem a chapa superior: módulos A e B, bateria no centro.") +
  I("r_top", 200, "Vista de cima sem a chapa superior.") + "</div>")
a('<p class="note">Nas imagens, o chassi original aparece simplificado (caixas a partir das medidas lidas no Fusion). As peças novas estão em geometria completa.</p>')

a('<h2 class="pg">Rodas e couplers</h2>')
a('<div class="two">' + I("wheel", 190, "Roda mecanum 125 mm.") + I("coupler", 190, "Coupler 6,35 → 6 mm.") + "</div>")
a(tbl(["Parte", "Medidas", "Material / processo"], [
    ["Corpo do coupler", "Ø22 × 24; furo Ø6,35 H7 × 18; 2 × M4 radiais a 90°, a 8 mm da face do motor", "Alumínio 6061, torno"],
    ["Ponta de eixo", "Ø6 h7 × 60; rebaixo plano 0,5 × 52 para o parafuso de topo M3 da roda", "Aço prata/inox, prensada ou colada (Loctite 638)"],
    ["Montagem", "2 mm do motor ao coupler; 1 mm do coupler ao cubo da roda", "—"]]))
a(tbl(["Roda", "X eixo", "Y centro", "Z eixo", "Mão"], [[k, f2(P['wheel_' + k]['x']), f2(P['wheel_' + k]['y_center']), "15,3", P['wheel_' + k]['hand']] for k in ("FL", "FR", "RL", "RR")], num=(1, 2, 3)))
a("<p>Confira a mão das rodas recebidas: vista de cima, os roletes que tocam o chão devem formar o padrão do seu controle cinemático (X ou O).</p>")
a("<h2>Bateria</h2>")
a(I("battery", 140, "Bateria e berço."))
b = P["battery"]
a(tbl(["Item", "Valor"], [["Envelope", "206 × 91 × 66 (cobre as versões de 198 a 206 mm)"],
                          ["Posição", f"x {f2(b['x0'])}–{f2(b['x1'])} · y {f2(b['y0'])}–{f2(b['y1'])} · z {f2(b['z0'])}–{f2(b['z1'])}"],
                          ["Berço", "PETG, rasgo para a travessa central, 2 rasgos de velcro 25 mm"],
                          ["Carga", "Pelo plug externo da lateral esquerda (XT90 + JST-XH 7 vias), sem abrir o robô"]]))

a('<h2 class="pg">Case da eletrônica — 2 módulos + bandeja trocável</h2>')
a('<div class="two">' + I("caseOPi", 200, "Módulo A (Holodex) e módulo B com a bandeja da Orange Pi.") + I("caseJet", 200, "Mesmo módulo B com a bandeja do Jetson Orin Nano.") + "</div>")
c = P["case"]
a(tbl(["Peça", "Medidas (mm)", "Detalhes"], [
    ["Módulo A — Holodex", "102 × 125 × 56 (+ tampa 2,5)", "Placa Holodex em 4 torres M2 de 6 mm; janelas de chicote nas duas laterais (conectores JST nas bordas longas); passagem para o módulo B; 4 × M3 escareados no fundo"],
    ["Módulo B — computador", "109 × 97 × 56 (+ tampa 2,5)", "4 insertos M3 para a bandeja; janela de portas na parede voltada para o módulo A (as portas da Orange Pi e do Jetson ficam viradas para lá); janela lateral; cooler 50 × 50 na tampa"],
    ["Bandeja Orange Pi", "99 × 89 × 3 + torres de 5", "4 torres M2,5 no padrão 58 × 49 da Orange Pi 4 Pro; portas RJ45/USB viradas para o vão entre módulos"],
    ["Bandeja Jetson Orin Nano", "99 × 89 × 3 + torres de 5", "4 torres no padrão 86 × 58 (padrão do dev kit Jetson Nano; a NVIDIA não publica a furação do carrier do Orin Nano, só nos arquivos da PCB) — <b>conferir no seu carrier antes de imprimir</b>"],
    ["Troca", "4 parafusos M3", "Solta a bandeja com a placa, encaixa a outra; mesma tampa e mesmo cooler"]]))
a("""<div class="warn"><b>Alimentação.</b> Orange Pi: 5 V / 5 A (USB-C). Jetson Orin Nano dev kit: entrada DC 5,5 × 2,5 mm — use um conversor 6S → 19 V (ou a tensão do seu kit) de pelo menos 3 A. Deixe os dois conversores no espaço livre entre a bateria e os motores dianteiros (x 278–375).</div>""")
pr = P.get("impressao", {})
a("<h3>Impressão na Creality K1C (220 × 220 × 250 mm)</h3>")
a(tbl(["Peça (STL)", "X", "Y", "Z", "Cabe?"], [[k, f2(v['x']), f2(v['y']), f2(v['z']), "sim" if v['cabe_K1C'] else "não"] for k, v in pr.items()], num=(1, 2, 3)))
a('<p class="note">STLs já deitados na mesa (tampas viradas). Sugestão: PETG, 0,2 mm, 4 paredes, 25 % de preenchimento giroide, sem suporte (o berço da bateria, com 216 mm, fica a 4 mm do limite: imprima sem brim ou na diagonal).</p>')

a('<h2 class="pg">Sensores</h2>')
a('<div class="two">' + I("livox", 190, "Livox Mid-360.") + I("lidar_back", 190, "Torre do LiDAR com o cabo M12 saindo para trás.") + "</div>")
l, o = P["lidar"], P["orbbec"]
a(tbl(["Sensor", "Posição", "Fixação"], [
    ["Livox Mid-360 (65 × 65 × 60, 265 g)", f"Centro da chapa superior, x 222,8 / y 98,3; base em z {f2(l['base_z'])}; girado 90°: frente para +X, cabo para −X", "Torre PETG 80 × 80 × 60; 4 × M3 no LiDAR; 4 × M5 com porca na chapa superior; furo Ø30 para cabos"],
    ["Orbbec Astra Pro", f"Frente da chapa superior, x {f2(o['x'])} / y 98,3; lentes em z ≈ {f2(o['lens_z'])}", "Rosca M6 da base; rasgo para o USB"]]))
a("<p>O Livox enxerga de −7° a +52° na vertical; a Orbbec fica a −13° do centro óptico, fora do campo. Os cabos descem pelo furo de Ø30 sob a torre e pelo rasgo atrás da Orbbec.</p>")

a('<h2 class="pg">Fechamento em ACM 3 mm</h2>')
t = P["tampa"]
a(tbl(["Peça", "Medidas", "Fixação / detalhes"], [
    ["Superior", "490,1 × 290,1", "14 × M5 + porca T nos perfis de cima, sobre <b>junta EPDM 10 × 4 adesiva</b> no topo dos perfis (comprimida a ~2 mm, o que também dá folga aos TB6600, que passam 1,4 mm acima do perfil); 4 × M5 com porca da torre do Livox; Ø30 de cabos; M6 e rasgo da Orbbec. Sem rasgos: vedada"],
    ["Laterais (2)", "490,0 × 118,0", "Direto no perfil: 10 × M5 + porca T por lado; recorte 60 × 60 para o flange dos NEMA 23 (sai 5,9 mm do perfil); 2 rasgos de luz; esquerda: botão Ø16,2 e recorte 38 × 16 do plug de carga"],
    ["Frontal", "296,1 × 118,0", "10 × M5 + porca T; 2 rasgos de luz"],
    ["Inferior", "490,1 × 290,1", "16 × M5 + porca T por baixo do perfil; 8 × M3 dos módulos da eletrônica"]]))
a("""<div class="warn"><b>Calor com a tampa vedada.</b> Sem rasgos de ventilação, os 4 TB6600 e o computador aquecem o ar interno. Recomendação: cole os TB6600 a uma chapa de alumínio de 2 mm encostada na lateral (dissipação pelo ACM) ou instale uma entrada e uma saída de ar com filtro (ex.: 2 coolers de 40 mm com tela) na traseira. Monitore a temperatura no primeiro teste.</div>""")

a('<h2 class="pg">Fita de LED interna, botão e plug de carga</h2>')
li = P["led_int"]
a(tbl(["Trecho", "Comprimento", "LEDs"], [[k, f2(v['L']), str(v['leds'])] for k, v in li.items() if isinstance(v, dict)] + [["<b>Total</b>", "", f"<b>{li['total_leds']}</b>"]], num=(1, 2)))
a(tbl(["Item", "Valor"], [
    ["Fita", "WS2812B 60 LED/m, 10 mm, colada por dentro atrás de acrílico leitoso de 3 mm encaixado nos rasgos de 8 mm (z 41–49), rente à face"],
    ["Alimentação da fita", f"{li['total_leds']} × 60 mA ≈ {li['total_leds'] * 0.06:.1f} A em branco total a 5 V: conversor 6S → 5 V de 5 A; limite o brilho no firmware".replace(".", ",")],
    ["Dados", "GPIO do ESP32-P4 → 74AHCT125 (3,3 → 5 V) → 330 Ω; capacitor de 1000 µF na entrada"],
    ["Botão", "Antivandalismo 16 mm travante com anel de LED 24 V, lateral esquerda (x 300, z 25); aciona um módulo antifaísca/chave de potência, não em série com a bateria"],
    ["Plug de carga", "Flange PETG 56 × 32 com XT90 fêmea de painel + JST-XH 7 vias de balanceamento e tampa de borracha articulada; lateral esquerda (x 252, z 8), ligado em paralelo aos cabos da bateria com fusível; carregar com o robô desligado"]]))
a(I("r_left", 200, "Lateral esquerda com botão e plug de carga."))

a('<h2 class="pg">Moldes de corte das chapas de ACM</h2>')
a("<p>Arquivos DXF em mm 1:1 (camada CORTE = contorno e recortes; FUROS = furos circulares) e PDF em escala 1:1 para cada chapa, em <code>moldes_corte_ACM/</code>. Para o PDF 1:1, imprima em 100 % e confira a régua de 100 mm. Coordenadas dos furos medidas a partir do canto inferior esquerdo da vista externa.</p>")
order = ["ACM_superior", "ACM_inferior", "ACM_lateral_direita", "ACM_lateral_esquerda", "ACM_frontal"]
for i, n in enumerate(order):
    m = MO[n]
    a(f'<div class="sheet {"pg" if i else ""}"><h3>{n.replace("_", " ")} — {m["W"]:.1f} × {m["H"]:.1f} mm, ACM 3 mm</h3>'.replace(".", ","))
    a(f'<p class="note">{m["desc"]}</p>')
    a(img(f"{U}/moldes/{n}.png", 220 if m["H"] / m["W"] < 0.5 else 250, ""))
    rows = [[f"F{j+1}", f2(h[0]), f2(h[1]), f2(h[2])] for j, h in enumerate(m["holes"])]
    a(tbl(["Furo", "X", "Y", "Ø"], rows, num=(1, 2, 3)))
    if m["cutouts"]:
        a(tbl(["Recorte", "X início", "Y início", "Largura", "Altura"], [[f"R{j+1}", f2(c_[0]), f2(c_[1]), f2(c_[2]), f2(c_[3])] for j, c_ in enumerate(m["cutouts"])], num=(1, 2, 3, 4)))
    a("</div>")

a('<h2 class="pg">Lista de peças</h2>')
a(tbl(["Peça", "Qtd", "Origem"], [
    ["Roda mecanum metálica 125 mm “6mm Top Screw” (2 L + 2 R)", "4", "Compra"],
    ["Coupler 6,35 → 6 mm (corpo + ponta) + 8 × M4 × 6 sem cabeça", "4", "Usinado"],
    ["Bateria Tattu 22000 mAh 6S + 2 cintas de velcro 25 mm", "1", "Compra"],
    ["Berço da bateria, torre do Livox, módulos A e B + tampas, bandejas OPi e Jetson, flange do plug", "9", "Impressão PETG (K1C)"],
    ["Cooler 50 × 50 × 10 + grade + 4 × M3 × 16", "1", "Compra"],
    ["Espaçadores M2 × 6 (Holodex) / M2,5 × 5 (OPi ou Jetson) + 4 insertos M3 da bandeja", "4 + 4 + 4", "Compra"],
    ["Livox Mid-360; Orbbec Astra Pro", "1 + 1", "Compra"],
    ["Chapa ACM 3 mm (superior, inferior, 2 laterais, frontal)", "5", "Corte CNC/laser (DXF)"],
    ["Parafuso M5 × 10 + porca T 20×20 (superior 14, laterais 20, frente 10, inferior 16)", "60", "Compra"],
    ["Parafuso M5 × 12 + porca (torre do Livox)", "4", "Compra"],
    ["Junta EPDM esponjosa adesiva 10 × 4 mm", "1,6 m", "Compra"],
    ["Fita WS2812B 60 LED/m 10 mm + acrílico leitoso 3 mm (8 tiras)", "1 m + 8", "Compra / laser"],
    ["Conversores 6S → 5 V 5 A (fita), 6S → 5 V 5 A (OPi) ou 6S → 19 V 3 A (Jetson), 74AHCT125", "—", "Compra"],
    ["Botão antivandalismo 16 mm travante LED 24 V + módulo antifaísca/chave de potência", "1 + 1", "Compra"],
    ["XT90 fêmea de painel + JST-XH 7 vias + tampa de borracha + fusível", "1", "Compra"]]))
a("<h2>Pontos para conferir antes de fabricar</h2>")
a(tbl(["#", "Ponto"], [
    ["1", "Vão livre de 10,5 mm sob a chapa inferior."],
    ["2", "Medidas da roda de 125 mm (largura, cubo, nº de roletes) estimadas pela foto do anúncio."],
    ["3", "Eixo do NEMA 23 lido no modelo: Ø6,35 com 19 mm exposto."],
    ["4", "Furação do Jetson Orin Nano (86 × 58 adotado) — confirmar no carrier."],
    ["5", "Calor interno com a tampa vedada e sem rasgos (ver aviso)."],
    ["6", "U2 da placa Holodex modelado como TCA9548A em soquete fêmea de 8,5 mm."]]))
a("<h2>Arquivos</h2>")
a("<p><code>Downloads/Modelos3D_robo/holodex_upgrade/</code>: STEPs no referencial do robô (as versões mais novas têm sufixo _vN), <code>moldes_corte_ACM/</code> (DXF + PDF 1:1), <code>impressao_K1C/</code> (STL), <code>params.json</code> e os scripts CadQuery <code>gerar_upgrade_cadquery.py</code> + <code>models.py</code>.</p>")

html = f'<!DOCTYPE html><html lang="pt-BR"><head><meta charset="utf-8"><title>Holodex — report do upgrade</title><style>{css}</style></head><body>{"".join(H)}</body></html>'
open(f"{U}/report.html", "w").write(html)


async def main():
    from playwright.async_api import async_playwright
    async with async_playwright() as p:
        b = await p.chromium.launch(executable_path="/usr/bin/google-chrome")
        pg = await b.new_page()
        await pg.goto(f"file://{U}/report.html")
        await pg.wait_for_timeout(1500)
        await pg.pdf(path=f"{U}/Holodex_report_upgrade.pdf", format="A4", print_background=True,
                     margin={"top": "15mm", "bottom": "17mm", "left": "14mm", "right": "14mm"}, display_header_footer=True,
                     header_template="<span></span>",
                     footer_template='<div style="font-size:8px;width:100%;text-align:center;color:#888">Holodex — report do upgrade · 27/11/2026 · <span class="pageNumber"></span>/<span class="totalPages"></span></div>')
        await b.close()
asyncio.run(main())
print("ok")
