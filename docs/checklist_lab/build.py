#!/usr/bin/env python3
"""Printable and fillable checklists of the two lab days -> docs/checklist_lab/checklist_dia1.pdf and checklist_dia2.pdf.
The run sheets come from hwlab/runtime/lab_block.py, so the order on paper is the order on the screen. Needs weasyprint.
The rules and limits are those of docs/protocolo_lab.md: if they change there, change them here.
  python docs/checklist_lab/build.py"""
import html
import itertools
import os
import sys

from weasyprint import HTML

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", ".."))
from hwlab.runtime.lab_block import runs  # noqa: E402

uid = itertools.count(1)
box = lambda: f'<input type="checkbox" name="c{next(uid)}">'  # noqa: E731
line = lambda w="100%": f'<input type="text" name="t{next(uid)}" style="width:{w}">'  # noqa: E731
area = lambda h: f'<textarea name="a{next(uid)}" style="height:{h}mm"></textarea>'  # noqa: E731
obs = lambda h=14, t="Observações": f'<div class="obs"><b>{t}</b>{area(h)}</div>'  # noqa: E731
cmd = lambda s: f"<pre>{html.escape(s)}</pre>"  # noqa: E731


def todo(*items):
    return '<table class="todo">' + "".join(f"<tr><td class=b>{box()}</td><td>{i}</td></tr>" for i in items) + "</table>"


def gate(*rows):
    """rows: (check, passes if, if it fails)"""
    return ('<table class="gate"><thead><tr><th>Conferir</th><th>Passa se</th><th>Se não passar</th><th class=n>Passou</th><th class=n>Não</th>'
            '<th class=o>Valor / observação</th></tr></thead>'
            + "".join(f"<tr><td>{a}</td><td>{b}</td><td>{c}</td><td class=n>{box()}</td><td class=n>{box()}</td><td class=o>{line()}</td></tr>" for a, b, c in rows) + "</table>")


NAME = dict(ik="malha aberta", kf4="Kalman", kf2="Kalman, piso largo", kf0="Kalman sem atrasos", s23="aluno sem atrasos", s25="aluno com atrasos",
            s28="aluno, falhas de odometria")


def sheet(block, floor="lab", reps=5, extra=None):
    out = ['<table class="runs"><thead><tr><th>Nº</th><th>Nome na tela</th><th>Controlador</th><th class=m>Marca<br>(cm / °)</th><th class=n>Foi até<br>o fim</th>'
           '<th class=n>Abor-<br>tou</th><th class=n>Des-<br>cartar*</th><th class=o>Motivo / observação</th></tr></thead>']
    last = None
    for i, (tag, c, laps, x) in enumerate(runs(block, reps, floor), 1):
        r = tag.rsplit("_r", 1)[1]
        d = NAME[c] + (", <b>IMU em pacotes</b>" if "--imu-batch" in x else "")
        if block == "imu":
            d = "3 voltas, " + ("anti-horário" if "ccw" in tag else "horário")
        out.append(f'<tr class="{"new" if last and r != last else ""}"><td>{i}</td><td class=t>{tag}</td><td>{d}</td><td class=m>{line()}</td>'
                   f'<td class=n>{box()}</td><td class=n>{box()}</td><td class=n>{box()}</td><td class=o>{line()}</td></tr>')
        last = r
    return "".join(out) + "</table><p class=s>* Descartar só por defeito externo (energia, OptiTrack, pessoa no caminho), decidido <b>antes</b> de ver os números.</p>"


def volts():
    return f'<p class=f>Início {line("20mm")} &nbsp; Fim {line("20mm")} &nbsp; Bateria no início {line("18mm")} V &nbsp; no fim {line("18mm")} V</p>'


CAL = "--calib ~/holodex_runs/calib_mocap.json"
SC = "$C"                                         # set once per terminal, section 4
LB = "python -m hwlab.runtime.lab_block "
REPLAY = "python sim/genesis/rl/real_replay.py --real ~/holodex_runs | grep EFF"


def auth(d):
    """Motions to be authorized on that day."""
    M = {1: ("<b>Calibração:</b> 45 cm para a frente, uma volta no lugar, e 3 voltas seguidas no lugar para cada lado a 0,5 rad/s",
             "<b>Régua e bloco B:</b> quadrado de 1 m no piso normal",
             "<b>Bloco A:</b> 3 quadrados seguidos com a IMU em pacotes (<b>um dos controladores deve balançar</b>)"),
         2: ("<b>Calibração:</b> 45 cm para a frente, uma volta no lugar, e 3 voltas seguidas no lugar para cada lado a 0,5 rad/s",
             "<b>Régua:</b> quadrado de 1 m no piso normal", "<b>Régua e bloco B:</b> o mesmo quadrado sobre o piso macio, se já houver o piso",
             "<b>Bloco G:</b> quadrado com a câmera no controle",
             "<b>Bloco H:</b> quadrado sem informação de posição (<b>alguns devem terminar longe do início</b>)",
             "<b>Bloco C:</b> quadrado com erro de posição proposital (o robô <b>vai</b> sair do caminho)",
             "<b>Bloco D:</b> quadrado com peso lateral",
             "<b>Régua e bloco E:</b> quadrado sobre a lona com água e detergente (<b>o robô pode patinar</b>)")}[d] + ("<b>Volta automática à marca</b> (opcional): o robô anda sozinho até o início, a até 0,12 m/s",)
    return f'''<h2>Movimentos que o responsável precisa autorizar hoje</h2>
{todo(*M)}
<p class=f>Autorizado por {line("75mm")} &nbsp; Hora {line("20mm")}</p>'''


on = lambda d, day, s: s if d == day else ""  # noqa: E731
TITLE = {1: "Preparação, atraso da IMU (bloco A) e piso normal (bloco B)", 2: "Piso macio (bloco B, se já houver o piso), câmera no controle (bloco G), sem posição (bloco H), C e D se der tempo, e lona com sabão (bloco E) por último"}
GAUGE = {1: (("normal", "antes do A"), ("normal", "depois do B"), ("", "extra")),
         2: (("macio", "antes do B"), ("macio", "depois do B"), ("normal", "antes do G"), ("normal", "antes da lona"), ("sabão", "antes do E"), ("sabão", "depois do E"))}


def plan_table(rows, note):
    return ('<table class="grid"><thead><tr><th>Ordem</th><th>Etapa</th><th>O que muda</th><th>Rodadas</th><th>Tempo*</th><th>Prioridade</th></tr></thead>'
            + "".join(f"<tr><td>{i}</td>" + "".join(f"<td>{c}</td>" for c in r) + "</tr>" for i, r in enumerate(rows, 1)) + f"</table><p class=s>{note}</p>")


MUST, PAPER, SPARE = "<b>obrigatório</b>", "<b>artigo</b>", "se sobrar tempo"
PLAN = {1: plan_table((("Preparação", "peças novas, energia, software", "1, rodas no ar", "–", MUST), ("Calibração", "OptiTrack e IMU", "6 curtas", "–", MUST),
                       ("Régua do piso", "nada: mede quanto o piso escorrega", "3", "10 min", MUST),
                       ("<b>A. Atraso</b>", "IMU na hora ou em pacotes de 112 ms; 3 voltas", "40", "2 h 20", PAPER),
                       ("<b>B. Piso normal</b>", "1 volta", "25", "1 h", PAPER), ("Régua do piso", "a mesma medida, no fim", "3", "10 min", MUST)),
                      "* Estimativa, nunca cronometrada no robô: cerca de <b>3 h 40 de rodadas</b>, fora a preparação e a calibração. Se o tempo acabar no meio de um bloco, "
                      "anotar a rodada e continuar no dia 2, antes do resto."),
        2: plan_table((("Conferência e calibração", "tudo de novo: os valores de ontem não valem", "6 curtas", "–", MUST),
                       ("Régua, piso macio", "mede quanto o piso escorrega", "3 antes e 3 depois do B", "20 min", "junto com o B"), ("<b>B. Piso macio</b>", "1 volta; <b>só se já houver o piso macio</b>", "25", "1 h", PAPER),
                       ("Régua, piso normal", "sem o piso macio", "3 antes do G e 3 antes da lona", "20 min", MUST),
                       ("<b>G. Câmera</b>", "o robô se localiza pela câmera; 1 volta", "20", "1 h 20", PAPER),
                       ("<b>H. Sem posição</b>", "só rodas e IMU, como se a câmera falhasse", "20", "50 min", "<b>fazer</b>"),
                       ("C. Posição com erro", "a posição dada ao controlador deriva 5 cm/s", "15", "40 min", SPARE), ("D. Peso lateral", "3 a 4 kg do lado esquerdo", "20", "50 min", SPARE),
                       ("<b>E. Lona com sabão</b>", "piso liso; <b>sempre por último</b>, porque molha as rodas", "25, mais 3 de régua antes e 3 depois", "1 h 20 + limpeza", "<b>fazer</b>")),
                      "* Estimativa, nunca cronometrada no robô: cerca de <b>4 h de rodadas</b> com a câmera, o teste sem posição, a lona e as réguas, mais 1 h 20 com o piso macio e 1 h 30 com C e D, fora a conferência, a calibração e a limpeza. "
                      "O que ficou do dia 1 vem primeiro. Faltando tempo, cortar D e depois C, para sobrar tempo para a lona. <b>O piso macio ainda está sendo providenciado</b>: sem ele, pular as etapas 2 e 3.")}
FILM = {1: lambda: f"""<h2>Filmar</h2>
<p>Pelo menos uma rodada de cada condição do bloco A, <b>sem rostos</b>, com o quadrado inteiro na imagem.</p>
{todo("malha aberta", "Kalman, IMU na hora", "Kalman, IMU em pacotes", "Kalman sem atrasos, IMU em pacotes", "aluno sem atrasos, IMU na hora", "<b>aluno sem atrasos, IMU em pacotes</b> (o mais importante: é o que deve balançar)", "aluno com atrasos, IMU na hora", "aluno com atrasos, IMU em pacotes")}""",
        2: lambda: f"""<h2>Filmar</h2>
{todo("Lona com sabão: uma rodada de cada controlador, <b>sem rostos</b>", "Piso macio, se houver: uma rodada do Kalman e uma do aluno sem atrasos, <b>sem rostos</b>", "Câmera no controle e sem posição: uma rodada de cada controlador, <b>sem rostos</b>",
      "<b>Foto para o artigo:</b> robô no quadrado, com câmera e marcadores (e o piso macio, se houver) à vista, <b>sem rostos, logotipos nem nome do laboratório</b>")}"""}


SEC = dict(
    intro=lambda d: f"""<h1>HoloDex: checklist do dia {d}</h1>
<p><b>{TITLE[d]}</b></p>
<p class=f>Data {line("32mm")} &nbsp; Local {line("60mm")}</p>

<h2>O que vamos fazer</h2>
<p>O robô faz um quadrado de 1 m a 0,25 m/s, sempre igual, com controladores diferentes. O OptiTrack mede o erro. Queremos saber
<b>em que situação cada controlador ajuda</b>; não há um resultado "certo" a obter.</p>
{PLAN[d]}

<h2>Quem faz o quê</h2>
<table class="grid"><thead><tr><th>Papel</th><th>Tarefa</th><th>Nome</th></tr></thead>
<tr><td><b>Chave</b></td><td>Mão na chave geral durante <b>toda</b> rodada, olhando só para o robô. Não faz mais nada.</td><td class=o>{line()}</td></tr>
<tr><td><b>Terminal e marca</b></td><td>Põe o robô na marca, lê a tela e dá o Enter e o <code>y</code>.</td><td class=o>{line()}</td></tr>
<tr><td><b>Anotação</b></td><td>Preenche estas folhas, filma e cuida para ninguém entrar na área.</td><td class=o>{line()}</td></tr>
<tr><td><b>Remoto</b></td><td>Acompanha por SSH e chamada, confere gravações e números.</td><td class=o>{line()}</td></tr></table>

<div class="warn"><h3>Cortar na chave, sem esperar ninguém, se</h3>
<p>o robô balançar cada vez mais forte · sair da área · uma roda estalar ou soltar · alguém entrar no percurso ·
a tela mostrar <code>CUT THE POWER</code>. Se a conexão SSH cair, a rodada <b>continua</b>: só a chave para o robô.</p></div>

<h2>Quatro regras que valem o dia todo</h2>
<ol><li><b>Rodada ruim é resultado.</b> Não apagar nem repetir porque o robô foi mal ou abortou. Anotar o motivo.</li>
<li><b>Só se descarta por defeito externo</b> (energia, OptiTrack perdido, pessoa no caminho), anotado antes de ver os números. Repete-se no fim do bloco.</li>
<li><b>Nada muda durante o dia:</b> ganhos, modelos, parâmetros, marcadores do OptiTrack.</li>
<li><b>Esperar o <code>[sync]</code></b> na tela antes de desligar a chave. Já perdemos uma rodada por isso.</li></ol>""",
    before=lambda d: f"""<h1 class=new>@. Antes de ligar o robô</h1>
<h2>Material</h2>
<table class="cols"><tr><td>{todo("Conversor de 5 V novo", "Encaixes de roda novos e ferramentas", "Multímetro", "Bateria carregada e carregador", "Trena e fita para marcar o chão")}</td>
<td>{todo("Caneta para marcar roda e eixo", "Câmera ou celular para filmar")}</td></tr></table>

{auth(1)}

<h2>Mecânica e energia</h2>
{todo("Com a <b>bateria desconectada</b>: trocar o conversor de 5 V e os encaixes de roda.",
      "Recolocar na saída de 5 V os capacitores que estavam no conversor antigo (cerca de 1900 µF). Conferir a polaridade.",
      "Riscar com caneta cada roda junto com o seu eixo: se os riscos desalinharem, o encaixe escorregou.",
      "<b>Nunca</b> ligar o conversor e outra fonte de 5 V ao mesmo tempo: a Orange Pi e a placa dos motores dividem o USB.",
      "Ao desligar e religar o robô, esperar uns 10 s.")}
{gate(("Tensão do conversor <b>sem nada ligado na saída</b>", "5,1 V", "Ajustar antes de ligar qualquer placa"),
      ("Encaixes das 4 rodas", "sem folga, sem montagem forçada", "Não rodar: foi assim que um quebrou em 18/12"),
      ("Robô ligado e parado, 10 min", "a Orange Pi não desliga e a placa dos motores não reinicia", "Parar: o problema de energia continua. Não ir para o chão"),
      ("Câmera ligada e desligada 10 vezes, motores desligados", "a câmera volta em todas e a placa não reinicia", "A e B podem seguir (câmera fora); <b>G não</b>"))}
{obs(22)}""",
    recheck=lambda d: f"""<h1 class=new>@. Conferência antes de ligar</h1>
<h2>Material</h2>
<table class="cols"><tr><td>{todo("Bateria carregada e carregador", "Multímetro", "Trena e fita para marcar o chão", "Folhas do dia 1 à mão")}</td>
<td>{todo("Piso macio (<b>a confirmar</b>): cerca de 2,5 × 2,5 m, EVA firme ou carpete fino", "Fita para prender as bordas do piso macio", "Peso de 3 a 4 kg com cinta (bloco D)", "Lona, fita larga, detergente, copo medidor e borrifador", "Panos para secar rodas e chão", "Câmera ou celular para filmar")}</td></tr></table>
<p class=f>Ficou algo do dia 1? &nbsp; {box()} não &nbsp;&nbsp; {box()} sim, bloco {line("15mm")} a partir da rodada {line("15mm")}</p>
<p class=s>Se ficou: fazer primeiro, com a calibração de hoje, o mesmo comando do dia 1 e <code>--from N</code>, anotando nas folhas do dia 1.</p>

{auth(2)}

<h2 style="break-before:page;margin-top:0">Energia, sensores e área</h2>
{cmd("tmux new -s lab" + chr(10) + "cd ~/holodex && . .venv/bin/activate" + chr(10) +
     "python -m hwlab.runtime.run --controller student --ckpt ~/holodex_models/runs/s25/last.pt " + chr(92) + chr(10) +
     "  --kf ~/holodex_models/runs/classical/kf2.pt --odom optitrack --imu-batch --dry-run --plan \"5:0,0,0\"")}
<p>Com esse comando, nada se move.</p>
{gate(("Riscos entre rodas e eixos", "alinhados, sem folga", "Não rodar: trocar ou reapertar o encaixe"),
      ("Saída de 5 V com tudo ligado", "sem reinício em 10 min com o robô parado. Anotar a tensão", "Não ir para o chão"),
      ("Sensores (comando acima)", "aparece <code>fw 2.3.5</code>; <code>msg valid 1</code>; <code>ctl</code> abaixo de 20 ms; nenhum <code>[abort]</code>", "Ver a tabela de mensagens, no fim"),
      ("Câmera no dia 1 (liga e desliga 10 vezes)", "voltou em todas", "Repetir hoje; se falhar, não rodar o G"),
      ("Espaço livre (<code>df -h ~</code>)", "16 GB ou mais", "Chamar o remoto; só impede o G"),
      ("Área para B, D e E", "2 m livres à frente e à esquerda; 0,6 m atrás e à direita", "Não rodar"),
      ("Área para G, H e C", "2,3 m à frente e à esquerda; 1 m atrás e à direita", "Não rodar G, H nem C"))}
{obs(60)}""",
    software=lambda d: f"""<h1 class=new>@. Software e sensores</h1>
<p>Tudo roda na Orange Pi, dentro do <code>tmux</code>. Os dois primeiros itens são feitos por quem está no remoto.</p>
{cmd("tmux new -s lab" + chr(10) + "cd ~/holodex && . .venv/bin/activate")}
{todo("(remoto) Código e modelos copiados para a Orange Pi.",
      "(remoto) Previsões marcadas no git com data, <b>antes da primeira rodada</b>.",
      "Motive aberto e transmitindo, com o corpo rígido do robô visível. IMU conectada (ela e o encoder não funcionam juntos).")}
<p><b>Ensaio, nada se move</b> (cerca de 15 min):</p>{cmd("python -m hwlab.runtime.rehearsal")}
<p><b>Sensores, nada se move:</b></p>
{cmd("python -m hwlab.runtime.run --controller student --ckpt ~/holodex_models/runs/s25/last.pt " + chr(92) + chr(10) +
     "  --kf ~/holodex_models/runs/classical/kf2.pt --odom optitrack --imu-batch --dry-run --plan \"5:0,0,0\"")}
<p><b>Rodas no ar</b> (robô apoiado, rodas livres; <b>as rodas giram</b>):</p>
{cmd("python -m hwlab.runtime.run --controller ik --odom none --plan \"1:0,0,0;3:0.1,0,0;1:0,0,0\" --tag ar")}
{gate(("Ensaio", "termina em <code>REHEARSALOK</code>; <code>p99</code> abaixo de 20 ms", "Não seguir; remoto investiga"),
      ("Sensores", "aparece <code>fw 2.3.5</code>; <code>msg valid 1</code>; <code>ctl</code> abaixo de 20 ms; nenhum <code>[abort]</code>", "Ver a tabela de mensagens, no fim"),
      ("Rodas no ar", "as 4 giram para a frente, sem estalo", "Não ir para o chão: conferir cabos e encaixes"),
      ("5 V com as rodas girando", "sem reinício. Referência: o mínimo medido em dezembro foi 4,93 V", "Abaixo disso, avisar o remoto antes do chão"),
      ("Espaço livre (<code>df -h ~</code>)", "16 GB ou mais", "Não atrapalha hoje; liberar antes do dia 2"))}

<h2>Área no chão</h2>
<p>O robô sai da marca para a <b>frente</b> e para a <b>esquerda</b>; o canto mais longe fica a 1,41 m.</p>
{gate(("Área livre", "2 m livres à frente e à esquerda; 0,6 m atrás e à direita", "Não rodar"),
      ("Marca no chão", "fita mostra o centro do robô e para onde ele aponta", "Refazer a fita"))}
{obs(18)}""",
    calib=lambda d: f"""<h1 class=new>@. Calibração do dia</h1>
<p>Refazer em <b>cada dia</b>, e sempre que um marcador se mexer ou o corpo rígido for recriado no Motive.</p>
<h2>@.1 OptiTrack (o robô anda 45 cm e dá uma volta no lugar)</h2>
{cmd('R="python -m hwlab.runtime.run --controller ik --odom none --truth optitrack --rb-id 1"' + chr(10) +
     '$R --bounds 0.9 --tag calfwd  --plan "1:0,0,0;3:0.15,0,0;1.5:0,0,0"      # medir com a trena quanto andou' + chr(10) +
     '$R --bounds 0.9 --tag calspin --plan "1:0,0,0;12.566:0,0,-0.5;1.5:0,0,0"' + chr(10) +
     "python -m hwlab.runtime.calib_mocap --fwd <pasta calfwd> --spin <pasta calspin> --tape-mm <trena em mm>")}
{gate(("Trecho reto", "anda mais de 30 cm e gira menos de 2° (o programa confere)", "Não salva. Conferir roda e encaixe, repetir"),
      ("Trena contra OptiTrack", "diferença de até 1%", "Medir de novo; se persistir, recalibrar o Motive"),
      ("Giro", "sem <code>WARNING</code> (ajuste até 20 mm)", "Repetir o giro uma vez; anotar"))}
<h2>@.2 Escala da IMU (3 voltas no lugar para cada lado, 2 vezes; cerca de 8 min)</h2>
{cmd(LB + "imu " + CAL + chr(10) + "python -m hwlab.runtime.imu_scale $(ls -d ~/holodex_runs/*_imu_*w_r* | tail -4) --out ~/holodex_runs/imu_scale.json")}
{sheet("imu", reps=2)}
{gate(("Resultado", "<code>written:</code> e diferença entre rodadas de até 0,3%", "<code>NOT written</code>: repetir as 4. Nunca usar o valor de outro dia"),)}
<h2>@.3 Volta automática à marca (opcional)</h2>
{cmd("python -m hwlab.runtime.go_home " + CAL + " --dry-run    # só mede" + chr(10) + "python -m hwlab.runtime.go_home " + CAL + "              # O ROBÔ ANDA")}
{gate(("A 10 cm da marca, depois a 30 cm", "para a até 1,5 cm e 1° da marca, conferido com trena", "Pôr o robô à mão o dia todo"),)}
<p>Se passou, acrescentar <code>--auto-home</code> aos comandos dos blocos. <b>Usar o mesmo modo em todas as rodadas de um bloco.</b></p>
<p class=f>Modo escolhido: &nbsp; {box()} automático &nbsp;&nbsp; {box()} à mão</p>
{obs(12)}""",
    rounds=lambda d: f"""<h1 class=new>@. Como fazer cada rodada</h1>
<ol><li>Robô na marca. Área livre. Mão na chave.</li>
<li>Enter. O programa mostra <code>[mark]</code>, a distância até a marca: <b>aceitar até 2 cm e 1°</b>. Fora disso: <code>n</code>, depois <code>q</code>, arrumar o robô e voltar com <code>--from N</code> nessa mesma rodada.</li>
<li>Responder <code>y</code>. O robô liga os motores e anda.</li>
<li>Esperar <code>[sync]</code>. Marcar a linha na folha.</li></ol>
<p><b>Parar e continuar:</b> <code>q</code> no lugar do Enter; depois, o mesmo comando com <code>--from N</code>.
<b>Refazer uma rodada descartada</b>, no fim do bloco: mesmo comando com <code>--from N</code>, e <code>q</code> logo depois dela.
Anotar que houve repetição: a pasta descartada fica guardada, mas sai da análise.</p>

<p>Os comandos dos blocos usam <code>$C</code>. Definir <b>uma vez em cada terminal</b>, depois da calibração:</p>
{cmd('C="--calib $HOME/holodex_runs/calib_mocap.json --imu-scale $HOME/holodex_runs/imu_scale.json"')}
<h2>O que passa e o que não passa em uma rodada</h2>
<table class="grid"><thead><tr><th>O que aconteceu</th><th>Vale?</th><th>O que fazer</th></tr></thead>
<tr><td>Terminou, mesmo com erro grande ou balançando</td><td><b>Vale</b></td><td>Marcar "foi até o fim" e descrever</td></tr>
<tr><td><code>out of bounds</code>: saiu da área</td><td><b>Vale</b>, como abortada</td><td>Marcar "abortou"; não repetir</td></tr>
<tr><td>Cortado na chave porque balançava ou ia sair</td><td><b>Vale</b>, como abortada</td><td>Anotar o segundo aproximado e o motivo</td></tr>
{"" if d == 1 else "<tr><td>Bloco G: câmera perdida por mais de 8 s (<code>odometry invalid</code> ou <code>silent</code>)</td><td><b>Vale</b>, como abortada</td><td>É o que o bloco mede; não repetir</td></tr>"}
<tr><td>{"" if d == 1 else "Outros blocos: "}<code>odometry silent</code> ou <code>invalid</code>, por falha do OptiTrack</td><td>Descartar</td><td>Ver marcadores e Motive; repetir no fim</td></tr>
<tr><td>Pessoa ou objeto no caminho, queda de energia</td><td>Descartar</td><td>Repetir no fim do bloco</td></tr>
<tr><td><code>IMU silent</code>, <code>P4 silent</code></td><td>Descartar</td><td>Parar o bloco e conferir 5 V e cabos. Duas vezes no dia: chamar o remoto</td></tr>
<tr><td>Roda ou encaixe cedeu</td><td>Descartar</td><td><b>Interromper o bloco.</b> Consertar e refazer a régua; se a eficiência mudou, o bloco recomeça do zero</td></tr>
</table>
<p class=s>Em dúvida, não descartar: anotar o que se viu e decidir depois com o remoto.</p>

{FILM[d]()}""",
    gauge=lambda d: f"""<h1 class=new>@. Régua do piso</h1>
<p>Três quadrados em malha aberta, <b>antes e depois</b> dos blocos{"" if d == 1 else ", em cada piso"}. Mede quanto do comando vira movimento.</p>
{cmd(LB + "gauge --floor lab " + CAL + ("" if d == 1 else chr(10) + LB + "gauge --floor eva " + CAL + "      # no piso macio; na lona: --floor sabao") + chr(10) + REPLAY)}
<table class="runs gauge"><thead><tr><th>Piso</th><th>Quando</th><th class=o>frente, r1 / r2 / r3</th><th class=o>lado (<code>sideways</code>), r1 / r2 / r3</th><th class=o>Observação</th></tr></thead>
{"".join(f"<tr><td>{p}</td><td>{q}</td>" + f"<td class=o>{line()}</td>" * 3 + "</tr>" for p, q in GAUGE[d])}</table>
<table class="grid"><thead><tr><th>Eficiência de lado</th><th>O que significa</th></tr></thead>
<tr><td>perto de 0,97</td><td>Piso normal como em 18/12 (0,974 a 0,978)</td></tr>
<tr><td>0,80 ou mais</td><td>Previsão: aluno sem atrasos e Kalman a menos de 1 cm um do outro</td></tr>
<tr><td>entre 0,71 e 0,80</td><td>Sem previsão. Rodar assim mesmo</td></tr>
<tr><td>0,71 ou menos</td><td>Previsão: o Kalman erra 2 a 5 cm mais que o aluno sem atrasos</td></tr></table>
<p class=s>Antes e depois diferentes em mais de 0,02: conferir rodas e encaixes e avisar o remoto antes de seguir (limite prático desta folha, não é regra do protocolo).</p>
{obs(22)}""",
    A=lambda d: f"""<h1 class=new>@. Bloco A: atraso da IMU</h1>
<p>3 voltas por rodada. <b>Câmera desligada.</b> Piso normal.</p>{cmd(LB + "A --floor lab " + SC)}{volts()}
{sheet("A")}
{obs(16)}""",
    Blab=lambda d: f"""<h1 class=new>@. Bloco B: piso normal</h1>
<p>1 volta. Câmera desligada. No fim, repetir a régua (seção #gauge#).</p>{cmd(LB + "B --floor lab " + SC)}{volts()}
{sheet("B")}
{obs(16)}""",
    Beva=lambda d: f"""<h1 class=new>@. Bloco B: piso macio (só se já houver o piso)</h1>
{todo("Piso preso nas bordas, sem emenda que trave a roda.", "Marca a 75 cm das bordas de trás e da direita, na <b>mesma posição</b> da marca do chão (conferir com <code>go_home --dry-run</code>).", "Régua com <code>--floor eva</code> antes e depois (seção #gauge#).")}
{cmd(LB + "B --floor eva " + SC)}{volts()}
{sheet("B", "eva")}
{obs(10)}""",
    G=lambda d: f"""<h1 class=new>@. Bloco G: câmera no controle</h1>
{todo("A câmera passou no liga e desliga do dia 1 e há 16 GB livres.", "Piso macio retirado e régua do piso normal feita (seção #gauge#).", "Câmera e localização ligadas 10 min com o robô parado, sem reinício.", "Área maior (2,3 m e 1 m). <b>Ninguém andando na frente da câmera.</b>")}
{cmd("source /opt/ros/humble/setup.bash && bash hwlab/runtime/gicp_up.sh      # tem de terminar em: GICP up" + chr(10) + LB + "G --floor lab " + SC + chr(10) + "tmux kill-session -t gicp      # no fim: desliga a câmera")}
{volts()}{sheet("G")}
<p class=s>Cada rodada deve terminar com <code>[bag]</code> e cerca de 0,5 GB. Se aparecer <code>NOT RECORDED</code>, anotar: a rodada vale, mas ficou sem as imagens.
Pessoa que passou na frente da câmera: anotar sempre, mesmo que nada tenha acontecido.</p>
{obs(16)}""",
    H=lambda d: f"""<h1 class=new>@. Bloco H: sem posição</h1>
<p>O controlador só recebe rodas e IMU, como se a câmera tivesse falhado. O OptiTrack continua ligado, <b>só para medir</b>. 1 volta.</p>
{todo("Câmera desligada: <code>tmux kill-session -t gicp</code>.", "Área maior (2,3 m e 1 m).", "Não mexer no robô entre o <code>y</code> e o <code>[sync]</code>: ele não tem como saber que foi movido.")}
{cmd(LB + "H --floor lab $C")}{volts()}
{sheet("H")}
<p class=s>É normal a tela mostrar <code>msg valid 0</code> neste bloco. O Kalman sem atrasos deve passar uns 30 cm do ponto nos lados, e o aluno sem atrasos deve parar a uns 20 cm do início: <b>isso vale</b>, não repetir.</p>
{obs(16)}""",
    C=lambda d: f"""<h1 class=new>@. Bloco C: posição com erro (se sobrar tempo)</h1>
<p>Área maior (2,3 m e 1 m). Câmera desligada. O robô <b>vai</b> sair do caminho: nos alunos, 30 a 40 cm no fim, pela simulação.</p>{cmd(LB + "C --floor lab " + SC)}{volts()}
{sheet("C")}
{obs(14)}""",
    D=lambda d: f"""<h1 class=new>@. Bloco D: peso lateral (se sobrar tempo)</h1>
{todo("3 a 4 kg bem presos, a cerca de 11 cm do centro, do lado <b>esquerdo</b>.")}
<p class=f>Peso {line("20mm")} kg &nbsp; Distância do centro {line("20mm")} cm</p>{cmd(LB + "D --floor lab " + SC)}{volts()}
{sheet("D")}
{obs(14)}""",
    E=lambda d: f"""<h1 class=new>@. Bloco E: lona com sabão (sempre por último)</h1>
{todo("<b>Antes de molhar:</b> régua do piso normal (seção #gauge#) e escala da IMU do fim do dia (seção #end#).",
      "Lona esticada, com fita em toda a borda, sem dobras. Cobre o percurso com folga: pelo menos 2,5 × 2,5 m.",
      "Marca na <b>mesma posição</b> da marca do chão (conferir com <code>go_home --dry-run</code>).",
      "Pouca água com detergente, espalhada por igual, <b>sem poça e sem óleo</b>. Nada de borrifar perto do robô.",
      "Robô reposto <b>à mão</b>: não usar <code>--auto-home</code>. Cuidado para não escorregar.",
      "Reaplicar a mesma quantidade <b>a cada 5 rodadas</b> (linha grossa na tabela).")}
<p class=f>Água {line("20mm")} ml &nbsp; Detergente {line("20mm")} ml &nbsp; Reaplicado por vez {line("20mm")} ml</p>
{cmd(LB + "gauge --floor sabao " + CAL + "      # antes e depois" + chr(10) + LB + "B --floor sabao $C")}
<p><b>Acertar o sabão antes do bloco.</b> Começar com <b>pouco</b>, rodar <b>só a 1ª rodada</b> da régua (<code>q</code> depois dela) e olhar <code>sideways</code>. Mão firme na chave: liso demais, o robô pode sair da área.</p>
{gate(("Lado (<code>sideways</code>) na régua", "entre 0,70 e 0,87", "<b>Abaixo de 0,70, não rodar:</b> ninguém controla o robô. Passar pano e medir de novo. Acima de 0,87: pôr um pouco mais, uma vez"),)}
<p class=s>Acertado o sabão, fazer a régua completa (3 rodadas) e não mudar mais a quantidade: só reaplicar a cada 5 rodadas. Se mesmo assim ficar acima de 0,87, rodar e anotar.</p>
{volts()}
{sheet("B", "sabao")}
<p class=s>Parar se a lona enrugar ou for puxada pela roda: esticar, refazer a régua e anotar. Na tela, o bloco aparece como <code>sqB_sabao</code>.</p>
{obs(40)}""",
    end=lambda d: f"""<h1 class=new>@. Fim do dia</h1>
{todo("Régua do piso normal feita " + ("depois do último bloco" if d == 1 else "<b>antes de molhar a lona</b>") + " (seção #gauge#).", ("" if d == 1 else "<b>Também antes da lona</b>, no piso seco. ") + "Escala da IMU de novo: os mesmos dois comandos da seção #calib#.2, gravando em <b>outro arquivo</b>: <code>--out ~/holodex_runs/imu_scale_fim.json</code>.",
      "Conferir se os riscos entre rodas e eixos continuam alinhados.", *(["Limpar e secar roletes, rodas e chão. Não guardar o robô molhado."] if d == 2 else []), "(remoto) Copiar <code>~/holodex_runs</code> para outro computador e conferir os tamanhos, <b>antes</b> de desligar.",
      "Esperar o <code>[sync]</code>, desligar a chave e pôr a bateria para carregar.", *(["Anotar aqui embaixo o que ficou para o dia 2, com o número da rodada em que parou."] if d == 1 else []), "Fotografar ou escanear estas folhas e enviar, junto com os vídeos.")}
{gate(("Escala da IMU, início contra fim", "diferença de até 0,3%", "Anotar os dois valores: entra como ressalva"),
      ("Cópia dos dados", "mesmo número de pastas e mesmo tamanho", "Não apagar nada da Orange Pi"))}
{obs(20, "O que ficou para o dia 2" if d == 1 else "Observações")}""",
    verdict=lambda d: f'''<h1>@. O que confirma e o que contraria a previsão</h1>
<p>Isto se avalia <b>depois</b>, com os dados completos. Não serve para decidir se uma rodada vale: previsão errada também é resultado.</p>
<table class="grid"><thead><tr><th>Bloco</th><th>Confirma</th><th>Contraria</th></tr></thead>
{on(d, 1, """<tr><td><b>A</b>, aluno sem atrasos, em pacotes</td><td>balança mais de 0,5° em 4 ou 5 das 5 rodadas</td><td>em 0 ou 1 das 5 (2 ou 3: em aberto)</td></tr>""")}
{on(d, 1, """<tr><td><b>A</b>, aluno sem atrasos com IMU na hora; Kalman e aluno com atrasos, nos dois modos</td><td>até 0,5° em pelo menos 4 de 5</td><td>acima de 0,5° em 2 ou mais</td></tr>""")}
{on(d, 1, """<tr><td><b>A</b>, Kalman sem atrasos, em pacotes</td><td>balança menos da metade do aluno sem atrasos em pelo menos 4 de 5</td><td>em 3 ou menos</td></tr>""")}
{on(d, 1, """<tr><td><b>A</b>, erro no caminho, IMU na hora</td><td>Kalman 0,7 a 1,5 cm pior que o aluno com atrasos</td><td>Kalman igual ou melhor, ou mais de 2,5 cm pior</td></tr>""")}
<tr><td><b>B</b></td><td>diferença conforme a eficiência medida (tabela da seção #gauge#)</td><td>outra ordem, na eficiência medida</td></tr>
{on(d, 2, """<tr><td><b>G</b></td><td>todos a menos de 1 cm entre si no caminho</td><td>diferença acima de 1 cm, repetida, ou algum pior que a malha aberta</td></tr>""")}
{on(d, 2, """<tr><td><b>H</b></td><td>Kalman sem atrasos erra no caminho mais que o dobro do seu aluno, mas o aluno termina pelo menos 10 cm mais longe; Kalman e o seu aluno, a menos de 1 cm no caminho</td><td>ordem inversa, ou diferença acima de 1 cm, repetida, entre o Kalman e o seu aluno</td></tr>""")}
{on(d, 2, """<tr><td><b>C</b></td><td>o aluno sem atrasos se perde muito mais que o Kalman</td><td>aluno igual ou melhor</td></tr>""")}
{on(d, 2, """<tr><td><b>D</b></td><td>cada um muda menos de 0,5 cm em relação à previsão sem peso</td><td>mudança acima de 1 cm, repetida</td></tr>""")}
{on(d, 2, """<tr><td><b>E</b></td><td>quase empate entre Kalman e alunos, e todos melhores que a malha aberta. Erro esperado: 8 a 10 cm com lado em 0,86; 16 a 19 cm com 0,72</td><td>diferença acima de 2 cm entre Kalman e alunos, repetida, ou algum pior que a malha aberta</td></tr>""")}
</table>
<p>Com 5 rodadas, diferença pequena se escreve como "não distinguível", e não como empate. Números por rodada:</p>
{cmd("python -m hwlab.runtime.analyze_runs ~/holodex_runs/*_sq*" + chr(10) + "python sim/genesis/rl/real_replay.py --real ~/holodex_runs")}
<p class=s>Na saída, <code>osc</code> é o balanço em graus e <code>mean</code> é o erro no caminho em cm.</p>''',
    messages=lambda d: f'''<h1 class=new>@. Mensagens na tela</h1>
<table class="grid"><thead><tr><th>Mensagem</th><th>Significa</th><th>Fazer</th></tr></thead>
<tr><td><code>CUT THE POWER</code></td><td>a placa não confirmou a parada</td><td><b>Cortar na chave, já</b></td></tr>
<tr><td><code>P4 does not answer CFG</code></td><td>placa desligada ou porta ocupada por outro programa</td><td>Conferir cabo, e se há outro programa usando a placa</td></tr>
<tr><td><code>no BNO086 stream</code></td><td>IMU sem dados</td><td>Conferir o cabo; desligar, esperar 10 s e religar</td></tr>
<tr><td><code>no IMU samples after ENABLE</code></td><td>a IMU parou ao ligar os motores</td><td>Conferir 5 V; desligar, esperar 10 s e religar</td></tr>
<tr><td><code>calibration is for another marker pattern</code></td><td>o corpo rígido mudou no Motive</td><td>Refazer a seção #calib#</td></tr>
<tr><td><code>odometry silent / invalid</code></td><td>OptiTrack{"" if d == 1 else " (ou câmera, no G)"} perdido</td><td>Ver a seção #rounds#{" (descarta)" if d == 1 else ": no G vale, nos outros descarta"}</td></tr>
<tr><td><code>out of bounds</code></td><td>o robô passou do limite</td><td>Anotar; vale como abortada</td></tr>
<tr><td><code>tilted beyond --tilt-max</code></td><td>o robô inclinou demais</td><td>Parar e conferir rodas e piso antes de seguir</td></tr>
<tr><td><code>[limit] --wheel-max</code></td><td>as rodas chegaram ao limite de velocidade</td><td>Normal; anotar se forem muitos passos</td></tr>
{"" if d == 1 else """<tr><td><code>less than 5 GB free</code></td><td>sem espaço para gravar (G)</td><td>Chamar o remoto; não apagar rodadas</td></tr>
<tr><td><code>GICP not up</code>, <code>NO CAMERA</code></td><td>a câmera não subiu; nada rodou</td><td>Conferir USB e 5 V; continuar com <code>--from N</code></td></tr>"""}
<tr><td><code>--imu-scale is needed</code></td><td>falta a escala da IMU</td><td>Fazer a seção #calib#.2</td></tr></table>''',
    log=lambda d: f"""<h1>@. Registro livre do dia</h1>
<p>O que foi diferente do planejado, com hora: consertos, sustos, ruídos, mudanças de luz, pessoas na sala, ideias.</p>
{obs(105, "Observações gerais")}""",
)
DAYS = {1: "intro before software calib rounds gauge A Blab end verdict messages log", 2: "intro recheck calib rounds gauge Beva G H C D E end verdict messages log"}


def body(d):
    """The sections of that day, numbered; #name# in a text is the number of that section."""
    names = DAYS[d].split()
    return "\n\n".join(SEC[n](d).replace("@.", f"{i}.") for i, n in enumerate(names)), {n: str(i) for i, n in enumerate(names)}


CSS = """
@page { size: A4; margin: 13mm 12mm 14mm; @bottom-left { content: "@FOOT@"; font: 8pt 'Liberation Sans', sans-serif; color: #555 }
  @bottom-right { content: counter(page) " / " counter(pages); font: 8pt 'Liberation Sans', sans-serif; color: #555 } }
body { font: 9.6pt/1.35 'Liberation Sans', Arial, sans-serif; color: #111; margin: 0 }
h1 { font-size: 15pt; margin: 6mm 0 2mm; border-bottom: 1.2pt solid #111; padding-bottom: 1mm; break-after: avoid }
h1:first-child { margin-top: 0 } h1.new { break-before: page; margin-top: 0 }
h2 { font-size: 11.3pt; margin: 4mm 0 1.2mm; break-after: avoid } h3 { font-size: 10.5pt; margin: 0 0 1mm }
p { margin: 1.3mm 0 } p.s { font-size: 8.3pt; color: #333 } p.f { margin: 2.2mm 0 } ol { margin: 1mm 0; padding-left: 6mm } li { margin: .8mm 0 }
code, pre, td.t { font-family: 'Liberation Mono', monospace; font-size: 8pt }
pre { background: #f1f1f1; border-left: 2pt solid #777; padding: 1.4mm 2mm; margin: 1.3mm 0; font-size: 7.3pt; white-space: pre-wrap }
table { border-collapse: collapse; width: 100%; margin: 1.5mm 0 } tr { break-inside: avoid } th { text-align: left; font-size: 8.3pt; background: #e6e6e6 }
.grid td, .grid th, .gate td, .gate th, .runs td, .runs th { border: .5pt solid #888; padding: 1mm 1.4mm; vertical-align: middle } .grid, .gate { font-size: 8.8pt }
.gate td:first-child { width: 25% } .gate td:nth-child(2) { width: 25% } .gate td:nth-child(3) { width: 23% }
.n { width: 10mm; text-align: center !important } .gate .o { width: 30mm } .grid td.o { width: 50mm }
.runs { font-size: 8.3pt } .runs td { height: 5.6mm; padding: 0 1.2mm } .runs .m { width: 18mm } .runs .o { width: 46mm } .runs .t { white-space: nowrap } .runs tr.new td { border-top: 1.5pt solid #111 }
.runs.gauge td { height: 7mm } .runs.gauge .o { width: 45mm }
.todo { margin: 1mm 0 } .todo td { padding: .7mm 0; vertical-align: top } .todo td.b { width: 6.5mm } .cols > tbody > tr > td, .cols > tr > td { vertical-align: top; width: 50% } .cols .todo td.b { width: 6.5mm }
.warn { border: 1.6pt solid #b00000; padding: 2mm 3mm; margin: 3mm 0; break-inside: avoid } .warn h3 { color: #b00000 }
.obs { margin: 2mm 0; font-size: 9pt; break-inside: avoid }
input[type=checkbox] { appearance: auto; width: 3.5mm; height: 3.5mm; border: .8pt solid #111; margin: 0; vertical-align: -.5mm }
input { display: inline-block !important }
input[type=text] { appearance: auto; height: 5mm; border: 0; border-bottom: .5pt solid #888; font-size: 8.5pt; box-sizing: border-box; vertical-align: bottom } td input[type=text] { border: 0 }
textarea { appearance: auto; display: block; width: 100%; border: .6pt solid #777; margin-top: .8mm; font-size: 9pt; box-sizing: border-box }
"""

if __name__ == "__main__":
    for d in DAYS:
        text, num = body(d)
        for n, i in num.items():
            text = text.replace(f"#{n}#", i)
        title = f"HoloDex: checklist do dia {d}"
        out = os.path.join(HERE, f"checklist_dia{d}.pdf")
        HTML(string=f'<!doctype html><html lang="pt-BR"><head><meta charset="utf-8"><title>{title}</title><style>{CSS.replace("@FOOT@", title)}</style></head><body>{text}</body></html>'
             ).write_pdf(out, pdf_forms=True)
        print(out)
