# Protocolo do dia de laboratório (artigo CROS 2027, prazo 2027-01-11)

Escrito em 2026-12-21, **antes** de qualquer rodada. As previsões do simulador são fixadas por commit antes do dia; depois
dele, só se acrescentam resultados.

**Pergunta:** quando vale a pena um controle aprendido, se o clássico foi ajustado com o mesmo cuidado?

## 1. Controladores

| nome | o que é | arquivos |
|---|---|---|
| `ik` | malha aberta | — |
| `kf4` | Kalman ajustado com os atrasos do robô | `classical/kf4.pt` |
| `s23` | aluno treinado **sem** atrasos | `s23/last.pt` + `classical/kf.pt` |
| `s25` | aluno treinado **com** atrasos | `s25/last.pt` + `classical/kf2.pt` |

- Cada aluno só roda com o Kalman em que foi treinado. O runtime recusa o par errado.
- O s25 difere do s23 em três pontos: atrasos no treino, Kalman de base (kf2) e penalidade no movimento das rodas. O s24, sem a
  penalidade, entra só no simulador. **O teste no robô mostra que a receita corrigida funciona, não qual dos três pontos a corrigiu.**

## 2. Blocos, em ordem de prioridade

Percurso: quadrado de 1 m a 0,25 m/s (frente, esquerda, trás, direita), 1 s parado antes e 4 s depois.
**A ordem da tabela é a ordem de execução e de prioridade**: se o tempo acabar, corta-se de baixo para cima. O bloco A completo vale mais que
todos pela metade. Se o piso macio não chegar, o G passa à frente do B em piso macio (o B no piso normal roda de qualquer jeito).

| bloco | o que muda | condições | rodadas | tempo estimado |
|---|---|---|---|---|
| régua | nada: `ik`, mede o piso | 1 | 3 antes e 3 depois de cada piso | 10 min cada |
| **A. Atraso** | IMU na hora × em pacotes de 112 ms; 3 voltas | ik; kf4, s23 e s25 nos dois modos | 5 de cada = 35 | 2 h |
| **B. Piso** | piso macio (EVA firme ou carpete fino); 1 volta | ik, kf4, s23, s25 | 5 de cada = 20, **em cada piso** | 50 min por piso |
| **G. GICP real** | câmera e GICP no laço, OptiTrack só como verdade; 1 volta; mapa vazio a cada rodada; tudo gravado | kf4, s23, s25 | 5 de cada = 15 | 1 h |
| **C. Odometria com viés** | a pose dada ao controlador deriva 5 cm/s; 1 volta | kf4, s23, s25 | 5 de cada = 15, uma direção por rodada | 40 min |
| **D. Peso** | 3-4 kg presos a ~11 cm do centro, à esquerda | ik, kf4, s23, s25 | 5 de cada = 20 | 50 min |
| E. Sabão | lona fosca com água e detergente, só depois de tudo | como B | 20 | 1 h + limpeza |

- O bloco B também roda no **piso normal**, com 1 volta: é a comparação dele, e a de G, C e D.
- Os blocos A e B rodam com a **câmera desligada**: ela e o GICP pesam no processador e misturariam outro atraso ao que se quer medir.
- C é a versão sintética de G. Se G mostrar falhas de odometria em número suficiente, C é dispensável.
- O bloco A usa o firmware 2.3.5 nos dois modos. `--imu-batch` segura a IMU por software, e assim **só o atraso muda**.
- Não usar óleo: contamina os roletes e estraga as rodadas seguintes.

## 3. Previsões registradas

Simulador com a cadeia do robô e atraso de motor de 3 e 4 passos (o robô está em ~3,4).
Números finais: fila `lab1` do bb8 (`run_lab1.sh`). **A tabela da seção 3.1 tem de estar preenchida e commitada antes do dia.**

| | previsão | contaria contra |
|---|---|---|
| A1 | s23 com IMU em pacotes oscila (yaw rms de 0,5-3 Hz **acima de 1°**, perto de 1,2 Hz) em pelo menos 4 de 5 rodadas | 1 ou nenhuma em 5 |
| A2 | s23 com IMU na hora, kf4 e s25 nos dois modos ficam abaixo de 0,5° | qualquer um acima de 1° em 2 ou mais |
| A3 | com IMU na hora, kf4, s23 e s25 ficam próximos (caminho médio a menos de 1 cm entre si) | diferença maior, repetida |
| B | a diferença entre s23 e kf4 depende da eficiência do strafe do piso, seguindo a curva de 3.1 | ordem diferente da curva, na eficiência medida |
| G | a preencher com a fila `lab2`; o modelo de falhas do simulador é **mais otimista** que o GICP real, então o erro real deve ser maior | ordem dos controladores diferente da prevista |
| C | com viés, o s23 se perde muito mais que o kf4 | s23 igual ou melhor |
| D | a preencher com a fila `lab1` | |

- **A1 é a mais arriscada:** no simulador a oscilação não aparece com 3 passos de atraso (0,2°) e aparece com 4 (1,6°, mas com
  variação grande entre robôs). O robô está entre os dois. Em 18/12 ela apareceu em uma rodada (2,2°).
- **B não exige adivinhar o piso:** a régua mede a eficiência do strafe (linha `EFF`) e a previsão é lida na curva naquele ponto.
- Já se sabe que a malha aberta do robô gira 2-3° por volta e a do simulador quase nada. Não é previsão, é uma diferença declarada.

### 3.1 Números do simulador (preencher com `runs/lab1/`)

_Pendente._

## 4. Antes do dia

- [ ] Conversor de 5 V novo, ajustado em 5,1 V **antes** de ligar à placa. Anotar a tensão com os motores ligados.
- [ ] Encaixes das quatro rodas novos ou conferidos; marcar roda e eixo com caneta para ver se escorregam.
- [ ] Piso macio: ~2,5 × 2,5 m, uma peça só ou bem emendado, preso nas bordas.
- [ ] Peso de 3-4 kg com cinta; fita para a marca no chão; trena; balança de mala.
- [ ] Código e modelos na Orange Pi (a partir do notebook, na rede do laboratório):
  ```bash
  cd ~/holodex/rl && tar cz hwlab sim/genesis/rl/*.py firmware/wifi_test | ssh orangepi@150.164.212.230 'tar xz -C ~/holodex'
  cd ~/holodex/modelos && tar cz runs | ssh orangepi@150.164.212.230 'mkdir -p ~/holodex_models && tar xz -C ~/holodex_models'
  ```
- [ ] Previsões da seção 3.1 commitadas.
- [ ] Para o bloco G: conversor novo aprovado sem reinício da P4 (câmera e GICP ligados 10 min, robô parado) e 10 GB livres na Orange Pi.
- [ ] **Autorização do responsável para os movimentos novos:** 3 voltas com IMU em pacotes, viés de odometria, piso macio, peso lateral e **volta sozinho à marca** (`--auto-home`) e GICP real no laço.

## 5. No dia

**Papéis:** quem está no laboratório fica com a mão na chave e dá o Enter e o `y`, porque é quem vê o piso. O acompanhamento é por SSH e em
call. Rodar tudo dentro de `tmux new -s lab` na Orange Pi: se a conexão cair, a rodada continua até o fim, e **só a chave para o robô**.

Tudo na Orange Pi: `cd ~/holodex && . .venv/bin/activate`. Uma pessoa fica **com a mão na chave** em toda rodada.

1. **Área livre:** o robô chega a 1,41 m do início. Deixar 2 m para a frente e para a esquerda, e 0,6 m para trás e para a direita.
   **Nos blocos G e C, 2,3 m e 1 m:** no simulador os alunos saem até 50 cm do caminho. Sem esse espaço, não rodar G nem C.
2. **Firmware e sensores**, sem movimento: conferir `fw 2.3.5` no `[p4]` e se `ctl` fica abaixo de 20 ms.
   ```bash
   python -m hwlab.runtime.run --controller student --ckpt ~/holodex_models/runs/s25/last.pt --kf ~/holodex_models/runs/classical/kf2.pt \
     --odom optitrack --imu-batch --dry-run --plan "5:0,0,0"
   ```
3. **Calibração do OptiTrack**, com o robô na marca: seguir `python -m hwlab.runtime.calib_mocap --help`. Refazer se um marcador se mexer.
4. **Régua do piso:**
   ```bash
   python -m hwlab.runtime.lab_block gauge --floor lab --calib ~/holodex_runs/calib_mocap.json
   ```
5. **Blocos.** A ordem alternada já está pronta; `--list` só mostra. Antes de cada rodada, pôr o robô na marca (o programa diz a quantos
   cm e graus ele está; aceitar até 2 cm e 1°).
   ```bash
   python -m hwlab.runtime.lab_block A --floor lab --calib ~/holodex_runs/calib_mocap.json
   python -m hwlab.runtime.lab_block B --floor lab --calib ~/holodex_runs/calib_mocap.json   # piso normal, 1 volta
   python -m hwlab.runtime.lab_block B --floor eva --calib ~/holodex_runs/calib_mocap.json   # régua antes e depois
   source /opt/ros/humble/setup.bash && bash hwlab/runtime/gicp_up.sh                        # só para o G; a câmera fica ligada até o fim dele
   python -m hwlab.runtime.lab_block G --floor lab --calib ~/holodex_runs/calib_mocap.json
   tmux kill-session -t gicp                                                                # desliga a câmera antes de C e D
   python -m hwlab.runtime.lab_block C --floor lab --calib ~/holodex_runs/calib_mocap.json
   python -m hwlab.runtime.lab_block D --floor lab --calib ~/holodex_runs/calib_mocap.json   # com o peso preso
   ```
   Para continuar de onde parou: `--from N`.
   **Volta automática à marca:** com `--auto-home`, depois do Enter o robô anda sozinho até a marca (até 0,12 m/s, só com o OptiTrack) e
   a rodada seguinte ainda pede o `y`. Recusa se estiver a mais de 80 cm ou 45°; se parar no meio, pôr à mão. Usar só depois deste teste:
   ```bash
   python -m hwlab.runtime.go_home --calib ~/holodex_runs/calib_mocap.json --dry-run   # só mede; mover o robô à mão e conferir
   python -m hwlab.runtime.go_home --calib ~/holodex_runs/calib_mocap.json             # a 10 cm da marca, depois a 30 cm; conferir com trena
   ```
   Usar o mesmo modo (automático ou à mão) em todas as rodadas de um bloco. Não usar na lona com sabão.
6. **Esperar o `[sync]`** antes de desligar a chave: em 18/12 uma rodada se perdeu por isso.
7. Filmar pelo menos uma rodada de cada condição do bloco A, sem rostos.

**Cortar na chave se:** o robô oscilar com força crescente, sair da área, uma roda estalar ou soltar, ou alguém entrar no percurso.

## 6. Regras

- Rodada abortada **é resultado**: não apagar nem repetir. Anotar o motivo. O analisador a conta à parte.
- Só se descarta uma rodada por defeito alheio ao controlador (queda de energia, OptiTrack perdido, pessoa no caminho). Anotar **antes** de
  olhar os números, e repetir no fim do bloco.
- Defeito mecânico (roda, encaixe) interrompe o bloco. Depois do conserto, repetir a régua; se a eficiência mudou, o bloco recomeça.
- Não mudar ganhos, modelos nem parâmetros durante o dia.
- Anotar tensão da bateria no início e no fim de cada bloco.

## 7. Análise

```bash
python -m hwlab.runtime.analyze_runs ~/holodex_runs/*_sq*          # erro final e no caminho, por condição
python sim/genesis/rl/real_replay.py --real ~/holodex_runs         # mesmas métricas do simulador: osc, corner, lim, EFF
```

- Métricas principais: **A**, oscilação (`osc`); **B, G, C e D**, erro médio no caminho (`mean`). As outras são secundárias.
- Mostrar todas as rodadas em pontos, não só a média. Com 5 por condição, só se separam diferenças de ~2 desvios-padrão: diferença menor
  que isso é escrita como "não distinguível", e não como empate comprovado.
- As rodadas são de **um** robô: a variação medida é entre rodadas, não entre robôs.

## 8. O que declarar no artigo

- Nos blocos A a D, a odometria do controlador é o **OptiTrack degradado** (20 Hz, 80 ms, ruído). Só o bloco G usa o GICP.
- O atraso da IMU no bloco A é reproduzido por software, com o tempo do firmware 2.3.4. O viés do bloco C é sintético.
- Tudo a 0,25 m/s, com um robô e um tipo de roda.
