# Protocolo do dia de laboratório (artigo CROS 2027, prazo 2027-01-11)

Escrito em 2026-12-21, **antes** de qualquer rodada. As previsões do simulador são fixadas por commit antes do dia; depois
dele, só se acrescentam resultados.

**Pergunta:** quando vale a pena um controle aprendido, se o clássico foi ajustado com o mesmo cuidado?

**Folhas para o dia** (roteiro, checklist, o que passa, observações): `docs/checklist_lab/checklist_dia1.pdf` (preparação, A e B no piso normal) e `checklist_dia2.pdf` (B no piso macio, se já houver o piso, G, H, C, D e E), gerados por `build.py` na mesma pasta.

## 1. Controladores

| nome | o que é | arquivos |
|---|---|---|
| `ik` | malha aberta | — |
| `kf4` | Kalman ajustado com os atrasos do robô | `classical/kf4.pt` |
| `kf2` | Kalman ajustado com os atrasos na faixa larga de piso (rolamento 1e-4 a 7e-3), sem objetos em movimento; **só no bloco B** | `classical/kf2.pt` |
| `s23` | aluno treinado **sem** atrasos | `s23/last.pt` + `classical/kf.pt` |
| `s25` | aluno treinado **com** atrasos | `s25/last.pt` + `classical/kf2.pt` |
| `s28` | aluno treinado com os atrasos e as **mesmas falhas de odometria do kf4** (RES-F); **só no bloco G** | `s28/last.pt` + `classical/kf4.pt` |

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
| **A. Atraso** | IMU na hora × em pacotes de 112 ms; 3 voltas | ik; kf4, s23 e s25 nos dois modos; `kf0` (o Kalman sem atrasos, base do s23) só em pacotes | 5 de cada = 40 | ~2 h 20 |
| **B. Piso** | piso macio (EVA firme ou carpete fino); 1 volta | ik, kf4, kf2, s23, s25 | 5 de cada = 25, **em cada piso** | ~1 h por piso |
| **G. GICP real** | câmera e GICP no laço, OptiTrack só como verdade; 1 volta; mapa vazio a cada rodada; tudo gravado | kf4, s23, s25, s28 | 5 de cada = 20 | 1 h 20 |
| **H. Sem odometria** | nenhuma pose: só rodas e IMU; OptiTrack só como verdade; câmera desligada; 1 volta | kf4, s28, kf0, s23 | 5 de cada = 20 | 50 min |
| **C. Odometria com viés** | a pose dada ao controlador deriva 5 cm/s; 1 volta | kf4, s23, s25 | 5 de cada = 15, uma direção por rodada | 40 min |
| **D. Peso** | 3-4 kg presos a ~11 cm do centro, à esquerda | ik, kf4, s23, s25 | 5 de cada = 20 | 50 min |
| **E. Sabão** | lona esticada com água e detergente, só depois de tudo; `lab_block B --floor sabao` | como B | 25 | 1 h 15 + limpeza |

- O kf2 entra no B porque s23 e s25 treinaram na mesma faixa larga: sem ele, uma vantagem dos alunos em piso escorregadio poderia ser só a faixa de preparo. Incluído em 2026-12-23, antes de qualquer rodada.
- O `kf0` entrou no A em 2026-12-30, antes de qualquer rodada: é o controlador clássico que também não viu os atrasos. Sem ele, a pergunta "quanto custa um atraso não modelado" só teria o lado do aluno. No `lab_block` ele carrega `kf.pt`.
- O bloco B também roda no **piso normal**, com 1 volta: é a comparação dele, e a de G, C e D.
- Os blocos A e B rodam com a **câmera desligada**: ela e o GICP pesam no processador e misturariam outro atraso ao que se quer medir.
- C é a versão sintética de G. Se G mostrar falhas de odometria em número suficiente, C é dispensável.
- O bloco A usa o firmware 2.3.5 nos dois modos. `--imu-batch` segura a IMU por software, e assim **só o atraso muda**.
- **E confirmado em 2027-01-01, antes de qualquer rodada** (lona já comprada): roda sempre, por último; faltando tempo, corta-se D e depois C. Não substitui o piso macio: o sabão tira aderência, o piso macio freia os roletes.
  Previsão (caminho [cm], 1 volta; fila `lab3`, 2027-01-01, sorteios 51-53, 3 e 4 passos), lida na eficiência de lado que a régua medir. O atrito da lona não é conhecido:

  | atrito simulado | eficiência de lado | ik | kf4 | kf2 | s23 | s25 |
  |---|---|---|---|---|---|---|
  | 0,35 | 0,89 | 8,2-8,9 | 4,0-4,3 | 3,4-3,8 | 3,3-3,9 | 3,4-3,9 |
  | 0,25 | 0,88 | 9,2-9,8 | 5,2-5,9 | 4,7-5,2 | 4,6-5,5 | 5,0-5,5 |
  | 0,18 | 0,86 | 11,1-11,9 | 8,1-9,6 | 8,0-9,7 | 7,7-9,1 | 7,7-8,3 |
  | 0,12 | 0,70-0,75 | 21,0-22,0 | 17,9-18,5 | 16,4-18,4 | 16,5-18,4 | 16,1-17,9 |
  | 0,08 | 0,42-0,46 | 38-41 | 34-36 | 36-40 | 40-44 | 35-38 |
  | 0,06 | 0,30-0,33 | 46-50 | 42-43 | 46-50 | 50-55 | 46-47 |

  Quase empate em toda a faixa. Conta contra: diferença acima de 2 cm entre o kf4 e um aluno, repetida, ou algum pior que a malha aberta.
  **Limite: só rodar com a régua entre 0,70 e 0,87.** Abaixo, ninguém segue o percurso e o robô pode sair da área: tirar sabão e medir de novo, antes de qualquer rodada do bloco. Régua do piso normal e escala da IMU do fim do dia são feitas antes de molhar.
- **H entrou em 2027-01-01, antes de qualquer rodada.** São dois pares, cada Kalman com o aluno feito sobre ele. Previsão (`lab3`, sorteios 51-53, 3 e 4 passos, 1 volta):

  | | kf4 | s28 | kf0 | s23 | ik |
  |---|---|---|---|---|---|
  | caminho [cm] | 4,6-4,9 | 4,4-4,6 | 13,5-13,9 | 4,9-5,5 | 7,1-7,7 |
  | erro final [cm] | 1,5-1,8 | 4,0-5,0 | 1,4-1,9 | 20,5-21,5 | 3,2-3,9 |

  Confirma: (1) kf0 erra no caminho mais que o dobro do s23; (2) s23 termina pelo menos 10 cm mais longe que o kf0; (3) kf4 e s28 a menos de 1 cm no caminho. Conta contra: ordem inversa em (1) ou (2), ou diferença acima de 1 cm, repetida, em (3).
  O erro final depende do sentido do percurso (no quadrado espelhado simulado, o s25 terminou a 4,2 cm): vale só para este quadrado. O ik vem da régua do dia.
  **Depende do piso:** sem pose, o Kalman usa a eficiência de lado com que foi ajustado (kf0 0,75; kf4 0,88) e passa do ponto se o piso escorregar menos. A simulação tem 0,92; em 18/12 o robô fez 0,97. Com 0,97, os erros de kf0 e kf4 no caminho devem ser **maiores** que os da tabela: ler (1) e (2) como estão, e (3) só se a régua der até 0,94.
  O tamanho do erro final do s23 também depende do treino: com outras sementes, 3,5 e 7,7 cm em vez de 15,5 (avaliação de 31/12). O teste vale para esta rede, não para a receita.
- Não usar óleo: contamina os roletes e estraga as rodadas seguintes.

### 2.1 Bloco opcional F: calibração do piso (incluído em 2026-12-25, antes de qualquer rodada)

**Só roda se A, B, G, C e D terminarem**, e antes do E, que molha o piso. Não muda a ordem nem as condições dos outros blocos.

**Pergunta:** medir o escorregamento do piso antes da rodada ajuda o Kalman, e quanto atrapalha usar a medida de outro piso?

| condição | o que é |
|---|---|
| `kf4` | parte do valor ajustado, como em todos os blocos |
| `kf4_cal-own` | parte do escorregamento medido **neste** piso |
| `kf4_cal-other` | parte do escorregamento medido no **outro** piso, de propósito |

- **Medida (`lab_block slip`):** o próprio Kalman dirige 1,5 m para a esquerda, volta, 1,5 m para a frente e volta, 6 s por trecho a 0,25 m/s (o último trecho só traz o robô de volta, não entra na conta). Três medidas por piso; a rodada n usa a medida n.
- **Percurso:** 1,5 m para a esquerda e volta, igual nas três condições, 5 rodadas de cada, intercaladas, em cada piso = 30 rodadas. O quadrado não foi escolhido porque separa menos as condições na simulação.
- **Área:** o robô vai a 1,5 m do início para a esquerda (medida e percurso) e para a frente (só a medida). Deixar 2,2 m livres nesses dois lados e 0,6 m atrás e à direita. O piso macio de 2,5 × 2,5 m é justo: marca a 0,5 m das duas bordas; com 2,7 m sobra folga. O programa aborta a 1,9 m do início.
- **Tempo: ~1 h 40.** Conta: 36 min por piso para as 15 rodadas, no ritmo previsto para o bloco B (25 rodadas em 1 h), ~8 min por piso para as três medidas e ~10 min para trocar o piso. É estimativa; nada disso foi cronometrado no robô.
- **Autorização:** a manobra de medida e o percurso de 1,5 m são movimentos novos. Precisam de autorização do responsável **no dia**; sem ela o bloco não roda.
- **Odometria:** OptiTrack degradado no lugar do GICP, como em A a D. Fica escrito no arquivo da medida e no `meta.json` de cada rodada.

**Previsão do simulador** (caminho [cm], sorteios 81 / 82, 160 robôs por condição; "outro" é a medida feita em 2e-3 para o piso 5e-4, e em 5e-4 para os demais):

| piso simulado (eficiência do strafe) | kf4 | cal-own | cal-other |
|---|---|---|---|
| 5e-4 (0,92) | 3,7 / 3,6 | 3,4 / 3,3 | 6,3 / 7,1 |
| 2e-3 (0,81) | 5,5 / 5,7 | 4,5 / 4,7 | 6,7 / 7,3 |
| 2,5e-3 (0,76) | 8,2 / 8,6 | 5,9 / 5,8 | 10,2 / 10,9 |

- No piso bom não se espera diferença entre `kf4` e `cal-own`; no escorregadio, 1 a 2,5 cm a favor da medida. A medida do outro piso deve ser a pior nos dois. Se o piso macio tiver eficiência acima de ~0,85, o bloco não tem o que mostrar: conferir na régua (`EFF`) antes de começar.
- **Ressalva:** na simulação, a calibração **não passou** no critério fixado antes para substituir o kf4: perdeu 0,34 no piso 1e-3, com limite de 0,30. Por isso o kf4 continua sendo o Kalman do artigo, e este bloco só descreve quando medir ajuda ou atrapalha.

## 3. Previsões registradas

Simulador com a cadeia do robô e atraso de motor de 3 e 4 passos (o robô está em ~3,4).
Números finais: fila `lab1` do bb8 (`run_lab1.sh`). **A tabela da seção 3.1 tem de estar preenchida e commitada antes do dia.**

| | previsão | contaria contra |
|---|---|---|
| A1 | s23 com IMU em pacotes oscila (yaw rms de 0,5-3 Hz **acima de 0,5°**, perto de 1,2 Hz) em pelo menos 4 de 5 rodadas | 1 ou nenhuma em 5 |
| A2 | s23 com IMU na hora, kf4 e s25 nos dois modos ficam abaixo de 0,5° | qualquer um acima de 0,5° em 2 ou mais |
| A4 | kf0 em pacotes oscila menos da metade do s23 em pacotes da mesma volta da ordem (r1 a r5) em pelo menos 4 de 5. Limite relativo porque o kf0 já fez 0,3-0,4° no robô e tem só ~2 dB de margem (2026-12-30, antes de qualquer rodada) | menos da metade em 3 ou menos |
| A3 | com IMU na hora, em 3 voltas, o caminho médio do kf4 fica acima do s25, por 0,7 a 1,5 cm na simulação; o s23 fica entre os dois. (Trocada em 2026-12-30, antes de qualquer rodada: a versão anterior, "todos a menos de 1 cm", contrariava a própria simulação de 3 voltas) | kf4 igual ou melhor que o s25, ou mais de 2,5 cm pior. Se o intervalo de 95% da diferença incluir zero, fica em aberto |
| B | a diferença entre s23 e kf4 depende da eficiência do strafe do piso, seguindo a curva de 3.1: menos de 1 cm até 0,80 e o kf4 2-5 cm pior de 0,71 para baixo | ordem diferente da curva, na eficiência medida |
| G | com o GICP no laço, os três ficam a menos de 1 cm entre si no caminho (3-4 cm) e abaixo da malha aberta (7-8). O modelo de falhas do simulador é **mais otimista** que o GICP real, então o erro real deve ser maior; nenhuma ordem entre os três é prevista | um dos três pior que a malha aberta, ou diferença acima de 1 cm, repetida |
| C | com viés, o s23 se perde muito mais que o kf4 | s23 igual ou melhor |
| D | peso lateral quase não muda nada: cada controlador a menos de 0,5 cm do seu valor sem peso, em 3.1 | mudança acima de 1 cm, repetida |

- **A1 é a mais arriscada:** no simulador a oscilação não aparece com 3 passos de atraso (0,2°) e aparece com 4 (1,7-1,8° em 3 voltas; 80% dos
  robôs entre 1,1 e 1,9°). O robô está entre os dois. Em 18/12 ela apareceu em uma rodada (2,2°).
- **B não exige adivinhar o piso:** a régua mede a eficiência do strafe (linha `EFF`) e a previsão é lida na curva naquele ponto.
- Já se sabe que a malha aberta do robô gira 2-3° por volta e a do simulador quase nada. Não é previsão, é uma diferença declarada.

### 3.1 Números do simulador

Preenchido em 2026-12-22. **Condição: escala da IMU corrigida, a mesma para todos os controladores** (`--imu-scale`, resíduo de até ±0,3%), decisão do
operador em 2026-12-22, antes de qualquer rodada. Fonte: `runs/gyrocal/*_cal_{51,52,53}`. A versão sem correção (`*_meas_*`) está no commit bfc93bf; a única
diferença maior é a oscilação do s23 com 4 passos (0,8-0,9° sem correção). Cada valor é a faixa das medianas de 80 robôs, entre atraso de motor de 3 e
4 passos e entre os três sorteios. Piso `rr0.0005`, salvo indicação.

**Corrigido em 2026-12-30, antes de qualquer rodada:** as linhas do bloco A tinham os números de **1 volta**, e o teste é de 3. Os de agora são os de 3 voltas, dos mesmos arquivos.

| bloco, medida | ik | kf4 | s23 | s25 |
|---|---|---|---|---|
| A, IMU na hora: oscilação [°] | 0,0 | 0,1 | 0,1 | 0,1 |
| A, IMU em pacotes, **3 passos**: oscilação [°] | — | 0,1 | **0,2** | 0,1 |
| A, IMU em pacotes, **4 passos**: oscilação [°] | — | 0,1 | **1,7-1,8** (80% dos robôs: 1,1 a 1,9) | 0,1 |
| A, IMU na hora: caminho [cm], 3 voltas | 7,7-8,3 | 4,0-4,3 | 3,2-3,7 | 2,8-3,3 |
| A, IMU em pacotes: caminho [cm], 3 voltas | — | 3,8-4,1 | 3,3-6,0 | 2,8-3,4 |
| G, GICP simulado: caminho [cm], 1 volta | 7,2-7,7 | 3,5-4,2 | 3,1-3,7 | 3,1-3,6 |
| C, viés de 5 cm/s: caminho [cm] | 7,2-7,7 | 5,9-7,0 | 13,6-15,1 | 12,9-17,6 |
| C, viés de 5 cm/s: erro final [cm] | 3,2-3,9 | 12,0-12,5 | 38,5-41,9 | 29,5-32,7 |
| D, peso lateral: caminho [cm] | 7,1-7,7 | 3,4-3,6 | 2,7-3,1 | 2,8-3,1 |
| D, sabão (só se houver lona): caminho [cm] | 11,4-12,7 | 7,6-8,9 | 6,9-9,2 | 7,4-8,9 |

**kf0 em pacotes, 3 voltas** (`gate_floor`, piso ideal, escala da IMU em ±2%): oscilação 0,1°, caminho 2,0-2,1 cm. Em 18/12 o robô fez 0,3-0,4° e 2,1 cm.

**Coluna do s28 (RES-F)**, simulada em 2026-12-28 (`run_resf_g.sh`, mesmos sorteios e condições; kf4, s23 e s25 repetem a tabela), antes de qualquer rodada:

| medida | kf4 | s28 |
|---|---|---|
| G, GICP simulado: caminho [cm] | 3,6-4,1 | **3,6-3,9** |
| G: erro final [cm] | 2,2-3,4 | 3,5-4,3 |
| C, viés de 5 cm/s: caminho [cm] | 6,3-7,3 | **5,1-5,7** |
| C: erro final [cm] | 11,8-12,6 | 10,2-11,6 |

**Previsão G para o s28:** empata com o kf4 no caminho (menos de 1 cm entre si) e termina ~1 cm mais longe. Conta contra: diferença acima de 1 cm, repetida.
O s28 é o par justo do kf4: mesmo Kalman de base e mesmas falhas de odometria no preparo. No C ele só foi simulado; no robô, 5 rodadas a mais (~15 min) se sobrar tempo.

**Curva do bloco B** (caminho [cm], 1 volta, contra a eficiência do strafe medida pela régua):

| eficiência do strafe | ik | kf4 | kf2 | s23 | s25 |
|---|---|---|---|---|---|
| 0,94 (piso ideal) | 6,3-6,8 | 3,0-3,2 | 2,3-2,4 | 2,3-2,7 | 2,6-2,9 |
| 0,92 | 7,2-7,7 | 3,2-3,4 | 2,5-2,7 | 2,6-3,0 | 2,8-3,0 |
| 0,89 | 8,3-8,8 | 3,4-3,7 | 2,6-2,8 | 2,7-3,1 | 2,8-3,1 |
| 0,80 | 11,9-12,6 | 4,1-4,5 | 3,2-3,5 | 3,3-4,1 | 3,3-3,6 |
| 0,71 | 16,5-18,2 | 8,4-8,9 | 5,9-6,3 | 5,7-6,5 | 5,4-6,0 |
| 0,62 | 21,3-23,7 | 14,1-14,6 | 10,2-10,8 | 9,5-10,3 | 9,6-10,7 |
| 0,54 | 25,7-27,8 | 19,3-20,0 | 16,4-16,9 | 15,0-15,9 | 15,3-16,3 |

Ressalvas, escritas antes do dia:

- **O simulador não alcança o piso de 18/12.** Lá o robô fez 0,974-0,978 de lado; o piso ideal simulado faz 0,94 (em 15/12 o robô chegou a 0,88). Se a
  régua der acima de 0,94, usar a linha de 0,94 e declarar que é extrapolação.
- **A1 pode falhar pelo próprio simulador:** com 4 passos a mediana é 1,7-1,8°, bem acima do limiar de 0,5°, mas com 3 passos é 0,2°, abaixo dele, e o robô está entre os dois.
  **Limiar mudado de 1° para 0,5° em 2026-12-30, antes de qualquer rodada** (decisão do operador). O motivo escrito na hora, "1° fica quase no teto do que o simulador prevê", estava **errado**: usava os números de 1 volta.
  O limiar de 0,5° continua: separa os dois casos (90% dos robôs até 0,4° com 3 passos; 90% acima de 1,1° com 4) e é o mesmo limite dos demais em A2.
- **A vantagem dos alunos abaixo de 0,75 não prova que aprender ajuda:** s23 e s25 treinaram com rolamento de 1e-4 a 7e-3, e o kf4 foi ajustado só de 1e-4 a 2e-3.
  O kf2, ajustado na faixa larga, fecha ~85% dessa distância a 0,62 (`rhi`, 2026-12-23), mas falha com odometria ruim.
- A coluna do kf2 veio da fila `kfcal` (3 sorteios, atrasos de 3 e 4 passos, IMU corrigida) e entrou em 2026-12-23, antes de qualquer rodada.
- **Previsão para o B: a diferença entre os alunos e o kf2 deve ser pequena.** Na simulação, abaixo de 0,75, a vantagem deles sobre o kf2 é de no máximo ~1,5 cm (a 0,54). Uma vantagem só contra o kf4 mede a faixa de ajuste.
- No C, a malha aberta termina mais perto que todos, porque não usa a odometria.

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
- [ ] **Ensaio na Orange Pi, sem movimento e sem robô**, depois de copiar o código (~15 min; não abre a serial): roda os comandos de todos os blocos com P4 e odometria falsas e passa as gravações pelos analisadores. Tem de terminar em `REHEARSALOK`; conferir `p99` do controlador abaixo de 20 ms.
  ```bash
  cd ~/holodex && . .venv/bin/activate && python -m hwlab.runtime.rehearsal
  ```
- [ ] Previsões da seção 3.1 commitadas.
- [ ] Para o bloco G: conversor novo aprovado sem reinício da P4 (câmera e GICP ligados 10 min, robô parado) e **16 GB livres** na Orange Pi (`df -h ~`): são 20 rodadas de ~0,5 GB (1,1 GB/min), e o programa recusa gravar com menos de 5 GB livres.
- [ ] **Autorização do responsável para os movimentos novos:** 3 voltas com IMU em pacotes, sem odometria, viés de odometria, piso macio, peso lateral e **volta sozinho à marca** (`--auto-home`), GICP real no laço e **3 voltas seguidas no lugar a 0,5 rad/s** (escala da IMU).
      Se houver tempo para o bloco F: **medida do piso** (1,5 m para a esquerda, volta, 1,5 m para a frente, volta) e percurso de 1,5 m de lado.
- [ ] Para o bloco F, sem movimento: `python -m hwlab.runtime.floor_slip_check --kf ~/holodex_models/runs/classical/kf4.pt --loop` na Orange Pi (~1 min, P4 e odometria falsas) termina em `FLOORSLIPOK`.

## 5. No dia

**Papéis:** quem está no laboratório fica com a mão na chave e dá o Enter e o `y`, porque é quem vê o piso. O acompanhamento é por SSH e em
call. Rodar tudo dentro de `tmux new -s lab` na Orange Pi: se a conexão cair, a rodada continua até o fim, e **só a chave para o robô**.

Tudo na Orange Pi: `cd ~/holodex && . .venv/bin/activate`. Uma pessoa fica **com a mão na chave** em toda rodada.

1. **Área livre:** o robô chega a 1,41 m do início. Deixar 2 m para a frente e para a esquerda, e 0,6 m para trás e para a direita.
   **Nos blocos G, H e C, 2,3 m e 1 m:** no simulador os alunos saem até 50 cm do caminho. Sem esse espaço, não rodar G, H nem C.
2. **Firmware e sensores**, sem movimento: conferir `fw 2.3.5` no `[p4]` e se `ctl` fica abaixo de 20 ms.
   ```bash
   python -m hwlab.runtime.run --controller student --ckpt ~/holodex_models/runs/s25/last.pt --kf ~/holodex_models/runs/classical/kf2.pt \
     --odom optitrack --imu-batch --dry-run --plan "5:0,0,0"
   ```
3. **Calibração do OptiTrack**, com o robô na marca: seguir `python -m hwlab.runtime.calib_mocap --help`. Refazer se um marcador se mexer.
   **Escala da IMU**, logo depois: o robô **gira no lugar**, 3 voltas para cada lado, duas vezes (4 rodadas de 44 s, ~8 min). Deixar 0,6 m livre em volta.
   ```bash
   python -m hwlab.runtime.lab_block imu --calib ~/holodex_runs/calib_mocap.json
   python -m hwlab.runtime.imu_scale ~/holodex_runs/*_imu_*w_r* --out ~/holodex_runs/imu_scale.json
   ```
   Ele recusa se as rodadas discordarem mais de 0,3%. Não usar valores de outro dia. **Repetir no fim do dia** e comparar: é o que
   mostra que a escala ficou estável. Os blocos A, B, G, C e D não rodam sem `--imu-scale`.
4. **Régua do piso:**
   ```bash
   python -m hwlab.runtime.lab_block gauge --floor lab --calib ~/holodex_runs/calib_mocap.json
   ```
5. **Blocos.** A ordem alternada já está pronta; `--list` só mostra. Antes de cada rodada, pôr o robô na marca (o programa diz a quantos
   cm e graus ele está; aceitar até 2 cm e 1°).
   ```bash
   S=~/holodex_runs/imu_scale.json
   python -m hwlab.runtime.lab_block A --floor lab --calib ~/holodex_runs/calib_mocap.json --imu-scale $S
   python -m hwlab.runtime.lab_block B --floor lab --calib ~/holodex_runs/calib_mocap.json --imu-scale $S   # piso normal, 1 volta
   python -m hwlab.runtime.lab_block B --floor eva --calib ~/holodex_runs/calib_mocap.json --imu-scale $S   # régua antes e depois
   source /opt/ros/humble/setup.bash && bash hwlab/runtime/gicp_up.sh                        # só para o G; a câmera fica ligada até o fim dele
   python -m hwlab.runtime.lab_block G --floor lab --calib ~/holodex_runs/calib_mocap.json --imu-scale $S
   tmux kill-session -t gicp                                                                # desliga a câmera antes de H, C e D
   python -m hwlab.runtime.lab_block H --floor lab --calib ~/holodex_runs/calib_mocap.json --imu-scale $S
   python -m hwlab.runtime.lab_block C --floor lab --calib ~/holodex_runs/calib_mocap.json --imu-scale $S
   python -m hwlab.runtime.lab_block D --floor lab --calib ~/holodex_runs/calib_mocap.json --imu-scale $S   # com o peso preso
   ```
   Para continuar de onde parou: `--from N`.
   **Bloco opcional F** (seção 2.1), com autorização. Medir os dois pisos primeiro, para trocar o piso uma vez a mais só:
   ```bash
   C="--calib $HOME/holodex_runs/calib_mocap.json --imu-scale $S"; R=~/holodex_runs
   python -m hwlab.runtime.lab_block slip --floor lab $C                                     # piso normal: O ROBÔ ANDA
   python -m hwlab.runtime.lab_block slip --floor eva $C                                     # depois de pôr o piso macio
   python -m hwlab.runtime.lab_block F --floor eva $C --slip-own $R/*_slip_eva_r*/floor_slip.json --slip-other $R/*_slip_lab_r*/floor_slip.json
   python -m hwlab.runtime.lab_block F --floor lab $C --slip-own $R/*_slip_lab_r*/floor_slip.json --slip-other $R/*_slip_eva_r*/floor_slip.json   # sem o piso macio
   ```
   Uma medida recusada (pose perdida, salto, valor impossível) grava só `floor_slip_refused.json`, que nenhuma rodada aceita. Repetir a medida é permitido; anotar.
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

- Métricas principais: **A**, oscilação (`osc`); **B, G, H, C, D e F**, erro médio no caminho (`mean`); no **H**, também o erro final (`final`). As outras são secundárias.
- Mostrar todas as rodadas em pontos, não só a média. Com 5 por condição, só se separam diferenças de ~2 desvios-padrão: diferença menor
  que isso é escrita como "não distinguível", e não como empate comprovado.
- As rodadas são de **um** robô: a variação medida é entre rodadas, não entre robôs.

## 8. O que declarar no artigo

- Nos blocos A a D e no F, a odometria do controlador é o **OptiTrack degradado** (20 Hz, 80 ms, ruído). Só o bloco G usa o GICP, e o H não usa pose nenhuma.
- A escala do giroscópio e do rumo da IMU é corrigida para todos os controladores, com fatores medidos no mesmo dia. O nó do GICP continua recebendo o giroscópio sem correção.
- O atraso da IMU no bloco A é reproduzido por software, com o tempo do firmware 2.3.4. O viés do bloco C é sintético.
- Tudo a 0,25 m/s, com um robô e um tipo de roda.
