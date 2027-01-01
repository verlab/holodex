# Diário de experimentos de RL (HoloDex, Genesis)

Registro de cada treino, avaliação e observação, com os números e as conclusões tiradas deles.
Código em `sim/genesis/rl/`; checkpoints e logs ficam em `runs/` (gitignored, cópias no PC e na bb8).
Entradas novas vão no fim de cada seção; nada é apagado: conclusões que mudaram ficam riscadas ou com nota.

> **Argumento do artigo (decisão de 2026-12-18, não esquecer):** além de "o aluno se adapta melhor que PID+Kalman", o
> artigo defende a **generalização simulador → real sem ajuste no robô**: os controladores (aluno e Kalman) são
> treinados/ajustados só no Genesis e funcionam no HoloDex real. Regras para o argumento valer:
> * nada de ajuste fino da política no robô; usar medidas reais para **calibrar os modelos de ruído do simulador**
>   (GICP, IMU, raio, escorregamento) é identificação de sistema e é permitido, mas cada calibração é declarada;
> * o **mesmo percurso** no simulador e no real, com as mesmas métricas (erro final de posição e de direção, verdade do
>   OptiTrack), e uma tabela simulador × real por controlador (IK sem correção, Kalman, aluno). O resultado-chave é a
>   ordem se manter nos dois;
> * declarar as diferenças conhecidas: rampa do firmware (29,5 rad/s² no real por padrão, 50 no sim), limite de
>   velocidade da roda (11,8 vs 25 rad/s), falhas do GICP (divergência silenciosa no giro, `gicp_v3`), deriva da IMU;
> * o runtime do robô (`hwlab/runtime`) monta exatamente a entrada do simulador, importando `sim/genesis/rl`.

## Como medir

* `check_dt.py --dt 0.002 [--policy ckpt]`: 1024 robôs com física sorteada (atrito, CoM, carga, torque; atrito de
  rolamento fixo em 5e-3), comandos fixos por cenário, avaliação a 2 ms (o treino usa 5 ms).
  Colunas: velocidade alcançada no último 1 s, |erro de direção| (rad) no fim, inclinação do erro de direção vs CoM
  (rad/m, quanto o CoM ainda influencia), |erro de velocidade|, erro de posição em relação ao ponto onde o comando
  leva (x frente, y esquerda, referencial do robô; média com sinal mostra viés comum, |e| a dispersão).
* Cenários (desde 2026-12-02): forward, strafe_l, strafe_r, diagonal, spin, fwd_turn_l/r (0.3 m/s + 1 rad/s),
  stand, square (4 lados de 0.6 m: esquerda, frente, direita, trás, 2 s cada; |e| = erro de fechamento).
* `teleop.py`: os dois robôs (IK do firmware e política) lado a lado com o mesmo comando do teclado, CoM +3 cm,
  atrito 0.7. Física fixa: mostra vieses que a média sobre física sorteada dilui.
* Referência IK (= robô atual, ação residual zero), 2 ms, física sorteada:

  | cenário | v alcançada | \|head\| | slope CoM_x |
  |---|---|---|---|
  | forward | vx 0.285 | 0.006 | 0.01 |
  | strafe | vy 0.146 de 0.3 | 0.184 | 9.04 |
  | diagonal | 0.210 / 0.098 | 0.068 | 3.92 |
  | spin | wz 0.976 | 0.231 | -0.19 |

  O IK perde metade da velocidade lateral e gira até 0.42 rad no strafe; a direção do erro segue o CoM
  (corr +0.87): é a falha do robô real que o simulador precisa reproduzir.

## Professor (PPO, vê obs + estado privilegiado)

### v1 (2026-11-30, RX 7600, 8 h, 905 iters, 8.9e7 passos)
* Recompensa de direção exp(-h²/0.05): sem gradiente abaixo de ~0.02 rad. Melhor erro de direção no fim do
  episódio 0.0164 (iter 333), depois subiu para 0.028.
* Eval: strafe |head| 0.184 → 0.042, vy 0.146 → 0.243, slope 9.0 → 1.9; spin 0.231 → 0.050.

### v2 (2026-12-01, bb8, `runs/teacher2b_bb8`, melhor = model_00200)
* Mudanças: heading_sigma 0.05 → 0.005; atrito de rolamento sorteado; episódios dessincronizados; yaw do BNO086
  (com viés/deriva) na obs.
* Primeira tentativa: action_std explodiu (0.57 → 2.1) e a recompensa caiu depois do iter ~130. Causa: o env corta
  a ação em [-1, 1], então o bônus de entropia infla o std de graça. Correção: std ≤ 1, ent_coef 0.005 → 0.001.
* Platô iters 150–250 (recompensa 38.2, erro de direção 0.0059); piora depois. Parado no iter 506.
* Eval it200 (2 ms): strafe |head| 0.015, slope 0.66; diagonal 0.009; spin 0.003 (it500: 0.012); ninguém caiu.
* Eval completo com os cenários novos (2026-12-02, `runs/eval_v2_square.txt`):

  | cenário | v alcançada | \|head\| | \|v err\| | pos x | pos y | \|e\| |
  |---|---|---|---|---|---|---|
  | forward | vx 0.302 | 0.003 | 0.008 | -3.6 cm | +0.3 | 4.1 cm |
  | strafe_l | vy 0.242, vx -0.008 | 0.016 | 0.062 | -2.1 | **-23.0** | 23.6 |
  | strafe_r | vy -0.242, vx +0.009 | 0.016 | 0.062 | +2.4 | **+23.2** | 23.7 |
  | diagonal | 0.234 / 0.220 | 0.008 | 0.038 | -9.9 | -14.4 | 18.0 |
  | spin | wz 1.001 | 0.003 | 0.010 | 0.0 | -0.3 | 2.0 |
  | fwd_turn_l | 0.302, wz 1.002 | 0.004 | 0.011 | +8.2 | +2.8 | 8.8 |
  | fwd_turn_r | 0.299, wz -1.002 | 0.003 | 0.013 | +7.8 | -3.2 | 8.7 |
  | stand | 0 | 0.005 | 0.006 | +0.3 | -0.2 | 1.6 |
  | square | | 0.004 | | **+6.5** | -1.5 | **7.3** |

  Conclusões:
  1. A direção está resolvida; a **velocidade lateral não**: strafe a 0.242 de 0.3 m/s (−20%), 23 cm curto em 3 s,
     simétrico. Para frente faz 0.30. É a "inconsistência de velocidade entre direções" sentida no teleop.
  2. O quadrado não fecha: 7.3 cm, quase todo em x. Os dois lados laterais curtos se cancelam em y; sobra o
     componente frente/trás de cada strafe, que inverte com o lado (strafe_l vai para trás, strafe_r para frente),
     ou seja, depende do CoM.
  3. Causa: a recompensa de velocidade exp(-e²/0.02) é plana perto de zero (3 cm/s de erro custam ~4%) e nada
     cobra posição. A política aprendeu a segurar a direção (cobrada com força) e deixou a velocidade escorregar.
* Teleop (usuário, CoM +3 cm, 2026-12-01): drift parado **sempre para trás**, e strafe puro com componente para
  trás mantendo a direção certa. Na média com CoM sorteado (stand: 1.6 cm) isso some, então é um viés por CoM,
  aprendido pelo professor (os alunos copiaram o mesmo sentido), não limite de sensor.
* Vídeo IK vs v2 (CoM +3 cm, 7 s strafe + 3 s frente): erro de direção final IK +24.4°, professor −0.1°
  (`docs/media/teacher_vs_ik.mp4`).

### v3 (2026-12-01 23:25, bb8, `runs/teacher3_bb8`, commit 858f115), em treino
* Mudanças: posição de referência integrada do comando (girada pela direção de referência), erro de posição no
  referencial do robô no estado privilegiado (arrastada além de 25 cm para um escorregão grande continuar
  recuperável); recompensa de posição exp(-|e|²/0.0025) (e⁻¹ a 5 cm), termo de velocidade estreito
  exp(-e²/0.001) (e⁻¹ a 3 cm/s); comandos "parado" 10% → 20%.
* Progresso (média do rollout):

  | iter | recompensa | erro direção fim ep. | termo posição | termo vel. fina |
  |---|---|---|---|---|
  | 50 | 37.0 | 0.091 | 0.13 | 0.34 |
  | 100 | 46.2 | 0.014 | 0.24 | 0.54 |
  | 125 | 48.3 | 0.014 | 0.31 | 0.56 |
  | 150 | 48.3 | 0.014 | 0.24 | 0.43 |
  | 207 | 43.6 | 0.011 | 0.15 | 0.39 |

  A atenção: depois do iter ~125 posição e velocidade fina caem enquanto a direção melhora (std estável em 0.34,
  não é a explosão do v2). A ver se é ruído ou troca de objetivo. Candidatos: model_00100/00150.
* 2026-12-02 00:07, médias por bloco de 50 iters (o rollout mistura comandos sorteados, então é ruidoso):

  | iters | recompensa | erro direção | termo posição | termo vel. fina | std |
  |---|---|---|---|---|---|
  | 0–49 | 19.8 | 0.189 | 0.151 | 0.300 | 0.515 |
  | 50–99 | 41.8 | 0.039 | 0.191 | 0.485 | 0.400 |
  | 100–149 | 47.8 | 0.014 | **0.284** | **0.553** | 0.350 |
  | 150–199 | 45.8 | 0.013 | 0.192 | 0.425 | 0.342 |
  | 200–249 | 44.5 | 0.010 | 0.183 | 0.448 | 0.346 |
  | 250–299 | 43.8 | 0.011 | 0.157 | 0.439 | 0.356 |
  | 300–341 | 46.2 | **0.010** | 0.233 | 0.529 | 0.373 |

  Direção continua melhorando (0.010, melhor que o v2 no mesmo indicador de rollout); posição caiu depois de
  100–149 e está voltando. O std sobe devagar (0.34 → 0.37): vigiar, foi o começo da degradação do v2. O rollout
  não decide o melhor checkpoint; a decisão vem do eval completo (quadrado, strafe, CoM fixo) de 150/300/último.
* 2026-12-02 ~00:45, iters 300–578:

  | iters | recompensa | erro direção | termo posição | termo vel. fina | std |
  |---|---|---|---|---|---|
  | 300–349 | 46.3 | 0.0104 | 0.224 | 0.509 | 0.375 |
  | 350–399 | 44.4 | 0.0110 | 0.174 | 0.438 | 0.401 |
  | 400–449 | 43.1 | 0.0101 | 0.162 | 0.424 | 0.427 |
  | 450–499 | 46.6 | 0.0102 | 0.270 | 0.527 | 0.465 |
  | 500–549 | 47.0 | 0.0104 | 0.289 | 0.493 | 0.508 |
  | 550–578 | 46.0 | 0.0107 | **0.295** | 0.472 | **0.551** |

  O std sobe sem parar (0.37 → 0.55), como antes da degradação do v2, mas aqui a posição melhora junto (melhor
  bloco até agora) e a direção fica estável. Decisão: parar no iter 650 e avaliar 150/300/500/650 + v2, com CoM
  sorteado e com CoM fixo +3 cm (`check_dt.py --com-x 0.03`, igual ao teleop). Automatizado na bb8
  (`/draft-nvme/alls/after_v3.sh` → `runs/eval_v3.txt`), seguido do primeiro teste do D em CUDA
  (`runs/d_smoke.txt`).

* **Eval v3 (2026-12-02 01:30, `runs/eval_v3.txt`)**, parado no iter 650. Erro de posição |e| (cm) e
  |direção| (rad), CoM sorteado / CoM fixo +3 cm:

  | cenário | v2 it200 | v3 it150 | v3 it300 | v3 it500 | v3 it650 |
  |---|---|---|---|---|---|
  | strafe_l \|e\| | 23.6 / 27.0 | 24.0 / 27.0 | 23.6 / 26.8 | 22.8 / 26.3 | 23.0 / 26.2 |
  | strafe_l \|head\| | 0.016 / 0.019 | 0.029 / 0.044 | 0.022 / 0.018 | 0.027 / 0.024 | 0.022 / 0.031 |
  | diagonal \|e\| | 18.1 / 19.5 | 18.4 / 19.9 | 16.6 / 17.5 | 16.2 / 16.4 | **15.5** / 16.8 |
  | spin \|head\| | **0.003** / 0.004 | 0.024 / 0.020 | 0.035 / 0.033 | 0.032 / 0.031 | 0.024 / 0.023 |
  | fwd_turn_l \|e\| | 8.8 / 9.5 | 2.5 / 2.5 | 4.3 / 4.7 | 2.9 / 2.6 | **1.9** / 2.0 |
  | fwd_turn_l \|head\| | **0.004** / 0.005 | 0.023 / 0.020 | 0.025 / 0.023 | 0.032 / 0.032 | 0.020 / 0.020 |
  | stand \|e\| | 1.7 / 1.7 | 1.0 / 1.0 | 1.0 / 1.1 | 0.8 / 0.9 | **0.7** / 0.9 |
  | square \|e\| | 7.3 / 8.4 | **3.5 / 3.2** | 4.8 / 6.4 | 6.7 / 8.4 | 5.1 / 6.0 |

  Conclusões:
  1. A posição melhorou onde o robô consegue obedecer: andar girando 8.8 → 1.9 cm, parado 1.7 → 0.7 cm,
     quadrado 7.3 → 3.5–5.1 cm.
  2. **O strafe não mudou (0.242–0.244 m/s em todos)**, e o motivo é de atuação, não de recompensa: medido no
     strafe, 59% (v2) e 65% (v3) das ações estão no limite |a| > 0.98, e a roda chega no teto IK + residual =
     4.8 + 5 = 9.8 rad/s. Para frente, só 8–21% saturam. Com ~49% de eficiência no strafe (IK puro faz 0.146 de
     0.3), 0.3 m/s pede ~10 rad/s: o `action_scale` de 5 rad/s não deixa.
  3. A direção piorou em troca: giro 0.003 → 0.024 rad, andar girando 0.004 → 0.020, strafe 0.016 → 0.022. A
     recompensa de posição disputa com a de direção.
  4. Melhor equilíbrio: it650 (andar girando, parado e diagonal melhores; quadrado 5.1 cm). it150 tem o melhor
     quadrado, mas a pior direção no strafe com CoM fixo (0.044).

### v4 (2026-12-02 04:10, bb8, `runs/teacher4_bb8`, commit ac43713), em treino
* Mudanças sobre o v3: `action_scale` 5 → 10 rad/s (o residual pode levar a roda a IK + 10, ainda dentro do
  clip de 25 do firmware e da rampa de aceleração) e peso da direção 0.5 → 1.0. Do zero (a escala da ação mudou).
  `--action-scale 10 --reward heading=1.0`; a escala fica salva no checkpoint e os carregadores (check_dt,
  train_student, record_compare) a aplicam no env (checkpoints antigos: 5).
* Motor (usuário, 2026-12-02): NEMA 23, anda bem mais rápido do que o testado; o risco de perder passo é mais
  aceleração do que velocidade máxima. A rampa do firmware já limita a aceleração no sim.
* Plano: parar no patamar, avaliar ~1 a cada 3 checkpoints (CoM sorteado e +3 cm) em `runs/eval_v4.txt`
  (`/draft-nvme/alls/after_v4.sh`), escolher o melhor, refazer os alunos A/B/C + C com odometria a partir dele.
* Treino (médias de 50 iters): mesmo desenho do v3, pico de posição em 100–149 (0.24), queda até ~0.15 em
  250–299 e volta (0.20 em 300). Direção no fim do episódio bem melhor que no v3: 0.0058 no iter 300 (v3 ~0.010).
  std estável ~0.29 (v3 subia para 0.55). Parado no iter 650 (~1h40).
* **Eval v4 (2026-12-02 ~06:00, `runs/eval_v4.txt`)**, CoM sorteado / fixo +3 cm. |e| em cm, |head| em rad:

  | cenário | v2 it200 | v3 it650 | v4 it100 | v4 it250 | **v4 it400** | v4 it550 |
  |---|---|---|---|---|---|---|
  | strafe_l vy (de 0.3) | 0.242 | 0.244 | 0.278 | 0.287 | **0.308** / 0.302 | 0.297 |
  | strafe_l \|e\| | 23.6 / 27.0 | 23.0 / 26.2 | 14.5 / 15.3 | 11.4 / 12.3 | **6.6 / 8.1** | 8.7 / 9.4 |
  | strafe_r \|e\| | 23.7 | — | 12.3 / 13.9 | 9.3 / 10.8 | **5.9 / 7.3** | 7.9 / 9.2 |
  | strafe_l \|head\| | 0.016 / 0.019 | 0.022 / 0.031 | 0.016 / 0.008 | 0.008 / 0.005 | **0.008 / 0.008** | 0.008 / 0.009 |
  | diagonal \|e\| | 18.1 / 19.5 | 15.5 / 16.8 | 13.3 | 11.2 | **8.0 / 7.4** | 8.9 / 8.7 |
  | spin \|head\| | 0.003 / 0.004 | 0.024 / 0.023 | 0.005 | 0.005 | 0.005 / 0.007 | 0.006 / 0.007 |
  | fwd_turn_l \|e\| | 8.8 / 9.5 | **1.9 / 2.0** | 6.8 | 8.5 | 7.7 / 7.7 | 6.1 / 5.9 |
  | fwd_turn_l \|head\| | 0.004 | 0.020 | 0.005 | 0.007 | 0.006 / 0.007 | 0.006 / 0.007 |
  | forward \|head\| | 0.003 | — | 0.012 | 0.008 | 0.004 / 0.003 | 0.003 / 0.003 |
  | stand \|e\| | 1.7 / 1.7 | 0.7 / 0.9 | 1.2 | 1.1 | 0.9 / 1.1 | 0.9 / 1.0 |
  | square \|e\| | 7.3 / 8.4 | 5.1 / 6.0 | 7.6 | 6.6 / 5.6 | 7.5 / 7.8 | 7.8 / 6.9 |

  Conclusões:
  1. **Strafe resolvido**: 0.308 m/s (era 0.244), erro de posição 23 → 6.6 cm em 3 s. Confirma que o limite era
     a faixa do residual, não a recompensa. O resto do erro (~6 cm) é parecido com o atraso do "forward"
     (3.6 cm, rampa de aceleração).
  2. Direção voltou a nível de v2 ou melhor em tudo (strafe 0.008, giro 0.005), com o peso 1.0.
  3. Perdeu o ganho do v3 em andar girando (1.9 → 7.7 cm, igual ao v2) e o quadrado não melhorou (7.5 cm).
  4. Escolhido: **it400** (melhor strafe/diagonal, direção boa). Alunos A/B/C + C com odometria lançados dele
     (`/draft-nvme/alls/run_students4.sh` → `runs/student4_*`, eval em `runs/eval_students4.txt`, fim = ALLDONE).
  5. A conferir na bancada: a roda chega a IK + 10 rad/s no strafe (~15 rad/s); o NEMA 23 deve aguentar.

## Alunos (DAgger, só veem as últimas 16 obs = 0.32 s)

### a partir do professor v2 it200 (2026-12-01, bb8, 8192 envs, 400 iters)
* A = MLP (337k parâmetros), B = GRU (75k, janela, sem estado carregado), C = Transformer causal (2 camadas,
  d=128, 287k). GRU e TF deram CUDA OOM (Genesis ocupa ~13 GB dos 16): `--n-mb 32`.
* Os três param no mesmo patamar de imitação (loss ~0.33, diferença média de ação ~0.45, recompensa ~34 vs 38
  do professor): o limite parece estar na tarefa (informação privilegiada que a janela não recupera), não na
  arquitetura.
* Eval 2 ms:

  | | forward \|head\| | strafe vy | strafe vx | strafe \|head\| | slope CoM_x | diagonal \|head\| | spin \|head\| |
  |---|---|---|---|---|---|---|---|
  | professor v2 | 0.003 | 0.242 | -0.008 | 0.016 | 0.67 | 0.008 | 0.003 |
  | A MLP | 0.008 | 0.225 | **-0.029** | 0.031 | 1.43 | 0.021 | 0.030 |
  | B GRU | 0.017 | 0.233 | -0.003 | 0.026 | 1.14 | 0.020 | 0.027 |
  | C TF | 0.013 | 0.236 | -0.020 | **0.017** | 0.74 | **0.010** | 0.040 |

  O TF empata com o professor na direção do strafe e diagonal, mas é o pior no giro.
* Teleop (usuário, CoM +3 cm), erro de direção por comando (graus, média / máximo; IK máximo entre parênteses):

  | comando | C TF | B GRU |
  |---|---|---|
  | parado | 1.4 / 4.4 (28) | 1.3 / 3.3 (31) |
  | strafe vy+ | 0.8 / 2.2 (28) | 0.5 / 1.4 (22) |
  | strafe vy− | 2.1 / 3.8 (28) | 2.7 / 3.7 (22) |
  | frente | 1.6 / 7.4 (26) | 1.8 / 4.9 (22) |
  | frente + giro wz+ | **5.2 / 10.6** (15) | **5.8 / 18.2** (9.5) |
  | frente + giro wz− | 2.5 / 5.4 (7.5) | 1.5 / 3.5 (5.9) |
  | strafe + giro | 5.2 / 7.7 (12) | 5.1 / 8.1 (8.2) |

  Conclusões: andar + girar para a esquerda é o pior caso (GRU 18°, pior que o IK); strafe com assimetria 3–5×
  entre os lados; parado ~1.4° contra ~0.3° do professor. Os dois alunos têm os mesmos defeitos e o usuário
  confirmou que vêm do professor (com o CoM +3 cm do teleop). Na média com CoM sorteado o professor v2 vai bem em
  fwd_turn (0.004), então são vieses de um CoM específico.

### a partir do professor v4 it400 (2026-12-02 madrugada, bb8, 8192 envs, 400 iters)
* `runs/student4_{mlp,gru,tf,tf_odom}`, eval em `runs/eval_students4.txt`.
* MLP: loss 0.23 / gap 0.39 (do v2: 0.35 / 0.48), recompensa no rollout 41.8 (do v2: 33.9). Mas o erro de
  direção no fim do episódio fica de novo em ~0.038 assim que o aluno dirige sozinho (com beta 0.8 era 0.0045).
* **Por que o patamar de direção (~0.038) é igual para MLP/GRU/TF, do v2 e do v4: é o piso do sensor.** O aluno só
  vê o yaw do BNO086 (giro integrado), o professor vê o erro verdadeiro. Medido (`runs/yaw_gap.py`, 256 robôs,
  IK, comandos sorteados), |yaw obs − erro de direção verdadeiro|:

  | modelo do giro | 5 s | 10 s | 20 s (fim do ep.) |
  |---|---|---|---|
  | padrão (escala ±2%, viés 5e-4 rad/s + passeio) | 0.014 | 0.022 | **0.034** (p90 0.073) |
  | escala = 1 | 0.006 | 0.009 | 0.015 |
  | escala = 1, sem viés | 0.006 | 0.008 | 0.009 |

  1. O aluno já está praticamente no piso (0.038 vs 0.034): a destilação não é o problema, a informação é.
     Comparar alunos pela direção no fim do episódio não separa arquiteturas; usar posição/velocidade e o
     quadrado.
  2. O maior termo é o erro de escala do giro: ±2% × rotação líquida do episódio (~4 rad com comandos sorteados).
     É um chute (não medido). **Medir no robô real**: girar N voltas no lugar e comparar o yaw do BNO086 com a
     volta física; se for < 0.5%, estreitar a faixa no sim.
  3. Os 0.009 que sobram sem escala e sem viés são artefato do sim: `yaw_est` integra a velocidade angular
     instantânea a 50 Hz (Euler); o BNO real integra a ~400 Hz. Corrigir integrando a variação do yaw verdadeiro
     entre passos (não mexi com os alunos treinando, muda as obs).
  4. Reforça o D: só uma referência externa (profundidade/LiDAR) corrige a deriva do giro.
* **Eval dos alunos v4 (2026-12-02 ~11:10, `runs/eval_students4.txt`)**, 3 s por cenário, CoM sorteado (/ +3 cm).
  vy em m/s, |e| em cm, |head| em rad:

  | cenário | professor it400 | A mlp | B gru | C tf | C tf + odom |
  |---|---|---|---|---|---|
  | strafe_l vy | 0.308 | 0.282 | 0.293 | 0.269 | 0.283 |
  | strafe_l \|e\| | 6.6 / 8.1 | 15.7 / 17.6 | 16.3 / 14.9 | 17.4 / 18.6 | **12.4 / 13.9** |
  | strafe_r \|e\| | 5.9 / 7.3 | **11.8** / 13.0 | 14.4 / 15.0 | 13.7 / 17.6 | 13.1 / 14.4 |
  | strafe_l \|head\| | 0.008 | 0.017 | **0.009** | 0.019 | 0.036 / 0.067 |
  | diagonal \|e\| | 8.0 / 7.4 | 15.0 / 17.1 | 20.4 / 17.2 | 20.0 / 18.1 | **12.1 / 12.4** |
  | spin \|head\| | 0.005 | 0.026 | 0.030 | 0.030 | **0.009** |
  | fwd_turn_l \|head\| | 0.006 | 0.028 | 0.029 | 0.031 | **0.014** |
  | forward \|head\| | 0.004 | 0.005 | 0.024 | **0.004** | 0.013 |
  | stand \|e\| | 0.9 | 2.0 | 1.9 | **1.4** | **1.4** |
  | square \|e\| | 7.5 / 7.8 | 11.8 / 8.2 | 14.2 / 15.9 | 12.1 / 15.4 | 10.1 / 11.0 |
  | square \|head\| | 0.003 | 0.010 | 0.011 | 0.012 | 0.034 |

  Conclusões:
  1. Os alunos do v4 fazem strafe bem mais rápido que os do v2 (0.27–0.30 vs 0.225–0.236), mas ainda ~2× o erro de
     posição do professor (12–17 vs 6.6 cm em 3 s).
  2. Nenhuma arquitetura domina sem odometria (A, B, C se alternam). A janela de 0.32 s de obs não decide.
  3. **Giro/andar girando: os três ficam em 0.026–0.031 rad, e isso é o erro de escala do giro** (±2% × 3 rad
     girados em 3 s ≈ 0.03). C + odometria (que vê o wz verdadeiro) cai para 0.009. Consistente com o piso do
     sensor medido acima.
  4. C + odometria: melhor posição em strafe/diagonal e direção no giro, mas **pior direção ao transladar**
     (strafe 0.036 / 0.067 com CoM +3 cm, quadrado 0.034). Hipótese: confia no twist da odometria (ruído 0.02,
     40 ms) e deixa de usar o yaw do BNO; a ver.
  5. A etapa 1 do D começou às 11:12 (`/draft-nvme/alls/run_d_stage1.sh` → `runs/d_stage1.txt`).
* Teleop do C v4 (usuário, 2026-12-02 ~11:30, CoM +3 cm, atrito 0.7): "melhorou MUITO" no ir para trás/frente
  durante o strafe. Direção ao fim de cada comando: < 1° no início (IK 10–22°), depois foi acumulando até −3° a −5°,
  inclusive parado (−2.4 → −3.0° em ~3 s). Único problema visto: a deriva do giro, que o usuário reconhece vir do
  sensor.

### Vídeo IK × aluno C v4 (2026-12-02 14:35, `docs/media/ik_vs_student.mp4`, ~90 min de render no PC)
* Sessão única sem reset, CoM +3 cm, atrito 0.7, escala do giro fixa em 1.01. Erro vs a referência integrada:

  | fim de | IK \|e\| | IK direção | aluno C \|e\| | aluno C direção |
  |---|---|---|---|---|
  | 3 quadrados (24 s) | 24.0 cm | +15.4° | **47.1 cm** | +2.3° |
  | 3 oitos (63 s) | 36.0 cm | +24.9° | **86.0 cm** | +1.0° |
  | frente/trás ×2 (79 s) | 39.5 cm | +25.1° | **93.3 cm** | +3.8° |

* **O aluno segura a direção, mas deriva em posição o dobro do IK.** Nos quadros: cada quadrado do aluno sai
  ~15 cm deslocado para a direita do robô (−y), e os oitos ficam deformados e arrastados no mesmo sentido. O IK
  gira (+25°) mas mantém a forma. Coerente com o eval de 3 s (strafe_l vy 0.269 vs strafe_r 0.301, |e| no strafe
  ~17 cm vs 6.6 do professor), que num cenário isolado parecia pequeno: acumulado, domina.
* Próximo: o vídeo professor × aluno (em render) mostra se o professor também deriva assim ou se é da destilação.
  Candidatos se for do aluno: recompensa/rótulo de posição não chega ao aluno (ele não vê pos_err; só a odometria
  dá isso), assimetria esquerda/direita aprendida. Os alunos com odometria (varredura) devem resolver.

### Vídeo professor v4 × aluno C v4 (2026-12-02 19:50, `docs/media/teacher_vs_student.mp4`, Linux nativo)
* Primeiro render no Fedora com a RX 7600 (backend amdgpu, OpenGL nativo): 6.4 min para os 80 s, contra ~90 min
  no WSL com llvmpipe. Receita: venv `~/venvs/holodex-genesis` (Python 3.12, torch 2.14.1+rocm7.2, Genesis 1.5.0),
  `ROCM_PATH=/usr/lib64/rocm`, `runs/rec_full.sh`.
* |e| acumulado no fim de cada fase (mesma sessão), direção:

  | fase | professor | aluno C |
  |---|---|---|
  | 3 quadrados | 6.2 cm, −0.1° | 27.9 cm, +0.4° |
  | 3 oitos | 8.3 cm, 0.0° | 62.4 cm, +6.2° |
  | frente/trás ×2 | 14.6 cm, −0.2° | 67.4 cm, +9.4° |

* O professor quase não acumula erro em 80 s (vê a pose privilegiada); o aluno deriva em posição e, nos oitos, em
  direção. Usuário: o professor ficou muito bom, o foco agora são os alunos.

### Correção do yaw do BNO e alunos v5 (2026-12-02 ~20:00)
* `yaw_est` agora integra a variação do yaw verdadeiro em cada passo (vezes a escala do giro, mais o viés), no
  lugar de Euler na velocidade angular instantânea a 50 Hz. `runs/yaw_gap.py 2` (sem viés, escala 1): diferença
  entre a obs e a direção verdadeira 0.009 → 0.0000 rad em 20 s. Muda as obs, então os alunos v4 ficam com o
  artefato; o professor v4 continua o mesmo (vê a direção privilegiada).
* Lançados na bb8 (`/draft-nvme/alls/run_students5.sh`, tmux `students5`, a partir do professor v4 it400, 400 iters
  cada, eval em `runs/eval_students5.txt`, fim ALLDONE): C + odometria no perfil real (25 Hz, 60 ms, deriva 0.005,
  perda 0.05) e C sem odometria para comparar com o C v4.
* **C + odometria real (`student5_tf_gicp`) terminou ~21:25**: fim do treino |head| 0.015–0.018, gap 0.23, ep_rew ~44
  (C v4: 0.035 / 0.39 / ~41).
* **Vídeo professor v4 × C + odometria real** (`docs/media/teacher_vs_student_gicp.mp4`, 7.8 min de render),
  |e| acumulado no fim de cada fase, mesma sessão de 80 s:

  | fase | professor | C + odometria | C v4 (vídeo anterior) |
  |---|---|---|---|
  | 3 quadrados | 0.4 cm, −0.2° | 11.4 cm, −0.3° | 27.9 cm, +0.4° |
  | 3 oitos | 5.2 cm, +0.5° | 9.9 cm, −1.6° | 62.4 cm, +6.2° |
  | frente/trás ×2 | 6.0 cm, −0.1° | **3.6 cm**, −3.5° | 67.4 cm, +9.4° |

  A deriva de posição do C sumiu: o erro não acumula mais ao longo da sessão (fica em ~4–11 cm, contra 67 cm).
  Sobra a direção (−3.5° no fim), que no perfil real sofre com deriva e perdas de tracking. O professor varia entre
  os dois vídeos (6.2 → 0.4 cm nos quadrados) porque a sequência de números aleatórios muda com a odometria do
  aluno; a diferença entre os dois alunos é muito maior que essa variação.
* **C sem odometria (`student5_tf`) terminou**: fim do treino (iters 395–399) loss 0.176–0.180, gap 0.337–0.358,
  ep_rew 42.2–42.8, |head| 0.030–0.037 (C v4: 0.21 / 0.39 / ~41 / ~0.036). Imitação melhorou, mas |head| em 20 s
  segue no piso do erro de escala (±2%) do giro.
* **Eval dos alunos v5 (2026-12-02 ~23:06, `runs/eval_students5.txt`)**, dt 2 ms, 3 s por cenário, CoM sorteado
  (/ +3 cm). vy em m/s, |e| em cm, |head| em rad:

  | cenário | professor v4 it400 | C v4 (sem fix yaw) | C v5 (sem odom) | C v5 + odom real |
  |---|---|---|---|---|
  | strafe_l vy | 0.308 | 0.269 | 0.287 / 0.290 | **0.298** / 0.292 |
  | strafe_l \|e\| | 6.6 / 8.1 | 17.4 / 18.6 | 15.2 / 16.6 | **9.2 / 10.4** |
  | strafe_r \|e\| | 5.9 / 7.3 | 13.7 / 17.6 | 18.3 / 19.9 | **9.5 / 10.8** |
  | strafe_l \|head\| | 0.008 / 0.008 | 0.019 | 0.012 / 0.009 | **0.012 / 0.010** |
  | strafe_r \|head\| | — | — | 0.033 / 0.011 | **0.012 / 0.013** |
  | diagonal \|e\| | 8.0 / 7.4 | 20.0 / 18.1 | 10.3 / 9.4 | 10.6 / 9.9 |
  | spin \|head\| | 0.005 / 0.007 | 0.030 | 0.024 / 0.024 | **0.011 / 0.011** |
  | fwd_turn_l \|head\| | 0.006 / 0.007 | 0.031 | 0.044 / 0.032 | **0.014 / 0.013** |
  | fwd_turn_r \|head\| | — | — | 0.032 / 0.032 | **0.014 / 0.013** |
  | forward \|head\| | 0.004 / 0.003 | 0.004 | 0.006 / 0.006 | **0.004 / 0.004** |
  | stand \|e\| | 0.9 / 1.1 | 1.4 | 1.5 / 1.4 | 1.6 / 1.5 |
  | square \|e\| | 7.5 / 7.8 | 12.1 / 15.4 | 18.6 / 23.9 | **7.6 / 7.6** |
  | square \|head\| | 0.003 | 0.012 | 0.008 / 0.007 | **0.007 / 0.007** |

  Conclusões:
  1. **C v5 + odom real quase empata com o professor v4 sob o modelo sintético de odometria**: fecha o quadrado em
     7.6 cm (professor 7.5 / 7.8 cm), mantém strafe rápido e simétrico (0.298 / −0.295 m/s, vx ≈ 0, |e| 9.2–9.5 cm)
     e derruba |head| em giro/curva 2–3× frente ao C sem odometria (0.011–0.014 vs 0.024–0.044). Passar pose +
     twist eliminou a regressão de direção em translação do v4 (onde só-twist dava 0.036 / 0.067 no strafe).
     Praticamente insensível a CoM +3 cm. Ressalva: medido com a odometria sintética otimista (ver seção
     `small_gicp` abaixo e o teste de robustez `eval_odom_robust.txt`).
  2. **C v5 sem odometria não resolve o erro de translação e piorou no quadrado (12.1 → 18.6 cm, +3 cm: 23.9 cm)**:
     a correção do `yaw_est` melhorou um pouco direção em strafe_l/spin/square e derrubou diagonal (20 → 10.3 cm),
     mas a política aprendeu um viés forte para frente durante o strafe (`vx = +0.035` em strafe_l e `+0.065 m/s` em
     strafe_r; com CoM +3 cm sobe a `+0.065 / +0.086`), que soma nos dois trechos laterais do quadrado (`pos x = +17.6`
     / `+23.2 cm`). Sem referência externa de posição/velocidade, a política não detecta esse arrasto.
* **Teste 3 — Robustez do `student5_tf_gicp` a odometria degradada (2026-12-02 23:40, `runs/eval_odom_robust.txt`)**,
  dt 2 ms, **10 s por cenário**, 1024 envs, `check_dt.py --odom k=v` sem retreinar (baseline = `student5_tf` sem odom):

  | configuração (10 s) | strafe_l \|e\| | strafe_r \|e\| | diag \|e\| | square \|e\| | fwd \|head\| | strafe_l \|head\| | spin \|head\| | fwd_turn_l \|head\| | stand \|head\| |
  |---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
  | C v5 sem odom (`student5_tf`) | 57.9 cm | 76.7 cm | 31.3 cm | 18.6 cm | **0.007** | 0.019 | 0.085 | 0.102 | 0.017 |
  | C v5 + odom nominal | 16.3 | 18.8 | 20.5 | 7.6 | 0.010 | **0.017** | **0.031** | 0.034 | 0.019 |
  | + `delay=5` (100 ms) | **16.0** | **18.3** | **19.6** | 6.7 | 0.009 | 0.018 | 0.031 | **0.033** | 0.018 |
  | + `hz=10` (10 Hz) | 16.3 | 18.4 | **19.6** | 7.0 | 0.010 | 0.018 | 0.031 | **0.033** | 0.018 |
  | + `pose_noise=0.02, noise=0.05` (4× ruído) | 17.3 | 18.7 | 20.9 | 7.5 | 0.009 | **0.017** | 0.031 | 0.034 | **0.016** |
  | + `drift=0.02` (4× deriva) | 20.0 | 20.5 | 24.3 | 7.9 | 0.028 | 0.037 | 0.047 | 0.048 | 0.035 |
  | + `lost_p=0.2` (4× perdas) | 20.6 | 20.0 | 26.0 | 7.2 | 0.013 | 0.030 | 0.042 | 0.044 | 0.022 |
  | + `lost_p=0.5` (10× perdas) | 26.2 | 22.0 | 31.4 | 6.9 | 0.012 | 0.044 | 0.052 | 0.055 | 0.021 |
  | **Tudo junto** (`10 Hz, 100 ms, 4× ruído/deriva/perdas`) | 23.7 | 20.9 | 26.8 | **6.5** | 0.027 | 0.046 | 0.055 | 0.055 | 0.032 |

  Conclusões (`fell = 0` em todos os 9 blocos):
  1. **Imune a latência (100 ms), 10 Hz e ruído branco 4× maior**: os erros ficam praticamente idênticos ao nominal.
     O Transformer com janela de 16 passos filtra ruído branco e taxa baixa sem dificuldade.
  2. **Em posição, vence o C sem odometria em todos os casos** — até com tudo degradado junto (`strafe 21–24 cm` vs
     `58–77 cm`, `square 6.5` vs `18.6 cm`). Mesmo com `lost_p=0.5` (10× perdas), só empata no diagonal (`31.4 vs 31.3`).
  3. **Onde confia demais na odometria:** com **4× deriva** ou **perdas frequentes**, a **direção em linha reta /
     strafe / parado** fica 2–4× pior que o BNO086 puro (`forward 0.028 vs 0.007`, `strafe_l 0.037–0.046 vs 0.019`,
     `stand 0.035 vs 0.017`): a política obedece a pose derivada/saltada da odometria em vez de cruzar com o BNO.
     Nos giros de 10 s ainda vence (`0.055` vs `0.085–0.102`), mas aqui `lost_p` ainda não dependia de `|ω|`.

### Odometria externa para o aluno (2026-12-02, decisão com o usuário)
* Contexto (usuário): o robô já tem odometria por scan matching com small_gicp. Na Orange Pi roda a 30 Hz, ~30% de
  CPU (até 70% em movimentos bruscos ou tracking lost). Testado movendo a câmera com o braço; velocidade máxima
  aguentada é desconhecida. Ideia dele: usar a saída da CNN do D como chute inicial do GICP (evita tracking lost),
  e talvez LiDAR/RGB depois. Manter a CNN do D de qualquer forma: testar todo mundo, e o D é o caso ponta a ponta
  para o paper.
* Minha leitura: o erro que sobra no aluno é informação (deriva do giro), então uma referência externa ataca a raiz.
  Recomendação de arquitetura no robô: odometria (GICP + IMU + roda, CNN opcional como chute) → pose/velocidade →
  política; o D fica como ablação ponta a ponta. No strafe a roda escorrega ~50%, então o chute por roda é ruim
  justamente no caso difícil; a CNN só ajuda se aprender translação (ver etapa 1).
* Implementado (commit 4a22764): `train_student.py --odom --odom-pose`, o aluno recebe twist + erro de direção +
  erro de posição (vs a referência do comando, que o robô sabe calcular com a pose) + flag de validade, com taxa
  (sample and hold), latência, ruído, deriva em passeio aleatório e perda de tracking (zera e marca inválido por
  0.5–3 s, depois salto do offset). Autoteste em `runs/odom_check.py`.
* Varredura enfileirada para depois da etapa 1 do D (`/draft-nvme/alls/run_odom_sweep.sh`, tf, 250 iters cada,
  eval em `runs/eval_odom_sweep.txt`, fim = SWEEPDONE):

  | nome | taxa | latência | ruído pose | deriva | perdas de tracking |
  |---|---|---|---|---|---|
  | good | 30 Hz (25 no sim) | 40 ms | 5 mm / 0.005 rad | 0 | 0 |
  | real | 25 Hz | 60 ms | 5 mm / 0.005 rad | 0.005 /√s | 1 a cada 20 s |
  | bad | 10 Hz | 100 ms | 2 cm / 0.02 rad | 0.02 /√s | 1 a cada 5 s |

* Resultado (2026-12-02 16:10, `runs/eval_odom_sweep.txt`, dt 2 ms, 3 s por cenário, média dos 9 cenários
  nominais):

  | aluno | \|head\| média | \|head\| pior | \|v err\| | \|e\| pos |
  |---|---|---|---|---|
  | C v4 (só BNO086) | 0.019 | 0.107 | 0.027 | 0.101 |
  | odom good | **0.005** | **0.029** | 0.013 | **0.059** |
  | odom real | 0.012 | 0.120 | **0.012** | 0.065 |
  | odom bad | 0.027 | 0.147 | 0.017 | 0.074 |

  * good: direção 4× melhor que o C e no nível do professor; strafe_l, o pior do C (|e| 0.174, vy 0.269), vai a
    0.093 com vy 0.294. A assimetria esquerda/direita sumiu.
  * real: a direção média fica no meio do caminho (as perdas de tracking e a deriva custam), mas a velocidade e a
    posição já ficam quase iguais às do good. Os picos de 0.12 rad são durante perdas de tracking.
  * bad: a direção fica pior que a do C (confia numa pose ruim), mas a posição ainda melhora. Ou seja, mesmo
    odometria ruim ajuda na translação; para a direção, abaixo de ~10 Hz com 2 cm de ruído o BNO sozinho é melhor.
  * Os |e| que sobram (~0.06–0.08 no diagonal e fwd_turn) são atraso de resposta na direção do comando, não deriva.
  * Ainda falta o teste longo (vídeo de ~80 s) para ver se a deriva de posição do C some; a eval de 3 s não mostra.
  * Conclusão: vale integrar o GICP, e a 25 Hz com latência de 60 ms já captura quase todo o ganho.

### Etapa 1 do D, treino do codificador (2026-12-02 11:24, inclinação 0°)
* Dados: 3 inclinações × 20 shards × 32 capturas × 1024 robôs, ~3 000 quadros/s, 16 GB cada, 610 k pares.
* O treino usa os 20 núcleos da CPU (montagem dos lotes por índice aleatório nos shards mapeados) com a GPU quase
  parada; ~2 min por época. Usuário: deixar assim, não vamos retreinar muito essa parte.
* RMSE na validação (desvio do rótulo: vx 0.200, vy 0.083, wz 0.435):

  | época | vx | vy | wz |
  |---|---|---|---|
  | 0 | 0.200 | 0.083 | 0.243 |
  | 4 | 0.147 | 0.082 | 0.158 |
  | 6 | 0.308 | 0.095 | 0.163 |
  | 9 | 0.225 | 0.084 | 0.140 |

  wz aprende (−68%). vx oscila e às vezes fica pior que prever a média; vy não aprende nada. Pode ser o pico do
  OneCycle (lr máximo ~época 6); a ver nas épocas finais. Se não melhorar: translação não observável nesse setup
  (3.6 cm em 120 ms a 128 px com o ruído do sensor) → intervalo maior, câmera inclinada (10°/20° vêm a seguir),
  ou resolução maior.
* Épocas 10–15: vx 0.301, 0.235, 0.260, 0.148, 0.265, **0.112**; vy 0.095 … **0.069**; wz ~0.135–0.149. A
  translação começa a aprender, mas a validação salta muito entre épocas (o treino não): suspeita de BatchNorm.
* **bb8 caiu às 11:57** (reboot sem desligamento limpo; usuário suspeita de queda de energia; o técnico entrou às
  12:20 sem rodar nada). O treino parou na época 15. Meu relançamento às 12:57 sobrescreveu o `last.pt` da época
  15 e o log, então a inclinação 0° recomeça do zero (12:59, `/draft-nvme/alls/run_d_stage1b.sh`, só treino +
  export; os dados de 48 GB sobreviveram). `train_motion.py --resume` agora retoma de modelo, otimizador e
  agenda (commit cbeffcd), e o script usa isso, então pode ser relançado após outra queda. Docker rootless
  reiniciado à mão (tmux `dockerd`, `bash -x /usr/bin/dockerd-rootless.sh` com o docker-env.sh).
* Usuário pediu só a inclinação 0° por enquanto (10°/20° ficam com dados prontos). **Resultado 0° (2026-12-02
  13:33, 20 épocas, `runs/motion_p0/`)**, RMSE na validação (desvio do rótulo vx 0.200, vy 0.083, wz 0.435):

  | | vx | vy | wz |
  |---|---|---|---|
  | época 19 (eval do treino) | 0.085 (−58%) | 0.066 (−20%) | 0.135 (−69%) |
  | export FP32 (outra amostra, desvio 0.192/0.076/0.430) | 0.072 | 0.059 | 0.104 |
  | export INT8 (PTQ por tensor) | 0.135 | 0.067 | 0.106 |

  Por cena (FP32): clutter vx 0.064 / wz 0.085, parede 0.096 / 0.178, vazio 0.101 / 0.129.
  1. Translação aprendeu nas épocas finais (lr baixo): vx −58–62%. vy (strafe) só −20–22%: o pior eixo é
     justamente o que interessa. A validação oscilava muito no meio (0.10 ↔ 0.31 em vx) e estabilizou no fim.
  2. INT8 quase dobra o erro de vx (0.072 → 0.135) e muda o token em 17%; vy e wz quase não sofrem. Para a NPU
     precisa de QAT ou primeira camada em precisão maior.
  3. A ver: 10°/20° (chão no quadro) devem ajudar vy; intervalo maior entre quadros; resolução maior.
* Varredura de odometria começou às 13:34. Primeiro aluno (good: 25 Hz, 40 ms, sem deriva/perda): loss 0.019–0.022
  e gap 0.11–0.12 (C sem odometria: 0.21 / 0.39; C + só twist: 0.156 / 0.318), erro de direção no fim do episódio
  0.005–0.007, **igual ao professor** (C sem odometria ~0.037). Com pose externa boa, a destilação fecha a lacuna.
* Por que vy é o pior eixo (discussão com o usuário, que esperava o strafe como o mais fácil): com câmera de
  profundidade olhando para frente, andar para frente aparece direto no valor de cada pixel (sem casar nada),
  enquanto o strafe só aparece como deslocamento lateral da imagem: ~1.8 cm em 120 ms (strafe real ~0.15 m/s nos
  dados, a roda escorrega) ≈ 0.75 px a 3 m e 128 px, e o giro típico desloca ~7 px no mesmo sentido. Separar os
  dois exige paralaxe; chão plano e parede de frente não mudam com strafe. A 1ª camada com stride 2 ainda joga fora
  a informação sub-pixel. Usuário: GICP deve ser bem mais preciso que essa CNN (concordo, quando rastreia); NPU
  rodou YOLOv8n a ~100 Hz em 480p, então dá para subir a resolução.
* Mudanças (ideias do usuário): `train_motion.py --prior` (a cabeça recebe a média de giro e rodas no intervalo,
  da janela de obs já gravada: a CNN refina IMU + rodas; o token continua só visão) e `--s2d 4` (tronco tipo
  XFeat: space-to-depth 4×4 vira 64 canais, como conv one-hot congelada = só Conv para a NPU, no lugar das duas
  primeiras convs com stride). Checagem em `runs/motion_arch_check.py`. Ablação enfileirada depois da varredura
  (`/draft-nvme/alls/run_motion_ablate.sh` → `runs/motion_ablate.txt`, fim ABLATEDONE): prior; s2d + prior;
  s2d + prior + intervalo 240 ms (`--gap 4`). Resolução maior fica para depois de escolher a arquitetura.
* **Gargalo de CPU do `train_motion.py` (2026-12-02 15:00, agente)**: a causa não era o mmap nem o loop por shard,
  e sim as 20 threads OpenMP do torch no indexamento fp16 (`depth[t, n]`): com um núcleo ocupado pelo Genesis,
  as threads travam umas às outras nas barreiras. Medido no bb8 (`--bench 200`, lote 256, aluno rodando ao lado):
  montar o lote `Shards.batch` levava 544 ms com 18.7 núcleos a 100% (471 amostras/s); com 4 threads, 5.5 ms com
  3.6 núcleos (~46 k amostras/s, ~100×). Mudanças: `torch.set_num_threads(4)` quando `--device cuda`, e o próximo
  lote é montado numa thread em memória pinned enquanto a GPU treina o atual (`prefetch`); `--bench N` mede
  montagem, prep (+ modelo de sensor na GPU) e passo de treino, com e sem prefetch. Prep com prefetch: 16.6 k
  amostras/s (15 ms/lote, já limitado pela GPU dividida com o aluno a 100%). O passo completo não coube nos ~650 MB
  livres da GPU, fica para medir com a GPU livre. Equivalência: 400 iters em CPU, mesma semente, código velho e
  novo dão perdas e RMSE idênticos (it 400 −1.585; vx/vy/wz 0.105/0.048/0.363).
* **Ablação (2026-12-02 16:13–16:41, bb8, inclinação 0°, 20 épocas cada, `runs/motion_ablate.txt`)**, RMSE na
  validação na época 19:

  | variante | vx | vy | wz | tempo |
  |---|---|---|---|---|
  | base (só visão, acima) | 0.085 | 0.066 | 0.135 | ~2 min/época |
  | prior (IMU + rodas na cabeça) | **0.036** | **0.025** | **0.035** | ~42 s/época |
  | s2d 4 + prior | 0.037 | 0.025 | 0.037 | ~22 s/época |
  | s2d 4 + prior + intervalo 240 ms | 0.038 | 0.026 | 0.039 | ~20 s/época |

  * O prior derruba os três eixos: vy −62% vs a base (−70% vs o desvio do rótulo), wz −74%. A validação não
    oscilou mais no fim.
  * s2d não muda a precisão e treina ~2× mais rápido (resolução menor depois do tronco); fica como padrão para a
    resolução maior. O intervalo de 240 ms não ajudou.
  * Falta saber quanto disso é a visão: wz vem quase direto do giroscópio. Próximo passo: o mesmo treino com a
    imagem zerada (só prior) como piso; se ficar perto, a CNN não está agregando.
  * O tempo por época caiu de ~2 min para 20–40 s com a correção do gargalo de CPU (GPU livre agora).
* **Piso só prior (`--blind`, s2d 4 + prior, imagem zerada, 2026-12-02 19:40)**: vx 0.067, vy 0.030, wz 0.104.
  Com imagem: 0.037 / 0.025 / 0.037. A visão agrega em vx (−45%) e wz (−64%), mas em vy só −17%: o strafe vem quase
  todo de IMU + rodas. Melhorar vy pela visão continua em aberto (inclinação 10°/20°, resolução maior).
* **Inclinações 10°/20° e resolução 160×120 (`s2d 4 + prior`, 2026-12-03 01:22–01:54, `runs/d_tilts_overnight.txt`):**
  20 épocas cada na bb8, validação na época 19 + export ONNX/INT8 (PTQ por tensor):

  | variante (`s2d 4 + prior`) | ep 19 `vx` | ep 19 `vy` | ep 19 `wz` | export FP32 (`vx/vy/wz`) | export INT8 (`vx/vy/wz`) | token `\|INT8−FP32\|` |
  |---|---:|---:|---:|---|---|---:|
  | `--blind` (só prior, 0°) | 0.067 | 0.030 | 0.104 | — | — | — |
  | **0°, 128×96** (melhor) | **0.037** | **0.025** | 0.037 | — | — | — |
  | 10°, 128×96 (3.5 MB ONNX) | 0.038 | **0.025** | 0.038 | `0.030 / 0.023 / 0.027` | `0.043 / 0.025 / 0.038` | `14.1%` |
  | 20°, 128×96 (3.5 MB ONNX) | 0.039 | 0.027 | **0.035** | `0.032 / 0.024 / 0.028` | `0.054 / 0.030 / 0.035` | `16.0%` |
  | 0°, 160×120 (4.5 MB ONNX) | 0.038 | 0.026 | **0.035** | `0.031 / 0.025 / 0.025` | `0.059 / 0.028 / 0.031` | `14.6%` |

  Conclusões:
  1. **Inclinar a câmera para baixo (10° ou 20°) não melhora `vy`**: 0° e 10° empatam em `vy = 0.025` (0° vence
     em `vx`), e 20° piora (`0.027`) por colocar mais chão liso no quadro. Montagem horizontal (0°) segue ótima.
  2. **Subir resolução para 160×120 também não melhora `vy` (`0.025 → 0.026`)**, só ganha 2 mrad/s em `wz`
     (`0.037 → 0.035`). O limite em `vy` é geométrico do depth puro (chão plano e parede frontal são invariantes
     a strafe); melhorar `vy` além de `0.025` exigiria textura (RGB/IR) ou scan matching 3D.
  3. **INT8 (PTQ)** ainda degrada `vx` (de ~0.031 para 0.043–0.059, token 14–16% diferente), reforçando QAT se
     for rodar na NPU.
  4. Codificador escolhido automaticamente para o Estágio 2 (`student6_tfd`): **`motion_p0_s2d_prior` (0°, 128×96)**.

## Aluno D (depth), plano (2026-12-02)
* Hipótese: o patamar dos alunos A/B/C vem do que eles não conseguem observar. O professor sabe a velocidade e a
  posição reais; o aluno só tem IMU e encoders, e os motores de passo em malha aberta deixam o encoder cego ao
  escorregamento do rolete. O movimento da cena na câmera de profundidade mostra o deslocamento real, então o D
  deveria fechar justamente a parte de velocidade/posição (strafe curto, drift) que os outros não fecham.
* Requisito que muda o ambiente: **o chão plano atual não serve**. A profundidade de um plano liso é a mesma
  parado ou andando, então não carrega informação de movimento. O D precisa de cena com estrutura: paredes e
  caixas sorteadas por robô, a distâncias compatíveis com o Orbbec (alcance ~0.6–8 m).
* Sensor real: Orbbec Astra Pro, depth 640×480 a 30 Hz. Para o aluno: imagem reduzida (ex. 64×48 ou 80×60),
  ruído que cresce com a distância, buracos (pixels sem leitura), latência, e taxa de ~15–30 Hz contra 50 Hz da
  propriocepção (repete o último quadro entre leituras).
* Arquitetura: o aluno C mais um token por quadro: CNN pequena gera um token de profundidade, intercalado com os
  tokens de propriocepção no Transformer causal. Orçamento do robô: ~15 M parâmetros a ~30 Hz na CPU do Orange Pi
  (medido pelo usuário).
* Linha de base obrigatória para a comparação ser honesta: **C + odometria** (velocidade estimada por ICP do
  Mid-360/small_gicp, que o robô já vai ter), simulada como a velocidade real com ruído e atraso. Se o D não
  superar isso, a profundidade aprendida não se paga para seguir velocidade (ainda pode servir para navegação).
* Etapas:
  1. Benchmark de renderização em lote na bb8: `BatchRenderer` (gs_madrona, só CUDA/Linux; o PC não roda) com
     1024–8192 robôs a 64×48. Decide quantos robôs o DAgger do D usa; DAgger precisa de bem menos amostras que
     o PPO, então 512–1024 robôs bastam se for o limite.
  2. Cena com obstáculos sorteados por robô e o modelo de ruído do sensor.
  3. Aluno "C + odometria" (barato, sem câmera) e aluno D, ambos a partir do professor v3.
  4. Avaliação: os cenários atuais, mais o quadrado e o caso fora da distribuição (atrito/CoM além da faixa).
* Nada disso é necessário para o v3 terminar; a única dependência é o professor final, que gera os rótulos.
* Decisões de 2026-12-02 (com o usuário):
  * Sensor: só o Orbbec por enquanto. O Mid-360 é de qualidade duvidosa; um aluno Orbbec + LiDAR fica para depois.
  * Ambiente alvo: interno, com objetos no chão (cadeiras, caixas, pessoas); tarefas diversas, talvez competições.
    A cena de treino sorteia caixas, pernas finas (cadeira/pessoa), cilindros altos (pessoa) e paredes, e também
    cenas pobres (só uma parede, chão aberto) para o aluno aprender quando a profundidade não informa.
  * Como a CNN vê movimento: recebe **dois quadros juntos** (atual e ~100–150 ms antes, como canais), não um
    token por quadro: comparar pixel a pixel desde a primeira camada preserva o deslocamento de 1–2 px que um
    token resumido perderia. Saída: token de movimento + previsão (vx, vy, wz) com incerteza, supervisionada pela
    velocidade real do simulador (perda auxiliar: aprendizado forte, odometria medível isoladamente, e a
    incerteza ensina a desconfiar da câmera diante de parede lisa).
  * Duas etapas: (1) CNN sozinha em dataset gerado (robôs com comandos aleatórios, física sorteada); (2) aluno D =
    aluno C + token de movimento + "idade" do último quadro, DAgger do professor v3, CNN carregada da etapa 1.
  * Risco principal: strafe é o pior caso para profundidade (só desloca bordas: 3 cm a 2 m ≈ 1 px a 64×48), então
    resolução (96×72 padrão, testar 64×48–128×96) e intervalo entre quadros são medidos na etapa 1. RGB/IR do
    Astra veem a textura do chão e resolveriam área aberta: opção futura.
  * Comparações: C, C + odometria ideal (teto), C + ICP clássico na profundidade, D; D + LiDAR depois.
  * Hardware alvo: Orange Pi 4 Pro primeiro (hardware limitado deixa o paper mais interessante); Jetson
    provável depois; inferência externa só em último caso. A CNN roda na NPU (~3 TOPS, boa para CNN comum, ruim
    para atenção) e o Transformer/MLP nos Cortex-A76. Por isso a CNN usa só operações amigáveis à NPU (conv,
    BN, ReLU, pooling, formas estáticas), exporta sozinha para ONNX e precisa ser checada em INT8: estimar
    movimento exige precisão de sub-pixel, e a quantização pode custar caro.
  * Resolução: com a CNN na NPU dá para subir; padrão 128×96, até 160×120 (64×48–96×72 ficam para ablação).
  * Montagem: o Orbbec olha para frente, horizontal; a inclinação é ajustável no robô. O simulador sorteia/fixa a
    inclinação (0–20° para baixo) e a etapa 1 compara a precisão da odometria por inclinação, para escolher a
    montagem real.
  * Implementação delegada a um agente (Opus) em 2026-12-02 madrugada; revisar antes do commit.

### Setup do D implementado (2026-12-02, agente Opus, testado só em CPU)
* `depth_env.py` (DepthEnv): 23 obstáculos fixos (8 caixas, 8 pernas, 4 pessoas, 3 paredes) reposicionados por
  robô a cada reset; cenas clutter/parede/vazia 80/10/10%; nada a menos de 0.8 m do robô; câmera na montagem do
  demo.py + inclinação por robô; captura a 16.7 Hz, entrega 1 passo depois; sensor: 0.6–8 m, ruído
  0.5 mm + 2e-3·d², quantização, pixels perdidos, buracos em descontinuidade (2ª diferença da profundidade
  inversa, zero em qualquer plano; a 1ª versão apagava o chão).
* `gen_motion_data.py` (dataset da etapa 1, profundidade limpa em fp16; ruído aplicado no treino, novo a cada
  época), `train_motion.py` (CNN 5 estágios conv-BN-ReLU stride 2, 862k parâmetros, ~0.1 GMAC a 128×96; entrada
  profundidade inversa + máscara dos 2 quadros, 120 ms entre eles; NLL gaussiana em vx, vy, wz; erro por eixo, por
  tipo de cena e por inclinação), `export_motion.py` (ONNX só com Conv/Relu/Flatten/Gemm, INT8 por PTQ),
  `train_student.py --arch tfd` (D) e `--arch tf --odom` (C + odometria ideal, 40 ms, ruído 0.02).
* Testes (CPU): obstáculos nunca a menos de 0.8 m em 20 000 sorteios; ruído a 1 m 2.63 mm; corr(inclinação,
  fração de chão) 0.994; rótulo de velocidade bate com a média real (0.283 m/s a 0.3); smoke de todos os scripts.
  `test_env.py` continua passando (o env do professor só ganhou ganchos vazios).
* Não testado: BatchRenderer/gs_madrona em CUDA (primeira coisa a rodar na bb8), vazão de renderização, INT8 num
  modelo treinado (0.53% de erro do token num modelo sem treino não diz nada).
* Decisões a revisar: obstáculos sem colisão (o robô atravessa; quadros viram inválidos <0.6 m); todos os robôs
  capturam no mesmo passo; sombra IR simétrica (no Astra real é de um lado só); pernas finas (1–3 cm) quase somem
  nos buracos de borda a essa resolução.
* Risco: strafe a 0.3 m/s em 120 ms = 3.6 cm ≈ 1.5 px a 3 m e 128 px; cenas distantes podem não bastar.

### Primeiro teste do D em CUDA (2026-12-02 01:40, bb8)
* `test_depth.py` passa em CUDA (depois de corrigir um bug do teste: tensores em dispositivos diferentes).
* BatchRenderer funciona: 1024 robôs a 128×96 com profundidade a 16.7 Hz = 24 200 passos/s (8 066 quadros/s),
  mais rápido que o treino do professor com 8192 robôs. 4096 robôs: CUDA OOM (o Madrona ocupa a placa). O D usa
  1024 (talvez 2048).
* Imagens de exemplo (`runs/depth_samples.png`): chão em gradiente, caixas, parede e uma "pessoa" aparecem certos,
  com ruído e pixels perdidos. **Problema: as cenas são vazias demais.** Metade de cima é inválida (nada a menos
  de 8 m acima do horizonte), a faixa de baixo é chão a menos de 0.6 m, e o que sobra é quase só chão plano, que
  não muda com o movimento. Uma sala real tem paredes em volta. Correção: sala fechada com tamanho sorteado
  (3–10 m) e mais objetos, para quase todo quadro ter estrutura.

### Salas no D (2026-12-02 04:20, commit 77c9700)
* 80% dos robôs dentro de uma sala retangular sorteada (lados 3–10 m, independentes, giro aleatório, robô a ≥ 0.8 m
  das paredes); paredes de 10.5 m, que além dos cantos ficam escondidas atrás da parede que cruza. Por cima disso
  continua o tipo de cena (clutter/parede/vazia). Pool maior: 12 caixas, 12 pernas, colocados a até 5 m (antes 7).
* Limite conhecido: sem colisão, o robô sai da sala em episódios longos e vê as paredes por fora.
* Teste do sorteio (CPU): paredes sempre entre 0.9 e 9.1 m do robô, 80% em sala.
* O renderizador raster (CPU, docker) não desenha obstáculo nenhum (só o chão), então não serve para checar a
  cena; o Madrona não sobe com o professor ocupando a GPU (CUDA_ERROR_LAUNCH_OUT_OF_RESOURCES). Checagem visual
  (`runs/room_dbg2.py` → `runs/room_dbg2.png`, fração válida na metade de cima) roda quando o v4 terminar.
* Resultado em CUDA (8 robôs, 128×96): metade de cima válida 0% sem sala → 98% em sala vazia, 100% com
  clutter, 96% no padrão (80% em sala). Imagens com paredes, cantos, caixas e pernas. Pegadinha: os renderizadores
  só sincronizam as poses dos objetos no `step`; render logo após `reset_idx` mostra a cena antiga (o raster em
  CPU também desenha obstáculos depois de um step; `test_depth.py` agora checa a sala assim e passa).

## Decisões e ideias em aberto
* Na implantação: com comando zero, zerar o residual da política (os motores de passo seguram o robô). Combinado
  como útil, não implementado.
* Avaliar com CoM fixo (+3 cm, como o teleop) além da média sorteada, para pegar vieses por CoM.
* Alunos: refazer a partir do v3. Se o patamar de imitação continuar, tentar janela maior, GRU com estado
  carregado, mais épocas; métrica fora da distribuição (atrito/CoM além da faixa de treino) ainda não existe.
* Calibrar o atrito de rolamento no robô real (meados de dez/2026): é o maior risco sim-to-real.

## Infra (resumo)
* bb8 (Core Ultra 7 265K + RTX 5070 Ti 16 GB): 8192 envs ≈ 21–22k passos/s; o gargalo é 1 thread de CPU lançando
  kernels do Genesis. RX 7600 (PC): ~2.6k passos/s; eval completo de uma política leva ~2 h.
* Teleop: no Windows o viewer do Genesis trava (0xC0000005); no WSL usar `GALLIUM_DRIVER=d3d12` (`runs/teleop.sh`),
  senão renderiza na CPU (llvmpipe, ~10 fps).

## small_gicp do robô em profundidade simulada (2026-12-02 ~23:30, agente, `sim/genesis/rl/gicp_sim.py`)
* Pipeline idêntico ao da Orange Pi (`pointcloud_odometry`): Astra 640x480, stride 8x8, 0.4–3.8 m, VGICP
  frame-to-submap com voxel 0.15 m, chute pela odometria de roda, gate adaptativo e LOST após 10 rejeições. 20 Hz,
  5 cenas × 14 movimentos × 4 layouts. Resultados brutos em `runs/gicp_sim*/`.
* **Cenas informativas, translação até 0.8 m/s:** deriva ~1 cm/m, direção 0.1–0.2 mrad/m; seq80 (17 m) termina
  com 8 cm / 2 mrad. Quase nenhuma perda (0.05/min).
* **Rotação ≥ 1 rad/s:** perde o tracking 55–80% do tempo (LM não converge ou falha no gate; o mapa para de
  crescer). Episódios de 1.4–5 s; ao voltar, a pose salta ~10 cm / 40 mrad (p90 50 cm / 150 mrad).
* **Cenas degeneradas (uma parede, chão vazio):** vira odometria de roda; seq80 termina com 26 cm / 0.44 rad.
* Erro por quadro bimodal, ditado pela geometria e não pela velocidade: ~2–3 mm em vistas bem condicionadas,
  ~23 mm RMS (até 47 mm) deslizando ao longo de parede ou chão (72% dos quadros em movimento). Causa: voxel de
  15 cm (5 cm ou GICP com kd-tree < 1 mm).
* A deriva cresce com a distância e o giro, não com o tempo; parado não deriva.
* Problemas no código do robô: `max_corr_dist` não tem efeito com GaussianVoxelMap (fica 1.0 m), então o raio
  maior de relocalização não faz nada; o twist publicado é diferença finita no frame odom rotulado como base_link.
* **Contra o `Odom` "real" atual:**
  * a posição está aproximadamente certa;
  * a direção está 20× pessimista em cenas boas e otimista em cenas degeneradas;
  * o ruído do twist (0.02) é muito otimista: o real fica em 0.04–0.06 em cenas boas e 0.3–0.5 nas degeneradas;
  * a **perda de tracking está muito subestimada**: no real ela vem do giro, não de uma taxa constante.
* Proposta para o modelo:
  * 20 Hz;
  * deriva por distância e giro: pos 0.015 m/√m, direção 0.002 rad/√m + 0.01 rad/√rad;
  * modo degenerado por episódio (~50%, +20 mm em uma direção);
  * perda com taxa ~0.3/s quando |ω| > 0.7 rad/s, até voltar a ~30° da direção (máx. 5 s); salto N(10 cm, 50 mrad);
  * twist vindo de roda/IMU em vez do ICP.
* No robô, também vale corrigir: voxel menor ou GICP com kd-tree, e o tratamento de rotação rápida.

### Modelo `Odom` calibrado e conservador (`ODOM_PRESETS["gicp"]`, 2026-12-02 ~23:20)
* Implementado em `sim/genesis/rl/train_student.py` (`Odom` + `ODOM_PRESETS["gicp"]`), exposto via
  `train_student.py --odom-preset gicp` e `check_dt.py --odom preset=gicp` (com overrides `k=v` por cima).
* Mantém **total compatibilidade** com checkpoints antigos (mesma interface de 7 dims `[twist(3), heading_err(1),
  pos_err(2), valid(1)]` e comportamento legado quando os campos novos estão zerados), permitindo inclusive avaliar
  `student5_tf_gicp` direto sob `--odom preset=gicp`.
* Parâmetros calibrados a partir do `gicp_sim.py` e **inflados ~1.3–1.5× de propósito** (margem para efeitos ausentes
  na profundidade simulada: multipath IR, superfícies pretas/reflexivas, pessoas/objetos dinâmicos, latência da
  Orange Pi):

  | fenômeno | medido (`gicp_sim`) | `ODOM_PRESETS["gicp"]` |
  |---|---|---|
  | taxa / latência | 20 Hz, poucos ms no PC | **20 Hz exatos** (acumulador fracionário 2/3 passos a 50 Hz, sem arredondar p/ 25 Hz), **delay 4 passos (80 ms)** |
  | ruído pose parado | 0.5–1 mm / 0.5 mrad | **2 mm / 2 mrad** |
  | ruído pose em movimento | 2–3 mm / 1.3 mrad (info) | `+0.015·\|v\|` m e `+0.005·\|v\|` rad (~6.5 mm / 3.5 mrad a 0.3 m/s) |
  | ruído twist | 0.04–0.06 (info), 0.3–0.5 (degen) | **0.06** m/s (info) + **0.35** m/s em movimento no modo degenerado (**0.41** m/s total) |
  | deriva (0 parado) | info ~1 cm/m, 0.2 mrad/m; degen 1.5–5 cm/m, 15–26 mrad/m | **por distância/giro**: info `0.020 m/√m`, `0.004 rad/√m + 0.015 rad/√rad`; degen `0.050 m/√m`, `0.080 rad/√m` |
  | modo degenerado/deslizamento | ~50–72% em movimento, 15–23 mm ao longo da parede | **55% dos episódios**, +**25 mm** RMS ao longo de um eixo horizontal aleatório e +**8 mrad** em movimento |
  | rejeições isoladas | 1–2% dos quadros em movimento | **4%** por tick de 20 Hz em movimento (`valid=0` por 1 quadro) |
  | `LOST` translação | 0.001 /s | **0.015 /s** (~0.9/min, oclusões/dinâmicos) |
  | `LOST` rotação | `\|ω\| ≥ 1`: 55–80% do tempo, 4.9/2.4/1.4 s (1/2/3 rad/s) | dispara acima de **0.6 rad/s** (`0.35·\|ω\|/0.6` /s); recupera ao voltar a **< 26° (0.45 rad)** da direção inicial (mín. **0.8 s**, máx. **5.5 s**) |
  | salto na relocalização | med 8–14 cm / 30–60 mrad; p90 30–80 cm / 120–175 mrad | `jump_pos=0.12 m`, `jump_yaw=0.06 rad` + cauda pesada (**15%** com fator **3.5×**) |

* Verificação estatística (`sim/genesis/rl/test_odom.py`, 4096 envs, CPU, tudo passa):
  * **Parado (20 s):** deriva 0, ruído `2.00 mm / 2.01 mrad`.
  * **Translação `seq80` (16.9 m a 0.3 m/s):** invalid `6.3%`; informativa pos final med/RMS **13.7 / 25.2 cm**, yaw
    med **22.6 mrad**, twist std **0.060 m/s**; degenerada pos final med/RMS **28.0 / 38.2 cm**, yaw med **233 mrad**,
    twist std **0.411 m/s**.
  * **Giro 1 / 2 / 3 rad/s (20 s):** tempo `LOST` **74.3 / 76.1 / 76.8%**, duração mediana **5.50 / 2.92 / 1.96 s**,
    salto na volta pos med/p90 **15.8 / 39.7 cm**, yaw med/p90 **46 / 134 mrad**.
  * **Zero host sync** no `Odom.__call__` (todas as atualizações e resets mascarados via `torch.where`).
* **Fila lançada na bb8** (2026-12-02 23:32, tmux `student6`, `/draft-nvme/alls/run_student6_gicp.sh`, log em
  `runs/student6_queue.log`, saída em `runs/eval_student6_gicp.txt` terminando com `S6DONE`): aguarda `ROBUSTDONE`
  de `eval_odom_robust.txt`, sincroniza `staging_s6/` (`train_student.py`, `check_dt.py`, `test_odom.py`), valida
  `test_odom.py`, avalia `student5_tf_gicp` sob `--odom preset=gicp` (3 s rand/+3 cm e 10 s), treina
  `student6_tf_gicp` (400 iters, 8192 envs, `--odom-preset gicp`, a partir do professor v4 it400) e avalia o
  `student6_tf_gicp` (3 s rand/+3 cm, 10 s rand, só cenas informativas `degen_p=0` e só degeneradas `degen_p=1`).
  Em 23:39 `ROBUSTDONE` disparou, `test_odom.py` passou na bb8 e a fila já começou a avaliação baseline do `student5`.
* **Eval `student5_tf_gicp` vs `student6_tf_gicp` sob `preset=gicp` (2026-12-03 01:22, `runs/eval_student6_gicp.txt`)**:
  `student6_tf_gicp` (400 iters, 8192 envs, `--odom-preset gicp`, fim do treino: loss `0.151`, gap `0.335`, ep_rew
  `41.7`, `|head|` `0.023–0.026`). `dt=2 ms`, 1024 envs, `fell=0` em todos os blocos:

  | cenário (3 s / 10 s sob `preset=gicp`) | `student5` (3 s) | **`student6` (3 s)** | `student6` (+3 cm, 3 s) | `student5` (10 s) | **`student6` (10 s)** | `student6` info (`degen=0`, 3 s) | `student6` degen (`degen=1`, 3 s) |
  |---|---:|---:|---:|---:|---:|---:|---:|
  | `forward` \|e\| / \|head\| | 5.6 cm / 0.016 | **3.5 cm / 0.005** | 3.5 cm / 0.006 | 11.0 cm / 0.036 | **3.0 cm / 0.010** | 3.4 cm / 0.005 | 3.5 cm / 0.006 |
  | `strafe_l` \|e\| / \|head\| | 14.0 cm / 0.023 | **11.7 cm / 0.011** | 12.0 cm / 0.014 | 33.9 cm / 0.052 | **32.5 cm / 0.020** | 11.4 cm / 0.011 | 11.9 cm / 0.012 |
  | `strafe_r` \|e\| / \|head\| | **13.7 cm** / 0.020 | 15.6 cm / **0.011** | 17.3 cm / 0.020 | **34.1 cm** / 0.044 | 43.6 cm / **0.020** | 15.7 cm / 0.011 | 15.6 cm / 0.011 |
  | `diagonal` \|e\| / \|head\| | **13.3 cm** / 0.019 | 17.3 cm / **0.006** | 14.0 cm / 0.008 | **30.9 cm** / 0.050 | 41.8 cm / **0.016** | 17.0 cm / 0.006 | 17.4 cm / 0.007 |
  | `spin` \|head\| | 0.026 | 0.026 | 0.026 | 0.088 | 0.090 | 0.026 | 0.027 |
  | `fwd_turn_l` \|head\| | 0.029 | 0.028 | 0.034 | 0.092 | 0.098 | 0.028 | 0.029 |
  | `fwd_turn_r` \|head\| | 0.097 (max 0.31) | **0.067** | 0.060 | 0.272 (max **1.07**) | **0.130** | 0.063 | 0.067 |
  | `stand` \|e\| / \|head\| | 2.7 cm / 0.008 | **1.3 cm / 0.006** | 1.4 cm / 0.006 | 4.7 cm / 0.016 | **2.7 cm / 0.010** | 1.3 cm / 0.006 | 1.3 cm / 0.006 |
  | `square` \|e\| / \|head\| | 11.6 cm / 0.035 | **7.5 cm / 0.009** | **7.4 cm / 0.009** | 11.5 cm / 0.036 | **7.5 cm / 0.009** | 6.9 cm / 0.007 | 7.7 cm / 0.011 |

  Conclusões:
  1. **O `student5` (treinado na odometria otimista) sofreu forte degradação sob `preset=gicp`:** `square` foi de
     `7.6 → 11.6 cm` (`|head| 0.007 → 0.035`, max `0.37 rad`), `forward` em 10 s subiu para `11.0 cm / 0.036 rad`, e
     `fwd_turn_r` em 10 s explodiu para **`0.272 rad` (max `1.07 rad` = 61°)**. Confirma que o vídeo otimista do
     `student5` não representava o `small_gicp` real.
  2. **Retreinar no `preset=gicp` (`student6_tf_gicp`) cortou o erro de direção em 2.5–4× em tudo e recuperou o
     fechamento do quadrado (`7.5 cm / 0.009 rad`, igual ao professor v4 `7.5 cm`!)**, com `forward` em 10 s caindo
     para `3.0 cm / 0.010 rad`, `stand` para `1.3 cm` e `fwd_turn_r` em 10 s caindo pela metade (`0.272 → 0.130`).
  3. **Imune ao modo degenerado (`degen=0` vs `degen=1` quase idênticos):** aprendeu a filtrar o twist ruidoso
     (`0.41 m/s`) e o deslizamento de `25 mm` sem desestabilizar. Em troca, ficou mais cauteloso em confiar na pose
     do GICP, deixando um viés residual em `strafe_r` (`vy = -0.278/-0.271`) e `diagonal` (`vx = 0.216`) que acumula
     em 10 s (`42–44 cm`, ainda bem abaixo dos `58–77 cm` do C sem odom). Nos giros de 10 s, como o GICP fica
     `LOST ~75%` do tempo, ambos caem naturalmente para o piso do BNO086 (`~0.09 rad`).
  4. **Vídeo comparativo** `docs/media/teacher_vs_student6_tf_gicp.mp4` (6.4 min de render na RX 7600, 80 s,
     CoM +3 cm, atrito 0.7, sob `preset=gicp` realista+pessimista):

     | fase | professor v4 | **`student6_tf_gicp`** (realista) | `student5` (otimista) | C v4 (sem odom) |
     |---|---:|---:|---:|---:|
     | 3 quadrados (24 s) | 10.2 cm, +0.1° | **13.4 cm, −1.2°** | 11.4 cm, −0.3° | 27.9 cm, +0.4° |
     | 3 oitos (63 s) | 3.8 cm, +0.3° | **31.5 cm, −2.3°** | 9.9 cm, −1.6° | 62.4 cm, +6.2° |
     | frente/trás ×2 (79 s) | 4.9 cm, −0.0° | **16.0 cm, −4.7°** | 3.6 cm, −3.5° | 67.4 cm, +9.4° |

     Resultado bem mais realista que o vídeo otimista do `student5`: mantém o erro limitado (~13–31 cm em 80 s,
     terminando em 16 cm / −4.7°), ~4× menor que o aluno sem odometria (67 cm / +9.4°), refletindo a deriva real do
     `small_gicp` + margem conservadora.
* **Eval `student6_mlp_gicp` (Aluno A + `preset=gicp`, 2026-12-03 02:49, `runs/eval_student6_mlp_gicp.txt`)**:
  retomado do iter 135 → 400 na bb8 (8192 envs; fim do treino: loss `0.202`, gap `0.356`, ep_rew `42.8`, `|head|`
  `0.032`). `dt=2 ms`, 1024 envs, `fell=0` em todos os blocos, comparado com `student6_tf_gicp`:

  | cenário (`preset=gicp`) | `A mlp` (3 s) | `C tf` (3 s) | `A mlp` (+3 cm, 3 s) | `A mlp` (10 s) | `C tf` (10 s) | `A mlp` `degen=0 / 1` (3 s) |
  |---|---:|---:|---:|---:|---:|---:|
  | `forward` \|e\| / \|head\| | **3.0 cm / 0.003** | 3.5 cm / 0.005 | 3.6 cm / 0.003 | **2.7 cm / 0.006** | 3.0 cm / 0.010 | 3.0 / 3.0 cm · 0.003 / 0.003 |
  | `strafe_l` \|e\| / \|head\| | 14.7 cm / **0.010** | **11.7 cm** / 0.011 | 15.0 cm / 0.006 | 37.7 cm / **0.014** | **32.5 cm** / 0.020 | 14.4 / 15.0 cm |
  | `strafe_r` \|e\| / \|head\| | 18.2 cm / **0.008** | **15.6 cm** / 0.011 | 20.2 cm / 0.012 | 52.8 cm / **0.014** | **43.6 cm** / 0.020 | 17.9 / 18.3 cm |
  | `diagonal` \|e\| / \|head\| | **13.5 cm** / 0.008 | 17.3 cm / **0.006** | **13.2 cm** / 0.006 | **35.1 cm / 0.010** | 41.8 cm / 0.016 | 13.1 / 13.8 cm |
  | `spin` \|head\| | **0.024** | 0.026 | 0.023 | **0.081** | 0.090 | 0.024 / 0.025 |
  | `fwd_turn_l` \|head\| | **0.026** | 0.028 | 0.026 | **0.092** | 0.098 | 0.025 / 0.027 |
  | `fwd_turn_r` \|head\| | **0.036** (max 0.14) | 0.067 (max 0.30) | **0.046** | **0.083** (max 0.28) | 0.130 (max 0.75) | 0.033 / 0.037 |
  | `stand` \|e\| / \|head\| | 2.2 cm / 0.006 | **1.3 cm** / 0.006 | 2.1 cm / 0.006 | 4.5 cm / **0.008** | **2.7 cm** / 0.010 | 2.2 / 2.2 cm |
  | `square` \|e\| / \|head\| | 12.0 cm / **0.005** | **7.5 cm** / 0.009 | 10.3 cm / **0.005** | 12.0 cm / **0.005** | **7.5 cm** / 0.009 | 11.7 / 12.6 cm |

  Conclusões:
  1. **Trade-off nítido entre A (`mlp`) e C (`tf`) sob `preset=gicp`:** o MLP superou o TF em **direção** em quase
     todos os cenários (e sem os picos do TF: `fwd_turn_r` 10 s `0.083` max `0.28` vs `0.130` max `0.75`; `square`
     `0.005` max `0.030` vs `0.009` max `0.140`) e venceu em `diagonal` e curvas.
  2. **O TF vence em correção de posição no strafe e no quadrado** (`square 7.5 cm` vs `12.0 cm`, `strafe 10 s
     32.5/43.6 cm` vs `37.7/52.8 cm`, `stand 2.7` vs `4.5 cm`): o MLP confia menos na pose do GICP (fica quase
     insensível a `degen=0/1`), evitando saltos mas deixando escapar mais velocidade lateral (`vy = 0.282/-0.267`).
  3. **Vídeo comparativo** `docs/media/teacher_vs_student6_mlp_gicp.mp4` (6.3 min na RX 7600, mesma realização de
     `preset=gicp` que o vídeo do TF, 80 s):
     - 3 quadrados: `20.6 cm, −1.6°` (TF: **13.4 cm, −1.2°**; sem odom: `27.9 cm`)
     - 3 oitos: `43.9 cm, −3.4°` (TF: **31.5 cm, −2.3°**; sem odom: `62.4 cm`)
     - frente/trás ×2: `33.3 cm, −4.6°` (TF: **16.0 cm, −4.7°**; sem odom: `67.4 cm, +9.4°`)
     Confirma o eval: em trajetória longa de 80 s, o **TF aproveita bem melhor a pose do GICP** para manter a
     posição (termina em 16 cm vs 33 cm do MLP), enquanto ambos seguram a direção de forma parecida (~−4.6°).
* **Eval `student6_gru_gicp` (Aluno B + `preset=gicp`, 2026-12-03 04:08, `runs/eval_student6_gru_gicp.txt`)**:
  400 iters, 8192 envs, ~78k parâmetros (fim do treino: loss `0.184`, gap `0.353`, ep_rew `41.5`, `|head|` `0.028`).
  `dt=2 ms`, 1024 envs, `fell=0` em todos os blocos. Comparação direta **A (`mlp`) × B (`gru`) × C (`tf`)** sob
  `preset=gicp`:

  | cenário (`preset=gicp`, 3 s / 10 s) | `A mlp` (3 s) | **`B gru` (3 s)** | `C tf` (3 s) | `A mlp` (10 s) | **`B gru` (10 s)** | `C tf` (10 s) |
  |---|---:|---:|---:|---:|---:|---:|
  | `forward` \|e\| / \|head\| | **3.0 cm / 0.003** | 4.4 cm / 0.006 | 3.5 cm / 0.005 | **2.7 cm / 0.006** | 4.9 cm / 0.012 | 3.0 cm / 0.010 |
  | `strafe_l` \|e\| / \|head\| | 14.7 cm / **0.010** | 14.4 cm / 0.011 | **11.7 cm** / 0.011 | 37.7 cm / **0.014** | 36.9 cm / 0.039 | **32.5 cm** / 0.020 |
  | `strafe_r` \|e\| / \|head\| | 18.2 cm / **0.008** | **13.8 cm / 0.008** | 15.6 cm / 0.011 | 52.8 cm / 0.014 | **30.2 cm / 0.013** | 43.6 cm / 0.020 |
  | `diagonal` \|e\| / \|head\| | **13.5 cm** / 0.008 | 18.4 cm / 0.009 | 17.3 cm / **0.006** | **35.1 cm / 0.010** | 42.7 cm / 0.038 | 41.8 cm / 0.016 |
  | `spin` \|head\| | 0.024 | **0.021** | 0.026 | **0.081** | 0.107 | 0.090 |
  | `fwd_turn_l` \|head\| | **0.026** | 0.037 | 0.028 | 0.092 | **0.081** | 0.098 |
  | `fwd_turn_r` \|head\| | 0.036 | **0.025** | 0.067 | **0.083** | 0.091 | 0.130 |
  | `stand` \|e\| / \|head\| | 2.2 cm / 0.006 | 1.5 cm / 0.006 | **1.3 cm** / 0.006 | 4.5 cm / **0.008** | 3.0 cm / 0.009 | **2.7 cm** / 0.010 |
  | `square` \|e\| / \|head\| | 12.0 cm / **0.005** | **7.2 cm** / 0.006 | 7.5 cm / 0.009 | 12.0 cm / **0.005** | **7.2 cm** / 0.006 | 7.5 cm / 0.009 |

  Conclusões:
  1. **Com apenas ~78k parâmetros (4× menor que o TF), o GRU conseguiu o melhor fechamento de quadrado (`7.2 cm /
     0.006 rad`, +3 cm: `7.5 cm`), o melhor `strafe_r` (`13.8 cm` em 3 s, `30.2 cm` em 10 s) e o melhor `fwd_turn_r`
     em 3 s (`0.025`, máx `0.077`)**, mantendo imunidade ao modo degenerado (`degen=0/1` praticamente idênticos).
  2. **Ponto fraco em 10 s:** desenvolve alguns picos de direção em `strafe_l` (`0.039`, máx `0.406`), `diagonal`
     (`0.038`, máx `0.257`) e `spin` (`0.107`, máx `0.528`), onde MLP e TF seguram melhor a estabilidade longa.
  3. **Vídeo comparativo** `docs/media/teacher_vs_student6_gru_gicp.mp4` (6.5 min na RX 7600, mesma realização de
     `preset=gicp` que os vídeos de A e C, 80 s):
     - 3 quadrados: **`5.6 cm, −1.4°`** (TF: `13.4 cm, −1.2°`; MLP: `20.6 cm, −1.6°`; professor: `10.2 cm`)
     - 3 oitos: **`15.5 cm, −2.5°`** (TF: `31.5 cm, −2.3°`; MLP: `43.9 cm, −3.4°`; professor: `3.8 cm`)
     - frente/trás ×2: **`4.9 cm, −5.0°`** (TF: `16.0 cm, −4.7°`; MLP: `33.3 cm, −4.6°`; professor: `4.9 cm`)
     **Melhor desempenho de posição nos 80 s entre A, B e C** (metade do erro do TF nos oitos e empatado com o
     professor no fim em 4.9 cm), usando apenas ~78k parâmetros — ótimo candidato para CPU da Orange Pi.
* **Eval `student6_tf_gicp_h32` (C + `preset=gicp` com janela dobrada `--hist 32` = 0.64 s, 2026-12-03 05:51,
  `runs/eval_student6_tf_h32.txt`)**: 400 iters, 8192 envs, `--n-mb 64` (15.6/16.3 GB VRAM, sem OOM; fim do treino:
  loss `0.100`, gap `0.299`, ep_rew `42.0`, `|head|` `0.019` — loss 34% menor que `h=16`!). `dt=2 ms`, `fell=0`:

  | cenário (`preset=gicp`, 3 s / 10 s) | `C tf h=16` (3 s) | **`C tf h=32` (3 s)** | `C tf h=16` (10 s) | **`C tf h=32` (10 s)** | `B gru h=16` (10 s) |
  |---|---:|---:|---:|---:|---:|
  | `forward` \|e\| / \|head\| | 3.5 cm / 0.005 | **3.3 cm / 0.005** | **3.0 cm / 0.010** | 4.5 cm / 0.012 | 4.9 cm / 0.012 |
  | `strafe_l` \|e\| / \|head\| | **11.7 cm / 0.011** | 12.0 cm / 0.015 | 32.5 cm / **0.020** | **26.6 cm** / 0.033 | 36.9 cm / 0.039 |
  | `strafe_r` \|e\| / \|head\| | 15.6 cm / 0.011 | **13.6 cm / 0.011** | 43.6 cm / 0.020 | **29.7 cm** / 0.028 | 30.2 cm / **0.013** |
  | `diagonal` \|e\| / \|head\| | 17.3 cm / **0.006** | **13.4 cm** / 0.009 | 41.8 cm / **0.016** | **22.8 cm** / 0.032 | 42.7 cm / 0.038 |
  | `spin` \|head\| | **0.026** | 0.030 | **0.090** | 0.096 | 0.107 |
  | `fwd_turn_l` \|head\| | **0.028** | 0.032 | 0.098 | 0.100 | **0.081** |
  | `fwd_turn_r` \|head\| / \|e\| | 0.067 / 7.3 cm | **0.053 / 6.8 cm** | 0.130 (max 0.75) / 10.9 cm | 0.134 (max **0.36**) / **7.9 cm** | **0.091** / **7.2 cm** |
  | `stand` \|e\| / \|head\| | **1.3 cm / 0.006** | 1.5 cm / 0.009 | **2.7 cm / 0.010** | 2.8 cm / 0.011 | 3.0 cm / **0.009** |
  | `square` \|e\| / \|head\| | **7.5 cm / 0.009** | 13.0 cm / 0.010 | 7.5 cm / 0.009 | 13.0 cm / 0.010 | **7.2 cm / 0.006** |

  Conclusões:
  1. **Dobrar a janela (`0.32 → 0.64 s`, ~13 quadros GICP) deu o melhor rastreio sustentado de velocidade e posição
     em 10 s de todos os alunos:** `strafe_l` caiu para `26.6 cm`, `strafe_r` para `29.7 cm` (`vy = −0.296` de
     `−0.300`) e `diagonal` caiu quase pela metade (`41.8 → 22.8 cm`), mantendo imunidade a `degen=0/1` e cortando
     o pico de `fwd_turn_r` 10 s (`0.75 → 0.36 rad`).
  2. **Trade-off:** no quadrado curto (lados de 2 s) e em `strafe_l` +3 cm, ficou ligeiramente atrás do `h=16` e do
     GRU (`square 13.0 vs 7.5/7.2 cm`, `strafe_l +3 cm |head| 0.038 vs 0.014/0.011`).
  3. **Vídeo comparativo** `docs/media/teacher_vs_student6_tf_h32.mp4` (6.5 min na RX 7600, mesma realização de
     `preset=gicp` de A, B e C `h=16`, 80 s):
     - 3 quadrados: `15.3 cm, −2.7°` (`h=16`: `13.4 cm`; GRU: **5.6 cm**; MLP: `20.6 cm`)
     - 3 oitos: **`16.7 cm, −2.5°`** (`h=16`: `31.5 cm`; GRU: **15.5 cm**; MLP: `43.9 cm`) — cortou o erro nos
       oitos quase pela metade frente ao `h=16`!
     - frente/trás ×2: **`10.6 cm, −4.4°`** (`h=16`: `16.0 cm, −4.7°`; GRU: **4.9 cm, −5.0°**; MLP: `33.3 cm`) —
       melhor direção final entre os quatro alunos com odometria.
* **Eval `student6_tfd` (Aluno D Estágio 2 — política ponta a ponta com `DepthEnv` + `motion_p0_s2d_prior`, sem
  odometria externa, 2026-12-03 06:36, `runs/eval_student6_tfd.txt`)**: 400 iters, 1024 envs (`9.8M` passos = 8×
  menos dados que A/B/C), `--freeze-enc 50 --aux-w 0.1`, ~32 min de treino + 13 min de eval. `dt=2 ms`, `fell=0`:

  | cenário (`DepthEnv`, pitch 0°) | `D tfd` (3 s) | `D tfd` (+3 cm, 3 s) | `D tfd` (10 s) | `C v5` sem odom (3 s / 10 s) | `C tf h=32` + GICP (3 s / 10 s) |
  |---|---:|---:|---:|---:|---:|
  | `forward` \|e\| / \|head\| | 5.9 cm / 0.030 | 5.4 cm / 0.029 | 14.6 cm / 0.042 | **2.2 cm / 0.006** · 5.4 / 0.007 | 3.3 / 0.005 · 4.5 / 0.012 |
  | `strafe_l` vy / \|e\| / \|head\| | 0.238 / 25.0 cm / 0.034 | 0.232 / 26.0 / 0.059 | 77.0 cm / 0.085 | 0.287 / 15.2 / 0.012 · 57.9 / 0.019 | **12.0 / 0.015 · 26.6 / 0.033** |
  | `strafe_r` vy / \|e\| / \|head\| | −0.215 / 31.1 cm / 0.015 | −0.212 / 31.7 / 0.023 | 93.4 cm / 0.022 | −0.298 / 18.3 / 0.033 · 76.7 / 0.061 | **13.6 / 0.011 · 29.7 / 0.028** |
  | `diagonal` \|e\| / \|head\| | 26.1 cm / 0.041 | 25.3 cm / 0.050 | 76.5 cm / 0.076 | 10.3 / 0.010 · 31.3 / 0.011 | **13.4 / 0.009 · 22.8 / 0.032** |
  | `spin` \|head\| | 0.061 | 0.064 | 0.122 | 0.024 · 0.085 | 0.030 · 0.096 |
  | `fwd_turn_l/r` \|head\| | 0.044 / 0.037 | 0.042 / 0.036 | 0.100 / 0.098 | 0.044 / 0.032 · 0.102 / 0.097 | 0.032 / 0.053 · 0.100 / 0.134 |
  | `stand` \|e\| / \|head\| | 1.5 cm / 0.018 | 1.5 cm / 0.016 | 3.8 cm / 0.032 | 1.5 / 0.012 · 2.9 / 0.017 | 1.5 / 0.009 · 2.8 / 0.011 |
  | `square` \|e\| / \|head\| | **12.1 cm** / 0.035 | **13.7 cm** / 0.031 | **12.1 cm** / 0.036 | 18.6 / 0.008 · 18.6 / 0.008 | 13.0 / 0.010 (h16: **7.5**) |

  Diagnóstico e conclusões:
  1. **Primeiro teste ponta a ponta do Aluno D funcionou sem OOM e com `fell=0`**, fechando o quadrado melhor que o
     C v5 sem odometria (`12.1 cm` vs `18.6 cm`), mas **ficou bem abaixo dos alunos com GICP e abaixo do C v5 em
     strafe e direção em linha reta** (`vy 0.238/−0.215`, `forward |head| 0.030`, `strafe 25–31 cm` em 3 s; checado
     também em `dt=0.005`, mesmo padrão: `forward 0.029`, `strafe 20.5/25.9 cm`).
  2. **Duas causas identificadas no `log.csv`:**
     - **Descongelar o codificador no iter 50 com `aux_w=0.1` prejudicou a imitação:** antes de descongelar (iter
       49, `beta=0.02`), `gap` já estava em `0.283` e `|head|` em `0.0103`; no iter 50–75 o descongelamento fez o
       `gap` saltar para `0.380` e só voltou a `0.300` no iter 399.
     - **Subtreinado (8× menos passos que A/B/C):** `1024 envs × 400 iters = 9.8M` passos (contra `78.6M` de A/B/C).
     - Além disso, o token de profundidade tem ruído de giro `0.037 rad/s` (~10× maior que o BNO086 em 3 s sem giro),
       enquanto em episódios longos de 20 s de treino (com giros aleatórios) ele ajudou a cortar a deriva de escala
       do giro (`ep_end_heading_err = 0.0155` vs `0.032` do C sem odom).
  3. **Bônus da manhã enfileirado na bb8** (07:00 → ~09:00, tmux `morning`, `/draft-nvme/alls/run_morning.sh`):
     (a) **`student6_tfd_frozen`** (`--freeze-enc 1000`, codificador congelado, 600 iters = 14.7M passos, ~42 min com
     eval) para testar se o congelamento + mais iters corrige o D; e (b) **`student6_gru_gicp_h32`** (B `gru` com
     `--hist 32 --n-mb 64`, 400 iters, ~1h15m com eval), combinando o vencedor dos vídeos de 80 s (`gru`) com a
     janela dobrada (`h=32`).
* **Eval `student6_tfd_frozen` (Aluno D com codificador congelado, 600 iters, 2026-12-03 07:43,
  `runs/eval_student6_tfd_frozen.txt`)**: `dt=2 ms`, 1024 envs, `fell=0`. Confirmou a hipótese em cheio no strafe:

  | cenário (`DepthEnv`, pitch 0°) | `D unfrozen` (3 s / 10 s) | **`D frozen` (3 s / 10 s)** | `D frozen` (+3 cm, 3 s) | `C v5` sem odom (3 s / 10 s) | `C tf h=32` + GICP (10 s) |
  |---|---:|---:|---:|---:|---:|
  | `forward` \|e\| / \|head\| | 5.9/0.030 · 14.6/0.042 | 4.1/0.055 · 27.6/0.115 | 4.0 cm / 0.060 | **2.2/0.006 · 5.4/0.007** | **4.5 / 0.012** |
  | `strafe_l` vy / \|e\| / \|head\| | 0.238 · 25.0 · 77.0 cm | **0.298 · 12.2 · 30.3 cm** (0.021/0.027) | **13.1 cm / 0.009** | 15.2 · 57.9 cm | **26.6 cm** / 0.033 |
  | `strafe_r` vy / \|e\| / \|head\| | −0.215 · 31.1 · 93.4 cm | **−0.296 · 12.6 · 31.5 cm** (0.017/0.021) | **13.5 cm / 0.013** | 18.3 · 76.7 cm | **29.7 cm** / 0.028 |
  | `diagonal` \|e\| / \|head\| | 26.1/0.041 · 76.5/0.076 | **14.1**/0.054 · 64.6/0.140 | 14.0 cm / 0.054 | **10.3/0.010 · 31.3/0.011** | **22.8 / 0.032** |
  | `spin` \|head\| | 0.061 · 0.122 | **0.030 · 0.097** | 0.031 | **0.024 · 0.085** | 0.096 |
  | `stand` \|e\| / \|head\| | 1.5/0.018 · 3.8/0.032 | **1.6/0.009 · 3.3/0.017** | 1.6 cm / **0.009** | 1.5/0.012 · 2.9/0.017 | 2.8 / 0.011 |
  | `square` \|e\| / \|head\| | **12.1** / 0.035 | 21.8 / **0.018** | 19.8 cm / **0.018** | 18.6 / **0.008** | 13.0 / 0.010 |

  Conclusões:
  1. **Prova de conceito decisiva do Aluno D ponta a ponta (sem GICP!):** manter o codificador `motion_p0_s2d_prior`
     congelado + 600 iters fez o **strafe saltar de `0.238/−0.215` para `0.298/−0.296 m/s` (`|e| 12.2 / 12.6 cm`
     em 3 s e `30.3 / 31.5 cm` em 10 s)** — **2–2.4× menor que C v5 sem odometria (`57.9 / 76.7 cm`)** e no nível
     dos alunos com GICP realista (`TF h=16 32.5/43.6`, `GRU 36.9/30.2`, `TF h=32 26.6/29.7`)! Com CoM +3 cm a
     direção no strafe ficou em `0.009 / 0.013 rad`! Também cortou `spin` (`0.061 → 0.030`), `stand` (`0.018 →
     0.009`) e `diagonal` 3 s (`26.1 → 14.1 cm`) pela metade.
  2. **Ponto a melhorar no D:** ganhou um viés angular de `+0.02 rad/s` em `forward` e `diagonal` (`|head| 0.055` em
     3 s, `0.115/0.140` em 10 s) e piorou `square` (`21.8 cm`, `pos x +21 cm` nos trechos laterais). Mesmo assim,
     comprova que **congelar o codificador da Etapa 1 é essencial** (descongelar com `aux_w=0.1` destruiu a
     velocidade lateral).
  3. **Vídeo comparativo 100% E2E (`record_compare.py` adaptado para `DepthEnv` + PiP de profundidade 128×96):**
     `docs/media/teacher_vs_student6_tfd_frozen.mp4` (16.4 MiB, 80 s em sala fechada 6.5×6.5 m com obstáculos,
     99.7% pares de profundidade válidos):
     - 3 quadrados: professor `4.8 cm, −0.4°` vs **Student D `39.8 cm, +2.8°`**
     - 3 oitos: professor `4.4 cm, +0.9°` vs **Student D `78.7 cm, +5.2°`**
     - frente/trás ×2: professor `4.2 cm, −0.2°` vs **Student D `90.4 cm, +4.8°`**
     Confirma o contraste arquitetural chave para o paper: o D ponta a ponta (visão de 2 quadros → velocidade)
     corrige bem o escorregamento instantâneo no strafe (`vy = 0.299`), mas sem memória de pose global (submapa)
     qualquer viés residual acumula em 80 s (`90.4 cm` vs `4.9–10.6 cm` dos alunos com GICP realista). Mesmo assim,
     a direção final (`+4.8°`) ficou bem melhor que C v4 sem odometria (`+9.4°`).
* **Nota de infra (`student6_gru_gicp_h32`):** com `8192 envs` e `hist=32`, o forward do `nn.GRU` no rollout tentou
  alocar `2.05 GiB` sobre `1.94 GiB` livres após o Genesis (`13.52 GiB`), dando CUDA OOM às 07:43. Relançado às
  07:54 em tmux `gru_h32` com `--n-envs 4096 --n-mb 32` (~50 min com evals → concluído às 08:55).
* **Eval `student6_gru_gicp_h32` (B `gru` com `--hist 32`, 4096 envs, 400 iters, 2026-12-03 08:54,
  `runs/eval_student6_gru_h32.txt`)**: fim do treino loss `0.146`, gap `0.345`, ep_rew `40.0`, `|head|` `0.023`,
  `fell=0`. Piorou nitidamente frente ao `B gru h=16` e ao `C tf h=32`:
  - 3 s / 10 s: `forward 5.7 / 7.5 cm (0.006/0.011)`, `strafe_l vy 0.231 (26.9 / 81.2 cm)`, `strafe_r vy −0.217
    (30.8 / 94.7 cm)`, `diagonal 29.4 / 89.7 cm`, `spin 0.080 / 0.118`, `square 9.2 cm / 0.011 rad`.
  - **Conclusão arquitetural:** diferente do Transformer (onde dobrar a janela `h=16 → h=32` derrubou `diagonal`
    10 s pela metade `41.8 → 22.8 cm` e os oitos `31.5 → 16.7 cm`), a GRU em janela (78k parâmetros, sem estado
    carregado) degrada com `h=32` (e metade dos envs). O ponto ótimo da GRU é **`h=16`**.
* **Alunos A/B com odometria habilitados + treino local na RX 7600 (2026-12-02 23:41):**
  `train_student.py` liberado para `--odom` / `--odom-preset gicp` em `mlp` (A) e `gru` (B) além de `tf` (C),
  coberto por `test_odom.py`. Lançado localmente na RX 7600 (ROCm 7.2 nativo no Fedora, `4096 envs`, `~2,650 st/s`,
  `~37 s/iter`, ETA ~4 h): `runs/student6_mlp_gicp` (`--arch mlp --odom-preset gicp --n-envs 4096 --iters 400 --n-mb 8`),
  em paralelo ao `student6_tf_gicp` na bb8.
  *(2026-12-03 01:07: pausado no iter 134/400 e transferido para a bb8 via `--resume` para deixar a RX 7600 livre
  para renderizar vídeos comparativos durante a madrugada.)*
* **Fila da madrugada na bb8 (2026-12-03 01:11, tmux `overnight`, `/draft-nvme/alls/run_overnight.sh`, log em
  `runs/overnight.log`, termina em `OVERNIGHTDONE`):**
  * Código atualizado (`train_student.py --resume`, passagem do `proprio_prior` na `aux` loss do `tfd`, e suporte a
    `tfd` no `check_dt.py`; validados em CPU).
  * Aguarda `S6DONE` de `student6_tf_gicp` e executa em sequência:
    1. **D Estágio 1 — inclinações 10° e 20°** (`s2d 4 + prior`, 20 épocas + export ONNX/INT8);
    2. **D Estágio 1 — resolução 160×120** (`s2d 4 + prior`, na melhor inclinação entre 0°/10°/20° por RMSE de `vy`);
    3. **Retoma `student6_mlp_gicp`** (iter 135 → 400, 8192 envs) + evals completos;
    4. **Treina `student6_gru_gicp`** (`--arch gru --n-mb 32 --odom-preset gicp`, 400 iters, 8192 envs) + evals;
    5. **Treina `student6_tf_gicp_h32`** (`--arch tf --hist 32 --n-mb 64 --odom-preset gicp`, 400 iters) + evals;
    6. **Treina `student6_tfd`** (Aluno D Estágio 2 ponta a ponta, melhor codificador, 1024 envs, 400 iters) + evals.
  * Monitoramento automático configurado a cada 30 min até ~09:00 para acompanhar progresso, registrar resultados no
    diário e disparar gravação de vídeos na RX 7600 via subagente.

### Revisão do trabalho da madrugada (2026-12-03)
* `ODOM_PRESETS["gicp"]` conferido no código: segue o modelo proposto pelo `gicp_sim` (LOST ligado a `|ω|` com
  recuperação por retorno de direção, deriva por distância/giro, modo degenerado por episódio, cauda pesada nos saltos),
  sem sync de host. Parece correto.
* **Cuidado ao ranquear arquiteturas pelos vídeos de 80 s:** cada vídeo é **uma única realização** do `preset=gicp`
  (n=1). O "GRU melhor nos 80 s" não aparece nos evals de 1024 envs, onde a GRU h=16 tem picos de direção em 10 s
  (`strafe_l` máx 0.41, `spin` máx 0.53 rad). Os evals são a referência; os vídeos são ilustração.
* Todos os alunos `student6` foram avaliados **no mesmo preset em que treinaram**. Falta um teste fora da
  distribuição (por exemplo `lost_w_thresh=0.4`, `jump_pos=0.25`, `degen_p=1` com deriva 2×), como o teste 3 fez
  para o `student5`.
* **D congelado:** resolveu o strafe, mas o viés de `+0.02 rad/s` em `forward` (`|head| 0.055` vs `0.006` do C sem
  odom) indica que a política confia no `wz` do token de profundidade (RMSE 0.037 rad/s) acima do giroscópio. Ideias:
  dropout do token / só translação do token, e mais dados (1024 envs × 600 iters ainda é ~5× menos que A/B/C).
* Próximo passo natural: **D + odometria GICP** (o robô real terá os dois). Hoje o `assert` em `train_student.py`
  impede `--odom` com `tfd`.

## `pointcloud_odometry` v2 — correções no robô e re-benchmark no `gicp_sim.py` (2026-12-03 ~12:00)
* **Alterações aplicadas em `pointcloud_odometry/`** (`icp_odometry_component.{hpp,cpp}`, `recovery_utils.hpp`,
  `params.yaml`, `test_recovery_utils.cpp`):
  1. **`max_corr_dist` corrigido (não é mais no-op):** trocado `small_gicp::align(GaussianVoxelMap, ...)` por
     `small_gicp::Registration<GICPFactor, ParallelReductionOMP>` direto com `rejector.max_dist_sq` (0.30 m normal /
     0.50 m em `LOST`) e tolerâncias de LM relaxadas (`translation_eps: 0.005`, `rotation_eps_deg: 0.5`).
  2. **Twist linear corrigido (`computeBodyTwist`):** rotacionado para `base_link` (`R^T * Δp / dt_good`) usando
     `dt_good = current_stamp - last_good_stamp_` (elimina picos de velocidade após frames rejeitados).
  3. **Chute inicial com IMU (`use_imu_guess: true`, `/imu/data`):** `angular_velocity` rotacionado de `imu_link`
     para `base_link` via TF, integrado por trapézio (`integrateImuYawDelta`) e fundido com a translação das rodas
     (`composeWheelImuDelta`) no modo normal e no dead-reckoning; `keyframe_delta_rot_deg` reduzido de `8° → 5°`.
  4. **Restrição planar SE(2) (`planar_constraint: true`, `projectToSE2`):** projeta `z = 0, roll = 0, pitch = 0`.
  5. **Segurança/desempenho:** TF inicializado antes das assinaturas, falha de TF extrínseca descarta o quadro com
     `WARN`, bbox só no 1º frame, e `horizontalDegeneracyScale(H)` infla covariância até 100× quando
     `λ_min(H_xy) / inliers < 2.0`. `test_recovery_utils.cpp` compilado com `-Wall -Wextra -Werror` e 100% aprovado.
* **Benchmark antes × depois (`sim/genesis/rl/gicp_sim.py --v2`, `--backend cpu --n-envs 4`)**:
  `runs/gicp_sim/` (`v1 @ 0.15 m`) vs `runs/gicp_sim_v2_v15/` (70/70) vs `runs/gicp_sim_v2_v08/` (42/42 em
  `room_clutter`, `room`, `wall`). Resumo pareado em **`room_clutter + room`**:

  | grupo | versão | erro/quadro T (mm) | erro/quadro R (mrad) | erro final (cm / mrad) | rej % | `LOST`/min | tempo `LOST` % | twV (cm/s) | twW (mrad/s) | **ms (med / p95)** |
  |---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
  | `trans` (0.3–0.5) | `v1 @ 0.15` | 12.2 | 0.4 | 7.7 / 0 | 1.9 | 0.08 | 0.0 | 24.5 | 25 | 2.9 / 4.5 |
  | `trans` | `v2 @ 0.15` | 7.0 | 0.4 | 5.2 / 0 | 0.6 | 0.08 | 0.0 | 14.6 | 25 | **1.7 / 2.0** |
  | `trans` | **`v2 @ 0.08`** | **3.4** | 0.6 | **1.8 / 1** | **0.1** | **0.00** | **0.0** | **7.8** | **24** | **2.0 / 2.3** |
  | `seq80` (16.9 m) | `v1 @ 0.15` | 7.3 | 1.3 | 3.4 / 1 | 0.3 | 0.00 | 0.0 | 17.4 | 30 | 2.7 / 3.4 |
  | `seq80` | `v2 @ 0.15` | 5.6 | 1.0 | **1.5 / 2** | **0.0** | **0.00** | **0.0** | 11.5 | 27 | **1.8 / 2.1** |
  | `seq80` | **`v2 @ 0.08`** | **2.6** | **0.8** | 4.0 / 3 | **0.0** | **0.00** | **0.0** | **5.8** | **23** | 2.6 / 7.8 |
  | `rot1` (1 rad/s) | `v1 @ 0.15` | 22.6 | 2.6 | 29.4 / 67 | 70.5 | 9.96 | **60.1** | 117.0 | 4969 | 3.2 / 6.5 |
  | `rot1` | `v2 @ 0.15` | 20.3 | 3.8 | 137.2 / **17** | 17.2 | 3.57 | 9.4 | 49.2 | 128 | **1.9 / 3.2** |
  | `rot1` | **`v2 @ 0.08`** | **9.3** | 2.9 | **21.3** / 134 | **8.1** | **1.69** | **3.6** | **19.2** | **96** | **2.1 / 2.9** |
  | `rot2` (2–3 rad/s) | `v1 @ 0.15` | 19.6 | 3.4 | 36.6 / 1104 | 74.7 | 19.55 | **54.7** | 129.2 | 7655 | 3.3 / 6.7 |
  | `rot2` | `v2 @ 0.15` | 18.3 | 4.5 | 83.6 / 293 | 31.5 | 9.52 | 14.2 | 53.6 | 293 | **2.2 / 3.8** |
  | `rot2` | **`v2 @ 0.08`** | **14.7** | 4.2 | **13.7 / 23** | **11.1** | **1.50** | **5.9** | **30.8** | **122** | **2.4 / 3.5** |

  *(No resumo completo de 5 cenas, `v2 @ 0.15` também derrubou `seq80` de `7.9 → 3.4 cm`, `rot1` tempo `LOST` de `57.8% → 6.4%`, `rot2` de `55.0% → 11.0%` e erro de twist angular em giro de `5445–7444 → 203–340 mrad/s`.)*
* **Conclusões para o benchmark na Orange Pi (amanhã):**
  1. **Surpresa positiva de CPU:** **`v2 @ 0.08 m` foi ~25–30% MAIS RÁPIDO que o `v1 @ 0.15 m`** (`1.8–2.6 ms` vs `2.7–3.3 ms` no PC, apenas +0.2–0.4 ms sobre `v2 @ 0.15 m`), porque o lookup no `GaussianVoxelMap` é O(1) e voxels mais nítidos + chute da IMU + `eps` relaxado fazem o LM convergir em bem menos iterações.
  2. **Por que `0.08 m` (ou `0.10 m`) supera `0.15 m` em giros:** em `v2 @ 0.15 m` o robô quase não perde mais tracking, mas o voxel de 15 cm ainda escorrega paralelo a paredes lisas durante giros contínuos de 20 s (`rot1` 137 cm); em `0.08 m` esse arrasto cai **~6×** (`137 → 21 cm` em `rot1`, `84 → 14 cm / 23 mrad` em `rot2`, tempo `LOST` `60% → 3.6%`).
  3. **Testar na Orange Pi:** `voxel_resolution` em `{0.15, 0.10, 0.08}` a 30 Hz (a 30 Hz o passo a 0.8 m/s é 2.6 cm vs 4.0 cm a 20 Hz, eliminando a leve perda do `0.08 m` em `fast 0.8 m/s`). Conferir `/imu/data` + TF `base_link -> imu_link` e medir `icp_ms` / `throughput_hz` em `/icp/telemetry`.
* **Novo preset `ODOM_PRESETS["gicp_v2"]` (2026-12-03 12:11, `train_student.py` + `test_odom.py`):**
  calibrado sobre o `v2 @ 0.08 m` com margem conservadora (~1.5–4× pior que o simulado para compensar mundo real):
  - `20 Hz`, `delay=4` (80 ms), ruído parado `1.5 mm / 1.5 mrad`, movimento `+8 mm/(m/s)`, twist `0.08 m/s` (info) /
    `+0.35` (degen), deriva `0.010 m/√m` / `0.003 rad/√m + 0.010 rad/√rad`, `degen_p=0.30`, rejeições `2%`,
    `lost_p=0.008 /s`, `LOST` em rotação acima de `0.7 rad/s` (`lost_w_rate=0.05`, `min=0.7 s`, `max=2.5 s`,
    saltos `6 cm / 30 mrad` com cauda 15% × 3×).
  - Verificado em `test_odom.py`: `spin 1/2 rad/s` = **15.5% / 26.0% `LOST`** (vs 3.6/5.9% medidos no sim e 75% no `v1`),
    `seq80` trans = **5.9 cm** (info) / **26.0 cm** (degen).
  - **Bancada enfileirada na bb8** (tmux `eval_v2`, `/draft-nvme/alls/run_eval_gicp_v2.sh`, saída
    `runs/eval_gicp_v2.txt` terminando em `GICPV2EVALDONE`): aguarda `ROBUST6DONE` do outro agente e avalia os 5
    modelos já treinados (`student5_tf_gicp`, `student6_{mlp,gru,tf}_gicp`, `student6_tf_gicp_h32`) sob
    `--odom preset=gicp_v2` (3 s e 10 s, `dt=2 ms`).

### Robustez fora da distribuição dos alunos `student6` (2026-12-03 10:19–12:17, `runs/eval_robust6.txt`)
`check_dt.py --seconds 10 --odom preset=gicp` + overrides piores que o treino, 1024 envs, dt 2 ms, `fell=0` nos 21
blocos. Formato `|e| cm / |head| rad` (10 s). Referência sem odometria (`student5_tf`, teste 3): strafe 57.9 / 76.7 cm,
diagonal 31.3 cm, quadrado 18.6 cm, `forward |head|` 0.007, `strafe_l |head|` 0.019, `spin` 0.085.

| aluno | condição | forward | strafe_l | strafe_r | diagonal | spin \|head\| | fwd_turn_r | stand | square |
|---|---|---|---|---|---|---:|---|---|---|
| C tf h=16 | nominal | 3 / 0.010 | 32 / 0.020 | 44 / 0.020 | 42 / 0.016 | 0.090 | 11 / 0.130 | 3 / 0.010 | 8 / 0.009 |
| | perdas no giro 2× (`lost_w_thresh 0.4`, `rate 0.7`) | = | = | = | = | 0.088 | 12 / **0.224** | = | = |
| | saltos 2× (`jump 0.25 m / 0.12 rad`, cauda 30%) | 3 / 0.012 | 33 / 0.021 | 44 / 0.021 | 42 / 0.017 | 0.092 | 11 / 0.137 | 3 / 0.011 | 8 / 0.010 |
| | sempre degenerado (`degen_p 1`) | 4 / 0.013 | 34 / 0.025 | 42 / 0.019 | 43 / 0.021 | 0.092 | 11 / 0.131 | 3 / 0.010 | 8 / 0.011 |
| | deriva 2× | 4 / 0.016 | 34 / 0.027 | 44 / 0.023 | 44 / 0.031 | 0.091 | 11 / 0.148 | 3 / 0.012 | 8 / 0.012 |
| | lenta (10 Hz, 160 ms, 15% rejeições) | 3 / 0.009 | 36 / 0.020 | 45 / 0.020 | 45 / 0.017 | 0.086 | 11 / 0.142 | 3 / 0.010 | 7 / 0.009 |
| | **tudo junto** | 6 / **0.025** | 40 / **0.041** | 45 / 0.025 | 50 / **0.046** | 0.089 | 13 / **0.248** | 3 / 0.016 | 8 / 0.015 |
| C tf h=32 | nominal | 4 / 0.012 | 27 / 0.033 | 30 / 0.028 | 23 / 0.032 | 0.096 | 8 / 0.134 | 3 / 0.011 | 13 / 0.010 |
| | perdas no giro 2× | = | = | = | = | 0.103 | 7 / 0.135 | = | = |
| | saltos 2× | 5 / 0.014 | 27 / 0.034 | 30 / 0.027 | 23 / 0.034 | 0.096 | 8 / 0.133 | 3 / 0.011 | 13 / 0.011 |
| | sempre degenerado | 5 / 0.017 | 28 / 0.037 | 29 / 0.032 | 26 / 0.045 | 0.096 | 8 / 0.136 | 3 / 0.011 | 13 / 0.013 |
| | deriva 2× | 6 / 0.022 | 28 / 0.035 | 30 / 0.028 | 26 / 0.041 | 0.097 | 8 / 0.132 | 3 / 0.013 | 13 / 0.014 |
| | lenta | 4 / 0.012 | 28 / 0.035 | 31 / 0.028 | 23 / 0.032 | 0.095 | 8 / 0.128 | 3 / 0.011 | 13 / 0.010 |
| | **tudo junto** | 7 / **0.033** | 31 / 0.045 | 31 / 0.029 | 32 / **0.063** | 0.102 | 7 / 0.133 | 3 / 0.014 | 13 / 0.018 |
| B gru h=16 | nominal | 5 / 0.012 | 37 / 0.039 | 30 / 0.013 | 43 / 0.038 | 0.107 | 7 / 0.091 | 3 / 0.009 | 7 / 0.006 |
| | perdas no giro 2× | = | = | = | = | 0.116 | 8 / 0.093 | = | = |
| | saltos 2× | 5 / 0.013 | 37 / 0.039 | 31 / 0.014 | 43 / 0.039 | 0.105 | 8 / 0.093 | 3 / 0.010 | 7 / 0.007 |
| | sempre degenerado | 5 / 0.015 | 37 / 0.044 | 31 / 0.014 | 42 / 0.040 | 0.109 | 7 / 0.091 | 3 / 0.009 | 7 / 0.006 |
| | deriva 2× | 6 / 0.022 | 39 / 0.053 | 32 / 0.019 | 43 / 0.047 | 0.116 | 8 / 0.092 | 3 / 0.010 | 8 / 0.008 |
| | lenta | 5 / 0.012 | 38 / 0.039 | 31 / 0.012 | 44 / 0.037 | 0.110 | 7 / 0.091 | 3 / 0.008 | 7 / 0.006 |
| | **tudo junto** | 8 / **0.030** | 42 / **0.081** | 35 / 0.021 | 45 / 0.063 | 0.119 | 8 / 0.094 | 3 / 0.012 | 8 / 0.009 |

Conclusões:
1. **Nenhum aluno desaba:** `fell=0` em tudo, e mesmo com todas as degradações juntas a posição piora só 3–9 cm em
   10 s. Strafe e quadrado continuam bem melhores que sem odometria em todas as condições.
2. **Insensíveis a odometria lenta/atrasada e a saltos maiores.** Perdas no giro 2× só afetam o C h=16 na curva à
   direita (`0.130 → 0.224 rad`); h=32 e GRU não mudam.
3. **O ponto fraco é a deriva da pose:** com deriva 2× (e no "tudo junto") a direção em linha reta piora 2–3×
   (`forward 0.022–0.033` vs `0.007` sem odometria) — os alunos seguem a direção derivada do GICP em vez do BNO086.
   Mesmo padrão do teste 3 com o `student5`.
4. **Diagonal de 10 s é pior que sem odometria já no nominal para C h=16 e GRU** (42–43 vs 31 cm, viés residual de
   `vx`). Só o C h=32 fica abaixo (23 cm nominal, 32 cm no "tudo junto", empatando com sem odometria).
5. **C h=32 é o mais robusto em posição; GRU segura melhor a curva à direita e o quadrado.** Com o `pointcloud_odometry`
   v2 (LOST em giro 58% → 3.6%, deriva ~0.4 cm/m), estas condições são bem mais pessimistas que o robô atual.

### Bancada dos alunos atuais sob `preset=gicp_v2` (2026-12-03 13:03, `runs/eval_gicp_v2.txt`)
Todos os 5 alunos já treinados com odometria avaliados sob o novo `--odom preset=gicp_v2` (`dt=2 ms`, 1024 envs, 3 s e
10 s, `fell=0` em todos os 10 blocos). Comparação direta **10 s (`|e| cm / |head| rad`)** frente ao `preset=gicp` v1:

| aluno (treino) | `forward` | `strafe_l` | `strafe_r` | `diagonal` | `spin \|head\|` (v1 → **v2**) | `fwd_turn_l` (v1 → **v2**) | `fwd_turn_r` (v1 → **v2**) | `stand` | `square` |
|---|---|---|---|---|---:|---:|---:|---|---|
| `student5_tf_gicp` (otimista) | 7.8 / 0.022 | **26.3** / 0.034 | **26.9** / 0.033 | 24.8 / 0.031 | 0.088 → **0.049** | 0.092 → **0.057** | 0.272 → **0.068** | 4.1 / 0.011 | 9.5 / 0.021 |
| `student6_mlp_gicp` (v1, h=16) | **2.5 / 0.005** | 36.1 / **0.014** | 52.2 / **0.013** | 34.3 / **0.010** | 0.081 → 0.071 | 0.092 → 0.085 | 0.083 → **0.062** | 4.4 / **0.007** | 12.0 / **0.005** |
| `student6_gru_gicp` (v1, h=16) | 4.6 / 0.008 | 36.3 / 0.034 | 29.4 / **0.012** | 42.9 / 0.036 | 0.107 → 0.077 | 0.081 → **0.057** | 0.091 → 0.088 | 3.1 / **0.007** | 7.3 / **0.005** |
| `student6_tf_gicp` (v1, h=16) | **2.4 / 0.008** | 30.2 / 0.017 | 43.6 / 0.020 | 39.8 / 0.013 | 0.090 → 0.083 | 0.098 → 0.089 | 0.130 → 0.113 | **2.6** / 0.008 | **7.1** / 0.008 |
| `student6_tf_gicp_h32` (v1, h=32) | 4.0 / 0.008 | **25.8** / 0.032 | 29.7 / 0.026 | **20.6** / 0.023 | 0.096 → **0.052** | 0.100 → **0.058** | 0.134 → 0.128 | 2.8 / 0.011 | 13.1 / 0.008 |

Resumo em **3 s (`|e| cm / |head| rad`)** sob `preset=gicp_v2`:
- `student5_tf_gicp`: `fwd 4.5/0.010`, `strafe 12.2/11.9 cm`, `diag 11.9 cm`, `spin 0.019`, `square 9.6 cm / 0.021` (max `0.339`).
- `student6_mlp_gicp`: `fwd 3.0/0.003`, `strafe 14.5/18.0 cm`, `diag 13.2 cm`, `spin 0.020`, `square 12.0 cm / 0.005`.
- `student6_gru_gicp`: `fwd 4.3/0.005`, `strafe 14.3/13.6 cm`, `diag 18.6 cm`, `spin 0.018`, `square 7.3 cm / 0.005`.
- `student6_tf_gicp`: `fwd 3.4/0.005`, `strafe 11.4/15.6 cm`, `diag 17.1 cm`, `spin 0.025`, `square 7.1 cm / 0.008`.
- `student6_tf_gicp_h32`: `fwd 3.3/0.004`, `strafe 11.9/13.5 cm`, `diag 13.4 cm`, `spin 0.022`, `square 13.1 cm / 0.008`.

Conclusões:
1. **Ganho imediato em giros sem retreinar nenhum peso:** apenas trocar a odometria de `v1` para `v2` (`LOST` em giro
   `75% → 15.5%`) cortou o erro de direção em **42–46%** no `student6_tf_gicp_h32` (`spin 0.096 → 0.052`, `fwd_turn_l
   0.100 → 0.058`, furando o piso do BNO086 `0.085 rad`) e em **28–30%** na `GRU h=16` (`spin 0.107 → 0.077`,
   `fwd_turn_l 0.081 → 0.057`).
2. **Confirmação da "desconfiança aprendida" em translação:** nos 4 alunos `student6`, a posição em 10 s (`strafe`,
   `diagonal`, `square`) quase não mexeu (`0–2 cm`), porque o treino sob `gicp` v1 (55% degenerado) ensinou as políticas
   a amortecer fortemente a correção da pose/twist do GICP.
3. **Contraste revelador com o `student5`:** como confia mais na odometria, o `student5` colheu ganhos fortes na v2
   (`strafe 34 → 26–27 cm`, `diagonal 31 → 24.8 cm`, `spin 0.088 → 0.049`, `fwd_turn_r 0.272 → 0.068` — **4× melhor**),
   mas continua com picos de direção em linha reta (`forward 0.022` max `0.347`, `square 0.021` max `0.374`) por nunca
   ter visto o modo degenerado (30%) nem saltos de relocalização.
4. **Próxima escada de controle (`student7`, em execução na `bb8` desde 13:03, mesma arquitetura `tf h=32`, 8192 envs,
   400 iters, professor v4 it400):**
   - `ODOM_PRESETS["ideal"]` adicionado em `train_student.py` + `test_odom.py` (50 Hz, 0 delay, 0 ruído, 0 deriva, 0
     perdas; commit `e4be2e0`).
   - **Tmux `train_s7`** (`/draft-nvme/alls/run_student7_v2.sh`, iniciado às 13:03 a `15.7k st/s`): treina
     **`student7_tf_gicp_v2`** (`--odom-preset gicp_v2`) e avalia em `gicp_v2` (3 s / 10 s / `degen=0` / `degen=1`),
     `gicp` v1 (OOD) e nos 6 cenários de stress do `robust6` (`runs/eval_student7_tf_gicp_v2.txt`, `STUDENT7DONE`).
   - **Tmux `train_s7_ideal`** (`/draft-nvme/alls/run_student7_ideal.sh`, enfileirado após `STUDENT7DONE`): treina
     **`student7_tf_odom_ideal`** (`--odom-preset ideal`) como teto absoluto de desempenho e avalia em `ideal`,
     `gicp_v2`, `gicp` v1 e stress (`runs/eval_student7_tf_odom_ideal.txt`, `STUDENT7IDEALDONE`).

### Escada de controle `student7`: `gicp` v1 × `gicp_v2` × `ideal` (2026-12-03 15:35 / 17:54)
Arquitetura idêntica nos três pontos (`C tf h=32`, 289.796 params, 8192 envs, 400 iters, `teacher4_bb8/model_00400.pt`,
`dt=2 ms`, 1024 envs, `fell=0` em todos os blocos). Saídas locais: `runs/eval_student7_tf_gicp_v2.txt` (`STUDENT7DONE`
às 15:35) e `runs/eval_student7_tf_odom_ideal.txt` (`STUDENT7IDEALDONE` às 17:54); checkpoints copiados para
`runs/student7_tf_{gicp_v2,odom_ideal}/last.pt`.

Fim do treino (iter 390–399):
- `student6_tf_gicp_h32` (`v1`): loss `0.100`, gap `0.299`, ep_rew `42.0`, `|head|` `0.0190`.
- `student7_tf_gicp_v2` (`v2`): loss **`0.074`**, gap **`0.256`**, ep_rew `42.5`, `|head|` **`0.0143`**.
- `student7_tf_odom_ideal` (`ideal`): loss **`0.0103`**, gap **`0.081`**, ep_rew **`43.5`**, `|head|` **`0.004–0.007`**.

#### 1. Teto de desempenho in-distribution (10 s, `|e| cm / |head| rad`)

| cenário (10 s) | `s6_h32` em `gicp_v2` (treino v1) | **`s7_v2` em `gicp_v2`** (`degen=0`) | **`s7_ideal` em `ideal` (TETO)** | `s7_ideal` em `gicp_v2` (OOD!) |
|---|---:|---:|---:|---:|
| `forward` | 4.0 / **0.008** | **3.6** / 0.010 (`3.0 / 0.006`) | **1.6 / 0.005** | 17.8 / 0.050 |
| `strafe_l` (`vy`) | 25.8 / 0.032 (`0.291`) | **20.9 / 0.015** (`0.302` · `19.9 / 0.013`) | **11.4 / 0.016** (`0.301`) | 62.3 / 0.052 (`0.253`) |
| `strafe_r` (`vy`) | 29.7 / 0.026 (`-0.296`) | **22.6 / 0.015** (`-0.294` · `21.0 / 0.011`) | **18.4 / 0.012** (`-0.287`) | 80.6 / 0.049 (`-0.215`) |
| `diagonal` | 20.6 / 0.023 | **14.0 / 0.018** (`12.2 / 0.018`) | **10.9 / 0.014** | 52.0 / 0.055 |
| `spin` \|head\| | 0.052 | **0.049** (`0.042`) | **0.003** (`\|e\| 0.9 cm`) | 0.156 (max 2.08) |
| `fwd_turn_l` \|head\| | **0.058** | 0.062 (`0.047`) | **0.006** (`\|e\| 7.1 cm`) | 0.115 (max 1.23) |
| `fwd_turn_r` \|head\| | **0.128** | 0.268 (`0.250`, `wz −0.977`) | **0.004** (`\|e\| 5.7 cm`) | 0.348 (max 2.25) |
| `stand` | **2.8** / 0.011 | 4.2 / **0.009** | **1.7 / 0.006** | 16.5 / 0.031 |
| `square` | **13.1 / 0.008** | 14.0 / 0.009 (`13.6 / 0.007`) | **7.8 / 0.002** | 18.4 / 0.040 |

Em **3 s** (`|e| cm / |head| rad`):
- `s7_v2` em `gicp_v2`: `fwd 3.0/0.005`, `strafe 10.4/0.010` e `11.2/0.006`, `diag 9.4/0.008`, `spin 0.019`, `fwd_turn_l/r 0.026/0.062`, `stand 1.7/0.006`, `square 14.0/0.010`.
- `s7_ideal` em `ideal`: `fwd 2.6/0.005`, `strafe 7.9/0.015` e `9.4/0.010`, `diag 8.7/0.014`, `spin 0.003`, `fwd_turn_l/r 0.005/0.004`, `stand 0.9/0.006`, `square 7.8/0.002`.

#### 2. Robustez OOD (`preset=gicp` v1 e `robust6` stress em 10 s, `|e| cm / |head| rad`)

| aluno | condição (10 s) | `forward` | `strafe_l` | `strafe_r` | `diagonal` | `spin \|head\|` | `fwd_turn_l` | `fwd_turn_r` | `square` |
|---|---|---|---|---|---|---:|---:|---:|---|
| `s6_h32` (v1) | `gicp` v1 nominal | 4 / 0.012 | 27 / 0.033 | 30 / 0.028 | 23 / 0.032 | **0.096** | **0.100** | **0.134** | **13 / 0.010** |
| | `robust6 all_bad` | 7 / 0.033 | 31 / 0.045 | 31 / 0.029 | 32 / 0.063 | **0.102** | **~0.10** | **0.133** | **13 / 0.018** |
| `s7_v2` (v2) | `gicp` v1 nominal | 4.2 / 0.015 | **22.4 / 0.016** | **24.3 / 0.018** | **15.4 / 0.018** | 0.107 | 0.283 | 0.353 | 14.4 / 0.012 |
| | `lost_rot_2x` | 4.2 / 0.015 | **22.4 / 0.017** | **24.3 / 0.018** | **15.4 / 0.018** | 0.131 | **0.429** | **0.386** | 14.4 / 0.012 |
| | `jumps_2x` | 4.4 / 0.016 | **22.8 / 0.017** | **24.6 / 0.019** | **15.9 / 0.019** | 0.113 | 0.280 | 0.308 | 14.5 / 0.013 |
| | `degen_always` | 4.9 / 0.020 | **23.7 / 0.016** | **26.0 / 0.022** | **17.4 / 0.016** | 0.113 | 0.287 | 0.351 | 14.8 / 0.015 |
| | `drift_2x` | 5.8 / 0.024 | **23.5 / 0.020** | **26.9 / 0.022** | **17.5 / 0.022** | 0.118 | 0.286 | 0.334 | 14.3 / 0.018 |
| | `slow_10hz_160ms_rej15` | 4.3 / 0.016 | **22.3 / 0.016** | **25.7 / 0.016** | **15.5 / 0.020** | 0.108 | 0.285 | 0.360 | 14.5 / 0.012 |
| | `robust6 all_bad` | 7.1 / 0.037 | **25.6 / 0.018** | **30.7 / 0.025** | **20.4 / 0.025** | 0.140 | **0.402** | **0.358** | 15.0 / 0.023 |
| `s7_ideal` | `gicp` v1 nominal | 30.9 / 0.089 | 81.7 / 0.084 | 96.7 / 0.075 | 68.4 / 0.090 | 0.712 | 0.497 | 0.794 | 24.8 / 0.067 |
| | `robust6 all_bad` | 161.9 / 0.485 | 150.9 / 0.423 | 137.9 / 0.377 | 130.5 / 0.433 | **1.875** | **1.384** | **0.997** | 52.5 / 0.367 |

Conclusões:
1. **O teto (`s7_ideal`) fecha o gargalo de arquitetura:** com odometria perfeita, `tf h=32` encosta no professor v4
   (`loss 0.0103`, `gap 0.081`, `spin 0.003`, `fwd_turn 0.004–0.006`, `square 7.8 cm / 0.002 rad`, `strafe 11.4–18.4 cm`,
   `diagonal 10.9 cm`). Ou seja, praticamente toda a distância restante entre `s6/s7` e o professor vem das imperfeições
   da odometria (ruído, atraso, deriva, degenerescência e `LOST`), não da rede.
2. **Treinar na odometria perfeita é frágil demais para implantar:** sob `gicp_v2` (a odometria já melhorada!) o
   `s7_ideal` desaba (`strafe 62–81 cm`, `diagonal 52 cm`, `fwd_turn_r 0.348` max `2.25 rad`); sob `all_bad` perde
   completamente o controle (`1.3–1.6 m`, `spin 1.88 rad`). Confirma a necessidade de treinar com o modelo realista do
   `small_gicp`.
3. **Treinar na `gicp_v2` (`s7_v2`) desbloqueou a translação — inclusive em OOD:**
   - Em `gicp_v2` (10 s): cortou `strafe_l` `25.8 → 20.9 cm` (direção `0.032 → 0.015`, **2.1× melhor**), `strafe_r`
     `29.7 → 22.6 cm` (`0.026 → 0.015`) e `diagonal` `20.6 → 14.0 cm` (**−32%**, encostando no teto `ideal` de `10.9 cm`
     e `12.2 cm` em `degen=0`).
   - Mesmo no pior stress OOD (`robust6 all_bad`), `s7_v2` ainda vence `s6_h32` em toda a translação (`strafe_l 25.6 vs
     31 cm`, `diagonal 20.4 vs 32 cm`, direção `0.018–0.025 vs 0.045–0.063`) porque os 30% de modo degenerado da `v2`
     foram suficientes para blindar a translação.
4. **O único calcanhar de Aquiles do `s7_v2` são curvas/giros longos com `LOST`:** como a `v2` só tem ~15% de `LOST`
   girando (máx 2.5 s), o `s7_v2` parou de cair graciosamente para o BNO086 quando a câmera perde tracking em curva —
   acumulando um viés em `fwd_turn_r` já na `v2` (`0.268 rad`, `wz −0.977`) e abrindo para `0.28–0.43 rad` em `gicp` v1
   / `lost_rot_2x` (contra `0.10–0.13 rad` rock-solid do `s6_h32`).
5. **Próximo passo óbvio se quisermos um "melhor dos dois mundos" (`student8`):** manter a precisão translacional da
   `gicp_v2` com **mistura por episódio de `LOST` em rotação** (ex.: metade dos episódios `gicp_v2` limpo, metade com
   `LOST` severo de giro do `v1`) — retendo os `14–22 cm` de translação do `s7_v2` com o fallback de giro do `s6_h32`.
6. **Vídeo comparativo `docs/media/teacher_vs_student7_tf_gicp_v2.mp4`** (10.2 min na RX 7600, 80 s, `CoM +3 cm`,
   atrito `0.7`, sob `preset=gicp_v2`, 14 MB, 1280×720@25 fps, 1 realização n=1):
   - 3 quadrados (`24.0 s`): professor `10.2 cm, +0.1°` vs **`s7_v2` `24.1 cm, −1.1°`**
   - 3 oitos (`62.7 s`): professor `3.8 cm, +0.3°` vs **`s7_v2` `19.0 cm, −9.2°`**
   - frente/trás ×2 (`78.7 s`): professor `4.9 cm, −0.0°` vs **`s7_v2` `38.2 cm, −9.3°`**
   Confirma visualmente o diagnóstico do eval de 1024 envs: nos quadrados (sem giro) a direção fica cravada (`−1.1°`),
   mas nos oitos (curvas sustentadas à direita/esquerda) acumula o viés de `fwd_turn_r` (`−1.1° → −9.2°`), que depois
   permanece estável no frente/trás (`−9.2° → −9.3°`) mas desloca a posição final para `38.2 cm` (vs `10.6 cm / −4.4°`
   do `s6_h32` na realização `v1`).

### Baseline clássico PID + `small_gicp` × políticas RL (2026-12-03 17:54–~23:00, `runs/pid/summary.txt`)
`sim/genesis/rl/pid_baseline.py` (commit `d0308bb`) sob `preset=gicp_v2`, 10 s por cenário (9 cenários), `dt=2 ms`,
`1024 envs`, 256 conjuntos de ganhos PID `(kp_h, ki_h, kd_h, kp_p, ki_p)` (set 0 = IK puro) × 9 condições fixas de
`floor ∈ {0.4, 0.8, 1.2} × CoM_x ∈ {-3, 0, +3} cm` + 5 políticas avaliadas exatamente nas mesmas 9 condições (54 blocos,
`PIDDONE`). Custo `J = média nos 9 cenários de |e|[cm] + 100|head|[rad] + 10 wobble[rad/s]` (menor é melhor):

| controlador | `0.4/-3` | `0.4/+0` | `0.4/+3` | `0.8/-3` | `0.8/+0` | `0.8/+3` | `1.2/-3` | `1.2/+0` | `1.2/+3` | **média** | **pior caso** |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `IK only` (robô atual, set 0) | 100.8 | 81.0 | 88.5 | 101.2 | 86.1 | 91.1 | 95.0 | 81.7 | 91.6 | **90.8** | 101.2 |
| `policy s7ideal` (OOD em `v2`) | 51.5 | 49.9 | 51.4 | 47.9 | 45.6 | 47.9 | 45.6 | 42.6 | 45.2 | **47.5** | 51.5 |
| `PID tuned on nominal` (`0.8/+0`, set 118) | 28.0 | 25.5 | 26.1 | 29.2 | 23.5 | 27.9 | 26.9 | 21.9 | 26.6 | **26.2** | 29.2 |
| `PID robust` (melhor ganho fixo, set 110) | 26.5 | 23.5 | 26.2 | 26.8 | 23.7 | 26.7 | 23.7 | 21.2 | 25.1 | **24.8** | 26.8 |
| `PID retuned` (oráculo por condição) | 26.5 | 23.5 | 23.0 | 26.5 | 23.5 | 25.2 | 23.7 | 21.2 | 22.9 | **24.0** | 26.5 |
| `policy gru` (`student6_gru_gicp`, 78k) | 25.9 | 21.5 | 23.8 | 23.5 | 17.8 | 19.4 | 21.8 | 16.0 | 16.1 | **20.6** | 25.9 |
| **`policy tfh32`** (`student6_tf_gicp_h32`, v1) | 22.2 | 18.4 | 20.9 | 19.1 | **15.0** | **17.5** | 16.4 | **12.8** | **14.5** | **17.4** | 22.2 |
| **`policy s7v2`** (`student7_tf_gicp_v2`, v2) | **20.0** | **18.0** | **20.8** | **17.4** | 15.2 | 18.2 | **16.1** | 14.8 | 16.4 | **17.4** | **20.8** |
| **`policy teacher4`** (oráculo RL) | **10.2** | **7.6** | **9.4** | **8.5** | **7.1** | **7.8** | **8.9** | **7.2** | **7.3** | **8.2** | **10.2** |

Melhor ganho fixo do PID (set 110): `kp_h=1.75, ki_h=1.48, kd_h=0.02, kp_p=3.48, ki_p=0.18`.

Conclusões:
1. **Todas as políticas RL treinadas com ruído realista superam até o PID oráculo reajustado por condição em todas as 9
   condições:** `PID robust` fica em `24.8` (oráculo `24.0`), contra **`20.6`** da `GRU` (78k params), **`17.4`** de
   `tfh32` e `s7v2` (**−30%** sobre o PID robusto, **−28%** sobre o PID oráculo) e **`8.2`** do `teacher4` (~3× melhor).
2. **Onde o PID bate no teto físico:** o PID clássico + `gicp_v2` zera `forward` (`1–2 cm`), `spin`/`fwd_turn` (`1–2 cm
   / 0.03–0.04 rad`), `stand` (`0 cm`) e `square` (`1–3 cm`), mas **fica preso em `62–84 cm` de erro no `strafe` de
   10 s e `36–68 cm` na `diagonal`** (atuação apenas via IK simétrica com teto `V_MAX=0.2 m/s`, sem redistribuição
   assimétrica por roda para vencer o escorregamento lateral dos roletes Mecanum).
3. **`s7v2` vs `tfh32` empatam na média (`17.4`), com perfis complementares:** `s7v2` tem o **melhor pior caso (`20.8`
   vs `22.2`)** e vence em todas as condições de piso escorregadio (`floor 0.4`) e `CoM −3 cm`; `tfh32` leva leve
   vantagem em pisos de maior aderência (`0.8 +0/+3` e `1.2 +0/+3`), onde o viés de `fwd_turn_r` do `s7v2` pesa mais.
4. **`s7ideal` (`47.5`) perde de quase 2× para o próprio PID clássico (`24.8`) sob `gicp_v2`**, fechando a prova de que
   o modelo realista de falhas do `small_gicp` no treino é o que transforma RL de frágil em superior ao controle
   clássico.

### Ressalva no baseline PID v1 (2026-12-03 ~23:55)
* **A vitória das políticas sobre o PID v1 não vale como resultado ainda.** O PID v1 tinha a correção limitada a
  `V_MAX = 0.2 m/s`. Com IK puro o robô simulado escorrega ~50% no strafe (IK puro: `vy ≈ 0.14` de `0.3 m/s`, `v_rms
  0.16`), então o PID só conseguia pedir 0.5 m/s e chegava a ~0.24 m/s (`v_rms 0.07` contra `0.03` das políticas). Os
  62–84 cm de erro no strafe e 36–68 cm na diagonal vêm desse limite. As políticas têm ~10 rad/s de residual por roda,
  o equivalente a ~0.6 m/s.
* **Fora strafe e diagonal, o PID v1 já ganhava das políticas** na condição nominal (`0.8 / 0`): `forward 2 cm / 0.005`,
  `spin |head| 0.039`, `fwd_turn_l/r 0.037 / 0.042` e `square 2 cm`, contra `s7v2 0.047 / 0.060 / 0.285` nos giros e
  `square 13 cm`. O custo `J` agregado esconde isso porque é dominado pelos centímetros do strafe.
* Relançado como **PID v2** (`145ddbb`, `runs/pid2/`): autoridade 0.6 m/s / 2 rad/s e laço de velocidade no twist do
  `small_gicp` (`kv_p`). As políticas são as mesmas de `runs/pid/`.
* A pergunta de calibração passa a ser central: **o robô real escorrega ~50% no strafe com IK puro?** Medir com o
  sistema de captura de movimento.

### Referência do robô real (artigo LARS 2026, melhor execução, quadrado holonômico)
* Quadrado de 1.2 m com direção constante, percurso 5.2 m, PID de direção na IMU antiga ativo nos trechos laterais, sem
  correção de posição: **erro de retorno 0.30 m e Δθ 16.3°** pela estimativa do próprio robô. **Foi a melhor de ~10
  execuções; as outras foram bem piores e muito variáveis**, então não serve como número de calibração. No vídeo, a rotação
  visual após um strafe de 1.2 m parece maior que isso (estimativa do usuário: até ~45° num quadrado). Fora desse
  melhor caso, ~30° por metro de strafe.
* No simulador, o PID+`small_gicp` v1 fecha o quadrado de 0.6 m em 1–3 cm / ~2°, e o IK puro em 7 cm / ~3°. **O
  simulador é bem mais brando que o robô real em direção**, e o baseline PID simulado (com laço de posição no
  `small_gicp`) é mais forte que o controle usado no artigo. Os dois pontos favorecem o PID na comparação, então
  vencer o PID no simulador é um resultado conservador. A calibração com o sistema de captura de movimento deve
  confirmar o escorregamento lateral e o desvio de direção reais.
* Decisão (2026-12-04): nada de calibrar o simulador por esses números; esperar o robô montado e medir com o sistema
  de captura de movimento. Hipótese de trabalho: a calibração atual é correta ou mais branda que o real.
* **Atenção:** no simulador (PID v1) o PID reajustado por condição quase não ganha do melhor ganho fixo (`J 24.0` vs
  `24.8`). Ou seja, o simulador ainda **não reproduz** o "PID precisa ser reajustado para cada piso" do robô real.
  Mecanismos possivelmente ausentes: perda de passo do motor, latência e jitter do laço no ESP32, IMU antiga. O
  argumento do artigo deve se apoiar em "a política vence até o PID reajustado por condição", não no desajuste do PID.

### Baseline PID v2 (autoridade 0.6 m/s / 2 rad/s + laço de velocidade no twist do `small_gicp`, 2026-12-04 ~01:00, `runs/pid2/summary.txt`)
Mesmas 9 condições, 256 conjuntos de ganhos `(kp_h ki_h kd_h kp_p ki_p kv_p)`, `preset=gicp_v2`, sem atraso, `fell=0`.
Políticas reaproveitadas de `runs/pid/`.

| controlador | média J | pior J |
|---|---:|---:|
| IK puro | 90.8 | 101.2 |
| **PID retuned por condição** | **6.1** | **7.1** |
| **PID ganho fixo único** (set 125: `2.53 3.17 0.32 3.16 0.60 0.02`) | **6.4** | **7.5** |
| professor v4 (privilegiado) | 8.2 | 10.2 |
| `s7v2` / `tfh32` | 17.4 | 20.8 / 22.2 |
| `gru` | 20.6 | 25.9 |

Por cenário, PID fixo em `0.8 / 0`: `forward 1 cm / 0.006`, `strafe 4–6 cm / 0.015–0.019`, `diagonal 4 cm / 0.015`,
`spin 0.036`, `square 2 cm / 0.007`; `v_rms` no strafe `0.05` (v1: `0.07–0.08`). Nas piores condições, strafe 8–9 cm.

Conclusões:
1. **Sem o limite de 0.2 m/s, o PID cascata (direção + posição + velocidade) com o `small_gicp` v2 vence todas as
   políticas no simulador, inclusive o professor privilegiado** (J 6.4 vs 8.2), e com strafe ~3× melhor que os alunos.
   O resultado do PID v1 era artefato do limite.
2. **O PID quase não precisa de reajuste** (fixo 6.4 vs reajustado 6.1): no simulador atual, sem atraso e com piso de
   0.4 a 1.2, não aparece o problema do robô real (cerâmica sem overshoot, concreto com ~4 ciclos de oscilação).
3. Com odometria boa e sem atraso, o problema é fácil para controle clássico. A vantagem do aprendizado, se existir,
   tem de aparecer onde o PID sofre: atraso no laço, faixa de piso larga, perda do `small_gicp`. O teste
   `runs/pid_lat/` (atraso 0/40/80 ms × piso 0.2–3.0) e o professor v5 com atraso respondem isso.

### PID v2 com atraso no laço e faixa de piso larga (2026-12-04 ~02:15, `runs/pid_lat/d{0,40,80}/summary.txt`)
CoM 0, piso `friction_surface` 0.2 / 0.4 / 0.8 / 1.6 / 3.0 (treino das políticas: 0.3–1.2), atraso fixo de 0 / 40 / 80 ms
(`act_delay` 0 / 2 / 4 passos), mesmos 256 conjuntos de ganhos, `preset=gicp_v2`, `fell=0` em tudo.

| atraso | PID retuned (média / pior) | PID ajustado no nominal 0.8 (média / pior) | PID ganho único robusto (média / pior) | IK puro |
|---|---:|---:|---:|---:|
| 0 ms | 6.4 / 8.1 | 9.3 / 22.5 | 7.9 / 10.4 | 82.7 |
| 40 ms | 6.7 / 8.8 | 15.0 / 48.2 | 8.5 / 10.7 | 82.7 |
| 80 ms | 7.0 / 8.7 | 15.2 / 48.0 | 8.9 / 12.1 | 82.7 |

Observações:
1. **O desajuste entre pisos aparece, mas só no piso 3.0** (fora da faixa de treino) e **não como oscilação**: o PID
   ajustado em 0.2–1.6 perde o strafe no piso 3.0 (erro de posição `strafe/diagonal` 50–60 cm sem atraso,
   **~125 cm com 40–80 ms**), com direção e wobble normais (`0.06–0.07 rad/s`). O ganho ajustado no piso 3.0
   (set 217, `kv_p` baixo 0.46) funciona lá (J 8.1–8.8), mas é o pior nos pisos lisos (J 10.6–12.9).
2. **Atraso aumenta o wobble só no piso liso**: piso 0.2 com 80 ms, wobble no strafe `0.21–0.24 rad/s` (0 ms: `0.09–0.11`)
   e direção do ganho robusto até 0.20 rad no `strafe_l`. Não há instabilidade nem queda; os "~4 ciclos de oscilação" do
   concreto real não são reproduzidos.
3. **Existe um ganho único razoável** em todas as condições (média 7.9–8.9, pior 10.4–12.1), então "o PID precisa ser
   reajustado" no simulador vale só no sentido fraco: o ganho ajustado num piso falha em outro, mas um ajuste robusto
   (que exige conhecer a faixa de pisos) evita isso a ~30% de custo.
4. Próximo: mesmas condições com as políticas (professor v5 com atraso, `s8_tf`/`s8_gru`, professor v4, `s7v2`) a 80 e
   0 ms, enfileirado após o T5 (`run_pidlat_pol.sh` → `summary_pol.txt`, `PIDLATPOLDONE`). O piso 0.2 e o 3.0 estão
   fora da faixa de treino, então isso testa também a generalização das políticas.

### Professor v5 com atraso 0–80 ms (`runs/teacher5_delay`, 601 iterações, 02:15–03:49)
Receita do v4 (`--action-scale 10 --reward heading=1.0`) + `--act-delay 0,80`; o privilegiado recebe as ações em voo.
Treino sem quedas, mas **instável no fim**: `action_std` sobe de 0.50 (it 300) até o teto 1.0 (it 600), `ep_rew` cai de
55.7 (it 300) para 52.7 e o erro de direção de fim de episódio sobe de 0.0066 para 0.012. O v4 também teve `std`
subindo (0.29 → 0.43), mas bem menos. Hipótese: com atraso, o ruído de exploração custa mais e o PPO não consegue
reduzi-lo; o `ep_rew` estocástico fica pior mesmo que a média determinística esteja boa.
Os alunos `s8_tf`/`s8_gru` estão destilando o `model_00600` (como planejado). Enfileirada a comparação determinística
dos checkpoints 300 / 450 / 600 a 0 e 80 ms (`runs/eval_teacher5_ckpt.txt`); se o 300 for claramente melhor, refazer os
alunos a partir dele e, no próximo professor, limitar o `std` máximo (p. ex. 0.6) ou baixar o coeficiente de entropia.

### Avaliação com atraso: professores v4/v5 e alunos `s7v2` / `s8` (2026-12-04 07:48, `runs/eval_teacher5.txt`)
`check_dt`, 10 s por cenário, 1024 envs, atraso fixo. Média dos 9 cenários de `|e|` [cm] e `|head|` [rad];
entre parênteses, `|e|` de `strafe_l / strafe_r / diagonal`. `fell=0` em tudo.

| política | 0 ms | 40 ms | 80 ms |
|---|---|---|---|
| professor v4 (sem atraso no treino) | 6.4 / 0.005 (11/10/12) | 7.2 / 0.006 (13/13/11) | 16.9 / 0.022 (45/45/25) |
| professor v5 (atraso 0–80 no treino, it 600) | 8.5 / 0.006 (19/15/20) | 10.0 / 0.007 (25/25/21) | **13.1 / 0.009** (39/28/31) |
| `s7v2` tf h32, `gicp_v2`, sem atraso no treino | 11.3 / 0.049 (21/22/13) | 12.4 / 0.033 (23/26/18) | 24.6 / 0.051 (71/52/35) |
| `s8_tf` h32, professor v5, atraso no treino | 34.2 / 0.058 (95/82/95) | 32.4 / 0.058 | 32.7 / 0.063 (99/87/76) |
| `s8_gru`, professor v5, atraso no treino | 34.9 / 0.028 (98/87/96) | 34.8 / 0.028 | 34.0 / 0.030 (100/92/84) |

Observações:
1. **O atraso de 80 ms prejudica o professor v4** (`|e|` 6.4 → 16.9 cm, direção 0.005 → 0.022, strafe 45 cm) e o `s7v2`
   (11.3 → 24.6 cm, strafe 52–71 cm). Até 40 ms o efeito é pequeno.
2. **O professor v5 é mais robusto ao atraso** (8.5 → 13.1 cm, direção ≤ 0.009 em todos), mas paga sem atraso
   (strafe 15–20 cm vs 10–12 do v4). Melhor que o v4 só a 80 ms.
3. **Os alunos `s8` falharam**: strafe com ~1 m de erro em 10 s mesmo sem atraso, porque andam devagar de lado
   (`vy` 0.20–0.23 para comando 0.30). A perda de imitação no fim é 0.25–0.33 (`s7v2`: 0.07), e o gap ação-professor
   é 0.43–0.47 (`s7v2`: 0.26). O professor `model_00600` tem `action_rate` 4.9 e `action_l2` 2.8 (v4: 2.6 e 1.7):
   ações grandes e serrilhadas que o aluno não consegue copiar, e a regressão MSE encolhe a ação (sub-atuação no
   strafe). Também é possível que parte da ação do professor dependa do atraso exato (`act_k`, privilegiado), que o
   aluno só pode inferir.
4. Próximo passo: escolher o checkpoint do v5 (`runs/eval_teacher5_ckpt.txt`) e, se ajudar, refazer os alunos dele;
   no v6, teto de `std` mais baixo e/ou penalidade de `action_rate` maior.

### Checkpoints do professor v5 (`runs/eval_teacher5_ckpt.txt`)
`|e|` médio [cm] / strafe: it 300 → 13.4 (32–33) a 0 ms, 19.5 (51–53) a 80 ms; it 450 → 7.8 (13) / 13.6 (32–36);
it 600 → 8.5 (15–18) / 13.1 (28–38). Direção igual (0.006 / 0.009). **O 300 é pior**; 450 ≈ 600. Trocar o
checkpoint não explica nem resolve a falha dos alunos `s8`: o problema está na destilação (alvo serrilhado / dependente
do atraso exato), não no professor escolhido.

### Políticas nas condições do PID com atraso (`runs/pid_lat/d{0,80}/summary_pol.txt`)
J (menor é melhor), CoM 0, pisos 0.2 / 0.4 / 0.8 / 1.6 / 3.0, `fell=0`.

| controlador | 0 ms média / pior | 80 ms média / pior |
|---|---:|---:|
| PID reajustado por piso | 6.4 / 8.1 | 7.0 / 8.7 |
| PID ganho único robusto | 7.9 / 10.4 | 8.9 / 12.1 |
| PID ajustado no nominal | 9.3 / 22.5 | 15.2 / 48.0 |
| professor v4 | 13.4 / 31.2 | 28.3 / 44.6 |
| professor v5 (atraso no treino) | 15.6 / 32.7 | 18.1 / 29.6 |
| `s7v2` | 22.3 / 36.9 | 33.9 / 44.4 |
| `s8_gru` / `s8_tf` | 37.5 / 39.1 (média) | 36.8 / 37.9 (média) |

Conclusões:
1. **O PID com ganho único robusto vence todas as políticas em todas as condições, com e sem 80 ms de atraso**,
   inclusive o professor privilegiado. Nenhum dos mecanismos testados (atraso, piso fora da faixa) inverte isso.
2. As políticas falham no piso 3.0 (fora do treino, J ~30–37) e o v4 degrada muito no piso liso com atraso (44.6).
   O v5 é o único que melhora com o atraso no treino (pior caso 44.6 → 29.6), mas ainda fica longe do PID.
3. Com `small_gicp` v2 e o simulador atual, **o argumento "RL vence PID" não se sustenta**. Ou o simulador não tem o
   mecanismo que desajusta o PID real (backlash/folga e quebra do acoplamento roda-eixo, saturação/perda de passo do
   motor, odometria real pior que o modelo `gicp_v2`), ou o PID real estava mal ajustado/sem laço de posição. Isso
   precisa ser medido no robô antes de mais treino.

## Orange Pi + Astra Pro: `small_gicp` v2 no hardware real (2026-12-04 tarde, lab)
Robô desmontado; só a Orange Pi (8 núcleos aarch64, 5.7 GB) com a Astra Pro, pipeline
`astra_pro_bringup` + `robot_state_publisher` + `pointcloud_odometry` (Release), sem IMU e sem odometria de rodas
(chute inicial = nenhum). Logs na placa em `~/bench_gicp/`.

Correções feitas no caminho:
* `lost_variance: 1.0e3` era lido como string pelo parser YAML do ROS (YAML 1.1 exige sinal no expoente) e o nó do
  ICP nem subia (commit 1d5bb28).
* O driver da Astra publica `camera_link -> optical` como TF dinâmico a 10 Hz; o ICP pedia a extrínseca no stamp da
  nuvem, extrapolava para o futuro e descartava a nuvem. Agora usa o último TF e guarda em cache (commit ce22718):
  vazão 22.8 → **29.9 nuvens/s** (taxa cheia da câmera).

| teste | resultado |
|---|---|
| parado, cena 2–6 m, ~1.550 pontos (antes da correção de TF) | ICP mediana 13.9 ms, p95 38.6; deriva 60 s: 2/4 cm, 0.7° |
| parado, após correção de TF, 220 s | ICP ~4–5 ms; deriva 2 cm, 0.3° |
| CPU (parado) | ICP 57% de um núcleo; driver da câmera 115%; sistema 22% dos 8 núcleos; ~60 °C |
| movimento à mão, 3D (antes da correção) | voltou ao ponto inicial (±1 cm) mas a pose terminou a **0.5 m / 33°**; 7 perdas de rastreio |
| movimento no plano XY (após correção), ~20 s, frente/lado/giro até ±40° e volta | erro no retorno **2 cm / 6.5°**; ICP mediana 7 ms, máx 21; 4 saltos descartados, 1 perda breve |

Observações:
1. O custo computacional cabe com folga: ~0.6 núcleo para o ICP a 30 Hz, sobra ~6 núcleos para a política.
2. A translação fecha bem (2 cm), mas **o yaw acumula 6.5° em ~20 s de movimento rápido** (giros de ~40–50°/s,
   saltos de 0.3–0.4 m em um frame descartados pelo filtro cinemático). O grosso do erro aparece num giro com inliers
   caindo para 54%. Sem IMU e sem rodas o ICP não tem chute inicial; no robô o chute do giroscópio deve ajudar
   exatamente nessas rotações. Repetir com IMU antes de concluir.
3. Para o modelo de odometria do simulador (`gicp_v2`): o erro de yaw por rotação rápida é o termo a conferir.

### Quadrado à mão (~40 cm, giro de 90° num dos lados, volta ao início; 14:33, bag `~/bench_gicp/square_bag2` na Orange Pi)
* Retorno: **2 cm / 0.6°** (antes `(0.09, 0.23, −5.9°)`, depois `(0.08, 0.21, −6.5°)`). Lados medidos ~0.35 m e ~0.45 m
  (feito no olho, ~40 cm): translação plausível.
* **Giro subestimado**: o operador girou com certeza ~90°, o ICP ao vivo marcou no máximo ~57° (−6° → +51°), com 2
  `TRACKING_LOST` e 2 saltos descartados (13–16 cm) durante o giro. O retorno fecha porque o ICP registra contra o
  submapa e se realinha ao rever a cena inicial; num trajeto que não volta, o erro ficaria.
* Replay offline do bag (pose zerada no início do trecho, sem IMU/rodas), pico de yaw: base 72–73°, `voxel 0.10` 76°,
  `keyframe_delta_rot 3°` 73°, `max_corr_dist 0.5` 77°, sem restrição planar 75°. **Nenhum parâmetro recupera os 90°**
  e o replay difere do ao vivo (submapa inicial diferente). Próximo: giro no lugar de 90° contra referência, devagar,
  segurando 5 s; e repetir com IMU no robô (chute de yaw).
* Rodas novas do robô antigo: **diâmetro 12 cm** (r = 0.06 m; firmware legado dizia 0.05; simulador usa R = 0.0625).

## Robô antigo, firmware de teste por Wi-Fi (2026-12-04 tarde, lab; `firmware/wifi_test/`)
Robô antigo com rodas novas (Ø 12 cm), drivers soltos mas ligados, sem IMU, sem encoders. A ESP32 roda o
`wifi_test` (UDP, porta 4210, AP `HoloDex`). O cliente roda no celular (Termux), que entra na rede do robô.
* **Latência do link** (celular ↔ ESP32, 100 pings, 0 perdas): ida e volta mín 5.4 ms, mediana 39 ms, média 44 ms,
  p95 97 ms, máx 171 ms. A ida fica em ~20 ms (mediana) a ~50 ms (p95), dentro da faixa 0–80 ms do treino com atraso.
  Parte do jitter deve ser a economia de energia do Wi-Fi do celular.
* **Mapa dos motores** (W +1 rad/s, um por vez, robô suspenso): M0 = FL, M1 = RL, M2 = FR, M3 = RR. "+" elétrico gira as
  rodas esquerdas para trás e as direitas para frente. Os sinais do firmware legado (tabelas + `motor_sign`/`invert` na
  NVS) fariam o robô girar no lugar quando mandado para frente, então a cinemática inversa passou para o `client.py`,
  que manda `W` por motor. Frente, giro e lateral conferidos com o robô suspenso.
* **No chão, malha aberta** (aceleração salva 3000 passos/s²):

| comando | esperado | medido | razão |
|---|---|---|---|
| frente 0.1 m/s × 10 s | 1.0 m | 0.70 m | 70% |
| lateral esquerda 0.1 m/s × 10 s | 1.0 m | 0.50 m | 50%, yaw quase sem erro |
| giro 0.3 rad/s × 5.24 s | 90° | ~45° | 50% |
| giro 0.5 rad/s × 2 s | ~57° | ~15° | ~26% |

* **Ressalva grave:** a roda FL está com o acoplamento roda-eixo frouxo (patina no eixo, "gira por sugestão"). Os números
  acima incluem essa perda e não servem de calibração até consertar.
* Mesmo assim: o strafe a 50% bate com o escorregamento do strafe por IK puro no simulador (~50%: comando 0.3 →
  ~0.14 m/s). E a lateral lenta quase não girou, o que sugere que o desvio de yaw no strafe depende da velocidade
  (ou da carga/aceleração), não só do piso.

### Firmware `wifi_test` 1.1 e testes no chão refeitos
O 1.0 tinha um bug: reenviar o mesmo alvo (para alimentar o watchdog) zerava o delta usado para escalar a aceleração,
que caía para 100 passos/s² (30× menor). As rodas não chegavam à velocidade e continuavam rodando depois do "stop".
Os contadores de passo mostravam só 66% dos passos no teste de 1 m. **Os 70/50/50% acima eram esse bug, não
escorregamento.** O 1.1 (commit 65f324d) mantém a rampa quando o alvo não muda, traz a tabela de sinais medida e tem
OTA. Gravado por USB a 115200; a 460800 dava ruído, e uma gravação interrompida deixou a placa em loop de reset até
ser regravada. O cliente também faz a própria rampa (2.5 rad/s²) com um pequeno dither (0.2%).

| comando (malha aberta, 0.1 m/s ou 0.3 rad/s) | esperado | medido |
|---|---|---|
| frente 10 s | 1.00 m | ~1.05 m |
| lateral esquerda 10 s | 1.00 m | ~0.98 m |
| giro 5.24 s | 90° | ~90° |

A baixa velocidade, no piso do lab, o robô quase não escorrega em nenhum eixo, inclusive no strafe, ao contrário do
simulador (strafe por IK puro ~50%). Próximo: strafe a 0.2/0.3 m/s e medir o yaw por metro.

## Inferência dos alunos na Orange Pi (ONNX Runtime 1.23.2, CPU, small_gicp + câmera rodando)
Export ONNX (opset 17) de `student6_{mlp,gru,tf,tf_h32,tfd}` e `student7_tf_gicp_v2`; saídas iguais ao PyTorch
(máx 4e-6). 2000 passos a 50 Hz após aquecimento; batch 1; o tf recalcula a atenção sobre a janela inteira a cada passo.
Scripts e resultados brutos em `sim/genesis/rl/bench_onboard/`. A CPU é big.LITTLE: núcleos 0–5 A55, 6–7 A76.

| modelo | config | mediana ms | p99 ms | máx ms | passos > 20 ms |
|---|---|---:|---:|---:|---:|
| A mlp | 1 thread | 1.4 | 2.9 | 6.2 | 0 |
| B gru (passo com estado) | 1 thread | 0.9 | 2.2 | 3.7 | 0 |
| C tf h16 | 1 thread | 3.5 | 5.4 | 8.0 | 0 |
| C tf h32 (`s7v2`) | 1 thread | 5.4 | 9.8 | 16.1 | 0 |
| C tf h32 (`s7v2`) | 1 thread fixo num A76 | 2.2 | 3.8 | 6.1 | 0 |
| C tf h32 (`s7v2`) | 4 threads (spin) | 4.5 | 21.4 | 29.7 | 28 / 2000 |
| D tfd, passo com quadro novo (CNN) | 1 thread fixo num A76 | 11.8 | 14.1 | 15.7 | 0 |
| D tfd, passo com quadro novo | 1 thread num A55 | 43.1 | 48.2 | 53.7 | 667 / 2000 |
| D tfd, passo com quadro novo | 4 threads, sem spin | 13.8 | 21.8 | 24.6 | 34 / 2000 |

Conclusões:
1. **A, B e C cabem com folga** nos 20 ms junto com o small_gicp, em 1 thread (o tf h32 usa ~25% de um núcleo).
2. **Usar 1 thread.** 4 threads com spin-wait disputam CPU com o ICP e a câmera e pioram a cauda (p99 21 ms no tf h32).
3. **Fixar a política num núcleo A76** (`taskset -c 7`): tf h32 cai para 2.2 ms de mediana e 3.8 ms de p99.
4. **D (profundidade) só cabe num A76**: a CNN custa ~10 ms por quadro no A76 e ~39 ms no A55. Com isso, ICP, câmera e
   política D disputam os dois núcleos grandes, então D precisa de orçamento de CPU separado (ou CNN menor / NPU).
5. O GRU com estado acumulado é o mais barato (0.9 ms), mas difere do treino (janela de 16 que recomeça do zero):
   diverge até 0.23 na ação após 16 passos. Usar a janela de 16 (1.7 ms) ou avaliar o modo com estado no simulador.

### Strafe rápido e fim dos testes do dia
* No strafe lento (0.1 m/s, ~0.98 m), o robô praticamente não girou. O operador atribui isso às **rodas comerciais
  novas** (Ø 12 cm), muito melhores que as impressas usadas antes. Ressalva: o piso do lab é o melhor caso.
* No strafe rápido, o robô andou **em diagonal a ~45°** (~40 cm para a esquerda e ~40 cm para frente). Logo depois,
  **as duas rodas da direita saíram**: uma pelo acoplador roda-eixo quebrado (peça impressa minúscula em PETG), a outra
  só soltou. Esse resultado está contaminado pela falha mecânica (o lado direito provavelmente já patinava) e não serve
  de calibração.
* O acoplador impresso é um ponto de falha recorrente (no concreto foram ~5 trocados). Para o robô novo, usar
  acoplador metálico (cubo com parafuso de fixação ou acoplador rígido).
* Consequência para o simulador: a calibração atual (strafe por IK puro ~50% de escorregamento) veio do comportamento
  com rodas impressas. Com as rodas comerciais, a 0.1 m/s e no piso bom, o escorregamento real é ~2%. Antes de
  recalibrar, medir strafe a 0.2–0.3 m/s e em outro piso com acoplador firme.

### Reavaliação do projeto após os testes com rodas comerciais (2026-12-04, fim do dia)
Situação: 3 acopladores quebrados, os novos exigem ajustes que não dá para fazer no lab; sem mais testes hoje.

Observação do operador: com as rodas antigas, neste piso e neste teste, esperava-se o erro de strafe do simulador; com
as comerciais o robô andou quase reto. Se isso se confirmar, a compensação de escorregamento deixa de ser o problema
central e um PID simples pode bastar para o controle de baixo nível.

Ressalvas e o que ainda sustenta o trabalho:
1. **O PID do simulador confia numa odometria melhor que a real.** No `gicp_v2` (o que o `pid_baseline.py` usa), o erro
   de yaw por rotação é `drift_yaw_rad=0.010` (1% por rad). No teste do quadrado de hoje, o small_gicp real reportou um
   giro de 90° como 57° ao vivo e 72–77° em replay: **15–37% de erro de escala**, 15–35x pior que o modelo. E o
   heading do PID é `BNO + offset ao gicp` (offset atualizado enquanto o gicp é válido), então esse erro entra direto
   no controle. Também não estão modelados: distância mínima da câmera (`min_range 0.4 m`; o robô chega perto de
   objetos para pegá-los), objetos móveis (viés contínuo, não só saltos de relocalização) e a ausência de IMU.
2. **"Um PID serve para todos os casos" é suspeito por isso mesmo.** Com posição e heading quase ideais, a integral
   absorve qualquer escorregamento, e um único conjunto de ganhos generaliza. A vantagem do PID depende da qualidade da
   odometria; a hipótese do projeto passa a ser **política que desconfia da odometria** (estima e rejeita falhas do
   gicp usando o histórico de comandos e o modelo dinâmico aprendido) e não só compensação de escorregamento.
3. **As rodas novas foram medidas num só piso, a 0.1 m/s, num só teste por eixo.** Falta strafe a 0.2–0.3 m/s, outro
   piso, mudança de CoM/bateria, e a carga do braço.

Próximos passos sem robô:
* Preset de odometria `gicp_real` com falhas medidas: escala de yaw em rotação (0.65–0.85), perda/viés com obstáculo
  abaixo de 0.4 m, viés por objeto móvel; e cenário sem IMU. Rodar PID e alunos A/B/C nesse preset.
* Recalibração das rodas no simulador como **segunda** condição (escorregamento baixo), mantendo a antiga como caso
  difícil, para medir quanto a vantagem da política depende do escorregamento vs. da odometria.
Com robô: validar o PID real (mesmo ganho em pisos/CoM diferentes) com IMU conectada, que é o teste que decide.

## 2026-12-09: preparação para os testes com OptiTrack
O lab tem um OptiTrack (7 câmeras, área de ~5x5 m). Sem robô (acopladores em conserto) e sem acesso ao
OptiTrack hoje, foi preparado o software para que o dia de medição só precise rodar os testes.

* **Firmware wifi_test 1.2** (compilado, ainda não gravado; gravar por OTA pelo AP `HoloDex`):
  * comando `WIFI SET <ssid> <senha> [usuário]` grava as credenciais da rede do lab na NVS (WPA2-PSK ou
    WPA2-Enterprise/PEAP); `WIFI SHOW`, `WIFI CLEAR`, `REBOOT` (recusados com motores habilitados);
  * se a rede cair por 30 s, a ESP32 levanta também o AP `HoloDex` (AP+STA), então nunca fica inacessível;
  * hostname mDNS/OTA `holodex-esp` (o `holodex.local` é a Orange Pi); `STATUS` passa a informar o IP.
* **`hwlab/`** (stdlib, roda em qualquer notebook):
  * `natnet.py`: cliente NatNet 2.6–4.x (multicast ou unicast), converte o Y-up do Motive para x, y, yaw;
  * `run_trials.py`: planos `smoke`, `calib`, `latency` (degraus sem rampa) e `phase1` (x e y a 0.1/0.2/0.3 m/s,
    giro a 0.3/0.6/1.0 rad/s, diagonal a 0.1/0.2 m/s; ida e volta, 3 repetições, 66 trials, ~12 min de
    movimento). Grava pose do OptiTrack, comandos UDP e contadores de passos. Para com STOP se o robô sair da
    arena, se o rastreamento cair por 250 ms ou com Ctrl-C;
  * `analyze.py`: calibra corpo rígido → base_link (offset de yaw pelos trials para frente; centro de rotação
    pelos giros), e por condição calcula eficiência, desvio lateral, yaw por metro, eficiência do giro e atraso
    do comando (ajuste ao perfil da rampa do firmware);
  * `fake_lab.py`: ESP32 + Motive falsos com escorregamento conhecido.
* **Validação com o fake** (verdade → estimado): eficiência x 0.98 → 0.981, y 0.85 → 0.850, giro 0.93 → 0.930,
  yaw no strafe 8°/m comandado → 9.40°/m percorrido (= 8/0.85), atraso 30 ms → 29–30 ms, centro de rotação
  (−0.048, +0.033) m recuperado. Robusto a 5% de perda de respostas UDP e a quedas de rastreamento.
* Limitação conhecida: uma deriva lateral constante ao andar para frente não se distingue do offset de yaw do
  corpo rígido (no fake, 2% de deriva virou 1.2° de offset). Se isso importar, alinhar o corpo rígido no Motive
  com o robô encostado numa referência e passar `--rb-yaw-deg 0`.

## 2026-12-11: sem testes no lab; resumo para o orientador
Os acopladores roda-eixo deram problemas de novo e o OptiTrack não ficou disponível: nenhuma medição nova.

Resumo de uma página em `docs/relatorio_2026-12-11/`. Para ele, os dados brutos de `runs/pid2/*.pt` (bb8) foram
refeitos em cm e graus, média das 9 condições (piso 0.4/0.8/1.2 × CoM −3/0/+3 cm), `gicp_v2`, 10 s por cenário, sem
atraso. "Strafe" = média de `strafe_l` e `strafe_r` (3 m a 0.3 m/s); "todos" = média dos 9 cenários.

| controlador | strafe | todos |
|---|---|---|
| IK puro | 179.5 cm / 24.6° | 64.3 cm / 15.0° |
| aluno `s7v2` | 23.6 cm / 0.9° | 11.9 cm / 2.9° |
| professor v4 | 12.5 cm / 0.5° | 7.0 cm / 0.3° |
| PID ganho fixo (set 125) | 6.9 cm / 1.3° | 3.6 cm / 1.3° |

* ~~O PID ganha em posição; o professor gira menos que o PID, e o aluno também no strafe.~~ A linha do PID não vale: ver a
  correção abaixo.
* Vídeo `docs/media/ik_teacher_student7.mp4`: IK, professor v4 e `s7v2` lado a lado, montado a partir de
  `ik_vs_student.mp4` e `teacher_vs_student7_tf_gicp_v2.mp4` (mesma sequência de comandos, CoM +3 cm, atrito 0.7; tempos
  conferidos em 5 instantes). É uma única realização, só ilustrativa.

### Correção: a vantagem do PID v2 tinha viés de seleção
* Em `pid_baseline.py` cada um dos 256 ganhos roda em 4 robôs, e o melhor é escolhido e avaliado nesses mesmos 4. A
  semente é a mesma em todo cenário e condição, então a sorte com a odometria se repete: a correlação do erro de um mesmo
  robô entre condições é ~0.98.
* Evidência: escolhendo o ganho em 3 robôs e medindo no quarto, o custo (cm + 100 rad, sem o termo de wobble) vai de
  4.4–5.8 para 11–28 (`s7v2`: 16.9; professor v4: 7.6). O set 125 em 512 robôs (piso 0.8, CoM +3 cm) dá `forward`
  5.9 cm / 2.4° e strafe ~10.7 cm / 3.3°; com 4 robôs dava 1 cm / 0.3° e 5–8 cm.
* **Ficam suspensas as conclusões que dependem do PID ajustado** (PID v1, PID v2, atraso e piso largo, e "RL vence PID não
  se sustenta"). IK, professor e alunos não são afetados: 1024 robôs (256 no teste de atraso), sem escolha.
* Refazendo em `sim/genesis/rl/odom_stress.py` (bb8, `runs/odom_stress2/`): 2048 robôs, piso 0.4–1.2 e CoM ±3 cm sorteados,
  uma semente por cenário, ajuste do PID em duas etapas e avaliação com sementes novas. Quatro níveis de odometria,
  fixados antes de rodar: `gicp_v2`, `all_bad` (o estresse de 03/12), perda em ~50% do tempo e sem odometria.

### Linhas para o artigo (CROS, prazo previsto 2027-01-11)
1. **Odometria não confiável:** controle que continua funcionando quando a odometria falha. Depende do teste acima.
2. **Roda barata com software:** se as rodas comerciais quase não escorregarem, verificar se as impressas com correção por
   software chegam ao desempenho delas, com custo menor. Mesmo robô e piso, matriz roda × (sem correção, PID, aluno).
   As rodas impressas não tinham acoplamento frouxo, então não há esse fator de confusão.

Nota: a simulação não foi calibrada com nenhuma das rodas; os ~50% de escorregamento no strafe reproduzem só o tipo de erro
visto com as impressas.

Parcial do `odom_stress2` (2026-12-11 19:47), `gicp_v2`: melhor ganho após as duas etapas = set 50, custo 10.5 em 128 robôs (o
set 125 deu 10.9 em 8 robôs). Antes era ~6. O `s7v2` tinha 16.9 nas 9 condições: com odometria boa, o PID perde parte da vantagem, mas
segue na frente. Falta a avaliação com sementes novas e os níveis de odometria degradada.

`odom_stress2`, nível nominal (`gicp_v2`), avaliação com sementes novas, 2048 robôs, `fell=0`. cm / graus; custo = cm + 100 rad:

| controlador | frente | strafe | frente + giro à direita | média dos 9 | custo |
|---|---|---|---|---|---:|
| IK puro | 18.3 / 0.7 | 176.9 / 22.2 | 15.8 / 24.5 | 64.1 / 15.1 | 90.5 |
| professor v4 | 3.1 / 0.2 | 10.1 / 0.4 | 5.3 / 0.2 | 6.3 / 0.3 | **6.9** |
| PID (set 50) | 5.2 / 2.1 | **6.7** / 2.8 | 9.4 / 3.4 | 6.4 / 2.6 | 11.0 |
| `s7v2` | 3.3 / 0.6 | 19.9 / **0.8** | 10.6 / 15.1 | 10.7 / 2.8 | 15.7 |
| `tfh32` | 3.8 / 0.5 | 26.6 / 1.6 | 7.0 / 7.2 | 12.0 / 2.1 | 15.7 |

* O PID ainda ganha dos alunos com odometria boa, mas **não do professor**: a conclusão antiga de que ele vencia até o
  professor era viés de seleção.
* O PID ganha na posição do strafe; o aluno segura melhor a direção em frente, strafe e diagonal. O ponto fraco do `s7v2` é a
  curva à direita (15.1°).

`odom_stress2`, nível `all_bad`, só o PID (os alunos ainda não terminaram): ganho do nominal 44.4 cm / 15.1° (custo 70.7); reajustado
(set 214) 32.6 cm / 14.2° (57.5). Strafe 36.1 / 16.5° e 27.1 / 14.4°; parado 19.1 / 8.8° e 10.2 / 3.4°. Com odometria boa o custo era 11.0.

### Decisão (2026-12-11): seguir as duas linhas do artigo com os mesmos experimentos
Linha A: RL × PID quando a odometria falha. Linha B: roda impressa + software × roda comercial. Escolhe-se a ênfase pelos
resultados, mas todos os controladores, condições e execuções medidos são relatados, inclusive os desfavoráveis.

Proposta de protocolo, a fechar **antes** da primeira sessão no OptiTrack:
* Percursos: quadrado de 1.2 m (o do LARS), strafe, frente e giro. Mesmo número de repetições para todos, nenhuma descartada
  (exceto falha mecânica ou perda do OptiTrack, anotada).
* Controladores: sem correção, PID de direção do LARS, PID com posição e velocidade, aluno.
* Medidas principais: erro de posição e de direção no fim do percurso, pelo OptiTrack.
* Comum às duas linhas: rodas impressas, odometria normal, todos os controladores.
* Só na A: odometria degradada, com a mesma degradação para PID e aluno; PID com filtro como referência adicional.
* Só na B: rodas comerciais, pelo menos sem correção e com o melhor controlador; custo completo das duas rodas.

### `odom_stress2` completo (2026-12-11 23:01): PID × alunos conforme a odometria piora
2048 robôs, piso 0.4–1.2 e CoM ±3 cm sorteados, sementes de avaliação diferentes das do ajuste, `fell=0` em tudo. Média dos 9
cenários em cm / graus; custo = cm + 100 rad (erro padrão da média ≤ 0.5). Fora do nominal, cada PID roda em 1024 robôs.

| odometria | PID, ganho do nominal | PID reajustado no nível | `s7v2` | `tfh32` |
|---|---|---|---|---|
| boa (`gicp_v2`) | **6.4 / 2.6 (11.0)** | – | 10.7 / 2.8 (15.7) | 12.0 / 2.1 (15.7) |
| perdida ~50% do tempo (`drop50`) | 25.8 / 4.6 (33.9) | 22.5 / 4.5 (30.4) | 13.0 / 4.4 (20.7) | 14.8 / 2.8 (**19.7**) |
| ruim (`all_bad`) | 44.4 / 15.1 (70.7) | 32.6 / 14.2 (57.5) | 13.8 / 6.5 (25.1) | 14.8 / 3.5 (**20.8**) |
| nenhuma (`blind`) | 53.4 / 2.2 (57.1) | 52.7 / 2.2 (56.5) | 16.5 / 7.6 (29.7) | 19.1 / 3.8 (**25.6**) |

Referências que não dependem da odometria: IK puro 64.1 / 15.1 (90.5), professor v4 6.3 / 0.3 (6.9).

* Custo menor que o do PID no mesmo robô (PID reajustado fora do nominal): `s7v2` em 15 / 93 / 100 / 100% dos robôs e `tfh32`
  em 16 / 94 / 100 / 100% (boa / drop50 / all_bad / blind).
* **A hipótese se confirma contra este PID:** com odometria boa ele ganha; degradando, os alunos pioram pouco e ele piora muito.
* No strafe em `all_bad` a posição empata (PID reajustado 27.1 cm, `s7v2` 26.8, `tfh32` 30.4); a diferença é a direção
  (14.4° contra 1.2° e 2.1°) e os cenários com giro. Em `drop50` também empata com o `s7v2` (25.8 e 25.5 cm) e o `tfh32` perde (33.4).
* Nem tudo favorece os alunos: no quadrado eles têm mais erro de posição que o IK puro (12–15.5 cm contra 8.5 / 3.8°) em todos
  os níveis, e em `blind` perdem do PID em posição parados, no quadrado e nas curvas. O `s7v2` erra 19–29° em curvas com odometria
  degradada; o `tfh32` fica em 4–8°.

**Limites: ainda não dá para afirmar "RL vence PID".**
1. O PID é ingênuo com a odometria. A cada leitura válida ele realinha a direção da IMU pela do GICP, sem rejeitar saltos. Em `all_bad`
   ele erra 14.2°, e sem odometria nenhuma, só com a IMU, 2.2°: a odometria ruim atrapalha a direção. Um PID que
   use a direção da IMU e filtre os saltos deve melhorar bastante.
2. Em `blind`, o erro do PID é quase todo strafe e diagonal (~150 cm): ele não tem compensação fixa do escorregamento. Os alunos
   podem estar usando o escorregamento médio aprendido na simulação, que não foi calibrada com nenhuma roda.
3. Os alunos foram treinados em odometria simulada do mesmo tipo; só há 2 alunos, uma semente de treino cada.

Próximo teste (não iniciado): PID com direção da IMU, filtro de saltos e compensação fixa do strafe, ajustado com o mesmo método.
Se os alunos ainda ganharem em `drop50` e `all_bad`, a linha A fica sustentada em simulação. Dados: `runs/odom_stress2/{log.txt,r.pt}`.

### Proposta: aluno adaptável a qualquer qualidade de odometria (2026-12-11, não iniciado)
Média simples do custo nos 4 níveis do `odom_stress2`, sem trocar nada entre eles: PID (ganho do nominal) 43.2, `s7v2` 22.8,
`tfh32` 20.4. Reajustar o PID por nível só baixa para 38.8: a limitação é de estrutura, não de ganho.

Onde está o limite dos alunos (leitura dos dados existentes, a confirmar com ablação):
* **Não parece ser tamanho.** A mesma rede, com odometria ideal, quase alcança o professor (`student7_tf_odom_ideal`, loss 0.010 contra 0.074).
* **Provavelmente é memória.** A janela é de 0.64 s, as perdas simuladas duram até ~5.5 s e a leitura inválida chega zerada: depois de
  0.64 s o aluno não sabe mais o último erro de posição. O PID guarda esse valor. Dobrar a janela de 16 para 32 já melhorou strafe e diagonal.
* **Treino com uma qualidade só:** cada aluno viu um único preset, com os mesmos parâmetros em todos os robôs.
* **Imitação pura:** sem informação suficiente, o aluno aprende a média das ações do professor, não a melhor ação sob incerteza.

Ordem proposta, uma mudança por vez: (1) qualidade da odometria sorteada por robô e mudando no meio do episódio, incluindo o erro de
escala de giro medido no robô (15–37%), e escorregamento numa faixa larga; (2) memória longa: último erro válido, idade da leitura e
histórico esparso de alguns segundos; (3) ajuste fino com PPO e crítico privilegiado; (4) só então rede maior. Entrada extra possível: indicador de
qualidade do `small_gicp`. Avaliar com falhas que não entraram no treino e com a odometria mudando durante o percurso, contra o PID forte.

### 2026-12-12 madrugada: os alunos decoraram o escorregamento; treino dos alunos adaptáveis
**Achado antes de lançar** (`odom_stress.py --policies-only`, 64 robôs por controlador, só um teste rápido). Com atrito de rolagem
5e-4 (strafe do IK escorrega ~14%, mais perto das rodas comerciais) em vez de 5e-3 (~59%):

| controlador | strafe, 5e-3 | strafe, 5e-4 | custo, 5e-4 |
|---|---|---|---:|
| IK puro | 176 / 21.7 | 41 / 2.9 | 31.4 |
| professor v4 | 10.6 / 0.4 | 52 / 1.0 | 19.9 |
| `s7v2` | 19.8 / 0.7 | **169 / 5.2** | 62.0 |

Com roda boa o `s7v2` fica pior que o robô sem correção: ele compensa um escorregamento que não existe. O professor v4 também falha, fora da
faixa em que treinou (2e-3 a 1e-2). Não usar `s7v2`/`tfh32` nas rodas comerciais. Confirma a ressalva 2 do `odom_stress2`.

**Professor v6:** v4 it400 + 300 iterações com rolagem 1e-4 a 1e-2 (sorteio log-uniforme, trocada a cada 2 s).

**Alunos novos** (bb8, `/draft-nvme/alls/run_adapt.sh`, saída em `/draft-nvme/alls/adapt/runs/`), todos com professor v6, escorregamento
variado e erro de posição até 1 m no treino (antes 25 cm, mas o teste não tem limite; o rótulo usa o erro encurtado para 25 cm):

| treino | odometria variada (`--odom-mix`) | memória (`--mem --long 32`) | tamanho |
|---|---|---|---|
| `s8_mixmem` | sim | sim | 294 mil |
| `s8_mix` | sim | não | 290 mil |
| `s8_mem` | não (`gicp_v2`) | sim | 294 mil |
| `s8_mixmem_big` | sim | sim | 192 de largura, 3 camadas |
| `s8_base` | não | não | 290 mil |

* Odometria variada: cada robô sorteia a qualidade e troca a cada 2–10 s; atraso 40–160 ms, 10–20 Hz, trechos sem odometria, 8% dos
  episódios sem nenhuma, e em ~30% dos trechos até 35% de cada giro não é percebido.
* Memória: última direção e último erro de posição válidos, idade da leitura, e 32 médias de 0.2 s (6.4 s) antes da janela de 0.64 s.
* Níveis novos na avaliação: `switch` (boa → ruim → boa), `yaw_scale` (28% do giro perdido), `moving_obj` (viés de 5 cm/s, **fora de
  qualquer treino**), `low_slip` e `low_slip_bad`. Os 4 níveis antigos ficam dentro da faixa do treino variado.
* O modelo de odometria antigo ficou idêntico bit a bit com as opções novas desligadas.

### 2026-12-12 manhã/tarde: resultado dos alunos `s8`, três problemas achados e fila nova (`s9`)
**Resultado bruto** (`runs/eval_s8.txt`, bb8, 9 níveis, física 2 ms). Custo J; a fila rodou com o professor v6 it600:

| controlador | nominal | all_bad | blind | low_slip | low_slip_bad |
|---|---:|---:|---:|---:|---:|
| IK puro | 90.2 | 90.2 | 90.2 | 31.9 | 31.9 |
| professor v6 | 19.8 | 19.8 | 19.8 | 3.1 | 3.1 |
| `s7v2` | 16.2 | 25.4 | 30.0 | 62.9 | 78.9 |
| `tfh32` | 15.7 | 21.1 | 25.7 | 68.2 | 72.1 |
| `s8_mix` | 59.7 | 56.8 | 54.9 | 17.2 | 14.0 |
| `s8_mem` | 95.0 | 91.3 | 105.1 | 97.1 | 92.0 |
| `s8_mixmem` | 88.8 | 88.6 | 87.2 | 98.6 | 98.1 |

Como estão, os `s8` não servem com muito escorregamento. A bb8 reiniciou sozinha às 12:22 (`last`: crash), com o `s8_base` perto da it 350; a avaliação
do `s8_mixmem_big` e do `s8_base` prevista na fila não rodou.

**Problema 1, bug nos treinos com memória.** O `--long` guardava as entradas em `float16`, mas o aluno dirigia com `float32`. A gravidade em z
tem desvio de ~5e-6 m/s² na simulação e o arredondamento é de 0.0025 (~500 desvios): a entrada era uma no treino e outra ao dirigir. Sinal que
passou despercebido: erro de treino 0.02 e erro dirigindo (`act_gap`) 0.6–0.8. Arredondando a entrada também na avaliação (160 robôs cada):

| aluno | nominal, como estava | nominal, corrigido | all_bad, corrigido |
|---|---:|---:|---:|
| `s8_mem` | 95.2 | 51.9 | 56.4 |
| `s8_mixmem` | 88.8 | 50.1 | 50.8 |
| `s8_mixmem_big` | – | 52.6 | 52.3 |
| `s8_mix` (sem bug) | 59.2 | – | 56.6 |
| `s8_base` it300 (sem bug) | 37.2 | – | 38.6 |

O `s8_mixmem` corrigido quase não muda entre odometria boa e ruim e segura a direção melhor que o `s8_mix` (2.1° contra 7.6° na média nominal). O que
sobra de erro é quase todo strafe com muito escorregamento (~122 cm). Os treinos também foram conduzidos com o bug, então isto não é o limite do método.

**Problema 2, escorregamento igual para todos os robôs do lote.** O coeficiente de rolagem era global, então cada lote via quase um só valor.
Erro de strafe depois de 5 s (`slip_sweep.py`, novo, média esquerda/direita, cm):

| rolagem | 1e-4 | 5e-4 | 2e-3 | 3.5e-3 | 5e-3 | 7e-3 |
|---|---:|---:|---:|---:|---:|---:|
| IK puro | 19 | 21 | 38 | 60 | 80 | 100 |
| professor v4 | 23 | 23 | 18 | 11 | **4.5** | 46 |
| professor v6 | 2.4 | 2.2 | 1.2 | 7.9 | **23** | 53 |

* **Correção importante:** o v4 não se adapta ao escorregamento. Ele aprendeu uma compensação média que acerta em 5e-3, o único valor usado nas
  avaliações até ontem. Os resultados do v4, do `s7v2` e do `tfh32` (e a comparação com o PID no `odom_stress2`) valem **só** para esse ponto.
* O v6 se adapta de 1e-4 a 3.5e-3 e falha de 5e-3 para cima. A conferência automática da noite só barrava o v6 por roda boa, por isso deixou passar.
* Limite físico: com 5e-3, 0.3 m/s de strafe pede ~5 rad/s a mais por roda (há 10). Com 1e-2, nem 10 bastam (0.24 m/s). A faixa de treino agora vai
  até 7e-3 (0.33 m/s no máximo).
* Solução: `--rolling-per-env`. O piso leva o coeficiente e o multiplicador de atrito por robô faz a variação. Com o mesmo coeficiente, os dois
  caminhos concordam (IK, strafe 5 s, rolagem 1e-2 / 5e-3 / 2e-3: global 118.1 / 80.3 / 38.3 cm, por robô 117.1 / 79.7 / 38.4; abaixo de 2e-3 não conferido).

**Problema 3, inclinação (risco no robô real).** Com 1° a mais na leitura da IMU (gravidade e aceleração), o `s7v2` vai de 15.5 para **44.5** (nominal) e de 25.4
para 52.9 (all_bad). A causa provável é a mesma normalização: na simulação o piso e a IMU são perfeitamente nivelados. Não levar `s7v2` ao robô sem zerar a
inclinação medida em repouso. O `tfh32` não foi testado, mas treinou nas mesmas condições.

**Mudanças:** desvio mínimo de 0.05 no normalizador do aluno (`--std-floor`; checkpoints antigos ficam iguais), `--tilt` (até 2° de montagem
da IMU e até 2° de piso por episódio, só nos sensores do aluno), nível `tilt` na avaliação (1° + 1°), gravação atômica de checkpoint.

**Fila nova** (bb8, `/draft-nvme/alls/run_s9.sh`, log `adapt/s9.log`, lançada 13:37; rodar de novo retoma de onde parou): professor v7 = v6 it600 + 400
iterações com um escorregamento por robô → `slip_sweep.py` escolhe a melhor versão e **para tudo** se o pior strafe até 5e-3 passar de 15 cm →
`s9_mixmem`, `s9_mix`, avaliação → `s9_mixmem_big`, `s9_mem`, `s9_base`, avaliação.

**Consequência para o PID forte:** ajustar e avaliar em vários escorregamentos, não só em 5e-3.

### 2026-12-12 tarde: controladores clássicos fortes (`classical.py`)
Três controladores, um único conjunto de ganhos cada, para todas as rodas e odometrias:

| nome | o que é |
|---|---|
| `pid` | o PID antigo em cascata, só reajustado |
| `pidff` (PID forte) | direção pela IMU com correção lenta do GICP, rejeição de saltos, posição por odometria de rodas quando o GICP some, compensação **fixa** do escorregamento, observador da perturbação de giro |
| `kf` (adaptativo) | `pidff` + filtro de Kalman que estima o escorregamento em x e y durante o movimento |

* Com a velocidade das rodas conhecida, o modelo do `kf` é linear (posição e eficiência da roda), então o filtro é exato fora o atraso. Leituras atrasadas são
  comparadas com a estimativa do instante em que foram tiradas (no robô: carimbo de tempo). `pidff` e `kf` desconfiam mais da odometria quando ela surpreende muito.
* Ajuste: busca por entropia cruzada, 12 gerações × 128 ganhos, 8192 robôs, rolagem 1e-4 a 7e-3 por robô e odometria `mix`, como no treino dos
  alunos. Robôs novos na escolha final e no número reportado. Usa os mesmos 9 cenários da avaliação (os alunos treinam com comandos
  aleatórios) e recebe o atraso exato da odometria (os alunos não): as duas coisas favorecem o lado clássico.

**Conferência antes do ajuste** (valores iniciais escolhidos à mão, 256 robôs, 5 s, 5 comandos; não comparar com as tabelas de 10 s). Strafe, cm / graus:

| rolagem, odometria | `pid` | `pidff` | `kf` |
|---|---:|---:|---:|
| 5e-3, ideal | 6.4 / 1.4 | 3.2 / 0.5 | **1.3** / 0.5 |
| 5e-3, `gicp_v2` | 7.6 / 2.7 | 5.6 / 0.6 | **4.5** / 0.6 |
| 5e-3, `all_bad` | 17.9 / 10.4 | **14.6** / 0.5 | 15.5 / 0.6 |
| 5e-3, sem odometria | 70.5 / 0.6 | 27.6 / 0.4 | 27.6 / 0.4 |
| 5e-4, `gicp_v2` | 4.0 / 1.7 | 9.4 / 0.2 | **3.9** / 0.2 |
| 5e-4, `all_bad` | 17.1 / 10.0 | 22.5 / 0.2 | **15.9** / 0.2 |
| 5e-4, sem odometria | **8.0** / 0.1 | 66.8 / 0.1 | 66.8 / 0.1 |

* O `kf` acerta o escorregamento (eficiência estimada 0.52 e 0.92, real 0.52 e 0.92 com odometria ideal).
* Sem odometria o escorregamento não é observável por ele, e a compensação fixa atrapalha nas rodas boas. É onde um aluno ainda pode ganhar, se
  conseguir inferir a roda pela IMU e pelos encoders.
* Com odometria boa, a referência clássica ficou bem mais forte que a usada até aqui. O aluno precisa vencer esta, não a antiga.

**Fila** (bb8, `run_s9v2.sh`, log `adapt/s9v2.log`): assume depois da checagem do professor v7, ajusta os três controladores, depois segue com os alunos. A avaliação
`eval_s9` põe alunos e controladores nos mesmos 10 níveis, com `mid_slip` (2e-3) novo.

### 2026-12-12 14:50: professor v7 passa na conferência de escorregamento
`runs/slip_t7.txt` (bb8, ~170 robôs por controlador, 5 s). Strafe, média esquerda/direita, cm:

| rolagem | IK puro | v4 | v6 | v7 it800 | **v7 it900** | v7 it1000 |
|---|---:|---:|---:|---:|---:|---:|
| 1e-4 | 18.7 | 23.2 | 2.4 | 2.0 | **1.8** | 2.0 |
| 5e-4 | 20.5 | 22.8 | 2.2 | 1.9 | **1.6** | 1.8 |
| 2e-3 | 38.1 | 18.4 | 1.1 | 1.8 | **1.7** | 1.9 |
| 3.5e-3 | 60.4 | 11.2 | 7.8 | 2.4 | **2.4** | 2.7 |
| 5e-3 | 80.4 | 4.6 | 23.1 | 6.0 | **5.4** | 5.2 |

* Um só professor cobre toda a faixa, com direção até 0.5° no strafe. O escorregamento por robô no treino resolveu a falha do v6 em 5e-3.
* Média em todos os comandos e rolagens: v7 2.5 cm, v6 4.7, v4 10.0, IK 26.7. Os alunos usam o it900 (empate com o it1000 na média).
* it800 a it1000 quase iguais: mais iterações não devem render muito. O desvio do ruído de exploração subiu de 0.37 para 0.71 sem mudar a recompensa; não
  afeta os alunos, que copiam a ação média, mas a suavidade dessa ação ainda não foi medida.
* O professor usa informação que o robô não tem: este é o teto dos alunos, não o resultado deles.

### 2026-12-13 madrugada: controladores ajustados, alunos `s9` e por que eles não usam a odometria
**Ajuste dos controladores** (`runs/classical/*.txt`, robôs novos, escorregamento e odometria variados): J 47.8 `pid`, 18.7 `pidff`, **15.6** `kf`.

**Avaliação `eval_s9`** (`runs/eval_s9.txt`, bb8, 256 robôs por controlador, 9 cenários de 10 s, 2 ms). Custo J:

| nível | IK | professor v7 | `s7v2` | `pid` | `pidff` | `kf` | `s9_mixmem` | `s9_mix` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| nominal | 90.1 | 6.1 | 15.7 | 19.0 | 8.9 | **7.9** | 26.8 | 29.3 |
| all_bad | 90.1 | 6.0 | 24.8 | 57.2 | 22.0 | **19.5** | 26.7 | 31.2 |
| blind | 90.1 | 6.1 | 29.4 | 60.3 | 38.8 | 41.4 | **26.6** | 35.5 |
| switch | 90.1 | 6.1 | 18.0 | 25.0 | 12.0 | **10.2** | 26.8 | 30.2 |
| yaw_scale | 90.1 | 6.0 | **19.1** | 104.9 | 44.4 | 33.0 | 27.0 | 32.1 |
| moving_obj | 90.1 | 6.0 | **19.5** | 70.4 | 40.7 | 35.6 | 26.8 | 30.2 |
| tilt | 90.1 | 6.0 | 67.2 | 18.8 | 8.6 | **8.0** | 26.8 | 29.5 |
| mid_slip | 50.6 | 2.3 | 44.7 | 10.4 | **6.4** | 6.5 | 14.4 | 15.7 |
| low_slip | 31.8 | 2.1 | 62.8 | 10.0 | 6.8 | **6.3** | 10.8 | 15.0 |
| low_slip_bad | 31.8 | 2.1 | 78.1 | 54.1 | 19.8 | 18.2 | **10.9** | 17.9 |
| média simples | 64.7 | 4.8 | 37.9 | 43.0 | 20.8 | **18.7** | 22.4 | 26.7 |

* Melhor controlador disponível: `kf`. O `s9_mixmem` ganha dele em 4 de 10 níveis, todos com a odometria falhando. A média depende de quais níveis
  entram, e há um só treino por aluno. O `kf` foi ajustado nos mesmos cenários e conhece o atraso exato da odometria.
* `s9` corrige as falhas anteriores: não quebra com roda boa nem com 1° de inclinação.
* `s9_mixmem` tem J ≈ 26.7 em todos os níveis com rolagem 5e-3, com ou sem odometria: ele anda por estimativa e não usa o GICP. Strafe de 10 s: 54 cm (`kf` 8).

**Causa** (`gain_probe.py` e `clip_probe.py`, na bb8, ~25–32 robôs por caso). A referência salta 20 cm para o lado; erro lateral 5 s depois, cm:

| caso | professor v7 | `s9_mixmem` | `s9_mixmem_big` |
|---|---:|---:|---:|
| parado, 5e-4 | 19.9 | 21.5 | 20.7 |
| parado, 5e-3 | 18.6 | 21.7 | 19.7 |
| frente, 5e-4 | 19.2 | 19.2 | 23.1 |
| frente, 5e-3 | 17.2 | 20.4 | 22.5 |

* **O professor não volta de longe.** A recompensa de posição é exp(-e²/(5 cm)²): a 20 cm vale ~1e-7. O treino também nunca punha o robô longe da
  referência. Ele vai bem porque evita o erro, conhecendo o escorregamento. O aluno não o conhece, acumula erro e recebe rótulos que não mandam voltar.
* No aluno, mudar o erro de posição da janela inteira em 10 cm muda a ação de strafe em até 0.1 rad/s (o professor, de 0 a -5 cm, muda ~1.5–5 rad/s). O aluno
  também ignora erros pequenos, onde o rótulo reage; isso ainda não está explicado separadamente.
* A conferência do professor (`slip_sweep.py`) não via isso, porque só media o erro a partir de um início perfeito.
* **Tentativa barata, insuficiente:** limitar a 3, 5, 7 ou 10 cm o erro mostrado ao professor. Com 5–7 cm ele volta a ~1–2 cm/s (restam 9–18 cm após 5 s; em strafe com 5e-3, não volta).

**Mudanças:** recompensa `position_far` = -|e| e saltos da referência de até 30 cm no treino (`--ref-jump`), `--pos-err-max` também no professor, `--label-clip` no aluno
(erro máximo mostrado no rótulo), `slip_sweep.py` com salto de 20 cm, `odom_stress.py --seed-base` para a conferência final com sorteios novos.

**Fila nova** (bb8, `/draft-nvme/alls/run_s10.sh`, log `adapt/s10.log`, lançada 01:21): professor v8 = v7 it900 + 600 iterações com peso 5 em `position_far` → exige pior strafe < 15 cm
e erro médio < 10 cm 3 s após o salto → `s10_mixmem` e avaliação contra o `kf` → `s10_big` e avaliação com sorteios novos. `s9_mem` parou na it 209 e
`s9_base` não rodou: teriam o mesmo defeito.

### 2026-12-13 noite: professores `v8` e `v9`, aluno `s11`, ajuste por reforço e estado do Kalman na entrada
**Professores** (`slip_sweep.py`; erro médio / pior strafe / erro após salto de 20 cm, cm; variação do comando das rodas por passo de 20 ms, rad/s):

| | média | pior strafe | após o salto | variação por passo |
|---|---:|---:|---:|---:|
| v8 it1100 | 1.6 | 3.7 | 2.4 | 10.2 |
| **v9 it1200** (em uso) | **1.4** | **3.2** | **1.5** | 2.6 |
| v9 it1250 | 1.7 | 3.8 | 1.9 | **2.4** |

* v8 = v7 + `position_far` (peso 5) + saltos da referência em 50% dos casos, erro de até 1 m. Corrige o defeito: agora ele volta dos 20 cm.
* v8, v7 e os alunos `s9` mudam o comando das rodas em ~8–10 rad/s a cada 20 ms, brusco demais para o robô real. v9 = v8 + `action_rate` -0.3: 4x mais suave,
  sem perder precisão.

**Aluno `s11_mixmem`** (imitação do v9, `--label-clip 1.0`, `--ref-jump 0.3`, it100), mesma conferência, com a odometria ruim do treino:

| | média | pior strafe | após o salto | variação por passo |
|---|---:|---:|---:|---:|
| `s9_mixmem` | **4.8** | **13.4** | 21.8 | 7.95 |
| `s11_mixmem` | 7.0 | 20.5 | **17.0** | **2.51** |

* Começa a usar a odometria: parado, o salto de 20 cm cai para 10 cm. Mas anda pior que o `s9` e a perda parou em 0.22.
* Hipótese: o professor reage ao estado exato, que o aluno não consegue deduzir dos sensores, então a imitação tem um piso.

**Dois remédios:**
1. `finetune_student.py`: depois da imitação, PPO com os sensores do próprio aluno e crítico privilegiado (iniciado do crítico do v9).
   `s12_ft`, partindo do `s11`: erro no treino 11.8 → 10.5 cm da it 40 à 120. Melhora, mas devagar; parado na it 127.
2. `--kf`: o estado do filtro de Kalman do controlador `kf` entra no aluno (16 números: erro estimado, eficiência do escorregamento, incertezas, surpresas, ação do
   controlador). **Vira um híbrido**, e assim deve ser descrito no artigo: aprendizado sobre um estimador clássico, não rede pura. Como o `kf`, ele conhece o
   atraso exato da odometria (no robô, o carimbo de tempo das mensagens).
   * `test_kf_feats.py` (bb8): o filtro embutido reproduz o controlador; strafe de 10 s: 5.90 cm avulso, 5.92 e 5.12 cm embutido (erro padrão 0.30).
   * Treina sem saltos da referência, porque o filtro não os enxerga.

**`s13`** = imitação com o estado do filtro. Na it 60: perda 0.154 e diferença de ação 0.282, contra 0.228 e 0.414 do `s11`; na it 129, 0.142 e 0.260.
**`s13_ft`** = `s13` + PPO. Erro no treino 7.7 → 6.7 cm da it 40 à 120. Não é comparação direta com o `s12_ft`, que treinou com saltos da referência.

**Fila** (bb8, `run_s13.sh`, log `adapt/s13.log`): `s13_ft` até 420 iterações → `eval_s13` com `kf`, `pidff`, `s13_ft`, `s13` e `s12_ft` nos 10 níveis, sorteios novos (base 11).

### 2026-12-13 manhã: `eval_s13`, aluno de rede pura empata com o Kalman na média
`runs/eval_s13.txt` (bb8, mesmo protocolo do `eval_s9`, sorteios novos, base 11). `s12_ft` = imitação (`s11`) + 128 iterações de PPO, sem o filtro;
`s13` = imitação com o estado do filtro; `s13_ft` = `s13` + 420 iterações de PPO. Custo J:

| nível | professor v9 | `pidff` | `kf` | `s13` | `s13_ft` | `s12_ft` |
|---|---:|---:|---:|---:|---:|---:|
| nominal | 3.7 | 8.9 | **8.0** | 24.1 | 20.6 | 14.6 |
| all_bad | 3.7 | 22.3 | **19.9** | 25.8 | 24.5 | 20.7 |
| blind | 3.7 | 39.0 | 41.3 | 24.8 | **24.0** | 28.6 |
| switch | 3.7 | 11.9 | **10.2** | 24.3 | 21.5 | 16.7 |
| yaw_scale | 3.7 | 44.3 | 33.1 | 24.0 | 21.8 | **15.8** |
| moving_obj | 3.8 | 40.7 | 36.1 | 26.6 | **22.8** | 27.7 |
| tilt | 3.7 | 8.9 | **7.6** | 24.3 | 20.4 | 14.5 |
| mid_slip | 2.4 | **6.5** | 6.7 | 16.4 | 12.1 | 14.4 |
| low_slip | 2.4 | 6.9 | **6.4** | 11.7 | 8.2 | 11.8 |
| low_slip_bad | 2.4 | 19.5 | 18.2 | 13.6 | **9.4** | 15.2 |
| média simples | 3.3 | 20.9 | 18.8 | 21.6 | 18.5 | **18.0** |

* **Empate na média, não vitória:** `s12_ft` 18.0, `s13_ft` 18.5, `kf` 18.8. Um só treino por aluno, e a média depende dos níveis escolhidos.
* Os dois alunos ajustados ganham do `kf` em 4 de 10 níveis (blind, yaw_scale, moving_obj, low_slip_bad) e perdem nos outros 6. Com odometria boa o `kf`
  erra quase metade (nominal 8.0 contra 14.6).
* O `s12_ft` usa a odometria: strafe de 10 s, 20 cm no nominal e 63 cm sem odometria. O `s13_ft` quase não usa: 43.6 e 43.5 cm.
* O PPO melhora a imitação: `s13` → `s13_ft`, 21.6 → 18.5. Para o `s12` o ganho ainda não foi medido, porque o `s11` não entrou na avaliação.
* Receber o estado do filtro não bastou. Hipótese para o `s13_ft` ignorar a odometria: treinou sem saltos da referência, enquanto `s11`/`s12` os tiveram.
  Não está isolada: entre `s12_ft` e `s13_ft` mudam a entrada do filtro, os saltos e o número de iterações.

**Fila** (bb8, `run_s12c.sh`, log `adapt/s12c.log`): `s12_ft` segue da it 127, onde ainda melhorava, até a 600 → `eval_s12c` com `kf`, it 600 e it 127, sorteios novos (base 17).
Se ganhar, repetir o treino com outra semente antes de afirmar vitória.

### 2026-12-13 tarde: `s12_ft` até 600 iterações e aluno residual sobre o Kalman (`s14`)
`runs/eval_s12c.txt` (bb8, mesmo protocolo, sorteios novos, base 17). Custo J:

| nível | `kf` | `s12_ft` it127 | `s12_ft` it600 |
|---|---:|---:|---:|
| nominal | **7.8** | 14.6 | 15.2 |
| all_bad | **19.7** | 20.4 | 23.3 |
| blind | 41.4 | 28.2 | **26.4** |
| switch | **10.1** | 16.6 | 16.8 |
| yaw_scale | 32.6 | **15.8** | **15.8** |
| moving_obj | 35.9 | 28.1 | **26.4** |
| tilt | **8.0** | 14.6 | 15.4 |
| mid_slip | **6.5** | 14.3 | 13.0 |
| low_slip | **6.3** | 11.8 | 10.7 |
| low_slip_bad | 18.3 | 15.1 | **12.8** |
| média simples | 18.7 | 18.0 | **17.6** |

* Na média o `s12_ft` (rede pura) fica 6% abaixo do `kf`, mas ganha só em 4 de 10 níveis, os de odometria ruim ou ausente. Um só treino: ainda não é
  uma vitória para o artigo. Os valores da it 127 repetem os do `eval_s13` (diferença de até 0.4), então o sorteio dos robôs pesa pouco.
* De 127 para 600 iterações a média quase não muda (18.0 → 17.6): mais do mesmo treino não resolve. O comando fica mais suave (2.2 → 0.9 rad/s por passo).
* O que falta com odometria boa é sobretudo o strafe: nominal, 10 s, 25 cm contra 8 do `kf`; para a frente, 9 contra 5.

**`s14` = resíduo sobre o Kalman** (`finetune_student.py --residual`): ação = ação do `kf` + correção da rede. A rede parte do `s13`, com a última camada zerada,
então começa idêntica ao `kf` (conferido na bb8: diferença máxima 0.0 antes do primeiro passo do PPO). O PPO só precisa aprender onde o `kf` erra. É um **híbrido**,
e o artigo deve compará-lo ao `kf` e ao `s12` (rede pura) separadamente. Nada garante que ele não piore nos níveis em que o `kf` é bom: isso é o que a avaliação mede.

**Fila** (bb8, `run_s14.sh`, log `adapt/s14.log`): `s14_res`, 500 iterações → `eval_s14` com `kf`, `s14` e `s12`, sorteios novos (base 23).

### 2026-12-13 noite: `s14` não vence, e a causa é a vibração do simulador
**`eval_s14`** (`runs/eval_s14.txt`, bb8, mesmo protocolo, base 23). Custo J e, entre parênteses, erro de strafe em 10 s, cm:

| nível | `kf` | `s14` (resíduo sobre o `kf`) | `s12_ft` (rede pura) |
|---|---:|---:|---:|
| nominal | **7.9** (8) | 21.7 (44) | 15.2 (26) |
| all_bad | **19.9** (30) | 27.0 (54) | 23.3 (43) |
| blind | 41.4 (110) | 34.1 (80) | **26.2** (56) |
| switch | **10.2** (12) | 22.4 (46) | 16.7 (28) |
| yaw_scale | 32.6 (8) | 23.0 (44) | **15.8** (25) |
| moving_obj | 35.9 (44) | 26.3 (50) | **26.0** (37) |
| tilt | **7.7** (8) | 21.9 (44) | 15.4 (26) |
| mid_slip | **6.7** (6) | 9.7 (14) | 13.1 (22) |
| low_slip | 6.5 (5) | **6.1** (5) | 10.8 (16) |
| low_slip_bad | 18.4 (24) | **9.4** (8) | 12.9 (19) |
| média simples | 18.7 | 20.2 | **17.5** |

O `s14` partiu do `kf` (8 cm de strafe) e o treino o levou a 44 cm enquanto a recompensa subia: treino e avaliação discordam.

**Diagnóstico 1** (`train_gap.py`, `runs/train_gap.txt` e `train_gap2.txt`, bb8, 2048 robôs divididos entre 5 controladores). Strafe de 10 s, rolagem 5e-3, odometria nominal, erro final em cm:

| passo da física / escorregamento | professor v9 | `kf` | `s14` | `s13_ft` | `s12_ft` |
|---|---:|---:|---:|---:|---:|
| 5 ms, por robô (treino) | 3.6 | 7.5 | 10.3 | 15.3 | 14.9 |
| 5 ms, global | 3.1 | 6.7 | 13.1 | 17.1 | 16.4 |
| 2 ms, por robô | 5.7 | 9.5 | 44.1 | 42.3 | 18.6 |
| 2 ms, global (avaliação) | 4.8 | 7.9 | 52.5 | 48.1 | 21.2 |

* **O passo da física explica quase toda a perda do `s14` e do `s13_ft`.** O modelo de escorregamento pesa pouco, e o `kf` e o professor quase não sentem.
* Nas condições do treino o `s14` é melhor que o `kf`: recompensa 2.53 contra 2.11 por segundo, erro médio 4.6 contra 7.3 cm.
* Efeito menor, dos comandos: no treino eles mudam a cada 3 s, com velocidade sorteada. Em strafe de 10 s a 0.3 m/s, ainda a 5 ms, o `s14` termina com 14.9 cm e o `kf` com 10.1.

**Diagnóstico 2** (`dt_probe.py`, `runs/dt_probe.txt`). Desvio no tempo de cada sensor no strafe com 5e-3: giroscópio x 0.47 rad/s a 5 ms e 0.22 a 2 ms; y 0.26 e 0.16;
aceleração z 4.1 e 2.4 m/s²; rodas 1.5 e 1.3 rad/s. Erro final trocando um grupo de sensores pelo valor ideal, a 5 ms, cm:

| | sem troca | aceleração | giroscópio x/y | gravidade | rodas |
|---|---:|---:|---:|---:|---:|
| `s14` | 10.1 | 10.8 | **56.5** | 10.8 | 11.7 |
| `s13_ft` | 15.5 | 20.4 | **59.4** | 15.1 | 15.1 |
| `s12_ft` | 15.1 | 15.4 | **31.3** | 15.4 | 9.1 |

* **Os alunos leem o escorregamento na vibração do chassi (giroscópio x/y).** A 2 ms ela cai à metade, e eles compensam de menos. É um atalho do simulador: a vibração
  real não foi calibrada, então não há motivo para esperar que funcione no robô.
* **Corrige conclusões anteriores de hoje:** o `s13_ft` errar ~44 cm com e sem odometria foi atribuído à falta de saltos da referência. A vibração explica a maior parte.
  Os resultados anteriores dos alunos (`s9`–`s13`) também carregam essa perda, em tamanho não medido para o `s9` e o `s11`.

**Mudanças:** `--drop-vibration` (o aluno não vê giroscópio x/y, acelerômetro nem gravidade), `--gz-noise` (ruído extra de até 0.1 rad/s no giroscópio z, sorteado por episódio),
`--cmd-hold` e `--cmd-full` (comandos mais longos e mais rápidos no treino, mais próximos dos da avaliação, nos quais o `kf` já era ajustado). A avaliação continua a 2 ms, física que o treino não vê.

**Fila** (bb8, `run_s15.sh`, log `adapt/s15.log`): `s15_res` = `s14` com essas mudanças → `s16` = rede pura com essas mudanças (imitação → PPO) → `eval_s15` contra o `kf`, base 29.
As duas mudanças entram juntas; `train_gap.py` a 5 e 2 ms mostra o efeito da vibração em separado.

### 2026-12-13 noite: preparação para medir as rodas antigas no OptiTrack
Plano do operador para 14/12: OptiTrack com o robô antigo e as **rodas impressas antigas**, que escorregam mais. Linha do artigo reforçada: roda barata + controle avançado.
* **Raio das rodas antigas: 5 cm** (confirmado pelo operador; é o valor do firmware `legacy/main`). Os scripts estavam fixos em 6 cm, das comerciais. Agora há `--radius` em
  `client.py` e `run_trials.py`, gravado em cada ensaio e usado pelo `analyze.py`. Conferir no chão: uma volta da roda = 31.4 cm.
* **Firmware `wifi_test` 1.3** (compila; ainda **não** testado no sensor): BNO086 no I2C do multiplexador dos encoders (SDA 21, SCL 5), giroscópio e aceleração a 200 Hz e
  orientação a 100 Hz, enviados por UDP. `run_trials.py --imu` grava `imu.csv`.
* Sem encoders: o comando vem da contagem de passos e o movimento real vem do OptiTrack. O que fica invisível é passo perdido e acoplador patinando: conferir os acopladores.
* Teste de mesa na bb8 (`fake_lab.py --radius 0.05`, plano `smoke`, com IMU falsa): eficiências simuladas 0.98 / 0.85 / 0.93 recuperadas como 0.980 / 0.850 / 0.930.
* Uso para a simulação: escorregamento por eixo e velocidade (hoje não calibrado) e a vibração real do giroscópio x/y, que os alunos `s9`–`s14` usavam como atalho.

### 2026-12-13 20:20: `s15` (correção sobre o `kf`, sem ver a vibração), checagem de treino contra avaliação
`runs/s15_res`, 500 iterações. No treino o erro médio foi de 9.5 cm (it 50) a 6.8 (it 499) e a recompensa de 1.91 a 2.32 por segundo. `train_gap.py --cases 4,5` (bb8), escorregamento por robô,
odometria nominal, strafe de 10 s. Erro final, e erro médio entre parênteses, em cm:

| caso | passo | `kf` | `s15` | `s14` |
|---|---|---:|---:|---:|
| rolagem sorteada | 5 ms | **10.4** (7.3) | 12.7 (8.4) | 14.2 (8.5) |
| rolagem sorteada | 2 ms | **12.3** (8.4) | 15.2 (9.9) | 27.8 (16.6) |
| rolagem 5e-3 | 5 ms | **6.7** (5.6) | 6.9 (5.9) | 10.5 (7.6) |
| rolagem 5e-3 | 2 ms | **8.3** (6.8) | 9.5 (8.1) | 44.8 (26.0) |

* **A perda grande ao mudar o passo da física sumiu:** de 5 para 2 ms o `s15` piora 2.6 cm com 5e-3, contra 34.3 do `s14` e 1.6 do `kf`. É coerente com o diagnóstico da vibração, mas
  o `s15` também mudou os comandos e o ruído do giroscópio z, então a causa não está isolada.
* **O `s15` não ganha do `kf` em nenhum dos quatro casos**; em 5e-3 a 5 ms praticamente empata. Parte da vantagem que o `s14` tinha no treino vinha do atalho.
* Só cobre strafe com odometria nominal, onde o `kf` é mais forte. Odometria ruim fica para o `eval_s15` (base 29), que decide. Uma semente de treino.

**Fila da madrugada de 14/12** (bb8, `run_seeds.sh`, log `adapt/seeds.log`, começa após o `eval_s15`): `s15` com as sementes de treino 2 e 3 (`runs/s15_res_seed2`, `_seed3`; o original usou a 1),
mesma receita, e depois `eval_seeds` (`kf` e as três sementes, sorteios novos, base 31). Mede quanto o resultado varia entre treinos, ganhe ou perca do `kf`.

### 2026-12-14: correção sobre o `kf` ganha do `kf` na média, nas três sementes de treino
**Protocolo** (bb8, `odom_stress.py --policies-only`, 2048 robôs, física a 2 ms, 10 níveis). `eval_s15`: base 29. `eval_seeds`: base 31, sorteios novos, depois de escolhida a receita.
As três sementes usam a mesma receita, sem seleção de checkpoint (última iteração). Nenhuma queda. Custo J e, entre parênteses, erro de strafe em cm, base 31:

| nível | `kf` | `s15` semente 1 | semente 2 | semente 3 |
|---|---:|---:|---:|---:|
| nominal | **7.8** (8) | 9.5 (13) | 9.1 (14) | 9.3 (16) |
| all_bad | 20.0 (29) | 17.4 (30) | **17.1** (30) | 17.6 (34) |
| blind | 41.2 (111) | 29.2 (69) | 30.4 (70) | **28.4** (68) |
| switch | **9.8** (11) | 11.1 (16) | 10.6 (17) | 10.9 (19) |
| yaw_scale | 32.6 (8) | 10.8 (13) | **10.6** (14) | 10.7 (16) |
| moving_obj | 35.6 (43) | **21.3** (36) | 21.4 (36) | 21.4 (37) |
| tilt | **7.7** (8) | 9.5 (13) | 9.1 (13) | 9.2 (15) |
| mid_slip | 6.5 (5) | 6.0 (7) | 5.6 (7) | **5.4** (6) |
| low_slip | 6.3 (5) | 5.4 (5) | **4.8** (4) | **4.8** (5) |
| low_slip_bad | 18.6 (25) | 10.5 (16) | **10.2** (15) | 10.5 (17) |
| média simples | 18.6 | 13.1 | 12.9 | **12.8** |

* **J médio ~31% menor que o do `kf`, com variação pequena entre sementes** (12.8 a 13.1). Na base 29: `kf` 18.7, `s15` 13.0.
* **Ganha em 7 dos 10 níveis e perde em 3** (nominal, switch, tilt), nas três sementes. Com escorregamento alto e odometria boa o `kf` segue melhor: strafe de 8 contra 13 a 16 cm.
* Sem `yaw_scale` e `moving_obj`, os níveis de maior ganho junto com `blind`, a média ainda é 14.7 contra 12.0 a 12.3 (~17% menor).
* **Ressalvas:** só simulação, com escorregamento não calibrado; é um híbrido (correção sobre o `kf`), não uma rede pura; a média dá peso igual a níveis escolhidos por nós, e deve ser
  apresentada junto da tabela. O `kf` foi ajustado na mesma distribuição de odometria do treino dos alunos, que inclui erro de
  escala no yaw (30% dos casos), mas tem ganhos fixos e não estima essa escala: falta testar se um `kf` que a estime, ou confie mais no giroscópio, recupera o `yaw_scale`.

**`s16` (rede pura, mesmas mudanças), base 29:** J médio 15.7, contra 18.7 do `kf` e 13.0 do `s15`. Ganha em 4 níveis (blind, yaw_scale, moving_obj, low_slip_bad), empata em low_slip (6.5)
e perde nos outros 5; nominal 13.2 contra 7.9. Uma semente só. `train_gap.py`, strafe com 5e-3: 15.5 cm a 5 ms e 21.1 a 2 ms (`kf` 6.7 e 8.3).

### 2026-12-14 tarde, lab: GPIO 21 (SDA) da ESP32 queimado
* Firmware `wifi_test` 1.3 gravado na placa (estava com o 1.1). Motores desligados na inicialização; nada foi movido.
* O multiplexador dos encoders não responde. Teste dos pinos, 4 repetições iguais: o **GPIO 21 não vai a nível baixo como saída** (lê 1 com L), enquanto 16, 4 e 15 funcionam
  com o mesmo código. O SCL (GPIO 5) desce normalmente e tem pull-up externo. Não dá para saber se o multiplexador em si está bom. Causa desconhecida.
* Solução: SDA no **GPIO 16** (livre, testado sem carga). O firmware procura nos dois pinos e informa o estado dos fios. BNO086 ainda não testada.
* O multiplexador fica (decisão do operador): o firmware agora procura a BNO086 direto no barramento e nos 8 canais do PCA9548A. Compila; falta testar com o SDA no 16.

### 2026-12-14 tarde, lab: OptiTrack chegando no note
* Motive 1.10 (NatNet 2.10), unicast, eixo Y para cima, 4 câmeras, recalibrado hoje (resultado da calibração não anotado; teste de 1 m pendente).
* O cliente parava após ~5 s: em unicast o Motive exige sinal periódico, e o NatNet 2.x não informa o modo, então `natnet.py` não o enviava. Corrigido.
* Teste de 25 s pela rede cabeada do lab: 1521 quadros, 0 inválidos, 60.0 Hz, maior intervalo 17.8 ms. Corpo rígido ainda não criado.

### 2026-12-14 tarde, lab: multiplexador, motores e OptiTrack com o robô remontado (rodas antigas)
* SDA ressoldado no GPIO 16: o multiplexador (0x70) e os 4 encoders AS5600 (canais 0, 1, 4 e 5) respondem; 10 de 10 leituras iguais em 1 min. O firmware ainda não lê os ângulos. BNO086 não ligada.
* `motor_check.py` (um motor por vez, robô suspenso): as 4 rodas certas e no sentido certo, segundo o operador.
* Wi-Fi do lab, 50 PINGs por série, sem perdas: com a economia de energia do Wi-Fi da ESP32, mediana de 51 e 54 ms (máximo 152 e 191). Firmware 1.3.1 (`WiFi.setSleep(false)`), gravado por OTA: medianas
  de 26, 27 e 23 ms (máximo 75, 85 e 58). Robô no chão na segunda série de antes e nas três de depois.
* OptiTrack: corpo rígido 1 rastreado com o robô parado por 10 s; entre o começo e o fim, diferença de 0.01 mm em x e 0.005 grau em yaw; erro de ajuste ~0.1 mm. Marcadores a 7.6 cm de altura.
  Corpo rígido 2 é antigo, sem rastreio. Faltam: conferir que o corpo 1 acompanha o robô, o teste de 1 m, o diâmetro das rodas.

### 2026-12-14 tarde, lab: primeiro movimento medido com o OptiTrack (rodas antigas)
* Um único movimento para a frente a 0.15 m/s, 50 cm pedidos com raio suposto de 5.0 cm (`smoke_20261214_180250`). Sem perda de rastreio.
* Pelos passos dos motores: 50.2 cm. Pelo OptiTrack: **55.2 cm, 10% a mais**. Escorregamento costuma encurtar o percurso, então as hipóteses principais são raio real perto de 5.5 cm ou escala errada
  no OptiTrack. Falta medir o diâmetro da roda e uma distância conhecida.
* Desvio lateral 0.7 cm (inclui o alinhamento inicial, feito a olho) e yaw +0.24 grau. Um movimento só: não mede o drift.
* A frente do robô é o -Z do Motive (+y no nosso referencial). O corpo rígido está na parte da frente do robô e com orientação cerca de 118 graus defasada; as duas coisas saem na calibração.
* Segundo movimento, para trás, 50 cm a 0.15 m/s, agora com raio de 5.5 cm (`smoke_20261214_180438`): passos 50.1 cm, OptiTrack **49.9 cm** (-0.5%); lateral 0.5 cm, yaw +0.19 grau.
  Raio efetivo nos dois movimentos: 5.50 e 5.47 cm. Coerente com roda de 11 cm, mas **não separa** raio de escala do OptiTrack: um erro de escala de 10% daria o mesmo resultado. Falta medir com régua ou trena.
  O operador não viu nenhuma roda escorregar.
* `run_trials.py --rb-yaw-deg` (aqui -117.6): a checagem de área antes de cada movimento usava o yaw do corpo rígido como frente do robô e recusou um movimento válido; nada foi movido nessa tentativa.

### 2026-12-14 tarde, lab: primeiro strafe medido e BNO086 no multiplexador
* Um strafe para a direita, 50 cm a 0.15 m/s, rodas antigas com raio de 5.5 cm (`smoke_20261214_180852`). Passos: 48.5 cm. Marcadores: 45.5 cm para a direita (**94%**), 0.6 cm para a frente, yaw **+0.77 grau**
  (anti-horário), ~1.7 grau/m. Os marcadores ficam à frente do centro, então parte do deslocamento deles vem do giro (milímetros aqui).
* É muito menos que o relatado antes com estas rodas (até 60 graus em 2 m). Uma amostra só, lenta e curta: não permite concluir que o drift sumiu. Próximo: 1 m a 0.3 m/s, com repetições.
* BNO086 responde no canal 6 (0x4B): giroscópio 200 Hz, acelerômetro 255 Hz, quaternion 100 Hz, sem perdas em 5 s. Ainda solta, então não foi gravada no teste.

### 2026-12-14 tarde, lab: strafe de 1.2 m a 0.35 m/s, rodas antigas
`run_trials.py --pair y,0.35,1.2` (opção nova), raio de 5.5 cm, uma vez para cada lado (`pair_20261214_181015`). Deslocamento dos marcadores, que ficam à frente do centro.

| sentido | passos [m] | OptiTrack [m] | razão | desvio para a frente | yaw | yaw por metro |
|---|---|---|---|---|---|---|
| esquerda | 1.199 | 1.116 | 93.1% | +2.1 cm | -0.62 grau | -0.6 |
| direita | 1.201 | 1.111 | 92.5% | +1.0 cm | +1.21 grau | +1.1 |

* Perda lateral de ~7%, parecida com a do strafe a 0.15 m/s (6%). **O drift de yaw grande relatado antes (até 60 graus em 2 m) não apareceu.** O yaw medido tem ruído de alguns décimos de grau, então
  valores desse tamanho pedem repetição.
* A rampa é suave (~0.14 m/s2): em 1.2 m ele fica a 0.35 m/s por menos de 1 s. O strafe bem mais rápido ainda não foi testado.
* Hipóteses para a diferença, nenhuma testada: posição da bateria (o relato era muito sensível ao centro de massa, e a simulação também é), velocidade e aceleração, piso, roletes.

### 2026-12-14 tarde, lab: base de comparação do strafe, 6 idas e voltas (rodas antigas, 1.2 m a 0.35 m/s)
Inclui a ida e volta anterior (`pair_20261214_181015`) e mais 5 (`_181446`, `_181512`, `_181521`), raio de 5.5 cm. Entre a primeira e as outras o robô foi empurrado à mão 29 cm para a frente. Média e desvio-padrão, n = 6 por sentido.

| sentido | OptiTrack / passos | desvio para a frente [cm] | yaw [graus] | yaw por metro |
|---|---|---|---|---|
| esquerda | 93.4 ± 0.2% | +2.7 ± 0.4 | **-1.46 ± 0.72** | -1.3 |
| direita | 92.7 ± 0.1% | +1.0 ± 1.2 | **+1.55 ± 0.57** | +1.4 |

* **O yaw depende do sentido**: horário nas 6 idas para a esquerda, anti-horário nas 6 para a direita. A frente fica para trás do movimento nos dois casos, coerente com mais arrasto nas rodas da frente
  (por exemplo, centro de massa à frente). É hipótese; o teste é deslocar a bateria e repetir.
* Na ida e volta os giros quase se cancelam. Nas três últimas o yaw ficou em torno de ±2 graus, maior que nas primeiras; causa não identificada.
* Continua muito abaixo do relatado antes (até 60 graus em 2 m). A perda lateral de ~7% é bem repetível (depende do raio, ainda sem medida com régua).
* Correção: o fechamento da primeira ida e volta foi de 1.9 cm (posição final menos inicial dos marcadores), igual aos ~2 cm vistos pelo operador.
* O erro de ajuste do corpo rígido sobe para 1.3 a 1.8 mm na ponta esquerda do percurso em várias paradas (0.4 a 0.7 mm na direita): rastreamento pior ali.
* Uma volta foi recusada pela checagem de área, com limites definidos justos demais; recentralizados dentro do campo.

## 2026-12-15 — Escopo do CROS 2027 e hipótese de firmware para o giro no strafe

### CROS 2027 (fontes oficiais: sbrobotica.org/cros2027 e /cros2027/call_for_papers.html, lidas em 2026-12-15)
- Brazilian Conference on Robotics, da SBRobotica. 3ª edição, São Paulo, 27–30/04/2027. Anais no IEEE Xplore. Os destaques podem ser convidados ao JIRS (South America Topical Collection).
- **Prazo oficial do manuscrito: 28/12/2026.** As páginas não anunciam nenhuma extensão. O prazo de 11/01/2027 anotado antes não aparece em nenhuma delas e precisa ser confirmado com a organização. Atualização no mesmo dia: segundo o orientador, que tem contato com os organizadores, o prazo será adiado para 11/01/2027. Esse continua sendo o prazo de trabalho, até sair o aviso oficial. Resultado em 23/02/2027 e camera-ready em 07/04/2027.
- Só existe full paper: **6 páginas no total**, incluindo as referências. Template IEEE, em inglês, **double-blind**. Submissão pelo CMT, numa trilha geral única.
- Sobreposição: preprints são permitidos. Paper com DOI conta como publicação arquivada. O CFP não trata de versão estendida de paper de conferência, então o trabalho do LARS 2026 deve ser citado (de forma anonimizada) e o CROS precisa trazer uma contribuição nova.
- O uso de IA generativa tem de ser declarado nos agradecimentos, citando o sistema e as seções afetadas.
- Exemplos de papers aceitos em 2026: RL com quadrúpede só em simulação, sim-to-real em estimação de contato e localização indoor com EKF. Taxa de aceitação e critérios de revisão não são publicados.
- Leitura: com 6 páginas, o artigo precisa de uma mensagem só. Qualquer resultado no robô real com OptiTrack é diferencial, mas há papers aceitos só com simulação.

### Hipótese: o firmware antigo causava o giro?
- O firmware do repo (`firmware/esp32_firmware`, ESP-IDF + micro-ROS) gera os pulsos com o **LEDC**, ou seja, em hardware. O jitter da CPU não muda o número de passos. Esse firmware troca a frequência com `ledc_set_freq` num laço de 50 Hz, não tem rampa limitada por roda e roda em **malha fechada** (IMU + Kalman).
- O firmware de teste atual (`wifi_test`, FastAccelStepper) usa rampa de 2,5 rad/s² e trabalhou em **malha aberta** no teste de 2026-12-14.
- Jitter de pulso, sozinho, não gera giro num motor de passo. Mecanismos que geram: perda de passo (rajadas e aceleração acima do limite), pulsos pausados quando o acesso à flash desliga a cache (ISR fora da IRAM, mesmo com núcleo dedicado), atualização das 4 rodas fora de sincronia e realimentação com um yaw ruim.
- Teste decisivo proposto: gravar o firmware antigo e repetir as mesmas 6 idas e voltas no OptiTrack (mesmas rodas, bateria e chão). Se der, separar também malha aberta de malha fechada.

### Firmware antigo de fato (Arduino, Zenoh + webserver): branches `legacy/main`, `feature/web-teleop-motor-test`, `fix/odom-imu-encoders`
- Os pulsos vêm da mesma **FastAccelStepper** do firmware de teste atual, ou seja, de hardware. O jitter de CPU causado por Zenoh/web não muda a contagem de passos, então a hipótese do jitter de pulso fica fraca.
- A diferença real é a **malha fechada ligada por padrão** (`RobotConfig.hpp`):
  - `enc_speed_fb`: PI de velocidade do corpo, que compara o comando com a velocidade medida pelos AS5600 e pode somar até ~40% ao comando;
  - `yaw_kalman` + `yaw_assist`: servo de heading pela IMU, com tolerância de 1,5°;
  - o laço roda no `loop()` do Arduino, no mesmo núcleo do web e do Wi-Fi.
- Toda essa malha lê o barramento I2C **com SDA no GPIO 21**, pino que se mostrou morto em 2026-12-14 (a SDA foi ressoldada no 16). Leituras ruins ou intermitentes de encoder ou IMU entram como correção de velocidade e podem gerar giro. Que a malha estivesse instável já aparece no histórico: um commit "stop the endless yaw correction".
- **Nova hipótese principal:** o giro grande vinha da realimentação com sensores ruins (encoder/IMU via I2C), e não do jitter nem só da mecânica. Não testado.
- Teste proposto: gravar `fix/odom-imu-encoders` com SDA=16 e repetir as idas e voltas no OptiTrack em três configurações:
  1. todas as malhas desligadas, que deve repetir a linha de base de hoje;
  2. só `enc_speed_fb`;
  3. só `yaw_assist`.
- Informação do operador: uma versão mínima, já perdida (um `main.cpp` de ~300 linhas que só recebia comandos por Zenoh e os aplicava de forma assíncrona, sem malha fechada, apenas mantendo a direção do vetor durante a aceleração), **também** apresentava o giro grande. Isso enfraquece a hipótese da malha fechada como causa única.
- Com o firmware em malha aberta, sobram como suspeitos as mudanças **físicas** feitas na remontagem de 2026-12-14:
  - o cabo novo soldado (um mau contato num fio de STEP ou de fase faz perder passo numa roda só);
  - o aperto de acopladores e parafusos de fixação das rodas (escorregamento no eixo);
  - os ajustes de corrente e micropasso dos drivers;
  - a carga da bateria e a posição do CG;
  - o chão.
- Também mudou a aceleração: a de hoje é suave (~0,14 m/s²), e a da versão mínima é desconhecida.
- Teste barato para separar as causas: ler os ângulos dos AS5600 no firmware de teste e comparar com os passos comandados, roda a roda. Isso detecta passo perdido e escorregamento no eixo sem precisar do OptiTrack.
- Correção do operador: nunca houve perda de passo, e cabos e drivers não foram mexidos na remontagem. A diferença conhecida passa a ser a **aceleração**: a versão mínima acelerava "o máximo que os motores aguentam", muito acima dos ~0,14 m/s² de hoje.
- **Hipótese principal revista:** o giro grande vinha de **escorregamento dos roletes no chão** sob aceleração alta. A roda gira o que foi comandado, mas o contato desliza, e com o CG deslocado a frente e a trás escorregam de forma diferente. Isso também explica por que o giro piorava em velocidade alta, era sensível ao CG e não aparecia andando para a frente. Não testado. Teste: repetir o strafe de 1,2 m com aceleração alta no OptiTrack.

### Ideia de escopo: recuperação de perturbações em terreno inconsistente (2026-12-15)
- Proposta do operador: provocar erros no teste (papel ou fita sob as rodas no meio do caminho, isto é, mudança brusca de aderência) e mostrar que a política se recupera sozinha. O argumento do paper fica: robôs holonômicos de baixo custo são limitados pelo controle e pelas rodas, e a política aumenta os casos de uso em pisos inconsistentes.
- Estado da simulação: o `holodex_env.py` sorteia o atrito (superfície × roda), a carga e o CG **uma vez por episódio**. Não existe mudança de atrito no meio do episódio (manchas), nem empurrão. Faltam os dois.
- Limite de observabilidade: o heading se recupera porque a IMU vê o yaw, mas o deslocamento lateral causado por escorregamento não aparece na odometria das rodas. Recuperar a **trajetória** exige um sensor externo (odometria por nuvem de pontos ou o próprio OptiTrack em malha). Só com IMU e rodas, o claim honesto é recuperação de heading e de velocidade.

### Enquadramento do artigo (decisão do operador, 2026-12-15)
- O artigo vale mesmo se o `kf` vencer no robô real. A comparação sistemática entre controle clássico e correção aprendida, incluindo resultados negativos, entra como contribuição.
- Leitura atual: o resultado não é só negativo. Na simulação o `kf` ganha com sensores bons e o `s15` ganha quando a odometria se degrada ou há perturbação (7 de 10 níveis). A pergunta central passa a ser "quando o aprendizado ajuda".
- Câmeras: são **duas Orbbec**. A já montada e presa no robô é um modelo ainda não identificado, com alcance de 3 a 4 m: fica na frente, na altura do eixo das rodas, com inclinação zero em relação ao chão. A **Astra Pro** (USB `2bc5:0403` + `2bc5:0501`, alcance de ~6 m) é melhor, mas não está montada. O driver ROS 2 dela, testado na Orange Pi, está em `ORBBEC-ASTRA-PRO/`, e a odometria por nuvem de pontos, em `pointcloud_odometry/`. Plano de 2026-12-16: colocar a câmera montada para funcionar no robô.
- Equipe para os testes até 11/01: duas pessoas vão ao lab enquanto o operador estiver fora (treinamento dos dois juntos em 2026-12-17).

### 2026-12-15 madrugada: fila na bb8 (perturbações e cenário limpo)
- **`eval_disturb`** (`run_disturb.sh`, log `adapt/disturb.log`, saída `runs/eval_disturb.txt`): IK, `kf` e `s15` (3 sementes) nos níveis nominal, limpo, manchas, empurrões, manchas+empurrões e limpo+manchas. 2048 robôs, base 37. Começa com um teste curto de 256 robôs que interrompe a fila se o código novo quebrar.
- **`teacher10`** (`run_teacher10.sh`, log `adapt/t10.log`, começa depois do `eval_disturb`): professor 9 (it 1200) ajustado por mais 600 iterações (até a it 1800) com a mesma receita, mais:
  - manchas de atrito (0,15 por segundo por robô);
  - empurrões (0,1 por segundo);
  - 20% de episódios limpos: atrito no topo da faixa em todas as rodas, sem atrito de rolagem, bateria centrada e sem carga.
  
  O vetor privilegiado passa a trazer o atrito efetivo durante a mancha. Depois do treino, o `teacher10` é avaliado contra o `kf` nos mesmos seis níveis (`runs/eval_t10.txt`).
- Nenhum dos dois rodou antes. O caminho dos episódios limpos (`clean_prob`) só é exercitado pelo `teacher10`.

### 2026-12-15 02:20: perturbações e cenário limpo (`eval_disturb`, base 37)
Protocolo: bb8, `odom_stress.py --policies-only`, 2048 robôs, física a 2 ms, sorteios novos (base 37). O professor é o `teacher9` (it 1200), que **não** viu manchas nem empurrões no treino. Nenhuma queda. Custo J e, entre parênteses, erro de strafe em cm:

| nível | IK | professor | `kf` | `s15` s1 | s2 | s3 |
|---|---:|---:|---:|---:|---:|---:|
| nominal | 90.2 | 3.7 | **7.8** (8.0) | 9.4 (13.7) | 9.0 (12.9) | 9.0 (14.5) |
| limpo | 24.5 | 2.5 | 6.3 (4.9) | 5.5 (5.5) | **4.4** (3.8) | 4.9 (5.1) |
| manchas | 95.4 | 5.6 | **12.4** (18.0) | 14.6 (24.4) | 13.9 (23.2) | 13.9 (25.0) |
| empurrões | 90.1 | 3.7 | **8.0** (8.4) | 9.3 (13.2) | 8.9 (12.5) | 9.1 (14.0) |
| manchas+empurrões | 94.9 | 5.6 | **13.1** (19.5) | 14.6 (23.5) | 13.7 (22.9) | 13.5 (22.8) |
| limpo+manchas | 27.3 | 2.6 | **6.3** (5.3) | 6.5 (8.4) | 5.7 (7.4) | 6.4 (8.8) |

* **Cenário limpo (sem escorregamento):** a correção aprendida **não atrapalha**. As três sementes do `s15` ficam em J 4.4–5.5, contra 6.3 do `kf`: um ganho pequeno, que vem do erro de heading e não do strafe (strafe empatado, 3.8–5.5 contra 4.9 cm). Mesmo sem nada para corrigir, o IK puro erra 30 cm no strafe por causa da odometria e do roteiro; os dois controladores resolvem isso.
* **Manchas de atrito no meio do episódio:** o `kf` vence o `s15` nas três sementes (12.4 contra 13.9–14.6) e erra menos no strafe (18 contra 23–25 cm). O `s15` não foi treinado com manchas.
* **Empurrões:** quase não mudam nada (J 7.8 → 8.0 no `kf`). Com 0.05–0.2 m/s e 0.2 por segundo, o empurrão é fraco demais para separar as políticas. Se o nível for mantido no artigo, precisa ficar mais forte.
* **Espaço para aprender:** o professor, que vê o atrito, fica em 5.6 com manchas, menos da metade do `kf`. Parte dessa diferença vem de informação que o aluno não tem (atrito e deslocamento lateral). O aluno precisa inferir isso de heading e odometria, o que limita quanto pode ser recuperado.
* Conclusão provisória: com o `s15` atual, a resposta para "quando o aprendizado ajuda" é "no cenário limpo, pouco, e com manchas, não ajuda". A próxima pergunta é se treinar o aluno com manchas muda isso.

**`teacher10`:** começou às 02:20 (it 1201). Nas primeiras iterações: recompensa por episódio subindo, nenhuma queda, |heading| 0.013 rad, std 1.0. Termina por volta das 04:00; depois vem o `eval_t10` (6 níveis, contra o `kf`).

**Fila `s17`** (bb8, `run_s17.sh`, log `adapt/s17.log`, começa após o `T10DONE`):
- `s17` = receita do `s15` (correção sobre o `kf`, parte do `s13`, sem vibração, 500 iterações) com duas mudanças: crítico do `teacher10` e manchas (0.15/s), empurrões (0.1/s) e 20% de episódios limpos no treino. `finetune_student.py` ganhou `--patch-rate`, `--push-rate` e `--clean-prob`.
- `eval_s17`: IK, `teacher10`, `kf`, `s15` e `s17` em 15 níveis (os 6 novos e os 10 antigos), base 41.
- Depois, `s17` com as sementes 2 e 3 e `eval_s17seeds` (mesmos níveis e base, com `s15` sementes 2 e 3).

### 2026-12-15 05:00: `teacher10` (manchas, empurrões e episódios limpos no treino)
Treino: it 1201 → 1800, de 02:20 a 03:56. Recompensa por episódio estável em ~41 (episódios completos de 1000 passos), nenhuma queda, |heading| 0.013 rad, std 1.0 o tempo todo. Não divergiu.

`eval_t10` (mesmo protocolo e base 37 do `eval_disturb`). Os números do `kf` diferem em até 0.5 dos da tabela anterior, apesar da mesma base: os sorteios dependem do conjunto de políticas na rodada. J e, entre parênteses, erro de strafe em cm:

| nível | `teacher9` | `teacher10` | `kf` |
|---|---:|---:|---:|
| nominal | 3.7 (4.8) | **3.6** (3.5) | 7.9 (7.9) |
| limpo | **2.5** (1.0) | 3.0 (1.2) | 6.4 (5.0) |
| manchas | 5.6 (9.5) | **5.2** (7.9) | 12.9 (18.8) |
| empurrões | 3.7 (4.7) | 3.7 (3.5) | 8.2 (8.5) |
| manchas+empurrões | 5.6 (9.4) | **5.2** (7.9) | 13.4 (20.2) |
| limpo+manchas | **2.6** (1.2) | 3.0 (1.4) | 6.6 (5.4) |

* Treinar com manchas ajudou pouco o professor: J 5.6 → 5.2 e strafe 9.5 → 7.9 cm com manchas. O cenário limpo piorou um pouco (2.5 → 3.0, quase tudo no heading).
* O `teacher9` já se recuperava bem das manchas sem tê-las visto, porque enxerga o atrito e o erro de posição. O ganho do `teacher10` serve sobretudo como crítico para o `s17`, que começou às 04:55 (it 30: erro de 10 cm, mesma curva do início do `s15`).

### 2026-12-15 07:20: treino do `s17`
`runs/s17`, 500 iterações, de 04:55 a 07:21, sem quedas. No treino o erro médio foi de 7.0 cm (it 10) a 7.8 (it 490), heading de 1.5° a 1.7°, e a recompensa de 2.03 a 2.23 por segundo. O `s15` terminou em 6.7 cm e 2.33, mas os dois não são comparáveis: o `s17` treina com manchas e empurrões, que aumentam o erro. Quem decide é o `eval_s17` (15 níveis, base 41), que começou em seguida.

### 2026-12-15 manhã: bb8 desligada no meio do `eval_s17` (resultado parcial)
- A bb8 teve um **desligamento ordenado** (`shutdown`, não queda de energia nem travamento) às 07:58 e voltou às 11:08, com outros usuários logando logo depois. Sem acesso ao journal do sistema não dá para saber quem ou o que mandou desligar. A fila `s17` parou na avaliação: as sementes 2 e 3 não rodaram. O tmux do Docker rootless também caiu e precisa ser reiniciado.
- Avaliação parcial (base 41, 3 dos 15 níveis). J e, entre parênteses, erro de strafe em cm:

| nível | professor (`teacher10`) | `kf` | `s15` | `s17` |
|---|---:|---:|---:|---:|
| nominal | 3.7 | **7.8** (8.1) | 9.4 (13.3) | 11.5 (19.1) |
| odometria ruim (`all_bad`) | 3.6 | 20.1 (29.4) | **17.4** (30.3) | 18.8 (33.2) |
| sem odometria (`blind`) | 3.6 | 41.4 (111.1) | **29.7** (70.5) | 39.9 (102.8) |

- O `s17` ficou **pior que o `s15` nos três níveis**, e no nominal pior até que o `kf`. Os níveis com manchas ainda não rodaram, então não se sabe se ele compensa ali.
- Duas causas possíveis, que esta rodada não separa: (1) as manchas e os empurrões no treino; (2) a troca do crítico, que veio do `teacher10` e não do `teacher9`. Um `s17` sem perturbações e com o crítico do `teacher10` isolaria a segunda.

### 2026-12-15 12:00: checagem da IMU (BNO086 no canal 6 do multiplexador)
- Abrir a serial do ESP32 reseta a placa. Um reset no meio de uma leitura I2C deixou o BNO086 travado segurando o barramento (`sda16:LOW,scl5:LOW`): ele não tem RST nem corte de alimentação ligados ao ESP32, e a recuperação por 9 pulsos de clock não solta um SCL preso. Desligar e religar a chave geral resolveu. Para os testes: falar com o ESP32 só por Wi-Fi e, mais adiante, ligar o RST do BNO086 a um GPIO livre.
- Depois de religar, 10 s parado (`client.py imu --seconds 10`): giroscópio a 200 Hz, média ~0 e desvio de 0.0013–0.0026 rad/s; aceleração a 255 Hz; quaternion a 100 Hz; sem perdas nem resets.
- **A IMU está montada inclinada:** a gravidade aparece como (−2.11, −9.06, +3.04) m/s² (módulo 9.79). O eixo vertical do robô está perto do −y do sensor, e não do z, com ~22° de inclinação. O giroscópio z do sensor **não** mede a guinada do robô. É preciso fixar o sensor rigidamente e medir a rotação sensor→robô: a gravidade parado dá a vertical, e um giro no lugar dá o eixo de guinada.
- **Mau contato intermitente no SDA (GPIO 16):** depois de prender a IMU, o barramento inteiro sumiu (`sda16:open`, nem o mux 0x70 respondia; o SCL continuava ok). Ou seja, o defeito era entre o ESP32 e o mux, e não entre o mux e a IMU. A continuidade com o robô desligado estava ok e havia 3,3 V no SDA do mux. Voltou sozinho depois de medir no pino, o que aponta para contato mecânico perto do IO16. **Pode voltar a falhar no meio de um ensaio:** conferir `lines=sda16:ok` antes de cada bloco.
- **IMU presa de novo, agora alinhada:** gravidade (+0.16, −0.25, +9.68) m/s², inclinação de ~1.7°, com o z do sensor na vertical. O ruído do giroscópio parado caiu para 0.0007–0.0011 rad/s (antes 0.0013–0.0026), coerente com a fixação rígida. O giro no lugar ainda é necessário para confirmar o sinal e o eixo da guinada.

### 2026-12-15 14:15: firmware 1.3.2 e giro no lugar com IMU no OptiTrack
- **Fluxo da IMU atrasava as respostas (1.3.1):** com 200/200/100 Hz em pacotes de 10 amostras (~55 pacotes/s), o ESP32 a 8.5 dBm só escoava ~31 pacotes/s. Os comandos chegavam na hora, mas as respostas iam para o fim da fila: o RTT mediano subia de 50 para 858 ms, com 6 de 15 respostas, e o `ENABLE` do `run_trials.py` dava timeout (o robô não andou).
- **1.3.2** (commit ada152c, gravado por OTA): giroscópio a 100 Hz, aceleração a 64 Hz (o sensor arredonda os 50 pedidos), quaternion a 50 Hz, 24 amostras por pacote (~9 pacotes/s). RTT mediano de 42 ms com o fluxo ligado (43 desligado), 20 de 20 respostas.
- **Corpo rígido novo no Motive** (os marcadores estavam tortos e mal presos). Parado: yaw com variação de 0.28° em 8 s e erro de 0.2 mm (antes de prender: 2.6°). O desvio de −117.6° de ontem entre o corpo rígido e o robô não vale mais e precisa ser medido de novo.
- **Giro no lugar** (`--pair w,0.5,6.283 --imu`, uma volta para cada lado com rampa). Graus:

| sentido | comandado | OptiTrack | giroscópio z integrado | yaw do quaternion | giroscópio x, y |
|---|---:|---:|---:|---:|---:|
| anti-horário | +360.0 | **+359.9** | +355.0 | +356.7 | +0.9, +2.1 |
| horário | −360.0 | **−359.9** | −353.9 | −356.4 | +1.8, −1.5 |

- **O giro do robô é praticamente perfeito:** 359.9° para 360° comandados, nos dois sentidos, voltando a menos de 1 cm do ponto de partida. Os passos foram iguais nas 4 rodas (44 719–44 727).
- **A IMU está bem alinhada:** a guinada aparece no z do sensor, com o sinal certo (positivo no anti-horário), e o vazamento para x e y fica em ~2° por volta, coerente com a inclinação de 1.7°.
- **Escala da IMU:** o giroscópio mede 1.4–1.7% a menos que o OptiTrack, e o quaternion 0.9–1.0% a menos, igual nos dois sentidos, então é um erro de escala e não de viés. Num strafe de 1.2 m com 1.5° de deriva, isso dá 0.02°: desprezível para medir a deriva. Para um `kf` usando o giroscópio real, convém corrigir a escala (×1.015).

### 2026-12-15 14:20: strafe no OptiTrack com IMU (corpo rígido novo)
- **Desvio do corpo rígido novo: −176.6°**, medido por um strafe curto (0.15 m/s, 0.3 m: (−0.017, −0.283) e (+0.016, +0.281) m no referencial do corpo rígido, 94% da distância). Como o desvio veio do próprio strafe, o desvio lateral do strafe fica zerado por construção: para medi-lo é preciso um desvio independente, de uma ida e volta para a frente (pedido do operador: sem andar para a frente por ora).
- **Strafe de 1.2 m a 0.35 m/s, 3 idas e voltas** (`--pair y,0.35,1.2 --reps 3 --imu`): distância de 110.3–111.4 cm, ou seja **91.9–92.9%** (ontem: ~93%), muito repetível.
- **Yaw do OptiTrack ruidoso em movimento:** 230 saltos de 1–6° entre quadros seguidos e 86 quadros inválidos em 50 s. Parado, ele varia ~0.3°. Com a mediana dos trechos parados antes e depois de cada strafe: +0.62, −0.48, −1.16, +0.59, −0.05, +0.46° (desvio de até 2° dentro do trecho parado em alguns casos). O yaw do quaternion da IMU, que é suave: +0.06, +0.28, −0.12, +0.69, −0.13, +0.39°.
- **Leitura:** o giro por strafe hoje fica abaixo de ~1° e não muda de sinal com o sentido. Ontem eram −1.5° e +1.6°, trocando de sinal. Não dá para afirmar mais que isso enquanto o corpo rígido for ruidoso nesse nível. Melhorar os marcadores (mais deles, espalhados, assimétricos e altos) antes dos ensaios que medem yaw abaixo de 1°.
- A integral do giroscópio z discorda do quaternion em até 2° em alguns strafes, e o motivo ainda não foi investigado (quadros perdidos, sincronização ou resolução de ~0.002 rad/s). Para o yaw, usar o quaternion.
- **Correção (operador viu o robô balançar):** a oscilação de yaw durante o strafe é real, mas menor que a do OptiTrack. Pico a pico, sem a tendência linear, em cada strafe: OptiTrack 3.6–7.9°, quaternion da IMU 0.7–2.1°. O giroscópio z chega a 5–7°/s (desvio de 1.5°/s), com picos de frequência em ~1 Hz (o balanço visível) e ~8 Hz (vibração, ângulo desprezível). O excesso do OptiTrack é ruído dos marcadores. O robô balança 1–2° durante o strafe e termina a menos de ~1° do heading inicial.
- **Amostra corrompida no giroscópio:** no 3º strafe, uma amostra de z = 1003°/s (impossível). É ela que explica a discordância de 2° da integral. Filtrar valores absurdos antes de usar o giroscópio; o quaternion não foi afetado.

### 2026-12-15 14:30: aceleração alta, nível 1, e incidente no nível 2
- **Firmware 1.3.3** (commit a237077, por OTA): comando `ACC` (limite de aceleração dos passos, só em RAM). `run_trials.py --step --max-acc` faz o degrau sem a rampa do cliente, e quem acelera é o firmware.
- **Nível 1** (`max_acc` 3000 ≈ 0.16 m/s² no aro, local novo: (−0.47, −0.42)): 4 strafes de 1.2 m a 0.35 m/s. Distância real/passos de 88–90%, passos iguais nas 4 rodas (sem perda). Yaw ida −0.86/−0.16°, volta **+2.00/+2.09°** (IMU −0.67/−0.07, +1.46/+1.62°). A aceleração é quase a mesma do teste anterior (0.14 m/s², 92–93%, yaw < 1°), então a diferença deve vir do piso do local novo. O nível 1 é a referência dos próximos níveis.
- **Incidente no nível 2** (`max_acc` 10000): no 1º trecho (para a esquerda) o robô **não andou**: passos iguais antes e depois, pose final igual à inicial. O script não conferia se o trecho tinha acontecido, então o trecho de "volta" (para a direita) saiu do ponto de partida e andou 0.70 m para o lado sem espaço, com +24° de yaw, e quase bateu em outro robô. O operador desligou a chave geral. A interrupção do script perdeu o `link.csv` e o `mocap.csv` (que ficavam em buffer), então não dá para saber por que o firmware não girou as rodas no 1º trecho.
- **Correções em `run_trials.py`:**
  - depois de cada trecho de translação, aborta se o robô não cobriu metade da distância no sentido comandado. Conferido com os logs de hoje: aborta depois do 1º trecho do nível 2 e deixa passar todo o nível 1;
  - os logs (link, mocap, IMU) agora são gravados continuamente.
- **Pendente antes de voltar ao chão:** reproduzir na bancada (rodas no ar) o degrau com `ACC 10000` e ver se as rodas giram e os passos contam.

### 2026-12-15 14:32: `eval_s17` completo (15 níveis, base 41)
J e, entre parênteses, erro de strafe em cm. Nenhuma queda.

| nível | professor (`teacher10`) | `kf` | `s15` | `s17` |
|---|---:|---:|---:|---:|
| nominal | 3.7 | **7.8** (8.1) | 9.4 (13.3) | 11.5 (19.1) |
| odometria ruim | 3.6 | 20.1 (29.4) | **17.4** (30.3) | 18.8 (33.2) |
| sem odometria | 3.6 | 41.4 (111.1) | **29.7** (70.5) | 39.9 (102.8) |
| troca de odometria | 3.7 | **10.2** (12.3) | 11.0 (16.4) | 12.5 (20.9) |
| escala de yaw | 3.6 | 32.6 (8.4) | **10.8** (13.5) | 12.7 (19.2) |
| objeto em movimento | 3.7 | 35.6 (43.1) | **21.4** (37.2) | 23.6 (39.8) |
| inclinação | 3.6 | **7.9** (8.1) | 9.6 (13.8) | 11.8 (19.3) |
| escorregamento médio | 2.9 | 6.6 (5.6) | **5.9** (7.2) | 6.5 (6.9) |
| escorregamento baixo | 2.8 | 6.3 (5.2) | 5.5 (5.6) | **5.2** (3.9) |
| escorr. baixo + odom. ruim | 2.8 | 18.3 (23.8) | 10.8 (16.9) | **8.9** (11.5) |
| limpo | 3.0 | 6.2 (5.1) | 5.6 (5.5) | **4.6** (3.3) |
| manchas | 5.2 | **13.0** (19.9) | 14.4 (23.2) | 16.1 (29.1) |
| empurrões | 3.7 | **8.0** (8.5) | 9.4 (13.1) | 11.3 (18.2) |
| manchas + empurrões | 5.0 | **13.0** (19.1) | 15.0 (24.5) | 16.0 (28.7) |
| limpo + manchas | 3.0 | 6.5 (5.2) | 6.6 (8.6) | **5.2** (4.7) |

* **Treinar com manchas não ajudou nas manchas:** o `s17` fica pior que o `s15` e que o `kf` nos três níveis com manchas (16.0–16.1 contra 13.0 do `kf`).
* **Ganhou onde há pouco escorregamento:** limpo (4.6), escorregamento baixo (5.2) e escorregamento baixo com odometria ruim (8.9, o melhor de todos), além de limpo + manchas (5.2). Os 20% de episódios limpos parecem ter puxado o aluno para esse regime, à custa do resto.
* Ainda é uma semente, e a troca do crítico não está isolada: o `s17nd` (mesma receita sem perturbações, crítico do `teacher10`) e as sementes 2 e 3 estão na fila da bb8.

### 2026-12-15 14:45: varredura de aceleração no strafe (níveis 1–4): a aceleração alta não reproduz o giro grande
Strafe de 1.2 m a 0.35 m/s sem rampa do cliente (`--step`), firmware acelerando no limite `max_acc`, local (−0.55, −0.32). Eficiência = distância real (OptiTrack) / percurso do aro (passos). Yaw pela mediana dos trechos parados (OptiTrack) e pelo quaternion da IMU:

| nível | `max_acc` | aceleração no aro | eficiência ida / volta | deriva para a frente ida / volta | yaw ida (OptiTrack / IMU) | yaw volta |
|---|---:|---:|---|---|---|---|
| 1 (2 rep.) | 3000 | 0.16 m/s² | 88–90% | 0 a +2 cm | −0.86 e −0.16° / −0.67 e −0.07° | +2.00 e +2.09° / +1.46 e +1.62° |
| 2 | 10000 | 0.54 m/s² | 92% / 92% | +0.7 / +1.7 cm | −1.47 / −1.39° | +2.05 / +1.90° |
| 3 | 20000 | 1.1 m/s² | 91.5% / 90.7% | **+7.4 / −3.6 cm** | −1.60 / −1.34° | +2.01 / +2.05° |
| 4 | 30000 (máx.) | 1.6 m/s² | 90.7% / 89.9% | **+7.0 / −5.0 cm** | −0.94 / −0.58° | +0.88 / +1.04° |

* **A hipótese principal de ontem (escorregamento dos roletes sob aceleração alta) não se confirma para o yaw:** com 10× a aceleração, o yaw fica em ~1–2° por trecho, longe do giro de até ~60° por 2 m do firmware antigo. Passos idênticos nas 4 rodas em todos os níveis.
* **O que cresce com a aceleração é a deriva para a frente/trás:** de 0–2 cm (níveis 1–2) para 4–7 cm (níveis 3–4), com o sinal trocando com o sentido. É o primeiro sinal de escorregamento por aceleração.
* Ressalvas: 1 repetição nos níveis 2–4; velocidade fixa em 0.35 m/s (o limite do firmware); bateria e CG na posição de hoje.
* Hipóteses que sobram para o giro grande antigo: velocidade acima de 0.35 m/s, posição da bateria e do CG, ou as malhas fechadas do firmware antigo com leituras ruins do I2C.

**Bug do firmware 1.3.3:** com `--step`, só a primeira corrida depois de um reboot gira as rodas. Nas seguintes, o ESP32 responde `ACK W` com o alvo certo (`cmd_hz=6482`, `en=1`), mas `act_hz=0` e os passos não mudam (log completo do nível 3, 1ª tentativa). Contornado com `REBOOT` antes de cada corrida. Suspeita: o `setAcceleration` do novo comando `ACC` depois de um `forceStop`. Investigar na bancada.
- **Nível 4 com 4 idas e voltas** (pedido do operador; a bateria não pode mais ser movida, então o teste de CG fica fora). Muito repetível:
  - eficiência: ida 90.8–91.4%, volta 89.9–90.5%;
  - deriva para a frente: ida **+5.6 a +6.8 cm**, volta **−5.6 a −7.0 cm** por ~1.1 m. É sistemática: a direção do movimento gira ~3.2° em relação ao eixo lateral do robô (o desvio do corpo rígido foi medido a 0.16 m/s², onde essa deriva era 0–2 cm);
  - yaw (OptiTrack): ida −0.96, −0.87, −0.11, −0.88° (média −0.7°); volta −0.28, −0.22, +0.06, +0.82° (média +0.1°). A IMU concorda dentro de ~0.5°. Em 8 trechos o heading total andou ~−1.6°.
  - Conclusão: com aceleração máxima o robô continua com yaw abaixo de 1° por trecho. O efeito da aceleração aparece como **desvio da direção do strafe (~3°)**, e não como giro. Num pico isolado o giroscópio z chegou a 33°/s no 1º trecho; o quaternion não mostra o giro correspondente, então provavelmente é um tranco ou uma amostra ruim.

### 2026-12-15 16:20: mudança de plano: teste do firmware antigo cancelado; contato ruim forçado
* O A/B com o firmware antigo (`fix/odom-imu-encoders`) foi cancelado. Ele exigiria gravação por USB, e as malhas de yaw dele só leem a BMI160, que não está mais no robô.
* **Novo protocolo de hardware:** degradar o contato com o chão de propósito:
  * lona com sabão (atrito baixo);
  * objetos sob as rodas (irregularidades).
* **Argumento do artigo:** o aluno se adapta a contato ruim melhor que o PID+Kalman. No sim isso já aparece no escorregamento baixo com odometria ruim (`low_slip_bad`, J: `kf` 18.3, `s15` 10.8, `s17` 8.9). Nas manchas (`patch`) o `kf` ainda ganha (13.0 contra 14.4–16.1), e é o ponto a melhorar antes dos testes no robô.
* **Robô em remontagem:** ESP32-P4 no lugar do ESP32, Orange Pi e câmera Orbbec Astra Mini. O firmware `wifi_test` terá de ser portado.

### 2026-12-15 17:40: s18 na fila: penalidade no tamanho da correção
* **Foco:** igualar o Kalman quando não há o que corrigir e corrigir quando há.
* **Onde o aluno perde hoje (eval_s17, J):**
  * nominal: `s15` 9.4 e `s17` 11.5, contra 7.8 do `kf`;
  * manchas: `s17` 16.1, contra 13.0 do `kf`.
* **Onde ganha:** limpo, escorregamento baixo e odometria ruim.
* **Novo:** `finetune_student.py --res-l2 λ` soma `λ·mean(correção²)` à perda da política. A correção é a saída do aluno menos a ação do controlador Kalman. O aluno só sai do Kalman quando isso compensa no retorno.
* **Log:** o `log.csv` ganhou a coluna `correction_abs`, o |correção| médio nas ações.
* **Fila:** `s18a` (λ=0.1) e `s18b` (λ=1.0), com a receita do `s17` (manchas 0.15/s, empurrões 0.1/s, 20% de episódios limpos, crítico do `teacher10`). Antes deles roda um smoke de 8 iterações. Depois vem o `eval_s18` com `kf`, `s15`, `s17`, `s18a` e `s18b` (base 41).
* Entra depois do `s17nd` (tmux `s18`, `s18.log`, termina com `S18DONE` ou `S18FAIL`).

### 2026-12-15 17:40: remontagem do robô: Orange Pi e ESP32-P4
* **Orange Pi 4 Pro** (`holodex.local`, acesso pelo notebook):
  * Allwinner A733 (2× A76 a 2.0 GHz + 6× A55), 5.7 GB de RAM, cartão SD de 58 GB;
  * Ubuntu 22.04, kernel 5.15, Wi-Fi do lab a −43 dBm;
  * pendências: Wi-Fi com economia de energia ligada, governador `ondemand`, `sudo` com senha.
* **ESP32-P4** (módulo WT0132P4-A1): chip rev v1.3, 16 MB de flash, 32 MB de PSRAM.
  * Ligada à Orange Pi pela porta FUSB (USB-Serial-JTAG), que aparece como `/dev/ttyACM0`.
  * Veio com uma demo de câmera e LCD (IDF 5.4.2). Backup da flash em `~/p4_backup/factory_16MB.bin` na Orange Pi (sha256 `0c3b94a3…`).
* **Pinos da placa Holodex v4** (esquemático de 2026-12-15). Ordem dos conectores de motor definida agora como 1/2/3 = STEP/DIR/ENA:
  * FL 26/27/28, RL 29/30/31, FR 13/14/15, RR 10/11/12;
  * I2C do mux (PCA9548A): SDA 20, SCL 21; I2C de expansão: 22/23;
  * UART_1 42/41, UART_2 6/9, DXL 19/18 (Tx/Rx);
  * SPI 54/53/52/50 (SCK/MOSI/MISO/CS); ADC 16/17; GPIO_A/B 32/33;
  * buzzer no 34, um pino de strapping: não será ligado.
* **`firmware/holodex_p4`:** port do `wifi_test` 1.3.3. Mesmo protocolo de texto, agora uma linha por comando pela USB, sem Wi-Fi e sem OTA.
  * Linhas que começam com `[` são log.
  * O watchdog de 500 ms continua, e os motores param se a Orange Pi deixar de atender a USB.
  * Compila com pioarduino 54.03.21 (Arduino 3.2.1 / IDF 5.4). Versões com IDF 5.5 assumem chip rev ≥ 3.
  * O FastAccelStepper só tem suporte experimental à P4 (RMT, até 200 kHz). Testar na bancada antes de ligar os motores.
* `client.py` e `run_trials.py` aceitam `--host/--robot /dev/ttyACM0` (pyserial) e passam a rodar na Orange Pi.

### 2026-12-15 19:30: holodex_p4 2.1.0 na P4; achada a causa do bug "só a primeira corrida anda"
* **Bancada com os drivers desconectados** (2.0.0): a 1ª corrida gera 1019 Hz nos 4 motores, com o sinal certo, e para no watchdog. Na 2ª e na 3ª, o `ENABLE` e o `W` são aceitos, mas nenhum passo sai.
  * O bug aparece **sem** o comando `ACC`, então não era ele.
* **Causa:** `FastAccelStepper::forceStop()` suspende a fila de comandos, e só a rampa em andamento a libera.
  * Chamado com o motor já parado (o `DISABLE` depois de uma parada do watchdog), ele deixava a fila suspensa para sempre.
  * É o mesmo bug do `wifi_test` 1.3.3.
* **Correção:** `forceStop()` só com `isRunning()`, nos dois firmwares. O `wifi_test` foi corrigido no código, mas ainda não foi regravado (o ESP32 antigo saiu do robô).
  * Com a 2.1.0: 3 corridas seguidas andam (948 passos por segundo de comando), e STOP no meio do movimento seguido de outra corrida também.
* **Novidades na 2.1.0:**
  * `FLIP <máscara>`: conector de motor invertido, troca STEP↔ENA. Bit i = Mi (M0=FL, M1=RL, M2=FR, M3=RR); RL+RR = 10. Fica na NVS, vale após REBOOT.
  * LED RGB de estado, WS2812 gerado por software, porque os 4 canais RMT estão com os motores:
    * vermelho = ninguém falando com a P4 há 2 s;
    * azul = motores desligados;
    * verde = motores ligados.
    * O GPIO vem da NVS (`LED <gpio>`). Ainda é desconhecido; `LEDSCAN` acende um GPIO livre por vez para achá-lo.
  * O `client.py` manda `PING ka` a cada 1 s na serial, sem registrar no log.
* **LED RGB de estado no GPIO 51** (2.1.1, padrão no código).
  * Achado com `LEDSET <gpio> r g b`: todos os GPIOs livres acesos ao mesmo tempo, 11 cores; o LED ficou azul (candidatos 2, 19, 40, 51).
  * O `LEDID` anterior tinha piscado vermelho, e só o 51 é vermelho entre esses quatro. Confirmado acendendo só o 51 em verde.
  * O `LEDSCAN` dos GPIOs 22, 37 e 44 não acendeu nada, coerente com isso.

### 2026-12-15 19:10: perturbações dos testes de laboratório no simulador (corda, sabão, empurrão, peso de um lado e mais)
Plano com o orientador: forçar contato ruim e perturbações no robô real e mostrar que o aluno se adapta melhor que o PID+Kalman. Checklist dos ensaios reais em `docs/hw_test_checklist.md`.

**Novo no `EnvCfg`** (tudo desligado por padrão; com tudo desligado, os sorteios aleatórios são os mesmos de antes):
* `tug_*`: corda. Força horizontal constante no mundo, por `tug_s`, aplicada num ponto da borda da placa (`tug_arm`), então também gira o robô. Usa `apply_links_external_wrench` antes de cada substep.
* `drag_c`: cabo ou corrente arrastado, F = −c·v no episódio inteiro.
* `weak_wheel_p` / `weak_factor`: um motor com 20–50% do torque, que perde passos sob carga (aparece no PRIV via `torque`).
* A corda e o arrasto não estão no PRIV: o professor só vê o efeito.

**Novos níveis em `odom_stress.py`** (`LEVELS4`). Quase todos ficam além das faixas de treino, para medir adaptação e não memória. Robô de ~14.8 kg, tração de ~60–80 N:

| nível | o que simula | parâmetros |
|---|---|---|
| `soap` | lona com sabão no chão todo | atrito da superfície 0.12–0.25 (treino ≥ 0.3) |
| `puddle` | manchas de sabão longas sob 1–4 rodas | 0.3/s, 2–5 s, atrito ×0.05–0.2 |
| `bumps` | objetos sob as rodas (a roda perde o chão) | 1.5/s, 0.08–0.25 s, atrito ×0–0.05 |
| `push_hard` | empurrão forte ou colisão | 0.3/s, 0.2–0.5 m/s, até 1.5 rad/s |
| `rope` | puxão de corda | 0.25/s, 10–40 N, 1–4 s, braço de até 0.2 m |
| `drag` | cabo arrastado | c = 15–40 N·s/m (5–14 N a 0.35 m/s) |
| `side_load` | peso de um lado | 3–4 kg a 0.10–0.12 m do centro (treino ≤ 2 kg) |
| `weak_wheel` | um motor fraco | 20–40% do torque |
| `soap_rope` | sabão + corda | |
| `chaos` | manchas + empurrão forte + corda + peso lateral | |
| `chaos_bad` | `chaos` com odometria `all_bad` | |

**`finetune_student.py --env CHAVE=V[,V]`:** qualquer campo do `EnvCfg` (uma vírgula forma uma tupla).

**Fila na bb8**, com o código novo numa cópia separada (`sim/genesis/rl_lab`) para não mexer na fila em curso:
* Smoke na CPU agora.
* Depois do `s18`:
  * `s19`: receita do `s17` + perturbações no treino (corda 0.1/s de 5–25 N, arrasto 0–15, motor fraco em 15% dos episódios, empurrões até 0.35 m/s, manchas de 0.3–3 s com ×0.05–0.4, carga até 3 kg, atrito do chão a partir de 0.2);
  * `s19r`: o mesmo com `--res-l2 0.3`;
  * `eval_lab`: os 26 níveis com `kf`, `s15`, `s17`, `s18a`, `s18b`, `s19` e `s19r`.

### 2026-12-15 20:00: runtime do robô (`hwlab/runtime`): o robô monta a mesma entrada do simulador
* Laço de 50 Hz na Orange Pi que roda o Kalman (`runs/classical/kf.pt`) ou um aluno residual e comanda a P4 pela USB.
* **Sem porte do código de treino:** o runtime importa `train_student.Odom/Hist/Student` e `classical.Strong` do próprio `sim/genesis/rl`; só o `holodex_env` (que puxa o Genesis) vira um stub com as constantes do robô.
  * A cauda do `Odom` (memória + features do Kalman) é repetida linha a linha numa classe que recebe a leitura real em vez da simulada.
* **Fontes de odometria:**
  * OptiTrack, degradado por padrão para parecer a câmera: 20 Hz, +80 ms, ruído branco do `gicp_v2`;
  * nenhuma (`blind`);
  * GICP: interface definida, ainda não ligada; a câmera chega amanhã.
* **Segurança:**
  * `--dry-run` recusa `ENABLE/W/V/ACC` antes da porta;
  * pergunta antes do `ENABLE`;
  * aborta por IMU ou P4 calada, odometria perdida por 3 s, inclinação, ou 1.5 m do início;
  * STOP+DISABLE no fim.
* **Equivalência:** 4 robôs × 600 passos gravados no simulador (bb8, CPU, `gicp_v2`, aluno dirigindo, Kalman ao lado) e reproduzidos na Orange Pi. Diferença máxima:
  * referências e obs: ≤ 1.2e-7;
  * as 48 entradas do aluno: 1.6e-6 (`s17`) e 6.1e-6 (`s15_res`);
  * ação do aluno: 1.1e-6 e 4.7e-6;
  * ação do Kalman: 1.0e-6 e 3.8e-6.
  * Ou seja, a mesma conta, a menos da precisão de float.
* **Latência por passo** (núcleo A76, 1 thread):
  * aluno: 15.3 ms com a rede em torch e 9.5 ms com a rede em onnxruntime (exportada na carga e conferida contra o torch); o filtro do Kalman é ~5 ms disso;
  * Kalman sozinho: 5.3–6.0 ms;
  * no laço contra a P4 (dry-run): 11.4 ms de mediana, 0 períodos perdidos em 250.
* **Diferenças conhecidas** (README do runtime):
  * rampa do firmware: até 29.5 rad/s², contra 50 no sim;
  * limite do firmware: 11.8 rad/s, contra 25 no sim;
  * raio: 0.06 m no robô, 0.0625 m no sim;
  * velocidade das rodas: vem dos passos gerados, sem passos perdidos;
  * eixos da IMU: supostos iguais aos do robô;
  * mapa dos motores: o da placa antiga, a medir na P4.

## 2026-12-15 20:40 — smoke da avaliação de laboratório (CPU, 32 robôs)

Teste de fumaça do eval_lab na bb8 (cópia rl_lab), só para validar o código das perturbações novas. Amostra pequena (32 robôs), então os números são indicativos, não resultado.

| Nível | ik | teacher | kf | s17 |
|---|---|---|---|---|
| nominal | — | 3.8 | 7.5 | 9.3 |
| soap | 89.9 | 10.7 | 16.1 | 17.8 |
| rope | 103.9 | 14.1 | 33.5 | 37.8 |
| drag | 97.1 | 14.4 | 16.4 | 29.0 |
| weak_wheel | 116.2 | 9.8 | 21.5 | 27.7 |
| chaos | 218.5 | 86.3 | 124.9 | 155.0 |

(J; nenhuma queda em nenhum nível.)

Observações:
- O código das perturbações funciona: corda, arrasto, roda fraca e sabão degradam muito o ik e todos rodaram sem queda nem erro (FT_EXIT=0 e eval completo).
- O teacher fica bem à frente do kf em todos os níveis de laboratório (rope 14 vs 34, weak_wheel 10 vs 22). Ou seja, existe margem real de correção para um student explorar.
- O s17, treinado sem essas perturbações, perde do kf em todos os níveis de laboratório, sobretudo drag (29 vs 16) e weak_wheel (28 vs 22). Isso justifica o s19/s19r, treinados com as perturbações novas.
- Conclusão provisória: o resultado do artigo depende do s19/s19r (fila eval_lab, ETA 2026-12-16 ~13:30).

## 2026-12-16 01:10 — eval_s17seeds: s17 nas sementes 2 e 3 (2048 robôs, base 41)

`runs/eval_s17seeds.txt` (bb8). s15b/s15c = s15 sementes 2/3; s17b/s17c = s17 sementes 2/3; s17 (semente 1) vem de `eval_s17.txt`, mesma base 41 e mesmos níveis (o kf bate com ±0.2 entre as duas avaliações).

| Nível | kf | s15b | s15c | s17 (s1) | s17b | s17c |
|---|---|---|---|---|---|---|
| nominal | 8.0 | 9.1 | 8.9 | 11.5 | 9.4 | 10.9 |
| clean | 6.3 | 4.5 | 4.8 | 4.6 | 4.5 | 4.5 |
| patch | 12.9 | 13.9 | 13.5 | 16.1 | 14.5 | 16.0 |
| push | 8.0 | 9.0 | 8.8 | 11.3 | 9.5 | 10.7 |
| patch_push | 12.5 | 14.0 | 13.6 | 16.0 | 14.5 | 15.9 |
| clean_patch | 6.5 | 5.7 | 6.2 | 5.2 | 4.9 | 4.9 |
| all_bad | 20.0 | 17.1 | 17.1 | 18.8 | 17.5 | 18.9 |
| blind | 41.7 | 30.0 | 28.5 | 39.9 | 37.1 | 37.6 |
| switch | 10.1 | 10.6 | 10.3 | 12.5 | 11.0 | 12.1 |
| yaw_scale | 32.6 | 10.7 | 10.0 | 12.7 | 10.3 | 12.4 |
| moving_obj | 35.7 | 21.4 | 21.3 | 23.6 | 22.2 | 21.9 |
| tilt | 8.0 | 9.2 | 8.8 | 11.8 | 9.5 | 10.8 |
| mid_slip | 6.6 | 5.5 | 5.3 | 6.5 | 5.7 | 5.8 |
| low_slip | 6.4 | 4.8 | 4.7 | 5.2 | 4.8 | 4.8 |
| low_slip_bad | 18.3 | 10.1 | 10.7 | 8.9 | 9.5 | 8.6 |

(J; teacher 2.8–5.1 e nenhuma queda em nenhum nível.)

Observações:
- O padrão do s17 se repete nas três sementes. Ganha do kf onde a odometria/escala de yaw é ruim (low_slip_bad 8.6–9.5 vs 18.3, yaw_scale ~10–13 vs 32.6, moving_obj ~22 vs 36) e no clean (4.5 vs 6.3). Perde no nominal (9.4–11.5 vs 8.0), push, tilt e patch (14.5–16.1 vs 12.9).
- Spread entre sementes do s17: nominal 9.4–11.5, patch 14.5–16.1. A semente 1 foi a pior em nominal/push/tilt; a semente 2 (s17b) fica perto do s15.
- As perturbações no treino do s17 (patch/push/clean) **não** fecharam a diferença para o kf em patch: s15 (13.5–13.9) continua igual ou melhor que s17 (14.5–16.1). O ganho do s17 é só em low_slip_bad/clean_patch (~1 J).
- Treino do `s17nd` (receita do s15 + crítico do teacher10, sem distúrbios) terminou às 01:03: it499 rew/s 2.31, |e| 6.9 cm, head 1.75°, std 0.069, sem queda. O s17 no fim teve 2.23 / 7.7 cm. O `eval_s17nd` começou às 01:03 e vai dizer se o crítico sozinho explica a diferença s15→s17.

## 2026-12-16 12:15 — eval_s17nd e eval_s18 (2048 robôs, base 41)

`runs/eval_s17nd.txt` e `runs/eval_s18.txt` (bb8). s17nd = receita do s15 + crítico do teacher10, sem distúrbios. s18a/s18b = s17 + `--res-l2` 0.1/1.0 (penalidade em mean(correção²) na perda da política). Valores de kf/s15/s17 de cada avaliação; diferem ±0.5 entre as duas.

| Nível | kf | s15 | s17 | s17nd | s18a | s18b |
|---|---|---|---|---|---|---|
| nominal | 7.6–8.0 | 9.2 | 11.2–11.6 | 9.0 | 10.4 | 8.4 |
| clean | 6.1–6.3 | 5.5 | 4.4 | 5.3 | 4.3 | 5.8 |
| patch | 12.3–12.9 | 14.5 | 16.0 | 13.8 | 15.1 | 13.3 |
| push | 7.9–8.0 | 9.3 | 11.4 | 9.0 | 10.4 | 8.3 |
| patch_push | 12.5–13.0 | 14.5 | 16.1 | 14.0 | 14.8 | 13.6 |
| clean_patch | 6.3–6.5 | 6.7 | 4.9–5.0 | 6.8 | 4.5 | 5.8 |
| all_bad | 19.2–20.0 | 17.2 | 18.8 | 16.9 | 19.9 | 19.3 |
| blind | 41.4–41.7 | 29.5 | 39.7 | 29.5 | **41.7** | **41.7** |
| switch | 9.9–10.1 | 10.8 | 12.5 | 10.4 | 11.7 | 10.3 |
| yaw_scale | 32.6–32.9 | 10.7 | 12.6 | 10.3 | **35.2** | **33.8** |
| moving_obj | 35.7–36.0 | 21.1 | 23.5 | 21.0 | 24.3 | 32.8 |
| tilt | 7.6–8.0 | 9.4 | 11.5 | 9.1 | 10.5 | 8.3 |
| mid_slip | 6.4–6.6 | 5.8 | 6.4 | 5.8 | 6.0 | 6.4 |
| low_slip | 6.2–6.4 | 5.3 | 5.1 | 5.6 | 4.9 | 5.9 |
| low_slip_bad | 18.2–18.3 | 10.6 | 8.8 | 11.6 | 9.6 | 17.0 |

(J; nenhuma queda.)

Treinos: s18a it499 rew/s 2.20, |e| 8.0 cm, corr 0.23 (igual ao s17); s18b it499 rew/s 1.92, |e| 10.3 cm, corr 0.06 e std preso no piso 0.05 desde ~it250.

Observações:
- **s17nd ≈ s15** em todos os níveis (nominal 9.0 vs 9.2, patch 13.8 vs 14.5, blind 29.5 vs 29.5). O crítico do teacher10 não muda nada sozinho. A piora do s17 em nominal/push/tilt/patch (+2 J) vem dos distúrbios no treino (patch/push/clean), que só compram ganho em clean/clean_patch/low_slip_bad.
- **res-l2 faz o que promete em nominal**: s18b fica a 0.3–0.4 J do kf em nominal/push/tilt/patch (melhor student até aqui nesses níveis), e s18a fica no meio.
- **Resultado estranho: com res-l2, blind e yaw_scale ficam iguais ou piores que o kf** (blind 41.7 = kf exatamente nos dois; yaw_scale 35.2/33.8 vs kf 32.6), enquanto s15/s17/s17nd ganham ~3x ali (10–13). Até s18a, com correção média igual à do s17, perde todo o ganho em yaw_scale/blind. Hipótese: a penalidade é uniforme nos 4 canais e na escala da ação, então correção persistente (erro de escala de yaw, odometria cega) é sempre cara, enquanto correção transitória (patch, slip) sai barata. Ou seja, res-l2 troca adaptação lenta por fidelidade ao kf.
- Implicação para a fila: `s19r` usa `--res-l2 0.3` e provavelmente vai perder yaw_scale/blind do mesmo jeito. Se o objetivo é o artigo ("student adapta melhor que o kf"), a penalidade deveria ser só nos canais/situações transitórias, ou bem menor (≤0.03).

### 2026-12-16 12:40: s19r troca para `--res-l2 0.03`

Por causa do resultado acima (res-l2 0.1/1.0 perde todo o ganho em yaw_scale/blind), o `s19r` na fila foi trocado de `--res-l2 0.3` para `--res-l2 0.03` (decisão aprovada). Editado em `run_s19.sh` na bb8 no mesmo arquivo (o bash da fila está lendo o script); o comentário da linha 2 ainda diz 0.3 e foi deixado assim de propósito para não deslocar o script. Backup: `run_s19.sh.bak-20261216`. O `s19` (sem penalidade) já estava treinando desde ~12:10 e não foi afetado.

## 2026-12-16 14:20 — s20: penalidade na correção só nos trechos calmos (`--res-l2-calm`)

Motivação (eval_s18): penalizar a correção em todo lugar aproxima o student do kf no nominal, mas mata a correção persistente (yaw_scale, blind). A ideia do s20 é penalizar só onde não há nada a corrigir. Assim ele segue o kf quando está tudo bem e corrige livremente no resto. O rótulo "calmo" é privilegiado (só no treino, a política nunca o vê). Ela precisa inferir pela observação se a situação é nominal, que é justamente a adaptação que queremos.

- `HolodexEnv.calm()`: regime nominal = física sorteada de sempre, mas sem patch de atrito ativo, sem puxão de corda ativo, sem empurrão no último 1 s, sem roda fraca e com piso ≥ 0.3 (faixa do treino antigo).
- Odometria calma (em `finetune_student.py`): rastreamento não perdido, não cego e sem erro de escala de yaw. A geometria degenerada fica dentro, porque faz parte da odometria gicp_v2 do nível nominal.
- Perda: `res_l2 * calm * |correção|²`, com λ=1.0 (o do s18b): mesma força por amostra, mas só nas calmas.
- Primeira versão exigia também episódio clean e odometria não degenerada. Deu só ~5% de amostras calmas (1% no smoke), e o nível nominal da avaliação nem é clean (tem a física sorteada normal). Diagnóstico na bb8 (128 robôs × 150 passos): clean 0.28, sem patch 0.87, sem corda 0.92, sem empurrão 0.92, não perdido 0.71, não cego 0.91, sem yaw_scale 0.64, não degenerado 0.61. Com a definição final: sem roda fraca 0.88, piso ≥ 0.3 0.90, ambiente calmo 0.58, **calmo total 0.25**. Smoke CPU (64 robôs, 3 iterações) passou: calm 0.35 no it 0, FT_EXIT=0.
- Nada muda no sorteio aleatório do ambiente (contadores novos só, sem rand novo), então s19 e s20 veem os mesmos episódios na mesma semente.

Fila na bb8 (código em `sim/genesis/rl_s20`, cópia do rl_lab + as duas mudanças; o rl_lab segue intocado para o s19r): `s20` (receita do s19 + `--res-l2 1.0 --res-l2-calm`), depois `eval_s20` nos 26 níveis com kf, s17, s18b, s19, s19r e s20 → `S20DONE`. Espera o `S19DONE`. ETA: madrugada de 2026-12-17.

## 2026-12-16 21:10 — robô remontado: motores na P4, roda por roda

- Conectores da frente (FL, FR) ficaram em ordem invertida por limitação da placa (rear 1-2-3 = STEP/DIR/ENA, front 3-2-1). Com os drivers energizados e `en=0`, os da frente ficavam travados (ENA ativo-baixo recebendo o STEP). Corrigido sem mexer em cabo: `FLIP 5` (bits M0=FL e M2=FR) + `REBOOT` → `CFG flip=5 nvs=1`. (A anotação de ontem previa `FLIP 10` para os rear; na montagem real foram os da frente.)
- Teste com o robô suspenso, um motor por vez, `W` = 1 rad/s por 2 s, na ordem M0..M3: as quatro rodas giraram, na ordem FL, RL, FR, RR, todas no sentido de andar para frente. 2050 passos cada (1019 Hz, ~115° de roda). Sinais corretos, nenhuma inversão (`inv=0,0,0`).
- `link_stops` subiu para 3 durante a janela da FR, sem cortar o movimento (FR fez os 2050 passos). É o contador de `(bool)Serial` falso com os motores armados. Acompanhar nos próximos testes; se voltar, investigar a detecção de link do USB-Serial-JTAG.
- I2C do mux (SDA 20, SCL 21) com as duas linhas presas em nível baixo, com a IMU desconectada. Ontem o mux respondia em 0x70. Suspeita: mux sem 3,3 V ou curto após a remontagem. Não afeta os motores.

## 2026-12-16 23:00 — holodex-p4 2.2.0/2.2.1: sinal das rodas e falso link perdido

- **2.2.0:** `V 0.05 0 0` (frente) mandou `cmd_hz = -849,-849,849,849`: a tabela de cinemática ainda tinha o sinal elétrico do robô antigo (o "+" girava as rodas da esquerda para trás). Na placa P4 todo motor rola para a frente no "+" (teste roda por roda). Agora o protocolo inteiro (`W`, `V`, `cmd_hz`/`act_hz`/`pos`) fala "+ = rola para a frente", e o sinal elétrico fica no firmware (`SIGN <máscara>`, NVS, 0 na placa P4). Runtime (`MOTOR_MAP`) e client (`FWD`) passaram a +1 em todas as rodas. Commit 34be82a.
- Robô no chão: strafe +y a 0,05 m/s por 3 s foi para a esquerda (correto, rodas FL/RR para trás, RL/FR para a frente). Strafe −y a 0,35 m/s (1,5 s de comando, rampa de 0,9 s) andou ~37 cm de passos. O `STOP` é parada de emergência (forceStop, de 0,35 m/s a zero em <0,15 s) e o robô parou bruscamente; parada normal agora é `V 0 0 0` (rampa). Strafe +y a 0,35 m/s, ~2 m de passos (34295 por roda), parada em rampa de ~1,2 s.
- **2.2.1:** `link_stops` subiu para 3 de novo no meio do strafe de 2 m (`stop=link`, o próximo `V` religou). Causa no core Arduino (HWCDC.cpp): com `setTxTimeoutMs(0)`, uma escrita que não cabe inteira no ring de TX põe `connected = false`, e `(bool)Serial` pisca. A detecção de link agora usa `HWCDC::isPlugged()` (SOF do host, `usb_serial_jtag_is_connected`); programa travado no host continua coberto pelo watchdog de 500 ms. Gravado na P4 (`CFG fw=holodex-p4 2.2.1 flip=5 sign=0`).

## 2026-12-16 23:05 — chão: o comando de giro anda para frente (montagem das rodas)

Testes no chão com a 2.2.1 (`sign=0`), todos com parada em rampa e `link_stops=0` (correção do link confirmada):

| Comando (sentido "+ = rola para frente" do firmware) | Rodas (FL, RL, FR, RR) | O robô fez |
|---|---|---|
| `V 0 0.35 0`, ~2 m | −, +, +, − | foi para a esquerda, reto |
| `V 0 0 1.0` / `0.3` / `1.5` | −, −, +, + | **foi para frente** (5 m a 0,58 m/s, "foi bom") |
| `V 0.1 0 0` | +, +, +, + | movimento estranho |

Rodas para trás não empurram o robô para frente em roda mecanum (a força de tração tem componente no sentido do aro), então no padrão de giro as rodas da esquerda estavam de fato rolando para frente: o "+" elétrico dos motores da esquerda gira a roda para trás. É o mesmo sinal do robô antigo (`FWD = -1,-1,+1,+1`, medido em 2026-12-04); a leitura "todas para frente" do teste suspenso provavelmente se enganou nas rodas da esquerda (efeito visual dos roletes). Com só isso, porém, o strafe daria rodas reais (+, −, +, −), que numa montagem em X padrão não move o robô. A única montagem consistente com as três observações: **sinal elétrico da esquerda invertido e rodas FL/RL trocadas** (tipo de rolete s = +1, −1, +1, −1 em FL, RL, FR, RR, em vez do X padrão −1, +1, +1, −1). Nela: giro → frente pura; strafe → +y puro; frente → (−1)·vx + giro (ré com giro, o "estranho").

Correção proposta (pendente, o robô ficou parado): trocar fisicamente as rodas FL e RL e gravar `SIGN 3` (+ `REBOOT`). Não corrigir só no software: as políticas são treinadas com o X padrão, e na montagem atual as rodas da esquerda quase não contribuem para o giro (lx ≈ ly). Conferência visual: os roletes da FL e da FR devem ser espelhados, não paralelos. Depois, validar devagar no chão: frente, strafe para a esquerda e giro.

## 2026-12-16 21:45 — eval_lab parcial (19 de 26 níveis) e s21 na fila

`runs/eval_lab.txt` (bb8, 2048 robôs, base 41), ainda rodando. Faltam rope, drag, side_load, weak_wheel, soap_rope, chaos e chaos_bad.

| Nível | teacher | kf | s15 | s17 | s18a | s18b | s19 | s19r |
|---|---|---|---|---|---|---|---|---|
| nominal | 3.7 | 7.7 | 9.4 | 11.9 | 10.6 | **8.2** | 12.9 | 9.9 |
| clean | 3.0 | 6.2 | 5.7 | 4.5 | **4.5** | 5.7 | 5.5 | 5.0 |
| patch | 5.3 | **12.6** | 14.4 | 16.3 | 15.0 | 13.8 | 17.2 | 14.7 |
| push | 3.7 | **7.8** | 9.5 | 11.7 | 10.3 | 8.2 | 13.0 | 9.6 |
| tilt | 3.7 | **8.0** | 9.3 | 11.8 | 10.5 | 8.2 | 13.0 | 9.9 |
| blind | 3.6 | 41.3 | **29.9** | 40.0 | 41.6 | 41.9 | 43.8 | 42.8 |
| yaw_scale | 3.6 | 32.8 | **10.8** | 13.3 | 35.1 | 33.6 | 31.1 | 32.4 |
| moving_obj | 3.6 | 35.4 | **21.1** | 24.2 | 24.5 | 32.9 | 26.7 | 27.9 |
| low_slip_bad | 2.8 | 18.8 | 10.5 | **8.7** | 9.5 | 17.7 | 11.4 | 11.6 |
| soap | 10.3 | **16.9** | 17.4 | 18.8 | 17.7 | 17.3 | 20.1 | 17.4 |
| puddle | 27.3 | **46.1** | 49.3 | 49.1 | 47.9 | 47.4 | 49.4 | 47.3 |
| bumps | 4.5 | **10.6** | 11.6 | 13.8 | 12.6 | 11.1 | 15.0 | 12.4 |
| push_hard | 4.0 | **9.6** | 11.0 | 12.6 | 11.3 | **9.6** | 13.5 | 10.8 |

(J; negrito = melhor entre kf e students; nenhuma queda. Outros níveis no arquivo: all_bad, switch, mid_slip, low_slip, patch_push, clean_patch seguem o mesmo padrão.)

Observações (parciais):
- **s19 (receita com as perturbações de laboratório no treino) piorou em tudo**, inclusive nos níveis de laboratório que treinou (soap 20.1, bumps 15.0, push_hard 13.5, todos piores que kf e s17). E **perdeu o ganho de odometria** do s17 sem nenhuma penalidade: yaw_scale 31.1 (s17 13.3), low_slip_bad 11.4 (8.7). Treinar sob perturbação física forte apagou a correção de odometria em 500 iterações (|e| de treino 14.9 cm vs 7.7 do s17).
- s19r (res-l2 0.03) fica entre s19 e kf no nominal (9.9) e também sem ganho de odometria.
- Nos níveis de laboratório até aqui, **nenhum student ganha do kf** (s18b empata em push_hard). O teacher ganha de todos com folga (soap 10.3 vs 16.9, bumps 4.5 vs 10.6): a informação privilegiada resolve, o histórico do student ainda não.
- O student mais forte em odometria continua sendo o s15/s17 (blind, yaw_scale, moving_obj, low_slip_bad: 2–3x melhor que o kf).

Mudança na fila: como a base do s20 (receita s19) perdeu os ganhos de odometria, a penalidade calma sozinha não deve trazê-los de volta. Acrescentado o **s21 = receita do s17 (sem perturbações de laboratório) + `--res-l2 1.0 --res-l2-calm`**, que mira o "empata com o kf no nominal e mantém os ganhos do s17". O tmux `s20` (ainda esperando o S19DONE, nada rodando) foi trocado pelo `s20b` (`run_s20b.sh`, log `s20b.log`): s20, s21 e um único eval_s20 com kf, s15, s17, s18b, s19, s19r, s20 e s21 → S20DONE. ETA: eval_lab ~23:30, s20 ~02:00, s21 ~04:30, eval ~10:00 de 2026-12-17.

## 2026-12-16 22:45 — teacher11: corda e arrasto no vetor privilegiado

Por que o s19 foi mal: o student é ajustado por PPO com o crítico do teacher10, e o vetor privilegiado do crítico não tem a corda nem o arrasto (atrito, carga, CoM, torque com a roda fraca, erros e twist, sim). No s19 o robô era puxado e freado sem o crítico enxergar a causa, então as vantagens viram ruído justamente nesses trechos. O teacher10 também nunca treinou com corda, arrasto ou piso < 0.3 (mesmo assim ganha do kf com folga: soap 10.3 vs 16.9).

- `EnvCfg.priv_wrench` (desligado por padrão): acrescenta 4 valores no fim do vetor privilegiado: força da corda no referencial do robô /20 N (2), o torque dela em z /5 N·m e o coeficiente de arrasto /20. No fim, para teachers antigos continuarem com a sua fatia (`load_policy` já corta e completa).
- `train_teacher.py`: `--env` (como no finetune) e, ao retomar um checkpoint com menos entradas, expande a primeira camada do ator e do crítico com pesos zero nas entradas novas (normalizador com média 0 e variância 1; Adam reiniciado). Salva `priv_wrench` no checkpoint.
- `finetune_student.py` e `odom_stress.py` montam o ambiente com `priv_wrench` quando o teacher dado tem.
- Smoke CPU na bb8 (`smoke_t11.sh`): teacher10 expandido de 40 para 44 entradas e 2 iterações com as perturbações de laboratório; avaliação nominal/rope rodou (teacher 3.9 / 14.1, kf 7.4 / 26.8, 32 robôs); finetune de student com o crítico de 44 entradas rodou (FT_EXIT=0).

Fila na bb8 (tmux `s20c`, `run_s20c.sh`, log `s20c.log`; troca o `s20b`, que só esperava): s20, s21, **teacher11** (teacher10 it 1800 + 600 iterações com as perturbações de laboratório do s19 e `priv_wrench=1`, código `sim/genesis/rl_t11`), **eval_t11** (teacher11 vs kf nos 26 níveis, base 41, comparável ao teacher10 do eval_lab) e eval_s20 → S20DONE. ETA: eval_lab ~23:30, s20 ~02:00, s21 ~04:30, teacher11 ~06:30, eval_t11 ~08:00, eval_s20 ~14:00 de 2026-12-17.

Próximo passo se o teacher11 for melhor no laboratório: students ajustados com o crítico do teacher11 (receita s21 e receita s19), para separar "o crítico não enxergava" de "o histórico do student não basta".

## 2026-12-17 14:30 — robô: rodas FL/RL trocadas + SIGN 3, testes de chão em velocidade

- Após a troca física das rodas FL↔RL: `SIGN 3` + REBOOT → `sign=3 ms=-1,-1,1,1` (fw 2.2.1, flip=5).
- Frente `V 0.1 0 0` 2 s (2x): reto, 3472 passos/roda (~0,20 m).
- Frente `V 0.35 0 0` 8 s: reto, ~2,83 m; acoplador aguentou.
- Frente `W 9.67×4` (0,58 m/s na roda) 8,6 s: ~5,05 m; aguentou (ontem o acoplador quebrou nesse teste).
- Frente `W 11.667×4` (0,70 m/s, ~max_hz 12000) 8 s: ~5,7 m de ~6,2 m previstos — 2 link_stops falsos (ttyACM nunca caiu na Orange Pi); parada em rampa.
- Strafe `V 0 0.35 0` (+y): **robô foi para a direita** com o padrão de rodas FL−,RL+,FR+,RR− (correto para X). Comando −y foi para a esquerda (correto ao olho), mas com mais 2 link_stops falsos a 0,35 m/s.
  → strafe com sinal trocado: roletes provavelmente montados em "O" em vez de "X". Correção pendente: `inv_vy` na NVS ou trocar rodas esquerda↔direita. Giro ainda não validado (deve confirmar o diagnóstico).
- Strafe rápido `W 11.667,-11.667,-11.667,11.667` 2,5 s: ~1,78 m, sem link_stops; encaixes aguentaram.
- IMU: `[IMU] ok=0` — mux responde (0x70, linhas ok), IMU não detectada.
- `isPlugged()` ainda oscila em movimento → fw 2.2.2 (fonte commitada, **não compilada/gravada**: notealls fora do ar): perda de link só após 200 ms contínuos.
- 15:00: fw 2.2.2 gravado (config preservada: sign=3, flip=5). Bancada sem motores, 60 s a 11884 Hz com strafe: link_stops=0, wd_trips=0. Astra Pro na Orange Pi: depth 16UC1 640x480, RGB 640x480 e PointCloud2 (307200 pts) verificados por `~/orb/scripts/test_camera.sh`.
- Rodas: o usuário confirmou ao olho que os roletes estão montados espelhados ("O"). Isso também anula o giro (braço lx−ly ≈ 0,005 m), então a correção é mecânica: trocar rodas esquerda↔direita (FL↔FR, RL↔RR); SIGN 3 continua válido.
- 15:40: fw 2.3.0 — comando `LIM max_hz max_acc max_vx max_vy max_w` (grava NVS e aplica na hora; `LIM RESET` volta aos padrões no REBOOT); teto de max_acc 30000 → 100000 (também no `ACC`). Objetivo: igualar o firmware ao sim (MAX_W 25 rad/s = 25465 Hz, MAX_DW 50 rad/s² = 50930 Hz/s; hoje o firmware é 11,8 rad/s e 5,9 rad/s²). Bancada sem motores com `LIM 25500 51000 1.5 1.5 3.9`: frente, strafe e giro chegam a 25478 Hz em ~0,5 s, link_stops=0. NVS devolvida aos padrões (12000 Hz, 6000 Hz/s, 0,35 m/s) até validar no chão subindo aos poucos (torque do NEMA 23 cai com a velocidade; acoplador).
- 16:10: IMU (BNO086) conectada à P4: detectada em 0x4B no canal 2 do mux. O stream perdia ~2/3 das amostras e cortava linhas no meio (buffer TX USB de 256 B com timeout 0). fw 2.3.1: `setTxBufferSize(16384)` e só escreve linha inteira (o resto espera na fila; estouro conta em `dropped`). Depois: gyro 99,9 Hz, accel 63,8 Hz, quat 50,0 Hz recebidos na Orange Pi, nenhum buraco >1,5x o período, dropped=0. Parado: |accel| ≈ 9,90 m/s². Eixos ainda não conferidos.
- 19:50: robô remontado (IMU colada ~5 cm atrás do centro, câmera no suporte). Rodas uma a uma (W +1 rad/s, 2 s): FL, RL, FR, RR nessa ordem, todas para frente. No chão, 0,1 m/s e 0,3 rad/s (~10 cm de roda cada), confirmados ao olho: frente → frente; `V 0 0.1 0` → **strafe para a esquerda (sinal certo agora)**; `V 0 0 0.3` 1 s → giro anti-horário, IMU +17,5° (giroscópio integrado e quaternion; comando 17,2°). Gyro z do sensor = guinada do robô, positivo anti-horário (igual ao sim). Eixos x/y do acelerômetro ainda não separados (0,35 m/s² some na vibração). IMU parada: gravidade (−0,19, −0,41, +9,68), ~2,6° de inclinação.
- Carga: câmera + GICP (29,8 Hz, ICP 13–21 ms, TF câmera provisória) + stream da IMU por ~10 min: P4 sem reset, link_stops 0, IMU 0 perdas; Orange Pi load ~1,8, 55–57 °C. Falta testar com os motores girando.
- 20:15, sala do OptiTrack: depois de religar a chave, a câmera subiu só com o RGB (2bc5:0501); a profundidade (0403) só voltou reconectando o USB da câmera (suspeita: corrente na partida). A IMU tinha travado o I2C (sda/scl LOW) após os strafes e voltou só com o religamento.
- Quadrado de 40 cm a 0,2 m/s (frente, direita, trás, esquerda) + giro de 90° anti-horário, GICP reiniciado com o robô parado, TF da câmera **provisória** (base_link→camera_link x 0,2 z 0,2):

| Trecho | Rodas | GICP | IMU (yaw) |
|---|---|---|---|
| frente | dx +0,412 | dx +0,443 dy +0,016, +0,5° | +0,7° |
| direita | dy −0,411 | dx −0,038 dy −0,433, +0,6° | +0,7° |
| trás | dx −0,411 | dx −0,439 dy −0,053, +1,4° | +0,4° |
| esquerda | dy +0,411 | dx +0,051 dy +0,482, −1,5° | −0,6° |
| giro 90° | +93,5° | +88,0° (com 0,40 m de translação falsa) | +92,4° |

  * GICP mede ~7–17% a mais que as rodas por trecho, mas fecha o quadrado a ~2 cm. A translação de 0,40 m no giro puro é a TF errada (braço da câmera): precisa da posição real da câmera.
  * OptiTrack: o cliente parou de atualizar depois do 1º trecho (dado velho); no total o Motive deu +94,5° de yaw no giro. Nos strafes anteriores ele deu 28,9 e 21,8 cm contra 31 cm das rodas e 32,6 do GICP: escala do OptiTrack suspeita, pendente de trena.
  * Mapa: `/icp/save_map` → 12637 pontos (`~/submap_cloud.ply` na Orange Pi).
- 20:23: giro de 360° anti-horário (0,5 rad/s, 12,6 s), mesmo GICP sem reiniciar: rodas +363,3°, IMU +358,7°, GICP ~+353° (yaw final 87,6° vs inicial 94,5°, ou seja 7° a menos numa volta) e 0,74 m de translação falsa (TF da câmera provisória). OptiTrack: cliente com dado velho de novo (inválido). Mapa após a volta: 35259 pontos (`mapa_gicp_20261217_giro360.ply`, ~1,1 MB), copiado junto com o do quadrado para `~/holodex_mapas/` no notebook.
- Pendências desta sessão: posição real da câmera (x, y, z, inclinação) para a TF; cliente NatNet que congela no script de teste (o `natnet.py` sozinho continua recebendo); trena para desempatar a escala GICP × rodas × OptiTrack; reset da IMU por GPIO (travou o I2C); corrente da câmera na partida (profundidade não enumera ao religar a chave).
- 20:35: mapa denso. `hwlab/mapping/dense_rec.py` grava a profundidade crua (640x480) + pose do `/icp/odom` a ~5 Hz durante um giro de 360° a 0,3 rad/s (153 quadros, 6,5 MB comprimido); `dense_merge.py` reprojeta offline (0,4–5 m), junta com voxel e exporta PLY Y-up colorido por altura. Giro: rodas +361,2°, IMU +358,4°, **GICP ~338° (perdeu 22,5°)**. Mapas: 1 quadro cru (157k pts), GICP 1 cm (3,2M), giro ideal pela IMU 1 cm (3,4M), GICP 5 mm (8,9M), em `~/holodex_mapas/` no notebook. A TF da câmera provisória borra os dois mapas de 360°; o de 1 quadro mostra o limite do sensor.
- Religar a chave com <1 s desligado provavelmente causou a IMU travando o I2C e a profundidade da Astra não enumerando (capacitores não descarregam, sem power-on reset limpo). Esperando ~10 s, tudo subiu de primeira.

## 2026-12-17 22:15 — OptiTrack corrigido, odometria × verdade
- **Causa do OptiTrack "congelado":** Motive 1.10 em unicast para de mandar após ~5 s (305–321 quadros) sem keep-alive; o `natnet.py` só mandava se achasse que era unicast, e o padrão era multicast. Agora manda sempre que o servidor não declara multicast (commit desta sessão). 12 s: 740 quadros, sem parar.
- Trechos de 30 cm a 0,2 m/s, GICP com TF da câmera provisória, OptiTrack sem nenhuma perda de rastreio:

| Trecho | Rodas | OptiTrack | GICP | Yaw: IMU / OptiTrack / GICP |
|---|---|---|---|---|
| frente | 0,309 | 0,324 | 0,330 | +0,0 / +0,1 / −0,0° |
| trás | 0,310 | 0,323 | 0,341 | +0,3 / +0,4 / +0,2° |
| esquerda | 0,309 | 0,311 | 0,370 | +0,1 / +0,3 / −0,8° |
| direita | 0,310 | 0,312 | 0,369 | +0,2 / −0,3 / +1,1° |

  * Frente/trás: o robô anda ~4,5% a mais que as rodas dizem (raio efetivo ~6,27 cm, ou escala do OptiTrack); strafe bate com as rodas (+0,6%), o que com raio 6,27 cm seria ~4% de escorregamento lateral. Trena ainda necessária para separar.
  * GICP: +2–6% na frente, **+19% no strafe** em relação ao OptiTrack, e ±1° de yaw no strafe. A IMU fica a <0,5° do OptiTrack.
- 22:45: TF real da câmera (base_link→camera_link x 0,24, z 0,11; base_link no eixo das rodas, câmera a 17 cm do chão); IMU a 3,5 cm atrás do centro (imu_link x −0,035). Novo `hwlab/mapping/p4_bridge.py` (dono da serial da P4: publica `/imu/data` ~79 Hz e `/odom/wheel` 20 Hz, recebe `/holodex/cmd`) e `odom_legs.py` (trechos com rodas × GICP × IMU × OptiTrack, log JSONL). GICP agora usa giroscópio + rodas como chute inicial.

| Trecho | Rodas | GICP | OptiTrack | Yaw: rodas / GICP / IMU / OptiTrack |
|---|---|---|---|---|
| frente 1 m (sem IMU/rodas no GICP, cena aberta ~260 pts) | 1,016 | 1,182 | 1,056 | 0 / +4,1 / +1,0 / +0,9° |
| trás 1 m (com IMU+rodas) | 1,007 | 1,131 | 1,045 | 0 / −0,0 / −0,2 / +0,3° |
| giro 360° 0,3 rad/s | — | 0,472 m falsos | 0,002 | 360,8 / 359,0 / 356,2 / 360,8° |
| frente 1 m | 1,007 | 1,191 | 1,048 | 0 / +6,0 / −0,3 / +1,0° |

  * Com o giroscópio, o GICP passou de 338° para 359° na volta (OptiTrack 360,8°). Ainda acumula 0,47 m de translação falsa numa volta e erra +8 a +14% na distância (strafe antes: +19%). Como o erro é de escala e aparece mesmo com a TF real, a suspeita principal passa a ser a **escala da profundidade da Astra** (todo o cenário escalado → translação escalada). Teste: distância câmera→parede pela trena × profundidade medida.
  * OptiTrack × rodas: +3,8% e +4,1% em 1 m (antes +3,9% e +4,5%): consistente; raio efetivo ~6,24 cm ou escala do Motive. Falta a trena.
  * IMU integrada pela ponte: 356,2° na volta (antes 358,4–358,7° lendo a serial direto); a ponte entrega ~79 Hz de 100, a investigar.
- 22:55: câmera reiniciou sozinha às 22:39 ao levar o robô até a parede (as duas interfaces USB da Astra caíram e voltaram em 1 s; o driver não se recupera, precisou relançar). Parede a **1,65 m pela trena** (da frente da câmera): profundidade da Astra dá 1,713 m (mediana 40x40 no centro) e 1,694–1,702 m pelo ajuste de plano (resíduo 8–16 mm, ângulo 2–5°, ruído temporal 4,8 mm). A profundidade lê **~3–4% a mais** (2–3% descontando ~1–2 cm entre a frente da câmera e a origem da profundidade). Explica só parte do +8–14% do GICP; o resto deve ser do próprio ICP (voxel 0,15 m, stride 8).
- 23:00, parede (régua de 1 m para o ponto de trás; o ponto inicial foi medido com uma régua de 30,5 cm contada como 30 → 167,5 cm, a refazer): profundidade (ajuste de plano) 169,6–170,2 cm no ponto inicial, 206,6 cm no ponto de trás (régua: 202 cm, a remedir). Com 0,5 m para trás e volta, a profundidade repetiu ao mm no ponto inicial.
- **Câmera reinicia com os motores:** 3 quedas USB da Astra (22:39 ao carregar o robô, 22:48 e 22:58 durante movimentos de 0,5 m para trás; um movimento para frente passou sem queda). No de 22:58 o robô andou só ~37 cm (pela profundidade) dos 51,6 cm comandados e a ponte registrou +0,67 m (leitura de passos corrompida). Suspeita forte: queda de tensão no step-down compartilhado (ou ruído dos drivers no USB). `p4_bridge` agora rejeita saltos de passos impossíveis.
- 23:15, escala da profundidade com régua de 1 m: ponto A 166–167 cm, câmera 168,7–169,5 cm (plano); ponto B 203 cm (±1), câmera 207,2–207,6 cm. Δrégua 36,5 cm × Δcâmera 37,7–38,9 cm → escala **+4% (faixa 0 a +8% pela incerteza da régua)**; diferença absoluta 2,7 (A) e 4,4 cm (B). Origem da profundidade alguns cm dentro da câmera + escala de poucos %: não explica sozinho o +8–14% do GICP. Medida melhor: dentro da área do OptiTrack, com base maior. Esta vinda para frente (~38 cm) foi sem queda da câmera.
- 23:30: `pointcloud_filter_component` ganhou `depth_scale` (multiplica x, y, z; padrão 1.0). Config `pointcloud_odometry/config/params_fino.yaml`: stride 4 (era 8), depth_scale 0.96, voxel do submapa 0,08 m (era 0,15), keyframe 0,10 m, max_corr_dist 0,20 m. Parado: ICP 3,7–3,9 ms (folga grande a 30 Hz). Ainda não avaliado em movimento.
- 23:50, rodas no ar: **a Astra cai no ENABLE** (o operador viu o projetor apagar no instante do ENABLE, antes de girar; 2 desconexões USB no 1º ENABLE, câmera morta no resto). fw **2.3.2**: ENABLE escalonado (150 ms entre drivers). Depois: 5 ENABLE/DISABLE sem queda; trechos no ar frente 0,2/0,35, strafe 0,35 sem queda, mas caiu no giro a 1,0 rad/s (4º ENABLE do teste, roda a ~6,5 kHz). Mitiga, não resolve: corrente de partida dos drivers derruba o 5 V/terra compartilhado. Correção de hardware necessária (capacitor na entrada dos drivers e do XL4015, fiação em estrela da bateria, alimentação separada para Pi+câmera, ferrite no USB).
- 00:20 (18/12): capacitor de 1900 µF na saída de 5 V do XL4015 (um primeiro, ligado por engano no lado da bateria, estourou; Orange Pi reiniciou, P4/IMU/câmera checados ok depois). Com o capacitor + fw 2.3.2: 5 ENABLE/DISABLE e 7 trechos com rodas no ar (frente 0,2/0,35, strafe 0,35, trás 0,35, giro 1,0/±1,5 rad/s, cada um com seu ENABLE): **0 quedas USB, profundidade 29,6–29,8 fps em todos**. Antes caía no 1º ENABLE. Falta confirmar no chão (carga real).

## 2026-12-18 00:40 — percurso gravado no OptiTrack (quadrado de 1 m à esquerda + giro)
- 5 V mínimo medido pelo operador: **4,933 V** durante a aceleração dos motores (com 1900 µF). Nenhuma queda USB da câmera no percurso inteiro.
- Gravação `~/load_test/runs/quadrado_20261218a` (rosbag 1,3 GB, 73 s: profundidade crua 30 Hz + camera_info, `/imu/data`, `/odom/wheel`, `/icp/odom`, TF, comandos) + `_mocap.csv` (OptiTrack 60 Hz, `hwlab/mapping/mocap_log.py`) + `_legs.jsonl`. GICP ao vivo com `params_fino.yaml`:

| Trecho | Rodas | GICP | OptiTrack | Yaw rodas / GICP / IMU / OptiTrack |
|---|---|---|---|---|
| frente 1 m | 0,927 | 1,001 | 0,966 | 0 / +0,5 / +1,9 / +1,0° |
| esquerda 1 m | 1,016 | 1,037 | 1,039 | 0 / −0,5 / +1,9 / +0,1° |
| trás 1 m | 1,007 | **0,571** | 1,053 (153 amostras inválidas) | 0 / +0,4 / −0,6 / (inválido) |
| direita 1 m | 1,007 | 1,117 (recupera o trás) | 1,018 | 0 / +1,0 / +0,7 / +0,2° |
| giro 360° 0,5 rad/s | 363,3° | 357,8° | 363,0° | IMU 357,5° |

  * Frente e esquerda: GICP a +3,6% e −0,2% do OptiTrack (antes +8 a +19%). No trás o GICP rejeitou quadros e foi para dead-reckoning (38 TRACKING_LOST no log; um "salto cinemático" descartado) e o OptiTrack perdeu o corpo rígido por ~2,5 s. Os portões de rejeição do GICP são o próximo ajuste, offline, com esta gravação.
  * O 1º trecho andou menos (0,927/0,966): o ENABLE escalonado bloqueia ~450 ms no início.
  * IMU: 357,5° numa volta de 363° (−1,5%); o gyro z subestima ou a ponte perde amostras (~79 Hz de 100).
- Repetição `quadrado_20261218b` (bag 52 s, 1513 quadros de profundidade, 0 quedas USB, OptiTrack sem amostras inválidas), GICP reiniciado com `params_fino.yaml` (começou com só 29% de inliers):

| Trecho | Rodas | GICP | OptiTrack | Yaw rodas / GICP / IMU / OptiTrack |
|---|---|---|---|---|
| frente 1 m | 0,916 | 0,976 | 0,955 | 0 / −1,0 / −0,7 / +0,8° |
| esquerda 1 m | 1,017 | 0,997 | 1,034 | 0 / +0,2 / −0,4 / 0,0° |
| trás 1 m | 1,006 | 1,039 | 1,049 | 0 / −0,1 / +2,1 / −0,1° |
| direita 1 m | 1,006 | **1,942** | 1,022 | 0 / **+19,8** / +3,1 / +1,6° |
| giro 360° | 362,0° | **+45,4° (divergiu)** | 360,6° | IMU 355,9° |

  * Nas duas rodadas, as rodas ficam ~4,3% abaixo do OptiTrack na frente/trás e ~1,7% no strafe (exceto o 1º trecho, encurtado pelo ENABLE escalonado): é repetível, então é calibração (raio efetivo ~6,26 cm na frente/trás; strafe com ~2,5% de escorregamento relativo).
  * GICP: bom em 3 de 4 trechos (−3,6% a +2,2%), mas **divergiu** no strafe à direita e no giro desta rodada (144 TRACKING_LOST). Não é confiável ainda; ajustar portões/recuperação offline com as duas gravações.
  * IMU: −1,3% a −1,5% de escala no giro nas duas rodadas, e ±2–3° de deriva nos trechos retos (a ponte entrega ~79 Hz de 100: investigar).
  * **Observação do operador:** na rodada `b` uma pessoa que devia ficar parada andou na cena num dos trechos finais. Provável causa (ao menos parcial) da divergência do GICP no strafe à direita/giro: objeto dinâmico grande no campo de visão. Ao ajustar offline, tratar `b` (fim) como caso com objeto dinâmico, não como falha pura dos portões.

## 2026-12-18 — modelo de falha do GICP no giro (`gicp_v3`, `--odom-mix-v 3`)
- Motivo: no real (quadrado + giro de 360° a 0,5 rad/s, 2 rodadas no OptiTrack) o GICP perdeu o rastreio em 1 de 2 giros, e a falha **nem sempre foi sinalizada**: a rodada `b` terminou com 44° de erro de yaw após o giro e 0,9 m / 20° no strafe. O modelo anterior (`gicp_v2`) só perdia por rotação acima de 0,7 rad/s, sempre marcava a perda (válido = 0) e o salto de relocalização era de ~10–30°.
- `Odom` (`train_student.py`) ganhou a **divergência silenciosa**: uma fração `silent_p` das perdas não é reportada (válido continua 1); enquanto dura, o casamento perde `silent_miss` da rotação (também na velocidade angular medida) e soma `silent_pos` da distância numa direção errada fixa; ao terminar **não há salto de correção**, o erro fica. Uma divergência silenciosa só termina pelo retorno da direção depois de ter se afastado > 90° (senão, em giros lentos, "voltava" logo após `lost_min_s`), ou pelo teto `lost_max_s`.
- Preset `gicp_v3` = `gicp_v2` + perda por rotação a partir de 0,3 rad/s (~0,1 por rad), `silent_p` 0,5, `silent_miss` 0,4, `silent_pos` 0,4, `lost_max_s` 4 s, cauda de salto maior (p 0,2, ×4).
- `MIX3` (`--odom-mix-v 3`, gravado no checkpoint; ausente = 2, checkpoints antigos inalterados): `lost_w_thresh` 0,7→0,25 rad/s conforme a qualidade, `lost_w_rate` 0–0,3, `silent_p` 0–0,7, `silent_miss` 0,2–0,8, `silent_pos` 0–0,8, saltos até 0,35 m / 0,25 rad (σ, antes da cauda).
- Teste (`test_odom.py`, bb8, 4096 robôs, uma volta a 0,5 rad/s + 5 s parado):

| | `gicp_v2` | `gicp_v3` | real (2 rodadas) |
|---|---|---|---|
| perdeu no giro | 10% (só a taxa de translação) | 53% | 1 de 2 |
| silenciosa | — | 30% (57% das perdas) | ≥1 (rodada `b`) |
| erro de yaw mediano após divergência silenciosa | — | 45° | 44° |
| erro > 20° quando a perda foi sinalizada | — | 4% | — |

  `MIX3`: 10% dos robô-passos em divergência silenciosa num percurso misto; `MIX` (v2) continua com 0%. Os testes antigos (`gicp`, `gicp_v2`, ideal, cadência) passam iguais.
- Calibração provisória (2 giros). Ao reproduzir as gravações (`quadrado_20261218a/b`): medir quantos quadros divergentes saíram como válidos e o |ω| em que começou, e ajustar `silent_p`/`silent_miss`/limiar.
- Por que importa para o artigo: o BNO086 mediu 356° enquanto o GICP marcava 45°; a discordância é observável. Um aluno com memória (`--mem`) pode aprender a desconfiar do GICP; o Kalman com covariância fixa confia nele. Próximo: avaliar kf × alunos atuais com `gicp_v3` num cenário de giros (sem treinar), depois treinar com `--odom-mix-v 3`.

## 2026-12-18 — argumento do artigo: generalização simulador → real
- Decisão: o artigo defende que o sistema treinado só no simulador generaliza para o robô real (regras no bloco do
  topo deste arquivo). Primeiros passos: amanhã (18/12) o Kalman e um aluno rodam no robô o mesmo quadrado de 1 m +
  giro de 360° gravado ontem, com odometria do OptiTrack degradada para parecer o GICP; o mesmo percurso entra na
  fila do bb8 no simulador para a tabela simulador × real. Depois: GICP real no laço e as perturbações do laboratório.
- Firmware antigo (`legacy/main`): aceleração padrão 6000 passos/s² (5,9 rad/s²), máximo aceito 30000 (29,5 rad/s²);
  o firmware original usava 10000. O simulador usa 50 rad/s² (≈51000). O runtime fica em 30000 (o maior já testado no
  chão, 2026-12-15) e aceita `--fw-acc 51000` (nunca testado). Diferença declarada no artigo; é igual para aluno e
  Kalman, então não favorece nenhum dos dois.
- Raio: o simulador usa 0,0625 m; o raio efetivo medido no OptiTrack (2026-12-18) é ~0,0626 m. O erro de ~4% das
  rodas é só do firmware (0,06 m); o runtime da política manda velocidade por roda e não depende dele.
- GICP real no laço da política (decisão do operador: não usar o OptiTrack degradado como se fosse GICP): `sources.GicpOdom`
  lê `/icp/odom` e publica `/imu/data` e `/odom/wheel` (o runtime é dono da serial, sem `p4_bridge`);
  `hwlab/runtime/gicp_up.sh` sobe câmera + TFs + GICP; `run.py --odom gicp --truth optitrack` usa o OptiTrack só como
  verdade. Conferido localmente com ROS falso (origem, troca de referencial, rodas, IMU); falta rodar na Orange Pi.
- Aceleração: o operador lembra de ter usado ~60k passos/s² no firmware antigo, ajustado à mão e sem commit; no git
  o legacy é 6000 (e o código do legacy limitava o valor a 30000 em `stepper.cpp`).
- Motores (operador): NEMA 23 que puxam até ~30 W cada, ~140 W no máximo com as 4 rodas; ele lembra de ter subido a
  aceleração à mão para ~40–50k passos/s² em alguns testes antigos sem problema. Reforça que 51000 (a rampa do
  simulador) é viável; testar primeiro com as rodas no ar.
- Runtime: com `--odom gicp --truth optitrack`, abortar por odometria inválida só após 8 s (3 s nos outros casos).

## 2026-12-17 22:50 — fila da noite no bb8 (tmux `night18`, `run_night18.sh`, código `rl_v3b` = 10eb6fc)
- Rodando antes: `eval_spin` (kf, s15, s17, s20, s21 em nominal, `spin_fail`, `spin_silent`; tmux `spin`).
- Depois, em ordem:
  1. `eval_lab`: o percurso do robô real no simulador (`--scen lab_square,lab_spin`: lados de 1 m a 0,25 m/s e uma volta
     a 0,5 rad/s) para kf, s15, s17, s20, s21 em nominal, clean, low_slip, yaw_scale, spin_fail, spin_silent. É o lado
     simulado da tabela simulador × real.
  2. `s22` = receita do s21 (residual, `--res-l2 1.0 --res-l2-calm`) + `--odom-mix-v 3` (divergência silenciosa do GICP).
  3. `s23` = receita do s17 + `--odom-mix-v 3`.
  4. `eval_s22` (kf, s17, s21, s22, s23; 12 níveis com spin_fail/spin_silent) e `eval_s22_lab` (percurso do robô).
- Smoke (256 robôs): checkpoint grava `mix_v=3`; avaliação com `--scen` roda. No smoke de `spin_fail`, o kf errou só
  2,3° de direção no `lab_spin` — o Kalman parece se apoiar na IMU no giro; conferir na avaliação completa.

## 2026-12-18 09:15 — resultados da noite: eval_spin, eval_lab, s22, s23, eval_s22 (e eval_t11)
Fila completa sem erros (`NIGHT18DONE` 07:14). Arquivos no bb8: `runs/eval_{spin,lab,s22,s22_lab,t11}.txt`. 2048 robôs divididos
entre os controladores (~290 por controlador no `eval_s22`). O intervalo ± é de 95% entre robôs; **não** inclui a variação entre
sementes de treino (s22 e s23 têm uma semente só). Todos os erros são do **fim** do percurso.

J médio (menor é melhor):

| Nível | kf | s17 | s21 | s22 (s21+mix3) | s23 (s17+mix3) |
|---|---|---|---|---|---|
| nominal | **8.0** | 11.6 | 8.4 | 8.4 | 10.0 |
| clean | 6.2 | **4.6** | 5.4 | 5.3 | 4.7 |
| low_slip | 6.3 | 5.3 | 5.5 | 5.5 | **5.1** |
| all_bad | 20.1 | 18.7 | **18.1** | 18.2 | 19.5 |
| blind | 41.4 | 39.9 | 42.2 | 42.8 | **35.2** |
| switch | 10.2 | 12.6 | 10.3 | 10.2 | 11.5 |
| yaw_scale | 32.5 | 12.8 | 33.2 | 33.7 | **10.9** |
| moving_obj | 35.6 | 23.5 | 30.6 | 29.8 | **20.8** |
| patch | **12.9** | 16.0 | 13.5 | 13.5 | 14.8 |
| push | **8.1** | 11.4 | 8.4 | 8.3 | 10.2 |
| spin_fail | 9.6 | 11.7 | 9.6 | **9.3** | 10.3 |
| spin_silent | 11.4 | 11.8 | 10.5 | **10.3** | 10.4 |

Percurso do robô real no simulador (posição cm / direção ° no fim; quadrado de 1 m a 0,25 m/s; volta a 0,5 rad/s):

| | nominal: quadrado | nominal: giro | clean: quadrado | clean: giro | spin_silent: quadrado | spin_silent: giro |
|---|---|---|---|---|---|---|
| ik | 17.0 / 2.5 | 0.5 / 16.3 | 2.5 / 0.2 | 0.1 / 9.9 | 17.0 / 2.5 | 0.5 / 16.3 |
| kf | 6.8±0.8 / 0.5 | 1.4 / 2.2 | 6.0±0.8 / 0.4 | 0.6 / 2.0 | 7.2±0.8 / 0.5 | 1.2 / 2.9±0.4 |
| s17 | 6.9±0.6 / 0.5 | 1.5 / 3.0 | 3.6±0.3 / 0.5 | 1.0 / 2.2 | 8.1±0.7 / 0.5 | 1.5 / 3.1±0.2 |
| s23 | 6.4±0.5 / 0.5 | 1.4 / 2.4 | **3.2±0.3** / 0.4 | 1.0 / 1.7 | 7.0±0.6 / 0.5 | 1.5 / 2.6±0.2 |

Conclusões:
- **A falha silenciosa do GICP no giro quase não separa kf e alunos.** No percurso do robô o kf passa de 2,2° para 2,9° no giro, porque
  se apoia na IMU. Só a cauda muda: máximo de 22–29° no kf contra 9–12° em s15, s17 e s23. A hipótese de 2026-12-18 (kf confiaria no
  GICP) está errada. No conjunto padrão o kf piora mais (J +3,4 contra +0,2 do s17 e +0,4 do s23), por causa da posição em `fwd_turn` (6 → 16 cm).
- **Treinar com a divergência silenciosa (mix3) não mostrou ganho claro.** O s17 já era quase imune sem ela; s22 ≈ s21 em tudo. O s23 é melhor que
  o s17 (semente 1), mas nominal, clean, yaw_scale e moving_obj ficam dentro ou perto da faixa das três sementes do s17 (J 9.4–11.6,
  4.5–4.6, 10.3–12.8, 21.9–23.5). Só as sementes 2 e 3 do s23 decidem.
- **O `--res-l2-calm` (s21/s22) troca o ganho por segurança:** fica perto do kf no nominal e perde o `yaw_scale` (33 contra 11–13).
- **kf ainda ganha dos alunos no nominal, patch e push.** A afirmação "o aluno se adapta melhor" vale hoje para odometria enviesada e
  para piso de baixo atrito de rolamento, não em geral.
- `yaw_scale` é 28% do giro perdido pelo GICP. No robô, com giroscópio + rodas como chute inicial, o GICP mediu 357,8–359° quando rastreou.
  Esse ganho grande não deve aparecer num giro bem rastreado; `moving_obj` (pessoa andando na cena) é mais plausível no laboratório.
- **teacher11** (contra teacher10 no `eval_s20`, sorteios próximos mas não idênticos): corda 11.3 contra 12.4, poça 26.7 contra 28.3,
  nominal 3.4 contra 3.6, o resto igual. Ver a força externa ajuda pouco; não justifica sozinho trocar o crítico. O limite está no aluno.

Para o robô:
- **Candidato: s23** (melhor ou empatado no percurso do laboratório em todos os níveis avaliados). Reserva: s17.
- **O resultado esperado no piso do laboratório é de poucos cm:** 3,2 contra 6,0 cm no `clean`, empate no nominal. Duas ou três rodadas não
  bastam para afirmar uma diferença; planejar ≥5 por controlador, com a ordem alternada.
- **O erro final num quadrado fechado favorece o IK**, porque erros opostos se cancelam (2,5 cm no `clean`, melhor que kf e alunos, com
  10 cm de erro num strafe só de 3 m). Comparar também o erro ao longo do percurso, no real e no simulador. Falta gravá-lo no `odom_stress`.
- **O piso do laboratório parece melhor que o simulador.** Malha aberta: strafe real escorregou ~2,5% e o giro <0,5% (OptiTrack × rodas);
  o ik do `clean` perde ~10% no strafe e 10° na volta, e o nominal ~59% no strafe. As velocidades diferem (0,25–0,3 m/s) e o firmware da rodada
  real usava outra rampa, então falta a rodada de IK com o runtime para confirmar.

## 2026-12-18 — erro ao longo do percurso e fila do dia no bb8 (tmux `day18`)
- `odom_stress.py` (924d86c) imprime também linhas `PATH`: média/máximo do erro de posição durante o percurso. `J` e `RES` não mudaram.
- Teste curto (256 robôs, ~64 por controlador, `clean`, `lab_square`), final | média / máximo em cm: ik 2.5 | 5.2 / 10.5; kf 6.9 | 4.8 / 10.0;
  s23 3.0 | 2.5 / 5.7; teacher 1.4 | 2.0 / 5.5. Confirma que o erro final favorecia a malha aberta: no percurso o ik não é melhor que o kf.
- Fila (`run_day18.sh`, código `rl_v3c`, log `day18.log`, termina com `DAY18DONE`): `eval_path_lab` (kf, s15, s17, s21, s23), s23 com as
  sementes 2 e 3, `eval_s23seeds` (12 níveis, 3 sementes de s17 e de s23) e `eval_s23seeds_lab`.

## 2026-12-18 — eval_path_lab: erro ao longo do percurso do robô no simulador
`lab_square`, posição em cm, final | média / máximo no percurso (2048 robôs, ~290 por controlador, base 43):

| Nível | ik | kf | s15 | s17 | s21 | s23 |
|---|---|---|---|---|---|---|
| nominal | 17.0 \| 29.6 / 62.5 | 6.8 \| 5.7 / 13.4 | 7.4 \| 6.2 / 13.0 | 7.0 \| 5.9 / 12.5 | 7.1 \| **5.6** / 13.1 | 6.4 \| 6.4 / 12.8 |
| clean | 2.5 \| 5.1 / 10.5 | 6.0 \| 4.2 / 8.9 | 3.3 \| 3.3 / 7.3 | 3.6 \| **2.5** / 5.3 | 4.8 \| 3.3 / 7.2 | 3.2 \| **2.5** / 5.5 |
| low_slip | 4.0 \| 6.6 / 13.5 | 6.1 \| 4.3 / 9.4 | 3.6 \| 3.2 / 7.2 | 3.9 \| 2.8 / 5.8 | 5.0 \| 3.5 / 7.7 | 3.4 \| **2.6** / 5.7 |
| moving_obj | 17.0 \| 29.6 / 62.5 | 73.0 \| 36.6 / 73.8 | 49.3 \| **20.4** / 49.9 | 55.1 \| 23.8 / 56.0 | 69.2 \| 32.9 / 69.8 | 46.8 \| 20.9 / 48.2 |
| spin_silent | 17.0 \| 29.6 / 62.5 | 7.3 \| 5.8 / 13.9 | 8.6 \| 6.4 / 13.7 | 7.3 \| 6.2 / 13.3 | 7.2 \| **5.5** / 13.0 | 6.8 \| 6.5 / 13.1 |

- No piso limpo, s23 e s17 erram ~40% menos que o kf no percurso (2.5 contra 4.2 cm). No nominal não há ganho (s23 6.4, kf 5.7).
- `moving_obj` é onde o aluno mais se separa (20.9 contra 36.6 cm), mas com 5 cm/s de viés contínuo o ik ganha de todos no erro final.
- Para o robô, preparado antes de ir ao laboratório: controlador `ik` no runtime (a malha aberta não existia lá), `analyze_runs.py`
  (mesmas métricas, contra o OptiTrack; conferido com rodadas sintéticas de erro conhecido) e recusa do plano que passa do `--bounds`
  (o canto do quadrado fica a 1,41 m e o limite padrão de 1,5 m abortaria rodadas normais).
- s23 no runtime contra gravação do simulador (`record_sim.py` + `replay_check.py --onnx`, 4 robôs × 600 passos, `gicp_v2`, no PC): ação do
  aluno difere no máximo 3.0e-6, entradas 4.1e-6, kf 7e-7, referências e obs 0. Falta medir o tempo por passo do s23 na Orange Pi.

## 2026-12-18 (tarde): tempo do laço do s23 com o GICP real na Orange Pi

Primeira vez que câmera, GICP e aluno rodam juntos (`--odom gicp --dry-run`, comando zero, motores sem comando, robô
**suspenso** e ~7° inclinado). O laço tem 20 ms por passo; `late` = atraso total do passo, do início do período ao fim.

| configuração (s23) | ctl mediana / p99 [ms] | late mediana / p99 [ms] | passos com late > 20 ms | períodos perdidos |
|---|---|---|---|---|
| laço e threads no núcleo 7, GICP em qualquer núcleo (15 s) | 16,1 / 29,4 | 25,3 / 36,4 | não contado | não contado |
| núcleos separados (laço 7, threads 6, câmera e GICP 0-5; 20 s) | 16,7 / 33,6 | 28,9 / 44,7 | 780 de 1000 | 55 |
| + câmera só com profundidade (sem cor e IR) | 15,5 / 30,4 | 20,6 / 32,3 | 546 de 1000 | 0 |
| + filtro de Kalman compilado (`torch.jit.trace`) | 12,7 / 19,6 | 14,5 / 22,0 | 38 de 1000 | 0 |

Kalman sozinho na última configuração: late 8,9 / 14,9 ms, nenhum passo acima de 20 ms.

* Só a conta do s23 (`replay_check`, sem threads): 10,3 ms sem câmera e GICP, 13,2 ms com eles, já em outro núcleo
  (a hipótese é disputa de memória, não medida diretamente). Com a câmera só em profundidade 12,0; com o filtro compilado 9,7.
* O filtro compilado é o próprio `classical.Strong`, traçado, sem porte. Paridade com o simulador na Orange Pi igual à
  de antes: ação do aluno 5,4e-6, Kalman 2,0e-6, entradas 7,3e-6.
* Atraso real da leitura do GICP: 2 passos (40 ms) de mediana, contra 4 passos (80 ms) no `gicp_v2`.
* Ruído do GICP com o robô parado: desvio de 0,24 a 0,78 m/s na velocidade lateral e de 6 a 22 mm na posição lateral,
  conforme a rodada (simulador em repouso: 0,08 m/s e 1,5 mm). **Não conclusivo**: robô suspenso e inclinado, câmera
  vendo poucos pontos (~1150, quase todos a 2,7-3,8 m). A velocidade é a diferença de pose entre dois quadros a 30 Hz,
  então amplifica o tremor da pose. Repetir no chão antes de confiar no s23 com este GICP.

## 2026-12-18 (tarde): primeiras rodas no ar pelo runtime (kf e s23) e dois defeitos da rampa na P4

Robô suspenso, sem odometria (`--odom none`), ACC 30000, 11 s: frente 0,15 m/s, lado 0,15 m/s, giro 0,3 rad/s, com paradas.
Os dois rodaram até o fim, sem período perdido (late mediana/p99: kf 5,4/6,9 ms; s23 10,0/12,0 ms, com o GICP desligado). No giro
as ações saturam nos dois: no ar a IMU não vê o giro e o erro de direção não fecha (esperado).

* `ENABLE` segura a P4 por 0,45 s sem amostras da IMU: a 1ª tentativa abortou por "IMU silent". O `run.py` agora espera
  amostras novas depois do `ENABLE`; o limite de 0,2 s no laço não mudou.
* Na rodada do s23, a dianteira esquerda ficou em 1 passo/s por ~1 s e depois acelerou a só 1500 passos/s² (2 de 12 rad/s
  após 1,5 s), com o alvo aceito pela P4. Causas no firmware 2.3.2, as duas batem com os números do log:
  1. alvo de 1 Hz agenda um pulso de 1 s, e a roda ignora os comandos até ele acabar;
  2. a aceleração era proporcional à mudança do **último comando**: com alvo constante numa roda e variável em outra, a
     primeira caía para `max_acc / 20` = 1500.
* Firmware 2.3.3: `W` usa sempre `max_acc` (o runtime já faz a rampa); alvo abaixo de 50 Hz (0,05 rad/s) vale zero; `V`
  mantém a aceleração sincronizada. Gravado na P4 às 14:58 e testado no ar (abaixo).
* Chão sem profundidade: o infravermelho mostra os pontos do projetor no piso, mas a câmera devolve profundidade quase
  nula ali. Hipótese (não testada): câmera baixa vê o piso de raspão e o padrão se deforma demais para o casamento. O
  filtro do GICP não remove o chão. Cena da 1ª medida de ruído: 3,4-5,4 m, com corte em 3,8 m, por isso poucos pontos.

### Rodas no ar com o 2.3.3, aceleração de 30000 a 60000 passos/s²

Mesmo percurso de 11 s, `--odom none`, câmera e GICP ligados, operador na chave. Atraso = |alvo − `act_hz`| por roda.

| rodada | ACC [passos/s²] | atraso médio por roda [rad/s] | máx. [rad/s] | períodos perdidos | late mediana / p99 [ms] |
|---|---|---|---|---|---|
| s23 | 30000 | 0,30-0,33 | 4,08 | 0 | 14,5 / 21,9 |
| kf | 40000 | 0,17-0,22 | 4,21 | 0 | 8,0 / 11,8 |
| kf | 51000 | 0,15-0,17 | 3,61 | 0 | 8,1 / 11,8 |
| kf | 60000 | 0,15-0,18 | 3,61 | 0 | 7,7 / 11,5 |

* A falha da dianteira esquerda não se repetiu: no s23 ela segue o alvo como as outras.
* 60000 não melhora sobre 51000: a rampa do runtime já limita o alvo a 50 rad/s² (~51000). Candidato para o chão: 51000.
* `act_hz` são os pulsos **gerados**, não o giro medido: passo perdido não aparece aqui. Sem carga, passar no ar não garante o
  chão. Encoder AS5600 só entraria no lugar da IMU (um canal utilizável no mux da placa): adiado.

### Passos perdidos medidos com encoder (AS5600 na RL), rodas no ar

Firmware 2.3.4 (gravado; lê o AS5600 a 200 Hz no conector da IMU, junto com os pulsos de RL e RR) e
`hwlab/runtime/enc_test.py`. As quatro rodas no padrão de giro, 4 inversões secas de +v para −v por velocidade (2,5, 6 e
11,7 rad/s), a rampa feita só pela P4. Passo perdido = salto de 7,2° (4 passos inteiros) ou múltiplo.

| ACC [passos/s²] | encoder − pulsos nas 3 paradas, pior [°] | desvio máx. em movimento, sem o atraso de leitura [°] | passos perdidos |
|---|---|---|---|
| 30000 | 0,32 | 0,86 | 0 |
| 40000 | 0,19 | 0,70 | 0 |
| 51000 | 0,08 | 0,66 | 0 |
| 60000 | 0,04 | 0,60 | 0 |

* O desvio em movimento descarta perdas que se cancelassem entre um sentido e o outro. Atraso de leitura ajustado: 3,0-3,5 ms.
  Erro próprio do encoder (ímã descentrado): 1,5° pico a pico, descontado. Relação encoder/pulsos: 0,9997.
* Vale para a RL, sem carga, uma rodada. As outras três não foram medidas, e o chão (peso, atrito) continua por confirmar.
* A IMU sai do conector neste teste e precisa voltar antes de rodar kf ou aluno.

### Passos perdidos no chão (AS5600 na RL): 30000 passa, 60000 perde na arrancada

`enc_test --floor 0.6`, malha aberta, 0,6 m para a frente e volta de ré, partida e freada de uma vez, 1 rodada.

| ACC [passos/s²] | trecho | encoder − pulsos na parada [°] | passos perdidos |
|---|---|---|---|
| 30000 | ±0,15, ±0,35 e ±0,60 m/s (6 trechos) | pior 0,46 | 0 |
| 60000 | ±0,15 m/s (2 trechos) | pior 0,27 | 0 |
| 60000 | +0,35 m/s | −7,41 | **1 salto de 7,2° (4 passos inteiros)** |

* Perda aos ~95 ms da partida, no fim da aceleração (~0,35 m/s). O atraso da roda cresceu de 0,8° a 3,5° ao longo da
  rampa e então saltou: falta de torque, e não falha de comunicação. O teste parou ali; 60000 a 0,6 m/s não rodou.
* O mesmo 60000 passou no ar: o teste sem carga não serve para escolher a aceleração.
* Até medir 40000-51000 no chão, usar **30000**. Se 51000 (a rampa do simulador, 50 rad/s²) também perder, a rampa do
  simulador e do runtime precisa baixar para o valor que o robô aguenta, ou a diferença entra como limitação no artigo.
* Só a RL foi medida; as outras rodas podem perder antes.
* A Orange Pi grava no cartão a cada 10 min (`commit=600`): cortar a chave apagou um `result.json`. `run.py` e `enc_test.py`
  agora fazem `os.sync()` no fim.

### Passos perdidos no chão: 40000, 45000 e 51000 passam, mas 51000 sem folga

Mesmo teste (AS5600 na RL, ida e volta de 0,6 m a 0,15, 0,35 e 0,60 m/s), 1 rodada por aceleração. Atraso = quanto a roda
fica atrás dos pulsos (na freada, à frente), já sem o atraso de leitura de 3,1 ms. O torque de um motor de passo de 1,8° é
máximo com ~1,8° de atraso; acima disso ele cai e a roda tende a pular.

| ACC [passos/s²] | rampa [rad/s²] | passos perdidos | pior atraso [°] |
|---|---|---|---|
| 30000 | 29,5 | 0 em 6 trechos | 1,15 |
| 40000 | 39,3 | 0 em 6 trechos | 1,32 |
| 45000 | 44,2 | 0 em 6 trechos | 1,76 |
| 51000 | 50,1 | 0 em 6 trechos | 1,86 |
| 60000 | 58,9 | 1 salto no 3º trecho | pulou |

* 51000, a rampa do simulador, é fisicamente possível no robô em linha reta, mas já no torque máximo: bateria mais baixa,
  carga maior, strafe, piso diferente ou outra roda mais fraca podem bastar para perder passo. Não testado.
* Nas rodadas de hoje: **30000**. Candidato a subir depois: 40000, após repetir com strafe e giro.
* Para os próximos treinos: rampa do simulador em 30-40 rad/s² (ou sorteada nessa faixa), em vez de 50.

### Limite de velocidade no chão (13:15)

* Observação do usuário: nas juntas entre as cerâmicas o robô vibrou muito, só na velocidade mais alta (0,6 m/s). Rodas
  inspecionadas depois, sem dano. Uma junta no instante da arrancada pode ter contribuído para o salto a 60000 (que foi a
  0,35 m/s); o encoder não separa as duas causas. A 0,6 m/s não houve salto de 30000 a 51000.
* Runtime: percurso até 0,25 m/s e 0,8 rad/s (antes 0,35 e 1,5) e `--wheel-max 6.4` rad/s (0,4 m/s por roda, com as
  correções; antes o teto era o da P4, 11,8). `enc_test --floor`: até 0,4 m/s.
* Diferença para o simulador: lá as rodas vão até 25 rad/s. O `run.py` informa em quantos passos o corte agiu; se for
  frequente, o teto entra também na avaliação do simulador.

### Robô no chão com IMU, GICP e OptiTrack; calibração do OptiTrack (13:17)

* Parado, 20 s: IMU nivelada (0,83°; 2,6° em 2026-12-17); OptiTrack 1000/1000, desvio 0,02 mm e 0,017°; GICP 589/589 leituras
  válidas, atraso mediano de 2 passos (40 ms), desvio 0,34 m/s na velocidade lateral, 7,6 mm na posição lateral e 0,19° no yaw
  (simulador em repouso: 0,08 m/s, 1,5 mm, 0,09°). Nuvem com ~1480 pontos, só de um lado.
* 0,45 m à frente a 0,15 m/s, malha aberta, ACC 30000, 1 rodada: OptiTrack 454,5 mm, desvio lateral máx. 2,2 mm, yaw +0,11°.
  Raio efetivo ~0,0628 m.
* **GICP no mesmo trecho: medida INVÁLIDA, não usar.** Uma pessoa passou na frente da câmera durante a rodada (não tinha sido avisada
  de que o GICP estava gravando). Valores registrados só para referência: −22 mm à frente, +79 mm de lado, −2,1° de yaw, com
  157 de 161 leituras marcadas como válidas. Repetir com a cena livre. OptiTrack e IMU não são afetados. Não se sabe se
  a medida parada de 20 s acima também teve alguém na cena: repetir junto.
* `hwlab/runtime/calib_mocap.py`: de um trecho reto e um giro no lugar tira o ângulo entre o corpo rígido e a frente do robô, a
  posição do corpo em relação ao centro de rotação, a marca de partida no piso e a escala contra a trena; `run.py --calib` usa o
  arquivo e diz a que distância da marca cada rodada começa. Conferido com dados sintéticos. Refazer se o corpo for recriado.

### GICP parado no laboratório: alcance de 3,8 para 6,5 m (13:21-13:24)

Ninguém na frente da câmera, robô no chão sem se mexer (OptiTrack: 0,04 mm), GICP reiniciado antes de cada rodada, 20 s, 1 rodada
por configuração. A cena está quase toda a 4,2-6 m; com corte em 3,8 m sobra só uma faixa à esquerda.

| alcance / passo de amostragem | pontos | ICP [ms] | leituras válidas | atraso [passos] | desvio posição frente / lado [mm] | yaw [°] |
|---|---|---|---|---|---|---|
| 3,8 m / 4 (`params_fino`) | ~1100 | 4,5 | 564 de 585 | 2 | 7,7 / 19,6 | 0,45 |
| 6,5 m / 4 | 8406 | 36,4 | 451 de 451 | 11 | 5,0 / 16,9 | 0,21 |
| **6,5 m / 8** (`params_lab`) | 2145 | 7,8 | 590 de 592 | 2 | **5,5 / 8,9** | **0,16** |

* **A melhora não se repetiu por inteiro:** outra rodada igual com `params_lab`, agora gravando (`--record`), deu 8,5 / 18,3 mm, 0,28°
  e 583 de 587 válidas. Com uma rodada por configuração não dá para dizer que 6,5 m reduz o ruído; as leituras inválidas foram
  menos nas duas (2 e 4, contra 21). Decidir refazendo o GICP fora do robô sobre as mesmas gravações.
* `gicp_up.sh` passa a usar `params_lab.yaml`. Ainda pior que o simulador em repouso (1,5 mm e 0,09°). Velocidade lateral: 0,36 m/s de desvio.
* Antes de reiniciar o GICP (mapa interno de quando uma pessoa passou na frente), com 3,8 m: 43 mm e 1,07°. Reiniciar o GICP se alguém passar.
* `run.py --record` grava todos os quadros de profundidade e a IMU de cada rodada (zstd, sem perdas). Teste de 22,6 s parado: 671
  quadros, 30 MB, no cartão em 4 s; late do laço 6,3 / 16,0 ms (mediana / p99, só IK). Sem compressão eram 400 MB e mais de 1 min
  até chegar ao cartão.

### 1 m à frente com gravação; ângulo do OptiTrack instável (13:34)

`20261218_163445_ik_calfwd`: 0,15 m/s, malha aberta, GICP reiniciado antes (`params_lab`), ninguém na frente, tudo gravado.

* **O yaw do corpo rígido do Motive é ruim com estes marcadores.** Quatro marcadores num arco de ~10 cm: com o robô parado em
  (−0,18; −2,31) m, o yaw saltou entre 124°, 128° e 135° (desvio 2,57°) com os marcadores quase parados. Em outro ponto da sala (trecho de 0,45 m) ficou
  estável (0,013°). O primeiro resumo deste trecho (giro de −6,8°, 10 cm de lado) vinha desse erro: descartar.
* Yaw recalculado só no plano a partir dos marcadores crus (`natnet.bin`): desvio de 0,25° parado, giro no trecho de −0,57°, contra
  −0,52° da IMU. Frente do robô − corpo rígido: 0,9° de diferença entre os dois trechos, então a calibração de 33,4° vale ±1°.
* Trecho: 1006 mm andados para 1000 pedidos. Falta a trena.
* **GICP contra o OptiTrack corrigido, 1 m: +8 mm à frente, +37 mm para a esquerda, −0,84° de yaw** no fim, 262 leituras comparadas. O erro
  lateral cresce ao longo do trecho (+12, +31, +37 mm). 1 rodada.
* Pendente: marcadores mais afastados entre si, corpo rígido recriado, e refazer `calib_mocap`.

### A Orange Pi desligou sozinha (~13:35)

* Logo depois do trecho de 1 m, motores já desabilitados, câmera e GICP ligados, durante uma cópia pela rede. Rodada intacta no cartão.
* Sem log do sistema: `/var/log` fica em zram e só vai para o cartão num desligamento normal. A P4 também reiniciou, mas isso
  pode ter sido ao religar a chave. Causa desconhecida. A temperatura logo após voltar era de 44 °C (limites em 70, 90 e 110 °C).
* Suspeitas, não medidas: bateria baixa, aquecimento do XL4015, mau contato nos 5 V.
* Monitor no desktop (`~/holodex_runs_pi_log/`): log do kernel, temperaturas, carga e dispositivos USB a cada 1 s, para a próxima vez.
* O usuário: a P4 ficou ligada durante a queda; a Orange Pi só voltou depois de desligar e ligar a chave; dissipador do XL4015 quente,
  mas suportável ao dedo. Então os 5 V não sumiram de todo, e foi a Orange Pi que desligou.
* Nova tentativa às 13:44, robô parado e motores desabilitados: ao ligar a câmera, as duas partes dela caíram e voltaram várias vezes
  na USB (`USB disconnect`, erros −71), até o GICP parar. Temperatura máxima de 53 °C; a Orange Pi não desligou. O hub e a P4 não caíram.
  Hipótese: 5 V fraco ou mau contato na entrada da Orange Pi ou no cabo da câmera (os cabos foram mexidos hoje). Falta medir.
* 13:52, só a câmera, 3 ciclos de 25 s: 0 quedas. 13:55, ao ligar câmera e GICP para o teste de carga (motores desabilitados): câmera
  caiu 4 vezes na USB, **a P4 reiniciou ~2 s depois de a câmera começar a transmitir** (up_ms volta a zero, `stop=boot`) e a IMU travou o I2C
  (`sda20:LOW,scl21:LOW`). Câmera, P4 e IMU falharem juntas aponta para uma queda rápida dos 5 V. Saída do conversor sem essa carga:
  5,002 V (multímetro); bateria 23,34 V (57%).
* A verificar: limite de corrente (CC) do XL4015, capacitor de 1900 µF, emendas e bornes dos 5 V. Um reinício da P4 desliga os motores (ENA alto no boot).

### Alimentação: ENABLE e câmera, sem giro, com multímetro (14:00-14:10)

* Só `ENABLE`/`DISABLE`: 5 vezes sem câmera e 5 com câmera, 0 reinícios da P4 e 0 quedas USB. Antes, 5 sem câmera e 1 com, também 0. (Uma
  primeira tentativa foi descartada: o script lia mal as respostas e acusava reinícios inexistentes.)
* Medidas do usuário (multímetro, valores estáveis):

| ponto | tudo parado | motores ligados | + câmera | mínimo visto |
|---|---|---|---|---|
| bateria / entrada do conversor | 23,33 V | −0,07 V | −0,02 V a mais | 23,24 V |
| entrada da Orange Pi (5 V) | 5,002 V | −0,005 a −0,01 V | **4,86 V (−0,14 V)** | 4,86 V |

* O lado da bateria está bom: 23,24 V é muito acima do que o conversor precisa. A perda que importa está nos 5 V e vem com a câmera.
* Quedas da câmera hoje: 2 ocasiões (13:44 e 13:55), as duas logo depois de ligá-la e com os motores desabilitados; outras partidas
  da câmera passaram. O P4 reiniciou nas duas (às 13:44:13, `up_ms` = 215 ao abrir a porta).
* Falta: com a câmera ligada, saída do conversor contra entrada da Orange Pi (separa cabo de conversor). O multímetro não mostra
  transientes de milissegundos.
* Robô levantado: 5 `ENABLE` com câmera e giro a 3, 6,4 e −6,4 rad/s sem e com câmera: 0 falhas.
* 14:17, usuário girou o ajuste de corrente (CC) do conversor no sentido horário (suspeita de que alguém tinha esbarrado nele). 14:18, teste
  de carga parado, motores desabilitados: **falhou de novo** (câmera caiu na USB, a P4 caiu da USB e reiniciou; a Orange Pi não).
* **Padrão das 3 falhas registradas (13:44, 13:55, 14:18):** todas com `gicp_up.sh`, quando o início da transmissão da câmera coincide com a
  abertura do nó do GICP (pico de CPU); a queda vem 0,4 a 1 s depois do início da transmissão. Câmera sozinha, desde 13:52: todas as partidas passaram.
  Antes das 13:35 o mesmo `gicp_up.sh` funcionava. Indica falta de corrente ou tensão no pico somado, não um componente só.
* Próximo: carga de CPU sustentada, medindo saída do conversor e entrada da Orange Pi. Robô sem andar até lá.
* 14:21: 8 núcleos a 100% por 30 s, sem câmera: sem falha (78 °C). Logo depois, câmera + GICP: falhou (5 quedas USB, P4 reiniciou). Pico visto
  pelo usuário no monitor do conversor: 2,3 A, muito curto.
* 14:25, ajuste de corrente levado perto do máximo pelo usuário: câmera + GICP 4 partidas seguidas sem falha, com a câmera a 30 Hz e o GICP processando.
* **14:27:12: falhou de novo**, com o limite perto do máximo. A 1ª queda da câmera veio ~1 s **antes** de ela ser religada, no momento em que o
  script a desligava; a P4 reiniciou em seguida. Então a hipótese do pico das duas partidas juntas não explica todas as falhas, e só aumentar o limite de corrente
  não resolveu. Mais prováveis agora: mau contato nos 5 V/terra ou conversor instável em variações de carga. Não separados ainda.
* O "no /icp/odom" das partidas boas era falso (daemon do ros2 quebrado); corrigido no `gicp_up.sh`.

### A câmera é a principal suspeita da falha de alimentação (14:31); OptiTrack sem o yaw do Motive

* 14:31: ao ligar a câmera (só profundidade, `use_uvc_camera:=false`), as partes dela voltaram a cair na USB e a Orange Pi desligou ou travou: sumiu da rede, com
  50 °C no último registro. Depois da queda das 14:27 a parte colorida ficou ~230 s sem enumerar, sem ninguém usando a câmera.
* Resumo: toda falha registrada envolve a câmera, e é a parte colorida que cai primeiro. Não falharam: CPU a 100% por 30 s, `ENABLE` e giro no ar. Próximo teste: câmera no
  notebook, robô sem câmera.
* `hwlab/runtime/sources.py` (`PlanarFit`): pose pelos marcadores crus, só no plano. No trecho de 1 m gravado: yaw parado varia 1,5°
  (Motive: 13,2°), deslocamento 1006 mm, giro −0,73° (IMU −0,52°). O padrão de marcadores fica em `rb_ref.json`; se os marcadores
  mudarem, o `run.py` recusa a calibração antiga.

### Causa confirmada: queda de tensão (brownout) na P4, mesmo sem câmera (14:38)

* Câmera no notebook: 90 s de vídeo colorido (2705 quadros) e 15 ciclos liga/desliga, 0 erros de USB. Profundidade e projetor não testados lá.
* Robô **sem câmera**, parado, motores desabilitados, s23 calculando: aos 69 s a P4 reiniciou. Serial: `rst:0x3 (SW_SYS_RESET)`, PC salvo do núcleo 0 =
  `rtc_brownout_isr_handler` (addr2line no ELF do 2.3.4, mesmo md5 do gravado). É o detector de tensão baixa do chip, não travamento
  do firmware. A Orange Pi não caiu.
* Então nem a câmera nem os motores são necessários para a falha: os 5 V (ou os 3,3 V da placa da P4) falham por instantes também com carga baixa, o que
  aponta para mau contato ou conversor com defeito. Ainda não separados.
* No mesmo teste, o OptiTrack pelos marcadores crus ficou ótimo: yaw com 0,010° de desvio e 0,07° de variação total; posição 0,02 mm.
  Laço do s23 sem câmera: late 10,6 / 13,2 ms.

### Com fonte de 65 W na Orange Pi, no lugar do conversor: nenhuma queda (14:43-14:50)

* Motores sem energia. Câmera + GICP reiniciado 4 vezes; mais 5 ciclos liga/desliga da câmera com o sensor de cor (o caso que mais caía); e 180 s
  com s23, GICP, gravação e cópias contínuas pela rede: **0 quedas USB, 0 reinícios da P4**, 5399 quadros gravados, GICP 5298 de 5298 válidas.
* Antes, com o conversor, as partidas de câmera + GICP falhavam de forma intermitente (13:44, 13:55, 14:18, 14:21, 14:27, 14:31), e a P4 caiu até sem câmera. O problema está no conversor
  XL4015 ou na fiação de 5 V dele; qual dos dois, não foi separado.
* Nessa carga extrema o laço do s23 não coube: late 17,3 / 32,7 ms, 2865 de 9000 passos acima de 20 ms, 16 períodos perdidos, CPU a 71 °C.

### Primeira vez do Kalman e do s23 em malha fechada no chão (15:12-15:16)

Robô no conversor, **câmera desconectada**, cálculo na Orange Pi. Odometria = **OptiTrack fazendo o papel do GICP** (20 Hz, +80 ms, ruído do
`gicp_v2`), decisão do usuário por causa da falha de alimentação; declarar no artigo. ACC 30000, roda até 6,4 rad/s.

* Calibração (`calib_mocap.py`): 1 m à frente = 1002,7 mm, yaw +0,23° (IMU +0,34°), lateral até 5,4 mm; uma volta para a direita = −363,6° no OptiTrack,
  −360,6° na IMU (0,8% de diferença); corpo rígido 27,7 cm atrás do centro de rotação, ajuste com 1,8 mm rms. Trena não usada.
* Trecho de 0,5 m a 0,25 m/s, 1 rodada de cada:

| controlador | erro final | caminho, médio / máx. [cm] | yaw máx. | roda máx. [rad/s] | rodas com comando zero, rms [rad/s] | late / ctl máx. |
|---|---|---|---|---|---|---|
| kf | 0,6 cm / 0,0° | 1,1 / 4,7 | 1,1° | 5,28 | 0,50 | 0 períodos perdidos |
| s23 | 0,9 cm / 1,1° | 1,3 / 4,2 | 1,4° | 6,03 | **1,16** | 0 períodos perdidos, ctl máx. 22,8 ms |

* Com uma rodada de cada não há diferença a afirmar. O s23 mexe mais as rodas parado (2,3 vezes o kf). 0 reinícios da P4.

### Quadrados de 1 m no chão: s23 oscila; IMU chegava atrasada (15:21-15:34)

Três voltas a 0,25 m/s (duas na primeira rodada), para a esquerda, OptiTrack no papel do GICP, ACC 30000, roda até 6,4 rad/s, **fw 2.3.4**.

| rodada | voltas | erro final | caminho, médio / máx. [cm] | yaw máx. | passos no limite de roda |
|---|---|---|---|---|---|
| malha aberta 182144 | 2 | 5,1 cm / 5,1° | 4,1 / 7,2 | 5,6° | 0 |
| malha aberta 182351 | 3 | 7,3 cm / 8,4° | 3,9 / 8,8 | 8,7° | 0 |
| kf 182546 | 3 | 1,2 cm / 0,5° | 2,0 / 8,6 | 1,3° | 287 de 2525 |
| kf 182834 | 3 | 0,9 cm / 0,6° | 2,1 / 8,9 | 2,1° | 306 de 2525 |
| s23 183040 | 3 | 3,2 cm / 8,2° | **6,9 / 17,5** | **10,4°** | **2175 de 2525** |

* Malha aberta: giro constante para a esquerda, ~2,5-3° por volta. kf: o erro se concentra nos 0,6 s após cada canto (5,8 cm, contra 1,0 cm no resto do
  lado); passa ~4 cm do ponto final e volta. Na 2ª rodada, vaivém de 3,9° parado no fim.
* s23: oscilação de yaw a ~1,2 Hz o percurso todo (giro rms 17 °/s; kf 4-5 °/s). **Pior que o kf nesta condição.**
* **Idade da IMU**: o fw juntava 24 amostras por pacote (herança do Wi-Fi): um pacote a cada 112 ms, giro com 62 ms de idade na mediana e 107 ms no p90,
  mesmo valor de antes em 82% dos passos. Vale para todas as rodadas em malha fechada até aqui, kf e s23; a malha aberta não usa a IMU.
* **fw 2.3.5** (gravado 15:33) envia cada amostra na hora: pacote a cada 6 ms, idade 10 / 15 ms (mediana / p90; não inclui o tempo mínimo de transporte),
  laço do s23 com 10,5 / 11,7 ms, 0 períodos perdidos (parado, motores desligados).
* Hipóteses para a oscilação, **não comprovadas**: (1) atraso da IMU; (2) limite de 6,4 rad/s, que não existia no treino e pode ser causa ou consequência.
  Teste: s23 no mesmo percurso com o 2.3.5. Se melhorar, kf e s23 são repetidos com o 2.3.5 e estas rodadas não entram na comparação do artigo.

### s23 com a IMU na hora (fw 2.3.5); encaixe de roda quebrou; fim do dia (15:36-15:50)

* s23, **1** quadrado de 1 m (183604): final 3,3 cm / 0,5°; caminho 3,0 cm em média, 9,2 cm no máximo; yaw máx. 1,2°; giro rms 3,3 °/s; 69 de 925 passos no
  limite de roda. **A oscilação de 1,2 Hz não apareceu**; entre esta rodada e a 183040 só o firmware mudou de propósito (e 1 volta em vez de 3).
  Compatível com o atraso da IMU como causa; falta repetir. Visualmente, mais estável que o kf, mas o kf só rodou com a IMU atrasada.
* Depois do último comando, o s23 sai de 3,2 cm, vai a 4,9 cm e ainda corrigia quando a rodada acabou (3,5 cm em 1,4 s): usar 4 s parado no fim.
* s23, 3 quadrados com o 2.3.5: **interrompida na chave**, o encaixe entre uma roda e o eixo quebrou (montado forçado, segundo quem montou). A gravação
  se perdeu inteira: a chave cortou antes do `sync`.
* **Ressalva**: não se sabe desde quando o encaixe cedia; pode ter influído no giro de ~3° por volta da malha aberta e nas outras rodadas.
* **Não há comparação válida kf × s23 no robô**: com o 2.3.5 existe 1 rodada do s23 e nenhuma do kf.
* Dados: bb8 `/draft-nvme/alls/robot_data/2026-12-18_tarde/` (299 arquivos, md5 conferido) e `2026-12-18/` (507).

**Validação do simulador a fazer com estes dados**: (a) malha aberta no mesmo percurso; (b) passagem dos cantos do kf; (c) s23 com a idade de IMU medida
(um pacote de 24 amostras a cada 112 ms) e sem ela: o simulador prevê a oscilação de 1,2 Hz? Com ACC 30000 e roda até 6,4 rad/s.

## 2026-12-18 16:00 — o simulador bate com o robô? (em andamento)

* **O que o ambiente de treino não tinha**: idade da IMU (zero), rampa de 50 rad/s² (robô: 29,5), limite de roda de 6,4 rad/s, velocidade de roda
  lida dos pulsos. `sim/genesis/rl/real_replay.py` repete o quadrado de 1 m com essa cadeia e mede as rodadas reais com a mesma função (`--real`).
* Teste curto (piso `clean`, 1 volta, 4 robôs por condição, atraso de motor 0-40 ms): **a IMU atrasada sozinha não reproduz a cobra do s23**
  (oscilação de yaw 0,0-0,1° rms na banda 0,5-3 Hz; no robô, 2,2° a 1,2 Hz em 3 voltas). kf logo após os cantos: 3,0-4,3 cm no simulador, 5,1-5,4 no robô.
* **Atraso roda → corpo no robô** (`hwlab/runtime/lag_real.py`): ~100 ms em vx e vy em malha aberta e no kf (r 0,94-0,98), ganho 1,00-1,03 para a frente e
  0,96-0,98 de lado; 120-140 ms no s23. Inclui a latência do OptiTrack e ~1 passo de controle, ainda não separados.
* Hipótese: a cobra vem da soma dos dois atrasos (IMU + atuação). Rodando no bb8 (tmux `val1`, log `val1.log`, saída `runs/real_replay.txt` e
  `runs/real_replay/r.pt`): 3 voltas; IMU na hora / em pacotes; atraso 0-80 ms; pisos clean, nominal, low_slip; 80 robôs por condição.
* Critério: a mesma condição tem de dar a cobra com a IMU atrasada, nenhuma cobra com ela na hora, e os erros do kf e da malha aberta. Depois, treinar
  com os atrasos medidos. Não há treino novo na fila.

### Resultado (17:08): a cobra aparece no simulador com os dois atrasos juntos

* **Correção do primeiro teste**: o ambiente reiniciava o robô aos 20 s (`episode_s`), no meio da 2ª volta; os números de 3 voltas de
  `real_replay.txt` não valem. Corrigido em `real_replay.py` (`real_replay2.txt`, `real_replay2/r.pt`). `odom_stress` usa percursos de até 17 s: não afetado.
* **Atraso de motor**: senoide de giro a 1,27 Hz no simulador, medida com a mesma função do robô (comando das rodas após a rampa → taxa de yaw):
  33 / 73 / 93 / 113 ms com 1 / 3 / 4 / 5 passos; robô (183040) **87 ms** → **~3,7 passos, ~75 ms**. Inclui a latência do OptiTrack, não separada (o
  yaw dele não aparece atrasado em relação ao giro da IMU, mas os dois podem ter atraso comum). Uma rodada só.
  O atraso por correlação de `lag_real.py` (~100 ms) não serve para isto: no simulador dá ~90-110 ms já com 1 passo.
* 80 robôs por condição, medianas, piso `clean`, 3 voltas. Oscilação = yaw rms entre 0,5 e 3 Hz:

| s23, IMU em pacotes | oscilação | passos no limite de roda | caminho médio | canto | yaw máx. |
|---|---|---|---|---|---|
| **robô** (183040) | **2,2° a 1,2 Hz** | **89%** | 7,2 cm | 8,1 cm | 5,9° |
| simulador, 3 passos (60 ms) | 0,1° | 8% | 2,7 | 4,7 | 1,1° |
| simulador, 4 passos (80 ms) | 0,2° (p90 1,2°) | 11% (p90 53%) | 2,9 | 5,2 | 1,4° |
| simulador, 5 passos (100 ms) | **2,1° a 1,2 Hz** | **86%** | 6,3 | 6,7 | 6,6° |
| simulador, 6 passos (120 ms) | 2,4° a 1,1 Hz | 88% | 7,4 | 7,2 | 7,7° |

| 1 volta | robô | simulador, 4 passos | simulador, 5 passos |
|---|---|---|---|
| s23, IMU na hora: oscilação / limite / médio / canto | 0,1° / 8,6% / 3,0 / 5,6 cm | 0,1° / 9,4% / 2,2 / 4,8 | 0,1° / 11,4% / 2,5 / 5,2 |
| kf, IMU em pacotes: canto / máx. / limite | 5,1-5,4 / 8,5-8,9 cm / 10-12% | 5,3 / 9,0 / 12,6% | 5,6 / 9,1 / 14,0% |
| malha aberta: médio / yaw no fim | 4,9-5,1 cm / 2,1-2,9° | 7,0 / 0,5° | 7,3 / 0,5° |

* **Conclusão**: no simulador, a cobra exige os dois atrasos: some com a IMU na hora (até 120 ms de motor) e com o motor rápido (até 60 ms, IMU em pacotes).
  No robô ela nasce de ~0,5° e cresce já na 1ª reta, antes do limite de roda: instabilidade por atraso; o limite parece consequência.
* **Critério cumprido em parte**. Passam: s23 com e sem cobra, kf nos cantos. Não passam: (a) a transição no simulador fica entre 4 e 5 passos, um pouco acima
  dos ~3,7 medidos (pode faltar o atraso interno da IMU e do transporte, não medido); (b) malha aberta erra mais e gira menos que o robô (o encaixe de roda
  pode ter influído); (c) kf oscila 0,3-0,4° no robô e 0,0-0,1° no simulador.
* **kf × s23 com os atrasos e a IMU na hora** (4 passos, 3 voltas, caminho médio): kf **1,8** × s23 2,8 cm em `clean`; 2,0 × 3,1 em `low_slip`. O kf é melhor
  neste percurso sem perturbação. O s23 foi treinado sem atraso nenhum.
* Próximo: treino com atraso de motor e de IMU sorteados por robô, rampa e limite de roda reais; o kf tem de ser reajustado com os mesmos atrasos para a
  comparação ser justa. Aguarda aprovação.

## 2026-12-18 21:00 — três sementes do s23 (eval_s23seeds) e treino com os atrasos do robô (s24, s25, kf2)

### eval_s23seeds: a semente do treino muda pouco o s23 (simulador **sem** atrasos)

J médio dos 12 níveis (cm + graus, menor é melhor): kf 16,9; s17 / s17b / s17c 14,8 / 13,4 / 14,3; **s23 / s23b / s23c 13,8 / 14,0 / 13,4**.
Percurso do robô (`eval_s23seeds_lab`, 5 níveis): kf 15,5; s23 9,7 / 10,7 / 10,7; s17 11,4 / 10,8 / 10,4.

| nível | kf | s23 | s23b | s23c |
|---|---|---|---|---|
| nominal | **7,9** | 10,4 | 10,0 | 9,9 |
| patch | **13,1** | 15,2 | 15,0 | 15,0 |
| push | **8,0** | 10,3 | 9,9 | 9,8 |
| clean | 6,4 | 4,5 | 4,6 | **4,3** |
| low_slip | 6,5 | 5,1 | 5,1 | **4,9** |
| all_bad | 20,0 | 19,9 | 19,2 | **18,7** |
| blind | 41,3 | 35,4 | 38,1 | **34,3** |
| yaw_scale | 32,7 | 11,1 | 11,3 | **11,0** |
| moving_obj | 35,5 | **20,7** | 21,7 | 21,5 |

* A variação entre sementes (~0,6 em J) é menor que a diferença para o kf (~3), mas **a vantagem média vem quase toda de yaw_scale, moving_obj e blind**.
  Em piso nominal, manchas e empurrões o kf ganha com as três sementes, sobretudo de lado (strafe nominal: 7,7 cm contra 16-18).
* s23 e s17 são equivalentes na média. Só 3 sementes: nada de significância estatística.

### Treino com os atrasos (fila da noite, bb8 tmux `night19`, log `night19.log`, termina com `NIGHT19DONE`)

* `EnvCfg.robot_chain` (código `rl_v4`): atraso de motor 2-6 passos por robô (40-120 ms; robô ~75); IMU em pacotes de 112 ms em 40% dos episódios, no resto
  5-30 ms; as 4 rodas limitadas a 6,4 rad/s; rampa 29,45 rad/s²; velocidade de roda lida dos pulsos. Comandos que pedem mais de 4 rad/s de roda são
  reduzidos (o robô anda a 0,25 m/s = 4 rad/s), para sobrar margem de correção. O crítico **não** recebe os atrasos.
* Verificação (quadrado, `clean`, 512 robôs): desligada, repete os valores antigos (kf 4,4, s23 2,6 cm); 5 passos + IMU em pacotes, o s23 volta a oscilar
  (6,5 cm, 3,4° no fim); 4 passos + IMU na hora, 3,4 cm (kf 4,6). Aqui a odometria tem a deriva do `gicp_v2`; com a pose sem deriva do OptiTrack
  (`real_replay`) a ordem se inverte (kf 1,8, s23 2,8): **o ganho do s23 no piso limpo depende de a odometria derivar**.
* **kf2**: kf reajustado no ambiente com atrasos. **s24**: receita do s23 + atrasos, sobre o kf2. **s25**: igual, com `action_rate` −1,0 (contra movimento inútil).
* Avaliações com os atrasos do robô e fw 2.3.5 (motor 3-5 passos, IMU 5-15 ms): `eval_n19_lab`, `eval_n19` (9 níveis), `replay_s24`, `replay_s25`.
  Comparação principal: s24/s25 × **kf2** (não o kf antigo).

## 2026-12-19 — resultado da noite (night19): a cobra some no treino com atrasos; o ganho sobre o kf reajustado é pequeno

Fila terminada às 4:44, sem erros. Simulador com a cadeia do robô e fw 2.3.5 (motor 3-5 passos, IMU 5-15 ms), ~290 robôs por controlador e nível,
**uma semente de treino e uma de avaliação**. J = cm + 100·rad no fim do percurso, menor é melhor.

**1. Cobra** (`replay_s24`, `replay_s25`, quadrado de 1 m, 3 voltas, pose sem deriva, piso `clean`, IMU em pacotes; s23 de `real_replay2`):

| atraso de motor | s23: oscilação / limite / médio | s24 | s25 |
|---|---|---|---|
| 4 passos (80 ms) | 0,2° (p90 1,2) / 11% / 2,9 cm | 0,2° / 9% / 3,0 | **0,1° / 5% / 2,7** |
| 5 passos (100 ms) | 2,1° / 86% / 6,3 | 0,2° / 11% / 3,3 | **0,1° / 7% / 2,9** |
| 6 passos (120 ms) | 2,4° / 88% / 7,4 | 0,2° / 13% / 3,7 | **0,1° / 8% / 3,1** |

Em `low_slip` é igual (s24 ≤0,3°, s25 ≤0,1°). Falta confirmar no robô.

**2. Contra o kf2** (médias dos níveis):

| | kf antigo | **kf2** | s23 | s24 | s25 |
|---|---|---|---|---|---|
| percurso do robô (`eval_n19_lab`, 5 níveis) | 16,6 | 10,9 | 10,4 | **9,8** | 9,9 |
| 9 níveis, tudo (`eval_n19`) | 25,8 | 24,7 | 24,6 | 24,3 | 24,3 |
| 9 níveis, sem strafe | 11,6 | 10,0 | 9,9 | **9,1** | 9,4 |

| sem strafe, por nível | kf | kf2 | s23 | s24 | s25 |
|---|---|---|---|---|---|
| nominal | 7,9 | 7,8 | 8,4 | **7,7** | 7,8 |
| clean | 4,2 | 4,0 | **3,2** | 3,5 | 3,6 |
| low_slip | 4,3 | 4,1 | **3,4** | 3,7 | 4,0 |
| patch | **9,4** | 10,0 | 10,2 | 9,9 | 10,2 |
| push | 7,9 | 7,9 | 8,5 | **7,8** | 7,8 |
| all_bad | 14,2 | 12,8 | 15,6 | **11,4** | 12,6 |
| blind | **12,9** | 15,7 | 17,0 | 15,0 | 16,1 |
| moving_obj | 34,2 | 18,9 | **14,0** | 15,6 | 15,0 |
| spin_silent | 9,5 | 8,3 | 8,6 | **7,7** | 7,9 |

* **Boa parte da vantagem anterior era o kf mal ajustado para estas condições**: no percurso do robô, só reajustar leva o kf de 16,6 a 10,9 (`moving_obj`
  41,8 → 17,1). Os alunos tiram mais ~1 (10%), da ordem da variação entre sementes já medida (~0,6-1,0): não é um ganho demonstrado.
* Os alunos ficam claramente à frente só em `moving_obj` (14,0-15,6 × 18,9); em `clean`/`low_slip`, por 0,1-0,8; em nominal, manchas e empurrões, empate.
* **`yaw_scale` não entrou nesta avaliação**; era onde os alunos mais ganhavam (11 × 33 do kf antigo, sem atrasos). Falta medir contra o kf2.
* Com pose sem deriva (como o OptiTrack), `clean`, 4 passos, IMU na hora, caminho médio: kf antigo **1,8**, kf2 2,1, s25 2,6, s24 2,9 cm. Nos cantos os alunos
  são melhores (4,6-4,8 × 5,9). **Num teste com OptiTrack o previsto é o kf ganhar no erro médio.**
* s25 oscila menos e encosta menos no limite que o s24, com J equivalente: candidato ao robô.

**3. Strafe no piso nominal: ~92 cm para todos** (malha aberta 144 cm). Sem a cadeia do robô o kf ficava em 7,7 cm; a causa provável é o limite de 6,4 rad/s, que não
deixa margem para compensar o escorregamento. Infla o J de todos e esconde diferenças, por isso as médias sem strafe acima (recorte feito **depois** de ver os dados).
A malha aberta perde aí ~58% de 2,5 m; no robô o ganho lateral medido foi 0,96-0,98. `clean` perde ~10% e `low_slip` ~14%: **o piso nominal do simulador
escorrega de lado muito mais que o do lab**. Recalibrar o piso vem antes de mais sementes.

## 2026-12-19 tarde — `yaw_scale` contra o kf2 e recalibração do piso

### `yaw_scale` (GICP perde 28% de cada giro; mesmas condições do night19; `eval_yaw_lab`, `eval_yaw`)

| | kf antigo | kf2 | s23 | s24 | s25 |
|---|---|---|---|---|---|
| percurso do robô, J | 38,3 | 22,0 | **11,5** | 13,9 | 13,9 |
| giro de 360° (`lab_spin`), erro final | 29,7° | 13,7° | **3,2°** | 6,5° | 6,2° |
| conjunto padrão, J | 37,5 | 30,9 | **27,9** | 28,3 | **27,9** |

* É a maior vantagem dos alunos sobre o kf reajustado (J 37-48% menor no percurso do robô). Uma semente de avaliação; s24 e s25 com uma semente de treino.
* Com o giro bem medido há empate (nominal, `lab_spin`: kf2 3,2°, s23 3,2°, s24 e s25 3,0°). O argumento depende de o GICP real errar o giro, e com que
  frequência; falta medir nas gravações.

### Quanto o robô escorrega de lado (OptiTrack / velocidade enviada às rodas, por lado do quadrado, sem a rampa)

| | para a frente / trás | de lado |
|---|---|---|
| 2026-12-18, 0,25 m/s, malha aberta, kf e s23 | 0,99-1,04 (um trecho do kf: 1,06) | **0,96-0,99, centro 0,977** |
| 2026-12-15, 0,35 m/s, outros pontos do piso, antes da remontagem | — | 0,88-0,93 |

* **Correção**: a perda lateral "de 2 a 4%" vale só para o piso de 18/12; em 15/12 chegou a 12%. O alvo é a faixa 0,88-0,98.
* Malha aberta: o yaw deriva quase sempre para o mesmo lado (+0,1 a +1,5°/m), qualquer que seja o sentido do movimento. Não explicado e não modelado.

### O que faz o simulador escorregar (`floor_calib.py`, regime permanente, eficiência do strafe a 0,25 m/s)

| rolamento dos roletes [m] | motor original (ganho 4) | motor rígido (ganho 40) |
|---|---|---|
| 0 | 0,88-0,94 | 0,92-0,95 |
| 5e-4 (`low_slip`) | 0,86-0,92 | 0,90-0,94 |
| 1e-3 | 0,82-0,89 | 0,87-0,93 |
| 2e-3 | 0,74-0,80 | 0,79-0,88 |
| 5e-3 (o "nominal" até aqui) | **0,47-0,51** | 0,54-0,59 |

(faixa = aderência de 0,4 a 1,2; no motor rígido, até 2,0, exceto em 5e-3)

* **O atrito de rolamento domina**, e o nominal antigo (5e-3) está muito fora da faixa do robô: as vantagens do kf "no nominal" e o limite de ~92 cm no strafe
  eram num piso que o robô não tem.
* **O motor simulado não seguia o comando sob carga** e tirava mais 2-4%. Um motor de passo segue. Novo `EnvCfg.motor_kv` (4 por padrão; 40 = rígido). O 40 dá o
  mesmo com passo de física de 2 e 5 ms; o 200 piora com 5 ms.
* Amortecimento e atrito seco dos roletes, rigidez do contato e passo de 1 ms mudam pouco. **O teto fica em ~0,955, contra 0,977 medidos em 18/12**: não explicado.
* Escolha: `motor_kv=40`; avaliação com rolamento 5e-4 (0,90-0,94); treino com 1e-4 a 2e-3 (~0,79-0,95) mais os 20% de episódios limpos.

### Conferência com os quadrados do robô (`gate_floor`, `motor_kv=40`, piso `clean`, medianas de 80 robôs)

Atraso roda → corpo a 1,27 Hz com o motor rígido: 80 / 99 ms com 3 / 4 passos; robô 87 ms → **~3,4 passos**.

| | robô | simulador, 3 passos | 4 passos |
|---|---|---|---|
| kf, IMU em pacotes, 3 voltas: médio / canto / reta / máx. | 2,1 / 5,8-5,9 / 1,0 / 8,6-8,9 cm | 2,0 / 5,8 / 0,9 / 9,1 | 2,1 / 6,2 / 0,9 / 9,4 |
| kf: tempo no limite / oscilação | 12-13% / 0,3-0,4° | 14% / 0,1° | 16% / 0,1° |
| s23, IMU em pacotes, 3 voltas: oscilação / limite / médio | 2,2° / 89% / 7,2 cm | 0,2° / 10% / 3,1 | **1,6° a 1,2 Hz / 66% / 5,3** |
| s23, IMU na hora, 1 volta: médio / canto / yaw máx. / limite | 3,0 / 5,6 cm / 1,2° / 8,6% | 2,3 / 5,0 / 0,6° / 8,7% | 2,7 / 5,5 / 0,9° / 10,8% |
| malha aberta, 1 volta: médio / yaw no fim | 4,9-5,1 cm / 2,1-2,9° | 6,4 / −0,2° | 6,6 / −0,1° |
| malha aberta, 3 voltas: médio / yaw no fim | 3,9 cm / 8,5° | 6,9 / −0,3° | 7,1 / 0,0° |

* **Malha fechada bate** com o kf e com o s23 nas duas condições. A cobra agora surge entre 3 e 4 passos, onde está o atraso do robô (antes, entre 4 e 5). A
  amplitude dela ainda é menor que a real com 4 passos (5 passos: 2,3°, 89%, 7,1 cm).
* **Malha aberta não bate**: falta a deriva de yaw do robô e sobra ~2% de escorregamento. Uma ou duas rodadas reais por caso; o encaixe de roda que quebrou
  pode ter influído.
* Decisão: treinar. Fila `night20` (bb8, log `night20.log`, termina com `NIGHT20DONE`, código `rl_v5`): **kf3** = Kalman reajustado neste piso; **s26, s26b, s26c** =
  receita do s25 sobre o kf3, sementes 1-3, rolamento 1e-4 a 2e-3; avaliações `eval_n20_lab_a/b` (duas sementes), `eval_n20` (10 níveis), `replay_s26*`, com motor
  de 3-4 passos e rolamento 5e-4. Comparação principal: **s26 × kf3**, por semente, com a oscilação no giro (linhas `OSC`).

### Com que frequência o GICP real erra o giro? (`hwlab/mapping/gicp_turns.py`, logs do nó × OptiTrack)

Todos os giros de verdade gravados com o GICP ligado (as gravações da tarde de 18/12 não têm giro com a câmera):

| giro | chute inicial do GICP | verdade | GICP | giro perdido |
|---|---|---|---|---|
| ~90° à mão, 04/12 | nenhum | ~90° | 72-73° | ~20% |
| 90° | nenhum | 92,4-94,5° | 88,0° | 5-7% |
| 360° a 0,5 rad/s | nenhum | 363° (rodas) | 353° | 3% |
| 360° a 0,3 rad/s | nenhum | 361° (rodas) | 338° | 6% |
| 360° a 0,3 rad/s | giroscópio + rodas | 360,8° | 359,0° | 0,5% |
| 360° a 0,5 rad/s (`a`) | giroscópio + rodas | 363,0° | 357,8° | 1,4% |
| 360° a 0,5 rad/s (`b`) | giroscópio + rodas | 360,6° | **45,4°** | **87%, divergiu** |

* **Com a configuração atual: 1 falha em 3 giros**. Amostra mínima: o intervalo de 95% vai de ~1% a ~91%. Na `b` o GICP já entrou no giro
  com 18° de erro, vindo do strafe anterior (ver a conferência pelas imagens, abaixo).
* **O erro de escala de 28% (`yaw_scale`) nunca apareceu**: ou o GICP acerta (0,5-1,4%) ou se perde por completo. O mais parecido (~20%) é o giro à mão de 04/12, na
  configuração antiga.
* **Como ele se perde (`b`)**: acompanha ~39°, os inliers caem de 97% para 11-18% e o ângulo fica congelado até o fim do giro. Das leituras do giro em diante,
  81% tinham mais de 20° de erro, e **27% dessas não traziam o aviso** de rastreio perdido. É o modo do `gicp_v3` (`spin_fail`/`spin_silent`), não o do `yaw_scale`.
* **Consequência**: a maior vantagem dos alunos (`yaw_scale`) **não é sustentada pelas gravações**. No modo de falha observado, `spin_silent`, o giro
  empata: kf2 3,4°, s23 3,2°, s24 e s25 3,1°. O Kalman já se apoia na IMU. O que resta de vantagem está no objeto em movimento (`moving_obj`).
* **Não usar `yaw_scale` como resultado principal do artigo** sem mais giros reais. Para estimar a frequência: ~20 giros de 360° com câmera, metade com gente
  andando (2 de 20 daria um intervalo de ~1 a 32%).
* O banco da rodada `b` está **truncado** (179200 de 228459 páginas), provavelmente já na Orange Pi; `hwlab/mapping/carve_bag.py` recupera 1153 quadros de
  profundidade, até 42,4 s de 54. O giro depois disso só existe no log do nó.
* O aviso chega ao runtime: na `a`, 223 de 2110 mensagens (11%) saíram marcadas como inválidas pela covariância.

### Havia mesmo alguém na frente? Conferência pelas imagens de profundidade

O operador contestou a explicação "pessoa andando". Quadros conferidos a olho nos trechos das falhas:

| falha | o que a câmera mostra |
|---|---|
| `a`, andando para trás (33-40 s): posição congelada por ~8 s, inliers 0-17% | **pessoa**: entra aos 30 s, cobre quase toda a imagem aos 32 s e fica agachada a 0,5-0,85 m até ~38 s |
| `b`, strafe à direita (34-37 s): erro de posição vai a ~0,8 m | **pessoa** em pé ao fundo, que anda em direção à câmera e sai de quadro nesses segundos |
| `b`, giro (a partir de 39 s): o ângulo congela em ~39° | **ninguém andando** entre 39 e 42,4 s; só a cena parada e, com o giro, cadeiras e mesas próximas. Depois de 42,4 s não há imagem |

* **Correção**: a perda no giro da `b` não foi causada por alguém passando naquele momento. A leitura mais provável é que o GICP entrou no giro já perdido pelo
  strafe (posição e mapa errados) e **não se recuperou sozinho**, mesmo com a cena parada. Na `a` ele voltou sozinho quando a pessoa saiu.
* Há também erros sem ninguém citado nas anotações, nos quais não conferi a imagem: 3 a 6% do giro perdido sem giroscópio, +19% no strafe e 0,47 m de translação
  falsa numa volta (17/12). São de configuração ou escala, não de objeto em movimento.
* Para o simulador: uma pessoa real causou salto de 0,5-0,9 m e perda prolongada, não só o viés de 5 cm/s do `moving_obj`. Esse nível ainda não representa o caso.
* Para o robô: depois de uma perda longa, reiniciar o GICP ou relocalizar; filtrar o que está muito perto da câmera.

### O GICP piora com o tempo de uso (relato do operador) e o que o código explica

* **Relato** (versão antiga, só a câmera): num percurso padrão a odometria voltava ao ponto inicial. Depois de mostrar mais lugares à câmera e repetir o mesmo
  percurso, o erro aumentava. Sem números guardados.
* **No código** (`icp_odometry_component.cpp`): a cada 10 cm ou 5° o quadro inteiro entra no mapa, na pose estimada, **também em lugares já mapeados**. O erro
  do momento se mistura ao mapa (cada voxel guarda a média de tudo o que recebeu). Não há fechamento de laço nem correção posterior. Só saem voxels
  não tocados há mais de 100 inserções (~10 m ou ~500° de giro).
* Um quadro aceito com pose errada também entra. Na rodada `b` o GICP tinha **93-97% de inliers com 0,3 a 0,9 m de erro** (35-39 s): os inliers são medidos contra
  o próprio mapa e não denunciam a deriva.
* Compatível com a metade boa do relato: no replay do quadrado de 04/12, repetido por ~5 min, o mapa fica em ~2000 voxels e a pose volta a ~1 cm e 0,3° a cada
  volta. A parte em que piora (lugares novos e depois o mesmo percurso) **ainda não foi reproduzida**: a causa acima é hipótese.
* Candidatos a testar, um de cada vez: não inserir onde o mapa já cobre bem o quadro; não inserir logo após uma perda; mapa local curto; reiniciar entre rodadas.
* Consequência para o protocolo: reiniciar o GICP antes de cada volta esconde este defeito. Incluir o teste percurso → explorar → mesmo percurso.

Fila `night20`: kf3 pronto às 17:03, s26 treinando (iteração 8 às 17:05).

## 2026-12-19 — o GICP piora depois de ver mais lugares? (`gicp_memory.py`, saída bb8 `adapt/gicp_exp/out2`, `table2.txt`)

Réplica do nó em Python (`gicp_sim.RobotIcp`), imagens **reais** da rodada `a` sem o trecho com a pessoa (30-41 s), tocadas para a frente e para trás: a câmera volta à mesma
vista e o erro esperado é zero. Ida e volta usam quadros alternados (ruído diferente), mas a primeira e a última vista são do mesmo instante. Erro final de posição
em cm, depois da última passada pelo percurso:

| versão | só o percurso, 4× | percurso, parado em outro ponto, percurso | **percurso, outros lugares 2×, percurso** |
|---|---|---|---|
| antiga, só câmera (a do relato) | 4,1 / 4,1 / 4,1 / 5,7 | 3,0 / 5,3 / 3,0 / 3,8 | **41 / 10 / 48 / 3,5** |
| antiga, com rodas | 2,0 / 2,3 / 2,0 / 4,5 | 1,0 / 1,9 / 1,0 / 3,5 | 6,3 / 1,0 / 1,5 / 2,8 |
| **atual** (rodas + giroscópio, `params_lab`) | 1,7 / 0,5 / 1,7 / 0,1 | 0,2 / 0,2 / 0,2 / 0,1 | **26 / 10 / 5,9 / 7,3** |
| atual + não inserir onde o mapa já cobre ≥60% | 0,1 / 0,2 / 0,1 / 0,1 | 0,1 / 0,2 / 0,1 / 0,1 | **0,1 / 0,3 / 0,1 / 9,1** |
| atual + não inserir 1 s após rejeição | 6,7 / 0,5 / 6,7 / 0,1 | 0,1 / 0,6 / 0,1 / 0,1 | 1,8 / 26 / 8,5 / 1,1 |
| atual + mapa das últimas 30 inserções | 7,9 / 7,0 / 7,9 / 0,1 | 4,9 / 6,4 / 4,9 / 0,1 | 49 / 50 / 49 / 15 |

(quatro percursos: frente + esquerda; só frente; frente + esquerda com meia volta de exploração; o fim do giro)

* **O efeito relatado se reproduz, e a versão atual ainda o tem**: 0,2 → 6-26 cm de posição. O ângulo quase não sofre (≤1°). Sem lugares novos, com o mesmo salto de
  câmera, não há erro: a causa é ver outros lugares, não o tempo de uso.
* As modificações ajudam em relação à versão antiga só com câmera em 2 dos 4 percursos, empatam em 1 e perdem em 1. Sem rodas e giroscópio, a atual erra ~50 cm.
* Candidata: não inserir onde o mapa já cobre o quadro (3 de 4 percursos com ≤0,3 cm). **Não adotar ainda**: falhou no 4º, e no percurso inteiro (com a pessoa)
  a posição final ficou pior (29 × 8,7 cm) e o ângulo melhor (1,5 × 13,3°). Mapa curto piora.
* **Ressalvas**: uma única gravação; os percursos se sobrepõem (os dois primeiros controles do 1º e do 3º são os mesmos); movimento em marcha a ré; no 4º percurso ~75% dos
  quadros são rejeitados na 1ª passada, sem causa conhecida.
* **As 12 salas simuladas não valem**: a versão atual erra 30 cm (mediana, até 3 m) já no percurso simples, o que não acontece nas imagens reais. Não usar.
* Próximo: gravar no lab percurso → explorar → mesmo percurso, sem pessoas, com OptiTrack, e repetir esta comparação; só então mudar o nó.

## 2026-12-20 — GICP no laboratório: duas observações a testar, e revisão do rascunho do artigo

* **Reflexo do padrão infravermelho** (operador): o piso do laboratório reflete o padrão do projetor. Pode explicar parte do GICP pior que no simulador, que não modela isso.
  Hipótese não testada. Teste: cena parada, IR + profundidade, piso normal × coberto com material fosco, 3 repetições alternadas.
* **Nuvem borrada** (orientador): um tripé parecia mais grosso que um braço e detalhes finos sumiam. Falta saber se é a câmera (já num quadro), a amostragem (passo 8: ~7 cm entre
  pontos a 5 m, estimado) ou o mapa (voxel de 8 cm e quadros com pose errada). Teste: largura de um objeto conhecido em um quadro × no mapa.
* O orientador considera a odometria fraca. Falta medir contra uma referência com fechamento de laço nas mesmas gravações.
* **Correção de leitura das avaliações**: em `odom_stress.py --policies-only` os `--n-envs` robôs (2048) são **repartidos** entre os controladores, incluindo malha aberta e professor. O n por
  controlador e nível é 2048 / nº de controladores, não 2048. Informar assim no artigo.
* `yaw_scale` está **dentro** do treino dos alunos (sorteado em 30% dos casos, 0 a 35%); só `moving_obj` ficou de fora. Não chamar de OOD.

## 2026-12-20 — a culpa é do algoritmo ou da câmera? (`hwlab/mapping/slam_compare.py`, `slam_rtab.py`; saída bb8 `adapt/slam_cmp`)

Mesmas imagens para todos: gravação real `quadrado_20261218a`, 8-62 s a 15 Hz (quadrado de 1 m + giro de 360°, com uma pessoa na frente entre 30 e 41 s), OptiTrack como verdade.
**Não houve algoritmo claramente melhor. O borrão do mapa vem da câmera; o erro de posição, em parte, da escala da profundidade, que dá para calibrar.**

**1. A câmera** (profundidade crua, 570 px de foco)

| distância | degrau entre valores vizinhos | distância entre pontos com passo 8 |
|---|---|---|
| 1 m | 3 mm | 14 mm |
| 2 m | 12 mm | 28 mm |
| 4 m | **46 mm** | 56 mm |
| 6 m | **104 mm** | 84 mm |

* Os degraus batem com disparidade de 1/8 de pixel e base de ~75 mm (valores supostos): é limite do sensor. Com o robô parado no início, só 36% dos pixels têm leitura.
* Perna de tripé: 1,9-2,7 cm de largura a 1,36-1,54 m num quadro, sem engrossar. Com o robô mais longe ela **não tem leitura nenhuma** (sombra preta na imagem).

**2. Borrão do mapa**: mesmos trechos de superfície; espessura total mediana, em mm

| poses usadas para montar o mapa | 0,4-2 m | 2-4 m | 4-6,5 m |
|---|---|---|---|
| **OptiTrack** | 12,8 | 24,6 | **44,1** |
| nosso GICP | 13,1 | 23,9 | **40,0** |
| grafo com fechamento de laço | 12,1 | 24,3 | 40,9 |
| grafo, profundidade calibrada | 13,9 | 21,7 | 37,3 |
| RTAB-Map / calibrado | 15,8 / 13,8 | 24,3 / 23,3 | 44,9 / 38,3 |
| denso (TSDF) | 17,0 | 26,9 | 46,1 |
| rodas + giroscópio | 12,3 | 28,2 | 62,8 |
| robô parado (só câmera) | — | 18,4 | 24,7 |

* Trocar a pose não afina o mapa. Um quadro sozinho já tem ~20 mm a 4-6,5 m; ao mudar de ponto de vista os quadros discordam mais ~32-39 mm.
* Ressalva: o ângulo do OptiTrack tem erro de alguns décimos de grau (1° = 9 cm a 5 m) e entra na linha dele. O grafo, que minimiza esse desencontro, também não passa de ~37 mm.

**3. Trajetória** contra o OptiTrack (posição rms / máx. em cm, ângulo rms em graus)

| | como está | com escala e inclinação calibradas |
|---|---|---|
| **rodas + giroscópio, sem câmera** | **2,4 / 5,5 / 1,7°** | — |
| nosso GICP | 8,0 / 18,4 / 1,8° | **4,9 / 10,8 / 2,6°** |
| GICP sem reinserir (`skip`) | 10,4 / 28,2 / 3,0° | 9,5 / 30,9 / 2,5° |
| grafo com laços (usa quadros futuros) | 9,7 / 23,7 / 3,0° | 6,6 / 17,5 / **0,9°** |
| RTAB-Map (ICP + laços por proximidade) | 10,7 / 27,7 / 2,7° | 11,4 / 27,3 / 2,7° |
| denso (quadro contra modelo TSDF) | 16,6 / 32,0 / 3,1° | 21,6 / 41,7 / 3,3° |

* **Neste percurso curto, todo método com câmera foi pior que rodas + giroscópio.** Piso bom, 1 m de lado e uma volta: não vale para percursos longos nem para escorregamento.
* O grafo que **parte da pose do OptiTrack** se afasta dela (9,3 cm rms): as imagens, como estão, puxam para a posição errada.
* Calibração ajustada nesta gravação: profundidade × 0,955 além dos 0,96 atuais (total ~0,917) e câmera inclinada ~2° em dois eixos. A régua (17/12) dava 0,96 a ~2 m; o resto
  pode ser erro que cresce com a distância. **Ajustada e testada na mesma gravação**, com o OptiTrack: otimista. Não mudar o `params_lab.yaml` sem outra gravação.

**4. Percurso → outros lugares → mesmo percurso** (erro ao voltar, cm; rotas L / F / H / T)

| | |
|---|---|
| nosso GICP | 25,8 / 10,0 / 5,9 / 7,3 (repete os valores de 19/12) |
| nosso GICP, profundidade calibrada | **11,6 / 3,4 / 0,6 / 1,4** |
| denso | 15,0 / 13,4 / 13,0 / 13,6 |
| grafo com laços | **0,6 / 0,5 / 0,9 / 0,9** |
| RTAB-Map | 5,8 / 5,3 / 5,6 / 5,0 |

* Aqui o algoritmo importa: fechar laço resolve a piora do mapa. A calibração também reduz boa parte dela.
* Rodas + giroscópio dão zero neste teste por construção (os mesmos instantes, ida e volta): não comparar.

**Ressalvas**: uma gravação; só profundidade (não há cor gravada, então o RTAB-Map não usa reconhecimento por imagem); RTAB-Map, denso e grafo com parâmetros escolhidos por mim, sem
ajuste fino; o grafo roda fora de tempo real. O Motive trocou marcadores quando a pessoa tapou o corpo rígido (33 s) e o ângulo pulou ~7°: a montagem foi ajustada em separado antes e
depois, e 31,5-34,5 s não contam. Isso afeta o ângulo do OptiTrack nas análises anteriores desta gravação a partir de 33 s.

**Próximo**: (1) calibrar a profundidade em várias distâncias (parede, 1 a 6 m) e conferir em outra gravação; (2) pesar a câmera pela distância e confiar mais em rodas + giroscópio quando ela
discorda; (3) só então decidir sobre laços, que cabem em segundo plano na Orange Pi só se medirmos. O reflexo do projetor no piso segue sem teste.

## 2026-12-20 01:08 — night20 (parcial): s26 × kf3 no percurso do robô (`eval_n20_lab_a`, completo, 7 níveis)

Piso recalibrado, atrasos do robô; 2048 robôs repartidos entre 9 controladores (~227 cada por nível). J = cm + 100·rad no fim, menor é melhor.

| nível | kf2 | **kf3** | s23 | s25 | s26 | s26b | s26c |
|---|---|---|---|---|---|---|---|
| nominal | 5,7 | 5,6 | **4,7** | 6,5 | 7,0 | 7,0 | 7,4 |
| clean | 5,6 | 5,1 | **4,5** | 6,5 | 6,6 | 6,7 | 6,8 |
| mid_slip | 6,0 | 6,4 | **5,1** | 7,0 | 7,4 | 7,2 | 8,3 |
| blind | 5,0 | **4,9** | 14,3 | 15,7 | 6,9 | 7,4 | 6,8 |
| yaw_scale | 15,4 | 7,1 | **5,8** | 9,7 | 9,7 | 8,8 | 9,6 |
| spin_silent | 6,1 | 6,1 | **4,9** | 6,8 | 7,3 | 7,2 | 7,6 |
| moving_obj | 19,4 | 11,9 | 18,6 | 16,4 | **10,4** | 11,1 | 11,8 |
| **média** | 9,0 | **6,7** | 8,3 | 9,8 | 7,9 | 7,9 | 8,3 |

* **As três sementes do s26 perdem para o kf3 na média (7,9-8,3 × 6,7) e em 6 dos 7 níveis.** Ganham só em `moving_obj`: J 10,4-11,8 × 11,9 e erro ao longo do quadrado 7,5-7,9 × 9,2 cm.
* Erro médio ao longo do quadrado, nominal: kf3 3,8; s26 4,3 / 3,7 / 4,2 cm: empate. A perda vem do ponto final (quadrado 4,7-6,4 × 4,4 cm) e do giro.
* **O ganho visto na curva de treino não se confirma aqui**: lá o início inclui o ruído de exploração, e a distribuição de tarefas é outra.
* `yaw_scale` deixa de favorecer os alunos novos: o kf3 cai de 15,4 (kf2) para 7,1.
* Malha aberta termina com J 6,1 porque os erros do quadrado se cancelam; ao longo do caminho erra 7,3 cm (kf3 3,8). O simulador não tem a deriva de yaw do robô (2-3° por volta).
* s23 é o melhor em 5 níveis, mas falha sem odometria (`blind`) e é o que oscila no robô com IMU atrasada.
* Faltam `eval_n20_lab_b` (nos 3 níveis já prontos repete o resultado), `eval_n20` (10 níveis, com manchas, empurrões e `all_bad`) e os replays da cobra.

## 2026-12-20 01:40 — fila `night21` (bb8, tmux `night21`, log `night21.log`, termina com `NIGHT21DONE`, código `rl_v6`)

Começa sozinha depois do `NIGHT20DONE`. **Uma semente por ideia**: serve para escolher a receita, não para o resultado final do artigo.

| ordem | o quê | para quê |
|---|---|---|
| 1 | `replay3_s23`, `replay3_s25` (sobre o kf3, `motor_kv=40`) | refazer a tabela da cobra no piso recalibrado |
| 2 | `pid3`: PID simples ajustado nas mesmas condições | o artigo promete essa comparação |
| 3 | **s27** = s26 + `--res-l2 1.0 --res-l2-calm` | não mexer no Kalman quando está tudo bem. No piso antigo (s21/s22) isso empatava no nominal e só perdia em `yaw_scale`, que o kf3 já resolve |
| 4 | `kf4` + **s28** = s27 com objeto em movimento no treino (`--odom-mix-v 4`) | treinar onde o aluno ainda ganha; o Kalman é reajustado nas **mesmas** falhas |
| 5 | `eval_n21_lab` (9 níveis), `eval_n21` (11 níveis) | pid3, kf3, kf4, s26, s27, s28 (256 robôs por controlador) |
| 6 | **s26v** = s26 vendo os canais de vibração; `eval_vib_0.005` e `_0.002` | ablação isolada da vibração (só esse fator muda) |

* `mix_v=4`: em 15% dos trechos a pose é arrastada a 2-15 cm/s numa direção fixa e fica deslocada. **`moving_obj` (5 cm/s) deixa de ser inédito para o s28 e o kf4**; continua inédito para os demais.
* Novo nível `person`: a pose é arrastada 60 cm em 2 s e fica lá (no robô, uma pessoa causou 0,3-0,9 m). É mais rápido (30 cm/s) que qualquer falha do treino.
* Critério, decidido antes de ver: s27/s28 servem se ficarem a ≤0,5 de J do melhor Kalman em clean/nominal/mid_slip/patch/push **e** ganharem em `moving_obj` ou `person` por mais de 1. Se
  servirem, treinar mais duas sementes. Se não, o artigo fica com o resultado do Kalman.
* Testado antes: os 7 testes de `test_odom.py` passam e a fila inteira rodou em versão curta.

## 2026-12-20 11:55 — night20 completo e night21 parcial: s27 e s28 não passam no critério

**1. night21, percurso do robô** (`eval_n21_lab`, completo, 9 níveis, 256 robôs por controlador, uma semente de treino). J no fim, menor é melhor.

| nível | pid3 | kf3 | **kf4** | s26 | s27 | s28 |
|---|---|---|---|---|---|---|
| clean | 9,2 | 5,2 | **4,6** | 6,6 | 5,6 | 5,8 |
| nominal | 9,3 | 5,6 | **5,0** | 6,9 | 6,2 | 6,1 |
| mid_slip | 8,8 | 6,3 | **5,7** | 7,3 | 7,2 | 7,2 |
| patch | 8,9 | 6,5 | **6,1** | 7,7 | 7,0 | 6,9 |
| push | 8,8 | 5,7 | **5,1** | 7,1 | 6,2 | 6,3 |
| blind | 5,2 | **4,9** | 5,1 | 6,8 | 6,0 | 7,3 |
| spin_silent | 40,7 | 5,9 | **5,1** | 7,3 | 6,3 | 6,2 |
| moving_obj | 70,6 | 11,5 | **7,7** | 10,4 | 10,7 | 7,8 |
| person | 56,3 | 6,5 | **5,1** | 7,7 | 7,4 | 6,1 |
| **média** | 24,2 | 6,5 | **5,5** | 7,5 | 7,0 | 6,6 |

* **Critério definido antes: reprovados os dois.** Nos 5 níveis normais ficam 0,8-1,5 atrás do kf4 (limite 0,5); em `moving_obj` e `person` nenhum ganha (s28 7,8 × 7,7 e 6,1 × 5,1).
* **A vantagem dos alunos em `moving_obj` era ajuste do Kalman**: reajustado com essa falha (kf4), ele cai de 11,5 para 7,7, sem piorar nos níveis normais.
* A penalidade só em calmaria ajuda (s27 melhor que s26 em 8 dos 9 níveis, média 7,5 → 7,0), mas não chega ao Kalman de base. O s28 também perde para o próprio kf4 em que se apoia.
* Erro ao longo do quadrado (cm): nominal kf4 4,0, s27 3,5, s28 3,8; `moving_obj` kf4 6,3, s28 **5,5**; `person` 4,4 × 4,1. Aí os alunos ficam 0,2-0,8 cm à frente; perdem no ponto final e no giro.
  Esta métrica não era o critério e a diferença é pequena para uma semente.
* PID: serve de base simples, mas desaba quando a odometria mente (`moving_obj`, `person`, `spin_silent`).

**2. night20, percurso variado** (`eval_n20`, 10 níveis), média de J: kf3 5,1; s26/b/c 4,9/4,9/5,5; s23 5,3; s25 6,8; kf2 9,0. **Empate** entre kf3 e s26. Só `moving_obj` separa (9,9-10,8 × 12,5), e ali
falta o kf4. `eval_n21` (mesmo percurso, com kf4) está em curso: nominal kf4 3,7, s27 3,7, s28 3,7; `all_bad` 5,6, 4,9, 5,5.

`eval_n20_lab_b` repete o `_a`: média dos 7 níveis kf3 6,8 × s26/b/c 7,9/7,7/8,0.

**3. s23 segue o melhor nas condições normais** (night20, percurso do robô: nominal 4,3-4,7 × kf3 5,6-5,8; spin_silent 4,9-5,0 × 6,0-6,1), mas não foi comparado com o kf4 na mesma rodada, falha sem odometria
(`blind` 14,3) e oscila com IMU em pacotes:

| quadrado, 3 voltas, IMU em pacotes, piso recalibrado (`replay3_*`, `replay_s26`): oscilação / tempo no limite / erro médio | kf3 | s23 | s25 | s26 |
|---|---|---|---|---|
| motor 3 passos | 0,1° / 0,5% / 3,0 cm | 0,2° / 10% / 3,1 | 0,1° / 4% / 2,7 | 0,2° / 19% / 4,5 |
| motor 4 passos | 0,1° / 2% / 3,0 | **1,6° / 66% / 5,3** | 0,1° / 5% / 3,0 | 0,2° / 21% / 4,9 |
| motor 5 passos | 0,1° / 6% / 3,1 | **2,3° / 89% / 7,1** | 0,1° / 7% / 3,3 | 0,2° / 25% / 5,2 |

* A cobra do s23 se mantém no piso recalibrado e aparece já com 4 passos (no piso antigo, com 5). Com IMU na hora (o que o fw 2.3.5 faz) ele não oscila: 0,1° em 3-5 passos.
* s24-s26 não oscilam, mas o s26 erra mais no caminho que o kf3 (4,5-5,2 × 3,0-3,1 cm; s26b 3,9-4,2).

**Decisão**: sem sementes extras de s27/s28. Para o artigo, o Kalman reajustado é a base forte e o resultado honesto é que o RL residual não o supera em média no simulador; o que cada
um tolera fica na tabela. Falta: `eval_n21` e a ablação da vibração (`s26v`). Pendente medir s23 × kf4 na mesma rodada, com IMU na hora, antes de escolher o que vai para o robô.

## 2026-12-20 12:10 — fila `night22`: s23 × kf4 na mesma rodada (bb8, tmux `night22`, log `night22.log`, termina com `NIGHT22DONE`)

Começa sozinha depois do `NIGHT21DONE`. Só avaliação, sem treino: kf3, kf4, s23 e s28, 2048 robôs divididos entre 6 controladores (~341 cada, com malha aberta e professor).

* `eval_n22_lab_48` e `_49`: percurso do robô, 10 níveis, IMU na hora (fw 2.3.5), duas sementes de avaliação (o s23 tem uma só de treino).
* `eval_n22_lab_batch`: clean, nominal e mid_slip com IMU em pacotes (firmware antigo).
* `eval_n22`: percurso variado, 11 níveis.
* Critério, decidido antes: o s23 vai ao robô junto com o kf4 se ganhar por mais de 0,5 de J na média de clean/nominal/mid_slip/patch/push **nas duas** sementes de avaliação. Senão, vai só para reproduzir o dia 18/12.

**Quanto ainda há para ganhar com RL?** (percurso do robô, `eval_n21_lab`) O kf4 faz 4,6 em `clean` e 5,0 em `nominal`: as imperfeições do piso nominal custam só ~0,4 de J. O que
um controlador que se adapta poderia recuperar é da ordem da distância ao `clean`: mid_slip 1,1, patch 1,5, push 0,5, moving_obj 3,1, person 0,5. É uma estimativa, não um limite provado.
O professor, com informação privilegiada, faz 7,0-7,8 ali, pior que o kf4; mas foi treinado no piso antigo e sem estes atrasos, então também não é um teto.

## 2026-12-20 19:15 — night21 completo e night22 parcial: s23 passa no critério contra o kf4 por pouco

**night21, `eval_n21` (percurso variado, 11 níveis), J médio**: ik 20,5; professor 7,0; pid3 26,0; kf3 5,2; **kf4 4,9**; s26 5,0; s27 5,0; **s28 4,9**. Empate kf4 × s28.
O s26 ganha do kf4 em all_bad (4,7 × 5,6), blind (4,8 × 5,6) e mid_slip (4,8 × 6,2); o kf4 ganha em moving_obj (8,3 × 10,3) e person (4,4 × 5,6). O kf3 é o melhor em blind (4,4):
o reajuste do kf4 para objetos em movimento custou nos níveis sem odometria e com escorregamento.

**Ablação da vibração** (s26 × s26v, que ainda vê os canais de vibração; clean/nominal/mid_slip): com vibração 0,005 o s26 faz 4,6, o s26v 5,1 e o kf3 5,4; com 0,002, 4,3 / 4,8 / 4,1.
Ver a vibração não ajudou em nenhum dos dois níveis; o s26 (sem esses canais) é melhor. O kf3 ganha com vibração baixa e perde com alta.

**night22, percurso do robô, IMU na hora** (duas sementes de avaliação, ~341 robôs por controlador), J:

| nível | kf3 | kf4 | s23 | s28 |
|---|---|---|---|---|
| clean | 5,3 / 5,3 | 4,7 / 4,8 | **4,3 / 4,4** | 5,8 / 5,9 |
| nominal | 5,8 / 5,5 | 4,9 / 5,0 | **4,4 / 4,5** | 6,1 / 6,1 |
| mid_slip | 6,4 / 6,1 | 5,6 / 5,7 | **5,0 / 5,0** | 7,1 / 7,2 |
| patch | 6,5 / 6,6 | 5,9 / 6,0 | **5,1 / 5,0** | 6,8 / 6,8 |
| push | 5,8 / 6,0 | 5,2 / 5,1 | **4,8 / 4,5** | 6,3 / 6,2 |
| **média dos 5 (critério)** | 5,96 / 5,90 | 5,26 / 5,32 | **4,72 / 4,68** | 6,42 / 6,44 |
| blind | 4,8 / 4,9 | 5,0 / 5,1 | 14,3 / 14,3 | 7,3 / 7,4 |
| moving_obj | 11,9 / 11,9 | 7,7 / 7,4 | 18,9 / 18,1 | 7,8 / 7,5 |
| person | 6,6 / 6,7 | 5,1 / 5,1 | 13,3 / 13,8 | 6,1 / 6,2 |
| yaw_scale | 6,8 / 6,7 | 6,4 / 6,1 | 5,8 / 5,8 | 7,6 / 7,8 |
| média dos 10 | 6,6 / 6,6 | 5,6 / 5,5 | 8,1 / 8,0 | 6,7 / 6,7 |

* **Critério**: s23 − kf4 = 0,54 e 0,64 de J nas duas sementes → passa, mas por pouco (limiar 0,5). O s23 vai ao robô junto com o kf4.
* O s23 é o melhor em todas as condições normais, mas quebra quando a odometria falha (blind, moving_obj, person: 13-19 contra 5-8). O kf4 é o mais equilibrado.
* **IMU em pacotes** (`eval_n22_lab_batch`, clean/nominal/mid_slip): kf3 6,4; kf4 5,9; **s23 13,0** (cobra); s28 7,7. O s23 só pode ir ao robô com o fw 2.3.5 (IMU na hora).
* `eval_n22` (percurso variado) parcial, 5 de 11 níveis: nominal kf4 3,7 × s23 3,4; blind 5,5 × 8,1; moving_obj 8,2 × 12,1.

**Leitura estrutural** (por que os alunos empatam com o Kalman ajustado): o aluno é destilado de um professor que, no piso recalibrado, faz 7,0-7,6, pior que o kf4. O ajuste fino por PPO
parte desse aluno e só corrige o que o kf já faz. Além disso, o problema é quase todo de estimação (de onde estou, em quem confiar), onde o Kalman está perto do ótimo com ruído aproximadamente
gaussiano; a rede só tem vantagem quando o ruído não é gaussiano (odometria que falha). E o s23, especializado nas condições normais, não aprendeu a detectar a falha.

## 2026-12-20 20:00 — Kalman híbrido (`hybrid_kf.py`): rede que ajusta as incertezas do kf4; fila `night23`

**Ideia**: em vez de a rede corrigir a ação do Kalman (os alunos residuais), ela fica dentro do filtro. A cada passo de controle, uma GRU pequena (64) vê só o que o robô tem (as leituras do GICP,
suas inovações em unidades do esperado, a confiança e a incerteza atuais do filtro, giroscópio, comando e rodas) e devolve multiplicadores para as variâncias das leituras de rumo, posição e
velocidade (r_h, r_p, r_v) e dos ruídos de processo (q_e, q_s; estes passam a valer no passo seguinte), entre ×0,05 e ×20. Estrutura, ganhos, portão de rejeição e controlador do kf4
ficam iguais. Com a saída zerada o filtro é exatamente o kf4, que é onde o treino começa.

**Treino supervisionado, sem RL**: o filtro é feito de operações diferenciáveis, então a rede é treinada por retropropagação através dele (truncada a cada 25 passos) contra o erro
verdadeiro de rumo e posição do simulador, em unidades de J, com peso 5 no último segundo. Os robôs são guiados pelo próprio filtro, então os dados seguem o laço que vai rodar. Mesmos
robôs e falhas de odometria do ajuste do kf4 (mistura 4, rolamento 1e-4..2e-3, `robot_chain=1 motor_kv=40`); metade dos robôs faz os cenários do ajuste e metade, comandos aleatórios.

**Verificação**: com tensores sintéticos (sem simulador), o `Strong` refatorado dá resultado idêntico ao original (diferença 0,0), o híbrido com a rede zerada também, e o gradiente chega à rede.
No bb8, treino curto (512 robôs, 4 s, 4 episódios) roda (~11 s por episódio) e o `odom_stress` carrega o modelo como `ctl@` (smoke: nominal kf4 4,1 × akf 4,3, sem significado).

**Fila `night23`** (bb8, tmux `night23`, código `rl_v7`, começa depois do `NIGHT22DONE`, termina com `NIGHT23DONE`): `akf1` e `akf1b` (sementes 0 e 1, 4096 robôs, 300 episódios de 10 s)
e depois a mesma avaliação da night22 com kf4, s23, akf1 e akf1b: percurso do robô (duas sementes), IMU em pacotes e percurso variado.
Critério, decidido antes: o híbrido substitui o kf4 no robô se ganhar na média dos 10 níveis do percurso do robô nas duas sementes **e** não piorar mais que 0,3 em nenhum nível.

## 2026-12-20 20:10 — fila `teacher12`: professor no piso recalibrado (bb8, tmux `teacher12`, log `teacher12.log`, termina com `TEACHER12DONE`)

Começa depois do `NIGHT23DONE` (o híbrido tem prioridade). teacher12 = teacher10 com mais 600 iterações de PPO no piso recalibrado (`robot_chain=1 motor_kv=40`, rolamento 1e-4..2e-3), o
resto igual à receita do teacher10. O `robot_chain` não muda o vetor privilegiado (só o `act_delay` mudaria), então dá para continuar do teacher10. Depois, teacher10 e teacher12 contra o kf4 no
percurso do robô (clean, nominal, mid_slip, patch, push, moving_obj). Só vale destilar um aluno novo dele se o professor ganhar do kf4; hoje o teacher10 faz 7,0-7,6 ali, contra 5,0-5,6 do kf4.
Teste curto no bb8 rodou de ponta a ponta.

## 2026-12-21 10:30 — night23 (Kalman híbrido) e teacher12 completos; eval_n22 completo

**eval_n22 completo** (percurso variado, 11 níveis), média de J: kf3 5,19; **kf4 4,87**; s23 5,64; s28 5,01. O s23 ganha nos níveis normais (nominal 3,4 × 3,7; clean 3,3 × 4,0;
mid_slip 4,8 × 6,3), mas perde onde a odometria falha (blind 8,1 × 5,5; moving_obj 12,1 × 8,2; person 9,5 × 4,4).

**Treino do híbrido**: a avaliação fixa do treino quase não se mexeu. akf1 ficou em 6,46-6,52 (cenários) e 7,53-7,59 (aleatórios), e akf1b em 6,46-6,55 e 7,52-7,60. O kf4 sozinho faz 6,36 e 7,59.
Nos cenários do treino, o híbrido ficou um pouco pior que o kf4 durante os 300 episódios. A perda do treino (erro de estimação) não é a mesma coisa que o J de controle, e a rede quase não aprendeu nada útil para ele.

**Avaliação night23**, média de J por nível:

| nível | kf4 (48/49) | s23 (48/49) | akf1 (48/49) | akf1b (48/49) |
|---|---|---|---|---|
| nominal | 4,8/4,9 | 4,7/4,5 | 4,7/4,9 | 5,0/4,9 |
| blind | 5,0/5,2 | 14,4/14,2 | 5,1/5,1 | 5,2/5,2 |
| yaw_scale | 5,8/6,0 | 5,9/5,7 | 5,7/5,8 | 5,9/6,1 |
| moving_obj | 7,7/7,8 | 18,6/18,8 | **6,8/6,7** | 6,9/6,7 |
| mid_slip | 5,6/5,6 | 5,1/5,2 | 5,7/5,8 | 5,6/5,7 |
| clean | 4,6/4,6 | 4,5/4,5 | 4,5/4,6 | 4,7/4,8 |
| patch | 5,8/6,1 | 5,2/5,1 | 5,7/6,0 | 5,9/6,0 |
| push | 5,1/5,1 | 4,7/4,8 | 5,0/5,1 | 5,2/5,1 |
| spin_silent | 5,0/5,2 | 5,2/5,1 | 4,9/5,0 | 5,0/5,1 |
| person | 4,9/5,0 | 13,3/14,1 | 4,8/4,8 | 5,0/5,0 |
| **média** | 5,43/5,55 | 8,16/8,20 | **5,29/5,38** | 5,44/5,46 |

* IMU em pacotes (clean/nominal/mid_slip): kf4 5,70; s23 12,63; akf1 5,60; akf1b 5,83.
* Percurso variado (11 níveis): kf4 4,90; s23 5,63; akf1 5,07; akf1b 5,08. O híbrido piora em mid_slip (7,4/7,6 × 6,3) e um pouco nos níveis normais (+0,3), e melhora em moving_obj (7,3 × 8,1).

**Critério** (média dos 10 níveis nas duas sementes, nenhum nível pior que 0,3): **o akf1 passa**, com 5,29 × 5,43 e 5,38 × 5,55, e pior diferença +0,2 (mid_slip, semente 49). O akf1b não passa (5,44 × 5,43).
O ganho é pequeno e vem quase só de moving_obj (−0,9 a −1,1). Nos outros níveis fica empatado com o kf4, dentro de ±0,2. No percurso variado ele é pior que o kf4 (5,07 × 4,90), por causa de mid_slip.
Leitura: a rede aprendeu a desconfiar do GICP quando a inovação é anormal (objeto em movimento), o que o portão fixo do kf4 faz pior. Mas nas duas sementes ela não aprendeu nada além disso, e a escolha
da semente pesa tanto quanto o ganho. Para o paper, isso é um resultado honesto: a melhor arquitetura híbrida mantém o Kalman em todos os níveis, sem as falhas do s23 sem odometria, e só ganha
onde o ruído deixa de ser gaussiano. O akf1 pode ir ao robô ao lado do kf4, já que no pior caso empata com ele.

**teacher12** (teacher10 com mais 600 iterações no piso recalibrado), percurso do robô, semente 48, J:

| nível | teacher10 | teacher12 | kf4 |
|---|---|---|---|
| clean | 7,1 | 5,1 | 4,6 |
| nominal | 7,5 | 6,0 | 5,0 |
| mid_slip | 7,5 | 5,8 | 5,7 |
| patch | 8,1 | 6,2 | 5,8 |
| push | 7,6 | 6,1 | 5,1 |
| moving_obj | 7,7 | **5,9** | 7,7 |
| média | 7,58 | 5,85 | 5,65 |

O retreino ajudou muito (−1,7 na média) e o professor passou a ganhar do kf4 em moving_obj, mas ainda perde na média e nos níveis normais. O erro final de rumo do professor caiu (lab_square 2,9 → 1,9), mas o de
posição subiu (1,9 → 2,9). Pela regra decidida antes, não se destila aluno novo dele ainda. Ele é, no entanto, um professor bem melhor que o teacher10, e mais iterações provavelmente continuariam a melhorar.

Observação sobre o akf1: o melhor checkpoint salvo é o do episódio 24. Nenhuma avaliação posterior foi melhor na soma dos dois grupos, então o akf1 avaliado tem só 25 episódios de treino.

## 2026-12-21 16:15 — fila `night24`: adaptabilidade dos filtros (bb8, tmux `night24`, código `rl_v8`, termina com `NIGHT24DONE`)

**Pergunta**: um filtro que não foi ajustado para aquele robô (como acontece ao ir do simulador para o robô real) se recupera melhor com a rede híbrida do que sem ela? E melhor do que um Kalman adaptativo clássico?

**O que entrou no código**:
* `classical.InnovAdaptive` (`--kind akfc`) é o baseline clássico: o mesmo filtro do kf4, com as incertezas reestimadas a cada leitura pelas inovações (casamento de covariância, Mehra 1970; estilo Sage-Husa/Mohamed-Schwarz), sem aprendizado. Por canal (rumo, posição, velocidade), uma média móvel c de inovação²/esperado leva R ao valor que explica as inovações, (c·S − HPH')/R vezes R, entre lo e 20. Os ruídos de processo q_e e q_s passam a 1 + qg·(c − 1). Os três parâmetros a mais (taxa da média, lo, qg) são ajustados junto com os outros por CEM, partindo do kf4, com os mesmos robôs e falhas. Com taxa zero, o resultado é idêntico ao do kf4 (teste com tensores: diferença de 3e-7).
* `hybrid_kf.py --detune F --detune-slip S`: a cada episódio, cada robô recebe o filtro com todos os ruídos (q_e, q_s, p_s, r_p, r_v, r_h) multiplicados por um fator log-uniforme entre 1/F e F, e os priors de escorregamento (s0x, s0y) multiplicados por e^(±S). A rede não sabe quanto o filtro está errado e tem de descobrir isso pelas inovações. `hybrid_kf.py detune IN OUT --r R --q Q` grava um filtro desajustado de propósito (kf, akfc ou akf; a rede fica igual).
* `odom_stress.py` ganhou níveis fora de todas as faixas de treino e ajuste:
  * `gicp_noisy`: ruído do GICP ×3-4.
  * `gicp_slow`: GICP a 7 Hz com 200 ms de atraso.
  * `hi_slip`: rolamento 6e-3; a faixa de treino é 1e-4..2e-3.
  * `late_imu`: IMU com 50-70 ms de atraso; a faixa é 5-30.
  * `late_motor`: motores com 7-8 passos de atraso; a faixa é 2-6.
  * `gyro_off`: escala do giroscópio 5% errada; a faixa é ±2%.
  * `shift_all`: ruído do GICP, escorregamento, IMU e giroscópio fora da faixa ao mesmo tempo.

**Fila** (percurso do robô, semente 48, piso recalibrado, IMU nova):
1. Ajuste do akfc (~25 min).
2. `eval_n24_shift`: kf4, akf1 e akfc nos níveis nominal, moving_obj e mid_slip e nos 7 níveis novos. Responde aos itens 1 e 4.
3. `akf2`: híbrido treinado com `--detune 4 --detune-slip 0.15`, semente 0 (~4 h). Depois `eval_n24_shift2`, igual a `eval_n24_shift` com o akf2 incluído.
4. `eval_n24_detune_rhi` e `eval_n24_detune_rlo`: kf4, akfc, akf1 e akf2 com o filtro desajustado de propósito, e o kf4 ajustado como referência. Níveis clean, nominal, mid_slip, patch, moving_obj e shift_all.
   * rhi: confia 4× de menos no GICP e 4× demais no modelo (r ×4, q ×0,25).
   * rlo: o contrário (r ×0,25, q ×4).
5. `akf2b` (semente 1) e o mesmo teste de desajuste para ele.

Critério, decidido antes: o argumento de adaptabilidade vale se, nas duas formas de desajuste, o akf2 sobre o filtro desajustado fechar pelo menos metade da distância entre o kf4 desajustado e o kf4 ajustado, e ganhar do akfc desajustado. Isso precisa valer nas duas sementes (akf2 e akf2b). E ele não pode piorar mais que 0,3 em relação ao kf4 com o filtro ajustado.
Estimativa: akfc e a primeira avaliação por volta das 17h20; akf2 por volta das 21h30; avaliações de desajuste às 23h20; akf2b e o fim, por volta das 04h30 de 22/12.

## 2026-12-21 18:30 — resultado de `eval_n24_shift` (níveis fora das faixas de treino; kf4, akf1, akfc)

Ajuste do akfc terminou às 16h40: J 6,1 no conjunto de cenários do CEM. Parâmetros finais: taxa da média a_r 0,07, lo 0,37 e qg 0,89, ou seja, adaptação lenta e quase completa nos q.

Percurso do robô, semente 48. Cada célula: J (posição em cm / rumo em graus).

| nível | ik | professor | kf4 | akf1 (híbrido) | akfc (adaptativo clássico) |
|---|---|---|---|---|---|
| nominal | 6,1 (1,9/2,4) | 7,6 (1,9/3,3) | 5,0 (1,9/1,7) | **4,9** (1,7/1,8) | 5,3 (1,6/2,1) |
| moving_obj | **6,1** (1,9/2,4) | 7,5 (1,8/3,2) | 7,8 (4,6/1,8) | 6,9 (3,7/1,9) | 6,9 (3,1/2,2) |
| mid_slip | 6,9 (3,2/2,1) | 7,5 (1,8/3,3) | **5,6** (2,5/1,8) | 5,9 (2,6/1,9) | 6,4 (2,6/2,2) |
| gicp_noisy | 6,1 (1,9/2,4) | 7,3 (1,9/3,1) | **5,1** (1,5/2,0) | 5,3 (1,7/2,1) | 5,4 (1,4/2,3) |
| gicp_slow | 6,1 (1,9/2,4) | 7,6 (1,8/3,3) | 5,0 (1,8/1,9) | **4,8** (1,5/1,9) | 5,4 (1,5/2,2) |
| hi_slip | 18,1 (11,0/4,1) | 16,9 (11,7/3,0) | **7,5** (3,2/2,5) | 7,7 (3,2/2,5) | 10,0 (3,3/3,8) |
| late_imu | 6,1 (1,9/2,4) | 8,1 (1,9/3,6) | 5,1 (1,9/1,8) | **4,9** (1,7/1,9) | 5,3 (1,6/2,1) |
| late_motor | 5,6 (2,0/2,1) | 12,1 (3,5/4,9) | 5,5 (2,4/1,8) | **5,3** (2,1/1,8) | 6,3 (2,3/2,3) |
| gyro_off | **6,1** (1,9/2,4) | 7,7 (1,9/3,3) | 17,1 (1,9/8,7) | 17,1 (1,6/8,9) | 20,3 (1,6/10,7) |
| shift_all | 18,1 (11,0/4,1) | 18,1 (12,0/3,5) | 20,2 (2,8/10,0) | 20,1 (2,7/10,0) | 24,9 (2,8/12,6) |
| média | 8,53 | 10,04 | 8,39 | **8,29** | 9,62 |

**Leitura**:
* O híbrido (akf1) empata com o kf4 nos níveis fora da faixa: a média é 8,29 contra 8,39, e quase toda a diferença vem de moving_obj (−0,9). Nos outros níveis as diferenças ficam entre −0,2 e +0,3, dentro do ruído de uma semente. Ele perde de leve em mid_slip (+0,3), hi_slip (+0,2) e gicp_noisy (+0,2). Treinado só com 25 episódios, o akf1 não generaliza melhor que o kf4 para condições novas, mas também não quebra.
* O adaptativo clássico (akfc) é pior que o kf4 em quase tudo (média 9,62). Só empata com o akf1 em moving_obj (6,9), que é o caso que o casamento de covariância deveria resolver: inovações grandes por um tempo. Nos outros níveis, a adaptação lenta de q e R deixa o rumo pior (1,9-2,3° contra 1,7-1,9°). Em hi_slip (+2,5) e gyro_off (+3,2), aumentar q/R pelas inovações não corrige um erro de modelo, e piora. Para o paper: o baseline adaptativo clássico existe, foi ajustado com o mesmo CEM e não ajuda. Isso dá mais peso a qualquer ganho do akf2, mas também é um ponto a declarar: um adaptativo clássico mais elaborado (por exemplo, com estimação de viés) poderia se sair melhor.
* **Ponto fraco dos três filtros: escala errada do giroscópio.** Com a escala 5% errada (gyro_off), kf4, akf1 e akfc ficam com 8,7-10,7° de rumo no fim do percurso, quase todo no lab_spin (17-21°), contra 2,4° do ik, que não usa o giroscópio. O filtro confia tanto no giroscópio que a correção de rumo do GICP não compensa o erro acumulado no giro. Nem a rede (só muda incertezas) nem a adaptação clássica (idem) consertam um erro de escala, porque o erro não aparece como ruído e sim como viés. No shift_all isso domina: os filtros têm a melhor posição (2,7-2,8 cm contra 11 cm do ik e 12 do professor), mas o rumo 10° faz o J deles ficar acima do ik. Consequência prática: calibrar a escala do giroscópio no robô real antes do teste, e declarar no paper que os filtros dependem dessa calibração. Um estado de escala no filtro é o conserto natural e pode virar trabalho futuro.
  * **Correção (2026-12-21 19:45):** o filtro **já tem** um estado de escala do giroscópio (`kg` em `classical.Strong`), com desvio inicial fixo de 1,2%, que o CEM não ajusta. Com erro de 5% (mais de 4 desvios) ele aprende devagar demais. Além disso, a escala real já foi medida: −0,9 a −1,7% (2026-12-15 e 2026-12-18), dentro da faixa de treino de ±2%. O `gyro_off` é 3 a 5 vezes pior que o robô, então não deve ser apresentado como a fraqueza principal dos filtros.
* hi_slip (rolamento 3× acima da faixa) separa bem: ik 18,1 e professor 16,9 (11-12 cm de posição), contra kf4 7,5. Aqui o filtro com GICP vale muito, e o professor, que só viu a faixa de treino, não generaliza.
* O professor é o pior em quase todos os níveis com motor atrasado (late_motor 12,1, rumo 4,9°). Isso já era conhecido: é sensível a atraso de comando.

**akf2 em andamento** (iteração 150 de 300): na avaliação do treino, com filtros desajustados, 11,32/9,10 contra 11,15/9,06 do filtro sozinho. Até aqui, a rede não está recuperando o desajuste; o veredito fica para as avaliações de desajuste (`eval_n24_detune_*`).

## 2026-12-21 20:00 — direção do artigo, teto do Kalman e fila `lab1`

**Decisão (operador):** o esforço passa do treino para o robô. Protocolo com previsões registradas antes: `docs/protocolo_lab.md`. Tese a testar: atraso e atrito dos roletes pesam mais no resultado
do que a escolha entre controle aprendido e clássico. Literatura que sustenta o enquadramento: Greenberg et al., NeurIPS 2023 (arXiv 2310.00675: a vantagem da rede sobre o Kalman some quando ele também é
otimizado); Kunapuli et al., RSS 2025 (arXiv 2506.17832: RL e controle clássico quase empatam em comparação justa, só em simulação); Song et al., Science Robotics 2023 (arXiv 2310.10943: o RL ganha por otimizar
um objetivo melhor); arXiv 2611.24800 (simulação e hardware pareados em Ackermann, 5 rodadas por condição).

**Teto do kf4** (`ceiling_probe.py`, `runs/eval_ceiling_lab.txt`, percurso do robô, semente 48, ~256 robôs por controlador; parcial). `oracle` = mesmos ganhos, com posição e rumo verdadeiros:

| nível | kf4 | oracle | kf4, desvio inicial da escala do giroscópio 3% / 6% |
|---|---|---|---|
| nominal | 4,9 | **1,9** | 5,0 / 5,5 |
| moving_obj | 7,7 | **1,9** | 7,6 / 8,2 |
| mid_slip | 5,6 | **1,2** | 5,6 / 6,2 |

* Há espaço acima do kf4, e ele é de **estimação**: quase todo o ganho no nominal é rumo no giro de 360° (3,0° → 0,3°). É um limite que nenhum sensor do robô atinge, e o híbrido, que atua na estimação, não o reduziu.
* Hipótese em teste (`runs/eval_ceiling_cal.txt`): a causa é a escala do giroscópio, sorteada em ±2% por robô, que se calibra uma vez. Alargar a incerteza inicial dela no filtro não ajuda.

**Runtime do robô:** `--imu-batch` (IMU em pacotes de 112 ms por software), `--odom-bias` (deriva falsa na pose do OptiTrack; a verdade gravada fica limpa), `lab_block.py` (ordem alternada das rodadas) e uma trava que recusa um aluno com
o Kalman errado: o s25 foi treinado sobre o kf2 e o padrão do runtime é o kf. Testado sem robô (idade máx. da IMU 100 ms, 90 pacotes em 10 s; viés = v·t na pose e no twist, nos dois rumos). **Não testado na Orange Pi.**

**Fila `lab1`** (bb8, tmux `lab1`, código `rl_v9`, começa depois do `NIGHT24DONE`, termina com `LAB1DONE`): previsões dos blocos A a D para ik, kf4, s23, s24 e s25, dois sorteios. Só avaliação.
A linha `EFF` (eficiência em malha aberta) confere com o já medido no robô: 0,974-0,978 de lado e 0,996-1,001 à frente em 18/12.

**Volta automática à marca (ideia do operador):** `hwlab/runtime/go_home.py` e `lab_block.py --auto-home`. Só com o OptiTrack, até 0,12 m/s. Teste com robô simulado (cinemática simples, 400 partidas até 75 cm e 40°, strafe com
eficiência de 0,6 a 1,0, atraso de 60 a 160 ms): 0 falhas, pior erro final 0,7 cm e 0,5°, pior tempo 11,6 s; de 30 cm, 4,4 s. Para sozinho com OptiTrack perdido e com rodas invertidas. **Não testado no robô.**

**Fila `paper1`** (bb8, tmux `paper1`, código `rl_v10`, começa depois do `LAB2DONE`, termina com `PAPER1DONE`, saída `runs/paper1/`): tabela principal do artigo numa avaliação só, 10 níveis, 3 sorteios (51-53): ik, professor, pid4, kf4,
s23, s25, s28 e akf1. O `pid4` é o PID reajustado com as mesmas falhas do kf4: o pid3 nunca viu objeto em movimento, e compará-lo com o kf4 em `moving_obj` e `person` era injusto.

**Observação da night22 que faltava registrar:** ao longo do quadrado, nos 5 níveis normais, kf4, s23 e s28 ficam a até 0,6 cm um do outro (3,6-5,0 cm), contra 6,3-12,2 cm da malha aberta. A vantagem do s23 (0,4-0,9 de J) está no ponto final.
Em `moving_obj` o s28 erra menos no caminho que o kf4 (5,6 × 6,3 cm), mas seu J é maior nos 10 níveis.

**Teto do kf4 em percursos variados** (`runs/eval_ceiling_var.txt`, 21:04; posição cm / rumo ° / J, todos os percursos):

| nível | kf4 | oracle | kf4, desvio inicial da escala do giroscópio 3% / 6% (J) |
|---|---|---|---|
| nominal | 2,2 / 0,9 / 3,8 | 0,9 / 0,0 / **1,0** | 3,8 / 4,0 |
| mid_slip | 4,7 / 0,9 / 6,2 | 1,3 / 0,0 / **1,3** | 6,3 / 6,5 |
| patch | 2,7 / 0,9 / 4,3 | 1,0 / 0,1 / **1,1** | 4,1 / 4,4 |

* A folga também é de estimação, mas aqui boa parte é **posição**, não só rumo: em `mid_slip`, 3,4 cm dos 4,9 de J; o strafe cai de 9,9 para 2,9 cm e a diagonal de 12,3 para 2,7 cm.
  Portanto a conclusão "quase tudo é rumo no giro" vale para o percurso do robô no nominal, não em geral.
* No percurso do robô (`eval_ceiling_lab.txt`, agora completo), o mesmo vale nos outros níveis: patch 5,7 → 2,0, push 5,2 → 2,0, person 4,9 → 1,9. Em `gyro_off` o kf4 vai a 17,1, com 17° de erro no giro.
* Mesmo com verdade perfeita, o erro ao longo do quadrado variado só cai de 5,2 para 4,4 cm (no percurso do robô, de 3,9 para 2,8): essa parte não é de estimação; vem dos ganhos, dos atrasos e dos limites do controle.
* Alargar a incerteza inicial da escala continua sem ajudar. Falta a parte com a escala calibrada (`eval_ceiling_cal.txt`), que decide se o rumo se resolve com uma calibração.

**Escala do giroscópio calibrada** (`runs/eval_ceiling_cal.txt`, 21:15; percurso do robô, semente 48, 1536 robôs divididos entre 6 controladores; escala em ±0,3% em vez de ±2%). J, com o rumo final no giro entre parênteses.
"Sem calibrar": kf4 e oracle da `eval_ceiling_lab`; s23 e akf1 da `eval_n23_lab_48` (mesma semente, outra avaliação):

| | nominal sem | nominal com | moving_obj sem | moving_obj com |
|---|---|---|---|---|
| kf4 | 4,9 (3,0°) | **3,1** (0,9°) | 7,7 | **5,9** |
| akf1 | 4,7 (3,0°) | **3,0** (1,0°) | 6,8 | **4,8** |
| s23 | 4,7 (2,1°) | 3,8 (1,3°) | 18,6 | 18,5 |
| oracle | 1,9 (0,3°) | 1,9 (0,3°) | 1,9 | 1,9 |

* **Hipótese confirmada em grande parte:** a calibração sozinha fecha 60% da distância do kf4 à pose verdadeira no nominal (1,8 de 3,0) e leva o giro de 3,0° a 0,9°. O kf4 não chega a 1,9; sobram 0,5° e 0,3 cm na média.
* **A ordem no nominal se inverte.** Sem calibrar, o s23 ficava 0,1 a 0,5 abaixo do kf4 (n22 e n23, sementes 48 e 49); calibrado, fica 0,7 acima. A vantagem dele vinha de tolerar melhor o erro de escala no giro, não de controlar melhor.
  Uma semente e dois níveis: falta repetir antes de usar no artigo. Nenhum controlador foi retreinado ou reajustado com a escala calibrada.
* Em moving_obj o que sobra é posição, e a calibração não a muda. Ali o akf1 mantém a vantagem sobre o kf4 (4,8 × 5,9).
* **Treino:** não há motivo para treinar um estimador de rumo para o giro; calibrar resolve a maior parte. A folga que resta é a posição com odometria ruim ou escorregamento.
* **Robô** (correção de 2026-12-22: estes números são só de 15/12; ver a entrada das 23:15): o runtime não corrige a escala. O medido em 15 e 18/12 foi −1,4 a −1,7% no giroscópio e −0,9 a −1,0% no quaternion, igual nos dois sentidos. Se ela for estável entre dias, ±0,3% é plausível; isso ainda não foi mostrado.
  A correção teria de valer para todos os controladores, e as previsões teriam de usar a mesma condição.

**Fila `gyrocal`** (bb8, tmux `gyrocal`, `bb8_queues/run_gyrocal.sh`, código `rl_v10`, começa depois do `PAPER1DONE`, termina com `GYROCALDONE`, saída `runs/gyrocal/`): só avaliação, mesmos sorteios e argumentos das filas originais, muda só a escala do giroscópio.
* `table_cal_{51,52,53}`: a tabela do `paper1` com escala em ±0,3%. Comparar com `runs/paper1/lab_*`, semente a semente.
* `*_cal_{51,52,53}`: previsões dos blocos A, B, C, D e G com ±0,3%.
* `*_meas_{51,52}`: os mesmos blocos com 0,983-0,991, que é o robô como medido em 15 e 18/12, sem correção. É a condição do runtime atual. O simulador usa uma escala só para giroscópio e quaternion, que no robô diferem ~0,5%.
* **Critério, fixado antes:** a vantagem do s23 no nominal é atribuída à escala se ele tiver J menor que o kf4 sem calibrar e maior calibrado, nas três sementes. Se a ordem variar entre sementes, o texto diz só que os dois empatam.
* Teste curto (4 robôs por condição, não serve de resultado): roda até o fim; o ik sai idêntico nas duas escalas, como esperado, porque não usa o giroscópio.

## 2026-12-22 22:30 — resultados de `night24`, `lab1`, `lab2`, `paper1` e `gyrocal`; fila `rhi`

Todas as filas terminaram sem erro (gyrocal às 12h23). Cópia dos `.txt` no notebook em `~/holodex/modelos/res_2212/`.

**1. Tabela principal (`paper1`, 3 sorteios, percurso do robô, escala do giroscópio em ±2%).** Caminho no quadrado [cm] / J, média dos três sorteios:

| nível | ik | pid4 | kf4 | s23 (RES) | s25 (RES-D) | s28 (RES-F) | akf1 |
|---|---|---|---|---|---|---|---|
| clean | 6,4 / 5,0 | 6,1 / 9,9 | 3,9 / 4,8 | 3,7 / **4,3** | 3,8 / 6,5 | 4,2 / 5,6 | 3,9 / 4,5 |
| nominal | 7,3 / 6,0 | 6,4 / 9,7 | 3,9 / 5,1 | 3,9 / **4,4** | 3,9 / 6,6 | 3,9 / 6,1 | 3,9 / 4,9 |
| mid_slip | 12,1 / 6,7 | 8,1 / 10,5 | 5,0 / 5,8 | 4,8 / **5,0** | 4,6 / 7,1 | 4,9 / 7,1 | 5,2 / 5,9 |
| patch | 8,7 / 9,1 | 6,7 / 9,9 | 4,7 / 5,9 | 4,3 / **4,8** | 4,6 / 7,3 | 4,6 / 6,8 | 4,6 / 5,9 |
| push | 7,3 / 6,4 | 6,3 / 9,7 | 3,9 / 5,2 | 3,8 / **4,5** | 3,9 / 6,6 | 3,9 / 6,1 | 4,0 / 5,0 |
| blind | 7,3 / 6,0 | 8,0 / 6,2 | 4,5 / 5,2 | 6,2 / 14,4 | 5,6 / 15,9 | 4,6 / 7,2 | 4,5 / **5,1** |
| spin_silent | 7,3 / 6,0 | 6,7 / 32,9 | 4,0 / 5,2 | 4,0 / **5,0** | 4,0 / 7,1 | 3,9 / 6,2 | 3,8 / **5,0** |
| yaw_scale | 7,3 / 6,0 | 6,5 / 113,3 | 3,9 / 6,0 | 3,8 / 5,9 | 3,9 / 9,8 | 3,9 / 7,6 | 3,9 / **5,7** |
| person | 7,3 / 6,0 | 37,8 / 66,1 | 4,3 / 5,2 | 13,5 / 13,3 | 11,9 / 13,4 | 4,1 / 6,0 | 4,2 / **4,9** |
| moving_obj | 7,3 / **6,0** | 38,3 / 71,1 | 6,3 / 7,8 | 15,3 / 19,0 | 13,7 / 17,4 | 5,6 / 7,7 | 5,6 / 6,9 |
| média | 7,8 / 6,3 | 13,1 / 33,9 | 4,4 / 5,6 | 6,3 / 8,1 | 6,0 / 9,8 | 4,4 / 6,6 | 4,4 / **5,4** |

* Nos 5 níveis normais, kf4, s23, s25 e s28 ficam a até 0,5 cm um do outro no caminho; a malha aberta fica 2,4 a 7,1 cm atrás do kf4. O s23 tem J 0,5 a 1,1 abaixo do kf4.
* O reajuste com objetos em movimento não salvou o PID: 38 cm em `person` e `moving_obj`. Ele não tem estimador que rejeite a pose errada.
* O s28 ganha do kf4 em J só em `moving_obj`, por 0,1; nos outros 9 níveis perde por 0,8 a 2,0.

**2. Escala calibrada (`gyrocal`): critério cumprido.** J no nominal, sorteios 51/52/53: sem calibrar, kf4 5,0/5,2/5,1 e s23 4,4/4,5/4,3; calibrado, kf4 3,2/3,3/3,2 e s23 4,0/3,9/3,9. A ordem se inverte nos
três. Portanto a vantagem do s23 no nominal vem de tolerar o erro de escala. Calibrado, o s23 fica 0,2 a 0,7 atrás nos 5 níveis normais (média 4,0 × 3,5) e o akf1 0,2 à frente do kf4 (3,3 × 3,5).
O erro no caminho não muda (até 0,1 cm): a calibração só mexe no ponto final, pelo rumo no giro (kf4 3,1° → 1,1°).

**3. Adaptabilidade (`night24`): critério reprovado; a ideia sai do artigo.** J, desajuste `rlo` (confia demais no GICP):

| | nominal | mid_slip | moving_obj |
|---|---|---|---|
| kf4 ajustado | 5,0 | 5,7 | 7,6 |
| kf4 desajustado | 6,3 | 7,0 | 15,4 |
| akf2 / akf2b sobre ele | 7,1 / 7,5 | 7,3 / 8,0 | 25,9 / 28,4 |
| akfc sobre ele | 7,0 | 8,0 | 14,4 |

A rede piora o filtro desajustado nas duas sementes. Com o filtro certo, o akf2 também perde do kf4 em `moving_obj` (8,8 × 7,7; akf2b 10,8).

**4. Achado não planejado: o desajuste `rhi` é melhor que o kf4 neste percurso.** `rhi` = kf4 com ruído de medição ×4 e de processo ×0,25. J, `rhi` × kf4: nominal 3,4 × 5,0; clean 3,2 × 4,7; mid_slip 3,4 × 5,7; patch 4,6 × 6,0;
moving_obj 3,4 × 7,6. No caminho ele é um pouco pior no nominal (4,4 × 3,9 cm) e no clean (5,0 × 3,9), e melhor em `moving_obj` (4,5 × 6,3). Uma semente de avaliação. **Ele é melhor que o s23 no nominal mesmo sem calibrar** (3,4 × ~4,4, avaliações diferentes).
Consequência: "Kalman bem ajustado" não pode ser dito do kf4 sem ressalva. Hipótese: o CEM otimizou a média de 9 percursos e o `rhi` troca strafe por giro.

**5. Previsões do laboratório** preenchidas em `docs/protocolo_lab.md`, seção 3.1, para o robô como medido, sem correção. Em piso com eficiência de strafe abaixo de ~0,75, s23 e s25 ficam 2 a 5 cm à frente do kf4;
mas eles treinaram com rolamento até 7e-3 e o kf4 só até 2e-3, então a comparação não é justa ali.

**Fila `rhi`** (bb8, tmux `rhi`, `bb8_queues/run_rhi.sh`, código `rl_v10`, começou às 22h21, termina com `RHIDONE`, saída `runs/rhi/`; só avaliação, sorteios novos 61 e 62):
* `lab_*` e `var_*`: kf4, m2 (×2, ×0,5), rhi (×4, ×0,25), m8 (×8, ×0,125), kf2 e s23, no percurso do robô e nos 9 percursos variados.
* `floor_{kf2,rhi}_{51,52}`: a curva de piso do bloco B, mesmos sorteios da `lab1`, para o kf2 (ajustado na faixa larga de piso) e o rhi.
* **Critério, fixado antes dos resultados:** o kf4 está mal ajustado se alguma variante tiver J médio nos percursos variados (11 níveis) pelo menos 0,3 menor nas duas sementes. Se ela só ganhar no percurso do robô, é especialização: o texto declara a troca e o
  kf4 continua. O teste curto (~28 robôs por controlador) já mostrou o rhi pior no strafe variado (7 × 4 cm), o que aponta para especialização.
* A vantagem dos alunos em piso escorregadio é atribuída à faixa de treino se o kf2 fechar pelo menos metade da distância entre kf4 e s23 na eficiência de 0,62.

## 2026-12-22 23:15 — escala da IMU corrigida no runtime, igual para todos os controladores

Decisão do operador: todos os controladores usam a mesma escala. As previsões de `docs/protocolo_lab.md` 3.1 passaram para a condição calibrada (`*_cal_*`), antes de qualquer rodada.

* `run.py --imu-scale ARQ` multiplica o giroscópio (z do robô) e o rumo da IMU (por incrementos) antes de qualquer controlador ler; os fatores ficam no `meta.json`. Sem a opção, nada muda.
* `imu_scale.py` mede os dois fatores em giros no lugar com OptiTrack (`lab_block imu`: 3 voltas para cada lado, 2 vezes). Recusa um sentido só, rodadas com mais de 0,3% de diferença ou amostras faltando.
  O `lab_block` não roda os blocos A, B, G, C e D sem o arquivo.
* **Correção do registro:** "15 e 18/12" estava errado: −1,4 a −1,7% (giroscópio) e −0,9 a −1,0% (quaternion) são **só de 15/12**. A rodada `ik_calspin` de 18/12 (uma volta, horária) dá quaternion ×1,0070, contra ×1,0093-1,0101 em 15/12: 0,2 a 0,3% de
  diferença entre dias. O giroscópio dela não serve (IMU em pacotes, 1 amostra em ~11 no log, incerteza de ~1%). Por isso os fatores são medidos no próprio dia. A condição `meas` da `gyrocal` representa só 15/12.
* Testes sem robô: giros sintéticos com ruído, vibração, amostra corrompida e virada do relógio (erro de até 0,05%); laço completo do `run.py` com P4 falsa, `--dry-run`, para ik, kf4 e s23 com IMU em pacotes: os três recebem os mesmos valores. **Não testado na Orange Pi.**
* O nó do GICP continua com o giroscópio sem correção, como nas gravações usadas para ajustá-lo.

**Fila `rhi`, parte do piso** (sorteios 51 e 52, escala em ±2%): caminho do kf2, do rhi e, da `lab1`, do kf4 e do s23:

| eficiência | kf4 | kf2 | rhi | s23 |
|---|---|---|---|---|
| 0,94 | 3,0-3,2 | 2,4-2,4 | 5,0-5,3 | 2,3-2,6 |
| 0,92 | 3,3-3,5 | 2,5-2,7 | 4,4-4,8 | 2,6-2,9 |
| 0,89 | 3,3-3,7 | 2,6-2,8 | 3,8-4,1 | 2,7-3,1 |
| 0,80 | 4,0-4,5 | 3,2-3,5 | 5,4-5,6 | 3,3-4,1 |
| 0,71 | 8,5-8,8 | 5,8-6,2 | 10,4-10,9 | 5,5-6,4 |
| 0,62 | 14,0-14,6 | 10,4-10,5 | 16,0-16,3 | 9,4-10,1 |
| 0,54 | 19,3-19,8 | 16,3-16,7 | 21,2-21,7 | 15,0-15,3 |
**Critério do piso cumprido:** a 0,62, o kf2 fecha ~85% da distância entre kf4 e s23, e até 0,89 empata com o s23. A vantagem do s23 sobre o kf4 no caminho vem da faixa de piso em que cada um foi preparado, não do aprendizado.
O kf2 só não acompanha o s23 em 0,54 (16,3-16,7 × 15,0-15,3). O rhi é o pior Kalman no caminho em todos os pisos. O kf2 nunca viu objeto em movimento no ajuste; falta vê-lo em `moving_obj` e `person` (`lab_61/62`).

## 2026-12-23 — fila `rhi` completa: o kf4 fica; o kf2 é bom em piso escorregadio e quebra com odometria ruim

`lab_{61,62}` e `var_{61,62}` terminaram sem erro às 03h32. Dois sorteios, escala do giroscópio em ±2%, sem calibrar. Pares = sorteio 61 / 62.

| média | kf4 | m2 | rhi | m8 | kf2 | s23 |
|---|---|---|---|---|---|---|
| J, percursos variados (11 níveis) | 4,95 / 4,83 | 4,88 / 4,86 | 5,46 / 5,53 | 5,72 / 5,70 | 8,75 / 8,85 | 5,65 / 5,65 |
| J, percurso do robô (10 níveis) | 5,66 / 5,51 | 4,89 / 4,85 | 4,21 / 4,20 | 4,10 / 4,06 | 8,88 / 9,03 | 8,29 / 8,13 |
| caminho no quadrado do robô [cm] | 4,45 / 4,44 | 4,43 / 4,43 | 4,71 / 4,66 | 4,76 / 4,75 | 7,56 / 7,79 | 6,43 / 6,35 |

**Critério (fixado em 22/12): o kf4 não está mal ajustado.** Precisava de uma variante com J médio variado pelo menos 0,3 menor nos dois sorteios. O m2 empata (−0,07 / +0,03); rhi e m8 são 0,5 a 0,9 piores.
A vantagem do rhi e do m8 no percurso do robô (J 1,3 a 1,6 menor) é especialização: eles perdem no strafe variado (nominal 6,9 e 7,8 × 3,4 cm) e em `mid_slip` (J 9,6-10,1 × 6,1-6,3).
**O m2 não substitui o kf4:** ele ganha 0,7 a 0,8 de J no percurso do robô e em `moving_obj`, mas perde em `mid_slip` (8,0 × 6,1-6,3), e escolhê-lo por causa do percurso do robô seria ajustar no teste.

**O kf2 não serve de Kalman único.** Ele nunca viu odometria arrastada: J no percurso do robô de 18,7-19,0 em `moving_obj` e 13,1-13,3 em `person` (kf4: 7,9 e 4,9-5,0), e caminho de 9,8 cm sem odometria (kf4: 4,5).
Nesses casos ele falha como o s23 (19,1 e 13,3-14,2). Logo a falha do s23 em `moving_obj` também não é própria do aprendizado: um Kalman que não viu a falha erra igual.

**O que sobra a favor do aprendizado:** nos percursos variados o s23 acompanha o melhor Kalman nas duas pontas do piso, e cada Kalman só é bom em uma. J (61 / 62):

| nível | kf4 | kf2 | s23 |
|---|---|---|---|
| nominal | 3,8 / 3,7 | 4,7 / 4,9 | 3,3 / 3,3 |
| clean | 3,9 / 3,9 | 4,5 / 4,8 | 3,3 / 3,3 |
| mid_slip | 6,3 / 6,1 | 4,7 / 4,9 | 4,8 / 4,7 |

No caminho médio vale o mesmo: nominal 1,8 / 2,6-2,7 / 1,9 e mid_slip 3,7 / 2,7 / 2,8. Ressalvas: uma semente de treino; giroscópio sem calibrar, condição que favorece o s23 em J (`gyrocal`); não há Kalman ajustado ao mesmo tempo no piso largo e com objetos em movimento.
Este achado não estava previsto.

**Fila `kfcal`** (bb8, tmux `kfcal`, `bb8_queues/run_kfcal.sh`, só avaliação, saída `runs/kfcal/`, termina com `KFCALDONE`), tudo com escala em ±0,3%:
* kf2 nos blocos A, B, G, C e D, sorteios da `gyrocal`, para ter previsão se ele entrar no bloco B do laboratório.
* `var_cal_*`: kf4, kf2, s23 e s25 nos percursos variados. **Critério, fixado antes:** "o s23 cobre as duas faixas de piso" só se sustenta se, nos dois sorteios, o J dele ficar no máximo 0,3 acima do melhor Kalman em nominal, clean e mid_slip.
* `table_cal_*`: kf4, m2, rhi, kf2 e s23 no percurso do robô: a vantagem do rhi sobre o kf4 existe com o giroscópio calibrado? (descritivo, não muda a escolha.)

## 2026-12-23 (madrugada) — por que o s23 vai bem nos dois tipos de piso? Fila `whys23`; kf2 no bloco B

**Decisão do operador:** o kf2 entra no bloco B do laboratório (`lab_block B`: 25 rodadas por piso). D não muda.
Também pediu para explorar o caso em que o s23 ganha e entender o motivo.

**O que os dados da `rhi` já mostram** (`var_61/62`, média dos dois sorteios, erro final em cm; giroscópio sem calibrar):

| piso, percurso | kf4 | kf2 | s23 |
|---|---|---|---|
| nominal, strafe esq. / dir. | 3,4 / 3,5 | 6,0 / 6,2 | 3,4 / 2,9 |
| nominal, diagonal | 3,5 | 4,8 | 3,3 |
| mid_slip, strafe esq. / dir. | 8,8 / 9,9 | 5,9 / 5,8 | 5,7 / 9,1 |
| mid_slip, diagonal | 13,1 | 4,6 | 6,3 |

A diferença está quase toda no movimento lateral e na diagonal. Em giro o s23 ganha no rumo (1,6-1,7° × 3,0-3,2°), mas essa parte some com o giroscópio calibrado (`gyrocal`), e no strafe à direita em `mid_slip` ele perde do kf2.
Portanto "cobre os dois pisos" vale para a média, não para todo percurso.

**Hipótese, lida nos ganhos dos filtros:** a eficiência lateral inicial e a incerteza dela são 0,88 ± 0,04 no kf4, 0,78 ± 0,14 no kf2 e 0,75 ± 0,21 no kf (base do s23). O kf4 quase fixa o piso: ótimo no piso em que foi ajustado e lento para corrigir em outro.
O kf2 parte de um meio-termo e paga por isso no piso bom. Um filtro com ganhos fixos tem de escolher; a rede pode ler o piso no começo do movimento e corrigir.

**Fila `whys23`** (bb8, tmux `whys23`, `bb8_queues/run_whys23.sh`, código `rl_v11`, começa após a `kfcal`, termina com `WHYS23DONE`), giroscópio calibrado:
1. `why_*` (`why_floor.py`): erro no tempo, estimativa de eficiência contra a verdadeira, o que a rede acrescenta ao comando, e kf4+/kf2+ = o mesmo filtro informado da eficiência real de cada robô.
2. `kfw`, `kfwb`: Kalman ajustado na faixa larga de piso **e** com objetos em movimento, duas sementes de busca. É a referência que faltava.
3. `floor_*`: seis pisos e três falhas de odometria, 9 percursos, dois sorteios, as três sementes de treino do s23.

**Critérios, fixados antes dos resultados** (J médio dos percursos variados; pisos = clean, nominal, fl1, mid_slip, fl4, hi_slip):
* **O ganho existe** se, nos dois sorteios, a média das três sementes do s23 ficar no máximo 0,3 acima do melhor Kalman em cada um dos seis pisos, e pelo menos 0,5 abaixo de cada Kalman, tomado sozinho, na média dos seis.
* **É do ajuste, não do aprendizado**, se o kfw ou o kfwb ficar a até 0,3 do s23 (média das sementes) na média dos seis pisos, nos dois sorteios.
* **É conhecer o piso** se o kf4+ fechar pelo menos metade da distância entre kf4 e s23 no erro médio de caminho em strafe e diagonal, com rolamento de 2e-3 ou mais. Senão, está na lei de controle.
* `hi_slip` (6e-3) está dentro da faixa de treino do s23 (até 7e-3): isto não testa extrapolação.

## 2026-12-23 (tarde) — `kfcal` completa e `whys23` parcial: o ganho do s23 nos dois pisos não se sustenta

`kfcal` terminou sem erro às 07h21. Da `whys23` falta parte do sorteio 62 de `floor_*`. Giroscópio em ±0,3%.

**1. `var_cal`, critério não atendido.** O s23 podia ficar no máximo 0,3 de J acima do melhor Kalman nos três níveis e nos dois sorteios (61 / 62):

| nível | kf4 | kf2 | s23 | s25 |
|---|---|---|---|---|
| nominal | 2,8 / 2,9 | 4,4 / 4,3 | 3,2 / 3,3 | 3,7 / 3,7 |
| clean | 3,0 / 3,1 | 4,2 / 4,2 | 3,0 / 3,1 | 3,7 / 3,7 |
| mid_slip | 5,4 / 5,4 | 4,5 / 4,3 | 4,5 / 4,7 | 4,6 / 4,7 |

Falha por pouco: 0,4 em nominal nos dois sorteios e 0,4 em mid_slip no 62. Parte da vantagem vista na `rhi` vinha do giroscópio sem calibrar.

**2. `floor_61`: o ganho não existe pelo critério fixado, que exigia os dois sorteios.** J, s23 = média das três sementes de treino:

| nível | kf4 | kf2 | kfw | s23 |
|---|---|---|---|---|
| clean | 2,9 | 4,0 | 3,6 | 3,2 |
| nominal | 2,8 | 4,2 | 3,6 | 3,5 |
| fl1 | 2,8 | 4,2 | 3,6 | 3,8 |
| mid_slip | 5,2 | 4,3 | 3,9 | 4,6 |
| fl4 | 20,1 | 11,5 | 12,3 | 12,7 |
| hi_slip | 36,2 | 30,9 | 31,6 | 31,4 |
| média dos seis | 11,7 | 9,9 | 9,8 | 9,9 |

O kfw, um Kalman só reajustado, empata com o s23. A semente 1 do s23 é a melhor das três nos pisos bons (nominal 3,1 × 3,8 e 3,5).
Nas falhas de odometria o kf4 é o melhor de todos (moving_obj 7,2 × 12,1-13,9 do s23 e 17,3 do kfw). Ajustar com objetos em movimento na faixa larga não deu ao kfw a robustez do kf4.

**3. `why_*`: em strafe, a questão é conhecer o piso.** Erro médio no tempo [cm], média dos sorteios e dos dois lados (s23 = três sementes):

| rolamento | kf4 | kf4+ | kf2 | kf | s23 |
|---|---|---|---|---|---|
| 5e-4 | 2,3 | 1,8 | 4,3 | 3,3 | 2,4 |
| 2e-3 | 7,3 | 3,2 | 4,3 | 3,5 | 5,1 |
| 4e-3 | 33,6 | 21,5 | 21,9 | 21,6 | 22,8 |
| 6e-3 | 60,5 | 55,4 | 56,0 | 55,4 | 56,0 |

O kf4+ fecha mais de 100% da distância entre kf4 e s23 a partir de 2e-3. O s23 também não melhora o próprio Kalman de base (kf) em strafe escorregadio: a cobertura do piso ruim vem da incerteza inicial larga do kf, e a rede ajuda no piso bom.
**A parte da diagonal do critério não pode ser avaliada:** ali o kf4+ e o kf2+ erram 28-39 cm, até no piso bom. A eficiência medida em malha aberta não serve de referência na diagonal; causa ainda não isolada. Não usar esses números.

**4. O kfwb não é uma segunda semente.** `classical.py` fixava a semente dentro de `score()`, e `--seed` não mudava a busca: os ganhos do kfw e do kfwb são idênticos. A diferença entre os dois (até ~0,4 de J) é só sorteio de robôs. Corrigido; com `--seed 0` a busca é a mesma de antes.
O critério "do ajuste" pedia o kfw **ou** o kfwb, então continua avaliável com uma busca só.

**5. Protocolo:** coluna do kf2 na curva do bloco B preenchida. No bloco C o kf2 faz 20,8 cm de caminho e termina a 39,8 cm: falha como os alunos.

### Fechamento da `whys23` (13h20, sorteio 62 completo, sem erros)

J médio dos seis pisos (61 / 62): kf4 11,7 / 11,9; kf2 9,9 / 10,0; **kfw 9,8 / 9,7**; s23, média das três sementes, 9,9 / 10,0. Caminho: 6,9 / 7,0; 5,7 / 5,8; 5,6 / 5,6; 5,6 / 5,7 cm.

* **O ganho não existe** pelo critério: falha nos dois sorteios. Em nominal o s23 fica 0,6-0,7 acima do kf4, e na média dos seis empata com kf2 e kfw.
* **É do ajuste, não do aprendizado**: critério atendido nos dois sorteios (kfw 0,1 e 0,3 melhor que o s23).
* **É conhecer o piso**: atendido em strafe; na diagonal, não avaliável.
* Nenhum ajuste ganha em tudo: em moving_obj, kf4 7,2 / 7,0, s23 13,2 / 13,1 e kfw 17,3 / 17,5.
* A média dos seis pisos é dominada pelos dois mais escorregadios (J de 12 a 36). Nos quatro primeiros, kf4 3,4 / 3,6, kfw 3,7 / 3,6 e s23 3,8 / 3,8.
* O kfw tem uma só busca e uma só avaliação com três falhas; não substitui o kf4 no artigo nem entra no protocolo.

## 2026-12-23 (noite) — melhorar o Kalman ao máximo. Fila `kfbest`

**Decisão do operador:** não treinar mais alunos; o esforço em simulação passa a ser melhorar o Kalman.

**Lido nos dados da `whys23`, antes da fila:**
* Em strafe com rolamento de 4e-3 e 6e-3 (eficiência 0,62 e 0,48), kf4+, kf2, kf e s23 param todos em roda/comando de 1,3 a 1,43, abaixo do necessário (1,6 e 2,1). Hipótese: é o limite de roda do robô (6,4 rad/s), com parte da margem gasta no rumo.
  Se for, nenhum controlador acompanha o strafe nesses pisos, e o J médio dos seis pisos (e o próprio ajuste na faixa larga) é dominado por casos sem solução.
* Diagonal: o kf4 estima bem na média, mas com desvio de 0,07 entre robôs (0,02 em strafe), e o kf4+ erra 40-60 cm. Hipótese: em malha aberta o robô gira, e a eficiência por eixo medida assim não vale em malha fechada.

**Fila `kfbest`** (bb8, tmux `kfcalx`, `kftune0`, `kftune1`, `kffront`; `bb8_queues/run_kfbest.sh`; código `rl_v12`; saída `runs/kfbest/`; giroscópio calibrado nas avaliações):
1. `axes`: eficiência por eixo na diagonal, em malha aberta e fechada, e tempo com roda no limite.
2. `cal_61/62`: **calibração do piso sem gabarito.** O robô anda 0,75 m para a esquerda, para a direita e para a frente (9 s); o próprio filtro, com incerteza inicial larga e odometria nominal, estima a eficiência, e a rodada parte desse valor com desvio de no máximo 0,04.
   `kf4c`, `kf2c`, `kfwc` = calibrados no piso da rodada. `kf4c5` e `kf4c20` = kf4 calibrado em 5e-4 e em 2e-3 e usado em outros pisos: o custo de a calibração ficar velha.
3. `tune0/1`: Kalman ajustado com objetos em movimento em cinco faixas de piso (1e-4 até 2e-3, 2,5e-3, 3e-3, 4e-3 e 7e-3), duas buscas por faixa (semente 0 a partir do kf2, semente 1 a partir do kf4).
4. `front_61/62`: os dez filtros nos mesmos níveis.

O avaliador ganhou `--batch`: os nove percursos rodam ao mesmo tempo em robôs diferentes. Validação: kf4 e kf2 têm de repetir o J de `floor_61/62` a até 0,4 nos pisos até 2e-3.

**Critérios, fixados antes dos resultados.** Pisos viáveis = clean, nominal, fl1, mid_slip e fl25 (2,5e-3):
* **A calibração serve** se, nos dois sorteios, o kf4c ficar pelo menos 0,5 de J abaixo do kf4 na média dos viáveis, no máximo 0,3 acima dele em cada um, e no máximo 0,3 acima em `moving_obj`.
* **O s23 está fora do alcance do Kalman** se nenhum dos dez filtros, nos dois sorteios, ficar a até 0,3 dele ao mesmo tempo na média dos seis pisos (9,9 / 10,0) e em `moving_obj` (13,2 / 13,1). Relatar também com a média só dos viáveis.
* **Substitui o kf4** o filtro que, nos dois sorteios, tiver média dos viáveis pelo menos 0,3 menor, sem piorar mais de 0,3 em nenhum viável, `moving_obj`, `person` ou `blind`. Escolha pelos sorteios 61/62, confirmação em sorteios novos (63/64).

## 2026-12-24 — `kfbest` completa: nenhum Kalman substitui o kf4; a calibração do piso ajuda onde escorrega, mas não passa no critério

A fila terminou às 00h38 de 24/12, sem erros e sem quedas. J nos sorteios 61 / 62; viáveis = média de clean, nominal, fl1, mid_slip e fl25; seis = média de clean, nominal, fl1, mid_slip, fl4 e hi_slip.

**1. O avaliador `--batch` é válido, no limite.** kf4 e kf2 repetem `floor_61/62` a até 0,4 em todos os pisos até 2e-3 (valores arredondados; o kf2 chega a 0,4 em clean e nominal). Diferenças menores que isso entre filas diferentes não significam nada; comparar dentro da mesma fila.

**2. Calibração do piso: critério não atendido.**

| filtro | viáveis | clean | nominal | fl1 | mid_slip | fl25 | seis | moving_obj | person | blind |
|---|---|---|---|---|---|---|---|---|---|---|
| kf4 | 4,2 / 4,5 | 2,9 / 3,2 | 2,7 / 2,9 | 2,7 / 2,8 | 5,1 / 5,4 | 7,7 / 8,3 | 11,6 / 11,8 | 7,7 / 6,9 | 3,3 / 3,4 | 4,3 / 4,3 |
| kf4c | 3,5 / 3,5 | 3,0 / 2,7 | 3,1 / 3,0 | 3,2 / 3,1 | 3,8 / 3,8 | 4,5 / 4,9 | 9,4 / 9,5 | 7,7 / 7,8 | 4,1 / 3,8 | 4,9 / 4,8 |
| kf4c5 | 4,9 / 4,9 | 3,1 / 2,9 | 3,2 / 3,1 | 3,4 / 3,3 | 6,0 / 6,2 | 9,0 / 9,0 | 12,2 / 12,2 | 7,6 / 7,9 | 4,1 / 3,7 | 4,9 / 4,6 |
| kf4c20 | 4,7 / 4,8 | 5,2 / 5,1 | 5,2 / 5,3 | 4,2 / 4,3 | 3,7 / 4,0 | 5,1 / 5,2 | 11,4 / 11,5 | 10,3 / 9,9 | 6,8 / 6,8 | 12,3 / 11,9 |
| kf2c | 3,6 / 3,5 | 3,4 / 3,3 | 3,4 / 3,2 | 3,6 / 3,6 | 3,7 / 3,6 | 3,9 / 4,0 | 9,4 / 9,3 | 15,8 / 16,1 | 5,5 / 5,5 | 4,5 / 4,7 |
| kfwc | 3,4 / 3,5 | 3,1 / 3,1 | 3,2 / 3,2 | 3,2 / 3,2 | 3,6 / 3,7 | 4,0 / 4,3 | 9,2 / 9,4 | 12,6 / 12,3 | 4,7 / 4,9 | 4,3 / 4,4 |

* A média dos viáveis passa (0,7 e 1,0 abaixo do kf4). Falham os limites por nível: no 61, +0,4 em nominal e +0,5 em fl1; no 62, +0,9 em moving_obj.
* O ganho está em mid_slip e fl25 (strafe e diagonal); nos pisos bons há perda pequena. Em `forward` o kf4c muda para pior, de 0,4 a 1,3 cm, conforme piso e sorteio.
* Calibração velha custa caro: medida em 2e-3 e usada em piso bom, J vai de 2,7-2,9 para 5,2-5,3 (blind, de 4,3 para 12). Medida em 5e-4 e usada em 2e-3, fica pior que sem calibrar.
* **Causa provável da perda no piso bom (hipótese):** a estimativa sai enviesada em cerca de -0,02 no piso 5e-4 (x 0,974 contra 0,995; y 0,896 contra 0,916 medidos em malha aberta) e espalha 0,032 entre robôs em y, contra 0,012 de variação real. O viés pode ser a partida do robô (atraso de motor) lida como escorregamento em trechos de só 3 s. Não testado.

**3. Os dez filtros: nenhum substitui o kf4.**

| filtro (faixa, semente) | viáveis | seis | moving_obj | person | blind |
|---|---|---|---|---|---|
| kf4 | 4,4 / 4,2 | 11,7 / 11,4 | 7,7 / 7,3 | 3,6 / 3,6 | 4,3 / 4,4 |
| 2e-3 s0 | 4,4 / 4,3 | 11,5 / 11,5 | 8,7 / 8,7 | 3,4 / 3,4 | 3,9 / 3,9 |
| 2e-3 s1 | 5,1 / 5,0 | 12,5 / 12,5 | 6,4 / 6,2 | 3,5 / 3,7 | 4,7 / 4,7 |
| 2,5e-3 s0 | 3,7 / 3,8 | 10,5 / 10,5 | 10,6 / 9,9 | 3,7 / 3,7 | 6,2 / 6,1 |
| 2,5e-3 s1 | 4,1 / 4,3 | 11,6 / 11,6 | 7,5 / 7,4 | 3,7 / 3,7 | 5,2 / 5,3 |
| 3e-3 s0 | 3,9 / 4,0 | 10,6 / 10,7 | 10,8 / 10,8 | 3,8 / 3,8 | 6,2 / 6,2 |
| 3e-3 s1 | 3,8 / 3,8 | 10,7 / 11,1 | 9,5 / 8,8 | 3,9 / 4,1 | 5,9 / 5,8 |
| 4e-3 s0 | 3,6 / 3,6 | 9,8 / 9,7 | 14,5 / 14,5 | 4,9 / 4,8 | 7,6 / 7,6 |
| 4e-3 s1 | 3,7 / 3,8 | 10,2 / 10,2 | 11,2 / 11,3 | 4,4 / 4,6 | 8,0 / 8,1 |
| 7e-3 s0 | 3,4 / 3,8 | 9,4 / 9,8 | 16,7 / 17,5 | 5,7 / 6,2 | 8,9 / 9,0 |
| 7e-3 s1 | 3,4 / 3,4 | 9,2 / 9,5 | 13,1 / 14,0 | 5,3 / 5,6 | 11,7 / 11,6 |

Em geral, quanto mais larga a faixa de piso do ajuste, melhor nos pisos escorregadios e pior quando a odometria mente. Todo filtro que melhora os viáveis em 0,3 ou mais nos dois sorteios piora `moving_obj` e `blind` além do limite. Uma busca só não basta: as duas sementes diferem até 3,6 em moving_obj na mesma faixa.

**4. s23 contra os dez filtros (referência da `whys23`, média das três sementes).**
* O critério "a até 0,3 nos seis pisos e em moving_obj" fica no limite: o 4e-3 s1 dá 10,20 / 10,23 contra 9,88 / 9,97 (diferença de 0,32 e 0,26) e 11,2 / 11,3 contra 13,2 / 13,1. Com as referências arredondadas do critério (9,9 / 10,0) ele passa; sem arredondar, perde por 0,02. É empate, não vantagem do s23.
* Nos quatro pisos viáveis em que há s23 (sem fl25), 3,8 / 3,8 contra 3,4 / 3,6 desse filtro. Em person, 9,4 / 9,2 contra 4,4 / 4,6; em blind, empate (7,9 / 8,0 contra 8,0 / 8,1).
* Com calibração, o kfwc fica melhor que o s23 na média dos seis pisos e nas três falhas, mas usa uma manobra de 9 s que o s23 não teve.

**5. Diagonal: a hipótese do giro não explica.** Em malha aberta o rumo final erra só 1,6°, e mesmo assim a eficiência é 1,25 em x e 0,61 em y (5e-4). Em malha fechada, com comando de roda só 14% maior em y, é 1,01 e 0,88. A resposta na diagonal muda muito com pequena mudança do comando, e x e y ficam acoplados.
Hipótese nova, não testada: a 45° duas rodas ficam com comando zero, e o ponto é singular. O modelo de eficiência independente por eixo não vale ali; os números de kf4+/kf2+ na diagonal continuam sem uso.

**Decisão:** o kf4 continua como Kalman principal e nada muda no protocolo nem no artigo por causa desta fila. A confirmação em 63/64 não roda, porque nenhum filtro passou.

## 2026-12-24 (noite) — última rodada do Kalman: calibração do piso corrigida. Fila `kfcal2`

Critérios escritos antes dos resultados (só o teste curto tinha rodado). Se não passar, a simulação do Kalman para aqui.

**O que muda na calibração** (`floor_cal.py`, usado igual na avaliação e na busca): o erro de posição acumulado na partida de cada trecho é esquecido; o escorregamento é tratado como constante durante a manobra; sy pode ser a média dos dois strafes. O módulo mede também a eficiência verdadeira nos mesmos trechos, só para pontuar.

**Fila** (bb8, tmux `kfcal2`, `bb8_queues/run_kfcal2.sh`, código `rl_v13`, saída `runs/kfcal2/`, fim `KFCAL2DONE`):
1. `vars`: cinco variantes da manobra (`old` = a da `kfbest`; quatro de 9 s, uma de 18 s) contra a eficiência verdadeira, pisos 5e-4 e 2e-3, sorteios 71/72. Regra automática: a primeira da lista (as mais curtas vêm antes) a até 0,003 do menor pior-caso de erro rms.
2. `kfc_*`: quatro filtros ajustados já partindo da calibração, com objetos em movimento; piso de 1e-4 até 2,5e-3 e até 4e-3, buscas a partir do kf4 (s1) e do kf2 (s0). O kf4 dirige a calibração em todos os casos.
3. `ev_63/64`: kf4, kf4c, kfwc e os quatro, em sorteios novos, 112 robôs por percurso e controlador (na `cal_*` da `kfbest` eram 64).

**Critério.** Viáveis = clean, nominal, fl1, mid_slip, fl25. Um filtro calibrado **passa** se:
* a média dos viáveis ficar pelo menos 0,5 de J abaixo do kf4 em cada um dos dois sorteios; e
* na média dos dois sorteios, ficar no máximo 0,3 acima do kf4 em cada viável, em moving_obj, em person e em blind.

Os limites por nível passam a usar a média dos sorteios porque o próprio kf4 varia 0,8 entre sorteios em moving_obj. É mais frouxo que o da `kfbest`, e a calibração antiga continuaria reprovada por ele (fl1 +0,4, moving_obj +0,5, person +0,6, blind +0,6).
Com cinco ou mais candidatos, um pode passar por sorte: o de menor média dos viáveis entre os que passarem é repetido em 65/66, com o mesmo critério, e só então conta.
Mesmo passando, vale apenas para calibração feita no piso da rodada, com odometria boa durante a manobra.

### Resultado de `kfcal2` em 63/64: o kf4 calibrado passa; os quatro reajustados não. Falta a repetição em 65/66

A fila terminou às 00h35 de 25/12, sem erros e sem quedas.

**Manobra escolhida pela regra: `long`** (três trechos de 6 s, 1,5 m cada, 18 s). Pior rms entre pisos e sorteios: old 0,042, settle 0,037, hold 0,037, both 0,034, long 0,029. O viés em y no piso 5e-4 cai de -0,028 para -0,006, o que apoia a hipótese da partida lida como escorregamento. O erro ainda espalha 0,027-0,029 entre robôs, contra 0,008-0,013 de variação real.
Em 6e-3 a estimativa volta a ter viés (+0,05), já perto do limite de roda.

J menos J do kf4, robô a robô, sem arredondar (viáveis: cada sorteio; demais: média dos dois sorteios; erro-padrão 0,06-0,09 nos pisos bons, 0,12-0,22 em mid_slip, fl25 e moving_obj):

| filtro | viáveis 63 / 64 | clean | nominal | fl1 | mid_slip | fl25 | moving_obj | person | blind | critério |
|---|---|---|---|---|---|---|---|---|---|---|
| **kf4c** | -1,00 / -0,91 | -0,38 | -0,03 | +0,25 | -1,32 | -3,29 | -0,15 | -0,05 | -0,63 | **passa** |
| kfwc | -1,02 / -0,87 | -0,04 | +0,14 | +0,37 | -1,51 | -3,69 | +5,25 | +1,07 | -0,59 | não |
| 2,5e-3 s1 | -0,89 / -0,88 | -0,26 | +0,08 | +0,36 | -1,34 | -3,26 | +0,68 | +0,30 | -0,44 | não |
| 4e-3 s1 | -0,73 / -0,72 | -0,28 | +0,10 | +0,39 | -1,04 | -2,80 | -1,59 | -0,06 | -0,52 | não |
| 2,5e-3 s0 | -0,51 / -0,35 | -0,12 | +0,44 | +0,75 | -0,63 | -2,58 | -0,73 | +0,09 | -0,23 | não |
| 4e-3 s0 | -0,64 / -0,42 | -0,25 | +0,37 | +0,67 | -0,76 | -2,67 | -0,31 | -0,06 | -0,54 | não |

* J do kf4c nos viáveis: 3,3 / 3,3 contra 4,3 / 4,2 do kf4. Caminho: 2,2 / 2,1 contra 2,8 / 2,8 cm. Fora dos viáveis (fl4 e hi_slip) também melhora: 11,4 / 11,5 contra 20,1 / 19,9 e 29,9 / 30,1 contra 36,1 / 35,6.
* A folga em fl1 é pequena (+0,25, limite 0,30, erro-padrão 0,07): no piso 1e-3 a calibração custa um pouco, porque o valor inicial do kf4 já está certo ali.
* Reajustar os ganhos partindo da calibração não ajudou: os ganhos do kf4 com o valor calibrado são os melhores. O 4e-3 s1 é o melhor com objetos em movimento (5,8 contra 7,2-7,6 do kf4), mas falha em fl1.

**Repetição em andamento:** `run_kfcal2_confirm.sh` (tmux `kfconf`, `ev_65/66`, 160 robôs por percurso e controlador, fim `CONFIRMDONE`), mesmo critério. Inclui o kf4 calibrado em 5e-4 e em 2e-3 e usado nos outros pisos, só como informação.

### Repetição em 65/66: o kf4 calibrado NÃO passa, por 0,04 em fl1. O padrão de ganhos e custos se repete

Terminou às 04h32 de 25/12, sem erros e sem quedas; 160 robôs por percurso e controlador. Mesmo critério, sem arredondar.

J menos J do kf4 (viáveis: cada sorteio; demais: média dos dois). kf4c5 e kf4c20 = calibrado em 5e-4 e em 2e-3 e usado em todos os pisos, só informação.

| filtro | viáveis | clean | nominal | fl1 | mid_slip | fl25 | moving_obj | person | blind | critério |
|---|---|---|---|---|---|---|---|---|---|---|
| kf4c, 63/64 | -1,00 / -0,90 | -0,38 | -0,03 | +0,25 | -1,32 | -3,29 | -0,15 | -0,05 | -0,63 | passa |
| **kf4c, 65/66** | -0,95 / -1,05 | -0,41 | +0,07 | **+0,34** | -1,49 | -3,50 | +0,02 | +0,03 | -0,26 | **não** |
| kf4c5, 65/66 | +0,70 / +0,61 | -0,50 | +0,04 | +0,60 | +1,33 | +1,79 | -0,01 | -0,02 | -0,43 | não |
| kf4c20, 65/66 | +0,07 / +0,08 | +1,46 | +1,83 | +1,18 | -1,51 | -2,59 | +2,05 | +2,38 | +6,10 | não |

* **Decisão:** pela regra escrita antes, a calibração não substitui o kf4 como padrão. O limite não muda depois do resultado. A simulação do Kalman para aqui.
* A reprova vem só de fl1: +0,34 (erro-padrão 0,06, limite 0,30). O valor é compatível com o +0,25 do primeiro par; o custo real nesse piso está perto do limite.
* O que se repetiu nos quatro sorteios: J dos viáveis de 4,2-4,4 para 3,3; caminho de 2,8-2,9 para 2,1-2,2 cm. O ganho vem quase todo de mid_slip e fl25 (J de 5,0-5,3 para 3,7 e de 7,4-8,0 para 4,4). Em nominal, moving_obj e person, empate.
* Em fl4 (20,4 / 20,5 para 12,1 / 11,9) e hi_slip (36,3 / 36,4 para 30,9 / 30,7) também melhora, mas o erro continua grande.
* **Calibração velha é pior que nenhuma quando o piso muda.** Medida em 2e-3 e usada em 5e-4: J de 2,8 para 4,6; em blind, de 4,2 para 10,3. Medida em 5e-4 e usada em 2,5e-3: de 7,9 para 9,7.
* Leitura: a calibração serve para piso escorregadio conhecido e estável, medida no próprio piso; no piso 1e-3, onde o valor inicial do kf4 já serve, ela só acrescenta erro de medida. Isto descreve quando ela ajuda; não é um filtro melhor em tudo.
* Só simulação. A manobra (18 s, trechos de 1,5 m) não está no código do robô.

## 2026-12-25 — calibração do piso no código do robô e bloco opcional F

**O que entrou** (`hwlab/runtime`): `run.py --measure-floor NOME` faz a manobra `long` do `floor_cal.py` (6 s por trecho, 0,25 m/s, erro de posição esquecido 1 s depois do início de cada trecho, ruído do escorregamento 0,003, sy = média dos dois strafes) dentro do laço de sempre, com o mesmo `y` e as mesmas paradas; grava `floor_slip.json`. `run.py --slip ARQUIVO` parte dessa medida, com desvio de no máximo 0,04. As duas opções só valem com `--controller kf` e vêm desligadas. `floor_calib.py`, mais antigo, é outra coisa: escolhe o piso do simulador que escorrega como o robô; não foi mexido.

**Testes, sem robô e sem Genesis** (`floor_slip_check.py`; planta de brinquedo com escorregamento conhecido):
* Mesma sequência de observações no `floor_cal.py` e no código do robô: diferença máxima de 9e-8 na estimativa, com o filtro compilado (torch 2.11, docker da bb8) e em Python (notebook, cujo torch 2.16 não tem mais `torch.jit.trace`).
* Rodada partindo de uma medida: ação idêntica à do código do simulador.
* `replay_check` na gravação do s23, antes e depois da mudança: mesmas diferenças em tudo (Kalman 7e-7, aluno 3e-6). As listas dos blocos imu, gauge, A, B, G, C e D não mudaram.
* `run.py` inteiro com P4 e odometria falsas: medida, rodada com e sem `--slip`, operador diz não (nenhum ENABLE), pose perdida de vez (com GICP e OptiTrack como verdade, para 8 s depois) e pose perdida por 2 s (medida recusada).
* **Não testado:** Orange Pi, P4 e GICP reais, tempo do laço lá, e o robô andando.

**Recusa por pose perdida:** o ruído `gicp_v2` tem perdas de 0,7 a 2,5 s, e as avaliações na simulação usaram as medidas feitas durante elas. No robô, mais de 0,5 s sem pose recusa a medida: é mais rígido que na simulação. A reancoragem do próprio filtro não serve de sinal de salto, porque com o kf4 ela acontece o tempo todo (gate de 0,28); o código olha o salto da pose crua.

**Previsão para o bloco F** (`run_labf.sh`, código `rl_v14`, sorteios 81/82, 160 robôs por percurso e condição, sem erros nem quedas; cópia em `res_2512/labf`). Caminho [cm]:

| piso | percurso | ik | kf4 | medido no piso | medido em 5e-4 | medido em 2e-3 |
|---|---|---|---|---|---|---|
| 5e-4 | quadrado 1 m | 7,3 / 7,3 | 3,8 / 3,9 | 3,8 / 3,7 | 3,8 / 3,9 | 6,2 / 5,9 |
| 5e-4 | strafe 1,5 m e volta | 6,9 / 7,1 | 3,7 / 3,6 | 3,4 / 3,3 | 3,3 / 3,5 | 6,3 / 7,1 |
| 2e-3 | quadrado 1 m | 12,4 / 12,2 | 4,8 / 4,9 | 4,6 / 4,5 | 5,6 / 5,7 | 4,6 / 4,4 |
| 2e-3 | strafe 1,5 m e volta | 14,1 / 14,4 | 5,5 / 5,7 | 4,5 / 4,7 | 6,7 / 7,3 | 4,5 / 4,6 |
| 2,5e-3 | quadrado 1 m | 15,0 / 14,9 | 6,6 / 6,7 | 5,2 / 5,3 | 7,8 / 8,0 | 5,4 / 5,3 |
| 2,5e-3 | strafe 1,5 m e volta | 17,5 / 17,8 | 8,2 / 8,6 | 5,9 / 5,8 | 10,2 / 10,9 | 6,0 / 6,0 |

O strafe separa mais as condições que o quadrado (em 2e-3, 1,0 cm contra 0,2-0,4 cm entre kf4 e a medida do próprio piso), e por isso é o percurso do bloco. Em piso bom não se espera ganho; a medida errada custa 2,6 a 3,5 cm no strafe. O protocolo (seção 2.1) traz condições, área, tempo e autorização. A calibração continua reprovada no critério da `kfcal2` por 0,04 em 1e-3.

## 2026-12-28 — por que o professor perdia do Kalman, professor novo e aluno sobre ele

Relatório completo, com critérios fixados antes, tabelas e erros: **`docs/relatorio_teacher.md`**. Filas em `sim/genesis/rl/bb8_queues` (`run_whyteacher.sh`, `run_t13.sh`, `run_t13eval.sh`, `run_stnew.sh`, `run_s31eval.sh`), código `rl_v16`.

* **Causa:** o teacher10 ganha do kf4 no mundo em que treinou (J 2,7 × 3,2) e perde com a cadeia e o atraso do robô (7,5 × 3,3). Ganho de guinada 21–31 1/s, acima do limite para 3–4 passos (22–17), e 94% dos comandos de roda além do corte da ação, onde o PPO não tem gradiente.
* **Professor novo, `v5`** (ator novo, punição à saturação, exploração limitada, atraso e comandos em voo na entrada; 300 iterações): J 1,8 × 3,5 do kf4 e 1,75 do kf4 com a pose verdadeira, 5 níveis, sorteios 82/83. Segunda semente: J 1,6; no caminho só empata com o kf4.
* **Aluno `s31`** (receita do s28 sobre o `v5`), 10 condições, sorteios 61/62: J 6,4 × 6,6 do s28 e 5,6 do kf4; caminho 4,6 × 4,3 × 4,5 cm. Reprovado no critério. Não vai ao robô.
* **RES-F (s28) nos blocos G e C** (`run_resf_g.sh`): empata com o kf4 no GICP simulado; com a pose derivando 5 cm/s, 5,1–5,7 cm × 6,3–7,3 do kf4. Entrou no bloco G do protocolo.

### 2026-12-28 (tarde): verificação do software do dia de laboratório

Pacote montado com o comando do protocolo, em pasta limpa e sem Genesis (docker da bb8). `hwlab/runtime/rehearsal.py` (novo) executa em tempo real os comandos do `lab_block` com P4 e odometria falsas e passa as gravações pelos analisadores.

* **Erro 1, impedia tudo:** desde 02:17 de hoje (`b9311b0`) o runtime não importava no robô: `train_teacher.py` passou a ler `HolodexEnv.num_obs`, que o substituto do simulador (`simstub.py`) não tinha. Corrigido.
* **Erro 2:** `real_replay.py --real` quebrava com qualquer rodada abortada na pasta. Agora ela é listada e só as voltas completas entram na conta. Nas gravações de 18/12 a saída não mudou.
* **Protocolo:** o bloco G precisa de 16 GB livres, não 10 (20 rodadas de ~0,5 GB, e a gravação recusa abaixo de 5 GB).
* Conferido: todos os blocos (imu, régua, A, B, G, C, D, slip, F) terminam; a perda da pose aborta sozinha (3 s com OptiTrack, 8 s com GICP); par aluno/Kalman errado é recusado; escala da IMU e eficiência do piso embutidas são recuperadas; viés do C deriva 5 cm/s e não entra na verdade; `go_home` chega à marca e recusa longe demais; md5 dos modelos iguais aos da bb8.
* **Não conferido (Orange Pi desligada):** serial, IMU, OptiTrack, câmera, GICP, gravação do bag e tempos no processador dela.
* **Equivalência simulador × runtime** (`record_sim.py` + `replay_check.py --onnx`, 4 robôs × 600 passos, na bb8): maior diferença na ação, s23 3,0e-6, s25 7,8e-7, s28 2,7e-7; Kalman até 7e-7. O s25 e o s28 não tinham essa prova.
* Ensaio repetido com as correções: `REHEARSALOK`.

### 2026-12-30: limiar da previsão A1

O limiar da oscilação passou de 1° para 0,5° (A1 e o que conta contra A2), antes de qualquer rodada do protocolo. Motivo: o simulador prevê 0,2° com 3 passos de atraso de motor e 0,9-1,2° com 4; 1° ficava quase no teto. 0,5° já era o limite de quem não deve oscilar. A1 continua arriscada: se o atraso real estiver perto de 3 passos, ela falha.

### 2026-12-30: revisão do artigo, correções no bloco A

* **Correção:** o motivo dado hoje para o limiar de 0,5° estava errado. Os 0,9-1,2° com 4 passos são de 1 volta; em 3 voltas, que é o teste, o simulador dá 1,7-1,8° (`A_delay_cal_{51,52,53}`, `laps 3`). O limiar de 0,5° fica, porque separa 3 de 4 passos. Tabela 3.1 do protocolo refeita com 3 voltas.
* **A3 contraria a simulação** de 3 voltas (kf4 0,7 a 1,5 cm acima do s25): revisar antes da primeira rodada.
* **kf0** (`kf.pt`, sem atrasos) entra no bloco A em pacotes: 5 rodadas a mais. `lab_block A --list` confere; falta repetir o ensaio (`rehearsal`) na bb8.
* **Causa da oscilação: atraso total contra ganho de rumo.** Limite K < pi/(2 tau). Ganho perto de 1,2 Hz, medido com erro de guinada senoidal: kf4 3,5; kf 7; s23 9 a 13 1/s (cresce com a amplitude). Atraso total no robô, sem OptiTrack: 162-165 ms nas três voltas que oscilaram, limite de ~9,6 1/s.
  Com os limites das rodas (função descritiva), o maior ganho de malha do s23 em pacotes é 0,99 com 80 ms de atraso de motor e 1,06 com 99 ms; com IMU na hora passa de 1 só a partir de ~160 ms (7 passos), **ainda não simulado**. kf 0,79 e kf4 0,35 com 99 ms. A amplitude prevista sai ~1,5 vez a simulada.
* **Par s25 x kf2** (mesmos sorteios, nove percursos, `whys23`): -0,44 / -0,49 / -0,35 cm nos três melhores pisos, +0,10 / +0,30 / 0,00 nos outros, -3,6 em `moving_obj` e `blind`. No quadrado: -0,6 a -1,0 cm; no nominal, a mediana só cai de 3,6 para 3,4 e a fração acima de 6 cm cai de 19% para 7%.
* **Fila a rodar quando a bb8 ficar livre:** (1) avaliação única de kf, kf2, kfw, kf4, s23, s25, s28 e s26 nos mesmos sorteios; (2) s23 com IMU na hora e 7-8 passos, e com a correção pela metade; (3) Kalman reajustado pelo erro de caminho, com manchas e empurrões.

* **A4 (kf0), 2026-12-30:** limite relativo, menos da metade da oscilação do s23 em pelo menos 4 de 5 voltas da ordem, no lugar de 0,5°: ele já fez 0,3-0,4° no robô e tem só ~2 dB de margem. Decidido antes de qualquer rodada.

* **A3 trocada, 2026-12-30:** de "kf4, s23 e s25 a menos de 1 cm" para "kf4 0,7 a 1,5 cm acima do s25", que é o que a simulação de 3 voltas dá (kf4 4,0-4,3; s23 3,2-3,7; s25 2,8-3,3 cm). Decidido antes de qualquer rodada.

### 2026-12-30 (tarde): última fila de simulação do artigo, critérios escritos antes de rodar

Código `rl_v17` (= `rl_v16` + `classical.py --metric path`), fila `bb8_queues/run_1230.sh`, saída em `runs/n1230`. Giroscópio calibrado (0,997-1,003) nas avaliações.

1. **Ensaio** (`rehearsal_1230`): todos os comandos distintos do `lab_block.py`, agora com o kf0. Esperado: REHEARSALOK.
2. **Kalman ajustado pelo erro de caminho** (`kfpn` com os pisos do kf4, `kfpw` com os do kf2; duas buscas cada). O Kalman era ajustado pelo erro final J, em robôs sem manchas nem empurrões, enquanto as políticas treinaram com manchas (0,15/s), empurrões (0,1/s) e 20% de robôs ideais, e a métrica principal do artigo é o caminho. Aqui ele recebe os mesmos distúrbios. Das duas buscas, vale a que o próprio ajustador pontua melhor, sem olhar a avaliação.
   * Se o `kfpn` baixar o caminho do kf4 com significância (IC 95%) em pelo menos 3 das 5 condições com odometria boa, a comparação do artigo era injusta com o Kalman e ele passa a ser a referência a citar.
   * Se o `kfpw` igualar ou superar o s25 nessas condições, o ganho do residual sobre o kf2 era ajuste, e não aprendizado, e o texto da Q1 tem que dizer isso.
   * Caso contrário, os ajustes por J ficam e o teste entra como verificação.
3. **Avaliação única** (`table_91` a `table_96`, 768 robôs por célula): todos os controladores nos mesmos sorteios; substitui a Tabela II inteira, sem misturar com rodadas antigas.
4. **Atraso** (`delay_91` a `delay_93`, atrasos de motor de 19 a 179 ms, 3 voltas): a conta do ganho de malha prevê que o s23 com IMU na hora passa a oscilar por volta de 160 ms. Confirma se a mediana ficar abaixo de 0,5° até 139 ms e acima de 0,5° em 159 ou 179 ms. Com a correção pela metade (s23h), a oscilação em pacotes a 99 ms deve cair para menos da metade.

* **Ensaio, resultado:** REHEARSALOK, 31 comandos distintos, com o kf0 em pacotes (controlador: mediana 1,6 ms, p99 3,1 ms, nenhum período perdido). Feito na bb8; falta repetir na Orange Pi.
* A fila roda em série (`run_1230_chain.sh`): um ajuste ocupa 13 dos 16 GB da GPU. As quatro primeiras tentativas em paralelo pararam por falta de memória, sem resultado.

* **Ajuste pelo caminho, notas do próprio ajustador** (caminho médio nos 9 percursos, cm; robôs que não escolheram os ganhos): kfpn 3,9 e 3,9; kfpw 8,8 (escolhido) e 9,0. O kf4 marcou 4,2, no início da busca e sobre outros robôs. As duas buscas concordam. A comparação que vale é a da avaliação única.
* `delay_91` não coube na GPU (7.920 robôs); dividido em dois grupos de atrasos, com os mesmos 80 robôs por condição.

* **Avaliação única, parcial (3 de 6 sorteios, 384 robôs por célula, caminho no quadrado em cm):**

| condição | kf4 | kfpn | s28 | kf2 | kfpw | s25 | kf | s23 | s23b | s23c |
|---|---|---|---|---|---|---|---|---|---|---|
| clean | 3,9 | 4,3 | 4,4 | 4,4 | 4,2 | 3,8 | 4,7 | 3,7 | 4,8 | 4,3 |
| nominal | 3,8 | 4,2 | 4,1 | 4,7 | 4,2 | 3,8 | 4,8 | 3,8 | 5,0 | 4,5 |
| mid_slip | 5,0 | 4,9 | 5,1 | 4,9 | 4,5 | 4,3 | 5,4 | 5,0 | 5,3 | 4,9 |
| patch | 4,7 | 5,1 | 4,8 | 5,1 | 4,9 | 4,3 | 5,3 | 4,5 | 5,5 | 5,0 |
| push | 3,9 | 4,3 | 4,1 | 4,7 | 4,2 | 3,8 | 4,8 | 3,8 | 5,0 | 4,6 |
| blind | 4,5 | 5,2 | 4,9 | 9,8 | 6,9 | 5,7 | 13,1 | 6,5 | 7,3 | 6,9 |
| person | 4,2 | 4,7 | 4,3 | 14,8 | 6,7 | 12,4 | 19,9 | 14,3 | 15,0 | 15,1 |
| moving_obj | 6,2 | 6,4 | 5,8 | 18,2 | 9,8 | 14,0 | 35,4 | 14,7 | 15,4 | 16,4 |

  Leitura provisória: (a) o kfpn não melhora o kf4 no quadrado e piora muito o J (8,7 contra 3,3 no nominal), porque o ajuste pelo caminho abandona a orientação; o kf4 fica. (b) o kfpw melhora o kf2; s25 − kfpw nas cinco condições boas: −0,41±0,27, −0,42±0,24, −0,21±0,19, −0,61±0,30, −0,42±0,24, contra −0,67, −0,91, −0,61, −0,78 e −0,89 sobre o kf2: cerca de metade do ganho do residual era ajuste. Com odometria arrastada o kfpw ganha do s25 por 4 a 6 cm, mas ele viu esse defeito no ajuste e o s25 não. (c) o ganho do s23 sobre o kf (~1 cm) não se repete nas outras duas sementes. Conclusões só com os seis sorteios.

### 2026-12-31: resultado final da última fila (`runs/n1230`)

Avaliação única, seis sorteios (91-96), 768 robôs por célula. Diferenças de caminho no quadrado (cm, IC 95%):

| condição | s28 − kf4 | s25 − kf2 | kfpw − kf2 | s25 − kfpw | s23 − kf | s23b − kf | s23c − kf | kfpn − kf4 | s25 − kf4 |
|---|---|---|---|---|---|---|---|---|---|
| clean | +0,50±0,08 | −0,73±0,25 | −0,36±0,26 | −0,37±0,18 | −0,95±0,26 | +0,23±0,27 | −0,26±0,27 | +0,40±0,09 | −0,19±0,14 |
| nominal | +0,29±0,06 | −0,99±0,25 | −0,54±0,25 | −0,44±0,16 | −0,97±0,25 | +0,19±0,27 | −0,24±0,27 | +0,41±0,07 | −0,11±0,13 |
| mid_slip | +0,17±0,10 | −0,71±0,18 | −0,44±0,17 | −0,28±0,13 | −0,51±0,24 | −0,07±0,25 | −0,44±0,25 | +0,09±0,10 | −0,65±0,12 |
| patch | +0,20±0,20 | −0,85±0,25 | −0,27±0,27 | −0,58±0,21 | −0,71±0,26 | +0,42±0,27 | −0,10±0,27 | +0,44±0,22 | −0,34±0,19 |
| push | +0,23±0,06 | −0,86±0,24 | −0,55±0,24 | −0,31±0,16 | −0,99±0,24 | +0,23±0,27 | −0,22±0,27 | +0,41±0,08 | −0,08±0,13 |
| blind | +0,43±0,04 | −4,07±0,05 | −2,97±0,05 | −1,10±0,04 | −6,68±0,06 | −5,89±0,07 | −6,22±0,06 | +0,76±0,04 | +1,27±0,04 |
| person | +0,12±0,07 | −2,24±1,02 | −8,18±0,79 | +5,94±0,71 | −5,29±0,89 | −4,88±0,90 | −4,37±0,91 | +0,53±0,08 | +8,39±0,68 |
| moving_obj | −0,36±0,17 | −4,05±0,67 | −8,32±0,52 | +4,27±0,55 | −20,01±0,61 | −19,24±0,73 | −18,45±0,67 | +0,22±0,19 | +7,88±0,51 |

**Contra os critérios escritos antes:**
* `kfpn` não melhora o kf4 em nenhuma das cinco condições boas (pior em quatro) e o J nominal vai de 3,3 para 8,6: o kf4 fica.
* `kfpw` não iguala o s25 nas condições boas, mas recupera 32 a 64% do ganho dele sobre o kf2. O residual ainda ajuda, com cerca de metade do efeito que o artigo dava. Com odometria arrastada o kfpw é bem melhor, mas o s25 não treinou com esse defeito.
* O ganho do s23 sobre o kf não se repete nas sementes 2 e 3. O s25 e o s28 têm uma semente só.
* Sem odometria, distância final ao alvo (cm): s25 20,7; s23 20,4; s24 22,4; s23b 6,3; s23c 10,6; s28 5,6; kf4 2,7; kf2 2,5; kf 2,0; kfpw 1,7. A faixa de pisos não explica o erro das políticas, porque os Kalman com a mesma faixa não o têm. Causa desconhecida.
* **Atraso (sorteios 92 e 93; o 91 ainda roda):** s23 com IMU na hora: 0,2° a 139 ms, 0,3° a 159, 1,6° a 179: previsão confirmada, com o limite um pouco acima dos 160 ms calculados. s23h em pacotes a 99 ms: 0,1-0,2° contra 1,8° do s23: confirmada; volta a oscilar a 119 ms (1,4°). kf em pacotes: 0,3° a 139 ms, 0,5° a 159, 0,7° a 179, também como a conta previa.
* O `run_1230_chain2.sh` ficou preso de 00:52 a 02:10: `tmux has-session -t n1230` aceitava o prefixo e achava a própria sessão `n1230b`. Corrigido com `-t =n1230`.
* **Atraso, completo (91-93, piso rr0.0005):** os três sorteios concordam em até 0,1°. s23 em pacotes: 0,18° a 79 ms, 1,78° a 99, 2,3° a 119; na hora: 0,20° a 139 ms, 0,32° a 159, 1,6° a 179. s23h em pacotes: 0,15° a 99 ms, 1,4° a 119. kf em pacotes: 0,43-0,53° a 159 ms, 0,7° a 179. s25 e s28 até 0,2° em todos os atrasos.

### 2026-12-31: por que as políticas terminam longe do alvo sem odometria (`blind_diag.py`, `run_blind.sh`)

Hipótese inicial: os erros do Kalman se cancelam no quadrado fechado e a correção da rede, não. Mede erro real, erro que o filtro de cada controlador estima e a correção da rede em 10 percursos (fechados, abertos, parado), sem odometria desde o início em dois pisos e com odometria até 4 s; intervenções: só a rotação da correção, só a translação, nenhuma. Teste curto (8 robôs): o filtro dentro do s25 sabe do desvio (estima −10 cm de −12) e só a translação da rede o causa; ela também corta o erro de caminho pela metade. Rodadas completas: sementes 101 e 102.

**Resultado (sementes 101 e 102, 48 robôs por caso; distância final ao alvo / erro de caminho, cm, piso nominal, sem odometria):**

| percurso | kf4 | kf2 | kf | s25 | s25 só translação | s25 só rotação | s25 sem correção | s23 | s23b | s23c | s28 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| quadrado | 1,6 / 4,5 | 1,7 / 10,1 | 1,8 / 13,7 | 15,7 / 4,8 | 12,6 / 5,0 | 1,6 / 10,2 | 1,7 / 10,2 | 15,5 / 5,7 | 3,5 / 7,4 | 7,7 / 6,7 | 2,3 / 4,8 |
| 4 m à esquerda | 14,2 / 6,8 | 67,7 / 32,9 | 90,7 / 44,3 | 41,6 / 14,4 | 45,5 / 15,6 | 68,4 / 33,2 | 68,6 / 33,4 | 33,3 / 15,1 | 16,9 / 7,2 | 32,0 / 15,1 | 13,8 / 6,6 |
| 4 m à direita | 14,9 / 7,1 | 69,1 / 33,7 | 90,7 / 44,4 | 48,4 / 17,2 | 48,6 / 17,3 | 70,3 / 34,2 | 68,8 / 33,5 | 15,8 / 8,8 | 34,1 / 10,2 | 26,5 / 13,1 | 16,6 / 8,0 |

* **A hipótese inicial se confirma:** os 2 cm dos Kalman são cancelamento. O kf2 supõe escorregamento lateral demais para este piso, passa 16 cm do ponto no primeiro lado lateral e desfaz isso no lado oposto. Em percurso aberto ele termina a 68-69 cm e o s25 a 42-48.
* **A leitura do teste curto ("o filtro sabe") não vale em geral:** no quadrado a estimativa do filtro coincide com o desvio real (−14 e −15 cm), mas no percurso reto ela erra até o sinal (−19 estimado, +41 real).
* A parte de translação da correção causa os dois efeitos, o ganho no caminho e o quadrado que não fecha: o s25 deixa o primeiro lado a 2 cm, mas não repete a correção simétrica no lado oposto.
* O mesmo padrão aparece com odometria nos primeiros 4 s (quadrado: s25 12,8 / 4,7; kf2 1,9 / 10,9). No piso com 4x o atrito de rolamento, o kf4 é o pior no percurso reto entre os Kalman (37 cm; kf2 18-19; s25 12-15).
* Com 3 sementes, o s23 termina o quadrado entre 3,5 e 15,5 cm: o tamanho do efeito depende do treino.
* Consequência: o erro final (e o J) em percurso fechado favorece os filtros quando falta odometria; o erro de caminho não tem esse problema.

### 2026-12-31 (tarde): variantes na mesma avaliação (`runs/n1230`, seis sorteios, 768 robôs)

Sem simulação nova; só consolidação para o artigo. Caminho nominal / acima de 6 cm / J nominal / caminho em `moving_obj`:
kf4 3,8 / 0,5% / 3,3 / 6,2; m2 4,1 / 0% / 3,4 / 4,8; kfpn 4,3 / 2% / 8,6 / 6,4; s28 4,1 / 0% / 4,6 / 5,8; kf2 4,7 / 20% / 4,7 / 18,1; kfpw 4,2 / 14% / 3,8 / 9,8; s25 3,7 / 8% / 4,9 / 14,1; s24 4,2 / 14% / 3,5 / 15,0; kf 4,7 / 23% / 5,3 / 35,0; s23 3,8 / 7% / 4,1 / 15,0.

* O s24 (irmão do s25, só com menos penalidade) apenas empata com o kfpw no piso nominal: a vantagem do s25 sobre o Kalman reajustado não é garantida pela receita.
* O m2 iguala o s28 no nominal (−0,04±0,05 cm) e ganha dele em `moving_obj` (−1,09±0,12 cm).
* Sem odometria, o s25 termina o quadrado a 15,7 cm e o quadrado espelhado a 4,2 cm: o erro final depende do sentido.

* **Por que o kfpn piora o J (8,6) e o kfpw não (3,8 contra 4,7 do kf2):** o erro de caminho quase não enxerga o rumo no giro no lugar. As duas buscas do kfpn baixaram `kp_h` de 4,1 para 1,4-1,5 e subiram `sw` de 1,17 para 1,42-1,56; o giro termina a 6,8° do alvo (kf4: 1,0°), e o quadrado, a 0,6° (kf4: 0,5°). No kfpw o giro termina a 1,4° (kf2: 1,8°). Não é busca instável: as duas deram a mesma nota.

### 2027-01-01: teste sem posição e lona com sabão, simulados antes do laboratório (`run_lab3.sh`)

Código `rl_v18` (= `rl_v10` + `--blind` e níveis `muX` no `real_replay.py`). Só avaliação: quadrado de 1 m, 1 volta, IMU na hora e com escala corrigida, atraso de motor de 3 e 4
passos, sorteios 51-53, 80 robôs por caso. Cada valor é a faixa das 6 medianas.

**Sem posição nenhuma** (só rodas e IMU; no robô, `run.py --odom none --truth optitrack`):

| | ik | kf4 | s28 | kf2 | s25 | kf0 | s23 |
|---|---|---|---|---|---|---|---|
| caminho [cm] | 7,1-7,7 | 4,6-4,9 | 4,4-4,6 | 10,0-10,4 | 4,4-4,5 | 13,5-13,9 | 4,9-5,5 |
| erro final [cm] | 3,2-3,9 | 1,5-1,8 | 4,0-5,0 | 1,7-2,2 | 20,1-20,7 | 1,4-1,9 | 20,5-21,5 |

* kf2 e kf0 ficam piores que a malha aberta no caminho, mas voltam ao ponto. s23 e s25 corrigem o caminho do seu Kalman de base e terminam ~20 cm longe.
* kf4 e s28 empatam no caminho; o kf4 termina mais perto. É o controlador mais equilibrado dos seis.
* Ressalva já registrada em 2026-12-31: o erro final sem odometria depende do sentido do percurso (no quadrado espelhado o s25 terminou a 4,2 cm). Vale para este percurso.

**Lona com sabão**: tabela por atrito em `docs/protocolo_lab.md`. Kalman e alunos quase empatam em toda a faixa. Entre atrito 0,18 e 0,12 a eficiência de lado cai de 0,86 para ~0,72, e a 0,06 para ~0,3,
com ~45 cm de erro em todos. Daí o limite do bloco E: régua entre 0,70 e 0,87. A condição antiga `soap` se repete a menos de ~1 cm (kf4 8,2-10,0, antes 7,6-8,9). O kf2 também empata (3,4-3,8 a 0,35; 8,0-9,7 a 0,18; 16,4-18,4 a 0,12). Fila terminada.

**Bloco H (sem posição) no laboratório, 2027-01-01:** entrou em `lab_block` (kf4, s28, kf0, s23; 20 rodadas), no protocolo e no checklist do dia 2. Ensaio na bb8 em pasta limpa (`rehearsal_0101`): REHEARSALOK, 35 comandos, controlador do H com p99 até 5,5 ms.
No robô falso do ensaio (eficiência de lado 0,80) o kf0 erra só 3-4 cm, porque isso é perto dos 0,75 que ele supõe; no piso simulado (0,92) erra 13,7, e no robô (0,97 em 18/12) deve errar mais. Falta repetir o ensaio na Orange Pi.
