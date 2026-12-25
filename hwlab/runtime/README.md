# hwlab/runtime: controle a 50 Hz na Orange Pi

Laço de controle do robô real. Roda o **controlador Kalman** (`classical.py`, `runs/classical/kf.pt`) ou um
**aluno residual** (`finetune_student.py`, ex. `runs/s17/last.pt`) e comanda a ESP32-P4 (firmware `holodex_p4`,
`/dev/holodex-p4`).

A regra central: **o robô monta exatamente a mesma entrada do simulador.** Não há porte do código de treino. O
runtime importa o próprio `sim/genesis/rl` (`train_student.Odom/Hist/Student`, `classical.Strong`) e troca só o
`holodex_env` (que puxa o Genesis) por um stub com as constantes (`simstub.py`). O `replay_check.py` confere a
equivalência com uma gravação do simulador.

## Arquivos

| arquivo | o quê |
|---|---|
| `core.py` | passo de controle puro (sem E/S): referências, obs (21), mensagem de odometria (7), `RealOdom` (memória + features do Kalman), controladores, rampa |
| `sources.py` | ESP32-P4 (`P4`, guarda de dry-run), IMU (eixos), fontes de odometria (`MocapOdom`, `NoOdom`, `GicpOdom` = stub) |
| `run.py` | o laço de 50 Hz, segurança, logs |
| `record_sim.py` | grava no simulador (bb8, docker, `--backend cpu`) o que entra e sai dos controladores |
| `replay_check.py` | reproduz a gravação na Orange Pi e mede diferenças e tempo por passo |
| `floor_slip.py`, `floor_slip_check.py` | calibração do piso (`--measure-floor`, `--slip`) e seus testes |
| `simstub.py` | constantes do robô e o stub do `holodex_env` |

## Um passo de controle (20 ms), na ordem do simulador

1. Referências avançam com o comando do passo anterior: `pos_ref += R(heading_ref)·cmd·dt`, `heading_ref += wz·dt`.
2. `obs` (21) = `[cmd anterior, giro, acel, gravidade, velocidade das rodas, última ação, wrap(yaw_BNO − heading_ref)]`.
   O aluno descarta giro x/y, acel e gravidade (`drop` = canais de vibração): na prática usa comando, giro z, rodas,
   ação e yaw.
3. Mensagem de odometria (7) = `[twist no corpo (3), erro de heading, erro de posição no corpo (2), válido]`,
   mantida até a próxima leitura. Uma leitura tirada d passos atrás é comparada com as referências **daquele** passo
   (o anel atrasado do `Odom` do simulador), e o Kalman recebe `delay = d`.
4. Controlador → ação residual em [−1, 1] (× 10 rad/s por roda sobre a IK).
5. `goal = clamp(IK·cmd + 10·a, ±25 rad/s)`; alvo da roda com rampa de 50 rad/s² (o firmware simulado) → `W` para a P4.

Rodas no runtime: FL, FR, RL, RR, + = rola para a frente (como no sim). Mapa para os motores da P4
(`sources.MOTOR_MAP`): M0 = +FL, M1 = +RL, M2 = +FR, M3 = +RR. Desde o holodex-p4 2.2.0 o protocolo inteiro (`W`, `V`,
`cmd_hz`/`act_hz`/`pos`) fala "+ = rola para a frente"; o sinal elétrico de cada motor fica no firmware (`SIGN <máscara>`,
NVS). Placa P4 medida em 2026-12-16, um motor por vez: `SIGN 0`, `FLIP 5` (conectores da frente com STEP/ENA trocados).

## Fontes de odometria (`--odom`)

* `optitrack`: o corpo rígido do Motive. Degradado por padrão para parecer a câmera: 20 Hz, +80 ms de atraso, ruído
  branco do `gicp_v2` (sem deriva, perdas ou saltos). `--mocap-noise none --mocap-delay-ms 0 --mocap-hz 50` = ideal.
  `--rb-yaw-deg` = desvio do corpo rígido (−176.6 no corpo de 2026-12-15).
* `none`: sem odometria externa (válido = 0 sempre), o nível `blind` do simulador.
* `gicp` (2026-12-18, ainda não rodado no robô): o small_gicp sobre a Astra (`pointcloud_odometry`, `params_fino.yaml`).
  Subir antes: `bash hwlab/runtime/gicp_up.sh` (tmux `gicp`: câmera, TFs medidos, nó do GICP; **sem** `p4_bridge`).
  O runtime é dono da serial da P4, então faz o papel da ponte: publica `/imu/data` (cada amostra do giroscópio,
  `imu_link`) e `/odom/wheel` (rodas integradas a 50 Hz, raio efetivo 0,0625 m) e lê `/icp/odom`. A leitura usa o
  instante do quadro de profundidade (relógio da Orange Pi) para o atraso; válido = 0 quando a covariância da pose é a
  de perda (quadro rejeitado ou TRACKING_LOST). Precisa do rclpy: `source /opt/ros/humble/setup.bash` antes do
  `python -m hwlab.runtime.run`. `--truth optitrack` mantém o OptiTrack só como verdade (log e limite de 1,5 m).
  Com o GICP a perda pode durar alguns segundos: com `--odom gicp --truth optitrack` o limite de odometria calada ou
  inválida passa a 8 s por padrão (3 s nos outros casos; `--odom-lost-s` muda).

## Segurança

* `--dry-run`: a classe `P4` recusa `ENABLE`, `W`, `V`, `ACC` antes de chegarem à porta. As rodas do modelo seguem o
  alvo com rampa (sem firmware). Use sempre primeiro. `--no-imu` (só com `--dry-run`): IMU parada e nivelada, para
  testar sem a BNO086 ligada.
* A rede do aluno roda em onnxruntime (exportada do checkpoint na primeira carga, `<ckpt>.<md5>.onnx`, e recusada se
  diferir do torch em mais de 1e-4); `--torch-net` volta para torch. O laço fica preso ao núcleo A76 7 (`--cpu`).
* Sem `--dry-run`: pergunta antes do `ENABLE` (o operador no botão), `ACC 30000` por padrão (29,5 rad/s², o maior já testado no chão); `--fw-acc 51000` = os 50 rad/s² do simulador (holodex-p4 ≥ 2.3.0 aceita, nunca testado), `W` a
  cada 20 ms (o watchdog da P4 para tudo em 500 ms sem comando).
* Aborta (STOP + DISABLE): Ctrl-C, IMU sem dados por 0.2 s, P4 sem resposta por 0.3 s, odometria calada ou inválida
  por 3 s, inclinação > 0.3 rad, robô a mais de 1.5 m do início (OptiTrack, sem degradação).
* Limites do plano: 0.25 m/s, 0.8 rad/s. `--wheel-max 6.4` (rad/s, = 0,4 m/s): nenhuma roda passa disso, já com as
  correções; as quatro são reduzidas juntas. A 0,6 m/s o robô vibra nas juntas da cerâmica do laboratório (2026-12-18).

Gravação completa: `--record` (com `--odom gicp`) salva em `<rodada>/bag` todos os quadros de profundidade (30 Hz), a IMU, as rodas
e a saída do GICP, para refazer a odometria depois com outros parâmetros. ~1,1 GB por minuto; recusa com menos de 5 GB livres.

## Logs (`~/holodex_runs/<data>_<controlador>[_tag][_dry]/`)

* `meta.json`: argumentos, plano, md5 dos modelos, `CFG` e `STATUS` da P4, origem do OptiTrack, versão do torch;
* `steps.jsonl`: uma linha por passo: `t`, `cmd`, `obs` (21), `msg` (7), `delay`, `action`, `raw_action`,
  `kf_action` (a ação do Kalman que o aluno corrige), `wheel_target`, `w_fw` (o `W` enviado), `act_hz` da P4,
  tempo de controle `ctl_ms`, atraso do laço `late_ms`, pose verdadeira (`truth`);
* `imu.csv`: toda amostra da BNO086 (giro G ~100 Hz, aceleração A ~64 Hz, quaternion Q ~50 Hz), com o relógio da P4 (desde 2026-12-18 15:20);
* `link.csv`: toda mensagem trocada com a P4; `natnet.bin`: os pacotes brutos do OptiTrack.

## Uso

```bash
cd ~/holodex && . .venv/bin/activate
# bancada, sem movimento nenhum
python -m hwlab.runtime.run --controller student --ckpt ~/holodex_models/runs/s17/last.pt --odom none --dry-run --plan "5:0,0.25,0"
# no chão, com o operador no botão
python -m hwlab.runtime.run --controller kf --odom optitrack --rb-id 1 --rb-yaw-deg -176.6 --plan "4:0,0.25,0;2:0,0,0"
```

Modelos em `~/holodex_models/runs/...` (fora do git): `classical/kf.pt`, `s17/last.pt`, ...

Controladores: `ik` (malha aberta, sem correção: a linha `ik` do simulador), `kf`, `student`.

Calibração OptiTrack ↔ robô real (trecho reto + giro no lugar + trena): `calib_mocap.py --help`. Depois, trocar
`--rb-yaw-deg <medido>` por `--calib ~/holodex_runs/calib_mocap.json`.

Escala da IMU (giroscópio e rumo), medida no dia e igual para todos os controladores: `lab_block imu`, depois `imu_scale.py --out ARQ`, e `--imu-scale ARQ`
em toda rodada. O que valeu fica no `meta.json`.

Calibração do piso (opcional, `floor_slip.py`; só com `--controller kf`). **O robô anda** 1,5 m para a esquerda, volta e 1,5 m para a frente, com o mesmo
`y` e as mesmas paradas de qualquer rodada, e o Kalman mede quanto o piso escorrega. Sem `--slip` nada muda.

```bash
python -m hwlab.runtime.run --controller kf --kf ~/holodex_models/runs/classical/kf4.pt --odom optitrack --calib ... --imu-scale ... --bounds 1.9 \
    --measure-floor lab --measure-back                                  # grava <rodada>/floor_slip.json (com GICP: --odom gicp --truth optitrack)
python -m hwlab.runtime.run --controller kf --kf ... --slip ~/holodex_runs/<rodada>/floor_slip.json --plan ...   # parte dessa medida
python -m hwlab.runtime.floor_slip_check --kf ... --loop                # testes sem robô: P4 e odometria falsas
```

O arquivo diz o piso, a hora, as eficiências, o desvio, a fonte da pose (e se o OptiTrack ficou no lugar do GICP) e o md5 do Kalman; o `meta.json` de cada
rodada diz qual foi usado (`floor_slip`, `null` = nenhum). Recusa a medida se a pose faltar por mais de 0,5 s, saltar mais de 10 cm, os dois strafes
discordarem mais de 0,15 ou o valor for impossível.

Percurso do laboratório (o mesmo `lab_square`/`lab_spin` do simulador). O canto oposto do quadrado fica a 1,41 m do
início: com `--bounds 1.5` o runtime recusa o plano; passar `--bounds 1.8` **só se o piso estiver livre** até lá.

```bash
SQ="4:0.25,0,0;4:0,0.25,0;4:-0.25,0,0;4:0,-0.25,0;1:0,0,0"; SPIN="12.566:0,0,0.5;1:0,0,0"
python -m hwlab.runtime.run --controller kf --odom gicp --truth optitrack --rb-id 1 --rb-yaw-deg <medido> --bounds 1.8 --plan "$SQ"
# erro de cada rodada e média por controlador (final e ao longo do percurso, como RES/PATH do odom_stress)
python -m hwlab.runtime.analyze_runs ~/holodex_runs/20261218_*
```

## Equivalência e latência

```bash
# bb8 (docker, CPU): grava 4 robôs x 600 passos com o aluno dirigindo e o Kalman ao lado
python hwlab/runtime/record_sim.py --student runs/s17/last.pt --kf runs/classical/kf.pt --out rec_s17.pt
# Orange Pi
python -m hwlab.runtime.replay_check --rec rec_s17.pt --student ~/holodex_models/runs/s17/last.pt --kf ~/holodex_models/runs/classical/kf.pt
```

Resultado em 2026-12-15 (Orange Pi 4 Pro, torch 2.14.1, onnxruntime 1.23.2, núcleo A76 7, 1 thread), 4 robôs × 600
passos gravados no bb8 (`gicp_v2`, aluno dirigindo, Kalman ao lado):

| diferença máx. | s17 | s15_res |
|---|---|---|
| IK, referência de heading, obs | 0 | 0 |
| referência de posição, mensagem de odometria | 1.2e-7 | 1.2e-7 |
| 48 entradas do aluno | 1.6e-6 | 6.1e-6 |
| ação do aluno (rede em ONNX) | 1.1e-6 | 4.7e-6 |
| ação do Kalman | 1.0e-6 | 3.8e-6 |

Tempo de um passo completo (`Engine.step`): aluno 9.5 ms mediana / 9.9 p99 / 11.6 máx. com a rede em ONNX (15.3 ms em
torch); Kalman 5.3–6.0 ms (o filtro do Kalman, em torch, é ~5 ms do passo do aluno também). No laço real contra a P4
(dry-run, sem IMU e sem odometria, 250 passos): 11.4 ms mediana, 11.9 p99, 0 atrasos de período, STATUS em 249/250.

## Diferenças conhecidas entre o robô e o simulador

* Rampa: o sim acelera as rodas a 50 rad/s²; o firmware aceita no máximo `ACC 30000` = 29.5 rad/s². O runtime já
  rampa a 50 e manda o alvo; o firmware fica um pouco atrás em mudanças bruscas.
* Velocidade máxima: o sim satura em 25 rad/s; o firmware em `max_hz` 12000 = 11.8 rad/s (escala as 4 rodas por
  igual). Correções grandes sobre 0.35 m/s podem bater nesse limite (o `ACK W` diz `clamped`).
* Raio da roda: o sim e a IK usam 0.0625 m; o robô tem 0.06 m. Aparece como eficiência de escorregamento (o Kalman
  estima).
* Velocidade das rodas: no sim é a da junta (com escorregamento de passos); aqui é a frequência de passos gerada
  (`act_hz` do `STATUS`, um ciclo atrasada). Passos perdidos não aparecem.
* IMU: eixos da BNO086 supostos iguais aos do robô (`--imu-axes` para corrigir); o giroscópio lê ~1.5% baixo (o sim
  sorteia ±2%).
