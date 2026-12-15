# Checklist de testes no robô real (rascunho, 2026-12-15)

Objetivo do artigo: mostrar que o controle aprendido se adapta melhor que o PID+Kalman quando o contato com o chão
ou o próprio robô muda. A comparação é sempre a mesma: **Kalman (kf) × aluno (s1x)**, mesmo comando, mesmo local,
repetições alternadas (kf, aluno, kf, aluno...) para não confundir com bateria e aquecimento.

Para cada perturbação, o nível correspondente do simulador (`odom_stress.py`) está entre colchetes.

## 0. Antes de tudo (uma vez por sessão)

- [ ] Bateria carregada (anotar a tensão no início e no fim)
- [ ] OptiTrack: corpo rígido rastreado, offset de yaw medido (strafe curto), streaming para a Orange Pi
- [ ] Orange Pi: `chronyc tracking` sincronizado; P4 em `/dev/holodex-p4`, LED azul com o cliente aberto
- [ ] Firmware: `CFG` confere (`fw`, `r`, `max_acc`, `flip`)
- [ ] Um motor de cada vez com `W` (sentido de cada roda), depois spin 360° e strafe curto de calibração
- [ ] IMU: `IMU` ok, gravidade ~9.8 parada
- [ ] Área livre medida (sentido do strafe combinado antes, sempre o mesmo lado)
- [ ] Operador no botão de desligar

## 1. Linha de base (chão normal) [nominal / clean]

- [ ] Frente/trás 1.5 m, 0.25 e 0.35 m/s, 4 rep.
- [ ] Strafe 1.2 m, 0.35 m/s, 4 rep.
- [ ] Diagonal 45°, 1.2 m, 4 rep.
- [ ] Giro no lugar 360° nos dois sentidos
- [ ] Trajetória combinada (quadrado 1 m ou "8"), 3 rep.

Métricas: erro final de posição e yaw (OptiTrack), yaw máximo durante o trecho, desvio lateral, tempo até
estabilizar.

## 2. Chão escorregadio (lona com sabão) [soap, puddle]

- [ ] Lona inteira ensaboada: repetir o bloco 1 (pelo menos strafe e frente)
- [ ] Mancha parcial: lona só sob metade do percurso (o robô entra e sai do sabão)
- [ ] Mancha só sob as rodas de um lado (esquerda ou direita)
- [ ] Anotar: quantidade de sabão/água, tempo desde que molhou (o atrito muda secando)

## 3. Objetos sob as rodas [bumps]

- [ ] Fios/cabos finos atravessados no caminho (1, 2 e 3 cabos)
- [ ] Ripas ou réguas de 3-5 mm de altura
- [ ] Folha de papel / papelão solto (desliza junto com a roda)
- [ ] Anotar posição e altura de cada objeto (foto)

## 4. Corda [rope, drag]

- [ ] Puxão com corda presa na borda da placa: lateral ao movimento, 1-3 s, durante o strafe
- [ ] Puxão contra o movimento (frente), 1-3 s
- [ ] Dinamômetro de mão na corda, se houver (força aproximada em N); senão, um peso pendurado numa polia
- [ ] Arrasto contínuo: corrente ou cabo pesado arrastado pelo robô o tempo todo [drag]

## 5. Empurrões [push, push_hard]

- [ ] Empurrão curto com a mão (ou um bastão com ponta macia) na lateral, no meio do trecho
- [ ] Empurrão em ângulo (gira o robô)
- [ ] Bola/peso rolando que bate no robô (mais repetível que a mão)

## 6. Peso fora do centro [side_load]

- [ ] Peso de 2 kg na lateral esquerda, depois na direita (anotar posição em relação ao centro)
- [ ] 3-4 kg na lateral (acima do que o treino viu)
- [ ] Peso na frente/trás
- [ ] Peso mudado *entre* repetições sem recalibrar nada (é o ponto: o controle se ajusta sozinho)

## 7. Roda/motor degradado [weak_wheel]

- [ ] Corrente de um driver reduzida (DIP switch do TB6600) numa roda: perde passos sob carga
- [ ] Atrito extra numa roda (fita no rolete, ou um rolete travado)
- [ ] Anotar qual roda e o ajuste

## 8. Odometria ruim [all_bad, blind, switch, chaos_bad]

- [ ] Câmera coberta por parte do trecho (blind) quando a Astra estiver montada
- [ ] Cena sem textura / parede lisa na frente da câmera
- [ ] Objeto se movendo no campo de visão da câmera [moving_obj]

## 9. Combinações [soap_rope, chaos]

- [ ] Sabão + corda
- [ ] Peso lateral + mancha de sabão + empurrão

## Registro de cada ensaio

- [ ] Nome do ensaio com perturbação, controlador e repetição (`run_trials.py` já salva comando, OptiTrack, IMU e link)
- [ ] Foto/vídeo do arranjo
- [ ] Nota curta: o que aconteceu de diferente (escorregou, bateu, parou pelo watchdog, ...)
- [ ] Ao final do dia: resumo em `docs/rl_experiments.md`
