# Por que o professor privilegiado perde do Kalman? (madrugada de 2026-12-28)

**Pergunta.** O professor vê o estado verdadeiro e, mesmo assim, fica atrás do kf4 no percurso do artigo (J 7,6 × 5,1 no nominal, `paper1`). Um revisor pode dizer que o RL só não ganhou porque o professor era ruim.
Objetivos: (1) explicar a causa com medidas; (2) tentar um professor melhor; (3) se ele passar no critério, refazer o aluno com a mesma receita.

## Resumo
1. **Por que o professor do artigo perdia do Kalman:** treinou sem os atrasos do robô, onde ganha (J 2,7 × 3,2), e aprendeu um ganho de guinada de 21–31 1/s. Com 3–4 passos de atraso o limite estável é 22–17, e ele oscila (J 7,5 × 3,3).
2. **Por que treinar mais não resolvia:** em 94% dos comandos de roda a saída da rede estava além do corte da ação. Ali o PPO não tem gradiente. Dar o atraso como entrada, sozinho, não mudou nada (`v2`).
3. **Professor novo (`v5`), RL puro, ~30 min de treino:** J 1,8 × 3,5 do kf4 e 1,7 do kf4 com a pose verdadeira. Achou sozinho um ganho perto do kf4 (4–6 1/s). Bom, mas não ótimo: no caminho ainda perde ~1 cm para o kf4 com a pose verdadeira. Uma segunda semente repete o J (1,6), mas no caminho só empata com o kf4.
4. **O aluno não melhorou** (`s31`, mesma receita do RES-F), 10 condições e 2 sorteios: J 6,4 × 6,6, caminho 4,6 × 4,3 cm; o kf4 faz 5,6 e 4,5. Indica que o limite do aluno é a estimação pelos sensores, não o professor.
5. Hipóteses minhas derrubadas pelos dados: desvio da exploração preso como causa do ganho alto; recompensa diferente do J como causa; a informação do atraso bastar.

*Completo em 2026-12-28, 10:43.* Limites: um só treino do aluno; o `v5` junta quatro mudanças e não separa o peso de cada uma; `v0` e `v1` não foram treinados.

## 1. O que já dá para afirmar sem experimento novo
- **Não se pode dizer que o professor é quase ótimo.** O kf4 com a pose verdadeira e os mesmos ganhos faz 1,9 no nominal (escala do giroscópio em ±2%, sorteio 48); o professor, 7,5.
- O professor do artigo (`teacher10`) treinou sem atraso, no piso antigo. O `teacher12` (mais 600 iterações, com a cadeia do robô) foi de 7,58 para 5,85 na média de 6 níveis.
- `teacher10` oscila em guinada na avaliação: 1,5° no quadrado e 2,6° no giro (faixa de 0,5–3 Hz), contra ~0,1° e ~0,5° do kf4.
- **O desvio-padrão da exploração encostou no teto do código (1,0) durante o `teacher8` e ficou lá até o `teacher12`.** Como a ação é cortada em ±1 e a entropia é premiada, o ruído cresce sem custo.
- **O `teacher12` não é informado do atraso** (2 a 6 passos por robô) nem dos comandos já enviados às rodas: o vetor privilegiado só traz isso para `act_delay`, não para a cadeia do robô.
- **Os alunos residuais não começam pelas ações do professor.** `finetune_student.py --residual` zera a última camada, e a política inicial é o próprio Kalman. Do professor vêm a representação inicial (via `s13`, destilado do `teacher9`) e o início do crítico.

## 2. Diagnóstico: só o atraso muda (`run_whyteacher.sh`, código `rl_v15`)
Mesmos robôs para todos; escala do giroscópio em ±0,3%; rolamento 5e-4; quadrado e giro; ~256 robôs por controlador, divididos entre os dois percursos; sorteios 71 e 72.
`own` = sem a cadeia do robô, o mundo em que `teacher9` e `teacher10` treinaram. `d0` = cadeia do robô com atraso de motor zero. `d34` = atraso do robô. `or` = kf4 com a pose verdadeira.

**Parcial, sorteio 72, nominal** (J; caminho no quadrado em cm; oscilação no quadrado em graus):

| | `own` | `d0` |
|---|---|---|
| teacher9 | 2,5; 2,0; 0,61 | 4,6; 4,6; 0,89 |
| teacher10 (o do artigo) | 2,7; 2,2; 0,82 | 4,6; 4,3; 0,93 |
| teacher12 | 3,7; 3,2; 0,90 | 4,5; 3,7; 0,71 |
| kf4 | 3,3; 2,8; 0,03 | 3,1; 3,0; 0,05 |
| `or` | 1,4; 1,5; 0,03 | 1,7; 2,1; 0,05 |
| s23 | 4,0; 2,9; 0,05 | 3,6; 3,0; 0,07 |

- No mundo em que treinou, o professor **ganha** do kf4 (também em `mid_slip`: 2,7 × 4,1). A informação privilegiada serve para algo.
- Só a cadeia do robô (rampa e limite do firmware, resposta dos motores, IMU com ~10 ms), ainda sem atraso de motor, já o leva a 4,6. O kf4 não muda.
- Mesmo em casa ele fica longe do `or` (2,7 × 1,4) e já oscila 0,6–0,9°. O atraso não explica tudo.

**Com o atraso do robô (`d34`, sorteio 71, nominal):** teacher10 J 7,4, caminho 5,7, oscilação 1,54°; teacher9 7,8; teacher12 5,9 (1,02°); kf4 3,2 (0,07°); `or` 2,0; s23 3,9. Em `mid_slip` é igual: 7,4; 7,7; 5,8; 4,0; 1,3; 4,3.

### 2.1 Mecanismo: o professor aprendeu ganho alto demais para o atraso do robô
Ganho estático de guinada da ação média, por diferenças finitas no erro verdadeiro (`teacher_gain.py`, só tensores), para 3° de erro:

| teacher7 | teacher8 | teacher9 | teacher10 | teacher12 | kf4 |
|---|---|---|---|---|---|
| 28–30 | 28–31 | 25–30 | 21–31 | 10–30 | 4,1 |

(em 1/s; faixa entre 4 direções, girando e parado.) Para um integrador controlado a 50 Hz, o maior ganho estável é 2·sen(π/(2(2d+1)))/0,02 com d passos de atraso:

| d | 0 | 1 | 2 | 3 | 4 | 6 |
|---|---|---|---|---|---|---|
| limite [1/s] | 100 | 50 | 31 | 22 | 17 | 12 |

- Sem atraso, ~28 1/s é estável e corrige rápido. Com 3–4 passos (60–80 ms), passa do limite: a guinada entra em oscilação, contida pelo corte da ação. O kf4 fica 4 a 5 vezes abaixo do limite.
- Bate com a medida: a oscilação no quadrado sobe de 0,8° (`own`, sorteio 72) para 0,9° (`d0`) e 1,5° (`d34`, sorteio 71).
- Ressalvas: a conta ignora a resposta do motor (o limite real é menor) e o ganho é estático, com as outras entradas paradas. Explica a oscilação; não prova que ela é toda a diferença.
- **Correção de uma hipótese minha:** o desvio-padrão preso em 1,0 não criou o ganho alto. O `teacher7` já tinha esse ganho com desvio 0,60. O papel do desvio fica para o teste `v0` × `v1`.
- **Previsão, antes de medir:** um professor que treina com o atraso e o enxerga (`v2`, `v3`) deve baixar o ganho para menos de ~17 1/s.

**Segundo sorteio (71) de `own` e `d0` repete o primeiro**, J nominal: teacher10 2,7 e 4,6; teacher9 2,4 e 4,8; teacher12 3,5 e 4,5; kf4 3,1 e 3,0; `or` 1,4 e 1,7; s23 3,5 e 3,5. O de `d34` (72) também repete: 7,6; 7,7; 5,8; 3,3; 1,9; 4,0.

**Resumo do diagnóstico** (J nominal, média dos dois sorteios):

| | mundo do treino (`own`) | + cadeia do robô (`d0`) | + atraso de 3–4 passos (`d34`) |
|---|---|---|---|
| teacher10 | 2,7 | 4,6 | 7,5 |
| teacher12 | 3,6 | 4,5 | 5,9 |
| kf4 | 3,2 | 3,1 | 3,3 |
| `or` | 1,4 | 1,7 | 2,0 |

- Não é "o RL não aprendeu": em casa o teacher10 ganha do kf4. Ele perde quando entram a cadeia e o atraso do robô, que não viu no treino.
- Mesmo com atraso, na **posição** ao fim do quadrado o teacher10 ainda é melhor (1,9 × 3,4 cm); perde na **guinada** (3,1° × 0,5°), onde está a oscilação.
- O kf4 com a pose verdadeira continua melhor em tudo: a informação ajuda qualquer controlador, e o ganho certo para o atraso é o que falta à rede.

## 3. Professores novos (`run_t13.sh`, código `rl_v16`)
Todos partem do `teacher12` (it 2400), 300 iterações com 4096 robôs, mesma recompensa, piso e perturbações. Uma correção por vez:
- `v0`: nenhuma (só mais treino); `v1`: exploração limitada a 0,25; `v2`: `v1` + atraso e comandos em voo na entrada; `v3`: `v2` + a rede corrige uma lei de controle sobre o estado verdadeiro, partindo de zero.

**Critério, fixado antes de ver os resultados** (percurso do artigo, atraso de 3–4 passos, dois sorteios novos, média de clean, nominal, mid_slip, patch e push): o professor serve se (a) o J médio ficar mais perto do `or` do que do kf4, (b) o caminho no quadrado não for pior que o do kf4 e (c) a oscilação no quadrado ficar abaixo de 0,3°.
Se nenhum passar, não se destila aluno para o artigo sem dizer que o professor falhou no critério.

**Emenda ao critério (03:21, antes de qualquer resultado do `v3`).** A lei de partida do `v3`, ainda sem treino (`base`, sorteio 81), já passa no critério, porque também recebe o estado verdadeiro:

| J; caminho no quadrado [cm] | nominal | mid_slip |
|---|---|---|
| `base` | 2,4; 3,6 | 1,4; 4,8 |
| kf4 | 3,1; 4,0 | 3,8; 5,0 |
| `or` | 1,9; 2,8 | 1,2; 3,6 |
| teacher12 | 5,8; 4,7 | 5,8; 5,2 |

Logo, passar no critério só mostra que o professor é bom. Para dizer que **o RL** contribuiu, o `v3` tem de ganhar da `base` em J e em caminho nos dois sorteios da avaliação final.
A `base` também mostra que uma lei de ganho baixo sobre o mesmo estado verdadeiro basta para passar do kf4. O defeito dos professores anteriores está na lei que aprenderam, não na informação.

### 3.1 Triagem do `v3` (sorteio 81, 2 níveis; a avaliação final terá 5 níveis e 2 sorteios)

| J; caminho [cm]; oscilação [°] no quadrado | nominal | mid_slip |
|---|---|---|
| `v3` (300 iterações) | 2,4; 3,7; 0,18 | 2,3; 4,8; 0,19 |
| `base` (sem treino) | 2,4; 3,6; 0,09 | 1,4; 4,8; 0,10 |
| kf4 | 3,1; 4,0; 0,07 | 3,8; 5,0; 0,10 |

- Passa no critério neste sorteio: é o primeiro professor à frente do kf4 com o atraso do robô.
- **Não ganha da `base`**: o treino melhorou o ponto final no quadrado (2,9 → 1,7 cm, nominal) e piorou a guinada (0,2 → 0,6°). O mérito até aqui é da lei de partida, não do RL.

### 3.2 Hipótese nova: a recompensa não é o J
Contas com os pesos do treino, perto do erro zero:
- 1 cm de posição custa ~0,07 por segundo (termo linear 0,05 + gaussiana 0,02); 0,01 rad de guinada custa ~0,02. O J pesa os dois igual, a recompensa pesa a posição ~3,5 vezes mais.
- O termo fino de velocidade (peso 0,5, largura ~3 cm/s) pune andar fora da velocidade pedida, que é justamente o que recuperar a posição exige.

Testes: (1) `reward_check.py` mede a recompensa de `base`, `v3` e `teacher12` nos mesmos episódios. Se o `v3` ganhar da `base` em recompensa e não em J, o RL fez o que foi pedido e o pedido estava errado.
(2) `v4` = `v3` + recompensa alinhada: termo linear de guinada (peso 5, como o de posição) e sem o termo fino de velocidade. **Previsão:** guinada final menor que a do `v3` e J ≤ `base`.

**Resultado do teste (1): hipótese derrubada para o `v3`.** Ação média, 512 robôs por política, 20 s, perturbações do treino:

| | recompensa do treino | alinhada ao J | erro médio de posição [cm] | de guinada [°] | (Δação)² por passo |
|---|---|---|---|---|---|
| `base` | **49,8 ± 0,2** | **43,5** | 5,3 | **0,9** | 0,001 |
| `v3` | 49,2 ± 0,2 | 42,7 | **4,9** | 1,2 | 0,013 |
| teacher12 | 37,7 ± 0,2 | 32,0 | 5,6 | 2,2 | 0,399 |

- O `v3` perde da própria lei de partida **na recompensa que treinou**. Não é (só) a recompensa: o PPO não melhorou o próprio objetivo.
- O teacher12 fica 12 pontos abaixo de uma lei proporcional simples, com a mesma recompensa e mais informação do que ela usa. É um **ótimo local ruim**: ganho alto e comandos que saltam a cada passo, perto do liga-desliga. Isso, sim, sustenta "não era um professor quase ótimo".
- A recompensa que o `v3` mostrava no treino (51,6) não é comparável: outro sorteio de robôs e de episódios.
- Suspeito agora do ruído: o `v3` explora com desvio ~0,17 (1,7 rad/s por roda), grande perto das correções que faltam.
- `v4` alterado antes de começar: além da recompensa alinhada, desvio máximo 0,05. Muda duas coisas de uma vez; serve para buscar o melhor professor, não para separar causas.

### 3.3 `v2`: a previsão da seção 2.1 falhou, e isso mostra outra causa
Previ que, vendo o atraso, o ganho cairia para menos de ~17 1/s. O `v2` terminou com 10–30 1/s, igual ao teacher12 e quase igual para 0, 3 ou 4 passos: **ignora a informação nova**. Recompensa 41,6, contra 40,8 do teacher12.
O `v3` terminou com 3,8–7,0 1/s.

- A taxa de aprendizado adaptativa do `v2` ficou no piso (1e-5) e a soma das quatro ações ao quadrado em **3,83, de um máximo de 4**: as rodas estão quase sempre no corte de ±1.
- **Hipótese (saturação):** a média da rede passa muito do corte. Lá todas as amostras viram a mesma ação no simulador, a vantagem não depende da ação e o PPO não tem gradiente para voltar. Limitar o desvio piora isso, porque nenhuma amostra volta para dentro da faixa.
- Consequência para a seção 2.1: o ganho alto demais para o atraso continua explicando a oscilação. Mas a falta de informação sobre o atraso **não** está demonstrada como causa: o `v2` não conseguiu aprender nada com ela.
- **Saturação medida** (`reward_check.py`, 512 robôs por política, 20 s, perturbações do treino, cadeia do robô com atraso de 2–6 passos). "Fração" = comandos de roda em que a média da rede passa de ±1:

| | fração saturada | média bruta de \|ação\| | recompensa | posição [cm] | guinada [°] |
|---|---|---|---|---|---|
| teacher7 | 57% | 1,2 | 23,8 | 16,7 | 2,7 |
| teacher9 | 91% | 2,6 | 29,7 | 6,7 | 4,2 |
| teacher10 (o do artigo) | 94% | 3,4 | 33,0 | 6,1 | 3,2 |
| teacher12 | 94% | 4,0 | 38,0 | 5,6 | 2,1 |
| `v2` | 94% | 4,0 | 38,2 | 5,5 | 2,1 |
| `base` | 0% | 0,08 | 50,1 | 5,2 | 0,9 |
| `v3` | 0,4% | 0,14 | 49,4 | 4,9 | 1,2 |

- **O professor do artigo é, na prática, um controlador liga-desliga** (±10 rad/s de correção em quase todo comando), e a saturação cresceu a cada geração, porque cada professor continuou o anterior.
- Com média 4 e desvio 1, só uma amostra a 3 desvios volta à faixa útil; com 0,25, nenhuma. Isso explica o `v2` parado. Sem atraso esse comportamento custa pouco; com 60–80 ms vira oscilação.
- Teste: `v5` = `v2` com ator novo (parte da malha aberta, **sem** lei do Kalman) e punição para médias além do corte. É RL puro com a informação certa. `reward_check.py` passa a medir a fração de rodas saturadas.
- **Previsão para o `v5`:** ganho abaixo de 17 1/s e J, com atraso, menor que o do teacher12 (5,8). Passar do kf4 em 300 iterações é incerto.
- Na triagem (sorteio 81) o `v2` empata com o teacher12: J 5,9 × 5,8 (nominal), 5,9 × 5,8 (mid_slip), oscilação 0,99 × 1,03°. Mais 300 iterações não mudaram nada.
- `v0` e `v1` perderam prioridade: partem do mesmo ator saturado do `v2`.

### 3.4 `v4` (triagem, sorteio 81)

| J; caminho [cm]; oscilação [°] no quadrado | nominal | mid_slip |
|---|---|---|
| `v4` | 2,2; 3,4; 0,12 | 1,6; 4,5; 0,13 |
| `base` | 2,4; 3,6; 0,09 | 1,4; 4,8; 0,10 |
| `or` | 1,9; 2,8; 0,07 | 1,2; 3,6; 0,10 |
| kf4 | 3,1; 4,0; 0,07 | 3,8; 5,0; 0,10 |

Ganhos 4,1–4,7 1/s: quase a lei de partida. Caminho 0,2–0,3 cm melhor que a `base`; J melhor em um nível e pior no outro. A guinada final caiu em relação ao `v3` (0,6 → 0,4°), como previsto; J ≤ `base` só no nominal.

### 3.5 `v5`: RL puro que passa do kf4
Sem lei do Kalman: ator novo, partindo da malha aberta; 300 iterações (~30 min); só o crítico e o normalizador vêm do teacher12.

| sorteio 81, quadrado e giro | nominal: J; caminho [cm]; oscilação [°] | mid_slip |
|---|---|---|
| **`v5`** | **1,8**; 3,6; 0,17 | **1,7**; 4,8; 0,20 |
| kf4 | 3,1; 4,0; 0,07 | 3,8; 5,0; 0,10 |
| `or` (kf4 com a pose verdadeira) | 1,9; 2,8; 0,07 | 1,2; 3,6; 0,10 |
| teacher12 | 5,8; 4,7; 1,03 | 5,8; 5,2; 0,91 |

- **As duas previsões se confirmaram** (ganho < 17; J menor que 5,8), e ele passa do kf4 já na triagem.
- **O RL chegou sozinho ao ganho do Kalman ajustado:** guinada 3,8–5,7 1/s em 3° de erro (kf4 4,1), sem ter visto essa lei. Os professores antigos ficavam em 10–31.
- Recompensa de treino 52,6 contra 40,8 do teacher12, com 1/8 das iterações.
- Ressalvas: um só treino; J no nível do `or`, mas caminho no quadrado ainda 0,8–1,2 cm pior que o dele, e mais oscilação que o kf4. O `v5` junta ator novo, punição à saturação, desvio limitado e a informação do atraso: não separa o peso de cada um. O desvio limitado e a informação, sozinhos (`v2`), não bastaram.

**Escolha do professor do aluno: `v5`**, pelo J da triagem e por não conter o Kalman. O aluno `s31` começou às 05:10 (destilação de 130 iterações, depois 500 de PPO residual sobre o kf4, semente 1, como o RES-F).
**Critério do `s31`, antes de ver resultados:** o professor novo ajuda o aluno se o J médio do `s31` for menor que o do s28 nos dois sorteios da avaliação, com caminho não pior. A diferença entre sementes (o s26, com três, foi de 10,4 a 11,8 em J na deriva lenta) limita o que um só treino permite dizer.
**Previsão:** ganho pequeno ou nenhum. O aluno residual parte do Kalman e lhe falta estimação, que o professor não ensina.

### 3.6 Avaliação final dos professores (5 níveis, ~256 robôs por controlador)
A tabela é do sorteio 82. **O 83 repete**, J médio: ik 6,6; teacher12 5,8; `base` 2,2; `v4` 1,9; `v5` 1,9; kf4 3,5; `or` 1,8. Caminho: `v5` 4,0, kf4 4,3, `or` 3,0 cm; oscilação do `v5` 0,18°.

| J | ik | teacher12 | `base` | `v4` | **`v5`** | kf4 | `or` |
|---|---|---|---|---|---|---|---|
| clean | 5,0 | 5,2 | 2,7 | 1,6 | 1,8 | 2,9 | 1,7 |
| nominal | 6,0 | 5,6 | 2,4 | 2,2 | 1,8 | 3,2 | 1,9 |
| mid_slip | 6,8 | 5,9 | 1,4 | 1,6 | 1,6 | 4,0 | 1,2 |
| patch | 9,1 | 6,3 | 2,3 | 2,2 | 1,9 | 4,2 | 2,0 |
| push | 6,5 | 6,0 | 2,4 | 2,1 | 1,9 | 3,4 | 1,9 |
| **média** | 6,7 | 5,8 | 2,2 | 1,9 | **1,8** | 3,5 | **1,7** |
| caminho no quadrado [cm] | 8,3 | 4,9 | 3,9 | 3,7 | 3,9 | 4,3 | 3,0 |
| oscilação no quadrado [°] | 0,05 | 0,99 | 0,10 | 0,13 | 0,18 | 0,09 | 0,09 |

- **O `v5` atende aos três itens do critério nos dois sorteios** e praticamente empata em J com o `or`. No caminho ainda fica ~1 cm atrás dele: **bom, não ótimo**.
- Também ganha da `base` em J (1,8 × 2,2), com o mesmo caminho.
- O `v4` ganha da `base` em J (1,9 × 2,2) e em caminho (3,7 × 3,9 cm) nos dois sorteios: com menos exploração e recompensa alinhada, o RL melhora também a lei de partida, por pouco. O `v3` não entrou na avaliação final.

**Segunda semente do `v5`** (`t13_v5s2`, mesmo crítico de partida, sorteio 82, 5 níveis): J médio **1,6** (kf4 3,5; `or` 1,7), oscilação 0,19°, ganho de guinada 3,7–6,9 1/s. Recompensa final 52,0 (a primeira, 52,6).
- Repete-se: J no nível do `or` e ganho perto do kf4. O item (a) e o (c) do critério passam.
- **Não se repete a vantagem no caminho:** 4,28 × 4,30 cm do kf4, empate (pior por 0,1–0,2 cm em clean, nominal e push; melhor em patch). O item (b) passa por 0,02 cm. Dizer só que o `v5` ganha em J, não em caminho.

### 3.7 Aluno `s31` (professor `v5`) contra o s28 (mesma receita, professor antigo)
Sorteio 61, protocolo da Tabela I (giroscópio em ±2%), J:

| | kf4 | s28 | **s31** | s31 só imitação | `v5` |
|---|---|---|---|---|---|
| nominal | 5,1 | 6,0 | 5,8 | 12,7 | 2,0 |
| blind | 5,3 | 7,2 | 7,9 | 12,6 | 2,0 |
| yaw_scale | 6,3 | 7,4 | 8,0 | 12,3 | 2,0 |

Mais três condições do sorteio 61 (kf4 / s28 / s31): moving_obj 7,9 / 7,8 / 7,4; mid_slip 5,9 / 7,1 / 6,8; clean 4,8 / 5,6 / 5,4. **Média das 6: 5,9 / 6,85 / 6,88**; caminho 4,6 / 4,5 / 4,7 cm.

**Sorteio 61 completo (10 condições da Tabela I), média:** J kf4 5,68; s23 8,17; s28 6,61; **s31 6,49**; só imitação 13,6; `v5` 1,98. Caminho [cm]: 4,43; 6,42; 4,36; **4,58**; 6,71; 3,76.
O `s31` tem J menor que o s28 em 8 de 10 condições, por 0,2 a 0,5, e maior em `blind` e `yaw_scale` (0,6–0,7). No caminho é 0,1–0,4 cm pior em 8 de 10. **Não passa no critério** (caminho pior), e as diferenças são do tamanho esperado entre sementes.

**Sorteio 62 repete.** Média dos dois sorteios, 10 condições:

| | kf4 | s23 | s28 | **s31** | s31 só imitação | `v5` |
|---|---|---|---|---|---|---|
| J | **5,6** | 8,2 | 6,6 | 6,4 | 13,5 | 2,0 |
| caminho no quadrado [cm] | 4,5 | 6,5 | **4,3** | 4,6 | 6,7 | 3,8 |

Nos dois sorteios o `s31` tem J menor (0,1 e 0,3) e caminho pior (0,2) que o s28: **reprovado no critério**; é troca, não ganho. A previsão ("ganho pequeno ou nenhum") se confirmou.

A curva de treino do `s31` também foi igual à do s28 (recompensa final 2,75 × 2,73). **O professor passou de muito pior a muito melhor que o Kalman, e o aluno não mudou.** O limite do aluno é o que os sensores permitem estimar, não o professor.

## 4. Diário e erros da noite
- 01:38: sete processos ao mesmo tempo estouraram a memória da GPU; nenhum resultado saiu deles, as partes foram refeitas.
- 02:01: ao trocar a fila, a captura de saída das duas rodadas `d34` foi derrubada; refeitas do zero.
- 02:05: treinos `v3`, `v2` e `v0` não couberam junto com as avaliações; passaram a rodar em série.
- 02:49: `v3` no meio (it 2500): ganho de guinada 4,1–4,9 1/s e de posição 1,3; desvio da exploração caiu sozinho para 0,15 (nunca encostou no teto de 0,25). Atenção: o `v3` parte do ganho do kf4, então **não** testa a previsão da seção 2.1; quem testa é o `v2`.
- 02:54: receita do aluno sobre um professor novo pronta e testada com 256 robôs (`run_stnew.sh`): refaz a destilação do `s13` e depois o PPO residual do RES-F. Trocar só o crítico não bastaria para dizer que o aluno usou o professor novo.
- 03:14: RES-F (s28) nos blocos G e C terminado (3 sorteios, atrasos de 3 e 4 passos). GICP simulado: caminho 3,6–3,9 cm, contra 3,6–4,1 do kf4, 3,2–3,7 do s23 e 3,2–3,5 do s25. Pose derivando 5 cm/s: **5,1–5,7**, contra 6,3–7,3 do kf4, 13,2–15,2 do s23 e 13,1–17,2 do s25.
  Treinar com as falhas de odometria resolve a fraqueza dos outros alunos e passa o kf4 nesse caso; custa ~1 cm no ponto final sem falha. Protocolo e `lab_block.py` (bloco G) atualizados.
- 03:34: fila reordenada: `v2` → `v4` → aluno → `v1` e `v0`. O teste da recompensa passou do limite de tempo da chamada e segue rodando sozinho.
- 03:55: `v2` terminou. `v4` treinando; `v5` em seguida.
- 04:31: `v4` terminou. 04:39: `v5` na iteração 40 (de 300) com recompensa 42,7; o teacher12 terminou em 40,8 depois de 2400 iterações acumuladas.
- 05:06: `v5` terminou. 05:10: `s31` começou; a avaliação final dos professores (5 níveis, sorteios 82 e 83) entra quando houver memória.
- 05:28: destilação do `s31` na iteração 60: perda 0,0055 e diferença de ação 0,076, contra 0,154 e 0,282 do `s13` (teacher9) na mesma iteração; recompensa 47,4 × 42,0. O professor novo é muito mais fácil de imitar com os sensores do robô. As recompensas não são comparáveis em rigor (o `s31` tem a cadeia do robô). O `s31_dist`, só imitação, também entra na avaliação do aluno.
- 08:08: `s31` terminou, sem erros. 08:39: avaliação final dos professores, sorteio 82. A avaliação na CPU da bb8 foi abandonada (lenta demais).
