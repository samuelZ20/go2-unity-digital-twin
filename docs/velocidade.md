# Velocidade: Unity (modo Sim) x MuJoCo

Com o mesmo comando, a Unity andava cerca de metade do MuJoCo (0,71 m contra 1,47 m do MuJoCo com
`/cmd_vel` 0,5, rodada da etapa 5). Neste documento, "8 s" é o tempo em que o `test_vr.sh` aperta o
stick; o `/cmd_vel` que chega aos simuladores dura na verdade 9 s (ver "Como foi isolada"). Isso invalidava a comparação por RMSE entre os dois. Corrigido calibrando o atrito
do pé da Unity em `config/go2_physics.yaml` (`unity_tuning.foot_material`, 0,4 -> 0,3).

## Causa

O trote em malha aberta (`sim/simulate_python/go2_gait.py`: kp 60, período 0,3 s, altura do passo de 7 cm)
só tira o pé uns 2 cm do chão, então o pé em voo arrasta. O avanço vira um saldo entre a tração no
apoio e o arrasto no voo, muito sensível ao atrito efetivo. O PhysX (atrito por patch, cone de
Coulomb) e o MuJoCo (cone elíptico, `impratio` 100, `condim` 6) não dão o mesmo atrito efetivo com
o mesmo coeficiente 0,4. Por isso a Unity ficava na metade.

### Como foi isolada

MuJoCo sozinho, sem ROS nem Unity: `~/venvs/go2-ros/bin/python scripts/diag_gait_friction.py`
(TrotGait em modo teleop, v = 1 por 8 s, passo de 0,005 s, mesmo reset do simulador; mede o avanço
em x de quando o comando liga até quando desliga e o percentil 99 da altura do pé). O avanço aqui
(1,16 a 1,27 m) é menor que o do `test_vr.sh` (~1,48 m) porque no `test_vr.sh` o comando dura
**9 s, não 8 s** (explicado na etapa 6, ver `docs/experimentos.md`): o log do MuJoCo mostra
`/cmd_vel vx=0.500` às 797,75 s e `vx=0.000` às 806,73 s, no mesmo instante do `/go2/sit: deitar`.
Ao soltar Left Shift + W em t = 14 s, o XR Device Simulator mantém o último valor do stick; o zero
só sai em t = 15 s, quando o teste aperta Left Shift + B. No mesmo cálculo da variante "Original" (v = 1, medido até
1 s depois de desligar o comando), 8 s dão 1,30 m (coluna "Até 1 s depois") e 9 s dão 1,485 m, o
mesmo do `test_vr.sh` (que lê a `/odom` depois de o comando acabar). Os dois simuladores recebem o mesmo `/cmd_vel` de
9 s, então a comparação Unity x MuJoCo abaixo continua valendo. A comparação entre linhas desta
tabela vale; o número absoluto não é o do `test_vr.sh`.

| Variante no MuJoCo | Avanço em 8 s | Até 1 s depois | Altura do pé no voo (p99) |
|---|---|---|---|
| Original (alvo a 200 Hz) | 1,27 m | 1,30 m | 1,9 cm |
| Alvo segurado a 50 Hz (como o `/joint_commands` na Unity) | 1,16 m | 1,19 m | 1,9 cm |
| Alvo atrasado 40 ms | 1,26 m | 1,30 m | 1,9 cm |
| Passo de física 0,002 s | 1,24 m | 1,28 m | 1,9 cm |
| Atrito do pé 0,6 (50 Hz) | 0,10 m | 0,08 m | 2,2 cm |
| Atrito do pé 1,0 (50 Hz) | 0,02 m | 0,00 m | 2,3 cm |
| kp 100 (50 Hz) | 3,93 m | 4,07 m | 4,0 cm |

A forma de aplicar o comando (50 Hz segurado, atraso, passo de física) muda menos de 10%. O
atrito muda tudo, e o pé nunca chega perto dos 7 cm pedidos. Na Unity, atrito 1,0 fez o robô andar
1,25 m **para trás**: o pé que arrasta para a frente no voo empurra o corpo para trás.

## Calibração

`scripts/test_vr.sh` (VR em Play, stick para a frente por 8 s = `/cmd_vel` 0,5, que chega por 9 s, o mesmo comando
nos dois simuladores ao mesmo tempo). Avanço da Unity por atrito do pé (MuJoCo ~1,48 m em todas):

| Atrito do pé (Unity) | Avanço da Unity em 8 s | Rodadas |
|---|---|---|
| 0,25 | 1,96 m | 1 |
| **0,30** | **1,48 a 1,70 m, média 1,565** | **6** |
| 0,35 | 1,15 m | 1 |
| 0,40 (antes) | 0,46 e 0,71 m | 2 |
| 0,50 | -0,29 m | 1 |
| 1,00 | -1,25 m | 1 |

## Antes e depois

| Teste | MuJoCo | Unity antes (atrito 0,4) | Unity depois (atrito 0,3) |
|---|---|---|---|
| `/cmd_vel` 0,5 por 8 s (`test_vr.sh`) | 1,48 m (média de 6) | 0,71 m (-51%) | 1,565 m (+5,8% na razão das médias, 6 rodadas) |
| Trote fixo, caminho em 30 s (`Go2Sim.PlayTestBatch`) | 5,13 m | 3,03 m (-41%) | 5,49 m (+7%) |
| Altura média no trote | 0,282 m | 0,280 m | 0,279 m |
| Deitar / levantar (`test_vr.sh`) | ok | 0,107 / 0,303 m | 0,106 a 0,108 / 0,303 a 0,304 m |

As 6 rodadas da Unity com atrito 0,3 (MuJoCo na mesma rodada, diferença):

| Rodada | Unity | MuJoCo | Diferença |
|---|---|---|---|
| 1 | 1,533 m | 1,486 m | +3,2% |
| 2 | 1,552 m | 1,475 m | +5,2% |
| 3 | 1,481 m | 1,494 m | -0,9% |
| 4 | 1,695 m | 1,464 m | +15,8% |
| 5 | 1,542 m | 1,488 m | +3,6% |
| 6 | 1,584 m | 1,462 m | +8,3% |

Depois de subir o limite do teste da VR para 1,0 m, a rodada de validação final deu Unity 1,616 m
e MuJoCo 1,489 m (+8,5%), teste OK.

O trote fixo é uma rodada de cada lado e o MuJoCo foi medido sozinho, não na mesma rodada da
Unity (mesmo trote, de 10 a 40 s, caminho somado a 10 Hz como na Unity). O caminho somado inclui o
balanço do corpo; o deslocamento líquido em 30 s é pequeno porque o trote anda em círculo.

## Limitações

- **Ajuste fino, não física igual**: 0,3 compensa a diferença de atrito efetivo neste trote. Com
  outro trote (passo mais alto, kp maior) o atrito que iguala os dois pode ser outro. Um trote que
  tire o pé do chão de verdade deixaria a comparação menos sensível (no MuJoCo, kp 100 dobra a
  altura do pé e mais que triplica o avanço, de 1,16 para 3,93 m), mas isso muda o controlador de
  referência e ficou fora desta correção. O 0,3 só vale para o trote atual (kp 60).
- **Variação entre rodadas**: a Unity recebe os alvos pela ponte ROS em tempos um pouco diferentes
  a cada rodada e o sistema é caótico (desvio padrão 0,07 m em 1,57 m). As janelas também não são
  idênticas: a Unity mede até 1 s depois de soltar o stick e o `/odom` do MuJoCo é lido pelo
  `ros2 topic echo` com atraso variável. Uma rodada passou de 15% (+15,8%); a média ficou em +5,8%.
  Compare por média de várias rodadas.
- **Regressão**: o `Go2VR` agora falha se a Unity avançar menos de 1,0 m em 8 s (antes 0,3 m, que
  aceitava o 0,46 m de antes da calibração).
- **Rumo**: os dois derivam no rumo; na Unity a deriva em 8 s foi de +4° a -39° conforme a
  rodada; no MuJoCo o desvio lateral foi de ~0,11 m em 1,46 m. Distância é medida ao longo da frente inicial na
  Unity e em x no MuJoCo.
