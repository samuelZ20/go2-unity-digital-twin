# Experimentos (etapa 6): andar, girar e sentar/levantar no MuJoCo e na Unity

Três movimentos, 5 repetições cada, no MuJoCo e na Unity (modo Sim), com os **mesmos arquivos de
comandos** e logs CSV no **mesmo formato e na mesma taxa** (50 Hz), prontos para o RMSE da etapa 7.
Este documento não faz a análise (ela está em `docs/analise.md`); só registra o protocolo, como reproduzir e o resumo das rodadas.

## Protocolo

| Movimento | Arquivo | Comando (de t = 1 s) | Duração da rodada | Calibração (MuJoCo) |
|---|---|---|---|---|
| andar | `experiments/commands/andar.csv` | `linear_x` 0,5 m/s por 12 s | 16 s | ~2,0 m |
| girar | `experiments/commands/girar.csv` | `linear_x` 0,25 m/s + `angular_z` 1,0 rad/s por 4 s | 8 s | ~94° |
| sentar | `experiments/commands/sentar.csv` | `sit` = 1 por 5 s (de t = 1 a 6 s) | 10 s | base a ~0,11 m |

- **Formato dos comandos**: CSV `t,linear_x,angular_z,sit` (linhas com `#` são comentário). Cada
  linha vale de `t` até o `t` da linha seguinte; a última marca o fim da rodada. Unidades do ROS
  (m/s, rad/s, REP 103); `sit` 0/1 vira `/go2/sit` (std_msgs/Bool).
- **Calibração**: as durações foram escolhidas no MuJoCo, que é a referência, para dar ~2 m e ~90°.
  A Unity recebe exatamente o mesmo arquivo.
- **Girar em arco curto**: neste trote em malha aberta, o giro no lugar (`linear_x` = 0) escorrega
  ~1,6 m de lado e para trás no MuJoCo (0 + 1,0 rad/s por 5,5 s: 86°, deslocamento (-1,16; -1,19) m).
  Com 0,25 m/s para a frente o deslocamento cai para ~0,44 m.
- **Mapeamento no trote** (`--gait teleop`, `--max-vx 0.5`, `--max-wz 1.0`): v = linear_x / 0,5 e
  w = angular_z / 1,0, com rampa de 2/s. Sentar leva 1,5 s em cada sentido.
- **Cada rodada começa do zero**: o runner sobe o simulador, espera o primeiro estado e mais 5 s (o
  robô levanta e assenta, com `/cmd_vel` zero e `/go2/sit` falso) e só então começa `t = 0`. No fim,
  derruba todos os processos e espera eles saírem antes da próxima rodada.

### Como os dois simuladores rodam

| | MuJoCo | Unity (modo Sim) |
|---|---|---|
| Processos | MuJoCo headless em teleop | ROS-TCP-Endpoint + MuJoCo headless em teleop + Unity `-batchmode -nographics` (`Go2Experiments.RunBatch`) |
| Quem gera o trote | o próprio MuJoCo (`go2_gait.py`) | o mesmo MuJoCo: publica o `/joint_commands` (alvos + kp/kd) que o `SimController` da Unity segue com a física PhysX |
| Estado gravado | `/odom` e `/joint_states` | `/unity/odom` e `/unity/joint_states` (`SimStatePublisher`, ~60 Hz, um por quadro) |

A Unity não tem trote próprio (ver `docs/velocidade.md`): sem o MuJoCo como controlador ela não anda.
Por isso a rodada da Unity também tem o MuJoCo, que é leve (sem viewer); o processo pesado é a
Unity, e só há um por vez. As rodadas do MuJoCo rodam todas antes das da Unity, nunca juntas.

O mesmo nó, `go2_bridge/experiment_runner` (`ros2_ws/src/go2_bridge/go2_bridge/experiment_runner.py`),
toca os comandos em `/cmd_vel` e `/go2/sit` a 50 Hz pelo relógio do sistema e grava o CSV nos dois
casos; só muda o tópico de estado (`--source mujoco|unity`). O `Go2Experiments.RunBatch` acrescenta
o `SimStatePublisher` em tempo de execução (a cena `Sim.unity` salva não muda) e sai quando o runner
cria o arquivo de parada.

## Formato dos logs

`logs/experiments/{mujoco,unity}/{andar,girar,sentar}_rep{1..5}.csv`, colunas idênticas (o mesmo
código grava os dois), uma linha a cada 20 ms (50 Hz) de `t = 0` até o fim da rodada:

| Coluna | Significado |
|---|---|
| `t` | s desde o início dos comandos (relógio monotônico do runner) |
| `stamp` | `header.stamp` do último estado recebido [s, época Unix] |
| `x`, `y`, `z` | posição do link `base` no frame `odom` [m], FLU (x frente, y esquerda, z cima) |
| `qx`, `qy`, `qz`, `qw` | orientação do link `base` (quaternion) |
| `FL_hip_joint` ... `RR_calf_joint` | posição das 12 juntas [rad], nomes e ordem do URDF |
| `cmd_linear_x`, `cmd_angular_z`, `cmd_sit` | comando publicado nesta amostra |

Cuidados para a etapa 7:

- Cada amostra usa o **último estado recebido** (retenção de ordem zero). O MuJoCo publica a 50 Hz e a
  Unity a ~60 Hz em média (um estado por quadro), mas com intervalos de até ~50 ms quando um quadro
  demora. Por isso, nos CSVs da Unity, de 0 a 11,6% das amostras por rodada (média 5,5% no "andar")
  repetem o estado da anterior (mesmo `stamp`); no MuJoCo, praticamente nenhuma (coluna
  `repetidas_pct` do `resumo.csv`). Na etapa 7, **interpole pelo `stamp`** em vez de usar o valor
  segurado (na Unity o `stamp` é o instante da publicação no quadro, que pode estar até
  ~17 ms depois do último passo de física). Nenhuma rodada teve amostra com pose ou juntas mais velhas que 0,25 s.
- O `run_experiments.sh` apaga as rodadas antigas de um movimento antes de regravar (`run_experiments.sh`), para
  não misturar execuções diferentes; `--reps 2` deixa só as rodadas 1 e 2 daquele movimento.
- O frame `odom` de cada simulador é o próprio mundo dele: a pose inicial não é a mesma (a Unity
  começa em x ≈ -0,07 m, o MuJoCo em x ≈ -0,05 m). Compare deslocamentos relativos ao início.
- O quaternion pode vir com o **sinal trocado** (q e -q são a mesma rotação; a Unity dá qw ≈ -1 em
  repouso). Compare ângulos (guinada etc.), não componentes.

## Como reproduzir

```bash
# Tudo (15 rodadas do MuJoCo, ~5 min, e depois 15 da Unity, ~9 min); feche outras Unity antes
scripts/run_experiments.sh
# Parte
scripts/run_experiments.sh --sims mujoco --moves "andar girar" --reps 2
# Só refazer o resumo a partir dos CSVs
python3 scripts/summarize_experiments.py
```

Pré-requisitos: `scripts/setup_mirror.sh` já rodado e `ros2_ws` compilado com o `go2_bridge`
(`cd ros2_ws && colcon build --packages-select go2_bridge`). O runner recusa começar se já houver
MuJoCo, ROS-TCP-Endpoint ou Unity do projeto rodando. Saída dos processos em `/tmp/go2_exp`
(`<sim>_<movimento>_rep<N>.{sim,runner,unity}.log`).

Resumo por rodada em `logs/experiments/resumo.csv` e médias em `logs/experiments/resumo.md`
(gerados por `scripts/summarize_experiments.py`): deslocamento do início ao fim da rodada no frame do
robô no início (frente, lado, distância), giro de guinada no fim da rodada, rumo no fim do trecho com
comando e altura mínima e final da base.

## Resultado (média ± desvio padrão das 5 rodadas)

| Movimento | Sim | Frente [m] | Lado [m] | Distância [m] | Giro no fim [°] | z mín [m] | z final [m] |
|---|---|---|---|---|---|---|---|
| andar | MuJoCo | 2,035 ± 0,003 | 0,023 ± 0,017 | 2,036 ± 0,003 | 0,8 ± 0,5 | 0,276 | 0,304 |
| andar | Unity | 2,385 ± 0,038 | 0,460 ± 0,097 | 2,430 ± 0,032 | 28,2 ± 7,5 | 0,270 | 0,303 |
| girar | MuJoCo | -0,133 ± 0,002 | -0,423 ± 0,002 | 0,444 ± 0,001 | 94,4 ± 0,4 | 0,278 | 0,303 |
| girar | Unity | -0,099 ± 0,038 | -0,330 ± 0,018 | 0,346 ± 0,024 | 119,0 ± 2,1 | 0,272 | 0,300 |
| sentar | MuJoCo | 0,005 ± 0,000 | 0,000 | 0,005 ± 0,000 | 0,0 | 0,106 | 0,303 |
| sentar | Unity | 0,012 ± 0,000 | 0,000 | 0,012 ± 0,000 | 0,1 | 0,107 | 0,303 |

As 30 rodadas terminaram sem falha, com 50,0 Hz no CSV e nenhuma amostra velha. A Unity rodou em
tempo real (tempo físico 21,6 s em 21,7 s de relógio no "andar"). O aviso de "altura abaixo do
limite de queda" no log da Unity aparece só no "sentar", onde a base desce de propósito.

Observações, sem análise (fica para a etapa 7): com os mesmos comandos, a Unity anda ~17% mais
para a frente no "andar" e gira ~25° a mais no "girar"; o MuJoCo é quase determinístico entre
rodadas (as diferenças vêm do tempo de chegada do `/cmd_vel`), a Unity varia mais.

## Rumo: o desvio da Unity e a escolha feita

Na VR tinha aparecido desvio de rumo de até ~40° em 8 s na Unity. Aqui ele foi medido: no "andar",
nestas 5 rodadas a Unity termina com **+28° ± 8°** de guinada (para a esquerda) e **0,46 m** de
deslocamento lateral; o MuJoCo termina com menos de 1,5° e até 0,04 m. O sinal e o tamanho não são
garantidos: uma rodada de teste anterior (mesma física e mesmos comandos, versão de desenvolvimento do runner) deu -2,3° e 2,22 m (0,15 m para a
direita), por isso o desvio deve ser tratado como variável entre rodadas, não como viés fixo. No
"girar", a Unity passa do alvo (119° contra 94°).

**Escolha: critério por tempo fixo, comum aos dois simuladores, sem realimentação.** Os dois
recebem o mesmo arquivo de comandos, amostra por amostra. Não há correção de rumo porque:

- a etapa 7 compara as trajetórias com o mesmo comando; uma correção de rumo faria cada simulador
  receber comandos diferentes (os do MuJoCo quase não mudariam), e a diferença de comando entraria no
  RMSE no lugar da diferença de física;
- corrigir nos dois mudaria o controlador de referência (o trote do MuJoCo), que é o que está sendo
  reproduzido;
- o desvio é justamente um dos resultados a medir. Os CSVs têm a pose completa, e o resumo separa
  "frente" (no rumo inicial) de "lado" e o giro.

Consequência: "andar 2 m" e "girar 90°" valem como o movimento **calibrado no MuJoCo**; na Unity a
mesma rodada dá 2,39 m para a frente (2,43 m de distância) com 28° de desvio, e 119° de giro.

## A diferença de ~0,2 m do MuJoCo sozinho x no `test_vr.sh`

Explicada: no `test_vr.sh` o comando de andar dura **9 s, não 8 s**. O log do MuJoCo da última
rodada mostra `/cmd_vel vx=0.500` às 797,75 s e `vx=0.000` às 806,73 s (8,98 s), no mesmo instante
do `/go2/sit: deitar`. O teste (`Go2VR`) solta Left Shift + W em t = 14 s, mas o XR Device
Simulator mantém o último valor do stick quando o Left Shift é solto; o zero só sai em t = 15 s,
quando o teste aperta Left Shift + B. No MuJoCo sozinho (o mesmo trote, v = 1), 8 s dão 1,298 m e
9 s dão **1,485 m**, o mesmo do `test_vr.sh` (1,46 a 1,49 m). Os dois simuladores recebem o mesmo
`/cmd_vel` de 9 s, então a comparação de `docs/velocidade.md` continua valendo. O teste da VR não foi
mudado (fora do escopo); os experimentos não usam o XR Device Simulator: os comandos saem do
`experiment_runner`, pelo relógio do sistema, e duram o que o arquivo diz.

## Limitações

- Malha aberta: o trote é o do MuJoCo, sem realimentação de rumo ou de posição. Com os mesmos
  comandos, a pose final depende muito do atrito efetivo dos pés (ver `docs/velocidade.md`).
- Os comandos são tocados pelo relógio do sistema, e o MuJoCo e a Unity os recebem por DDS / pela
  ponte TCP com atrasos de poucos ms que variam a cada rodada; daí a variação pequena entre rodadas
  do MuJoCo, que é determinístico com o mesmo comando.
- O "girar" é em arco curto (0,25 m/s junto com 1,0 rad/s), não no lugar (ver Protocolo).
- A espera antes de `t = 0` é a mesma nos dois: 5 s depois do primeiro estado recebido. Na Unity, o
  primeiro estado sai logo depois do primeiro `/joint_commands` (o robô mistura para a pose de pé em
  1 s), enquanto o MuJoCo já está de pé desde o seu próprio início; nos dois o robô está assentado
  antes dos comandos.
