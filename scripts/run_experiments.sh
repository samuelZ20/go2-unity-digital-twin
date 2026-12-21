#!/usr/bin/env bash
# Experimentos da etapa 6 (docs/experimentos.md): andar, girar e sentar/levantar, N repetições, no
# MuJoCo e na Unity (modo Sim), com os mesmos arquivos de comandos (experiments/commands/*.csv).
# Grava logs/experiments/{mujoco,unity}/{andar,girar,sentar}_rep{1..N}.csv e o resumo
# (logs/experiments/resumo.csv e resumo.md).
#
# Uso: scripts/run_experiments.sh [--sims "mujoco unity"] [--moves "andar girar sentar"] [--reps 5]
#
# Um simulador por vez, nunca os dois juntos (RAM): primeiro todas as rodadas do MuJoCo, depois as
# da Unity. Cada rodada sobe tudo do zero (o robô começa na mesma pose) e derruba no fim.
#   mujoco: MuJoCo headless em teleop (sem endpoint); gravador lê /odom e /joint_states.
#   unity:  endpoint + MuJoCo headless em teleop (ele é o controlador de trote: publica o
#           /joint_commands que a Unity segue) + Unity -batchmode -nographics
#           (Go2Experiments.RunBatch); gravador lê /unity/odom e /unity/joint_states.
# Em ambos, o go2_bridge/experiment_runner toca o arquivo de comandos em /cmd_vel e /go2/sit e grava o
# CSV a 50 Hz. Saídas dos processos em $OUT (padrão /tmp/go2_exp).
set -uo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SIMS="mujoco unity"; MOVES="andar girar sentar"; REPS=5
while [[ $# -gt 0 ]]; do
  case "$1" in
    --sims) SIMS="$2"; shift 2 ;;
    --moves) MOVES="$2"; shift 2 ;;
    --reps) REPS="$2"; shift 2 ;;
    -h|--help) sed -n '2,17p' "$0"; exit 0 ;;
    *) echo "opção desconhecida: $1" >&2; exit 2 ;;
  esac
done
for s in $SIMS; do [[ $s == mujoco || $s == unity ]] || { echo "simulador inválido: $s" >&2; exit 2; }; done
for m in $MOVES; do [[ -f "$REPO/experiments/commands/$m.csv" ]] || { echo "sem experiments/commands/$m.csv" >&2; exit 2; }; done
[[ $REPS =~ ^[1-9][0-9]*$ ]] || { echo "--reps precisa ser inteiro >= 1" >&2; exit 2; }

set +u
source /opt/ros/lyrical/setup.bash; source "$REPO/ros2_ws/install/setup.bash"
set -u
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=0
UNITY="${UNITY_EDITOR:-$HOME/Unity/Hub/Editor/2022.3.62f3/Editor/Unity}"
O="${OUT:-/tmp/go2_exp}"; mkdir -p "$O"
LOGDIR="$REPO/logs/experiments"

busy() { pgrep -f "unitree_mujoco_ros2.py|default_server_endpoint|Unity.*-projectPath.*Go2DigitalTwin" >/dev/null; }
if busy; then echo "já há MuJoCo, ROS-TCP-Endpoint ou Unity do projeto rodando; encerre antes" >&2; exit 2; fi

SIM=; UN=; RUN=
stop_all() {
  if [[ -n $RUN ]]; then kill -TERM -- -"$RUN" 2>/dev/null; sleep 0.5; kill -KILL -- -"$RUN" 2>/dev/null; RUN=; fi
  if [[ -n $UN ]]; then
    kill -TERM -- -"$UN" 2>/dev/null
    for _ in $(seq 100); do kill -0 -- -"$UN" 2>/dev/null || break; sleep 0.1; done
    kill -KILL -- -"$UN" 2>/dev/null; UN=
  fi
  if [[ -n $SIM ]]; then
    kill -TERM -- -"$SIM" 2>/dev/null
    for _ in $(seq 100); do kill -0 -- -"$SIM" 2>/dev/null || break; sleep 0.1; done
    kill -KILL -- -"$SIM" 2>/dev/null; SIM=
  fi
  pkill -f "unitree_mujoco_ros2.py --gait teleop" 2>/dev/null
  # Espera tudo sair antes da próxima rodada (um MuJoCo velho publicando embaralharia a Unity).
  for _ in $(seq 150); do busy || break; sleep 0.2; done
  if busy; then echo "processos da rodada anterior não saíram" >&2; return 1; fi
  return 0
}
trap stop_all EXIT
trap 'exit 130' INT TERM

FAILS=0
run_rep() {  # sim movimento rep
  local sim=$1 mov=$2 rep=$3 tag="$1_$2_rep$3" rc
  local csv="$LOGDIR/$sim/${mov}_rep$rep.csv"
  mkdir -p "$LOGDIR/$sim"
  echo ">> $tag"
  if [[ $sim == mujoco ]]; then
    setsid "$REPO/scripts/run_sim.sh" --no-endpoint -- --gait teleop > "$O/$tag.sim.log" 2>&1 & SIM=$!
    # Em segundo plano (grupo próprio) + wait: um SIGTERM/SIGINT de fora interrompe a espera na
    # hora, e o stop_all derruba o gravador junto.
    setsid ros2 run go2_bridge experiment_runner --commands "$REPO/experiments/commands/$mov.csv" \
      --source mujoco --out "$csv" > "$O/$tag.runner.log" 2>&1 & RUN=$!
    wait "$RUN"; rc=$?; RUN=
  else
    local stopf="$O/$tag.stop"; rm -f "$stopf"
    setsid "$REPO/scripts/run_sim.sh" -- --gait teleop > "$O/$tag.sim.log" 2>&1 & SIM=$!
    sleep 5
    setsid env LD_LIBRARY_PATH="$HOME/.local/lib/unity-compat${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
      "$UNITY" -batchmode -nographics -projectPath "$REPO/Go2DigitalTwin" -logFile "$O/$tag.unity.log" \
      -executeMethod Go2Experiments.RunBatch -stopFile "$stopf" -maxSeconds 300 & UN=$!
    setsid ros2 run go2_bridge experiment_runner --commands "$REPO/experiments/commands/$mov.csv" \
      --source unity --out "$csv" --wait-timeout 240 > "$O/$tag.runner.log" 2>&1 & RUN=$!
    wait "$RUN"; rc=$?; RUN=
    touch "$stopf"
    for _ in $(seq 600); do kill -0 "$UN" 2>/dev/null || break; sleep 0.1; done
    if kill -0 "$UN" 2>/dev/null; then echo "   a Unity não saiu em 60 s" >&2; rc=1
    else wait "$UN"; local urc=$?; [[ $urc -eq 0 ]] || { echo "   Unity saiu com $urc (veja $O/$tag.unity.log)" >&2; rc=1; }
    fi  # o UN fica: o stop_all ainda manda TERM ao grupo (AssetImportWorker etc.)
  fi
  grep -h "amostras" "$O/$tag.runner.log" | sed 's/^.*\] /   /'
  stop_all || rc=1
  if [[ $rc -ne 0 ]]; then echo "   FALHOU (rc=$rc; veja $O/$tag.*.log)" >&2; FAILS=$((FAILS + 1)); fi
}

for sim in $SIMS; do
  for mov in $MOVES; do
    # Apaga as rodadas antigas deste movimento, para o resumo não misturar rodadas de outra execução.
    rm -f "$LOGDIR/$sim/${mov}"_rep*.csv
    for rep in $(seq "$REPS"); do run_rep "$sim" "$mov" "$rep"; done
  done
done

python3 "$REPO/scripts/summarize_experiments.py" --dir "$LOGDIR" || FAILS=$((FAILS + 1))
echo ">> rodadas com falha: $FAILS"
[[ $FAILS -eq 0 ]]
