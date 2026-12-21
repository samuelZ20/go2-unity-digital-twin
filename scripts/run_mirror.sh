#!/usr/bin/env bash
# Modo Mirror, Parte A: sobe o ROS-TCP-Endpoint (127.0.0.1:10000) e o MuJoCo com o Go2
# trotando, publicando /joint_states, /odom e /joint_commands a 50 Hz. Ctrl+C encerra tudo.
#
# Uso: scripts/run_mirror.sh [--viewer] [--no-endpoint] [-- <args extras do simulador>]
#   --viewer       abre o viewer do MuJoCo (não use com a Unity aberta: ~5 GB de RAM)
#   --no-endpoint  só o simulador (útil para testar com ros2 topic)
#   exemplo: scripts/run_mirror.sh -- --steer 0 --gait trot
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ROS_DISTRO_DIR="${ROS_DISTRO_DIR:-/opt/ros/lyrical}"
VENV="${GO2_ROS_VENV:-$HOME/venvs/go2-ros}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
# Descoberta DDS só na própria máquina, para não misturar com nós ROS 2 da rede.
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
ROS_IP="${ROS_IP:-127.0.0.1}"
ROS_TCP_PORT="${ROS_TCP_PORT:-10000}"

VIEWER=()
START_ENDPOINT=1
SIM_ARGS=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --viewer) VIEWER=(--viewer); shift ;;
    --no-endpoint) START_ENDPOINT=0; shift ;;
    --) shift; SIM_ARGS=("$@"); break ;;
    -h|--help) sed -n '2,9p' "$0"; exit 0 ;;
    *) echo "opção desconhecida: $1" >&2; exit 2 ;;
  esac
done

[[ -x "$VENV/bin/python" ]] || { echo "venv $VENV não existe: rode scripts/setup_mirror.sh" >&2; exit 1; }
[[ -f "$REPO/ros2_ws/install/setup.bash" ]] || { echo "ros2_ws não compilado: rode scripts/setup_mirror.sh" >&2; exit 1; }

set +u  # os setup.bash do ROS usam variáveis não definidas
source "$ROS_DISTRO_DIR/setup.bash"
source "$REPO/ros2_ws/install/setup.bash"
set -u

# Cada filho roda no próprio grupo de processos (setsid), para o cleanup matar também os
# netos (o ros2 launch sobe o default_server_endpoint como outro processo).
PIDS=()
alive() { local p; for p in "${PIDS[@]}"; do kill -0 -- "-$p" 2>/dev/null && return 0; done; return 1; }
signal_all() { local p; for p in "${PIDS[@]}"; do kill "-$1" -- "-$p" 2>/dev/null || true; done; }
cleanup() {
  trap - INT TERM HUP EXIT
  [[ ${#PIDS[@]} -eq 0 ]] && return
  echo ">> encerrando grupos: ${PIDS[*]}"
  signal_all INT
  for _ in $(seq 50); do alive || break; sleep 0.1; done
  if alive; then signal_all TERM; sleep 1; fi
  if alive; then signal_all KILL; fi
  wait 2>/dev/null || true
}
trap cleanup INT TERM HUP EXIT

echo ">> ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
if [[ $START_ENDPOINT -eq 1 ]]; then
  echo ">> ROS-TCP-Endpoint em $ROS_IP:$ROS_TCP_PORT"
  setsid ros2 launch go2_bridge endpoint.launch.py ros_ip:="$ROS_IP" ros_tcp_port:="$ROS_TCP_PORT" &
  PIDS+=($!)
fi

echo ">> MuJoCo (Go2) ${VIEWER[*]:-headless}"
cd "$REPO/sim/simulate_python"
setsid "$VENV/bin/python" unitree_mujoco_ros2.py "${VIEWER[@]}" "${SIM_ARGS[@]}" &
PIDS+=($!)

# Sai quando qualquer um dos processos terminar (ou no Ctrl+C, pelo trap).
# Obs.: se o script for lançado em segundo plano por outro shell não interativo, o bash herda
# o SIGINT ignorado e o trap de INT não vale; nesse caso encerre com SIGTERM.
wait -n "${PIDS[@]}"
