#!/usr/bin/env bash
# Prepara a Parte A do modo Mirror (uma vez só):
#  1. venv Python 3.14 (o mesmo do ROS 2 Lyrical) com --system-site-packages, para enxergar
#     o rclpy de /opt/ros/lyrical, mais o MuJoCo e o matplotlib do PyPI;
#  2. clona o ROS-TCP-Endpoint (branch main-ros2) em ros2_ws/src, se faltar;
#  3. compila o ros2_ws com colcon.
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ROS_DISTRO_DIR="${ROS_DISTRO_DIR:-/opt/ros/lyrical}"
VENV="${GO2_ROS_VENV:-$HOME/venvs/go2-ros}"
MUJOCO_VERSION="${MUJOCO_VERSION:-4.2.0}"

if [[ ! -d "$VENV" ]]; then
  echo ">> criando venv $VENV (python3 do sistema + site-packages do sistema)"
  /usr/bin/python3 -m venv --system-site-packages "$VENV"
fi
"$VENV/bin/pip" install -q "mujoco==${MUJOCO_VERSION}" matplotlib   # matplotlib: scripts/compare_step.py

ENDPOINT_DIR="$REPO/ros2_ws/src/ROS-TCP-Endpoint"
if [[ ! -d "$ENDPOINT_DIR" ]]; then
  echo ">> clonando ROS-TCP-Endpoint (main-ros2)"
  git clone -b main-ros2 https://github.com/Unity-Technologies/ROS-TCP-Endpoint.git "$ENDPOINT_DIR"
fi

set +u  # os setup.bash do ROS usam variáveis não definidas
source "$ROS_DISTRO_DIR/setup.bash"
set -u
cd "$REPO/ros2_ws"
colcon build --symlink-install
echo ">> pronto. Rode: scripts/run_mirror.sh"
