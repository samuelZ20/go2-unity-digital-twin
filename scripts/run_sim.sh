#!/usr/bin/env bash
# Modo Sim: regenera o JSON de física da Unity a partir do config/go2_physics.yaml e sobe o
# ROS-TCP-Endpoint (127.0.0.1:10000) + o MuJoCo headless com o trote embutido, que publica
# /joint_commands (e /joint_states, /odom) a 50 Hz. A Unity, na cena Sim, segue os comandos.
# Ctrl+C (ou SIGTERM) encerra tudo.
#
# Uso: scripts/run_sim.sh [opções do run_mirror.sh]   (ex.: scripts/run_sim.sh -- --steer 0)
# Não use --viewer com a Unity aberta (~5 GB de RAM).
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
VENV="${GO2_ROS_VENV:-$HOME/venvs/go2-ros}"
[[ -x "$VENV/bin/python" ]] || { echo "venv $VENV não existe: rode scripts/setup_mirror.sh" >&2; exit 1; }

"$VENV/bin/python" "$REPO/scripts/gen_unity_physics.py"
exec "$REPO/scripts/run_mirror.sh" "$@"
