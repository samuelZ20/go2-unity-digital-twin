"""Configuração do simulador MuJoCo do Go2 com publicação ROS 2 (modo Mirror).

Fork de ``unitree_mujoco/simulate_python/config.py`` (BSD-3-Clause, Copyright (c) 2016-2024
HangZhou YuShu TECHNOLOGY CO.,LTD. ("Unitree Robotics"); ver THIRD_PARTY_NOTICES.md). O modelo continua vindo do
repositório ``unitree_mujoco`` (variável ``UNITREE_MUJOCO_DIR``, padrão ``~/unitree_mujoco``).
"""

import os

UNITREE_MUJOCO_DIR = os.path.expanduser(
    os.environ.get("UNITREE_MUJOCO_DIR", "~/unitree_mujoco")
)
ROBOT = "go2"
ROBOT_SCENE = os.path.join(UNITREE_MUJOCO_DIR, "unitree_robots", ROBOT, "scene.xml")

# Remove os degraus/caixas da cena original (ficam em x = 1,2 m em diante e travam a marcha).
FLAT_GROUND = True

SIMULATE_DT = 0.005  # mesmo passo do simulate_python original
VIEWER_DT = 0.02  # 50 fps no viewer (só com --viewer)

# Publicação ROS 2
PUBLISH_HZ = 50.0
ODOM_FRAME = "odom"
BASE_FRAME = "base"  # link raiz do URDF go2_description
PUBLISH_TF = True  # odom -> base em /tf (útil no RViz; a Unity usa /odom)

# Nomes das 12 juntas no URDF (go2_description), na ordem publicada em /joint_states.
URDF_JOINT_NAMES = [
    "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
    "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
    "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
    "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
]

# Tradução URDF -> MJCF. No go2.xml do unitree_mujoco os nomes já são iguais aos do URDF
# (conferido em 2026-12); se um modelo futuro mudar, ajuste só este dicionário.
URDF_TO_MJCF_JOINT = {name: name for name in URDF_JOINT_NAMES}

# Corpo da base no MJCF (tem o freejoint).
MJCF_BASE_BODY = "base_link"
