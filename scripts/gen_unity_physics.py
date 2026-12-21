#!/usr/bin/env python3
"""Gera o JSON de física que a Unity lê no modo Sim.

Fonte única de verdade: config/go2_physics.yaml (valores do MJCF + seção unity_tuning) e
logs/step_mujoco_meta.json (parâmetros do teste de degrau do MuJoCo). A Unity não tem parser de
YAML, então este script escreve Go2DigitalTwin/Assets/StreamingAssets/go2_physics.json com os
campos que o SimController (Assets/Scripts/Sim/SimPhysicsConfig.cs) espera. Não edite o JSON à
mão: edite o YAML e rode de novo

    python3 scripts/gen_unity_physics.py

O JSON guarda o SHA-256 do YAML; o Go2Sim.VerifySimBatch acusa um JSON desatualizado.
"""

import hashlib
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parent.parent
YAML_PATH = REPO / "config" / "go2_physics.yaml"
META_PATH = REPO / "logs" / "step_mujoco_meta.json"
URDF_PATH = REPO / "Go2DigitalTwin/Assets/URDF/go2_description/urdf/go2_description.urdf"
OUT_PATH = REPO / "Go2DigitalTwin/Assets/StreamingAssets/go2_physics.json"


def material(d: dict) -> dict:
    return {
        "static_friction": float(d["static_friction"]),
        "dynamic_friction": float(d["dynamic_friction"]),
        "bounciness": float(d.get("bounciness", 0.0)),
        "friction_combine": str(d["friction_combine"]),
    }


def links_without_inertial(urdf: Path) -> list[str]:
    """Links do URDF sem <inertial>: o URDF Importer dá a eles 1 kg e inércia 1."""
    root = ET.parse(urdf).getroot()
    return sorted(l.get("name") for l in root.findall("link") if l.find("inertial") is None)


def main() -> int:
    raw = YAML_PATH.read_bytes()
    cfg = yaml.safe_load(raw)
    ut = cfg["unity_tuning"]
    j = cfg["joints"]
    tl = cfg["torque_limits"]
    gait = cfg["gait_pd"]

    out = {
        "_comment": "GERADO por scripts/gen_unity_physics.py a partir de config/go2_physics.yaml; não edite.",
        "source": "config/go2_physics.yaml",
        "source_sha256": hashlib.sha256(raw).hexdigest(),
        # Do MJCF (SI)
        "torque_hip": float(tl["hip"]),
        "torque_thigh": float(tl["thigh"]),
        "torque_calf": float(tl["calf"]),
        "joint_damping": float(j["damping"]),
        "joint_armature": float(j["armature"]),
        "joint_frictionloss": float(j["frictionloss"]),
        "kp_default": float(gait["kp"]),
        "kd_default": float(gait["kd"]),
        # Ajuste da Unity
        "fixed_timestep": float(ut["fixed_timestep"]),
        "solver_iterations": int(ut["solver_iterations"]),
        "solver_velocity_iterations": int(ut["solver_velocity_iterations"]),
        "stiffness_scale": float(ut["stiffness_scale"]),
        "add_joint_damping_to_drive": bool(ut["add_joint_damping_to_drive"]),
        "armature_scale_hip": float(ut["armature_scale"]["hip"]),
        "armature_scale_thigh": float(ut["armature_scale"]["thigh"]),
        "armature_scale_calf": float(ut["armature_scale"]["calf"]),
        "joint_friction": float(ut["joint_friction"]),
        "frictionloss_emulation": bool(ut["frictionloss_emulation"]),
        "frictionloss_velocity_eps": float(ut["frictionloss_velocity_eps"]),
        "body_linear_damping": float(ut["body_linear_damping"]),
        "body_angular_damping": float(ut["body_angular_damping"]),
        "massless_link_mass": float(ut["massless_link_mass"]),
        "massless_link_inertia": float(ut["massless_link_inertia"]),
        "massless_links": links_without_inertial(URDF_PATH),
        "foot_material": material(ut["foot_material"]),
        "floor_material": material(ut["floor_material"]),
        "robot_material": material(ut["robot_material"]),
        "command_mode": str(ut["command_mode"]),
        "min_body_height": float(ut["min_body_height"]),
        "max_tilt_deg": float(ut["max_tilt_deg"]),
    }

    meta = json.loads(META_PATH.read_text())
    pose = meta["nominal_pose_rad"]
    out["step_test"] = {
        "source": "logs/step_mujoco_meta.json",
        "joint": meta["joint"],
        "amplitude_rad": float(meta["amplitude_rad"]),
        "t_step_s": float(meta["t_step_s"]),
        "duration_s": float(meta["duration_s"]),
        "kp": float(meta["kp"]),
        "kd": float(meta["kd"]),
        "base_height_m": 0.8,  # meta["base"]: "fixa (freejoint removido), base_link a 0.8 m"
        "joint_names": list(pose.keys()),
        "nominal_rad": [float(v) for v in pose.values()],
    }
    if "0.8 m" not in meta.get("base", ""):
        print(f"AVISO: base do meta = {meta.get('base')!r}; confira base_height_m", file=sys.stderr)

    OUT_PATH.parent.mkdir(parents=True, exist_ok=True)
    OUT_PATH.write_text(json.dumps(out, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"{OUT_PATH.relative_to(REPO)} gerado ({len(out['massless_links'])} links sem <inertial>)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
