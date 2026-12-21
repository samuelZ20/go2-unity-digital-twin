"""Teste de degrau de uma junta do Go2 no MuJoCo, com a base fixa (robô suspenso).

Serve de referência para calibrar a física da Unity (modo Sim): o mesmo degrau, com o mesmo
PD do trote (kp, kd de go2_gait.TrotGait) e o mesmo passo de física, é repetido lá e as curvas
são comparadas por scripts/compare_step.py.

Montagem:
- cópia do modelo (MjSpec) sem o freejoint do base_link: o tronco fica soldado ao mundo a
  BASE_HEIGHT m de altura, alto o bastante para os pés nunca tocarem o chão;
- os keyframes são removidos (o "home" tem 19 qpos e o modelo fixo tem 12);
- todas as juntas começam paradas na pose nominal do trote (pé sob o quadril, corpo a 0,30 m:
  hip = 0, thigh/calf = leg_ik(0, -0,30)) e o PD segura essa pose;
- em t = t_pre o alvo da junta escolhida vira pose_nominal + amplitude (as outras continuam);
- grava uma linha por passo de física: t [s], target [rad], position [rad] (qpos antes do passo
  seguinte; a linha k tem o alvo usado entre t_k e t_k + dt).

Uso (a partir de sim/simulate_python):
  python unitree_mujoco_ros2.py --step-test FL_thigh_joint 0.3 [--step-out ../../logs/step_mujoco.csv]
"""

import csv
import json
import math
import os

import mujoco
import numpy as np

import config
from go2_gait import LEGS, TrotGait

BASE_HEIGHT = 0.8  # m; perna esticada tem 0,213 + 0,213 + 0,022 = 0,448 m


def load_fixed_base_model(timestep: float) -> mujoco.MjModel:
    spec = mujoco.MjSpec.from_file(config.ROBOT_SCENE)
    if config.FLAT_GROUND:
        for geom in list(spec.worldbody.geoms):
            if geom.name != "floor":
                spec.delete(geom)
    base = spec.body(config.MJCF_BASE_BODY)
    if base is None:
        raise RuntimeError(f"Corpo '{config.MJCF_BASE_BODY}' não existe no MJCF")
    free = [j for j in base.joints if j.type == mujoco.mjtJoint.mjJNT_FREE]
    if not free:
        raise RuntimeError(f"Corpo '{config.MJCF_BASE_BODY}' não tem freejoint")
    for j in free:
        spec.delete(j)
    for key in list(spec.keys):
        spec.delete(key)
    base.pos = [0.0, 0.0, BASE_HEIGHT]
    model = spec.compile()
    model.opt.timestep = timestep
    return model


def step_metrics(t: np.ndarray, target: np.ndarray, pos: np.ndarray, t_step: float) -> dict:
    """Valor final, overshoot e tempo de subida 10-90 % (interpolação linear)."""
    i0 = int(np.searchsorted(t, t_step - 1e-9))
    y0 = float(pos[i0])
    tail = t >= t[-1] - 0.1
    y_final = float(np.mean(pos[tail]))
    amp = y_final - y0
    after_t = t[i0:]
    after_y = pos[i0:]
    out = {
        "y0": y0,
        "target_final": float(target[-1]),
        "y_final": y_final,
        "steady_state_error": float(target[-1] - y_final),
    }
    if abs(amp) < 1e-9:
        return out
    norm = (after_y - y0) / amp
    out["overshoot_pct"] = float(max(0.0, (np.max(norm) - 1.0) * 100.0))
    out["peak"] = float(after_y[np.argmax(norm)])
    out["t_peak"] = float(after_t[np.argmax(norm)] - t_step)

    def crossing(level: float) -> float:
        k = int(np.argmax(norm >= level))
        if norm[k] < level:
            return math.nan
        if k == 0:
            return float(after_t[0])
        ta, tb, ya, yb = after_t[k - 1], after_t[k], norm[k - 1], norm[k]
        return float(ta + (level - ya) * (tb - ta) / (yb - ya))

    t10, t90 = crossing(0.1), crossing(0.9)
    out["t10"] = t10 - t_step
    out["t90"] = t90 - t_step
    out["rise_time_10_90"] = t90 - t10
    # Acomodação em 2 % da variação.
    outside = np.nonzero(np.abs(norm - 1.0) > 0.02)[0]
    out["settling_time_2pct"] = (
        float(after_t[outside[-1] + 1] - t_step) if len(outside) and outside[-1] + 1 < len(after_t)
        else (0.0 if not len(outside) else math.nan)
    )
    return out


def run_step_test(joint: str, amplitude: float, out_csv: str, timestep: float,
                  t_pre: float = 0.2, t_post: float = 1.0) -> dict:
    if joint not in config.URDF_JOINT_NAMES:
        raise SystemExit(f"junta '{joint}' inválida; use uma de: {', '.join(config.URDF_JOINT_NAMES)}")
    mjcf_joint = config.URDF_TO_MJCF_JOINT[joint]
    leg, part, _ = mjcf_joint.split("_")
    key_step = (leg, part)

    model = load_fixed_base_model(timestep)
    data = mujoco.MjData(model)
    gait = TrotGait(model)  # só para os índices, a pose nominal e o kp/kd do trote
    kp, kd = gait.kp, gait.kd

    nominal = {}
    for lg in LEGS:
        pose = (0.0, gait.nominal[0], gait.nominal[1])
        for i, pt in enumerate(("hip", "thigh", "calf")):
            nominal[(lg, pt)] = float(pose[i])
    mujoco.mj_resetData(model, data)
    for k, q in nominal.items():
        data.qpos[gait.qadr[k]] = q
    mujoco.mj_forward(model, data)

    jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, mjcf_joint)
    lo, hi = model.jnt_range[jid]
    q0 = nominal[key_step]
    q_step = q0 + amplitude
    if not (lo <= q_step <= hi):
        print(f"AVISO: alvo {q_step:.4f} rad fora do limite [{lo:.4f}, {hi:.4f}] de {joint}")

    n_steps = int(round((t_pre + t_post) / timestep))
    qadr = gait.qadr[key_step]
    rows = []
    targets = dict(nominal)
    for _ in range(n_steps):
        t = data.time
        targets[key_step] = q_step if t >= t_pre - 1e-9 else q0
        rows.append((t, targets[key_step], float(data.qpos[qadr])))
        gait.apply_pd(data, targets, kp, kd)
        mujoco.mj_step(model, data)
    rows.append((data.time, targets[key_step], float(data.qpos[qadr])))

    os.makedirs(os.path.dirname(os.path.abspath(out_csv)), exist_ok=True)
    with open(out_csv, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "target", "position"])
        for t, tg, q in rows:
            w.writerow([f"{t:.6f}", f"{tg:.6f}", f"{q:.6f}"])

    arr = np.array(rows)
    metrics = step_metrics(arr[:, 0], arr[:, 1], arr[:, 2], t_pre)
    meta = {
        "joint": joint,
        "amplitude_rad": amplitude,
        "q_nominal_rad": q0,
        "q_target_after_step_rad": q_step,
        "t_step_s": t_pre,
        "duration_s": t_pre + t_post,
        "timestep_s": timestep,
        "integrator": "Euler (padrão do MuJoCo; não definido no go2.xml)",
        "kp": kp,
        "kd": kd,
        "control_law": "tau = kp (q_des - q) + kd (0 - dq), saturado no ctrlrange",
        "base": f"fixa (freejoint removido), base_link a {BASE_HEIGHT} m",
        "nominal_pose_rad": {f"{lg}_{pt}_joint": q for (lg, pt), q in nominal.items()},
        "csv": os.path.basename(out_csv),
        "csv_columns": "t [s], target [rad], position [rad]; uma linha por passo de física",
        "metrics": metrics,
        "mujoco_version": mujoco.__version__,
    }
    meta_path = os.path.splitext(out_csv)[0] + "_meta.json"
    with open(meta_path, "w") as f:
        json.dump(meta, f, indent=2, ensure_ascii=False)
    return meta
