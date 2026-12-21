#!/usr/bin/env python3
"""Diagnóstico do trote de teleoperação no MuJoCo, sem ROS nem Unity (docs/velocidade.md).

Roda o TrotGait em modo teleop com v = 1 (= /cmd_vel 0,5 com --max-vx 0.5) por 8 s e mede o
avanço em x de quando o comando liga até quando desliga (T_OFF) e até 1 s depois (T_END, inclui a
desaceleração), e o percentil 99 da altura dos pés nos últimos 6 s com o comando ligado.
Variantes isolam o que muda entre MuJoCo e Unity:

    hold   alvo do PD só muda a cada N passos (4 x 0,005 s = 50 Hz, como o /joint_commands na Unity)
    delay  alvo atrasado K passos
    mu     atrito de deslizamento dos pés (os geoms com priority 1; o MJCF dá 0,4)
    dt     passo de física

    ~/venvs/go2-ros/bin/python scripts/diag_gait_friction.py
"""

import collections
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "sim" / "simulate_python"))
import unitree_mujoco_ros2 as sim  # noqa: E402
from go2_gait import LEGS, TrotGait  # noqa: E402

T_ON, T_OFF, T_END = 5.0, 13.0, 14.0
FOOT_RADIUS = 0.022  # go2.xml, classe foot


def run(hold: int = 1, delay: int = 0, mu: float | None = None, dt: float = 0.005,
        kp: float = 60.0) -> tuple[float, float, float, float]:
    model = sim.load_model(dt)
    if mu is not None:
        for g in range(model.ngeom):
            if model.geom_priority[g] == 1:
                model.geom_friction[g, 0] = mu
    data = mujoco.MjData(model)
    sim.reset_to_home(model, data)  # o mesmo reset do simulador
    gait = TrotGait(model, mode="teleop", kp=kp)

    apply_pd = gait.apply_pd
    queue = collections.deque()
    state = {"held": None, "n": 0}

    def pd(d, targets, kp_, kd_):
        queue.append(dict(targets))
        while len(queue) > delay + 1:
            queue.popleft()
        if state["held"] is None or state["n"] % hold == 0:
            state["held"] = queue[0]
        state["n"] += 1
        apply_pd(d, state["held"], kp_, kd_)

    gait.apply_pd = pd
    feet = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, leg) for leg in LEGS]
    if min(feet) < 0:
        raise RuntimeError(f"geom de pé ausente no MJCF: {dict(zip(LEGS, feet))}")
    heights = {leg: [] for leg in LEGS}
    p0 = p1 = None
    for i in range(int(round(T_END / dt))):
        t = i * dt
        gait.set_command(1.0 if T_ON <= t < T_OFF else 0.0, 0.0)
        gait.compute(t, model, data)
        mujoco.mj_step(model, data)
        if p0 is None and t >= T_ON:
            p0 = data.qpos[:2].copy()
        if p1 is None and t >= T_OFF:
            p1 = data.qpos[:2].copy()
        if T_ON + 2.0 <= t < T_OFF:
            for leg, g in zip(LEGS, feet):
                heights[leg].append(data.geom_xpos[g][2] - FOOT_RADIUS)
    p_end = data.qpos[:2].copy()
    clearance = float(np.mean([np.percentile(heights[leg], 99) for leg in LEGS]))
    return float(p1[0] - p0[0]), float(p_end[0] - p0[0]), float(p1[1] - p0[1]), clearance


def main() -> int:
    variants = [
        ("original (alvo a 200 Hz)", {}),
        ("alvo segurado a 50 Hz", {"hold": 4}),
        ("alvo atrasado 40 ms", {"delay": 8}),
        ("passo de física 0,002 s", {"dt": 0.002}),
        ("atrito do pé 0,6 (50 Hz)", {"mu": 0.6, "hold": 4}),
        ("atrito do pé 1,0 (50 Hz)", {"mu": 1.0, "hold": 4}),
        ("kp 100 (50 Hz)", {"kp": 100.0, "hold": 4}),
    ]
    print(f"{'variante':32s} {'x T_OFF':>8s} {'x T_END':>8s} {'y':>7s} {'pé p99':>7s}")
    for name, kw in variants:
        dx, dx_end, dy, c = run(**kw)
        print(f"{name:32s} {dx:7.3f}m {dx_end:7.3f}m {dy:6.3f}m {c * 100:5.1f}cm")
    return 0


if __name__ == "__main__":
    sys.exit(main())
