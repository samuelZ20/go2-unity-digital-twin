"""Controlador mínimo de marcha (trote em malha aberta) para o Go2 no MuJoCo.

Não há controlador de caminhada pronto no unitree_mujoco (o exemplo
``example/python/stand_go2.py`` só levanta e abaixa). Este módulo gera:

1. levantar: interpola da pose inicial até a pose em pé do stand_go2.py;
2. ficar em pé um instante;
3. trote: pares diagonais (FL+RR e FR+RL) defasados de meio ciclo; cada pé segue uma
   trajetória no plano sagital (fase de apoio reta para trás, fase de voo em arco) e os
   ângulos de coxa/joelho saem de uma IK analítica de 2 elos (l1 = l2 = 0,213 m).

O torque segue a mesma lei do ``LowCmdHandler`` do unitree_sdk2py_bridge:
``tau = kp * (q_des - q) + kd * (dq_des - dq)``, aplicada em ``mjData.ctrl``. Os atuadores
são resolvidos pelo nome da junta (no go2.xml a ordem é FR, FL, RR, RL, diferente do qpos).

Com ``steer`` != 0 os passos de um lado ficam maiores que os do outro e o robô anda em
curva, o que também faz o yaw variar (bom para validar o quaternion no espelho).

Modo ``teleop`` (teleoperação pela VR, /cmd_vel e /go2/sit): depois de levantar, o trote usa
o comando recebido em vez de amplitude e curva fixas. ``set_command(v, w)`` recebe v e w
normalizados em [-1, 1] (frente/trás e giro anti-horário). O passo de cada lado é
``step_length * (v -/+ TURN_GAIN * w)`` (esquerdo/direito) e a altura do passo cresce com
max(|v|, |w|); com v = w = 0 o robô fica parado em pé na pose nominal. O comando passa por um
limitador de taxa (CMD_RATE por segundo) para não dar tranco. ``set_sit(True)`` leva as juntas
em SIT_BLEND_S segundos para a pose deitada do stand_go2.py (corpo no chão) e ignora o
movimento; ``set_sit(False)`` volta para a pose nominal e o trote retoma.
"""

import math

import mujoco
import numpy as np

LEGS = ("FL", "FR", "RL", "RR")
L_THIGH = 0.213
L_CALF = 0.213

# Pose em pé (rad) de example/python/stand_go2.py, por perna: hip, thigh, calf.
STAND_POSE = {
    "FL": (0.0, 0.608813, -1.21763),
    "FR": (0.0, 0.608813, -1.21763),
    "RL": (0.0, 0.608813, -1.21763),
    "RR": (0.0, 0.608813, -1.21763),
}

# Pose deitada (rad) de example/python/stand_go2.py (stand_down), por perna: hip, thigh, calf.
SIT_POSE = (0.0, 1.36, -2.65)
SIT_BLEND_S = 1.5
TURN_GAIN = 0.5
CMD_RATE = 2.0  # variação máxima do comando normalizado, por segundo


def leg_ik(x: float, z: float) -> tuple[float, float]:
    """Pé em (x para a frente, z para cima) no frame da coxa -> (thigh, calf) em rad.

    Convenção do Go2: thigh positivo leva o pé para trás; calf é negativo (joelho para trás).
    """
    d = math.hypot(x, z)
    d = min(max(d, 0.05), 0.98 * (L_THIGH + L_CALF))
    cos_knee = (d * d - L_THIGH**2 - L_CALF**2) / (2.0 * L_THIGH * L_CALF)
    calf = -math.acos(max(-1.0, min(1.0, cos_knee)))
    phi = math.atan2(-x, -z)  # ângulo do pé em relação à vertical
    alpha = math.atan2(L_CALF * math.sin(-calf), L_THIGH + L_CALF * math.cos(-calf))
    thigh = phi + alpha
    return thigh, calf


class TrotGait:
    def __init__(
        self,
        model: mujoco.MjModel,
        mode: str = "trot",
        step_length: float = 0.12,
        step_height: float = 0.07,
        period: float = 0.30,
        body_height: float = 0.30,
        steer: float = 0.25,
        kp: float = 60.0,
        kd: float = 2.0,
        t_stand_up: float = 1.2,
        t_hold: float = 0.8,
        t_ramp: float = 1.0,
    ):
        self.mode = mode
        self.step_length = step_length
        self.step_height = step_height
        self.period = period
        self.body_height = body_height
        self.steer = steer
        self.kp = kp
        self.kd = kd
        self.t_stand_up = t_stand_up
        self.t_hold = t_hold
        self.t_ramp = t_ramp

        # Para cada junta (perna, parte): índice no qpos, no qvel e do atuador.
        self.qadr = {}
        self.dadr = {}
        self.act = {}
        for leg in LEGS:
            for part in ("hip", "thigh", "calf"):
                name = f"{leg}_{part}_joint"
                jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
                if jid < 0:
                    raise RuntimeError(f"Junta '{name}' não existe no MJCF")
                acts = [
                    a for a in range(model.nu)
                    if model.actuator_trntype[a] == mujoco.mjtTrn.mjTRN_JOINT
                    and model.actuator_trnid[a, 0] == jid
                ]
                if not acts:
                    raise RuntimeError(f"Junta '{name}' não tem atuador")
                self.qadr[(leg, part)] = model.jnt_qposadr[jid]
                self.dadr[(leg, part)] = model.jnt_dofadr[jid]
                self.act[(leg, part)] = acts[0]
        self.q_start = None

        # Teleoperação (modo "teleop"): comando pedido, comando filtrado e nível de "sentado" (0..1).
        self.cmd_v = self.cmd_w = 0.0
        self.v = self.w = 0.0
        self.sit = False
        self.sit_level = 0.0
        self._t_last = None

        # Último comando aplicado (lido pelo publisher de /joint_commands).
        # last_targets[(perna, parte)] = q_des [rad]; last_kp/last_kd = ganhos do PD.
        self.last_targets: dict | None = None
        self.last_kp = kp
        self.last_kd = kd

        self.stand_targets = dict(STAND_POSE)
        # Ângulos de trote com amplitude zero (pé sob o quadril, altura body_height).
        self.nominal = leg_ik(0.0, -body_height)

    # ------------------------------------------------------------------
    def set_command(self, v: float, w: float) -> None:
        """Comando de teleoperação normalizado: v (frente +) e w (giro anti-horário +) em [-1, 1]."""
        v, w = float(v), float(w)
        # NaN/inf (mensagem inválida) vira parado; min/max sozinhos levariam NaN ao máximo.
        self.cmd_v = max(-1.0, min(1.0, v)) if math.isfinite(v) else 0.0
        self.cmd_w = max(-1.0, min(1.0, w)) if math.isfinite(w) else 0.0

    def set_sit(self, sit: bool) -> None:
        self.sit = bool(sit)

    def _trot_targets(self, t: float, amp: float, lengths=None, lift=None) -> dict:
        """``lengths`` = (esquerdo, direito) em m e ``lift`` em [0, 1] substituem amp/steer."""
        targets = {}
        for leg in LEGS:
            offset = 0.0 if leg in ("FL", "RR") else 0.5
            phase = ((t / self.period) + offset) % 1.0
            left = leg in ("FL", "RL")
            if lengths is None:
                length = self.step_length * amp * (1.0 - self.steer if left else 1.0 + self.steer)
            else:
                length = lengths[0] if left else lengths[1]
                amp = lift
            if phase < 0.5:  # apoio: pé vai da frente para trás
                s = phase / 0.5
                x = length * (0.5 - s)
                z = -self.body_height
            else:  # voo: volta para a frente em arco
                s = (phase - 0.5) / 0.5
                x = length * (-0.5 + 0.5 * (1.0 - math.cos(math.pi * s)))
                z = -self.body_height + self.step_height * amp * math.sin(math.pi * s)
            thigh, calf = leg_ik(x, z)
            targets[leg] = (0.0, thigh, calf)
        return targets

    def compute(self, t: float, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        """Escreve os torques em data.ctrl para o instante de simulação t."""
        if self.mode == "none":
            return
        if self.q_start is None:
            self.q_start = {k: float(data.qpos[a]) for k, a in self.qadr.items()}

        t_walk = self.t_stand_up + self.t_hold
        if t < self.t_stand_up or self.mode == "stand":
            s = min(t / self.t_stand_up, 1.0)
            s = s * s * (3.0 - 2.0 * s)  # smoothstep
            kp = 20.0 + (self.kp - 20.0) * s
            targets = {}
            for leg in LEGS:
                stand = self.stand_targets[leg]
                targets[leg] = tuple(
                    (1.0 - s) * self.q_start[(leg, part)] + s * stand[i]
                    for i, part in enumerate(("hip", "thigh", "calf"))
                )
        elif t < t_walk:
            # Transição da pose em pé para a pose nominal do trote.
            s = (t - self.t_stand_up) / self.t_hold
            s = s * s * (3.0 - 2.0 * s)
            kp = self.kp
            targets = {}
            for leg in LEGS:
                stand = self.stand_targets[leg]
                nom = (0.0, self.nominal[0], self.nominal[1])
                targets[leg] = tuple((1.0 - s) * stand[i] + s * nom[i] for i in range(3))
        elif self.mode == "teleop":
            kp = self.kp
            targets = self._teleop_targets(t, t - t_walk)
        else:
            amp = min((t - t_walk) / self.t_ramp, 1.0)
            kp = self.kp
            targets = self._trot_targets(t - t_walk, amp)

        flat = {
            (leg, part): float(targets[leg][i])
            for leg in LEGS
            for i, part in enumerate(("hip", "thigh", "calf"))
        }
        self.apply_pd(data, flat, kp, self.kd)

    def _teleop_targets(self, t: float, t_gait: float) -> dict:
        dt = 0.0 if self._t_last is None else max(0.0, t - self._t_last)
        self._t_last = t
        step = CMD_RATE * dt
        self.v += max(-step, min(step, self.cmd_v - self.v))
        self.w += max(-step, min(step, self.cmd_w - self.w))
        sit_step = dt / SIT_BLEND_S
        self.sit_level = min(1.0, self.sit_level + sit_step) if self.sit else max(0.0, self.sit_level - sit_step)
        if self.sit_level > 0.0:  # sentando/levantando: sem passo
            self.v = self.w = 0.0
        left = self.step_length * (self.v - TURN_GAIN * self.w)
        right = self.step_length * (self.v + TURN_GAIN * self.w)
        lift = min(1.0, max(abs(self.v), abs(self.w)))
        trot = self._trot_targets(t_gait, 0.0, (left, right), lift)
        s = self.sit_level * self.sit_level * (3.0 - 2.0 * self.sit_level)  # smoothstep
        return {leg: tuple((1.0 - s) * trot[leg][i] + s * SIT_POSE[i] for i in range(3)) for leg in LEGS}

    def apply_pd(self, data: mujoco.MjData, targets: dict, kp: float, kd: float) -> None:
        """PD do LowCmdHandler: tau = kp (q_des - q) + kd (0 - dq), em data.ctrl.

        ``targets[(perna, parte)]`` = q_des [rad]. O MuJoCo ainda satura data.ctrl no
        ctrlrange do atuador (go2.xml: 23,7 N.m no quadril/coxa, 45,43 N.m no joelho).
        Guarda o comando em last_targets/last_kp/last_kd para o /joint_commands.
        """
        for key, q_des in targets.items():
            q = data.qpos[self.qadr[key]]
            dq = data.qvel[self.dadr[key]]
            data.ctrl[self.act[key]] = kp * (q_des - q) + kd * (0.0 - dq)
        self.last_targets = dict(targets)
        self.last_kp = kp
        self.last_kd = kd
