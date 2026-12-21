"""Executor e gravador dos experimentos da etapa 6 (docs/experimentos.md).

Lê um arquivo de comandos (experiments/commands/*.csv: t, linear_x, angular_z, sit; cada linha vale
até o t da seguinte e a última marca o fim), toca os comandos em /cmd_vel (geometry_msgs/Twist) e
/go2/sit (std_msgs/Bool) pelo relógio do sistema e grava, na mesma taxa (padrão 50 Hz), um CSV com
o estado do robô do simulador escolhido:

    --source mujoco   /odom e /joint_states (publicados pelo unitree_mujoco_ros2.py)
    --source unity    /unity/odom e /unity/joint_states (SimStatePublisher da Unity)

O formato do CSV é o mesmo nos dois casos (o mesmo código grava os dois):

    t            s desde o início dos comandos (relógio do sistema, monotônico)
    stamp        header.stamp da última /odom recebida [s, época Unix]
    x, y, z      posição do link "base" no frame "odom" [m] (FLU, z para cima)
    qx..qw       orientação do link "base" (quaternion x, y, z, w)
    <12 juntas>  posição [rad], nomes e ordem do URDF (FL/FR/RL/RR x hip/thigh/calf)
    cmd_linear_x, cmd_angular_z, cmd_sit   comando publicado nesta amostra

Antes de começar, espera o primeiro estado do simulador e mais --settle segundos (o robô levanta e
assenta). Cada amostra usa o último estado recebido (retenção de ordem zero). Sem realimentação:
os comandos são os do arquivo, iguais nos dois simuladores.

No fim, escreve no log um resumo (deslocamento no frame inicial do robô, giro de guinada, altura
mínima e final); o resumo das rodadas é gerado dos CSVs por scripts/summarize_experiments.py.

    ros2 run go2_bridge experiment_runner --commands experiments/commands/andar.csv \
        --source mujoco --out logs/experiments/mujoco/andar_rep1.csv
"""

import argparse
import csv
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

JOINT_NAMES = [
    "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
    "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
    "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
    "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
]
COLUMNS = (["t", "stamp", "x", "y", "z", "qx", "qy", "qz", "qw"] + JOINT_NAMES
           + ["cmd_linear_x", "cmd_angular_z", "cmd_sit"])
TOPICS = {"mujoco": ("/odom", "/joint_states"), "unity": ("/unity/odom", "/unity/joint_states")}
STALE_S = 0.25  # pose ou juntas mais velhas que isso numa amostra contam como falha de dados


def load_commands(path):
    """Lista de (t, linear_x, angular_z, sit), em ordem de t. Linhas com # são comentário."""
    with open(path, newline="") as f:
        rows = list(csv.DictReader(line for line in f if line.strip() and not line.lstrip().startswith("#")))
    cmds = [(float(r["t"]), float(r["linear_x"]), float(r["angular_z"]), int(r["sit"])) for r in rows]
    if len(cmds) < 2 or cmds[0][0] != 0.0 or any(b[0] <= a[0] for a, b in zip(cmds, cmds[1:])):
        raise ValueError(f"{path}: precisa de >= 2 linhas, começando em t = 0, com t crescente")
    if any(not all(math.isfinite(v) for v in c[:3]) or c[3] not in (0, 1) for c in cmds):
        raise ValueError(f"{path}: valores inválidos (NaN/inf ou sit fora de 0/1)")
    return cmds


def command_at(cmds, t):
    cur = cmds[0]
    for c in cmds:
        if c[0] <= t:
            cur = c
        else:
            break
    return cur[1], cur[2], cur[3]


def yaw_of(qx, qy, qz, qw):
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def summarize(rows):
    """Deslocamento e giro do início ao fim da rodada, no frame do robô no início."""
    r0, r1 = rows[0], rows[-1]
    yaw0 = yaw_of(*r0[5:9])
    dx, dy = r1[2] - r0[2], r1[3] - r0[3]
    frente = math.cos(yaw0) * dx + math.sin(yaw0) * dy
    lado = -math.sin(yaw0) * dx + math.cos(yaw0) * dy
    dyaw = math.degrees(math.atan2(math.sin(yaw_of(*r1[5:9]) - yaw0), math.cos(yaw_of(*r1[5:9]) - yaw0)))
    zs = [r[4] for r in rows]
    return math.hypot(dx, dy), frente, lado, dyaw, min(zs), zs[-1]


def parse_args(argv):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--commands", required=True, help="CSV de comandos (experiments/commands/*.csv)")
    p.add_argument("--source", choices=sorted(TOPICS), required=True, help="de qual simulador gravar o estado")
    p.add_argument("--out", required=True, help="CSV de saída")
    p.add_argument("--rate", type=float, default=50.0, help="taxa de comando e de gravação [Hz]")
    p.add_argument("--settle", type=float, default=5.0, help="espera depois do primeiro estado [s]")
    p.add_argument("--wait-timeout", type=float, default=90.0, help="desiste se não chegar estado [s]")
    return p.parse_args(rclpy.utilities.remove_ros_args(argv)[1:])


def main(argv=None):
    args = parse_args(sys.argv if argv is None else argv)
    if not args.rate > 0:
        raise SystemExit("--rate precisa ser > 0")
    cmds = load_commands(args.commands)
    t_end = cmds[-1][0]

    rclpy.init()
    node = rclpy.create_node("go2_experiment_runner")
    log = node.get_logger()
    state = {"odom": None, "odom_rx": None, "q": None, "q_rx": None}

    def on_odom(msg):
        state["odom"] = msg
        state["odom_rx"] = time.monotonic()

    def on_js(msg):
        pos = dict(zip(msg.name, msg.position))
        if all(n in pos for n in JOINT_NAMES):
            state["q"] = [pos[n] for n in JOINT_NAMES]
            state["q_rx"] = time.monotonic()

    odom_topic, js_topic = TOPICS[args.source]
    node.create_subscription(Odometry, odom_topic, on_odom, 10)
    node.create_subscription(JointState, js_topic, on_js, 10)
    pub_cmd = node.create_publisher(Twist, "/cmd_vel", 10)
    pub_sit = node.create_publisher(Bool, "/go2/sit", 10)

    def publish(vx, wz, sit):
        tw = Twist()
        tw.linear.x, tw.angular.z = float(vx), float(wz)
        pub_cmd.publish(tw)
        pub_sit.publish(Bool(data=bool(sit)))

    try:
        t0 = time.monotonic()
        while state["odom"] is None or state["q"] is None:
            rclpy.spin_once(node, timeout_sec=0.05)
            if time.monotonic() - t0 > args.wait_timeout:
                log.error(f"nenhum estado em {odom_topic}/{js_topic} em {args.wait_timeout:.0f} s")
                return 2
        log.info(f"estado chegando de {odom_topic} e {js_topic}; esperando {args.settle:.1f} s")
        t_settle = time.monotonic() + args.settle
        while time.monotonic() < t_settle:  # comando zero e sit falso enquanto assenta
            publish(0.0, 0.0, 0)
            rclpy.spin_once(node, timeout_sec=1.0 / args.rate)

        log.info(f"tocando {args.commands} ({t_end:.1f} s) a {args.rate:.0f} Hz -> {args.out}")
        period = 1.0 / args.rate
        n_samples = int(math.floor(t_end * args.rate + 1e-9)) + 1
        rows, stale, held = [], 0, 0
        t_start = time.monotonic()
        for k in range(n_samples):
            t_tick = t_start + k * period
            while True:
                left = t_tick - time.monotonic()
                if left <= 0:
                    break
                rclpy.spin_once(node, timeout_sec=min(left, 0.005))
            rclpy.spin_once(node, timeout_sec=0.0)
            now = time.monotonic()
            t = now - t_start
            vx, wz, sit = command_at(cmds, t)
            publish(vx, wz, sit)
            od = state["odom"]
            if now - min(state["odom_rx"], state["q_rx"]) > STALE_S:
                stale += 1
            p, o = od.pose.pose.position, od.pose.pose.orientation
            stamp = od.header.stamp.sec + od.header.stamp.nanosec * 1e-9
            if rows and stamp == rows[-1][1]:
                held += 1
            rows.append([t, stamp, p.x, p.y, p.z, o.x, o.y, o.z, o.w] + list(state["q"]) + [vx, wz, sit])
        publish(0.0, 0.0, 0)

        os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
        with open(args.out, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(COLUMNS)
            for r in rows:
                w.writerow([f"{r[0]:.4f}", f"{r[1]:.6f}"] + [f"{v:.6f}" for v in r[2:-3]]
                           + [f"{r[-3]:.3f}", f"{r[-2]:.3f}", str(r[-1])])

        dist, frente, lado, dyaw, zmin, zfin = summarize(rows)
        rate = (len(rows) - 1) / (rows[-1][0] - rows[0][0])
        log.info(f"{len(rows)} amostras ({rate:.1f} Hz, {stale} com estado velho, {held} com o estado repetido da anterior): distância {dist:.3f} m "
                 f"(frente {frente:+.3f}, lado {lado:+.3f}), giro {dyaw:+.1f}°, z mín {zmin:.3f} final {zfin:.3f} m")
        return 1 if stale > 0.05 * len(rows) else 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
