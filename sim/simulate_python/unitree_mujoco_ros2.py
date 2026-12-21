#!/usr/bin/env python3
"""Simulador MuJoCo do Go2 que publica o próprio mjData em ROS 2 (rclpy), para o modo Mirror.

Fork de ``unitree_mujoco/simulate_python/unitree_mujoco.py`` (BSD-3-Clause, Unitree Robotics).
Copyright (c) 2016-2024 HangZhou YuShu TECHNOLOGY CO.,LTD. ("Unitree Robotics"); ver THIRD_PARTY_NOTICES.md.
Diferenças em relação ao original:

- roda no Python 3.14 do ROS 2 Lyrical (venv ``~/venvs/go2-ros`` com --system-site-packages);
- publica /joint_states, /odom e /joint_commands (alvos + kp/kd do trote) de dentro do loop
  de simulação, decimado para 50 Hz pelo
  tempo de simulação (o loop é sincronizado com o relógio de parede, então dá ~50 Hz reais);
- não carrega o unitree_sdk2py: o cyclonedds-python 0.10.2 exigido por ele não importa no
  Python 3.14 (ver docs/tecnico.md, seção "Ponte ROS 2"). No lugar do LowCmd vindo do SDK, um
  controlador de trote embutido (go2_gait.py) aplica a mesma lei PD em mjData.ctrl;
- headless por padrão (sem viewer, para economizar RAM com a Unity aberta); ``--viewer`` abre
  o viewer passivo do MuJoCo;
- cena sem os degraus da cena original (config.FLAT_GROUND);
- ``--step-test <junta> <amplitude_rad>``: teste de degrau com a base fixa, sem ROS 2
  (step_test.py), gravando logs/step_mujoco.csv.

Uso:
  python unitree_mujoco_ros2.py [--viewer] [--gait trot|stand|teleop|none] [--steer 0.25] [--duration 0]
  python unitree_mujoco_ros2.py --step-test FL_thigh_joint 0.3 [--step-out ARQ.csv] [--timestep 0.005]
"""

import argparse
import os
import signal
import sys
import time

import mujoco

import config
from go2_gait import TrotGait

REPO_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
DEFAULT_STEP_CSV = os.path.join(REPO_DIR, "logs", "step_mujoco.csv")


def load_model(timestep: float = config.SIMULATE_DT) -> mujoco.MjModel:
    if config.FLAT_GROUND:
        spec = mujoco.MjSpec.from_file(config.ROBOT_SCENE)
        for geom in list(spec.worldbody.geoms):
            if geom.name != "floor":
                spec.delete(geom)
        model = spec.compile()
    else:
        model = mujoco.MjModel.from_xml_path(config.ROBOT_SCENE)
    model.opt.timestep = timestep
    return model


def reset_to_home(model: mujoco.MjModel, data: mujoco.MjData) -> None:
    """Começa agachado no keyframe "home" do go2.xml.

    O qpos0 do MJCF tem as pernas esticadas (joelho = 0, fora do limite [-2,72; -0,84] rad),
    o que faz o robô tombar ao cair; o keyframe já é uma pose válida apoiada no chão.
    """
    key = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "home")
    if key >= 0:
        mujoco.mj_resetDataKeyframe(model, data, key)
    else:
        mujoco.mj_resetData(model, data)
    mujoco.mj_forward(model, data)


def parse_args():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--viewer", action="store_true", help="abre o viewer do MuJoCo (gasta mais RAM/GPU)")
    p.add_argument("--gait", choices=["trot", "stand", "teleop", "none"], default="trot",
                   help="controlador embutido: trot (padrão), stand (só fica em pé), teleop (segue "
                        "/cmd_vel e /go2/sit) ou none")
    p.add_argument("--max-vx", type=float, default=0.5,
                   help="teleop: /cmd_vel linear.x [m/s] que vira passo cheio (v = 1)")
    p.add_argument("--max-wz", type=float, default=1.0,
                   help="teleop: /cmd_vel angular.z [rad/s] que vira giro cheio (w = 1)")
    p.add_argument("--cmd-timeout", type=float, default=0.5,
                   help="teleop: sem /cmd_vel por N s, o comando volta a zero")
    p.add_argument("--steer", type=float, default=0.25,
                   help="diferença de passo entre os lados (0 = reto, >0 curva para a esquerda)")
    p.add_argument("--step-length", type=float, default=0.12, help="comprimento do passo [m]")
    p.add_argument("--publish-hz", type=float, default=config.PUBLISH_HZ, help="taxa de /joint_states e /odom")
    p.add_argument("--duration", type=float, default=0.0, help="encerra após N s de simulação (0 = infinito)")
    p.add_argument("--timestep", type=float, default=config.SIMULATE_DT,
                   help=f"passo de física [s] (padrão {config.SIMULATE_DT}, o mesmo do simulate_python)")
    p.add_argument("--step-test", nargs=2, metavar=("JUNTA", "AMPLITUDE_RAD"),
                   help="teste de degrau com base fixa (sem ROS 2), ex.: --step-test FL_thigh_joint 0.3")
    p.add_argument("--step-out", default=DEFAULT_STEP_CSV, help="CSV do --step-test")
    argv = sys.argv
    try:
        import rclpy
        argv = rclpy.utilities.remove_ros_args(argv)
    except ImportError:  # --step-test roda sem o ROS 2 carregado
        pass
    return p.parse_args(argv[1:])


def main_step_test(args) -> None:
    from step_test import run_step_test

    joint, amp = args.step_test[0], float(args.step_test[1])
    meta = run_step_test(joint, amp, args.step_out, args.timestep)
    m = meta["metrics"]
    print(f"Degrau de {amp:+.3f} rad em {joint} (base fixa), kp={meta['kp']}, kd={meta['kd']}, "
          f"dt={meta['timestep_s']} s -> {args.step_out}")
    print(f"  q_nominal={meta['q_nominal_rad']:.4f} rad, alvo={meta['q_target_after_step_rad']:.4f} rad")
    for k in ("y0", "y_final", "steady_state_error", "peak", "t_peak", "overshoot_pct",
              "t10", "t90", "rise_time_10_90", "settling_time_2pct"):
        if k in m:
            print(f"  {k} = {m[k]:.4f}")


def main():
    args = parse_args()
    if args.step_test:
        main_step_test(args)
        return

    import rclpy
    from ros2_state_publisher import Go2StatePublisher

    rclpy.init(args=sys.argv)
    node = rclpy.create_node("go2_mujoco_sim")
    log = node.get_logger()

    model = load_model(args.timestep)
    data = mujoco.MjData(model)
    reset_to_home(model, data)

    publisher = Go2StatePublisher(node, model, config)
    gait = TrotGait(model, mode=args.gait, steer=args.steer, step_length=args.step_length)

    teleop = None
    if args.gait == "teleop":
        from teleop_ros2 import TeleopSubscriber
        teleop = TeleopSubscriber(node, gait, args.max_vx, args.max_wz, args.cmd_timeout)

    log.info(
        f"Cena: {config.ROBOT_SCENE} (chão plano: {config.FLAT_GROUND}); dt={model.opt.timestep}s; "
        f"publicando /joint_states, /odom e /joint_commands a {args.publish_hz:.0f} Hz; "
        f"marcha: {args.gait} (kp={gait.kp}, kd={gait.kd})"
    )

    viewer = None
    if args.viewer:
        from mujoco import viewer as mj_viewer  # só importa (GLFW) se pedir o viewer
        viewer = mj_viewer.launch_passive(model, data)

    running = True

    def stop(*_):
        nonlocal running
        running = False

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)

    dt = model.opt.timestep
    publish_period = 1.0 / args.publish_hz
    viewer_steps = max(1, round(config.VIEWER_DT / dt))
    next_publish = 0.0
    step = 0
    wall_next = time.perf_counter()

    try:
        while running and rclpy.ok():
            if viewer is not None and not viewer.is_running():
                break

            gait.compute(data.time, model, data)
            mujoco.mj_step(model, data)
            step += 1

            if data.time + 1e-9 >= next_publish:
                publisher.publish(data, gait)
                if teleop is not None:
                    teleop.poll()
                next_publish += publish_period
                if next_publish < data.time:  # não acumula atraso
                    next_publish = data.time + publish_period

            if viewer is not None and step % viewer_steps == 0:
                viewer.sync()

            if args.duration > 0 and data.time >= args.duration:
                break

            # Sincroniza com o relógio de parede (tempo real).
            wall_next += dt
            sleep = wall_next - time.perf_counter()
            if sleep > 0:
                time.sleep(sleep)
            elif sleep < -0.1:  # atrasou muito (ex.: PC ocupado): recomeça a referência
                wall_next = time.perf_counter()
    finally:
        log.info(f"Encerrando após {data.time:.1f} s de simulação")
        if viewer is not None:
            viewer.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
