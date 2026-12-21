#!/usr/bin/env python3
"""Simulador MuJoCo do Go2 que publica o próprio mjData em ROS 2 (rclpy), para o modo Mirror.

Fork de ``unitree_mujoco/simulate_python/unitree_mujoco.py`` (BSD-3-Clause, Unitree Robotics).
Diferenças em relação ao original:

- roda no Python 3.14 do ROS 2 Lyrical (venv ``~/venvs/go2-ros`` com --system-site-packages);
- publica /joint_states e /odom de dentro do loop de simulação, decimado para 50 Hz pelo
  tempo de simulação (o loop é sincronizado com o relógio de parede, então dá ~50 Hz reais);
- não carrega o unitree_sdk2py: o cyclonedds-python 0.10.2 exigido por ele não importa no
  Python 3.14 (ver README, seção "Ponte ROS 2"). No lugar do LowCmd vindo do SDK, um
  controlador de trote embutido (go2_gait.py) aplica a mesma lei PD em mjData.ctrl;
- headless por padrão (sem viewer, para economizar RAM com a Unity aberta); ``--viewer`` abre
  o viewer passivo do MuJoCo;
- cena sem os degraus da cena original (config.FLAT_GROUND).

Uso:
  python unitree_mujoco_ros2.py [--viewer] [--gait trot|stand|none] [--steer 0.25] [--duration 0]
"""

import argparse
import signal
import sys
import time

import mujoco
import rclpy

import config
from go2_gait import TrotGait
from ros2_state_publisher import Go2StatePublisher


def load_model() -> mujoco.MjModel:
    if config.FLAT_GROUND:
        spec = mujoco.MjSpec.from_file(config.ROBOT_SCENE)
        for geom in list(spec.worldbody.geoms):
            if geom.name != "floor":
                spec.delete(geom)
        model = spec.compile()
    else:
        model = mujoco.MjModel.from_xml_path(config.ROBOT_SCENE)
    model.opt.timestep = config.SIMULATE_DT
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
    p.add_argument("--gait", choices=["trot", "stand", "none"], default="trot",
                   help="controlador embutido: trot (padrão), stand (só fica em pé) ou none")
    p.add_argument("--steer", type=float, default=0.25,
                   help="diferença de passo entre os lados (0 = reto, >0 curva para a esquerda)")
    p.add_argument("--step-length", type=float, default=0.12, help="comprimento do passo [m]")
    p.add_argument("--publish-hz", type=float, default=config.PUBLISH_HZ, help="taxa de /joint_states e /odom")
    p.add_argument("--duration", type=float, default=0.0, help="encerra após N s de simulação (0 = infinito)")
    return p.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])


def main():
    args = parse_args()
    rclpy.init(args=sys.argv)
    node = rclpy.create_node("go2_mujoco_sim")
    log = node.get_logger()

    model = load_model()
    data = mujoco.MjData(model)
    reset_to_home(model, data)

    publisher = Go2StatePublisher(node, model, config)
    gait = TrotGait(model, mode=args.gait, steer=args.steer, step_length=args.step_length)

    log.info(
        f"Cena: {config.ROBOT_SCENE} (chão plano: {config.FLAT_GROUND}); dt={model.opt.timestep}s; "
        f"publicando /joint_states e /odom a {args.publish_hz:.0f} Hz; marcha: {args.gait}"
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
                publisher.publish(data)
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
