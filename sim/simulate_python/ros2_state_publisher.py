"""Publica o estado do Go2 lido do mjData em /joint_states e /odom (rclpy).

Convenções:
- /joint_states (sensor_msgs/JointState): nomes do URDF, position = qpos [rad],
  velocity = qvel [rad/s], effort = qfrc_actuator [N.m]. Mapeamento por nome
  (mj_name2id + jnt_qposadr/jnt_dofadr), nunca por índice fixo.
- /odom (nav_msgs/Odometry): frame_id "odom" (= mundo do MuJoCo, z para cima, x para a
  frente na pose inicial; já é FLU/ENU como o ROS), child_frame_id "base".
  pose = qpos[0:3] e qpos[3:7] do freejoint. O MuJoCo guarda o quaternion como (w, x, y, z);
  o geometry_msgs/Quaternion é (x, y, z, w), então reordenamos.
  twist no frame "base" (REP 105 / nav_msgs): no freejoint, qvel[0:3] é a velocidade linear
  no frame do mundo (rotacionamos para o corpo) e qvel[3:6] é a angular já no frame do corpo.
- /joint_commands (sensor_msgs/JointState): comando do PD do trote embutido, mesmos nomes e
  mesma ordem do /joint_states. Convenção (o JointState não tem campos de ganho):
    position[i] = q_des  [rad]        alvo da junta
    velocity[i] = kd     [N.m.s/rad]  ganho derivativo (multiplica o erro de velocidade)
    effort[i]   = kp     [N.m/rad]    ganho proporcional
  Torque aplicado: tau = kp (q_des - q) + kd (0 - dq), saturado no ctrlrange do go2.xml.
  dq_des e o torque de feedforward são sempre 0 no trote, por isso não são transmitidos.
  header.stamp = mesmo instante do /joint_states publicado junto.
"""

import mujoco
import numpy as np
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState


class Go2StatePublisher:
    def __init__(self, node: Node, model: mujoco.MjModel, cfg):
        self.node = node
        self.cfg = cfg

        # Juntas: endereços no qpos/qvel resolvidos pelo nome do MJCF.
        self.joint_names = list(cfg.URDF_JOINT_NAMES)
        self.qpos_idx = np.zeros(len(self.joint_names), dtype=int)
        self.dof_idx = np.zeros(len(self.joint_names), dtype=int)
        for i, urdf_name in enumerate(self.joint_names):
            mjcf_name = cfg.URDF_TO_MJCF_JOINT[urdf_name]
            jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, mjcf_name)
            if jid < 0:
                raise RuntimeError(f"Junta '{mjcf_name}' (URDF '{urdf_name}') não existe no MJCF")
            if model.jnt_type[jid] != mujoco.mjtJoint.mjJNT_HINGE:
                raise RuntimeError(f"Junta '{mjcf_name}' não é hinge")
            self.qpos_idx[i] = model.jnt_qposadr[jid]
            self.dof_idx[i] = model.jnt_dofadr[jid]

        # Base: o freejoint do corpo base_link.
        self.base_body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, cfg.MJCF_BASE_BODY)
        if self.base_body < 0:
            raise RuntimeError(f"Corpo '{cfg.MJCF_BASE_BODY}' não existe no MJCF")
        free = [
            j for j in range(model.njnt)
            if model.jnt_bodyid[j] == self.base_body
            and model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE
        ]
        if not free:
            raise RuntimeError(f"Corpo '{cfg.MJCF_BASE_BODY}' não tem freejoint")
        self.free_qpos = int(model.jnt_qposadr[free[0]])
        self.free_dof = int(model.jnt_dofadr[free[0]])

        self.pub_js = node.create_publisher(JointState, "joint_states", 10)
        self.pub_odom = node.create_publisher(Odometry, "odom", 10)
        self.tf_broadcaster = None
        if cfg.PUBLISH_TF:
            from tf2_ros import TransformBroadcaster
            self.tf_broadcaster = TransformBroadcaster(node)

        self.pub_cmd = node.create_publisher(JointState, "joint_commands", 10)
        self._cmd = JointState()
        self._cmd.name = self.joint_names
        # Chave (perna, parte) do TrotGait (nome MJCF "<perna>_<parte>_joint") para cada nome
        # do URDF, na ordem do /joint_states.
        self._cmd_keys = []
        for urdf_name in self.joint_names:
            leg, part, _ = cfg.URDF_TO_MJCF_JOINT[urdf_name].split("_")
            self._cmd_keys.append((leg, part))

        self._js = JointState()
        self._js.name = self.joint_names
        self._odom = Odometry()
        self._odom.header.frame_id = cfg.ODOM_FRAME
        self._odom.child_frame_id = cfg.BASE_FRAME
        self._tf = TransformStamped()
        self._tf.header.frame_id = cfg.ODOM_FRAME
        self._tf.child_frame_id = cfg.BASE_FRAME

    def publish(self, data: mujoco.MjData, gait=None) -> None:
        stamp = self.node.get_clock().now().to_msg()

        if gait is not None and gait.last_targets is not None:
            cmd = self._cmd
            cmd.header.stamp = stamp
            cmd.position = [gait.last_targets[k] for k in self._cmd_keys]
            n = len(self._cmd_keys)
            cmd.velocity = [float(gait.last_kd)] * n
            cmd.effort = [float(gait.last_kp)] * n
            self.pub_cmd.publish(cmd)

        js = self._js
        js.header.stamp = stamp
        js.position = data.qpos[self.qpos_idx].tolist()
        js.velocity = data.qvel[self.dof_idx].tolist()
        js.effort = data.qfrc_actuator[self.dof_idx].tolist()
        self.pub_js.publish(js)

        p = data.qpos[self.free_qpos:self.free_qpos + 3]
        qw, qx, qy, qz = data.qpos[self.free_qpos + 3:self.free_qpos + 7]
        v_world = data.qvel[self.free_dof:self.free_dof + 3]
        w_body = data.qvel[self.free_dof + 3:self.free_dof + 6]
        # Rotação corpo -> mundo a partir do qpos atual (xmat ainda é do passo anterior ao mj_step).
        rot9 = np.empty(9)
        mujoco.mju_quat2Mat(rot9, np.array([qw, qx, qy, qz]))
        rot = rot9.reshape(3, 3)
        v_body = rot.T @ v_world

        od = self._odom
        od.header.stamp = stamp
        pose = od.pose.pose
        pose.position.x, pose.position.y, pose.position.z = float(p[0]), float(p[1]), float(p[2])
        pose.orientation.x = float(qx)
        pose.orientation.y = float(qy)
        pose.orientation.z = float(qz)
        pose.orientation.w = float(qw)
        tw = od.twist.twist
        tw.linear.x, tw.linear.y, tw.linear.z = (float(v) for v in v_body)
        tw.angular.x, tw.angular.y, tw.angular.z = (float(w) for w in w_body)
        self.pub_odom.publish(od)

        if self.tf_broadcaster is not None:
            tf = self._tf
            tf.header.stamp = stamp
            tf.transform.translation.x = pose.position.x
            tf.transform.translation.y = pose.position.y
            tf.transform.translation.z = pose.position.z
            tf.transform.rotation = pose.orientation
            self.tf_broadcaster.sendTransform(tf)
